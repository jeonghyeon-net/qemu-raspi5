/*
 * Infineon/Cypress CYW43455 (BCM4345 rev 6) Wi-Fi, SDIO interface
 *
 * This models the parts of the chip that the Linux brcmfmac driver touches
 * over SDIO before and while it talks to the firmware:
 *
 *   - SDIO function 1: the Broadcom misc registers (ChipClockCSR, backplane
 *     window, KSO/sleep, frame control) and a 32 KiB window onto the AXI
 *     backplane;
 *   - the backplane: a chipcommon core with an EROM describing the cores
 *     (chipcommon, 802.11, ARM Cortex-R4, SDIO device), BCMA wrappers with
 *     reset/ioctl registers, the ARM TCM (into which the driver downloads the
 *     firmware and NVRAM, which are kept but never executed) and the SDIO
 *     device core (interrupt status/mask and mailboxes);
 *   - SDIO function 2: the SDPCM framed FIFO used for control, event and
 *     data packets.
 *
 * Once the driver releases the ARM core from reset, an emulated firmware
 * (bcm43455_fw.c) takes over and answers the BCDC protocol.
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/bswap.h"
#include "qapi/error.h"
#include "system/reset.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "hw/sd/sdio.h"
#include "hw/net/bcm43455.h"
#include "net/net.h"
#include "bcm43455_wlan.h"
#include "trace.h"

/* Chip identity */
#define CHIP_ID             0x4345
#define CHIP_REV            6
#define CHIP_PKG            2
#define SDIO_VENDOR_BROADCOM 0x02d0
#define SDIO_DEVICE_4345    0x4345

/* Backplane map */
#define CC_BASE             0x18000000
#define D11_BASE            0x18001000
#define CR4_BASE            0x18002000
#define SDIOD_BASE          0x18004000
#define WRAP_OFS            0x00100000
#define EROM_BASE           0x1810f000
#define RAM_BASE            0x198000
#define RAM_SIZE            0xc8000      /* 800 KiB TCM */

enum { CORE_CC, CORE_D11, CORE_CR4, CORE_SDIOD, NUM_CORES };

static const struct {
    uint16_t id;
    uint8_t rev;
    uint32_t base;
} bcm_cores[NUM_CORES] = {
    [CORE_CC]    = { 0x800, 52, CC_BASE },
    [CORE_D11]   = { 0x812, 54, D11_BASE },
    [CORE_CR4]   = { 0x83e, 7, CR4_BASE },
    [CORE_SDIOD] = { 0x829, 21, SDIOD_BASE },
};

/* SDIO function 1 misc registers */
#define SBSDIO_GPIO_SELECT          0x10005
#define SBSDIO_WATERMARK            0x10008
#define SBSDIO_DEVICE_CTL           0x10009
#define SBSDIO_FUNC1_SBADDRLOW      0x1000a
#define SBSDIO_FUNC1_SBADDRMID      0x1000b
#define SBSDIO_FUNC1_SBADDRHIGH     0x1000c
#define SBSDIO_FUNC1_FRAMECTRL      0x1000d
#define SBSDIO_FUNC1_CHIPCLKCSR     0x1000e
#define SBSDIO_FUNC1_SDIOPULLUP     0x1000f
#define SBSDIO_FUNC1_WFRAMEBCLO     0x10019
#define SBSDIO_FUNC1_RFRAMEBCHI     0x1001c
#define SBSDIO_FUNC1_MESBUSYCTRL    0x1001d
#define SBSDIO_FUNC1_WAKEUPCTRL     0x1001e
#define SBSDIO_FUNC1_SLEEPCSR       0x1001f

#define SBSDIO_AVBITS               0xc0
#define SBSDIO_CSR_REQ_MASK         0x1f
#define SFC_RF_TERM                 0x01
#define SFC_WF_TERM                 0x02

#define SBSDIO_SB_OFT_ADDR_MASK     0x07fff

/* BCMA wrapper registers */
#define BCMA_IOCTL                  0x408
#define BCMA_IOST                   0x500
#define BCMA_RESET_CTL              0x800
#define BCMA_RESET_ST               0x804
#define BCMA_IOCTL_CLK              0x0001
#define BCMA_IOCTL_FGC              0x0002
#define ARMCR4_IOCTL_CPUHALT        0x0020

/* chipcommon registers */
#define CC_CHIPID                   0x000
#define CC_CAPABILITIES             0x004
#define CC_CORECONTROL              0x008
#define CC_WATCHDOG                 0x080
#define CC_CAPABILITIES_EXT         0x0ac
#define CC_EROMPTR                  0x0fc
#define CC_CLK_CTL_ST               0x1e0
#define CC_PMUCONTROL               0x600
#define CC_PMUCAPABILITIES          0x604
#define CC_PMUSTATUS                0x608
#define CC_CHIPCTL_ADDR             0x650
#define CC_CHIPCTL_DATA             0x654
#define CC_CAP_PMU                  0x10000000

/* ARM CR4 registers */
#define ARMCR4_CAP                  0x04
#define ARMCR4_BANKIDX              0x40
#define ARMCR4_BANKINFO             0x44

/* SDIO device core registers */
#define SD_CORECONTROL              0x000
#define SD_INTSTATUS                0x020
#define SD_HOSTINTMASK              0x024
#define SD_INTMASK                  0x028
#define SD_SBINTSTATUS              0x02c
#define SD_TOSBMAILBOX              0x040
#define SD_TOHOSTMAILBOX            0x044
#define SD_TOSBMAILBOXDATA          0x048
#define SD_TOHOSTMAILBOXDATA        0x04c

#define I_HMB_FRAME_IND             (1 << 6)
#define I_HMB_HOST_INT              (1 << 7)
#define HMB_DATA_DEVREADY           0x0002
#define HMB_DATA_FWREADY            0x0008
#define SDPCM_PROT_VERSION          4

/* SDPCM framing */
#define SDPCM_HWHDR_LEN             4
#define SDPCM_SWHDR_LEN             8
#define SDPCM_HDRLEN                (SDPCM_HWHDR_LEN + SDPCM_SWHDR_LEN)
#define SDPCM_TX_WINDOW             32

/* AI EROM descriptors */
#define DMP_DESC_COMPONENT          0x1
#define DMP_DESC_MASTER_PORT        0x3
#define DMP_DESC_ADDRESS            0x5
#define DMP_DESC_EOT                0xf
#define DMP_SLAVE_TYPE_SLAVE        0
#define DMP_SLAVE_TYPE_MWRAP        3
#define BRCM_DESIGNER               0x4bf

static void bcm_update_irq(BCM43455WlanState *s)
{
    if (s->sdio) {
        sdio_card_set_irq(s->sdio, 1,
                          (s->sd_intstatus & s->sd_hostintmask) != 0);
    }
}

static void bcm_raise(BCM43455WlanState *s, uint32_t bits)
{
    s->sd_intstatus |= bits;
    bcm_update_irq(s);
}

/* ---------------------------------------------------------------------- */
/* F2: SDPCM frames                                                        */

void bcm43455_bus_send(BCM43455WlanState *s, int chan, const void *hdr,
                       size_t hdrlen, const void *data, size_t len)
{
    GByteArray *f = g_byte_array_sized_new(SDPCM_HDRLEN + hdrlen + len);
    uint8_t h[SDPCM_HDRLEN];
    uint16_t flen = SDPCM_HDRLEN + hdrlen + len;

    stw_le_p(&h[0], flen);
    stw_le_p(&h[2], ~flen);
    h[4] = s->rx_seq++;
    h[5] = chan & 0x0f;
    h[6] = 0;                           /* next frame length: unknown */
    h[7] = SDPCM_HDRLEN;                /* data offset */
    h[8] = 0;                           /* flow control: none */
    h[9] = s->tx_seq_expect + SDPCM_TX_WINDOW;  /* max tx seq for host */
    h[10] = 0;
    h[11] = 0;
    g_byte_array_append(f, h, sizeof(h));
    if (hdrlen) {
        g_byte_array_append(f, hdr, hdrlen);
    }
    if (len) {
        g_byte_array_append(f, data, len);
    }
    trace_bcm43455_rx_frame(chan, flen);
    g_queue_push_tail(&s->rxq, f);
    bcm_raise(s, I_HMB_FRAME_IND);
}

static void bcm_rxq_flush(BCM43455WlanState *s)
{
    GByteArray *f;

    while ((f = g_queue_pop_head(&s->rxq))) {
        g_byte_array_free(f, true);
    }
    s->rx_off = 0;
}

static void bcm_f2_read(BCM43455WlanState *s, uint8_t *buf, size_t len)
{
    GByteArray *f = g_queue_peek_head(&s->rxq);
    size_t n = 0;

    if (f && s->f2_enabled && s->rx_off < f->len) {
        if (s->rx_off == 0) {
            /* advertise the current transmit window to the host */
            f->data[9] = s->tx_seq_expect + SDPCM_TX_WINDOW;
        }
        n = MIN(len, f->len - s->rx_off);
        memcpy(buf, f->data + s->rx_off, n);
    }
    memset(buf + n, 0, len - n);
    if (f) {
        s->rx_off += len;
    }
}

/* End of a CMD53 read: a frame is consumed once read up to its end */
static void bcm_f2_read_end(BCM43455WlanState *s)
{
    GByteArray *f = g_queue_peek_head(&s->rxq);

    if (f && s->rx_off >= f->len) {
        g_queue_pop_head(&s->rxq);
        g_byte_array_free(f, true);
        s->rx_off = 0;
        if (g_queue_get_length(&s->rxq) == BCM_RXQ_LOW_WATER) {
            qemu_flush_queued_packets(qemu_get_queue(s->nic));
        }
    } else if (!f) {
        s->rx_off = 0;
    }
}

static void bcm_f2_write_end(BCM43455WlanState *s)
{
    GByteArray *b = s->txbuf;
    uint16_t flen, chk;
    uint8_t seq, chan, doff;

    if (b->len < SDPCM_HWHDR_LEN) {
        return;
    }
    flen = lduw_le_p(b->data);
    chk = lduw_le_p(b->data + 2);
    if ((uint16_t)(flen ^ chk) != 0xffff || flen < SDPCM_HDRLEN) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "bcm43455: bad SDPCM tx header %04x/%04x\n", flen, chk);
        g_byte_array_set_size(b, 0);
        return;
    }
    if (b->len < flen) {
        return;     /* rest of the frame comes in the next CMD53 */
    }
    seq = b->data[4];
    chan = b->data[5] & 0x0f;
    doff = b->data[7];
    trace_bcm43455_tx_frame(chan, seq, flen);
    s->tx_seq_expect = seq + 1;
    if (doff >= SDPCM_HDRLEN && doff <= flen) {
        switch (chan) {
        case SDPCM_CONTROL_CHANNEL:
            bcm43455_fw_rx_ctrl(s, b->data + doff, flen - doff);
            break;
        case SDPCM_DATA_CHANNEL:
            bcm43455_fw_rx_data(s, b->data + doff, flen - doff);
            break;
        default:
            qemu_log_mask(LOG_GUEST_ERROR,
                          "bcm43455: tx on unexpected channel %u\n", chan);
            break;
        }
    }
    g_byte_array_set_size(b, 0);

    /* Keep the host's transmit window open even without rx traffic */
    if (g_queue_is_empty(&s->rxq) && chan == SDPCM_DATA_CHANNEL &&
        (seq & 0x0f) == 0x0f) {
        bcm43455_bus_send(s, SDPCM_DATA_CHANNEL, NULL, 0, NULL, 0);
    }
}

/* ---------------------------------------------------------------------- */
/* Backplane                                                               */

static uint32_t bcm_erom_read(uint32_t ofs)
{
    unsigned core = ofs / 20, word = (ofs % 20) / 4;
    uint32_t base;

    if (core >= NUM_CORES) {
        return DMP_DESC_EOT;
    }
    base = bcm_cores[core].base;
    switch (word) {
    case 0:     /* component descriptor A */
        return (BRCM_DESIGNER << 20) | (bcm_cores[core].id << 8) |
               DMP_DESC_COMPONENT;
    case 1:     /* component descriptor B: 1 master port, 1 master wrapper */
        return (bcm_cores[core].rev << 24) | (1 << 14) | (1 << 9) |
               (1 << 4) | DMP_DESC_COMPONENT;
    case 2:     /* master port descriptor */
        return (core << 8) | DMP_DESC_MASTER_PORT;
    case 3:     /* slave address: core registers, 4 KiB */
        return base | (DMP_SLAVE_TYPE_SLAVE << 6) | DMP_DESC_ADDRESS;
    default:    /* master wrapper, 4 KiB */
        return (base + WRAP_OFS) | (DMP_SLAVE_TYPE_MWRAP << 6) |
               DMP_DESC_ADDRESS;
    }
}

static void bcm_fw_started(BCM43455WlanState *s, bool running)
{
    if (running == s->fw_running) {
        return;
    }
    s->fw_running = running;
    trace_bcm43455_fw_state(running);
    if (running) {
        /*
         * Like the real firmware, publish an sdpcm_shared structure (no
         * trap, no assert, no console) and put its address in the last
         * word of RAM, where the NVRAM image used to be.
         */
        uint32_t shared = RAM_BASE + RAM_SIZE - 0x100;

        memset(s->ram + shared - RAM_BASE, 0, 0x100);
        stl_le_p(s->ram + shared - RAM_BASE, 0x0003);  /* version 3 */
        stl_le_p(s->ram + RAM_SIZE - 4, shared);
        bcm43455_fw_boot(s);
    } else {
        bcm_rxq_flush(s);
        bcm43455_fw_reset(s);
    }
}

static void bcm_wrap_write(BCM43455WlanState *s, unsigned core,
                           uint32_t reg, uint32_t val)
{
    switch (reg) {
    case BCMA_IOCTL:
        s->wrap_ioctl[core] = val;
        break;
    case BCMA_RESET_CTL:
        s->wrap_resetctl[core] = val & 1;
        break;
    default:
        return;
    }
    if (core == CORE_CR4) {
        bool run = !(s->wrap_resetctl[core] & 1) &&
                   (s->wrap_ioctl[core] & (BCMA_IOCTL_CLK | BCMA_IOCTL_FGC |
                                           ARMCR4_IOCTL_CPUHALT)) ==
                   BCMA_IOCTL_CLK;
        bool halted = (s->wrap_resetctl[core] & 1) ||
                      (s->wrap_ioctl[core] & ARMCR4_IOCTL_CPUHALT);

        if (run) {
            bcm_fw_started(s, true);
        } else if (halted) {
            bcm_fw_started(s, false);
        }
    }
}

static uint32_t bcm_bp_read32(BCM43455WlanState *s, uint32_t addr)
{
    uint32_t reg = addr & 0xfff;
    int core;

    if (addr >= RAM_BASE && addr + 4 <= RAM_BASE + RAM_SIZE) {
        return ldl_le_p(s->ram + addr - RAM_BASE);
    }
    if (addr >= EROM_BASE && addr < EROM_BASE + 0x1000) {
        return bcm_erom_read(addr - EROM_BASE);
    }
    for (core = 0; core < NUM_CORES; core++) {
        if ((addr & ~0xfff) == bcm_cores[core].base + WRAP_OFS) {
            switch (reg) {
            case BCMA_IOCTL:
                return s->wrap_ioctl[core];
            case BCMA_RESET_CTL:
                return s->wrap_resetctl[core];
            case BCMA_IOST:
            case BCMA_RESET_ST:
            default:
                return 0;
            }
        }
    }

    switch (addr & ~0xfff) {
    case CC_BASE:
        switch (reg) {
        case CC_CHIPID:
            /* AXI, 5 cores, package 2: "0x15264345" on a Pi 5 */
            return (1 << 28) | (5 << 24) | (CHIP_PKG << 20) |
                   (CHIP_REV << 16) | CHIP_ID;
        case CC_CAPABILITIES:
            return CC_CAP_PMU;
        case CC_CAPABILITIES_EXT:
            return 0;
        case CC_WATCHDOG:
            return s->cc_watchdog;
        case CC_EROMPTR:
            return EROM_BASE;
        case CC_CLK_CTL_ST:
            return 0x00030000;      /* ALP + HT available */
        case CC_PMUCONTROL:
            return s->cc_pmucontrol;
        case CC_PMUCAPABILITIES:
            return 28;              /* PMU rev 28 */
        case CC_PMUSTATUS:
            return 0x2c;
        case CC_CHIPCTL_ADDR:
            return s->cc_chipctl_addr;
        case CC_CHIPCTL_DATA:
            return s->cc_chipctl[s->cc_chipctl_addr & 7];
        }
        break;
    case CR4_BASE:
        switch (reg) {
        case ARMCR4_CAP:
            return 0x02;            /* 2 TCM-A banks, 0 TCM-B banks */
        case ARMCR4_BANKIDX:
            return s->cr4_bankidx;
        case ARMCR4_BANKINFO:
            return (RAM_SIZE / 2 / 8192) - 1;
        }
        break;
    case SDIOD_BASE:
        switch (reg) {
        case SD_CORECONTROL:
            return s->sd_corecontrol;
        case SD_INTSTATUS:
            return s->sd_intstatus;
        case SD_HOSTINTMASK:
            return s->sd_hostintmask;
        case SD_INTMASK:
            return s->sd_intmask;
        case SD_TOSBMAILBOXDATA:
            return s->sd_tosbmailboxdata;
        case SD_TOHOSTMAILBOXDATA:
            return s->sd_tohostmailboxdata;
        }
        break;
    case D11_BASE:
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "bcm43455: backplane read 0x%08x\n", addr);
        return 0;
    }
    trace_bcm43455_bp_unimp_read(addr);
    return 0;
}

static void bcm_bp_write32(BCM43455WlanState *s, uint32_t addr, uint32_t val)
{
    uint32_t reg = addr & 0xfff;
    int core;

    if (addr >= RAM_BASE && addr + 4 <= RAM_BASE + RAM_SIZE) {
        stl_le_p(s->ram + addr - RAM_BASE, val);
        return;
    }
    for (core = 0; core < NUM_CORES; core++) {
        if ((addr & ~0xfff) == bcm_cores[core].base + WRAP_OFS) {
            bcm_wrap_write(s, core, reg, val);
            return;
        }
    }

    switch (addr & ~0xfff) {
    case CC_BASE:
        switch (reg) {
        case CC_WATCHDOG:
            s->cc_watchdog = val;
            if (val) {
                /* watchdog reset of the chip: firmware stops */
                bcm_fw_started(s, false);
            }
            return;
        case CC_PMUCONTROL:
            s->cc_pmucontrol = val;
            return;
        case CC_CHIPCTL_ADDR:
            s->cc_chipctl_addr = val;
            return;
        case CC_CHIPCTL_DATA:
            s->cc_chipctl[s->cc_chipctl_addr & 7] = val;
            return;
        }
        break;
    case CR4_BASE:
        if (reg == ARMCR4_BANKIDX) {
            s->cr4_bankidx = val;
            return;
        }
        break;
    case SDIOD_BASE:
        switch (reg) {
        case SD_CORECONTROL:
            s->sd_corecontrol = val;
            return;
        case SD_INTSTATUS:
            s->sd_intstatus &= ~val;
            bcm_update_irq(s);
            return;
        case SD_HOSTINTMASK:
            s->sd_hostintmask = val;
            bcm_update_irq(s);
            return;
        case SD_INTMASK:
            s->sd_intmask = val;
            return;
        case SD_TOSBMAILBOX:
            s->sd_tosbmailbox = val;    /* NAK / INT_ACK: nothing to do */
            return;
        case SD_TOSBMAILBOXDATA:
            s->sd_tosbmailboxdata = val;
            return;
        }
        break;
    case D11_BASE:
        return;
    default:
        if (addr < 0x1000) {
            return;     /* ARM reset vector (TCM alias at 0) */
        }
        qemu_log_mask(LOG_UNIMP, "bcm43455: backplane write 0x%08x = 0x%x\n",
                      addr, val);
        return;
    }
    trace_bcm43455_bp_unimp_write(addr, val);
}

static void bcm_bp_rw(BCM43455WlanState *s, uint32_t addr, uint8_t *buf,
                      size_t len, bool write)
{
    /* Bulk RAM accesses (firmware/NVRAM download, shared memory) */
    if (addr >= RAM_BASE && addr + len <= RAM_BASE + RAM_SIZE) {
        if (write) {
            memcpy(s->ram + addr - RAM_BASE, buf, len);
        } else {
            memcpy(buf, s->ram + addr - RAM_BASE, len);
        }
        return;
    }
    /* Register accesses: 32-bit words, sub-word through read-modify-write */
    while (len) {
        uint32_t a = addr & ~3, sh = (addr & 3) * 8;
        size_t n = MIN(len, 4 - (addr & 3));
        uint32_t v;

        if (write) {
            if (n == 4) {
                v = ldl_le_p(buf);
            } else {
                uint32_t mask = (n == 4 ? ~0u : ((1u << (8 * n)) - 1)) << sh;
                uint32_t nv = 0;
                size_t i;

                for (i = 0; i < n; i++) {
                    nv |= (uint32_t)buf[i] << (sh + 8 * i);
                }
                v = (bcm_bp_read32(s, a) & ~mask) | nv;
            }
            bcm_bp_write32(s, a, v);
        } else {
            v = bcm_bp_read32(s, a);
            if (n == 4) {
                stl_le_p(buf, v);
            } else {
                size_t i;

                for (i = 0; i < n; i++) {
                    buf[i] = v >> (sh + 8 * i);
                }
            }
        }
        addr += n;
        buf += n;
        len -= n;
    }
}

/* ---------------------------------------------------------------------- */
/* SDIO function 1 registers                                               */

static uint8_t bcm_f1_misc_read(BCM43455WlanState *s, uint32_t addr)
{
    switch (addr) {
    case SBSDIO_WATERMARK:
        return s->watermark;
    case SBSDIO_DEVICE_CTL:
        return s->devctl;
    case SBSDIO_FUNC1_SBADDRLOW:
        return (s->sbaddr >> 8) & 0x80;
    case SBSDIO_FUNC1_SBADDRMID:
        return s->sbaddr >> 16;
    case SBSDIO_FUNC1_SBADDRHIGH:
        return s->sbaddr >> 24;
    case SBSDIO_FUNC1_CHIPCLKCSR:
        return s->clkcsr |
               ((s->clkcsr & SBSDIO_CSR_REQ_MASK) ? SBSDIO_AVBITS : 0);
    case SBSDIO_FUNC1_SDIOPULLUP:
        return s->pullup;
    case SBSDIO_FUNC1_MESBUSYCTRL:
        return s->mesbusyctrl;
    case SBSDIO_FUNC1_WAKEUPCTRL:
        return s->wakeupctrl;
    case SBSDIO_FUNC1_SLEEPCSR:
        /* KSO bit and "device on" status */
        return (s->sleepcsr & 1) ? 0x03 : 0x00;
    default:
        return 0;   /* frame byte counts etc. */
    }
}

static void bcm_f1_misc_write(BCM43455WlanState *s, uint32_t addr,
                              uint8_t val)
{
    switch (addr) {
    case SBSDIO_WATERMARK:
        s->watermark = val;
        break;
    case SBSDIO_DEVICE_CTL:
        s->devctl = val;
        break;
    case SBSDIO_FUNC1_SBADDRLOW:
        s->sbaddr = (s->sbaddr & 0xffff0000) | ((val & 0x80) << 8);
        break;
    case SBSDIO_FUNC1_SBADDRMID:
        s->sbaddr = (s->sbaddr & 0xff00ffff) | (val << 16);
        break;
    case SBSDIO_FUNC1_SBADDRHIGH:
        s->sbaddr = (s->sbaddr & 0x00ffffff) | (val << 24);
        break;
    case SBSDIO_FUNC1_FRAMECTRL:
        if (val & SFC_RF_TERM) {
            /* host gave up on the current rx frame */
            GByteArray *f = g_queue_pop_head(&s->rxq);

            if (f) {
                g_byte_array_free(f, true);
            }
            s->rx_off = 0;
        }
        if (val & SFC_WF_TERM) {
            g_byte_array_set_size(s->txbuf, 0);
        }
        break;
    case SBSDIO_FUNC1_CHIPCLKCSR:
        s->clkcsr = val & 0x3f;
        break;
    case SBSDIO_FUNC1_SDIOPULLUP:
        s->pullup = val;
        break;
    case SBSDIO_FUNC1_MESBUSYCTRL:
        s->mesbusyctrl = val;
        break;
    case SBSDIO_FUNC1_WAKEUPCTRL:
        s->wakeupctrl = val;
        break;
    case SBSDIO_FUNC1_SLEEPCSR:
        s->sleepcsr = val;
        break;
    default:
        break;
    }
}

/* ---------------------------------------------------------------------- */
/* SDIO backend                                                            */

static uint8_t bcm_sdio_read(void *opaque, unsigned fn, uint32_t addr)
{
    BCM43455WlanState *s = opaque;
    uint8_t v = 0;

    switch (fn) {
    case 0:     /* Broadcom vendor CCCR */
        switch (addr) {
        case 0xf0:
            return s->cardcap;
        case 0xf1:
            return s->cardctrl;
        case 0xf2:
            return s->sepint;
        }
        return 0;
    case 1:
        if (addr >= 0x10000) {
            return bcm_f1_misc_read(s, addr);
        }
        bcm_bp_rw(s, s->sbaddr + (addr & SBSDIO_SB_OFT_ADDR_MASK), &v, 1,
                  false);
        return v;
    case 2:
        bcm_f2_read(s, &v, 1);
        return v;
    }
    return 0;
}

static void bcm_sdio_write(void *opaque, unsigned fn, uint32_t addr,
                           uint8_t val)
{
    BCM43455WlanState *s = opaque;

    switch (fn) {
    case 0:
        switch (addr) {
        case 0xf0:
            s->cardcap = val;
            break;
        case 0xf1:
            s->cardctrl = val;
            break;
        case 0xf2:
            s->sepint = val;
            break;
        }
        break;
    case 1:
        if (addr >= 0x10000) {
            bcm_f1_misc_write(s, addr, val);
        } else {
            bcm_bp_rw(s, s->sbaddr + (addr & SBSDIO_SB_OFT_ADDR_MASK), &val,
                      1, true);
        }
        break;
    case 2:
        g_byte_array_append(s->txbuf, &val, 1);
        break;
    }
}

static void bcm_sdio_read_burst(void *opaque, unsigned fn, uint32_t addr,
                                bool incr, uint8_t *buf, size_t len)
{
    BCM43455WlanState *s = opaque;
    size_t i;

    if (fn == 2) {
        bcm_f2_read(s, buf, len);
        return;
    }
    if (addr < 0x10000 && incr) {
        uint32_t ofs = addr & SBSDIO_SB_OFT_ADDR_MASK;
        size_t n = MIN(len, 0x8000 - ofs);

        bcm_bp_rw(s, s->sbaddr + ofs, buf, n, false);
        memset(buf + n, 0, len - n);
        return;
    }
    for (i = 0; i < len; i++) {
        buf[i] = bcm_sdio_read(s, fn, incr ? addr + i : addr);
    }
}

static void bcm_sdio_write_burst(void *opaque, unsigned fn, uint32_t addr,
                                 bool incr, const uint8_t *buf, size_t len)
{
    BCM43455WlanState *s = opaque;
    size_t i;

    if (fn == 2) {
        if (s->f2_enabled) {
            g_byte_array_append(s->txbuf, buf, len);
        }
        return;
    }
    if (addr < 0x10000 && incr) {
        uint32_t ofs = addr & SBSDIO_SB_OFT_ADDR_MASK;
        size_t n = MIN(len, 0x8000 - ofs);

        bcm_bp_rw(s, s->sbaddr + ofs, (uint8_t *)buf, n, true);
        return;
    }
    for (i = 0; i < len; i++) {
        bcm_sdio_write(s, fn, incr ? addr + i : addr, buf[i]);
    }
}

static void bcm_sdio_burst_end(void *opaque, unsigned fn, bool write)
{
    BCM43455WlanState *s = opaque;

    if (fn != 2) {
        return;
    }
    if (write) {
        bcm_f2_write_end(s);
    } else {
        bcm_f2_read_end(s);
    }
}

static void bcm_sdio_enable(void *opaque, unsigned fn, bool on)
{
    BCM43455WlanState *s = opaque;

    trace_bcm43455_func_enable(fn, on);
    switch (fn) {
    case 0:     /* card I/O reset */
        s->f2_enabled = false;
        bcm_rxq_flush(s);
        g_byte_array_set_size(s->txbuf, 0);
        break;
    case 2:
        s->f2_enabled = on;
        bcm_rxq_flush(s);
        g_byte_array_set_size(s->txbuf, 0);
        if (on && s->fw_running) {
            /* firmware tells the host it is ready to talk */
            s->sd_tohostmailboxdata = HMB_DATA_DEVREADY |
                                      (SDPCM_PROT_VERSION << 16);
            bcm_raise(s, I_HMB_HOST_INT);
        }
        break;
    }
}

static bool bcm_sdio_ready(void *opaque, unsigned fn)
{
    BCM43455WlanState *s = opaque;

    return fn == 2 ? s->fw_running : true;
}

static const SDIOCardBackend bcm_sdio_ops = {
    .read = bcm_sdio_read,
    .write = bcm_sdio_write,
    .read_burst = bcm_sdio_read_burst,
    .write_burst = bcm_sdio_write_burst,
    .burst_end = bcm_sdio_burst_end,
    .enable = bcm_sdio_enable,
    .ready = bcm_sdio_ready,
};

/* ---------------------------------------------------------------------- */
/* Network backend                                                         */

static bool bcm_nc_can_receive(NetClientState *nc)
{
    BCM43455WlanState *s = qemu_get_nic_opaque(nc);

    return bcm43455_fw_can_receive(s);
}

static ssize_t bcm_nc_receive(NetClientState *nc, const uint8_t *buf,
                              size_t size)
{
    BCM43455WlanState *s = qemu_get_nic_opaque(nc);

    return bcm43455_fw_net_receive(s, buf, size);
}

static NetClientInfo bcm_net_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = bcm_nc_can_receive,
    .receive = bcm_nc_receive,
};

/* ---------------------------------------------------------------------- */

static void bcm_reset(DeviceState *dev)
{
    BCM43455WlanState *s = BCM43455_WLAN(dev);
    int i;

    s->cardcap = s->cardctrl = s->sepint = 0;
    s->clkcsr = 0;
    s->sleepcsr = 1;
    s->devctl = s->watermark = s->mesbusyctrl = s->wakeupctrl = 0;
    s->pullup = 0;
    s->sbaddr = CC_BASE;
    s->f2_enabled = false;
    for (i = 0; i < NUM_CORES; i++) {
        s->wrap_ioctl[i] = BCMA_IOCTL_CLK;
        s->wrap_resetctl[i] = 0;
    }
    s->cc_pmucontrol = 0;
    s->cc_chipctl_addr = 0;
    memset(s->cc_chipctl, 0, sizeof(s->cc_chipctl));
    s->cc_watchdog = 0;
    s->cr4_bankidx = 0;
    s->sd_corecontrol = 0;
    s->sd_intstatus = 0;
    s->sd_hostintmask = 0;
    s->sd_intmask = 0;
    s->sd_tosbmailbox = s->sd_tosbmailboxdata = s->sd_tohostmailboxdata = 0;
    s->rx_seq = 0;
    s->tx_seq_expect = 0;
    bcm_rxq_flush(s);
    g_byte_array_set_size(s->txbuf, 0);
    if (s->fw_running) {
        s->fw_running = false;
        bcm43455_fw_reset(s);
    }
}

static void bcm_realize(DeviceState *dev, Error **errp)
{
    BCM43455WlanState *s = BCM43455_WLAN(dev);

    if (!s->sdio) {
        error_setg(errp, "bcm43455-wlan: 'sdio' link not set");
        return;
    }
    if (!s->ssid) {
        s->ssid = g_strdup("QEMU-WiFi");
    }
    if (!s->passphrase) {
        s->passphrase = g_strdup("qemuwifi");
    }
    s->ram = g_malloc0(RAM_SIZE);
    g_queue_init(&s->rxq);
    s->txbuf = g_byte_array_new();

    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    s->nic = qemu_new_nic(&bcm_net_info, &s->conf,
                          object_get_typename(OBJECT(dev)), dev->id,
                          &dev->mem_reentrancy_guard, s);
    qemu_format_nic_info_str(qemu_get_queue(s->nic), s->conf.macaddr.a);

    sdio_card_set_backend(s->sdio, &bcm_sdio_ops, s);
    bcm43455_fw_init(s);
}

static void bcm_unrealize(DeviceState *dev)
{
    BCM43455WlanState *s = BCM43455_WLAN(dev);

    qemu_del_nic(s->nic);
    bcm_rxq_flush(s);
    g_byte_array_free(s->txbuf, true);
    g_free(s->ram);
}

static const Property bcm_properties[] = {
    DEFINE_NIC_PROPERTIES(BCM43455WlanState, conf),
    DEFINE_PROP_LINK("sdio", BCM43455WlanState, sdio, TYPE_SDIO_CARD,
                     DeviceState *),
    DEFINE_PROP_STRING("ssid", BCM43455WlanState, ssid),
    DEFINE_PROP_STRING("passphrase", BCM43455WlanState, passphrase),
    DEFINE_PROP_UINT32("channel", BCM43455WlanState, ap_channel, 6),
};

/* Firmware and SDPCM bus state are not migrated */
static const VMStateDescription vmstate_bcm = {
    .name = TYPE_BCM43455_WLAN,
    .unmigratable = 1,
};

static void bcm_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->vmsd = &vmstate_bcm;
    dc->realize = bcm_realize;
    dc->unrealize = bcm_unrealize;
    device_class_set_legacy_reset(dc, bcm_reset);
    device_class_set_props(dc, bcm_properties);
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
    dc->desc = "CYW43455 Wi-Fi (SDIO, brcmfmac)";
    dc->user_creatable = false;
}

static const TypeInfo bcm_info = {
    .name = TYPE_BCM43455_WLAN,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(BCM43455WlanState),
    .class_init = bcm_class_init,
};

static void bcm_register_types(void)
{
    type_register_static(&bcm_info);
}

type_init(bcm_register_types)

DeviceState *bcm43455_wlan_create(BusState *sdbus, Error **errp)
{
    DeviceState *card = qdev_new(TYPE_SDIO_CARD);
    DeviceState *dev;

    qdev_prop_set_uint16(card, "vendor-id", SDIO_VENDOR_BROADCOM);
    qdev_prop_set_uint16(card, "device-id", SDIO_DEVICE_4345);
    qdev_prop_set_uint8(card, "num-functions", 2);
    qdev_prop_set_uint16(card, "max-blksize1", 64);
    qdev_prop_set_uint16(card, "max-blksize2", 512);
    /* SDIO 3.0: the Pi 5 runs it at DDR50 */
    qdev_prop_set_bit(card, "uhs", true);
    if (!qdev_realize_and_unref(card, sdbus, errp)) {
        return NULL;
    }

    dev = qdev_new(TYPE_BCM43455_WLAN);
    object_property_set_link(OBJECT(dev), "sdio", OBJECT(card),
                             &error_abort);
    qemu_configure_nic_device(dev, false, "bcm43455");
    object_property_add_child(OBJECT(card), "wlan", OBJECT(dev));
    if (!qdev_realize_and_unref(dev, NULL, errp)) {
        return NULL;
    }
    qemu_register_resettable(OBJECT(dev));
    return dev;
}
