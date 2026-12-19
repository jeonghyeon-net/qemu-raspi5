/*
 * Raspberry Pi RP1 south bridge
 *
 * Copyright (c) 2026 A7om (MSI-X configuration and clock reset values,
 *                          after qemu-pi5 hw/misc/rp1.c)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * RP1 is a PCIe 2.0 x4 endpoint (1de4:0001, revision 2 = C0 silicon,
 * class 0x020000) behind the BCM2712's PCIe2 root complex. The PCI face
 * follows a capture from real hardware: PM at 0x40, PCIe endpoint at 0x70,
 * MSI-X at 0xb0 with 61 vectors (table at BAR0+0, PBA at BAR0+0x2000),
 * AER at 0x100, interrupt pin A. BAR0 is 16 KiB, BAR1 holds the 4 MiB of
 * peripherals and BAR2 the 64 KiB of shared SRAM.
 *
 * Peripherals in BAR1 (offsets as in include/dt-bindings/mfd/rp1.h):
 *   0x000000 SYSINFO      CHIP_ID 0x20001927, PLATFORM = ASIC
 *   0x008000 SYSCFG       doorbells to/from the RP1 firmware (rp1-mbox),
 *                         and the firmware itself: it answers requests in
 *                         the shared buffer at SRAM+0xff00 (rp1-fw)
 *   0x014000 RESETS       read/write storage
 *   0x018000 CLOCKS       clock manager + PLLs (clk-rp1): register file
 *                         seeded with the values the firmware leaves, PLLs
 *                         lock at once, the frequency counter is done
 *   0x030000 UART0..5     PL011
 *   0x070000 I2C0..6      DesignWare I2C
 *   0x098000 PWM0/1       rp1-pwm (rp1_pwm.c): PWM0 channels on GPIO12-15
 *                         and 18/19, PWM1 channel 3 on GPIO45 (the fan)
 *   0x0c8000 ADC          rp1-adc: four inputs and the temperature sensor
 *   0x0d0000 GPIO         IO_BANK0..2, SYS_RIO0..2, PADS_BANK0..2
 *   0x100000 ETH          Cadence GEM, PHY at MDIO address 1
 *   0x104000 ETH_CFG      read/write storage
 *   0x108000 PCIE_APBS    per-source MSI-X configuration
 *   0x04c000 SPI8, 0x050000 SPI0..7 (step 0x4000)
 *                         DesignWare APB SSI masters (SPI4 and SPI7 are
 *                         slave instances and not modelled), SSI buses
 *                         "rp1-spiN"; DMA handshakes as in rp1.h
 *   0x0a0000 I2S0..2      DesignWare I2S (I2S0 clock producer, clocked
 *                         by clk_i2s; I2S1/2 clock consumers)
 *   0x150000 XOSC         reports a stable crystal
 *   0x178000 PIO          rp1-pio (rp1_pio.c) FIFO window; the PIO itself
 *                         is driven through the firmware (feature "PIO ")
 *   0x188000 DMA          DesignWare AXI DMAC, 8 channels, 64 handshakes
 *   0x200000 USBHOST0     DWC3 / xHCI
 *   0x300000 USBHOST1     DWC3 / xHCI
 *   the rest              RAZ/WI, logged with -d unimp
 *
 * The APB peripherals have atomic register aliases: +0x1000 XOR,
 * +0x2000 SET, +0x3000 CLR within each 16 KiB block. PCIE_APBS has its
 * set/clear views at +0x800/+0xc00 instead, as Linux and Circle use it.
 *
 * Interrupts: each of the 61 sources is a level. With MSI-X enabled, an
 * enabled source (MSIX_CFG.ENABLE) sends its vector when it rises; with
 * IACK_EN set it is then held off until software writes IACK, and sent
 * again if still asserted. With MSI-X disabled, INTA is the OR of the
 * enabled, asserted sources (bare-metal code such as Circle uses this).
 *
 * RP1's own bus masters (GEM, xHCI, DMA) see a 40-bit space: PCIe
 * outbound direct mapped from 0 (the host's RAM is at PCIe
 * 0x10_0000_0000 through the root complex's inbound window), shared SRAM
 * at 0xc0_2000_0000 and the peripherals at 0xc0_4000_0000.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "qemu/main-loop.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/rp1.h"
#include "hw/pci/msix.h"
#include "hw/pci/pcie.h"
#include "hw/pci/pci_ids.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/system.h"
#include "qemu/error-report.h"
#include "hw/ssi/ssi.h"
#include "trace.h"
#include "rp1_clocks_reset.h"

#define RP1_MSIX_CAP            0xb0
#define RP1_PM_CAP              0x40
#define RP1_EXP_CAP             0x70
#define RP1_AER_CAP             0x100
#define RP1_MSIX_PBA            0x2000

/* PCIE_APBS */
#define APBS_MSIX_CFG(n)        (0x8 + 4 * (n))
#define APBS_INTSTATL           0x108
#define APBS_INTSTATH           0x10c
#define MSIX_CFG_ENABLE         BIT(0)
#define MSIX_CFG_TEST           BIT(1)
#define MSIX_CFG_IACK           BIT(2)
#define MSIX_CFG_IACK_EN        BIT(3)
#define MSIX_CFG_MASK           (MSIX_CFG_ENABLE | MSIX_CFG_TEST | \
                                 MSIX_CFG_IACK_EN)

/* SYSINFO */
#define SYSINFO_CHIP_ID         0x0
#define SYSINFO_PLATFORM        0x4
#define RP1_PLATFORM_ASIC       BIT(1)

/* SYSCFG (rp1-mailbox.c) */
#define SYSCFG_PROC_EVENTS      0x08
#define SYSCFG_HOST_EVENTS      0x0c
#define SYSCFG_HOST_EVENT_IRQ_EN 0x10
#define SYSCFG_HOST_EVENT_IRQ   0x14

/* RP1 firmware protocol (rp1-fw.c) */
#define RP1_FW_GET_FIRMWARE_VERSION 0x0001
#define RP1_FW_GET_FEATURE      0x0002
#define RP1_FW_EOPNOTSUPP       95
#define RP1_FW_EINVAL           22
#define RP1_FOURCC(a, b, c, d)  (((a) << 24) | ((b) << 16) | ((c) << 8) | (d))
#define RP1_FW_PIO_BASE         0x1000  /* op_base of feature "PIO " */

/* PWM channel outputs on GPIO pins (datasheet 3.1.1 function table) */
static const struct {
    uint8_t pwm, ch, pin, funcsel;
} rp1_pwm_pins[] = {
    { 0, 0, 12, 0 }, { 0, 1, 13, 0 }, { 0, 2, 14, 0 }, { 0, 3, 15, 0 },
    { 0, 2, 18, 3 }, { 0, 3, 19, 3 },
    { 1, 3, 45, 0 },    /* FAN_PWM (DT: pwms = <&rp1_pwm1 3 ...>) */
};

#define RP1_FAN_PWM_GPIO        45
#define RP1_FAN_TACH_GPIO       29
#define RP1_FAN_RPM_REG_CH      2       /* PWM1 CHAN2_PHASE = 0x3c */

/* CLOCKS (clk-rp1.c), offsets from the clock manager's base */
#define CLK_PLL_SYS_CS          0x08000
#define CLK_PLL_AUDIO_CS        0x0c000
#define CLK_PLL_VIDEO_CS        0x10000
#define PLL_CS_LOCK             BIT(31)
#define PLL_PWR_PD              BIT(0)
#define CLK_FC0_STATUS          0x00234
#define CLK_FC0_RESULT          0x00238
#define FC0_STATUS_DONE         BIT(4)

/* ADC (rp1-adc.c) */
#define ADC_CS                  0x00
#define ADC_RESULT              0x04
#define ADC_FCS                 0x08
#define ADC_CS_EN               BIT(0)
#define ADC_CS_TS_EN            BIT(1)
#define ADC_CS_START_ONCE       BIT(2)
#define ADC_CS_START_MANY       BIT(3)
#define ADC_CS_READY            BIT(8)
#define ADC_CS_ERR              BIT(9)
#define ADC_CS_AINSEL_SHIFT     12
#define ADC_CS_AINSEL_MASK      (7 << ADC_CS_AINSEL_SHIFT)
#define ADC_FCS_EMPTY           BIT(8)

/* XOSC */
#define XOSC_STATUS             0x04
#define XOSC_STATUS_STABLE      BIT(31)
#define XOSC_STATUS_ENABLED     BIT(12)

/* clk_i2s and the audio PLL (clk-rp1.c) */
#define RP1_XOSC_HZ             50000000ULL
#define CLK_PLL_AUDIO_FBDIV_INT 0x0c008
#define CLK_PLL_AUDIO_FBDIV_FRAC 0x0c00c
#define CLK_PLL_AUDIO_PRIM      0x0c010
#define CLK_PLL_AUDIO_SEC       0x0c014
#define CLK_I2S_CTRL            0x000b4
#define CLK_I2S_DIV_INT         0x000b8
#define CLK_CTRL_ENABLE         BIT(11)

/*
 * Instances: offset, interrupt source, DMA handshakes (TX, RX) and the
 * number of chip selects (datasheet 3.6.1); num_cs 0 = slave instance
 */
static const struct {
    hwaddr base;
    int irq;
    int dreq_tx, dreq_rx;
    unsigned num_cs;
} rp1_spi_info[RP1_NUM_SPI] = {
    { 0x050000, 19, 0x0d, 0x0c, 4 },
    { 0x054000, 20, 0x0f, 0x0e, 3 },
    { 0x058000, 21, 0x11, 0x10, 2 },
    { 0x05c000, 22, 0x13, 0x12, 2 },
    { 0x060000, 23, 0x15, 0x14, 0 },    /* SPI4: slave */
    { 0x064000, 24, 0x17, 0x16, 2 },
    { 0x068000, 54, 0x33, 0x32, 3 },
    { 0x06c000, 55, 0x35, 0x34, 0 },    /* SPI7: slave */
    { 0x04c000, 56, 0x37, 0x36, 2 },
};

/*
 * Chip-select pins on the GPIO header (datasheet 3.1.1 function table):
 * pin, function number. SPI6 and SPI8 are on bank 1/2 pins only.
 */
static const struct {
    int8_t pin;
    uint8_t funcsel;
} rp1_spi_cs_pin[RP1_NUM_SPI][RP1_SPI_MAX_CS] = {
    [0] = { { 8, 0 }, { 7, 0 }, { 3, 0 }, { 2, 0 } },
    [1] = { { 18, 0 }, { 17, 0 }, { 16, 0 }, { -1 } },
    [2] = { { 0, 8 }, { 24, 8 }, { -1 }, { -1 } },
    [3] = { { 4, 8 }, { 25, 8 }, { -1 }, { -1 } },
    [4] = { { -1 }, { -1 }, { -1 }, { -1 } },
    [5] = { { 12, 8 }, { 26, 8 }, { -1 }, { -1 } },
    [6] = { { -1 }, { -1 }, { -1 }, { -1 } },
    [7] = { { -1 }, { -1 }, { -1 }, { -1 } },
    [8] = { { -1 }, { -1 }, { -1 }, { -1 } },
};

/* I2S0..2: DMA handshakes TX, RX */
static const int rp1_i2s_dreq[RP1_NUM_I2S][2] = {
    { 0x20, 0x1f }, { 0x22, 0x21 }, { 0x24, 0x23 },
};

/* Atomic register access types, by address bits 13:12 */
enum {
    RP1_RW_NORMAL,
    RP1_RW_XOR,
    RP1_RW_SET,
    RP1_RW_CLR,
};

static uint32_t rp1_atomic(uint32_t old, uint32_t value, unsigned type)
{
    switch (type) {
    case RP1_RW_XOR:
        return old ^ value;
    case RP1_RW_SET:
        return old | value;
    case RP1_RW_CLR:
        return old & ~value;
    default:
        return value;
    }
}

/*
 * Interrupt sources
 */

static bool rp1_source_active(RP1State *s, unsigned src)
{
    return s->level[src] || (s->msix_cfg[src] & MSIX_CFG_TEST);
}

static void rp1_update_intx(RP1State *s)
{
    PCIDevice *pdev = PCI_DEVICE(s);
    bool level = false;

    if (!msix_enabled(pdev)) {
        for (unsigned i = 0; i < RP1_NUM_IRQS; i++) {
            if ((s->msix_cfg[i] & MSIX_CFG_ENABLE) && rp1_source_active(s, i)) {
                level = true;
                break;
            }
        }
    }
    if (level != s->intx) {
        s->intx = level;
        trace_rp1_intx(level);
        pci_set_irq(pdev, level);
    }
}

static void rp1_send(RP1State *s, unsigned src)
{
    PCIDevice *pdev = PCI_DEVICE(s);

    if (!msix_enabled(pdev)) {
        return;
    }
    trace_rp1_msix(src, rp1_source_active(s, src), s->msix_cfg[src]);
    msix_notify(pdev, src);
    if (s->msix_cfg[src] & MSIX_CFG_IACK_EN) {
        s->held[src] = true;
    }
}

static void rp1_source_changed(RP1State *s, unsigned src, bool was_active)
{
    bool active = rp1_source_active(s, src);

    if (active && !was_active && (s->msix_cfg[src] & MSIX_CFG_ENABLE) &&
        !s->held[src]) {
        rp1_send(s, src);
    }
    rp1_update_intx(s);
}

static void rp1_set_source(void *opaque, int src, int level)
{
    RP1State *s = RP1(opaque);
    bool was_active = rp1_source_active(s, src);

    trace_rp1_source(src, level);
    s->level[src] = level;
    rp1_source_changed(s, src, was_active);
}

static void rp1_msix_cfg_write(RP1State *s, unsigned src, uint32_t value,
                               unsigned type)
{
    bool was_active = rp1_source_active(s, src);
    uint32_t old = s->msix_cfg[src];

    s->msix_cfg[src] = rp1_atomic(old, value & MSIX_CFG_MASK, type) &
                       MSIX_CFG_MASK;
    trace_rp1_cfg(src, s->msix_cfg[src]);

    if (type != RP1_RW_CLR && (value & MSIX_CFG_IACK)) {
        s->held[src] = false;
        if (rp1_source_active(s, src) &&
            (s->msix_cfg[src] & MSIX_CFG_ENABLE)) {
            rp1_send(s, src);
        }
    } else if (!(old & MSIX_CFG_ENABLE) &&
               (s->msix_cfg[src] & MSIX_CFG_ENABLE) &&
               rp1_source_active(s, src) && !s->held[src]) {
        rp1_send(s, src);
        was_active = true;
    }
    rp1_source_changed(s, src, was_active);
}

static uint64_t rp1_apbs_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1State *s = RP1(opaque);
    hwaddr reg = addr & 0x3ff;
    uint64_t stat = 0;

    if (reg >= APBS_MSIX_CFG(0) && reg < APBS_MSIX_CFG(RP1_NUM_IRQS)) {
        return s->msix_cfg[(reg - APBS_MSIX_CFG(0)) / 4];
    }
    if (reg == APBS_INTSTATL || reg == APBS_INTSTATH) {
        for (unsigned i = 0; i < RP1_NUM_IRQS; i++) {
            if (rp1_source_active(s, i)) {
                stat |= BIT_ULL(i);
            }
        }
        return reg == APBS_INTSTATL ? (uint32_t)stat : stat >> 32;
    }
    qemu_log_mask(LOG_UNIMP, "rp1-pcie-apbs: read 0x%" HWADDR_PRIx "\n",
                  addr);
    return 0;
}

static void rp1_apbs_write(void *opaque, hwaddr addr, uint64_t value,
                           unsigned size)
{
    RP1State *s = RP1(opaque);
    hwaddr reg = addr & 0x3ff;
    unsigned type;

    /* +0x800 SET, +0xc00 CLR (Linux, Circle), or the usual APB aliases */
    switch (addr & 0x3c00) {
    case 0x0000:
        type = RP1_RW_NORMAL;
        break;
    case 0x0800:
    case 0x2000:
        type = RP1_RW_SET;
        break;
    case 0x0c00:
    case 0x3000:
        type = RP1_RW_CLR;
        break;
    case 0x1000:
        type = RP1_RW_XOR;
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "rp1-pcie-apbs: write to reserved "
                      "0x%" HWADDR_PRIx "\n", addr);
        return;
    }
    if (reg >= APBS_MSIX_CFG(0) && reg < APBS_MSIX_CFG(RP1_NUM_IRQS)) {
        rp1_msix_cfg_write(s, (reg - APBS_MSIX_CFG(0)) / 4, value, type);
        return;
    }
    qemu_log_mask(LOG_UNIMP, "rp1-pcie-apbs: write 0x%" HWADDR_PRIx
                  " = 0x%" PRIx64 "\n", addr, value);
}

static const MemoryRegionOps rp1_apbs_ops = {
    .read = rp1_apbs_read,
    .write = rp1_apbs_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * SYSINFO
 */

static uint64_t rp1_sysinfo_read(void *opaque, hwaddr addr, unsigned size)
{
    switch (addr & 0xfff) {
    case SYSINFO_CHIP_ID:
        return RP1_C0_CHIP_ID;
    case SYSINFO_PLATFORM:
        return RP1_PLATFORM_ASIC;
    }
    return 0;
}

static void rp1_sysinfo_write(void *opaque, hwaddr addr, uint64_t v,
                              unsigned size)
{
    qemu_log_mask(LOG_GUEST_ERROR, "rp1-sysinfo: write to read-only 0x%"
                  HWADDR_PRIx "\n", addr);
}

static const MemoryRegionOps rp1_sysinfo_ops = {
    .read = rp1_sysinfo_read,
    .write = rp1_sysinfo_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * SYSCFG: the host <-> RP1 firmware doorbells, and the firmware
 */

static void rp1_syscfg_update(RP1State *s)
{
    uint32_t pending = s->syscfg[SYSCFG_HOST_EVENTS / 4] &
                       s->syscfg[SYSCFG_HOST_EVENT_IRQ_EN / 4];

    rp1_set_source(s, RP1_INT_SYSCFG, pending != 0);
}

static void rp1_fw_respond(RP1State *s, const uint32_t *resp,
                           uint32_t resp_len)
{
    uint8_t *shmem = memory_region_get_ram_ptr(&s->sram) + RP1_FW_SHMEM_OFFSET;

    stl_le_p(shmem, resp_len);
    if (!(resp_len & 0x80000000)) {
        resp_len = MIN(resp_len, RP1_FW_SHMEM_SIZE - 4);
        for (unsigned i = 0; i < resp_len / 4; i++) {
            stl_le_p(shmem + 4 + 4 * i, resp[i]);
        }
    }
    memory_region_set_dirty(&s->sram, RP1_FW_SHMEM_OFFSET, RP1_FW_SHMEM_SIZE);
}

/* A deferred PIO request has completed: answer and ring the doorbell */
static void rp1_fw_pio_done(void *opaque, const uint32_t *resp, uint32_t len)
{
    RP1State *s = opaque;

    rp1_fw_respond(s, resp, len);
    s->fw_busy = false;
    s->syscfg[SYSCFG_HOST_EVENTS / 4] |= 1;
    rp1_syscfg_update(s);
    if (s->syscfg[SYSCFG_PROC_EVENTS / 4]) {
        qemu_bh_schedule(s->fw_bh);
    }
}

static void rp1_fw_bh(void *opaque)
{
    RP1State *s = RP1(opaque);
    uint8_t *shmem = memory_region_get_ram_ptr(&s->sram) + RP1_FW_SHMEM_OFFSET;
    uint32_t events = s->syscfg[SYSCFG_PROC_EVENTS / 4];
    uint32_t hdr, op, len, resp_len = 0;
    uint32_t resp[RP1_FW_SHMEM_SIZE / 4 - 1] = { 0 };

    if (!events || s->fw_busy) {
        return;
    }
    s->syscfg[SYSCFG_PROC_EVENTS / 4] = 0;

    /* Channel 0 (doorbell bit 0) is the firmware's */
    if (events & 1) {
        hdr = ldl_le_p(shmem);
        op = hdr >> 16;
        len = MIN(hdr & 0xffff, RP1_FW_SHMEM_SIZE - 4);
        trace_rp1_mbox(hdr, op);

        switch (op) {
        case RP1_FW_GET_FIRMWARE_VERSION: {
            /* The build hash of the RP1 firmware a 2026 Pi 5 has */
            static const uint32_t hash[5] = {
                0xa2e0ebda, 0x04df1820, 0xf792a7ac, 0xd4479f6f, 0x5a2130d4,
            };

            memcpy(resp, hash, sizeof(hash));
            resp_len = 20;
            break;
        }
        case RP1_FW_GET_FEATURE:
            if (len < 4) {
                resp_len = (uint32_t)-RP1_FW_EINVAL;
                break;
            }
            /* op_base 0 tells the client a feature is not supported */
            if (ldl_le_p(shmem + 4) == RP1_FOURCC('P', 'I', 'O', ' ')) {
                resp[0] = RP1_FW_PIO_BASE;
                resp[1] = RP1_PIO_FW_OP_COUNT;
            } else {
                resp[0] = 0;
                resp[1] = 0;
            }
            resp_len = 8;
            break;
        default:
            if (op >= RP1_FW_PIO_BASE &&
                op < RP1_FW_PIO_BASE + RP1_PIO_FW_OP_COUNT) {
                if (!rp1_pio_fw_call(&s->pio, op - RP1_FW_PIO_BASE,
                                     shmem + 4, len, resp, &resp_len)) {
                    /* answered later by rp1_fw_pio_done() */
                    s->fw_busy = true;
                    events &= ~1;
                }
                break;
            }
            qemu_log_mask(LOG_UNIMP, "rp1-fw: unsupported op 0x%x\n", op);
            resp_len = (uint32_t)-RP1_FW_EOPNOTSUPP;
            break;
        }
        if (events & 1) {
            rp1_fw_respond(s, resp, resp_len);
        }
    }

    /* Ring the host's doorbell(s) back */
    s->syscfg[SYSCFG_HOST_EVENTS / 4] |= events;
    rp1_syscfg_update(s);
}

static uint64_t rp1_syscfg_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1State *s = RP1(opaque);
    hwaddr reg = addr & 0xfff;

    if (reg == SYSCFG_HOST_EVENT_IRQ) {
        return s->syscfg[SYSCFG_HOST_EVENTS / 4] &
               s->syscfg[SYSCFG_HOST_EVENT_IRQ_EN / 4];
    }
    if (reg < sizeof(s->syscfg)) {
        return s->syscfg[reg / 4];
    }
    return 0;
}

static void rp1_syscfg_write(void *opaque, hwaddr addr, uint64_t value,
                             unsigned size)
{
    RP1State *s = RP1(opaque);
    hwaddr reg = addr & 0xfff;
    unsigned type = (addr >> 12) & 3;

    if (reg == SYSCFG_HOST_EVENT_IRQ || reg >= sizeof(s->syscfg)) {
        return;
    }
    s->syscfg[reg / 4] = rp1_atomic(s->syscfg[reg / 4], value, type);
    switch (reg) {
    case SYSCFG_PROC_EVENTS:
        if (s->syscfg[reg / 4]) {
            qemu_bh_schedule(s->fw_bh);
        }
        break;
    case SYSCFG_HOST_EVENTS:
    case SYSCFG_HOST_EVENT_IRQ_EN:
        rp1_syscfg_update(s);
        break;
    }
}

static const MemoryRegionOps rp1_syscfg_ops = {
    .read = rp1_syscfg_read,
    .write = rp1_syscfg_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * CLOCKS: clocks_main, clocks_video and the three PLLs, each a 16 KiB
 * block with atomic aliases
 */

/*
 * clk_i2s, as clk-rp1.c computes it: AUXSRC 0 = xosc, 1 = pll_audio
 * (core / (PRIM.DIV1 * PRIM.DIV2)), 2 = pll_audio_sec (core / SEC.DIV),
 * divided by DIV_INT (0 = 65536). The GPCLK sources are not modelled.
 */
static uint64_t rp1_i2s_clock_rate(RP1State *s)
{
    uint32_t ctrl = s->clk[CLK_I2S_CTRL / 4];
    uint32_t div = s->clk[CLK_I2S_DIV_INT / 4] & 0xff;
    uint32_t prim = s->clk[CLK_PLL_AUDIO_PRIM / 4];
    uint32_t sec = s->clk[CLK_PLL_AUDIO_SEC / 4];
    uint64_t core, parent;
    unsigned d1, d2, ds;

    if (!(ctrl & CLK_CTRL_ENABLE)) {
        return 0;
    }
    core = (RP1_XOSC_HZ *
            (((uint64_t)s->clk[CLK_PLL_AUDIO_FBDIV_INT / 4] << 24) +
             (s->clk[CLK_PLL_AUDIO_FBDIV_FRAC / 4] & 0xffffff)) +
            (1 << 23)) >> 24;
    switch (extract32(ctrl, 5, 5)) {
    case 0:
        parent = RP1_XOSC_HZ;
        break;
    case 1:
        d1 = extract32(prim, 16, 3);
        d2 = extract32(prim, 12, 3);
        parent = d1 && d2 ? core / (d1 * d2) : 0;
        break;
    case 2:
        ds = extract32(sec, 8, 5);
        parent = ds ? core / ds : 0;
        break;
    default:
        return 0;
    }
    return parent / (div ? div : 65536);
}

static void rp1_update_i2s_clock(RP1State *s)
{
    uint64_t hz = rp1_i2s_clock_rate(s);

    if (hz != s->i2s_sclk) {
        s->i2s_sclk = hz;
        dw_i2s_set_sclk_freq(&s->i2s[0], hz);
    }
}

static hwaddr rp1_clk_reg(hwaddr addr)
{
    return addr & ~(hwaddr)0x3000;
}

static uint64_t rp1_clk_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1State *s = RP1(opaque);
    hwaddr reg = rp1_clk_reg(addr);
    uint32_t v;

    if (reg >= RP1_CLOCKS_SIZE) {
        return 0;
    }
    v = s->clk[reg / 4];
    switch (reg) {
    case CLK_PLL_SYS_CS:
    case CLK_PLL_AUDIO_CS:
    case CLK_PLL_VIDEO_CS:
        /* Locks at once while powered */
        v &= ~PLL_CS_LOCK;
        if (!(s->clk[reg / 4 + 1] & PLL_PWR_PD)) {
            v |= PLL_CS_LOCK;
        }
        break;
    case CLK_FC0_STATUS:
        v = FC0_STATUS_DONE;
        break;
    }
    return v;
}

static void rp1_clk_write(void *opaque, hwaddr addr, uint64_t value,
                          unsigned size)
{
    RP1State *s = RP1(opaque);
    hwaddr reg = rp1_clk_reg(addr);

    if (reg >= RP1_CLOCKS_SIZE) {
        return;
    }
    s->clk[reg / 4] = rp1_atomic(s->clk[reg / 4], value, (addr >> 12) & 3);
    rp1_update_i2s_clock(s);
}

static const MemoryRegionOps rp1_clk_ops = {
    .read = rp1_clk_read,
    .write = rp1_clk_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * ADC: single conversions complete at once. Inputs 0-3 read ~0 V
 * (nothing on the fan connector's tach etc.), input 4 is the
 * temperature sensor: 0x340 is ~45 C with the 3.3 V reference.
 */

static uint32_t rp1_adc_sample(unsigned ch)
{
    static const uint16_t value[8] = { 0, 0, 0, 0, 0x340, 0, 0, 0 };

    return value[ch & 7];
}

static uint64_t rp1_adc_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1State *s = RP1(opaque);
    hwaddr reg = addr & 0xfff;

    switch (reg) {
    case ADC_CS:
        return s->adc_cs | ADC_CS_READY;
    case ADC_RESULT:
        return s->adc_result;
    case ADC_FCS:
        return s->adc_regs[reg / 4] | ADC_FCS_EMPTY;
    }
    if (reg < sizeof(s->adc_regs)) {
        return s->adc_regs[reg / 4];
    }
    return 0;
}

static void rp1_adc_write(void *opaque, hwaddr addr, uint64_t value,
                          unsigned size)
{
    RP1State *s = RP1(opaque);
    hwaddr reg = addr & 0xfff;
    unsigned type = (addr >> 12) & 3;

    switch (reg) {
    case ADC_CS:
        s->adc_cs = rp1_atomic(s->adc_cs, value, type) & ~ADC_CS_READY;
        if (s->adc_cs & (ADC_CS_START_ONCE | ADC_CS_START_MANY)) {
            s->adc_result = rp1_adc_sample(
                (s->adc_cs & ADC_CS_AINSEL_MASK) >> ADC_CS_AINSEL_SHIFT);
            s->adc_cs &= ~(ADC_CS_START_ONCE | ADC_CS_ERR);
        }
        return;
    case ADC_RESULT:
        return;
    }
    if (reg < sizeof(s->adc_regs)) {
        s->adc_regs[reg / 4] = rp1_atomic(s->adc_regs[reg / 4], value, type);
    }
}

static const MemoryRegionOps rp1_adc_ops = {
    .read = rp1_adc_read,
    .write = rp1_adc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * XOSC: the crystal oscillator is enabled and stable
 */

static uint64_t rp1_xosc_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1State *s = RP1(opaque);
    hwaddr reg = addr & 0xfff;

    if (reg == XOSC_STATUS) {
        return XOSC_STATUS_STABLE | XOSC_STATUS_ENABLED;
    }
    return reg < sizeof(s->xosc) ? s->xosc[reg / 4] : 0;
}

static void rp1_xosc_write(void *opaque, hwaddr addr, uint64_t value,
                           unsigned size)
{
    RP1State *s = RP1(opaque);
    hwaddr reg = addr & 0xfff;

    if (reg < sizeof(s->xosc)) {
        s->xosc[reg / 4] = rp1_atomic(s->xosc[reg / 4], value,
                                      (addr >> 12) & 3);
    }
}

static const MemoryRegionOps rp1_xosc_ops = {
    .read = rp1_xosc_read,
    .write = rp1_xosc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * Plain read/write storage with atomic aliases (RESETS, ETH_CFG)
 */

static uint64_t rp1_storage_read(void *opaque, hwaddr addr, unsigned size)
{
    uint32_t *regs = opaque;
    hwaddr reg = addr & 0xfff;

    return reg < 0x100 ? regs[reg / 4] : 0;
}

static void rp1_storage_write(void *opaque, hwaddr addr, uint64_t value,
                              unsigned size)
{
    uint32_t *regs = opaque;
    hwaddr reg = addr & 0xfff;

    if (reg < 0x100) {
        regs[reg / 4] = rp1_atomic(regs[reg / 4], value, (addr >> 12) & 3);
    }
}

static const MemoryRegionOps rp1_storage_ops = {
    .read = rp1_storage_read,
    .write = rp1_storage_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static const struct {
    const char *name;
    hwaddr base;
} rp1_storage_blocks[] = {
    { "rp1-resets", RP1_RESETS_BASE },
    { "rp1-eth-cfg", RP1_ETH_CFG_BASE },
};

/*
 * Public interface
 */

void rp1_map_peripheral(RP1State *s, hwaddr bar1_offset, MemoryRegion *mr,
                        int priority)
{
    memory_region_add_subregion_overlap(&s->bar1, bar1_offset, mr, priority);
}

qemu_irq rp1_get_source_irq(RP1State *s, int source)
{
    assert(source >= 0 && source < RP1_NUM_IRQS);
    return qdev_get_gpio_in_named(DEVICE(s), "rp1-irq", source);
}

MemoryRegion *rp1_get_dma_mr(RP1State *s)
{
    return &s->dma_root;
}

DWApbSSIState *rp1_get_spi(RP1State *s, int n)
{
    if (n < 0 || n >= RP1_NUM_SPI || !rp1_spi_info[n].num_cs) {
        return NULL;
    }
    return &s->spi[n];
}

qemu_irq rp1_gpio_in(RP1State *s, int pin)
{
    return qdev_get_gpio_in_named(DEVICE(s), RP1_GPIO_IN_NAME, pin);
}

void rp1_gpio_connect_out(RP1State *s, int pin, qemu_irq irq)
{
    qdev_connect_gpio_out_named(DEVICE(s), RP1_GPIO_OUT_NAME, pin, irq);
}

/*
 * PCI
 */

/*
 * Bare-metal code (Circle) may leave BAR0 and BAR1 at the same address:
 * the peripherals must win, so BAR0 stops decoding while they overlap.
 */
static void rp1_update_bar_overlap(RP1State *s)
{
    PCIDevice *pdev = PCI_DEVICE(s);
    pcibus_t b0 = pdev->io_regions[0].addr;
    pcibus_t b1 = pdev->io_regions[1].addr;
    bool overlap = b0 != PCI_BAR_UNMAPPED && b1 != PCI_BAR_UNMAPPED &&
                   b0 < b1 + RP1_BAR1_SIZE && b1 < b0 + RP1_BAR0_SIZE;

    memory_region_set_enabled(&s->bar0, !overlap);
}

static void rp1_write_config(PCIDevice *pdev, uint32_t addr, uint32_t val,
                             int len)
{
    RP1State *s = RP1(pdev);

    pci_default_write_config(pdev, addr, val, len);
    rp1_update_bar_overlap(s);
    rp1_update_intx(s);
}

/*
 * SPI chip selects. Linux on the Pi 5 drives SPI chip selects as GPIOs
 * (cs-gpios), bare-metal code may use the controller's own CSn outputs
 * with the pin in its SPI function: a device sees the pin. The function
 * select is sampled when either source changes.
 */
static void rp1_spi_cs_update(RP1SPIChipSelect *c)
{
    bool level = c->native;

    if (c->pad_connected &&
        (c->rp1->gpio.ctrl[c->pin] & 0x1f) != c->funcsel) {
        level = c->pad;
    }
    if (level != c->level) {
        c->level = level;
        qemu_set_irq(c->out, level);
    }
}

static void rp1_spi_cs_native(void *opaque, int n, int level)
{
    RP1SPIChipSelect *c = opaque;

    c->native = level;
    rp1_spi_cs_update(c);
}

static void rp1_spi_cs_pad(void *opaque, int n, int level)
{
    RP1SPIChipSelect *c = opaque;

    c->pad = level;
    rp1_spi_cs_update(c);
}

/*
 * Once the board is complete, give every device on an "rp1-spiN" bus its
 * chip select by its "cs" index (-device sst25vf016b,bus=rp1-spi0,cs=1)
 */
static void rp1_machine_done(Notifier *n, void *opaque)
{
    RP1State *s = container_of(n, RP1State, machine_done);

    for (int i = 0; i < RP1_NUM_SPI; i++) {
        BusChild *kid;

        if (!rp1_spi_info[i].num_cs) {
            continue;
        }
        QTAILQ_FOREACH(kid, &BUS(s->spi[i].bus)->children, sibling) {
            SSIPeripheral *p = (SSIPeripheral *)
                object_dynamic_cast(OBJECT(kid->child), TYPE_SSI_PERIPHERAL);
            RP1SPIChipSelect *c;

            if (!p || p->cs_index >= rp1_spi_info[i].num_cs ||
                SSI_PERIPHERAL_GET_CLASS(p)->cs_polarity == SSI_CS_NONE) {
                continue;
            }
            c = &s->spi_cs[i][p->cs_index];
            c->out = qdev_get_gpio_in_named(DEVICE(p), SSI_GPIO_CS, 0);
            if (c->pin >= 0 && !c->pad_connected) {
                if (qdev_get_gpio_out_connector(DEVICE(&s->gpio),
                                                RP1_GPIO_OUT_NAME, c->pin)) {
                    warn_report("rp1: GPIO%d is in use, SPI%d CS%d only "
                                "follows the controller", c->pin, i,
                                p->cs_index);
                } else {
                    qdev_connect_gpio_out_named(DEVICE(&s->gpio),
                        RP1_GPIO_OUT_NAME, c->pin,
                        qemu_allocate_irq(rp1_spi_cs_pad, c, 0));
                    c->pad_connected = true;
                    c->pad = (s->gpio.pad_level >> c->pin) & 1;
                }
            }
            c->level = !c->level;       /* force an update */
            rp1_spi_cs_update(c);
        }
    }
}

/*
 * PWM outputs on the pads
 */
static void rp1_pwm_out(void *opaque, int n, int level)
{
    RP1State *s = opaque;

    for (int i = 0; i < ARRAY_SIZE(rp1_pwm_pins); i++) {
        if (rp1_pwm_pins[i].pwm * RP1_PWM_NUM_CHANNELS +
            rp1_pwm_pins[i].ch == n) {
            uint64_t bit = BIT_ULL(rp1_pwm_pins[i].pin);

            rp1_gpio_set_peri(&s->gpio, rp1_pwm_pins[i].funcsel, bit,
                              level ? bit : 0, bit);
        }
    }
}

/*
 * The fan: how hard the board drives it (the PWM line is inverted on the
 * board, so the fan runs while GPIO45 is low; an undriven, pulled-down
 * pin runs it at full speed), in 1/65536
 */
static uint32_t rp1_fan_drive(RP1State *s)
{
    if ((s->gpio.ctrl[RP1_FAN_PWM_GPIO] & 0x1f) == 0 &&
        !(s->gpio.pads[RP1_FAN_PWM_GPIO] & BIT(7) /* OD */)) {
        /* a disabled channel outputs its INVERT level: high stops the fan */
        return 65536 - rp1_pwm_high_fraction(&s->pwm[1], 3);
    }
    return (s->gpio.pad_level >> RP1_FAN_PWM_GPIO) & 1 ? 0 : 65536;
}

#define RP1_FAN_PERIOD_NS       (100 * SCALE_MS)

/*
 * The Active Cooler's speed against its drive, both in 1/65536 of full:
 * as a Pi 5 measured it with a bare-metal fan test and pwm-fan (levels 75,
 * 125, 175 and 250 of 255 settle at 3210, 5550, 7330 and 9640 rpm), and a
 * guess below level 75. It stops under a tenth of full drive.
 */
static const struct {
    uint32_t drive, speed;
} rp1_fan_curve[] = {
    { 6554, 6554 }, { 19275, 21822 }, { 32125, 37730 }, { 44975, 49830 },
    { 64251, 65536 }, { 65536, 65536 },
};

static uint32_t rp1_fan_speed(uint32_t drive)
{
    int i;

    if (drive < rp1_fan_curve[0].drive) {
        return 0;
    }
    for (i = 1; i < ARRAY_SIZE(rp1_fan_curve) - 1 &&
                drive > rp1_fan_curve[i].drive; i++) {
        /* find the segment */
    }
    return rp1_fan_curve[i - 1].speed +
           (int64_t)(rp1_fan_curve[i].speed - rp1_fan_curve[i - 1].speed) *
           (int64_t)(MIN(drive, 65536) - rp1_fan_curve[i - 1].drive) /
           (int64_t)(rp1_fan_curve[i].drive - rp1_fan_curve[i - 1].drive);
}

static void rp1_tach_tick(void *opaque)
{
    RP1State *s = opaque;

    if (!s->fan_rpm) {
        return;
    }
    s->fan_tach = !s->fan_tach;
    if (!s->fan_tach) {
        s->fan_pulses++;
    }
    qemu_set_irq(rp1_gpio_in(s, RP1_FAN_TACH_GPIO), s->fan_tach);
    /* two pulses a turn: an edge every 15 / rpm seconds */
    s->tach_next += 15 * NANOSECONDS_PER_SECOND / s->fan_rpm;
    s->tach_next = MAX(s->tach_next,
                       qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - SCALE_MS);
    timer_mod(s->tach_timer, s->tach_next);
}

static void rp1_fan_tick(void *opaque)
{
    RP1State *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint32_t drive = rp1_fan_drive(s);
    int64_t avg = s->fan_drive_avg;
    int64_t target = (int64_t)s->fan_max_rpm * rp1_fan_speed(drive) / 65536;
    int64_t delta;
    bool was_stopped = !s->fan_rpm;

    /*
     * A step in the drive takes the rotor most of the way in about a
     * second, the last 9 % of the change over the next 15 s or so (from
     * stopped to full: 8790, 9000 after 6 s, 9550 rpm after 30 s; from
     * level 250 to 175: 7590 rpm, then slowly down to 7300)
     */
    target += target * (avg - drive) * 9 / 100 / 65536;
    s->fan_drive_avg = avg + (drive - avg) / 150;
    delta = target - s->fan_rpm;

    /* spin up/down with a time constant of about 0.8 s */
    s->fan_rpm = (delta > -8 && delta < 8) ? target : s->fan_rpm + delta / 8;
    if (s->fan_rpm && was_stopped) {
        s->tach_next = now + 15 * NANOSECONDS_PER_SECOND / s->fan_rpm;
        timer_mod(s->tach_timer, s->tach_next);
    }

    /* the firmware's tach measurement, once a second */
    if (now - s->fan_window_start >= NANOSECONDS_PER_SECOND) {
        s->fan_measured_rpm = (uint64_t)s->fan_pulses * 30 *
                              NANOSECONDS_PER_SECOND /
                              (now - s->fan_window_start);
        s->pwm[1].ch[RP1_FAN_RPM_REG_CH].phase = s->fan_measured_rpm;
        trace_rp1_fan(drive, s->fan_rpm, s->fan_measured_rpm);
        s->fan_pulses = 0;
        s->fan_window_start = now;
    }
    timer_mod(s->fan_timer, now + RP1_FAN_PERIOD_NS);
}

static void rp1_connect_dreq(RP1State *s, DeviceState *dev,
                             const char *name, int hs)
{
    qdev_connect_gpio_out_named(dev, name, 0,
        qdev_get_gpio_in_named(DEVICE(&s->dmac), DW_AXI_DMAC_DREQ, hs));
}

static bool rp1_realize_children(RP1State *s, Error **errp)
{
    DeviceState *gem = DEVICE(&s->gem);
    SysBusDevice *sbd;
    int i;

    /* Background: everything not modelled reads as zero */
    qdev_prop_set_string(DEVICE(&s->periph), "name", "rp1-periph");
    qdev_prop_set_uint64(DEVICE(&s->periph), "size", RP1_BAR1_SIZE);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->periph), errp)) {
        return false;
    }
    memory_region_add_subregion_overlap(&s->bar1, 0,
        sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->periph), 0), -1000);

    for (i = 0; i < RP1_NUM_UARTS; i++) {
        sbd = SYS_BUS_DEVICE(&s->uart[i]);
        if (!sysbus_realize(sbd, errp)) {
            return false;
        }
        rp1_map_peripheral(s, RP1_UART_BASE(i),
                           sysbus_mmio_get_region(sbd, 0), 0);
        sysbus_connect_irq(sbd, 0, rp1_get_source_irq(s, RP1_INT_UART(i)));
    }

    for (i = 0; i < RP1_NUM_I2C; i++) {
        sbd = SYS_BUS_DEVICE(&s->i2c[i]);
        if (!sysbus_realize(sbd, errp)) {
            return false;
        }
        rp1_map_peripheral(s, RP1_I2C_BASE(i),
                           sysbus_mmio_get_region(sbd, 0), 0);
        sysbus_connect_irq(sbd, 0, rp1_get_source_irq(s, RP1_INT_I2C(i)));
        /*
         * designware-i2c names every bus "i2c-bus"; give them unique,
         * predictable names so that -device ...,bus=rp1-i2cN works.
         */
        g_free(BUS(s->i2c[i].bus)->name);
        BUS(s->i2c[i].bus)->name = g_strdup_printf("rp1-i2c%d", i);
    }

    /*
     * Ethernet: GEM revision 0x00070109, with a BCM54213PE at MDIO
     * address 1 on the real board, and a 1588 time stamp unit clocked by
     * clk_eth_tsu, which Linux leaves at the 50 MHz crystal frequency
     */
    qdev_prop_set_uint32(gem, "revision", 0x00070109);
    qdev_prop_set_uint8(gem, "phy-addr", 1);
    qdev_prop_set_uint32(gem, "phy-id", 0x600d84a2);
    qdev_prop_set_bit(gem, "tsu", true);
    qdev_prop_set_uint32(gem, "tsu-clock-frequency", RP1_XOSC_HZ);
    object_property_set_link(OBJECT(gem), "dma", OBJECT(&s->dma_root),
                             &error_abort);
    sbd = SYS_BUS_DEVICE(gem);
    if (!sysbus_realize(sbd, errp)) {
        return false;
    }
    rp1_map_peripheral(s, RP1_ETH_BASE, sysbus_mmio_get_region(sbd, 0), 0);
    sysbus_connect_irq(sbd, 0, rp1_get_source_irq(s, RP1_INT_ETH));

    /* USB: two DWC3 controllers in host mode */
    for (i = 0; i < RP1_NUM_USB; i++) {
        Object *usb = OBJECT(&s->usb[i]);

        object_property_set_link(OBJECT(&s->usb[i].sysbus_xhci), "dma",
                                 OBJECT(&s->dma_root), &error_abort);
        /*
         * Each controller has one USB 3 and two USB 2 ports (one of each
         * is a connector), as xHCI 1.1 with the parameters of the DWC3
         * ("xHC0 ver: 272 HCS: 03000440 140000f1 07ff000a HCC: 0240fe6d"):
         * 64 slots, 4 interrupters, IST 1 microframe, ERST Max 15, two
         * scratchpad buffers (allocated by the driver, never used here),
         * the U1/U2 exit latencies, and 64-byte contexts, port power
         * control, light reset, LTC, SPC, SEC, CFC, 64K primary streams
         * and the extended capabilities at 0x900.  Of HCCPARAMS1 only
         * NSS=0 (secondary stream arrays) is not implemented; Linux only
         * uses linear stream arrays.
         */
        qdev_prop_set_uint32(DEVICE(&s->usb[i].sysbus_xhci), "p2", 2);
        qdev_prop_set_uint32(DEVICE(&s->usb[i].sysbus_xhci), "p3", 1);
        qdev_prop_set_uint32(DEVICE(&s->usb[i].sysbus_xhci), "hci-version",
                             0x110);
        qdev_prop_set_uint32(DEVICE(&s->usb[i].sysbus_xhci), "hcsparams2",
                             0x140000f1);
        qdev_prop_set_uint32(DEVICE(&s->usb[i].sysbus_xhci), "hcsparams3",
                             0x07ff000a);
        /* must be set explicitly: the sysbus-xhci defaults do not stick */
        qdev_prop_set_uint32(DEVICE(&s->usb[i].sysbus_xhci), "intrs", 4);
        qdev_prop_set_uint32(DEVICE(&s->usb[i].sysbus_xhci), "slots", 64);
        qdev_prop_set_uint32(DEVICE(&s->usb[i].sysbus_xhci), "context-size",
                             64);
        qdev_prop_set_uint32(DEVICE(&s->usb[i].sysbus_xhci), "max-psa-size",
                             15);
        qdev_prop_set_uint32(DEVICE(&s->usb[i].sysbus_xhci), "xecp", 0x900);
        qdev_prop_set_bit(DEVICE(&s->usb[i].sysbus_xhci),
                          "port-power-control", true);
        qdev_prop_set_bit(DEVICE(&s->usb[i].sysbus_xhci), "light-reset",
                          true);
        qdev_prop_set_bit(DEVICE(&s->usb[i].sysbus_xhci), "latency-tolerance",
                          true);
        qdev_prop_set_bit(DEVICE(&s->usb[i].sysbus_xhci),
                          "stopped-short-packet", true);
        qdev_prop_set_bit(DEVICE(&s->usb[i].sysbus_xhci), "stopped-edtla",
                          true);
        qdev_prop_set_bit(DEVICE(&s->usb[i].sysbus_xhci),
                          "contiguous-frame-id", true);
        /* DWC3 latches ERSTBA on the low write; Linux writes it hi-then-lo */
        qdev_prop_set_bit(DEVICE(&s->usb[i].sysbus_xhci), "erstba-lo-latch",
                          true);
        if (!sysbus_realize(SYS_BUS_DEVICE(usb), errp)) {
            return false;
        }
        rp1_map_peripheral(s, RP1_USB_BASE(i),
                           sysbus_mmio_get_region(SYS_BUS_DEVICE(usb), 0), 0);
        /* Linux uses interrupter 0 only, the rest stay unwired */
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->usb[i].sysbus_xhci), 0,
                           rp1_get_source_irq(s, i ? RP1_INT_USBHOST1_0
                                                   : RP1_INT_USBHOST0_0));
    }

    /* GPIO */
    sbd = SYS_BUS_DEVICE(&s->gpio);
    if (!sysbus_realize(sbd, errp)) {
        return false;
    }
    rp1_map_peripheral(s, RP1_IO_BANK_BASE, sysbus_mmio_get_region(sbd, 0), 0);
    rp1_map_peripheral(s, RP1_SYS_RIO_BASE, sysbus_mmio_get_region(sbd, 1), 0);
    rp1_map_peripheral(s, RP1_PADS_BASE, sysbus_mmio_get_region(sbd, 2), 0);
    for (i = 0; i < RP1_GPIO_NUM_BANKS; i++) {
        sysbus_connect_irq(sbd, i, rp1_get_source_irq(s, RP1_INT_IO_BANK(i)));
    }

    /* DMA controller */
    object_property_set_link(OBJECT(&s->dmac), "dma", OBJECT(&s->dma_root),
                             &error_abort);
    sbd = SYS_BUS_DEVICE(&s->dmac);
    if (!sysbus_realize(sbd, errp)) {
        return false;
    }
    rp1_map_peripheral(s, RP1_DMA_BASE, sysbus_mmio_get_region(sbd, 0), 0);
    sysbus_connect_irq(sbd, 0, rp1_get_source_irq(s, RP1_INT_DMA));

    /* I2S */
    for (i = 0; i < RP1_NUM_I2S; i++) {
        DeviceState *dev = DEVICE(&s->i2s[i]);

        qdev_prop_set_uint32(dev, "channels", i == 2 ? 2 : 4);
        qdev_prop_set_bit(dev, "clock-producer", i == 0);
        if (s->audiodev && !object_property_set_str(OBJECT(dev), "audiodev",
                                                    s->audiodev, errp)) {
            return false;
        }
        sbd = SYS_BUS_DEVICE(dev);
        if (!sysbus_realize(sbd, errp)) {
            return false;
        }
        rp1_map_peripheral(s, RP1_I2S_BASE(i), sysbus_mmio_get_region(sbd, 0),
                           0);
        sysbus_connect_irq(sbd, 0, rp1_get_source_irq(s, RP1_INT_I2S(i)));
        rp1_connect_dreq(s, dev, DW_I2S_DMA_TX_REQ, rp1_i2s_dreq[i][0]);
        rp1_connect_dreq(s, dev, DW_I2S_DMA_RX_REQ, rp1_i2s_dreq[i][1]);
    }

    /* SPI masters */
    for (i = 0; i < RP1_NUM_SPI; i++) {
        g_autofree char *bus = g_strdup_printf("rp1-spi%d", i);
        DeviceState *dev;

        if (!rp1_spi_info[i].num_cs) {
            continue;
        }
        dev = DEVICE(&s->spi[i]);
        qdev_prop_set_uint32(dev, "num-cs", rp1_spi_info[i].num_cs);
        /* IDR reads all ones on a Pi 5 (SPI0, read bare-metal) */
        qdev_prop_set_uint32(dev, "ssi-id", 0xffffffff);
        qdev_prop_set_string(dev, "bus-name", bus);
        sbd = SYS_BUS_DEVICE(dev);
        if (!sysbus_realize(sbd, errp)) {
            return false;
        }
        rp1_map_peripheral(s, rp1_spi_info[i].base,
                           sysbus_mmio_get_region(sbd, 0), 0);
        sysbus_connect_irq(sbd, 0, rp1_get_source_irq(s, rp1_spi_info[i].irq));
        for (int k = 0; k < rp1_spi_info[i].num_cs; k++) {
            RP1SPIChipSelect *c = &s->spi_cs[i][k];

            c->rp1 = s;
            c->pin = rp1_spi_cs_pin[i][k].pin;
            c->funcsel = rp1_spi_cs_pin[i][k].funcsel;
            c->native = c->pad = c->level = true;
            qdev_connect_gpio_out_named(dev, DW_APB_SSI_CS, k,
                qemu_allocate_irq(rp1_spi_cs_native, c, 0));
        }
        rp1_connect_dreq(s, dev, DW_APB_SSI_DMA_TX_REQ,
                         rp1_spi_info[i].dreq_tx);
        rp1_connect_dreq(s, dev, DW_APB_SSI_DMA_RX_REQ,
                         rp1_spi_info[i].dreq_rx);
    }

    /* PIO: its pins, IRQs (sources 50/51), DMA requests 0x38..0x3f */
    object_property_set_link(OBJECT(&s->pio), "gpio", OBJECT(&s->gpio),
                             &error_abort);
    sbd = SYS_BUS_DEVICE(&s->pio);
    if (!sysbus_realize(sbd, errp)) {
        return false;
    }
    rp1_map_peripheral(s, RP1_PIO_BASE, sysbus_mmio_get_region(sbd, 0), 0);
    for (i = 0; i < RP1_PIO_NUM_IRQ_LINES; i++) {
        sysbus_connect_irq(sbd, i, rp1_get_source_irq(s, RP1_INT_PIO(i)));
    }
    for (i = 0; i < 2 * RP1_PIO_NUM_SM; i++) {
        qdev_connect_gpio_out_named(DEVICE(&s->pio), RP1_PIO_DREQ, i,
            qdev_get_gpio_in_named(DEVICE(&s->dmac), DW_AXI_DMAC_DREQ,
                                   0x38 + i));
        qdev_connect_gpio_out_named(DEVICE(&s->pio), RP1_PIO_DREQ_SINGLE, i,
            qdev_get_gpio_in_named(DEVICE(&s->dmac), DW_AXI_DMAC_DREQ_SINGLE,
                                   0x38 + i));
    }
    rp1_pio_set_fw_callback(&s->pio, rp1_fw_pio_done, s);

    /* PWM0/1 */
    {
        qemu_irq *pwm_out = qemu_allocate_irqs(rp1_pwm_out, s,
                                               2 * RP1_PWM_NUM_CHANNELS);

        for (i = 0; i < 2; i++) {
            sbd = SYS_BUS_DEVICE(&s->pwm[i]);
            if (!sysbus_realize(sbd, errp)) {
                return false;
            }
            rp1_map_peripheral(s, i ? RP1_PWM1_BASE : RP1_PWM0_BASE,
                               sysbus_mmio_get_region(sbd, 0), 0);
            sysbus_connect_irq(sbd, 0, rp1_get_source_irq(s,
                               i ? RP1_INT_PWM1 : RP1_INT_PWM0));
            for (int k = 0; k < RP1_PWM_NUM_CHANNELS; k++) {
                qdev_connect_gpio_out_named(DEVICE(sbd), RP1_PWM_OUT, k,
                    pwm_out[i * RP1_PWM_NUM_CHANNELS + k]);
            }
        }
        /* a PWM function always drives its pin */
        for (i = 0; i < ARRAY_SIZE(rp1_pwm_pins); i++) {
            uint64_t bit = BIT_ULL(rp1_pwm_pins[i].pin);

            rp1_gpio_set_peri(&s->gpio, rp1_pwm_pins[i].funcsel, bit, 0, bit);
        }
    }
    s->fan_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, rp1_fan_tick, s);
    s->tach_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, rp1_tach_tick, s);
    return true;
}

/*
 * The Express capability as the RP1 has it: 256-byte payloads, any L0s
 * and L1 latency acceptable, no extended tags; ASPM L0s and L1 with the
 * common reference clock; completion timeout disable; no TLP prefixes
 */
static void rp1_pcie_cap_init(PCIDevice *pdev)
{
    uint8_t *exp_cap = pdev->config + pdev->exp.exp_cap;
    uint8_t *wmask = pdev->wmask + pdev->exp.exp_cap;

    pci_long_test_and_clear_mask(exp_cap + PCI_EXP_DEVCAP,
                                 PCI_EXP_DEVCAP_PAYLOAD |
                                 PCI_EXP_DEVCAP_EXT_TAG |
                                 PCI_EXP_DEVCAP_L0S | PCI_EXP_DEVCAP_L1);
    pci_long_test_and_set_mask(exp_cap + PCI_EXP_DEVCAP,
                               1 /* 256 bytes */ | PCI_EXP_DEVCAP_L0S |
                               PCI_EXP_DEVCAP_L1);
    pcie_cap_deverr_init(pdev);
    pci_word_test_and_set_mask(wmask + PCI_EXP_DEVCTL,
                               PCI_EXP_DEVCTL_PAYLOAD |
                               PCI_EXP_DEVCTL_READRQ |
                               PCI_EXP_DEVCTL_RELAX_EN);

    pci_long_test_and_clear_mask(exp_cap + PCI_EXP_LNKCAP,
                                 PCI_EXP_LNKCAP_ASPMS | PCI_EXP_LNKCAP_L0SEL |
                                 PCI_EXP_LNKCAP_L1EL);
    pci_long_test_and_set_mask(exp_cap + PCI_EXP_LNKCAP,
                               PCI_EXP_LNKCAP_ASPM_L0S |
                               PCI_EXP_LNKCAP_ASPM_L1 |
                               4 << ctz32(PCI_EXP_LNKCAP_L0SEL) |
                               1 << ctz32(PCI_EXP_LNKCAP_L1EL) |
                               BIT(22) /* ASPM optionality compliance */);
    pci_word_test_and_set_mask(wmask + PCI_EXP_LNKCTL,
                               PCI_EXP_LNKCTL_ASPMC | PCI_EXP_LNKCTL_CCC);
    pci_word_test_and_set_mask(exp_cap + PCI_EXP_LNKSTA, PCI_EXP_LNKSTA_SLC);

    pci_word_test_and_set_mask(exp_cap + PCI_EXP_DEVSTA, PCI_EXP_DEVSTA_AUXPD);
    /* the link's Data Link Layer Link Active is not reported at 5 GT/s */
    pdev->cap_present &= ~QEMU_PCIE_LNKSTA_DLLLA;

    pci_set_long(exp_cap + PCI_EXP_DEVCAP2, PCI_EXP_DEVCAP2_COMP_TMOUT_DIS);
    pci_set_word(wmask + PCI_EXP_DEVCTL2, 0);
    pci_set_long(exp_cap + PCI_EXP_LNKCAP2,
                 PCI_EXP_LNKCAP2_SLS_2_5GB | PCI_EXP_LNKCAP2_SLS_5_0GB);
}

/* Express control registers at reset: relaxed ordering, 512-byte reads */
static void rp1_pcie_cap_reset(PCIDevice *pdev)
{
    uint8_t *exp_cap = pdev->config + pdev->exp.exp_cap;

    pci_set_word(exp_cap + PCI_EXP_DEVCTL,
                 PCI_EXP_DEVCTL_RELAX_EN | PCI_EXP_DEVCTL_READRQ_512B);
    pci_word_test_and_clear_mask(exp_cap + PCI_EXP_LNKCTL,
                                 PCI_EXP_LNKCTL_ASPMC | PCI_EXP_LNKCTL_CCC);
}

static void rp1_realize(PCIDevice *pdev, Error **errp)
{
    RP1State *s = RP1(pdev);
    Object *obj = OBJECT(s);
    int i;

    pci_config_set_interrupt_pin(pdev->config, 1);

    memory_region_init(&s->bar0, obj, "rp1-bar0", RP1_BAR0_SIZE);
    memory_region_init(&s->bar1, obj, "rp1-bar1", RP1_BAR1_SIZE);
    if (!memory_region_init_ram(&s->sram, obj, "rp1-sram", RP1_BAR2_SIZE,
                                errp)) {
        return;
    }

    /* no subsystem IDs */
    pci_set_word(pdev->config + PCI_SUBSYSTEM_VENDOR_ID, 0);
    pci_set_word(pdev->config + PCI_SUBSYSTEM_ID, 0);

    /*
     * Capabilities, listed PM (0x40), Express (0x70), MSI-X (0xb0) as on
     * the chip: each one added goes to the front of the list
     */
    if (msix_init(pdev, RP1_NUM_IRQS, &s->bar0, 0, 0, &s->bar0, 0,
                  RP1_MSIX_PBA, RP1_MSIX_CAP, errp) < 0) {
        return;
    }
    for (i = 0; i < RP1_NUM_IRQS; i++) {
        msix_vector_use(pdev, i);
    }
    if (pcie_endpoint_cap_init(pdev, RP1_EXP_CAP) < 0) {
        error_setg(errp, "rp1: failed to add the PCIe capability");
        return;
    }
    pcie_cap_fill_link_ep_usp(pdev, QEMU_PCI_EXP_LNK_X4,
                              QEMU_PCI_EXP_LNK_5GT, false);
    rp1_pcie_cap_init(pdev);
    if (pci_pm_init(pdev, RP1_PM_CAP, errp) < 0) {
        return;
    }
    /* PM version 3: D1, 375 mA aux current, PME from D0, D1, D3 */
    pci_set_word(pdev->config + pdev->pm_cap + PCI_PM_PMC,
                 3 | PCI_PM_CAP_D1 | 7 << 6 | PCI_PM_CAP_PME_D0 |
                 PCI_PM_CAP_PME_D1 | PCI_PM_CAP_PME_D3hot |
                 PCI_PM_CAP_PME_D3cold);
    pci_set_word(pdev->config + pdev->pm_cap + PCI_PM_CTRL,
                 PCI_PM_CTRL_NO_SOFT_RESET);
    pci_set_word(pdev->wmask + pdev->pm_cap + PCI_PM_CTRL,
                 PCI_PM_CTRL_STATE_MASK | PCI_PM_CTRL_PME_ENABLE);
    pci_set_word(pdev->w1cmask + pdev->pm_cap + PCI_PM_CTRL,
                 PCI_PM_CTRL_PME_STATUS);
    if (pcie_aer_init(pdev, PCI_ERR_VER, RP1_AER_CAP, PCI_ERR_SIZEOF,
                      errp) < 0) {
        return;
    }
    pci_long_test_and_clear_mask(pdev->config + RP1_AER_CAP +
                                 PCI_ERR_UNCOR_MASK,
                                 PCI_ERR_UNC_TLP_PRF_BLOCKED);

    /* Register blocks */
    memory_region_init_io(&s->sysinfo_mr, obj, &rp1_sysinfo_ops, s,
                          "rp1-sysinfo", 0x4000);
    rp1_map_peripheral(s, RP1_SYSINFO_BASE, &s->sysinfo_mr, 0);
    memory_region_init_io(&s->syscfg_mr, obj, &rp1_syscfg_ops, s,
                          "rp1-syscfg", 0x4000);
    rp1_map_peripheral(s, RP1_SYSCFG_BASE, &s->syscfg_mr, 0);
    memory_region_init_io(&s->clocks_mr, obj, &rp1_clk_ops, s,
                          "rp1-clocks", 0x14000);
    rp1_map_peripheral(s, RP1_CLOCKS_BASE, &s->clocks_mr, 0);
    memory_region_init_io(&s->apbs_mr, obj, &rp1_apbs_ops, s,
                          "rp1-pcie-apbs", 0x4000);
    rp1_map_peripheral(s, RP1_PCIE_APBS_BASE, &s->apbs_mr, 0);
    memory_region_init_io(&s->adc_mr, obj, &rp1_adc_ops, s, "rp1-adc",
                          0x4000);
    rp1_map_peripheral(s, RP1_ADC_BASE, &s->adc_mr, 0);
    memory_region_init_io(&s->xosc_mr, obj, &rp1_xosc_ops, s, "rp1-xosc",
                          0x4000);
    rp1_map_peripheral(s, RP1_XOSC_BASE, &s->xosc_mr, 0);
    for (i = 0; i < ARRAY_SIZE(rp1_storage_blocks); i++) {
        memory_region_init_io(&s->storage_mr[i], obj, &rp1_storage_ops,
                              s->storage[i], rp1_storage_blocks[i].name,
                              0x4000);
        rp1_map_peripheral(s, rp1_storage_blocks[i].base, &s->storage_mr[i],
                           0);
    }

    /* RP1's own bus-master view */
    memory_region_init(&s->dma_root, obj, "rp1-dma", RP1_DMA_SPACE_SIZE);
    memory_region_init_alias(&s->dma_pcie, obj, "rp1-dma-pcie",
                             &pdev->bus_master_container_region, 0,
                             RP1_DMA_PCIE_SIZE);
    memory_region_add_subregion(&s->dma_root, 0, &s->dma_pcie);
    memory_region_init_alias(&s->dma_periph, obj, "rp1-dma-periph",
                             &s->bar1, 0, RP1_BAR1_SIZE);
    memory_region_add_subregion(&s->dma_root, RP1_DMA_PERIPH_BASE,
                                &s->dma_periph);
    memory_region_init_alias(&s->dma_sram[0], obj, "rp1-dma-sram",
                             &s->sram, 0, RP1_BAR2_SIZE);
    memory_region_add_subregion(&s->dma_root, RP1_DMA_SRAM_BASE,
                                &s->dma_sram[0]);
    memory_region_init_alias(&s->dma_sram[1], obj, "rp1-dma-sram-hi",
                             &s->sram, 0, RP1_BAR2_SIZE);
    memory_region_add_subregion(&s->dma_root,
                                RP1_DMA_PERIPH_BASE + RP1_BAR1_SIZE,
                                &s->dma_sram[1]);
    address_space_init(&s->dma_as, &s->dma_root, "rp1-dma");

    s->fw_bh = qemu_bh_new_guarded(rp1_fw_bh, s,
                                   &DEVICE(s)->mem_reentrancy_guard);

    if (!rp1_realize_children(s, errp)) {
        return;
    }
    s->machine_done.notify = rp1_machine_done;
    qemu_add_machine_init_done_notifier(&s->machine_done);

    pci_register_bar(pdev, 0, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->bar0);
    pci_register_bar(pdev, 1, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->bar1);
    pci_register_bar(pdev, 2, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->sram);
}

static void rp1_exit(PCIDevice *pdev)
{
    RP1State *s = RP1(pdev);

    qemu_bh_delete(s->fw_bh);
    timer_free(s->fan_timer);
    timer_free(s->tach_timer);
    msix_uninit(pdev, &s->bar0, &s->bar0);
}

static void rp1_reset_hold(Object *obj, ResetType type)
{
    RP1State *s = RP1(obj);

    memset(s->clk, 0, sizeof(s->clk));
    for (unsigned i = 0; i < ARRAY_SIZE(rp1_clocks_reset); i++) {
        s->clk[rp1_clocks_reset[i].offset / 4] = rp1_clocks_reset[i].value;
    }
    rp1_update_i2s_clock(s);
    memset(s->msix_cfg, 0, sizeof(s->msix_cfg));
    memset(s->held, 0, sizeof(s->held));
    memset(s->syscfg, 0, sizeof(s->syscfg));
    memset(s->xosc, 0, sizeof(s->xosc));
    memset(s->storage, 0, sizeof(s->storage));
    memset(s->adc_regs, 0, sizeof(s->adc_regs));
    s->adc_cs = 0;
    s->adc_result = 0;
    memory_region_set_enabled(&s->bar0, true);
    rp1_pcie_cap_reset(PCI_DEVICE(s));
    s->intx = false;
    s->fw_busy = false;
    pci_set_irq(PCI_DEVICE(s), 0);

    /* the fan keeps spinning across a reset: only restart the sampling */
    if (s->fan_max_rpm) {
        s->fan_window_start = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        s->fan_pulses = 0;
        timer_mod(s->fan_timer, s->fan_window_start + RP1_FAN_PERIOD_NS);
    }
}

static void rp1_init(Object *obj)
{
    RP1State *s = RP1(obj);
    int i;

    object_initialize_child(obj, "periph", &s->periph,
                            TYPE_UNIMPLEMENTED_DEVICE);
    for (i = 0; i < RP1_NUM_UARTS; i++) {
        g_autofree char *name = g_strdup_printf("uart%d", i);

        object_initialize_child(obj, name, &s->uart[i], TYPE_PL011);
    }
    for (i = 0; i < RP1_NUM_I2C; i++) {
        g_autofree char *name = g_strdup_printf("i2c%d", i);

        object_initialize_child(obj, name, &s->i2c[i], TYPE_DESIGNWARE_I2C);
    }
    object_initialize_child(obj, "eth", &s->gem, TYPE_CADENCE_GEM);
    for (i = 0; i < RP1_NUM_USB; i++) {
        g_autofree char *name = g_strdup_printf("usb%d", i);

        object_initialize_child(obj, name, &s->usb[i], TYPE_USB_DWC3);
    }
    object_initialize_child(obj, "gpio", &s->gpio, TYPE_RP1_GPIO);
    object_initialize_child(obj, "dmac", &s->dmac, TYPE_DW_AXI_DMAC);
    object_initialize_child(obj, "pio", &s->pio, TYPE_RP1_PIO);
    object_initialize_child(obj, "pwm0", &s->pwm[0], TYPE_RP1_PWM);
    object_initialize_child(obj, "pwm1", &s->pwm[1], TYPE_RP1_PWM);
    for (i = 0; i < RP1_NUM_I2S; i++) {
        g_autofree char *name = g_strdup_printf("i2s%d", i);

        object_initialize_child(obj, name, &s->i2s[i], TYPE_DW_I2S);
    }
    for (i = 0; i < RP1_NUM_SPI; i++) {
        g_autofree char *name = g_strdup_printf("spi%d", i);

        if (rp1_spi_info[i].num_cs) {
            object_initialize_child(obj, name, &s->spi[i], TYPE_DW_APB_SSI);
        }
    }

    qdev_init_gpio_in_named(DEVICE(s), rp1_set_source, "rp1-irq",
                            RP1_NUM_IRQS);
    qdev_pass_gpios(DEVICE(&s->gpio), DEVICE(s), RP1_GPIO_IN_NAME);
    qdev_pass_gpios(DEVICE(&s->gpio), DEVICE(s), RP1_GPIO_OUT_NAME);

    object_property_add_uint32_ptr(obj, "fan-rpm", &s->fan_rpm,
                                   OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "fan-measured-rpm",
                                   &s->fan_measured_rpm, OBJ_PROP_FLAG_READ);
}

static int rp1_post_load(void *opaque, int version_id)
{
    rp1_update_bar_overlap(RP1(opaque));
    return 0;
}

static const VMStateDescription vmstate_rp1 = {
    .name = TYPE_RP1,
    .version_id = 3,
    .minimum_version_id = 1,
    .post_load = rp1_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_PCI_DEVICE(parent_obj, RP1State),
        VMSTATE_MSIX(parent_obj, RP1State),
        VMSTATE_UINT32_ARRAY(msix_cfg, RP1State, RP1_NUM_IRQS),
        VMSTATE_BOOL_ARRAY(level, RP1State, RP1_NUM_IRQS),
        VMSTATE_BOOL_ARRAY(held, RP1State, RP1_NUM_IRQS),
        VMSTATE_BOOL(intx, RP1State),
        VMSTATE_UINT32_ARRAY(syscfg, RP1State, 0x40),
        VMSTATE_UINT32_ARRAY(clk, RP1State, RP1_CLOCKS_SIZE / 4),
        VMSTATE_UINT32(adc_cs, RP1State),
        VMSTATE_UINT32(adc_result, RP1State),
        VMSTATE_UINT32_ARRAY(adc_regs, RP1State, 0x30 / 4),
        VMSTATE_UINT32_ARRAY(xosc, RP1State, 0x20 / 4),
        VMSTATE_UINT64(i2s_sclk, RP1State),
        VMSTATE_UINT32_2DARRAY(storage, RP1State, 4, 0x100 / 4),
        VMSTATE_UINT32_V(fan_rpm, RP1State, 2),
        VMSTATE_UINT32_V(fan_measured_rpm, RP1State, 2),
        VMSTATE_UINT32_V(fan_drive_avg, RP1State, 3),
        VMSTATE_END_OF_LIST()
    },
};

static const Property rp1_properties[] = {
    DEFINE_PROP_STRING("audiodev", RP1State, audiodev),
    /*
     * the Raspberry Pi 5 Active Cooler's full speed (9640 rpm measured);
     * 0: nothing on the fan connector
     */
    DEFINE_PROP_UINT32("fan-max-rpm", RP1State, fan_max_rpm, 9640),
};

static void rp1_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    k->realize = rp1_realize;
    k->exit = rp1_exit;
    k->config_write = rp1_write_config;
    k->vendor_id = RP1_VENDOR_ID;
    k->device_id = RP1_DEVICE_ID;
    k->revision = RP1_REVISION;
    k->class_id = PCI_CLASS_NETWORK_ETHERNET;
    rc->phases.hold = rp1_reset_hold;
    dc->desc = "Raspberry Pi RP1 south bridge";
    dc->vmsd = &vmstate_rp1;
    device_class_set_props(dc, rp1_properties);
    /* Reason: wired up by the BCM2712 SoC (chardevs, NIC, GPIO lines) */
    dc->user_creatable = false;
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo rp1_types[] = {
    {
        .name           = TYPE_RP1,
        .parent         = TYPE_PCI_DEVICE,
        .instance_size  = sizeof(RP1State),
        .instance_init  = rp1_init,
        .class_init     = rp1_class_init,
        .interfaces     = (const InterfaceInfo[]) {
            { INTERFACE_PCIE_DEVICE },
            { }
        },
    },
};

DEFINE_TYPES(rp1_types)
