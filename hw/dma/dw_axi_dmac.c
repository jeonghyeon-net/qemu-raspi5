/*
 * Synopsys DesignWare AXI DMA Controller (DW_axi_dmac) model
 *
 * Models the controller as instantiated in the Raspberry Pi RP1 south
 * bridge ("snps,axi-dma-1.01a" at RP1 0x188000): 8 channels, 64 hardware
 * handshake interfaces (so the CFG2 channel configuration layout is used),
 * one 128-bit AXI master, block size up to 2^18 items, channel abort
 * supported, no channel locking.  The register map is the "<= 8 channels"
 * layout, where channel enable/suspend/abort all live in DMAC_CHEN.
 *
 * Supported: single block (contiguous) and linked-list multi-block
 * transfers, memory-to-memory, memory-to-peripheral, peripheral-to-memory
 * and peripheral-to-peripheral with hardware or software handshaking,
 * LLI write-back (LLI_VALID cleared), LLI_LAST, cyclic re-enable as done by
 * the Linux and Circle drivers, suspend/resume, abort, interrupt status /
 * signal enables, DMAC_RESET.
 *
 * Transfers never run inside an MMIO access: they are executed from a
 * (re-entrancy guarded) bottom half.  Hardware handshake requests are
 * level-sensitive GPIO inputs, burst ("dreq") and single ("dreq-single");
 * see dw_axi_dmac_request().
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/dma/dw_axi_dmac.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "trace.h"

/* Common registers */
#define DMAC_ID                     0x000
#define DMAC_COMPVER                0x008
#define DMAC_CFG                    0x010
#define DMAC_CHEN                   0x018
#define DMAC_CHSUSPREG              0x020
#define DMAC_CHABORTREG             0x028
#define DMAC_INTSTATUS              0x030
#define DMAC_COMMON_INTCLEAR        0x038
#define DMAC_COMMON_INTSTATUS_ENA   0x040
#define DMAC_COMMON_INTSIGNAL_ENA   0x048
#define DMAC_COMMON_INTSTATUS       0x050
#define DMAC_RESET                  0x058
#define DMAC_LOWPOWER_CFG           0x060

#define DMAC_CFG_EN                 BIT_ULL(0)
#define DMAC_CFG_INT_EN             BIT_ULL(1)

/* Channel registers, relative to 0x100 + 0x100 * n */
#define CH_BASE                     0x100
#define CH_STRIDE                   0x100
#define CH_SAR                      0x000
#define CH_DAR                      0x008
#define CH_BLOCK_TS                 0x010
#define CH_CTL                      0x018
#define CH_CFG                      0x020
#define CH_LLP                      0x028
#define CH_STATUS                   0x030
#define CH_SWHSSRC                  0x038
#define CH_SWHSDST                  0x040
#define CH_BLK_TFR_RESUMEREQ        0x048
#define CH_AXI_ID                   0x050
#define CH_AXI_QOS                  0x058
#define CH_SSTAT                    0x060
#define CH_DSTAT                    0x068
#define CH_SSTATAR                  0x070
#define CH_DSTATAR                  0x078
#define CH_INTSTATUS_ENA            0x080
#define CH_INTSTATUS                0x088
#define CH_INTSIGNAL_ENA            0x090
#define CH_INTCLEAR                 0x098

/* CH_CTL */
#define CTL_SINC                    BIT_ULL(4)      /* 1 = no increment */
#define CTL_DINC                    BIT_ULL(6)
#define CTL_SRC_TR_WIDTH(c)         extract64((c), 8, 3)
#define CTL_DST_TR_WIDTH(c)         extract64((c), 11, 3)
#define CTL_SRC_MSIZE(c)            extract64((c), 14, 4)
#define CTL_DST_MSIZE(c)            extract64((c), 18, 4)
#define CTL_IOC_BLKTFR              BIT_ULL(58)
#define CTL_LLI_LAST                BIT_ULL(62)
#define CTL_LLI_VALID               BIT_ULL(63)

/* CH_CFG */
#define CFG_SRC_MULTBLK(c)          extract64((c), 0, 2)
#define CFG_DST_MULTBLK(c)          extract64((c), 2, 2)
#define MBLK_CONTIGUOUS             0
#define MBLK_RELOAD                 1
#define MBLK_SHADOW                 2
#define MBLK_LL                     3
#define CFG_TT_FC(c)                extract64((c), 32, 3)
#define CFG_HS_SEL_SRC              BIT_ULL(35)     /* 1 = software */
#define CFG_HS_SEL_DST              BIT_ULL(36)
#define CFG_SRC_HWHS_POL            BIT_ULL(37)     /* 1 = active low */
#define CFG_DST_HWHS_POL            BIT_ULL(38)

/* CH_SWHSSRC / CH_SWHSDST */
#define SWHS_REQ                    BIT_ULL(0)
#define SWHS_REQ_WE                 BIT_ULL(1)
#define SWHS_SGLREQ                 BIT_ULL(2)
#define SWHS_SGLREQ_WE              BIT_ULL(3)
#define SWHS_LST                    BIT_ULL(4)
#define SWHS_LST_WE                 BIT_ULL(5)

/* Channel interrupt bits */
#define INT_BLOCK_TRF               BIT(0)
#define INT_DMA_TRF                 BIT(1)
#define INT_SRC_DEC_ERR             BIT(5)
#define INT_DST_DEC_ERR             BIT(6)
#define INT_SRC_SLV_ERR             BIT(7)
#define INT_DST_SLV_ERR             BIT(8)
#define INT_LLI_RD_DEC_ERR          BIT(9)
#define INT_LLI_WR_DEC_ERR          BIT(10)
#define INT_LLI_RD_SLV_ERR          BIT(11)
#define INT_LLI_WR_SLV_ERR          BIT(12)
#define INT_SHADOWREG_LLI_INVALID   BIT(13)
#define INT_MULTIBLKTYPE_ERR        BIT(14)
#define INT_SUSPENDED               BIT(29)
#define INT_DISABLED                BIT(30)
#define INT_ABORTED                 BIT(31)

/* LLI layout (64 bytes, little endian) */
#define LLI_SAR                     0x00
#define LLI_DAR                     0x08
#define LLI_BLOCK_TS                0x10
#define LLI_LLP                     0x18
#define LLI_CTL                     0x20
#define LLI_SSTAT                   0x28
#define LLI_DSTAT                   0x2c
#define LLI_STATUS                  0x30
#define LLI_SIZE                    0x40

#define BLOCK_TS_MASK               MAKE_64BIT_MASK(0, 22)
#define LLP_ADDR_MASK               (~0x3fULL)

/* Transfer type / flow control */
enum {
    TT_M2M_DMAC = 0,
    TT_M2P_DMAC,
    TT_P2M_DMAC,
    TT_P2P_DMAC,
    TT_P2M_SRC,
    TT_P2P_SRC,
    TT_M2P_DST,
    TT_P2P_DST,
};

/* bytes moved per memory-to-memory step, and per bottom half run */
#define M2M_CHUNK                   (64 * KiB)
#define RUN_BUDGET                  (16 * MiB)
#define XFER_BUF                    4096

static bool dmac_cfg2(DWAxiDMACState *s)
{
    return s->num_hs > 16;
}

static unsigned ch_src_per(DWAxiDMACState *s, DWAxiDMAChannel *c)
{
    return dmac_cfg2(s) ? extract64(c->cfg, 4, 7) : extract64(c->cfg, 39, 4);
}

static unsigned ch_dst_per(DWAxiDMACState *s, DWAxiDMAChannel *c)
{
    return dmac_cfg2(s) ? extract64(c->cfg, 11, 7) : extract64(c->cfg, 44, 4);
}

static void dmac_update_irq(DWAxiDMACState *s)
{
    bool level = false;

    if (s->cfg & DMAC_CFG_INT_EN) {
        for (unsigned i = 0; i < s->num_channels; i++) {
            if (s->ch[i].intstatus & s->ch[i].intsignal_ena) {
                level = true;
            }
        }
        if (s->common_intstatus & s->common_intsignal_ena) {
            level = true;
        }
    }
    qemu_set_irq(s->irq, level);
}

static void ch_raise(DWAxiDMAChannel *c, uint32_t bits)
{
    c->intstatus |= bits & c->intstatus_ena;
}

static void ch_reset(DWAxiDMAChannel *c)
{
    memset(c, 0, sizeof(*c));
    c->intstatus_ena = 0xffffffff;
}

static void dmac_reset_regs(DWAxiDMACState *s)
{
    s->cfg = 0;
    s->common_intstatus_ena = 0;
    s->common_intsignal_ena = 0;
    s->common_intstatus = 0;
    for (unsigned i = 0; i < DW_AXI_DMAC_MAX_CHANNELS; i++) {
        ch_reset(&s->ch[i]);
    }
}

static void ch_stop(DWAxiDMACState *s, unsigned n, uint32_t bits)
{
    DWAxiDMAChannel *c = &s->ch[n];

    c->enabled = false;
    c->block_active = false;
    c->susp_req = false;
    c->susp_reported = false;
    ch_raise(c, bits);
    trace_dw_axi_dmac_stop(n, bits);
    dmac_update_irq(s);
}

static void ch_error(DWAxiDMACState *s, unsigned n, uint32_t bits)
{
    qemu_log_mask(LOG_GUEST_ERROR, "dw-axi-dmac: channel %u error 0x%08x\n",
                  n + 1, bits);
    ch_stop(s, n, bits);
}

static uint32_t memtx_err(MemTxResult r, uint32_t dec, uint32_t slv)
{
    return (r & MEMTX_DECODE_ERROR) ? dec : slv;
}

/* Load the next block into the channel.  Returns false on error. */
static bool ch_load_block(DWAxiDMACState *s, unsigned n)
{
    DWAxiDMAChannel *c = &s->ch[n];
    bool ll = CFG_SRC_MULTBLK(c->cfg) == MBLK_LL ||
              CFG_DST_MULTBLK(c->cfg) == MBLK_LL;

    if (ll) {
        uint8_t lli[LLI_SIZE];
        uint64_t addr = c->llp & LLP_ADDR_MASK;
        MemTxResult r;

        r = address_space_read(&s->dma_as, addr, MEMTXATTRS_UNSPECIFIED,
                               lli, sizeof(lli));
        if (r != MEMTX_OK) {
            ch_error(s, n, memtx_err(r, INT_LLI_RD_DEC_ERR,
                                     INT_LLI_RD_SLV_ERR));
            return false;
        }
        c->ctl = ldq_le_p(lli + LLI_CTL);
        if (!(c->ctl & CTL_LLI_VALID)) {
            ch_error(s, n, INT_SHADOWREG_LLI_INVALID);
            return false;
        }
        c->cur_lli = addr;
        c->sar = ldq_le_p(lli + LLI_SAR);
        c->dar = ldq_le_p(lli + LLI_DAR);
        c->block_ts = ldq_le_p(lli + LLI_BLOCK_TS) & BLOCK_TS_MASK;
        c->llp = ldq_le_p(lli + LLI_LLP);
    } else {
        if (CFG_SRC_MULTBLK(c->cfg) != MBLK_CONTIGUOUS ||
            CFG_DST_MULTBLK(c->cfg) != MBLK_CONTIGUOUS) {
            qemu_log_mask(LOG_UNIMP, "dw-axi-dmac: reload/shadow register "
                          "multi-block types not implemented, treating as "
                          "single block\n");
        }
        c->cur_lli = 0;
    }

    c->block_bytes = (MIN(c->block_ts, (uint64_t)s->max_block_ts - 1) + 1)
                     << CTL_SRC_TR_WIDTH(c->ctl);
    c->bytes_done = 0;
    c->status = 0;
    c->block_active = true;
    trace_dw_axi_dmac_block(n, c->sar, c->dar, c->block_bytes, c->ctl,
                            c->cfg);
    return true;
}

static MemTxResult dmac_read(DWAxiDMACState *s, uint64_t addr, bool inc,
                             unsigned width, uint8_t *buf, uint64_t len)
{
    MemTxResult r = MEMTX_OK;

    if (inc) {
        return address_space_read(&s->dma_as, addr, MEMTXATTRS_UNSPECIFIED,
                                  buf, len);
    }
    for (uint64_t off = 0; off < len && r == MEMTX_OK; off += width) {
        r = address_space_read(&s->dma_as, addr, MEMTXATTRS_UNSPECIFIED,
                               buf + off, MIN(width, len - off));
    }
    return r;
}

static MemTxResult dmac_write(DWAxiDMACState *s, uint64_t addr, bool inc,
                              unsigned width, const uint8_t *buf, uint64_t len)
{
    MemTxResult r = MEMTX_OK;

    if (inc) {
        return address_space_write(&s->dma_as, addr, MEMTXATTRS_UNSPECIFIED,
                                   buf, len);
    }
    for (uint64_t off = 0; off < len && r == MEMTX_OK; off += width) {
        r = address_space_write(&s->dma_as, addr, MEMTXATTRS_UNSPECIFIED,
                                buf + off, MIN(width, len - off));
    }
    return r;
}

/* Move @len bytes for channel @n.  Returns false on (reported) error. */
static bool ch_move(DWAxiDMACState *s, unsigned n, uint64_t len)
{
    DWAxiDMAChannel *c = &s->ch[n];
    unsigned sw = 1u << CTL_SRC_TR_WIDTH(c->ctl);
    unsigned dw = 1u << CTL_DST_TR_WIDTH(c->ctl);
    bool sinc = !(c->ctl & CTL_SINC);
    bool dinc = !(c->ctl & CTL_DINC);
    uint8_t buf[XFER_BUF + 64];

    while (len) {
        uint64_t chunk = MIN(len, XFER_BUF);
        MemTxResult r;

        r = dmac_read(s, c->sar, sinc, sw, buf, chunk);
        if (r != MEMTX_OK) {
            ch_error(s, n, memtx_err(r, INT_SRC_DEC_ERR, INT_SRC_SLV_ERR));
            return false;
        }
        r = dmac_write(s, c->dar, dinc, dw, buf, chunk);
        if (r != MEMTX_OK) {
            ch_error(s, n, memtx_err(r, INT_DST_DEC_ERR, INT_DST_SLV_ERR));
            return false;
        }
        if (sinc) {
            c->sar += chunk;
        }
        if (dinc) {
            c->dar += chunk;
        }
        c->bytes_done += chunk;
        c->status = deposit64(c->status, 0, 22,
                              c->bytes_done >> CTL_SRC_TR_WIDTH(c->ctl));
        len -= chunk;
        if (!c->enabled) {
            /* disabled/aborted by a side effect of the access */
            return false;
        }
    }
    return true;
}

static void ch_block_done(DWAxiDMACState *s, unsigned n)
{
    DWAxiDMAChannel *c = &s->ch[n];
    bool ll = c->cur_lli != 0 ||
              CFG_SRC_MULTBLK(c->cfg) == MBLK_LL ||
              CFG_DST_MULTBLK(c->cfg) == MBLK_LL;
    uint32_t bits = (c->ctl & CTL_IOC_BLKTFR) ? INT_BLOCK_TRF : 0;

    c->block_active = false;
    trace_dw_axi_dmac_block_done(n, c->sar, c->dar, c->llp);

    if (ll) {
        uint8_t wb[16];
        MemTxResult r;

        /* write back CTL with LLI_VALID cleared and the block status */
        stq_le_p(wb, c->ctl & ~CTL_LLI_VALID);
        r = address_space_write(&s->dma_as, c->cur_lli + LLI_CTL,
                                MEMTXATTRS_UNSPECIFIED, wb, 8);
        stq_le_p(wb, c->status);
        r |= address_space_write(&s->dma_as, c->cur_lli + LLI_STATUS,
                                 MEMTXATTRS_UNSPECIFIED, wb, 8);
        if (r != MEMTX_OK) {
            ch_error(s, n, bits | memtx_err(r, INT_LLI_WR_DEC_ERR,
                                            INT_LLI_WR_SLV_ERR));
            return;
        }
        if (!(c->ctl & CTL_LLI_LAST)) {
            ch_raise(c, bits);
            dmac_update_irq(s);
            return;
        }
    }
    ch_stop(s, n, bits | INT_DMA_TRF);
}

/*
 * Is the request for the source (@src) or destination side asserted?
 * @single: in the single transaction region, where a single request
 * (dma_single) is good enough
 */
static bool ch_hs_active(DWAxiDMACState *s, DWAxiDMAChannel *c, bool src,
                         bool consume, bool single, bool *is_single)
{
    bool sw = c->cfg & (src ? CFG_HS_SEL_SRC : CFG_HS_SEL_DST);

    if (sw) {
        uint64_t *reg = src ? &c->swhssrc : &c->swhsdst;
        bool req = *reg & (SWHS_REQ | SWHS_SGLREQ);

        if (req && consume) {
            *reg &= ~(SWHS_REQ | SWHS_SGLREQ);
        }
        return req;
    } else {
        unsigned hs = src ? ch_src_per(s, c) : ch_dst_per(s, c);
        bool pol = c->cfg & (src ? CFG_SRC_HWHS_POL : CFG_DST_HWHS_POL);

        if (hs >= s->num_hs) {
            return false;
        }
        if (!!(s->dreq & BIT_ULL(hs)) ^ pol) {
            return true;
        }
        if (single && (!!(s->dreq_single & BIT_ULL(hs)) ^ pol)) {
            *is_single = true;
            return true;
        }
        return false;
    }
}

static uint64_t msize_items(unsigned msize)
{
    return msize ? (2ULL << msize) : 1;
}

/*
 * Run one step (one burst, or one chunk for memory-to-memory) on channel
 * @n.  Returns true if any progress was made.
 */
static bool ch_step(DWAxiDMACState *s, unsigned n, uint64_t *moved)
{
    DWAxiDMAChannel *c = &s->ch[n];
    bool src_per, dst_per, single = false, is_single = false;
    uint64_t len, rem;

    if (!c->enabled || !(s->cfg & DMAC_CFG_EN)) {
        return false;
    }
    if (c->susp_req) {
        if (!c->susp_reported) {
            c->susp_reported = true;
            ch_raise(c, INT_SUSPENDED);
            dmac_update_irq(s);
        }
        return false;
    }
    if (!c->block_active) {
        if (!ch_load_block(s, n)) {
            return true;
        }
        if (c->block_bytes == 0) {
            ch_block_done(s, n);
            return true;
        }
    }

    switch (CFG_TT_FC(c->cfg)) {
    case TT_M2M_DMAC:
        src_per = dst_per = false;
        break;
    case TT_M2P_DMAC:
    case TT_M2P_DST:
        src_per = false;
        dst_per = true;
        break;
    case TT_P2M_DMAC:
    case TT_P2M_SRC:
        src_per = true;
        dst_per = false;
        break;
    default:
        src_per = dst_per = true;
        break;
    }

    rem = c->block_bytes - c->bytes_done;
    if (src_per) {
        uint64_t item = 1ULL << CTL_SRC_TR_WIDTH(c->ctl);

        len = msize_items(CTL_SRC_MSIZE(c->ctl)) * item;
        single = rem < len;
        if (!ch_hs_active(s, c, true, false, single, &is_single) ||
            (dst_per && !ch_hs_active(s, c, false, false, single,
                                      &is_single))) {
            return false;
        }
        ch_hs_active(s, c, true, true, single, &is_single);
        if (dst_per) {
            ch_hs_active(s, c, false, true, single, &is_single);
        }
        if (is_single) {
            len = item;
        }
    } else if (dst_per) {
        uint64_t item = 1ULL << CTL_DST_TR_WIDTH(c->ctl);

        len = msize_items(CTL_DST_MSIZE(c->ctl)) * item;
        single = rem < len;
        if (!ch_hs_active(s, c, false, false, single, &is_single)) {
            return false;
        }
        ch_hs_active(s, c, false, true, single, &is_single);
        if (is_single) {
            len = item;
        }
    } else {
        len = M2M_CHUNK;
    }
    len = MIN(len, rem);

    if (!ch_move(s, n, len)) {
        return true;
    }
    *moved += len;
    if (c->bytes_done >= c->block_bytes) {
        ch_block_done(s, n);
    }
    return true;
}

static void dmac_run(void *opaque)
{
    DWAxiDMACState *s = opaque;
    uint64_t moved = 0;
    bool progress;

    if (s->running) {
        return;
    }
    s->running = true;
    do {
        progress = false;
        for (unsigned i = 0; i < s->num_channels; i++) {
            if (ch_step(s, i, &moved)) {
                progress = true;
            }
        }
    } while (progress && moved < RUN_BUDGET);
    s->running = false;

    if (progress) {
        /* budget exhausted: yield to the main loop and continue later */
        qemu_bh_schedule(s->bh);
    }
    dmac_update_irq(s);
}

static void dmac_kick(DWAxiDMACState *s)
{
    if (!s->running) {
        qemu_bh_schedule(s->bh);
    }
}

static void dmac_dreq_set(void *opaque, int n, int level)
{
    DWAxiDMACState *s = opaque;
    uint64_t old = s->dreq;

    s->dreq = deposit64(s->dreq, n, 1, !!level);
    if (old != s->dreq) {
        trace_dw_axi_dmac_dreq(n, level);
        dmac_kick(s);
    }
}

static void dmac_dreq_single_set(void *opaque, int n, int level)
{
    DWAxiDMACState *s = opaque;
    uint64_t old = s->dreq_single;

    s->dreq_single = deposit64(s->dreq_single, n, 1, !!level);
    if (old != s->dreq_single && level) {
        dmac_kick(s);
    }
}

void dw_axi_dmac_request(DWAxiDMACState *s, unsigned hs, bool level)
{
    assert(hs < DW_AXI_DMAC_MAX_HS);
    dmac_dreq_set(s, hs, level);
}

/* ---------------------------------------------------------------------- */
/* Register access                                                        */

static void dmac_chen_write(DWAxiDMACState *s, uint64_t val, uint64_t mask)
{
    unsigned nch = s->num_channels;
    uint64_t v = val & mask;

    for (unsigned i = 0; i < nch; i++) {
        DWAxiDMAChannel *c = &s->ch[i];

        /* abort: bits 32..39, write enable 40..47 */
        if ((v & BIT_ULL(40 + i)) && (v & BIT_ULL(32 + i))) {
            if (c->enabled) {
                ch_stop(s, i, INT_ABORTED);
            }
            continue;
        }
        /* suspend: bits 16..23, write enable 24..31 */
        if (v & BIT_ULL(24 + i)) {
            bool susp = v & BIT_ULL(16 + i);

            if (c->susp_req && !susp) {
                c->susp_reported = false;
                dmac_kick(s);
            }
            c->susp_req = susp;
            if (susp) {
                dmac_kick(s);
            }
        }
        /* enable: bits 0..7, write enable 8..15 */
        if (v & BIT_ULL(8 + i)) {
            bool en = v & BIT_ULL(i);

            if (en && !c->enabled) {
                c->enabled = true;
                c->block_active = false;
                c->susp_reported = false;
                trace_dw_axi_dmac_enable(i, c->llp, c->cfg);
                dmac_kick(s);
            } else if (!en && c->enabled) {
                ch_stop(s, i, INT_DISABLED);
            }
        }
    }
}

static uint64_t dmac_chen_read(DWAxiDMACState *s)
{
    uint64_t v = 0;

    for (unsigned i = 0; i < s->num_channels; i++) {
        if (s->ch[i].enabled) {
            v |= BIT_ULL(i);
        }
        if (s->ch[i].susp_req) {
            v |= BIT_ULL(16 + i);
        }
    }
    return v;
}

static uint64_t ch_read(DWAxiDMACState *s, unsigned n, hwaddr reg)
{
    DWAxiDMAChannel *c = &s->ch[n];

    switch (reg) {
    case CH_SAR:
        return c->sar;
    case CH_DAR:
        return c->dar;
    case CH_BLOCK_TS:
        return c->block_ts;
    case CH_CTL:
        return c->ctl;
    case CH_CFG:
        return c->cfg;
    case CH_LLP:
        return c->llp;
    case CH_STATUS:
        return c->status;
    case CH_SWHSSRC:
        return c->swhssrc & (SWHS_REQ | SWHS_SGLREQ | SWHS_LST);
    case CH_SWHSDST:
        return c->swhsdst & (SWHS_REQ | SWHS_SGLREQ | SWHS_LST);
    case CH_AXI_ID:
        return c->axi_id;
    case CH_AXI_QOS:
        return c->axi_qos;
    case CH_SSTAT:
        return c->sstat;
    case CH_DSTAT:
        return c->dstat;
    case CH_SSTATAR:
        return c->sstatar;
    case CH_DSTATAR:
        return c->dstatar;
    case CH_INTSTATUS_ENA:
        return c->intstatus_ena;
    case CH_INTSTATUS:
        return c->intstatus;
    case CH_INTSIGNAL_ENA:
        return c->intsignal_ena;
    case CH_INTCLEAR:
    case CH_BLK_TFR_RESUMEREQ:
        return 0;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "dw-axi-dmac: read of unknown channel register 0x%"
                      HWADDR_PRIx "\n", reg);
        return 0;
    }
}

static uint64_t swhs_write(uint64_t old, uint64_t v)
{
    if (v & SWHS_REQ_WE) {
        old = (old & ~SWHS_REQ) | (v & SWHS_REQ);
    }
    if (v & SWHS_SGLREQ_WE) {
        old = (old & ~SWHS_SGLREQ) | (v & SWHS_SGLREQ);
    }
    if (v & SWHS_LST_WE) {
        old = (old & ~SWHS_LST) | (v & SWHS_LST);
    }
    return old;
}

static void ch_write(DWAxiDMACState *s, unsigned n, hwaddr reg,
                     uint64_t val, uint64_t mask)
{
    DWAxiDMAChannel *c = &s->ch[n];

#define MERGE(f) ((f) = ((f) & ~mask) | (val & mask))
    switch (reg) {
    case CH_SAR:
        MERGE(c->sar);
        break;
    case CH_DAR:
        MERGE(c->dar);
        break;
    case CH_BLOCK_TS:
        MERGE(c->block_ts);
        c->block_ts &= BLOCK_TS_MASK;
        break;
    case CH_CTL:
        MERGE(c->ctl);
        break;
    case CH_CFG:
        MERGE(c->cfg);
        break;
    case CH_LLP:
        MERGE(c->llp);
        break;
    case CH_SWHSSRC:
        c->swhssrc = swhs_write(c->swhssrc, val & mask);
        dmac_kick(s);
        break;
    case CH_SWHSDST:
        c->swhsdst = swhs_write(c->swhsdst, val & mask);
        dmac_kick(s);
        break;
    case CH_BLK_TFR_RESUMEREQ:
        dmac_kick(s);
        break;
    case CH_AXI_ID:
        MERGE(c->axi_id);
        break;
    case CH_AXI_QOS:
        MERGE(c->axi_qos);
        break;
    case CH_SSTATAR:
        MERGE(c->sstatar);
        break;
    case CH_DSTATAR:
        MERGE(c->dstatar);
        break;
    case CH_INTSTATUS_ENA:
        if (mask & 0xffffffff) {
            c->intstatus_ena = val;
            c->intstatus &= c->intstatus_ena;
        }
        break;
    case CH_INTSIGNAL_ENA:
        if (mask & 0xffffffff) {
            c->intsignal_ena = val;
        }
        break;
    case CH_INTCLEAR:
        if (mask & 0xffffffff) {
            c->intstatus &= ~(uint32_t)val;
        }
        break;
    case CH_STATUS:
    case CH_INTSTATUS:
    case CH_SSTAT:
    case CH_DSTAT:
        qemu_log_mask(LOG_GUEST_ERROR, "dw-axi-dmac: write to read-only "
                      "channel register 0x%" HWADDR_PRIx "\n", reg);
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "dw-axi-dmac: write to unknown channel register 0x%"
                      HWADDR_PRIx "\n", reg);
        break;
    }
#undef MERGE
    dmac_update_irq(s);
}

static uint64_t dmac_read64(DWAxiDMACState *s, hwaddr reg)
{
    uint64_t v = 0;

    if (reg >= CH_BASE) {
        unsigned n = (reg - CH_BASE) / CH_STRIDE;

        if (n < s->num_channels) {
            return ch_read(s, n, (reg - CH_BASE) % CH_STRIDE);
        }
        qemu_log_mask(LOG_GUEST_ERROR, "dw-axi-dmac: read of absent channel "
                      "register 0x%" HWADDR_PRIx "\n", reg);
        return 0;
    }

    switch (reg) {
    case DMAC_ID:
        return 0;
    case DMAC_COMPVER:
        return 0x3130322a;      /* "102*" */
    case DMAC_CFG:
        return s->cfg;
    case DMAC_CHEN:
        return dmac_chen_read(s);
    case DMAC_CHSUSPREG:
        for (unsigned i = 0; i < s->num_channels; i++) {
            if (s->ch[i].susp_req) {
                v |= BIT_ULL(i);
            }
        }
        return v;
    case DMAC_CHABORTREG:
        return 0;
    case DMAC_INTSTATUS:
        for (unsigned i = 0; i < s->num_channels; i++) {
            if (s->ch[i].intstatus) {
                v |= BIT_ULL(i);
            }
        }
        if (s->common_intstatus) {
            v |= BIT_ULL(16);
        }
        return v;
    case DMAC_COMMON_INTSTATUS_ENA:
        return s->common_intstatus_ena;
    case DMAC_COMMON_INTSIGNAL_ENA:
        return s->common_intsignal_ena;
    case DMAC_COMMON_INTSTATUS:
        return s->common_intstatus;
    case DMAC_RESET:
        return 0;               /* reset completes immediately */
    case DMAC_COMMON_INTCLEAR:
    case DMAC_LOWPOWER_CFG:
        return 0;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "dw-axi-dmac: read of unknown "
                      "register 0x%" HWADDR_PRIx "\n", reg);
        return 0;
    }
}

static void dmac_write64(DWAxiDMACState *s, hwaddr reg, uint64_t val,
                         uint64_t mask)
{
    if (reg >= CH_BASE) {
        unsigned n = (reg - CH_BASE) / CH_STRIDE;

        if (n < s->num_channels) {
            ch_write(s, n, (reg - CH_BASE) % CH_STRIDE, val, mask);
        } else {
            qemu_log_mask(LOG_GUEST_ERROR, "dw-axi-dmac: write to absent "
                          "channel register 0x%" HWADDR_PRIx "\n", reg);
        }
        return;
    }

    switch (reg) {
    case DMAC_CFG:
        s->cfg = (s->cfg & ~mask) | (val & mask);
        s->cfg &= DMAC_CFG_EN | DMAC_CFG_INT_EN;
        dmac_kick(s);
        break;
    case DMAC_CHEN:
        dmac_chen_write(s, val, mask);
        break;
    case DMAC_CHSUSPREG:
        /* 16+ channel layout: SUSP 0..15, WE 16..31 */
        for (unsigned i = 0; i < s->num_channels; i++) {
            if ((val & mask) & BIT_ULL(16 + i)) {
                dmac_chen_write(s, ((val >> i) & 1) << (16 + i) |
                                BIT_ULL(24 + i), ~0ULL);
            }
        }
        break;
    case DMAC_CHABORTREG:
        for (unsigned i = 0; i < s->num_channels; i++) {
            if (((val & mask) & BIT_ULL(16 + i)) && (val & BIT_ULL(i))) {
                dmac_chen_write(s, BIT_ULL(32 + i) | BIT_ULL(40 + i), ~0ULL);
            }
        }
        break;
    case DMAC_COMMON_INTCLEAR:
        s->common_intstatus &= ~(val & mask);
        break;
    case DMAC_COMMON_INTSTATUS_ENA:
        s->common_intstatus_ena = (s->common_intstatus_ena & ~mask) |
                                  (val & mask);
        s->common_intstatus &= s->common_intstatus_ena;
        break;
    case DMAC_COMMON_INTSIGNAL_ENA:
        s->common_intsignal_ena = (s->common_intsignal_ena & ~mask) |
                                  (val & mask);
        break;
    case DMAC_RESET:
        if (val & mask & 1) {
            trace_dw_axi_dmac_reset();
            dmac_reset_regs(s);
        }
        break;
    case DMAC_LOWPOWER_CFG:
        break;
    case DMAC_ID:
    case DMAC_COMPVER:
    case DMAC_INTSTATUS:
    case DMAC_COMMON_INTSTATUS:
        qemu_log_mask(LOG_GUEST_ERROR, "dw-axi-dmac: write to read-only "
                      "register 0x%" HWADDR_PRIx "\n", reg);
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "dw-axi-dmac: write to unknown "
                      "register 0x%" HWADDR_PRIx "\n", reg);
        break;
    }
    dmac_update_irq(s);
}

static uint64_t dmac_mmio_read(void *opaque, hwaddr addr, unsigned size)
{
    DWAxiDMACState *s = opaque;
    unsigned shift = (addr & 7) * 8;
    uint64_t v = dmac_read64(s, addr & ~7ULL) >> shift;

    if (size < 8) {
        v &= MAKE_64BIT_MASK(0, size * 8);
    }
    trace_dw_axi_dmac_read(addr, v, size);
    return v;
}

static void dmac_mmio_write(void *opaque, hwaddr addr, uint64_t val,
                            unsigned size)
{
    DWAxiDMACState *s = opaque;
    unsigned shift = (addr & 7) * 8;
    uint64_t mask = (size < 8 ? MAKE_64BIT_MASK(0, size * 8) : ~0ULL) << shift;

    trace_dw_axi_dmac_write(addr, val, size);
    dmac_write64(s, addr & ~7ULL, val << shift, mask);
}

static const MemoryRegionOps dmac_ops = {
    .read = dmac_mmio_read,
    .write = dmac_mmio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 8,
    },
    .impl = {
        .min_access_size = 4,
        .max_access_size = 8,
    },
};

static void dmac_reset_hold(Object *obj, ResetType type)
{
    DWAxiDMACState *s = DW_AXI_DMAC(obj);

    dmac_reset_regs(s);
    s->running = false;
    qemu_set_irq(s->irq, 0);
}

static void dmac_realize(DeviceState *dev, Error **errp)
{
    DWAxiDMACState *s = DW_AXI_DMAC(dev);

    if (!s->dma_mr) {
        error_setg(errp, "dw-axi-dmac: 'dma' link property not set");
        return;
    }
    if (s->num_channels == 0 || s->num_channels > DW_AXI_DMAC_MAX_CHANNELS) {
        error_setg(errp, "dw-axi-dmac: dma-channels must be 1..%d",
                   DW_AXI_DMAC_MAX_CHANNELS);
        return;
    }
    if (s->num_hs == 0 || s->num_hs > DW_AXI_DMAC_MAX_HS) {
        error_setg(errp, "dw-axi-dmac: num-handshakes must be 1..%d",
                   DW_AXI_DMAC_MAX_HS);
        return;
    }
    if (s->max_block_ts == 0 || s->max_block_ts > (1u << 22)) {
        error_setg(errp, "dw-axi-dmac: invalid max-block-ts");
        return;
    }
    address_space_init(&s->dma_as, s->dma_mr, "dw-axi-dmac");
    s->bh = qemu_bh_new_guarded(dmac_run, s, &dev->mem_reentrancy_guard);
}

static void dmac_unrealize(DeviceState *dev)
{
    DWAxiDMACState *s = DW_AXI_DMAC(dev);

    qemu_bh_delete(s->bh);
    address_space_destroy(&s->dma_as);
}

static void dmac_init(Object *obj)
{
    DWAxiDMACState *s = DW_AXI_DMAC(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &dmac_ops, s, TYPE_DW_AXI_DMAC,
                          DW_AXI_DMAC_MMIO_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    qdev_init_gpio_in_named(DEVICE(obj), dmac_dreq_set, DW_AXI_DMAC_DREQ,
                            DW_AXI_DMAC_MAX_HS);
    qdev_init_gpio_in_named(DEVICE(obj), dmac_dreq_single_set,
                            DW_AXI_DMAC_DREQ_SINGLE, DW_AXI_DMAC_MAX_HS);
}

static int dmac_post_load(void *opaque, int version_id)
{
    DWAxiDMACState *s = opaque;

    s->running = false;
    dmac_kick(s);
    return 0;
}

static const VMStateDescription vmstate_dw_axi_dmac_channel = {
    .name = "dw-axi-dmac-channel",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT64(sar, DWAxiDMAChannel),
        VMSTATE_UINT64(dar, DWAxiDMAChannel),
        VMSTATE_UINT64(block_ts, DWAxiDMAChannel),
        VMSTATE_UINT64(ctl, DWAxiDMAChannel),
        VMSTATE_UINT64(cfg, DWAxiDMAChannel),
        VMSTATE_UINT64(llp, DWAxiDMAChannel),
        VMSTATE_UINT64(status, DWAxiDMAChannel),
        VMSTATE_UINT64(swhssrc, DWAxiDMAChannel),
        VMSTATE_UINT64(swhsdst, DWAxiDMAChannel),
        VMSTATE_UINT64(axi_id, DWAxiDMAChannel),
        VMSTATE_UINT64(axi_qos, DWAxiDMAChannel),
        VMSTATE_UINT64(sstat, DWAxiDMAChannel),
        VMSTATE_UINT64(dstat, DWAxiDMAChannel),
        VMSTATE_UINT64(sstatar, DWAxiDMAChannel),
        VMSTATE_UINT64(dstatar, DWAxiDMAChannel),
        VMSTATE_UINT32(intstatus_ena, DWAxiDMAChannel),
        VMSTATE_UINT32(intstatus, DWAxiDMAChannel),
        VMSTATE_UINT32(intsignal_ena, DWAxiDMAChannel),
        VMSTATE_BOOL(enabled, DWAxiDMAChannel),
        VMSTATE_BOOL(susp_req, DWAxiDMAChannel),
        VMSTATE_BOOL(block_active, DWAxiDMAChannel),
        VMSTATE_BOOL(susp_reported, DWAxiDMAChannel),
        VMSTATE_UINT64(cur_lli, DWAxiDMAChannel),
        VMSTATE_UINT64(block_bytes, DWAxiDMAChannel),
        VMSTATE_UINT64(bytes_done, DWAxiDMAChannel),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_dw_axi_dmac = {
    .name = TYPE_DW_AXI_DMAC,
    .version_id = 2,
    .minimum_version_id = 1,
    .post_load = dmac_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT64(cfg, DWAxiDMACState),
        VMSTATE_UINT64(common_intstatus_ena, DWAxiDMACState),
        VMSTATE_UINT64(common_intsignal_ena, DWAxiDMACState),
        VMSTATE_UINT64(common_intstatus, DWAxiDMACState),
        VMSTATE_UINT64(dreq, DWAxiDMACState),
        VMSTATE_UINT64_V(dreq_single, DWAxiDMACState, 2),
        VMSTATE_STRUCT_ARRAY(ch, DWAxiDMACState, DW_AXI_DMAC_MAX_CHANNELS, 1,
                             vmstate_dw_axi_dmac_channel, DWAxiDMAChannel),
        VMSTATE_END_OF_LIST()
    }
};

static const Property dmac_properties[] = {
    DEFINE_PROP_LINK("dma", DWAxiDMACState, dma_mr, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_UINT32("dma-channels", DWAxiDMACState, num_channels, 8),
    DEFINE_PROP_UINT32("num-handshakes", DWAxiDMACState, num_hs, 64),
    DEFINE_PROP_UINT32("max-block-ts", DWAxiDMACState, max_block_ts,
                       0x40000),
};

static void dmac_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "Synopsys DesignWare AXI DMA controller";
    dc->realize = dmac_realize;
    dc->unrealize = dmac_unrealize;
    dc->vmsd = &vmstate_dw_axi_dmac;
    rc->phases.hold = dmac_reset_hold;
    device_class_set_props(dc, dmac_properties);
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo dmac_info = {
    .name = TYPE_DW_AXI_DMAC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(DWAxiDMACState),
    .instance_init = dmac_init,
    .class_init = dmac_class_init,
};

static void dmac_register_types(void)
{
    type_register_static(&dmac_info);
}

type_init(dmac_register_types)
