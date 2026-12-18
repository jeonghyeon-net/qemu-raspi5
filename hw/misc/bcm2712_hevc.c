/*
 * BCM2712 HEVC decoder ("raspberrypi,hevc-dec", "brcm,bcm2712-hevc-dec")
 *
 * The Raspberry Pi 5's stateless HEVC decoder, as driven by the kernel's
 * drivers/media/platform/raspberrypi/hevc_dec driver.  The block decodes
 * in two phases:
 *
 *  - phase 1 runs a command FIFO (RPI_CFBASE/RPI_CFNUM) of register
 *    writes that the driver builds per picture: per slice segment the
 *    bitstream window (RPI_BFBASE/BFNUM/BFCONTROL), the initial CABAC
 *    context states (0x1000), the slice "messages" (0x4000: reference
 *    lists with POCs and weights, deblocking parameters), SPS/PPS bits,
 *    scaling factors (0x2000) and the tile / WPP entry points.  The
 *    hardware entropy-decodes into PU and coefficient buffers.
 *  - phase 2 (started by writing RPI_NUMROWS) reconstructs the picture
 *    from those buffers, the reference pictures (RPI_REFYBASEn) and the
 *    collocated motion (RPI_COLBASE), writes it in Broadcom's 128-byte
 *    column ("SAND") layout and stores its own motion (RPI_MVBASE).
 *
 * The model keeps the phase-1 inputs (copying the slice data, as the
 * driver returns the bitstream buffer once phase 1 completes) under the
 * PU buffer address and performs the whole decode in phase 2, on a
 * worker thread, with a software HEVC decoder (bcm2712_hevc_dec.c).
 * The PU / coefficient buffers themselves are not written.  Interrupts
 * come from the small "intc" block (ARG_IC_ICTRL).  The block masters
 * DMA through the BCM2712 IOMMU at 0x10_0000_5100 ("iommus" in the DT),
 * whose translating view the SoC passes in the "dma" link.
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/bcm2712_hevc.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "qemu/rcu.h"
#include "bcm2712_hevc_dec.h"

/* Phase 1 registers */
#define RPI_SPS0            0
#define RPI_SPS1            4
#define RPI_PPS             8
#define RPI_SLICE           12
#define RPI_TILESTART       16
#define RPI_TILEEND         20
#define RPI_SLICESTART      24
#define RPI_MODE            28
#define RPI_QP              48
#define RPI_CONTROL         52
#define RPI_STATUS          56
#define RPI_VERSION         60
#define RPI_BFBASE          64
#define RPI_BFNUM           68
#define RPI_BFCONTROL       72
#define RPI_PUWBASE         80
#define RPI_SLICECMDS       96
#define RPI_BEGINTILEEND    100
#define RPI_TRANSFER        104
#define RPI_CFBASE          108
#define RPI_CFNUM           112
#define RPI_CFSTATUS        116
#define RPI_PROB            0x1000
#define RPI_SCALING         0x2000
#define RPI_SLICEMSG        0x4000

/* Phase 2 registers */
#define RPI_PURBASE         0x8000
#define RPI_NUMROWS         0x8010
#define RPI_CONFIG2         0x8014
#define RPI_OUTYBASE        0x8018
#define RPI_OUTYSTRIDE      0x801c
#define RPI_OUTCBASE        0x8020
#define RPI_OUTCSTRIDE      0x8024
#define RPI_STATUS2         0x8028
#define RPI_FRAMESIZE       0x802c
#define RPI_MVBASE          0x8030
#define RPI_MVSTRIDE        0x8034
#define RPI_COLBASE         0x8038
#define RPI_COLSTRIDE       0x803c
#define RPI_CURRPOC         0x8040
#define RPI_REFYBASE0       0x9000
#define RPI_REFYSTRIDE0     0x9004
#define RPI_REFCBASE0       0x9008
#define RPI_REFCSTRIDE0     0x900c

#define HEVC_VERSION        0x202

/* ARG_IC_ICTRL */
#define ICTRL_ACTIVE1_INT   BIT(0)
#define ICTRL_ACTIVE1_EN    BIT(2)
#define ICTRL_ACTIVE2_INT   BIT(4)
#define ICTRL_ACTIVE2_EN    BIT(6)
#define ICTRL_W1C           (BIT(0) | BIT(4) | BIT(21) | BIT(25) | BIT(29))
#define ICTRL_RESET         (ICTRL_ACTIVE1_EN | ICTRL_ACTIVE2_EN)

#define MAX_SEGS            600
#define MAX_MSGS            256
#define MAX_JOB_DATA        (64 * MiB)  /* slice data per picture */

typedef struct HevcSeg {
    HevcdSliceParams p;
    uint8_t *data;
    uint16_t msgs[MAX_MSGS];
    int nmsgs;
    uint32_t sps0, sps1, pps, slice_reg, slicestart;
    int qp_reg;                 /* -1: not written */
    bool got_slice, got_ctrl;
} HevcSeg;

struct BCM2712HevcJob {
    uint32_t pu_base;           /* key: RPI_PUWBASE at phase 1 */
    HevcSeg *segs;
    int nsegs;
    uint8_t scaling[HEVCD_SCALING_SIZE];
    bool wpp;
    uint32_t tile_x_starts[HEVCD_MAX_TILE_COLS + 1];
    uint32_t tile_y_starts[HEVCD_MAX_TILE_ROWS + 1];
    int ntx, nty;
    size_t loaded;              /* slice data bytes copied */
    /* phase 2 register snapshot */
    uint32_t p2[0x50 / 4];
    uint32_t refy[HEVCD_MAX_DPB], refc[HEVCD_MAX_DPB];
    uint32_t refys[HEVCD_MAX_DPB], refcs[HEVCD_MAX_DPB];
};

/* ------------------------------------------------------------------ */
/* DMA through the IOMMU */

/*
 * DMA as the block masters it, through iommu2 (the glue model's
 * translating view).  Only RAM is accessed: phase 2 runs without the BQL,
 * and an access reaching an MMIO region (which takes the BQL) could
 * deadlock against a vCPU waiting for the worker.
 */
static bool hevc_dma(BCM2712HevcState *s, uint64_t addr, void *buf,
                     size_t len, bool write)
{
    MemTxAttrs attrs = MEMTXATTRS_UNSPECIFIED;
    uint8_t *p = buf;
    bool ok = true;

    while (len) {
        size_t chunk = MIN(len, 0x1000 - (addr & 0xfff));
        bool good = false;

        WITH_RCU_READ_LOCK_GUARD() {
            hwaddr xlat, l = chunk;
            MemoryRegion *mr = address_space_translate(&s->dma_as, addr, &xlat,
                                                       &l, write, attrs);

            if (l >= chunk && memory_access_is_direct(mr, write, attrs)) {
                good = address_space_rw(&s->dma_as, addr, attrs, p, chunk,
                                        write) == MEMTX_OK;
            }
        }
        if (!good) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "bcm2712-hevc: bad DMA address 0x%" PRIx64 "\n",
                          addr);
            ok = false;
            if (!write) {
                memset(p, 0, chunk);
            }
        }
        addr += chunk;
        p += chunk;
        len -= chunk;
    }
    return ok;
}

static inline uint64_t vc_addr(uint32_t v)
{
    return (uint64_t)v << 6;
}

/* ------------------------------------------------------------------ */
/* Interrupts */

static void hevc_update_irq(BCM2712HevcState *s)
{
    bool l = ((s->ictrl & ICTRL_ACTIVE1_INT) &&
              (s->ictrl & ICTRL_ACTIVE1_EN)) ||
             ((s->ictrl & ICTRL_ACTIVE2_INT) &&
              (s->ictrl & ICTRL_ACTIVE2_EN));

    qemu_set_irq(s->irq, l);
}

static void hevc_raise(BCM2712HevcState *s, uint32_t intbit, uint32_t en)
{
    if (s->ictrl & en) {
        s->ictrl |= intbit;
    }
    hevc_update_irq(s);
}

/* ------------------------------------------------------------------ */
/* Phase 1: interpret the command FIFO */

static void job_free(BCM2712HevcJob *j)
{
    if (!j) {
        return;
    }
    for (int i = 0; i < j->nsegs; i++) {
        g_free(j->segs[i].data);
    }
    g_free(j->segs);
    g_free(j);
}

static void add_unique(uint32_t *arr, int *n, int max, uint32_t v)
{
    for (int i = 0; i < *n; i++) {
        if (arr[i] == v) {
            return;
        }
    }
    if (*n < max) {
        arr[(*n)++] = v;
    }
}

/* Copy the slice data, dropping emulation prevention bytes */
static void load_bitstream(BCM2712HevcState *s, BCM2712HevcJob *j,
                           HevcSeg *seg, uint64_t addr, uint32_t len, bool emu)
{
    g_autofree uint8_t *raw = NULL;
    uint8_t *d;
    size_t n = 0;
    int zeros = 0;

    /* bound what a guest can make us allocate */
    len = MIN(len, MAX_JOB_DATA - j->loaded);
    j->loaded += len;
    raw = g_malloc(len);
    hevc_dma(s, addr, raw, len, false);
    d = g_malloc(len + 8);
    for (uint32_t i = 0; i < len; i++) {
        if (emu && zeros >= 2 && raw[i] == 3) {
            zeros = 0;
            continue;
        }
        zeros = raw[i] ? 0 : zeros + 1;
        d[n++] = raw[i];
    }
    memset(d + n, 0, 8);
    g_free(seg->data);
    seg->data = d;
    seg->p.data = d;
    seg->p.size = n;
}

static BCM2712HevcJob *parse_commands(BCM2712HevcState *s, uint64_t addr,
                                      uint32_t num)
{
    BCM2712HevcJob *j = g_new0(BCM2712HevcJob, 1);
    g_autofree uint64_t *cmds = g_new(uint64_t, MAX(num, 1));
    HevcSeg *cur = NULL;
    uint32_t bfbase = 0, bfnum = 0;

    j->segs = g_new0(HevcSeg, MAX_SEGS);
    hevc_dma(s, addr, cmds, (size_t)num * 8, false);
    for (uint32_t i = 0; i < num; i++) {
        uint64_t c = le64_to_cpu(cmds[i]);
        uint32_t reg = c & 0xffff, val = c >> 32;

        if (reg >= RPI_PROB && reg < RPI_PROB + 160) {
            if (cur) {
                int o = reg - RPI_PROB;

                for (int b = 0; b < 4 && o + b < HEVCD_NUM_CTX; b++) {
                    cur->p.init[o + b] = val >> (8 * b);
                }
                cur->p.has_init = true;
            }
            continue;
        }
        if (reg >= RPI_SCALING && reg < RPI_SCALING + HEVCD_SCALING_SIZE) {
            int o = reg - RPI_SCALING;

            for (int b = 0; b < 4 && o + b < HEVCD_SCALING_SIZE; b++) {
                j->scaling[o + b] = val >> (8 * b);
            }
            continue;
        }
        if (reg >= RPI_SLICEMSG && reg < RPI_SLICEMSG + 4 * MAX_MSGS) {
            if (cur) {
                cur->msgs[(reg - RPI_SLICEMSG) / 4] = val;
            }
            continue;
        }
        switch (reg) {
        case RPI_BFBASE:
            if (j->nsegs >= MAX_SEGS) {
                cur = NULL;
                break;
            }
            cur = &j->segs[j->nsegs++];
            cur->qp_reg = -1;
            /* independent segments start with a BEGINTILEEND write */
            cur->p.dependent = true;
            bfbase = val;
            break;
        case RPI_BFNUM:
            bfnum = val;
            break;
        case RPI_BFCONTROL:
            if (cur && !(val & BIT(7))) {
                load_bitstream(s, j, cur, vc_addr(bfbase) + (val & 63), bfnum,
                               val & BIT(6));
            }
            break;
        case RPI_SLICECMDS:
            if (cur) {
                cur->nmsgs = MIN(val & 0xff, MAX_MSGS);
            }
            break;
        case RPI_SPS0:
            if (cur) {
                cur->sps0 = val;
            }
            break;
        case RPI_SPS1:
            if (cur) {
                cur->sps1 = val;
            }
            break;
        case RPI_PPS:
            if (cur) {
                cur->pps = val;
            }
            break;
        case RPI_SLICESTART:
            if (cur) {
                cur->slicestart = val;
            }
            break;
        case RPI_TILESTART:
            add_unique(j->tile_x_starts, &j->ntx, HEVCD_MAX_TILE_COLS,
                       val & 0xffff);
            add_unique(j->tile_y_starts, &j->nty, HEVCD_MAX_TILE_ROWS,
                       val >> 16);
            break;
        case RPI_BEGINTILEEND:
            if (cur) {
                cur->p.dependent = false;
            }
            break;
        case RPI_SLICE:
            if (cur && !cur->got_slice) {
                cur->slice_reg = val;
                cur->got_slice = true;
            }
            break;
        case RPI_QP:
            if (cur && cur->qp_reg < 0) {
                cur->qp_reg = val;
            }
            break;
        case RPI_MODE:
            /* 1: WPP entry point, 0xffff: tile; others are WPP pauses */
            if ((val & 0xffff) == 1) {
                j->wpp = true;
            }
            break;
        case RPI_CONTROL:
            if (cur && !cur->got_ctrl) {
                cur->got_ctrl = true;
                cur->p.ctb_addr_rs = val;   /* x | y << 16, fixed up later */
            }
            break;
        default:
            break;
        }
    }
    return j;
}

static void phase1(BCM2712HevcState *s)
{
    uint64_t addr = vc_addr(s->regs[RPI_CFBASE / 4]);
    uint32_t num = s->regs[RPI_CFNUM / 4];
    BCM2712HevcJob *j;
    int slot = -1;

    if (num > 0x100000) {
        num = 0;
    }
    j = parse_commands(s, addr, num);
    j->pu_base = s->regs[RPI_PUWBASE / 4];

    for (int i = 0; i < BCM2712_HEVC_MAX_JOBS; i++) {
        if (s->jobs[i] && s->jobs[i]->pu_base == j->pu_base) {
            job_free(s->jobs[i]);
            s->jobs[i] = NULL;
        }
        if (!s->jobs[i] && slot < 0) {
            slot = i;
        }
    }
    if (slot < 0) {
        job_free(s->jobs[0]);
        slot = 0;
    }
    s->jobs[slot] = j;

    s->regs[RPI_CFSTATUS / 4] = num;
    s->regs[RPI_STATUS / 4] = 0;
    hevc_raise(s, ICTRL_ACTIVE1_INT, ICTRL_ACTIVE1_EN);
}

/* ------------------------------------------------------------------ */
/* Phase 2 */

static int sext(uint32_t v, int bits)
{
    return (int32_t)(v << (32 - bits)) >> (32 - bits);
}

/* Fill in the decoder parameters from the registers and messages */
static bool setup_params(BCM2712HevcJob *j, HevcdPicParams *pp)
{
    uint32_t cfg2 = j->p2[(RPI_CONFIG2 - 0x8000) / 4];
    uint32_t fs = j->p2[(RPI_FRAMESIZE - 0x8000) / 4];
    HevcSeg *s0;
    int ctbw, ctbh;

    if (!j->nsegs) {
        return false;
    }
    s0 = &j->segs[0];
    memset(pp, 0, sizeof(*pp));
    pp->width = fs & 0xffff;
    pp->height = fs >> 16;
    pp->log2_min_cb = s0->sps0 & 15;
    pp->log2_ctb = (s0->sps0 >> 4) & 15;
    pp->log2_min_tb = (s0->sps0 >> 8) & 15;
    pp->log2_max_tb = (s0->sps0 >> 12) & 15;
    pp->bit_depth = (s0->sps0 >> 16) & 15;
    pp->bit_depth_c = (s0->sps0 >> 20) & 15;
    pp->max_th_depth_intra = (s0->sps0 >> 24) & 15;
    pp->max_th_depth_inter = (s0->sps0 >> 28) & 15;
    pp->pcm_bd_y = s0->sps1 & 15;
    pp->pcm_bd_c = (s0->sps1 >> 4) & 15;
    pp->log2_min_pcm = (s0->sps1 >> 8) & 15;
    pp->log2_max_pcm = (s0->sps1 >> 12) & 15;
    pp->chroma_format_idc = (s0->sps1 >> 16) & 3;
    pp->amp = s0->sps1 & BIT(18);
    pp->pcm = s0->sps1 & BIT(19);
    pp->scaling_list = s0->sps1 & BIT(20);
    pp->strong_intra_smoothing = s0->sps1 & BIT(21);
    pp->log2_min_cu_qp_delta = s0->pps & 15;
    pp->cu_qp_delta = s0->pps & BIT(4);
    pp->transquant_bypass = s0->pps & BIT(5);
    pp->transform_skip = s0->pps & BIT(6);
    pp->sign_hiding = s0->pps & BIT(7);
    pp->constrained_intra = s0->pps & BIT(24);
    pp->pps_cb_qp_offset = sext(cfg2 >> 21, 5);
    pp->pps_cr_qp_offset = sext(cfg2 >> 26, 5);
    pp->log2_par_mrg_level = (cfg2 >> 16) & 7;
    pp->temporal_mvp = cfg2 & BIT(19);
    pp->pcm_loop_filter_disabled = cfg2 & BIT(20);
    pp->wpp = j->wpp;
    pp->scaling = j->scaling;
    pp->cur_poc = j->p2[(RPI_CURRPOC - 0x8000) / 4];

    /* the block handles Main and Main 10, up to 4096x4096 */
    if (pp->log2_ctb < 4 || pp->log2_ctb > 6 || pp->width < 8 ||
        pp->height < 8 || pp->width > 4096 || pp->height > 4096 ||
        pp->chroma_format_idc != 1 || pp->bit_depth != pp->bit_depth_c ||
        (pp->bit_depth != 8 && pp->bit_depth != 10)) {
        return false;
    }
    ctbw = (pp->width + (1 << pp->log2_ctb) - 1) >> pp->log2_ctb;
    ctbh = (pp->height + (1 << pp->log2_ctb) - 1) >> pp->log2_ctb;
    /* tile boundaries: the entry points' start columns / rows */
    {
        uint32_t xs[HEVCD_MAX_TILE_COLS + 1], ys[HEVCD_MAX_TILE_ROWS + 1];
        int nx = 0, ny = 0;

        for (int i = 0; i < j->ntx; i++) {
            if (j->tile_x_starts[i] < ctbw) {
                xs[nx++] = j->tile_x_starts[i];
            }
        }
        for (int i = 0; i < j->nty; i++) {
            if (j->tile_y_starts[i] < ctbh) {
                ys[ny++] = j->tile_y_starts[i];
            }
        }
        if (j->wpp) {
            nx = ny = 0;
        }
        add_unique(xs, &nx, HEVCD_MAX_TILE_COLS, 0);
        add_unique(ys, &ny, HEVCD_MAX_TILE_ROWS, 0);
        /* sort */
        for (int a = 0; a < nx; a++) {
            for (int b = a + 1; b < nx; b++) {
                if (xs[b] < xs[a]) {
                    uint32_t t = xs[a];
                    xs[a] = xs[b];
                    xs[b] = t;
                }
            }
        }
        for (int a = 0; a < ny; a++) {
            for (int b = a + 1; b < ny; b++) {
                if (ys[b] < ys[a]) {
                    uint32_t t = ys[a];
                    ys[a] = ys[b];
                    ys[b] = t;
                }
            }
        }
        pp->num_tile_cols = nx;
        pp->num_tile_rows = ny;
        for (int i = 0; i < nx; i++) {
            pp->col_bd[i] = xs[i];
        }
        pp->col_bd[nx] = ctbw;
        for (int i = 0; i < ny; i++) {
            pp->row_bd[i] = ys[i];
        }
        pp->row_bd[ny] = ctbh;
    }

    for (int i = 0; i < j->nsegs; i++) {
        HevcSeg *sg = &j->segs[i];
        HevcdSliceParams *p = &sg->p;
        const uint16_t *m = sg->msgs;
        int k = 0, qpbd = 6 * (pp->bit_depth - 8);
        uint32_t ctl = p->ctb_addr_rs;
        uint16_t cmd;

        p->ctb_addr_rs = (ctl >> 16) * ctbw + (ctl & 0xffff);
        p->slice_addr_rs = (sg->slicestart >> 16) * ctbw +
                           (sg->slicestart & 0xffff);
        p->slice_type = (sg->slice_reg >> 12) & 3;
        p->sao_luma = sg->slice_reg & BIT(14);
        p->sao_chroma = sg->slice_reg & BIT(15);
        p->mvd_l1_zero = sg->slice_reg & BIT(16);
        p->max_merge_cand = sg->slice_reg & 15;
        p->nb_refs[0] = (sg->slice_reg >> 4) & 15;
        p->nb_refs[1] = (sg->slice_reg >> 8) & 15;
        p->has_qp = sg->qp_reg >= 0;
        p->slice_qp_y = sg->qp_reg - qpbd;
        p->cb_qp_offset = sext(sg->pps >> 8, 8);
        p->cr_qp_offset = sext(sg->pps >> 16, 8);
        if (!sg->got_ctrl || !p->data) {
            p->ctb_addr_rs = -1;
            continue;
        }
        if (sg->nmsgs < 1) {
            continue;
        }
        cmd = m[k++];
        p->no_backward_pred = cmd & BIT(10);
        p->collocated_from_l0 = cmd & BIT(14);
        if ((cmd & 3) != 1) {
            for (int l = 0; l < 2; l++) {
                for (int r = 0; r < p->nb_refs[l] && k + 1 < sg->nmsgs; r++) {
                    HevcdRef *ref = &p->refs[l][r];
                    uint16_t e = m[k++];

                    ref->dpb = e & 15;
                    ref->lt = e & BIT(4);
                    ref->weighted = (e >> 5) & 3;
                    ref->poc = m[k++];
                    if (ref->weighted && k + 6 <= sg->nmsgs) {
                        ref->luma_log2_wd = m[k] & 7;
                        ref->luma_w = sext(m[k] >> 3, 9);
                        ref->luma_o = sext(m[k + 1], 8);
                        ref->chroma_log2_wd = m[k + 2] & 7;
                        ref->chroma_w[0] = sext(m[k + 2] >> 3, 9);
                        ref->chroma_o[0] = sext(m[k + 3], 8);
                        ref->chroma_w[1] = sext(m[k + 4] >> 3, 9);
                        ref->chroma_o[1] = sext(m[k + 5], 8);
                        k += 6;
                    }
                }
            }
        }
        if (k < sg->nmsgs) {
            uint16_t d = m[k++];

            p->beta_offset_div2 = sext(d, 4);
            p->tc_offset_div2 = sext(d >> 4, 4);
            p->dbf_disabled = d & BIT(8);
            p->lf_across_slices = d & BIT(9);
            p->lf_across_tiles = d & BIT(10);
        }
    }
    return true;
}

/* SAND (128-byte column) <-> planar conversion */
static void sand_read(BCM2712HevcState *s, uint64_t ybase, uint64_t ystride,
                      uint64_t cbase, uint64_t cstride, int w, int h, int bd,
                      HevcdFrame *f)
{
    int spc = bd > 8 ? 96 : 128;        /* samples per column */
    g_autofree uint8_t *col = g_malloc((size_t)h * 128);

    for (int pl = 0; pl < 2; pl++) {
        int ph = pl ? h / 2 : h;
        int pw = w;                     /* luma width / interleaved CbCr */
        uint64_t base = pl ? cbase : ybase, stride = pl ? cstride : ystride;

        for (int cx = 0; cx * spc < pw; cx++) {
            int n = MIN(spc, pw - cx * spc);

            hevc_dma(s, base + cx * stride, col, (size_t)ph * 128, false);
            for (int y = 0; y < ph; y++) {
                const uint8_t *r = col + y * 128;

                for (int i = 0; i < n; i++) {
                    int x = cx * spc + i, v;

                    if (bd > 8) {
                        uint32_t wd = ldl_le_p(r + (i / 3) * 4);

                        v = (wd >> (10 * (i % 3))) & 0x3ff;
                    } else {
                        v = r[i];
                    }
                    if (!pl) {
                        f->plane[0][y * f->stride[0] + x] = v;
                    } else {
                        f->plane[1 + (x & 1)][y * f->stride[1] + x / 2] = v;
                    }
                }
            }
        }
    }
}

static void sand_write(BCM2712HevcState *s, uint64_t ybase, uint64_t ystride,
                       uint64_t cbase, uint64_t cstride, int w, int h, int bd,
                       const HevcdFrame *f)
{
    int spc = bd > 8 ? 96 : 128;
    g_autofree uint8_t *col = g_malloc0((size_t)h * 128);

    for (int pl = 0; pl < 2; pl++) {
        int ph = pl ? h / 2 : h;
        uint64_t base = pl ? cbase : ybase, stride = pl ? cstride : ystride;

        for (int cx = 0; cx * spc < w; cx++) {
            int n = MIN(spc, w - cx * spc);

            if (n < spc) {
                /* keep the padding of a partial column as it was */
                hevc_dma(s, base + cx * stride, col, (size_t)ph * 128, false);
            }
            for (int y = 0; y < ph; y++) {
                uint8_t *r = col + y * 128;

                for (int i = 0; i < n; i++) {
                    int x = cx * spc + i, v;

                    v = !pl ? f->plane[0][y * f->stride[0] + x] :
                        f->plane[1 + (x & 1)][y * f->stride[1] + x / 2];
                    if (bd > 8) {
                        uint8_t *wp = r + (i / 3) * 4;
                        uint32_t wd = ldl_le_p(wp);
                        int sh = 10 * (i % 3);

                        wd = (wd & ~(0x3ffu << sh)) | ((uint32_t)v << sh);
                        stl_le_p(wp, wd);
                    } else {
                        r[i] = v;
                    }
                }
            }
            hevc_dma(s, base + cx * stride, col, (size_t)ph * 128, true);
        }
    }
}

static HevcdFrame *frame_new(int w, int h)
{
    HevcdFrame *f = g_new0(HevcdFrame, 1);

    f->plane[0] = g_new0(uint16_t, (size_t)w * h);
    f->plane[1] = g_new0(uint16_t, (size_t)w * h / 4 + 1);
    f->plane[2] = g_new0(uint16_t, (size_t)w * h / 4 + 1);
    f->stride[0] = w;
    f->stride[1] = f->stride[2] = w / 2;
    return f;
}

static void frame_free(HevcdFrame *f)
{
    if (f) {
        g_free(f->plane[0]);
        g_free(f->plane[1]);
        g_free(f->plane[2]);
        g_free(f);
    }
}

#define P2(r) (j->p2[((r) - 0x8000) / 4])

static void dump_job(BCM2712HevcState *s, BCM2712HevcJob *j,
                     const HevcdPicParams *pp)
{
    uint32_t hdr[4] = { 0x31435648 /* "HVC1" */, j->nsegs,
                        sizeof(HevcdPicParams), sizeof(HevcdSliceParams) };

    if (!s->dump) {
        return;
    }
    fwrite(hdr, sizeof(hdr), 1, s->dump);
    fwrite(j->p2, sizeof(j->p2), 1, s->dump);
    fwrite(j->refy, sizeof(j->refy), 1, s->dump);
    fwrite(pp, sizeof(*pp), 1, s->dump);
    fwrite(j->scaling, sizeof(j->scaling), 1, s->dump);
    for (int i = 0; i < j->nsegs; i++) {
        uint32_t sz = j->segs[i].p.size;

        fwrite(&j->segs[i].p, sizeof(HevcdSliceParams), 1, s->dump);
        fwrite(&sz, 4, 1, s->dump);
        if (sz) {
            fwrite(j->segs[i].p.data, sz, 1, s->dump);
        }
    }
    fflush(s->dump);
}

/* Runs on the worker thread */
static void phase2_run(BCM2712HevcState *s, BCM2712HevcJob *j)
{
    HevcdPicParams pp;
    const HevcdFrame *refs[HEVCD_MAX_DPB] = { NULL };
    HevcdFrame *rf[HEVCD_MAX_DPB] = { NULL };
    HevcdFrame *out = NULL;
    g_autofree HevcdSliceParams *sl = NULL;
    g_autofree uint8_t *col = NULL;
    g_autofree uint8_t *mv = NULL;
    uint32_t cfg2 = P2(RPI_CONFIG2);
    size_t col_stride = vc_addr(P2(RPI_COLSTRIDE));
    size_t mv_stride = vc_addr(P2(RPI_MVSTRIDE));
    uint16_t used = 0;
    int w, h, bd, err;

    if (!setup_params(j, &pp)) {
        qemu_log_mask(LOG_GUEST_ERROR, "bcm2712-hevc: bad picture setup\n");
        return;
    }
    w = pp.width;
    h = pp.height;
    bd = pp.bit_depth;
    dump_job(s, j, &pp);

    sl = g_new(HevcdSliceParams, j->nsegs);
    for (int i = 0; i < j->nsegs; i++) {
        sl[i] = j->segs[i].p;
        for (int l = 0; l < 2; l++) {
            for (int r = 0; r < sl[i].nb_refs[l]; r++) {
                used |= 1 << sl[i].refs[l][r].dpb;
            }
        }
    }
    for (int i = 0; i < HEVCD_MAX_DPB; i++) {
        if (!(used & (1 << i))) {
            continue;
        }
        /* the same buffer may sit in several DPB slots */
        for (int k = 0; k < i; k++) {
            if (rf[k] && j->refy[k] == j->refy[i] && j->refc[k] == j->refc[i]) {
                refs[i] = rf[k];
                break;
            }
        }
        if (refs[i]) {
            continue;
        }
        rf[i] = frame_new(w, h);
        sand_read(s, vc_addr(j->refy[i]), vc_addr(j->refys[i]),
                  vc_addr(j->refc[i]), vc_addr(j->refcs[i]), w, h, bd, rf[i]);
        refs[i] = rf[i];
    }
    /* the motion buffers hold 16 bytes per 16x16 block */
    if (col_stride < ((w + 15) / 16) * HEVCD_COLMV_BYTES ||
        col_stride > 4 * MiB) {
        col_stride = 0;
    }
    if (mv_stride < ((w + 15) / 16) * HEVCD_COLMV_BYTES ||
        mv_stride > 4 * MiB) {
        mv_stride = 0;
    }
    if ((cfg2 & BIT(19)) && P2(RPI_COLBASE) && col_stride) {
        col = g_malloc0(col_stride * ((h + 15) / 16));
        hevc_dma(s, vc_addr(P2(RPI_COLBASE)), col,
                 col_stride * ((h + 15) / 16), false);
    }
    if ((cfg2 & BIT(15)) && P2(RPI_MVBASE) && mv_stride) {
        mv = g_malloc0(mv_stride * ((h + 15) / 16));
    }
    out = frame_new(w, h);
    err = hevcd_decode(s->dec, &pp, sl, j->nsegs, refs, col, col_stride, out,
                       mv, mv_stride);
    if (err) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "bcm2712-hevc: %d slice segment(s) failed to decode\n",
                      err);
    }
    sand_write(s, vc_addr(P2(RPI_OUTYBASE)), vc_addr(P2(RPI_OUTYSTRIDE)),
               vc_addr(P2(RPI_OUTCBASE)), vc_addr(P2(RPI_OUTCSTRIDE)), w, h,
               bd, out);
    if (mv) {
        hevc_dma(s, vc_addr(P2(RPI_MVBASE)), mv, mv_stride * ((h + 15) / 16),
                 true);
    }
    frame_free(out);
    for (int i = 0; i < HEVCD_MAX_DPB; i++) {
        frame_free(rf[i]);
    }
}

static void *hevc_worker(void *opaque)
{
    BCM2712HevcState *s = opaque;

    qemu_mutex_lock(&s->lock);
    for (;;) {
        BCM2712HevcJob *j;

        while (!s->p2_job && !s->quit) {
            qemu_cond_wait(&s->cond, &s->lock);
        }
        if (s->quit) {
            break;
        }
        j = s->p2_job;
        s->p2_job = NULL;
        qemu_mutex_unlock(&s->lock);

        phase2_run(s, j);
        job_free(j);

        qemu_mutex_lock(&s->lock);
        s->p2_busy = false;
        qemu_cond_broadcast(&s->cond);
        qemu_bh_schedule(s->p2_done_bh);
    }
    qemu_mutex_unlock(&s->lock);
    return NULL;
}

static void hevc_p2_done(void *opaque)
{
    BCM2712HevcState *s = opaque;

    s->regs[RPI_STATUS2 / 4] = 0;
    hevc_raise(s, ICTRL_ACTIVE2_INT, ICTRL_ACTIVE2_EN);
}

static void phase2(BCM2712HevcState *s)
{
    BCM2712HevcJob *j = NULL;
    uint32_t pu = s->regs[RPI_PURBASE / 4];

    for (int i = 0; i < BCM2712_HEVC_MAX_JOBS; i++) {
        if (s->jobs[i] && s->jobs[i]->pu_base == pu) {
            j = s->jobs[i];
            s->jobs[i] = NULL;
            break;
        }
    }
    if (!j) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "bcm2712-hevc: phase 2 without phase 1 (PU 0x%x)\n", pu);
        hevc_p2_done(s);
        return;
    }
    memcpy(j->p2, &s->regs[0x8000 / 4], sizeof(j->p2));
    for (int i = 0; i < HEVCD_MAX_DPB; i++) {
        j->refy[i] = s->regs[(RPI_REFYBASE0 + 16 * i) / 4];
        j->refys[i] = s->regs[(RPI_REFYSTRIDE0 + 16 * i) / 4];
        j->refc[i] = s->regs[(RPI_REFCBASE0 + 16 * i) / 4];
        j->refcs[i] = s->regs[(RPI_REFCSTRIDE0 + 16 * i) / 4];
    }

    qemu_mutex_lock(&s->lock);
    while (s->p2_busy) {
        /* the driver never starts phase 2 while one is running */
        qemu_cond_wait(&s->cond, &s->lock);
    }
    s->p2_busy = true;
    s->p2_job = j;
    qemu_cond_broadcast(&s->cond);
    qemu_mutex_unlock(&s->lock);
}

/* ------------------------------------------------------------------ */
/* Registers */

static uint64_t hevc_read(void *opaque, hwaddr addr, unsigned size)
{
    BCM2712HevcState *s = opaque;

    switch (addr) {
    case RPI_VERSION:
        return HEVC_VERSION;
    default:
        return s->regs[addr / 4];
    }
}

static void hevc_write(void *opaque, hwaddr addr, uint64_t val,
                       unsigned size)
{
    BCM2712HevcState *s = opaque;

    switch (addr) {
    case RPI_VERSION:
    case RPI_CFSTATUS:
        return;
    }
    s->regs[addr / 4] = val;
    switch (addr) {
    case RPI_CFBASE:
        phase1(s);
        break;
    case RPI_NUMROWS:
        phase2(s);
        break;
    }
}

static const MemoryRegionOps hevc_ops = {
    .read = hevc_read,
    .write = hevc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static uint64_t hevc_intc_read(void *opaque, hwaddr addr, unsigned size)
{
    BCM2712HevcState *s = opaque;

    return addr == 0 ? s->ictrl : 0;
}

static void hevc_intc_write(void *opaque, hwaddr addr, uint64_t val,
                            unsigned size)
{
    BCM2712HevcState *s = opaque;

    if (addr != 0) {
        return;
    }
    s->ictrl = (s->ictrl & ICTRL_W1C & ~val) | (val & ~ICTRL_W1C);
    hevc_update_irq(s);
}

static const MemoryRegionOps hevc_intc_ops = {
    .read = hevc_intc_read,
    .write = hevc_intc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

/* ------------------------------------------------------------------ */

static void hevc_reset_hold(Object *obj, ResetType type)
{
    BCM2712HevcState *s = BCM2712_HEVC(obj);

    qemu_mutex_lock(&s->lock);
    while (s->p2_busy) {
        qemu_cond_wait(&s->cond, &s->lock);
    }
    qemu_mutex_unlock(&s->lock);
    qemu_bh_cancel(s->p2_done_bh);
    for (int i = 0; i < BCM2712_HEVC_MAX_JOBS; i++) {
        job_free(s->jobs[i]);
        s->jobs[i] = NULL;
    }
    memset(s->regs, 0, sizeof(s->regs));
    s->ictrl = ICTRL_RESET;
    hevc_update_irq(s);
}

static void hevc_realize(DeviceState *dev, Error **errp)
{
    BCM2712HevcState *s = BCM2712_HEVC(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    memory_region_init_io(&s->iomem, OBJECT(s), &hevc_ops, s, "bcm2712-hevc",
                          BCM2712_HEVC_REG_SIZE);
    memory_region_init_io(&s->intc, OBJECT(s), &hevc_intc_ops, s,
                          "bcm2712-hevc-intc", BCM2712_HEVC_INTC_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_mmio(sbd, &s->intc);
    sysbus_init_irq(sbd, &s->irq);

    address_space_init(&s->dma_as,
                       s->dma_mr ? s->dma_mr : get_system_memory(),
                       "bcm2712-hevc-dma");
    s->dec = hevcd_new();
    if (!s->dec) {
        error_setg(errp, "bcm2712-hevc: out of memory");
        return;
    }
    if (s->dump_path) {
        s->dump = fopen(s->dump_path, "wb");
        if (!s->dump) {
            error_setg_errno(errp, errno, "bcm2712-hevc: cannot open %s",
                             s->dump_path);
            return;
        }
    }
    qemu_mutex_init(&s->lock);
    qemu_cond_init(&s->cond);
    s->p2_done_bh = qemu_bh_new(hevc_p2_done, s);
    qemu_thread_create(&s->thread, "bcm2712-hevc", hevc_worker, s,
                       QEMU_THREAD_JOINABLE);
}

static void hevc_unrealize(DeviceState *dev)
{
    BCM2712HevcState *s = BCM2712_HEVC(dev);

    qemu_mutex_lock(&s->lock);
    s->quit = true;
    qemu_cond_broadcast(&s->cond);
    qemu_mutex_unlock(&s->lock);
    qemu_thread_join(&s->thread);
    qemu_bh_delete(s->p2_done_bh);
    hevcd_free(s->dec);
    address_space_destroy(&s->dma_as);
    if (s->dump) {
        fclose(s->dump);
    }
}

static int hevc_pre_save(void *opaque)
{
    BCM2712HevcState *s = opaque;

    /* let a running decode finish so the guest sees its interrupt */
    qemu_mutex_lock(&s->lock);
    while (s->p2_busy) {
        qemu_cond_wait(&s->cond, &s->lock);
    }
    qemu_mutex_unlock(&s->lock);
    return 0;
}

static const VMStateDescription vmstate_bcm2712_hevc = {
    .name = TYPE_BCM2712_HEVC,
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_save = hevc_pre_save,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, BCM2712HevcState,
                             BCM2712_HEVC_REG_SIZE / 4),
        VMSTATE_UINT32(ictrl, BCM2712HevcState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property hevc_props[] = {
    DEFINE_PROP_LINK("dma", BCM2712HevcState, dma_mr, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_STRING("dump", BCM2712HevcState, dump_path),
};

static void hevc_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = hevc_realize;
    dc->unrealize = hevc_unrealize;
    dc->vmsd = &vmstate_bcm2712_hevc;
    dc->desc = "BCM2712 HEVC decoder";
    rc->phases.hold = hevc_reset_hold;
    device_class_set_props(dc, hevc_props);
}

static const TypeInfo hevc_info = {
    .name = TYPE_BCM2712_HEVC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(BCM2712HevcState),
    .class_init = hevc_class_init,
};

static void hevc_register_types(void)
{
    type_register_static(&hevc_info);
}

type_init(hevc_register_types)
