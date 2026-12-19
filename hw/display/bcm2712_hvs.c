/*
 * BCM2712 (Raspberry Pi 5) display pipeline: HVS, pixel valves, MOP/MOPLET
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * No public datasheet: registers and display list layout as Linux
 * drivers/gpu/drm/vc4 (vc4_hvs.c, vc4_plane.c vc6_plane_mode_set(),
 * vc4_crtc.c, vc4_txp.c) program them for the "brcm,bcm2712-hvs",
 * "brcm,bcm2712-pixelvalve0/1" and "brcm,bcm2712-mop/moplet" nodes.
 *
 * HVS (0x10_7c58_0000): the generation 6 scaler, in its C1 (SCALER6_*,
 * VERSION 0x53) or D0 (SCALER6D_*, VERSION 0x54) register layout after
 * the "stepping" property.  Three display channels each scan a display
 * list in the context memory at +0x4000: at the start of every frame the
 * channel latches LPTRS into DL.LACT (which is how vc4 sees a page flip
 * complete), counts STATUS.FRCNT and pulses its end-of-frame line
 * (disp_intr bits 2, 9, 16).  Planes are composited when a console
 * refreshes, not per frame: linear RGB332/4444/5551/565/888/8888/
 * 2101010; 2/3-plane YUV 4:2:0/4:2:2, 8-bit or in 16-bit containers
 * (P010/S010...), linear or in 128/256-byte SAND columns (the HEVC
 * decoder's NV12 output), and 10-bit SAND128 (P030), all taken at 8 bits
 * per sample (BT.601/709/2020, limited or full range, as CTL2 selects);
 * nearest-neighbour scaling, flips, per-pixel
 * and plane alpha (premultiplied or not), background fill.  Buffers are
 * fetched through iommu4 (the "dma-mr" view), as the HVS's are.
 *
 * Pixel valves 0/1 feed HDMI0/1 from HVS channels 0/1.  Enabled
 * (CONTROL.EN and V_CONTROL.VIDEN), one runs a frame timer from its
 * timings and the pixel rate the HDMI PHY was set up for (60 Hz if that
 * is unknown); each frame starts the HVS channel and raises VFP_START,
 * the vblank interrupt.  Each output is a QEMU graphic console: HDMI0
 * takes over the firmware frame buffer's console when the OS enables the
 * HVS (vc4 binds after telling the firmware to stop its display), HDMI1
 * has its own.  An output shows black while its pixel valve, channel or
 * monitor is off.
 *
 * MOP and MOPLET (the writeback "TXP"s on channels 2 and 1) composite
 * one frame into memory when DST_CTRL.GO is written, then interrupt.
 *
 * Not modelled: UIF/MAP8 tiled buffers, SAND for RGB, palette and
 * colour keying, HVS dither/gamma/HDR, interlaced timings (treated as
 * progressive), underflow.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/display/bcm2712_hvs.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "ui/console.h"

/* HVS registers (common to both layouts) */
#define SCALER6_VERSION             0x000
#define  SCALER6_VERSION_C0         0x53
#define  SCALER6_VERSION_D0         0x54
#define SCALER6_CXM_SIZE            0x004
#define SCALER6_LBM_SIZE            0x008
#define SCALER6_UBM_SIZE            0x00c
#define SCALER6_COBA_SIZE           0x010
#define SCALER6_COB_SIZE            0x014
#define SCALER6_CONTROL             0x020
#define  SCALER6_CONTROL_HVS_EN     BIT(31)
#define SCALER6_DLIST_START         0x4000
#define SCALER6_DLIST_WORDS         4096

/* Per-channel registers */
enum {
    CH_CTRL0, CH_CTRL1, CH_BGND, CH_BGND1, CH_LPTRS, CH_COB, CH_STATUS,
    CH_DL, CH_RUN, CH_NONE,
};
#define CTRL0_ENB                   BIT(31)
#define CTRL0_RESET                 BIT(30)
#define CTRL0_FWIDTH(v)             extract32(v, 16, 13)
#define CTRL0_ONESHOT               BIT(15)
#define CTRL0_LINES(v)              extract32(v, 0, 13)
#define CTRL1_BGENB                 BIT(8)
#define STATUS_EMPTY                BIT(22)
#define STATUS_MODE_RUN             (2 << 13)
#define LPTRS_HEADE(v)              extract32(v, 0, 12)

/* Display list words */
#define CTL0_END                    BIT(31)
#define CTL0_VALID                  BIT(30)
#define CTL0_NEXT(v)                extract32(v, 24, 6)
#define CTL0_ADDR_MODE(v)           extract32(v, 20, 3)
#define CTL0_ALPHA_MASK(v)          extract32(v, 18, 2)
#define  ALPHA_MASK_FIXED_6D        3
#define CTL0_UNITY                  BIT(15)
#define CTL0_ORDER(v)               extract32(v, 13, 2)
#define CTL0_FORMAT(v)              extract32(v, 0, 5)
#define POS0_START_Y(v)             extract32(v, 16, 13)
#define POS0_HFLIP                  BIT(15)
#define POS0_START_X(v)             extract32(v, 0, 13)
#define CTL2_ALPHA_MODE(v)          extract32(v, 30, 2)
#define  ALPHA_MODE_FIXED           1
#define CTL2_ALPHA_PREMULT          BIT(29)
#define CTL2_ALPHA_MIX              BIT(28)
#define CTL2_ALPHA(v)               extract32(v, 4, 12)
#define CTL2_6C_CSC_ENABLE          BIT(25)
#define CTL2_6C_CSC(v)              extract32(v, 16, 3)
#define CTL2_6D_CSC_ENABLE          BIT(19)
#define CTL2_6D_CSC(v)              extract32(v, 20, 3)
#define POS_LINES(v)                extract32(v, 16, 13)
#define POS_WIDTH(v)                extract32(v, 0, 13)
#define PTR0_VFLIP                  BIT(31)
#define PTR0_UPPER(v)               extract32(v, 0, 8)
#define PTR2_PITCH(v)               extract32(v, 0, 17)
#define PTR2_TILE_LSKIP(v)          extract32(v, 29, 3)
/*
 * vc4_regs.h has TILE_HEIGHT as bits [16:0], overlapping FETCH_COUNT at
 * [26:16]; column heights fit in 16 bits (SCALER_TILE_HEIGHT_MASK)
 */
#define PTR2_TILE_HEIGHT(v)         extract32(v, 0, 16)

/* CTL0 address modes */
enum { ADDR_LINEAR = 0, ADDR_SAND128 = 1, ADDR_SAND256 = 2 };

/* Pixel formats and orders (HVS_PIXEL_FORMAT_*, HVS_PIXEL_ORDER_*) */
enum {
    FMT_RGB332 = 0, FMT_RGBA4444 = 1, FMT_RGB555 = 2, FMT_RGBA5551 = 3,
    FMT_RGB565 = 4, FMT_RGB888 = 5, FMT_RGBA6666 = 6, FMT_RGBA8888 = 7,
    FMT_YUV420_3 = 8, FMT_YUV420_2 = 9, FMT_YUV422_3 = 10, FMT_YUV422_2 = 11,
    FMT_RGBA1010102 = 16, FMT_YUV10_SAND = 17,
    /* 24-31: YUV 4:2:0 in 16-bit containers, 2-/3-plane (bit 0) */
    FMT_YUV420_15_6_2 = 24, FMT_YUV420_9_0_3 = 31,
};
enum { ORD_RGBA = 0, ORD_BGRA = 1, ORD_ARGB = 2, ORD_ABGR = 3 };

/* Pixel valve registers */
#define PV_CONTROL                  0x00
#define  PV_CONTROL_EN              BIT(0)
#define  PV_CONTROL_FIFO_CLR        BIT(1)
#define PV_V_CONTROL                0x04
#define  PV_VCONTROL_VIDEN          BIT(0)
#define PV_HORZA                    0x0c
#define PV_HORZB                    0x10
#define PV_VERTA                    0x14
#define PV_VERTB                    0x18
#define PV_INTEN                    0x24
#define PV_INTSTAT                  0x28
#define  PV_INT_VFP_START           BIT(7)
#define PV_STAT                     0x2c

/* MOP/MOPLET */
#define TXP_DST_PTR                 0x00
#define TXP_DST_PITCH               0x04
#define TXP_DIM                     0x08
#define TXP_DST_CTRL                0x0c
#define  TXP_ALPHA_ENABLE           BIT(20)
#define  TXP_FORMAT(v)              extract32(v, 8, 4)
#define  TXP_EI                     BIT(2)
#define  TXP_BUSY                   BIT(1)
#define  TXP_GO                     BIT(0)
#define TXP_PROGRESS                0x10
#define TXP_DST_PTR_HIGH_MOPLET     0x1c
#define TXP_DST_PTR_HIGH_MOP        0x24

#define HVS_MAX_WIDTH               8192
#define HVS_MAX_LINES               8192
#define HVS_NO_SIGNAL_W             640
#define HVS_NO_SIGNAL_H             480

static bool hvs_is_d0(BCM2712HVSState *s)
{
    return s->stepping != 0xc1;
}

/* ---------------------------------------------------------------------- */
/* Channel registers */

static int hvs_chan_reg(BCM2712HVSState *s, hwaddr addr, int *ch)
{
    static const int d0[] = {
        CH_CTRL0, CH_CTRL1, CH_BGND, CH_BGND1, CH_LPTRS, CH_COB, CH_STATUS,
        CH_DL, CH_RUN,
    };
    static const int c1[] = {
        CH_CTRL0, CH_CTRL1, CH_BGND, CH_LPTRS, CH_COB, CH_STATUS, CH_DL,
        CH_RUN,
    };

    if (hvs_is_d0(s)) {
        if (addr < 0x100 || addr >= 0x100 + 3 * 0x40 ||
            (addr & 0x3f) / 4 >= ARRAY_SIZE(d0)) {
            return CH_NONE;
        }
        *ch = (addr - 0x100) / 0x40;
        return d0[(addr & 0x3f) / 4];
    }
    if (addr < 0x30 || addr >= 0x30 + 3 * 0x20) {
        return CH_NONE;
    }
    *ch = (addr - 0x30) / 0x20;
    return c1[((addr - 0x30) & 0x1f) / 4];
}

static hwaddr hvs_chan_addr(BCM2712HVSState *s, int ch, int reg)
{
    static const uint8_t d0[] = {
        [CH_CTRL0] = 0x00, [CH_CTRL1] = 0x04, [CH_BGND] = 0x08,
        [CH_BGND1] = 0x0c, [CH_LPTRS] = 0x10, [CH_COB] = 0x14,
        [CH_STATUS] = 0x18, [CH_DL] = 0x1c, [CH_RUN] = 0x20,
    };
    static const uint8_t c1[] = {
        [CH_CTRL0] = 0x00, [CH_CTRL1] = 0x04, [CH_BGND] = 0x08,
        [CH_BGND1] = 0x08, [CH_LPTRS] = 0x0c, [CH_COB] = 0x10,
        [CH_STATUS] = 0x14, [CH_DL] = 0x18, [CH_RUN] = 0x1c,
    };

    return hvs_is_d0(s) ? 0x100 + ch * 0x40 + d0[reg] :
                          0x30 + ch * 0x20 + c1[reg];
}

static uint32_t hvs_chan_get(BCM2712HVSState *s, int ch, int reg)
{
    return s->regs[hvs_chan_addr(s, ch, reg) / 4];
}

static bool hvs_chan_enabled(BCM2712HVSState *s, int ch)
{
    return hvs_chan_get(s, ch, CH_CTRL0) & CTRL0_ENB;
}

/* A new frame of channel @ch starts: latch the display list */
static void hvs_chan_frame(BCM2712HVSState *s, int ch)
{
    BCM2712HVSChannel *c = &s->chan[ch];

    if (!hvs_chan_enabled(s, ch)) {
        return;
    }
    c->lact = LPTRS_HEADE(hvs_chan_get(s, ch, CH_LPTRS));
    c->frcnt = (c->frcnt + 1) & 0x3f;
    c->frame_start = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    qemu_irq_pulse(s->irq[BCM2712_HVS_IRQ_EOF0 + ch]);
}

static uint32_t hvs_chan_status(BCM2712HVSState *s, int ch)
{
    BCM2712HVSChannel *c = &s->chan[ch];
    uint32_t ctrl0 = hvs_chan_get(s, ch, CH_CTRL0);
    uint32_t v = (uint32_t)c->frcnt << 16;
    uint32_t vact = CTRL0_LINES(ctrl0) + 1;

    if (!(ctrl0 & CTRL0_ENB)) {
        return v | STATUS_EMPTY;
    }
    v |= STATUS_MODE_RUN;
    if (c->line_ns && c->vtotal > vact) {
        /* frame_start is the start of vblank: then the visible lines */
        int64_t line = (qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) -
                        c->frame_start) / c->line_ns;
        uint32_t vbl = c->vtotal - vact;

        line %= c->vtotal;
        if (line >= vbl) {
            v |= MIN(line - vbl + 8, vact) & 0x1fff;
        }
    }
    return v;
}

/* ---------------------------------------------------------------------- */
/* Memory access, through iommu4 ("dma-mr") */

static void hvs_dma_rw(BCM2712HVSState *s, uint64_t addr, void *buf,
                       size_t len, bool is_write)
{
    address_space_rw(s->dma_mr ? &s->dma_as : &address_space_memory, addr,
                     MEMTXATTRS_UNSPECIFIED, buf, len, is_write);
}

/* ---------------------------------------------------------------------- */
/* Composition */

typedef struct HVSPlane {
    uint32_t fmt, order, ctl0, ctl2;
    int x, y, dw, dh, sw, sh;
    bool hflip, vflip;
    int nplanes;
    uint64_t ptr[3];
    uint32_t pitch[3];          /* linear: bytes per line */
    /* SAND (CTL0 address mode 1/2): column width, bytes between columns */
    uint32_t tile_w;
    uint64_t col_stride[3];
    int lstep;                  /* lines per fetched line (LSKIP + 1) */
} HVSPlane;

/* Y'CbCr -> R'G'B' (x 1024): Y gain, Cr->R, Cb->G, Cr->G, Cb->B */
static const int hvs_csc[6][5] = {
    { 1192, 1634, -401, -832, 2066 },   /* BT.601 limited */
    { 1192, 1836, -218, -546, 2163 },   /* BT.709 limited */
    { 1192, 1718, -192, -666, 2192 },   /* BT.2020 limited */
    { 1024, 1436, -352, -731, 1815 },   /* BT.601 full */
    { 1024, 1613, -192, -479, 1900 },   /* BT.709 full */
    { 1024, 1510, -169, -585, 1927 },   /* BT.2020 full */
};

static int hvs_plane_count(uint32_t fmt)
{
    switch (fmt) {
    case FMT_YUV420_3:
    case FMT_YUV422_3:
        return 3;
    case FMT_YUV420_2:
    case FMT_YUV422_2:
    case FMT_YUV10_SAND:
        return 2;
    }
    if (fmt >= FMT_YUV420_15_6_2 && fmt <= FMT_YUV420_9_0_3) {
        return (fmt & 1) ? 3 : 2;
    }
    return 1;
}

static bool hvs_fmt_is_yuv(uint32_t fmt)
{
    return (fmt >= FMT_YUV420_3 && fmt <= FMT_YUV422_2) ||
           fmt == FMT_YUV10_SAND ||
           (fmt >= FMT_YUV420_15_6_2 && fmt <= FMT_YUV420_9_0_3);
}

static bool hvs_fmt_is_420(uint32_t fmt)
{
    return fmt == FMT_YUV420_3 || fmt == FMT_YUV420_2 ||
           fmt == FMT_YUV10_SAND ||
           (fmt >= FMT_YUV420_15_6_2 && fmt <= FMT_YUV420_9_0_3);
}

static int hvs_fmt_bpp(uint32_t fmt)
{
    switch (fmt) {
    case FMT_RGB332:
        return 1;
    case FMT_RGBA4444:
    case FMT_RGB555:
    case FMT_RGBA5551:
    case FMT_RGB565:
        return 2;
    case FMT_RGB888:
    case FMT_RGBA6666:
        return 3;
    case FMT_RGBA8888:
    case FMT_RGBA1010102:
        return 4;
    }
    return 1;
}

static bool hvs_fmt_has_alpha(uint32_t fmt)
{
    return fmt == FMT_RGBA4444 || fmt == FMT_RGBA5551 ||
           fmt == FMT_RGBA6666 || fmt == FMT_RGBA8888 ||
           fmt == FMT_RGBA1010102;
}

static inline uint8_t x4(uint32_t v)
{
    return (v & 0xf) * 0x11;
}

static inline uint8_t x5(uint32_t v)
{
    v &= 0x1f;
    return (v << 3) | (v >> 2);
}

static inline uint8_t x6(uint32_t v)
{
    v &= 0x3f;
    return (v << 2) | (v >> 4);
}

/*
 * Unpack an RGB pixel to a, r, g, b in 8 bits each.  The orders name the
 * component order from the most significant bits, as DRM fourccs do
 * (ARGB: ARGB8888, XRGB: RGB565/RGB888).
 */
static uint32_t hvs_unpack(uint32_t fmt, uint32_t order, const uint8_t *p)
{
    uint32_t v, a = 0xff, c[3];         /* c: components from the top */

    switch (fmt) {
    case FMT_RGBA8888:
        v = ldl_le_p(p);
        if (order == ORD_ARGB || order == ORD_ABGR) {
            a = v >> 24;
            c[0] = (v >> 16) & 0xff;
            c[1] = (v >> 8) & 0xff;
            c[2] = v & 0xff;
        } else {
            a = v & 0xff;
            c[0] = v >> 24;
            c[1] = (v >> 16) & 0xff;
            c[2] = (v >> 8) & 0xff;
        }
        break;
    case FMT_RGBA1010102:
        v = ldl_le_p(p);
        a = (v >> 30) * 0x55;
        c[0] = (v >> 22) & 0xff;
        c[1] = (v >> 12) & 0xff;
        c[2] = (v >> 2) & 0xff;
        break;
    case FMT_RGB888:
        c[0] = p[2];
        c[1] = p[1];
        c[2] = p[0];
        break;
    case FMT_RGB565:
        v = lduw_le_p(p);
        c[0] = x5(v >> 11);
        c[1] = x6(v >> 5);
        c[2] = x5(v);
        break;
    case FMT_RGB555:
    case FMT_RGBA5551:
        v = lduw_le_p(p);
        if (fmt == FMT_RGBA5551) {
            a = (v & 0x8000) ? 0xff : 0;
        }
        c[0] = x5(v >> 10);
        c[1] = x5(v >> 5);
        c[2] = x5(v);
        break;
    case FMT_RGBA4444:
        v = lduw_le_p(p);
        if (order == ORD_ARGB || order == ORD_ABGR) {
            a = x4(v >> 12);
            c[0] = x4(v >> 8);
            c[1] = x4(v >> 4);
            c[2] = x4(v);
        } else {
            a = x4(v);
            c[0] = x4(v >> 12);
            c[1] = x4(v >> 8);
            c[2] = x4(v >> 4);
        }
        break;
    case FMT_RGB332:
        v = p[0];
        if (order == ORD_ABGR) {            /* BGR233 */
            c[0] = (v >> 6) * 0x55;
            c[1] = ((v >> 3) & 7) * 0x24 + ((v >> 4) & 1);
            c[2] = (v & 7) * 0x24 + ((v >> 1) & 1);
        } else {
            c[0] = (v >> 5) * 0x24 + ((v >> 6) & 1);
            c[1] = ((v >> 2) & 7) * 0x24 + ((v >> 3) & 1);
            c[2] = (v & 3) * 0x55;
        }
        break;
    default:                                /* RGBA6666 and the unknown */
        c[0] = c[1] = c[2] = 0;
        break;
    }
    /* RGB orders have red on top; the BGR ones blue */
    if (fmt == FMT_RGBA8888 || fmt == FMT_RGBA4444) {
        if (order == ORD_ABGR || order == ORD_BGRA) {
            uint32_t t = c[0];

            c[0] = c[2];
            c[2] = t;
        }
    } else if (order == ORD_ABGR) {         /* XBGR for the 3-component ones */
        uint32_t t = c[0];

        c[0] = c[2];
        c[2] = t;
    }
    return a << 24 | c[0] << 16 | c[1] << 8 | c[2];
}

static inline uint8_t clamp8(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

static uint32_t hvs_yuv(const int *m, bool full, int y, int cb, int cr)
{
    int r, g, b;

    if (!full) {
        y -= 16;
    }
    cb -= 128;
    cr -= 128;
    y *= m[0];
    r = (y + m[1] * cr + 512) >> 10;
    g = (y + m[2] * cb + m[3] * cr + 512) >> 10;
    b = (y + m[4] * cb + 512) >> 10;
    return 0xffu << 24 | clamp8(r) << 16 | clamp8(g) << 8 | clamp8(b);
}

/* Parse the display list entry at @i; returns its size in words, 0 at end */
static int hvs_parse_plane(BCM2712HVSState *s, unsigned i, HVSPlane *p)
{
    const uint32_t *dl = s->regs + SCALER6_DLIST_START / 4;
    uint32_t ctl0, pos;
    unsigned k = 3, size;

    if (i >= SCALER6_DLIST_WORDS) {
        return 0;
    }
    ctl0 = dl[i];
    if (ctl0 & CTL0_END) {
        return 0;
    }
    size = CTL0_NEXT(ctl0);
    if (!size || i + size > SCALER6_DLIST_WORDS) {
        return 0;
    }
    if (!(ctl0 & CTL0_VALID)) {
        p->nplanes = 0;
        return size;
    }

    memset(p, 0, sizeof(*p));
    p->ctl0 = ctl0;
    p->fmt = CTL0_FORMAT(ctl0);
    p->order = CTL0_ORDER(ctl0);
    p->nplanes = hvs_plane_count(p->fmt);
    pos = dl[i + 1];
    p->x = POS0_START_X(pos);
    p->y = POS0_START_Y(pos);
    p->hflip = pos & POS0_HFLIP;
    p->ctl2 = dl[i + 2];
    if (!(ctl0 & CTL0_UNITY)) {
        pos = dl[i + k++];
        p->dw = POS_WIDTH(pos) + 1;
        p->dh = POS_LINES(pos) + 1;
    }
    pos = dl[i + k++];
    p->sw = POS_WIDTH(pos) + 1;
    p->sh = POS_LINES(pos) + 1;
    if (ctl0 & CTL0_UNITY) {
        p->dw = p->sw;
        p->dh = p->sh;
    }
    k++;                                /* context word */
    if (k + 3 * p->nplanes > size) {
        p->nplanes = 0;
        return size;
    }
    switch (CTL0_ADDR_MODE(ctl0)) {
    case ADDR_LINEAR:
        if (p->fmt == FMT_YUV10_SAND) {
            goto unsupported;
        }
        break;
    case ADDR_SAND128:
        p->tile_w = 128;
        break;
    case ADDR_SAND256:
        if (p->fmt == FMT_YUV10_SAND) {
            goto unsupported;
        }
        p->tile_w = 256;
        break;
    default:
        goto unsupported;
    }
    if (p->tile_w && !hvs_fmt_is_yuv(p->fmt)) {
        goto unsupported;
    }
    p->lstep = 1;
    for (int n = 0; n < p->nplanes; n++, k += 3) {
        uint32_t ptr0 = dl[i + k], ptr2 = dl[i + k + 2];

        p->ptr[n] = (uint64_t)PTR0_UPPER(ptr0) << 32 | dl[i + k + 1];
        if (p->tile_w) {
            p->col_stride[n] = (uint64_t)PTR2_TILE_HEIGHT(ptr2) * p->tile_w;
            if (!n) {
                p->lstep = PTR2_TILE_LSKIP(ptr2) + 1;
            }
        } else {
            p->pitch[n] = PTR2_PITCH(ptr2);
        }
        if (!n) {
            p->vflip = ptr0 & PTR0_VFLIP;
        }
    }
    return size;

unsupported:
    qemu_log_mask(LOG_UNIMP, "bcm2712-hvs: format %u in address mode %u "
                  "not drawn\n", p->fmt, CTL0_ADDR_MODE(ctl0));
    p->nplanes = 0;
    return size;
}

static uint64_t hvs_row_addr(const HVSPlane *p, int n, int row)
{
    int64_t off = (int64_t)row * p->pitch[n];

    return p->vflip ? p->ptr[n] - off : p->ptr[n] + off;
}

/*
 * SAND: the image is cut into columns tile_w bytes wide, stored one after
 * the other col_stride bytes apart, lines tile_w bytes apart within a
 * column.  PTR0/1 address the first sample: column, line and byte within
 * the line; for the 10-bit format (three samples in each 32-bit word, 96
 * per 128-byte line) bits [4:0] instead select one of the 24 samples of
 * the 256-bit word that bits [31:5] address.
 */
static uint64_t hvs_sand_line(const HVSPlane *p, int n, int row)
{
    uint64_t base = p->ptr[n] & ~(uint64_t)(p->tile_w - 1);
    int64_t off = (int64_t)row * p->lstep * p->tile_w;

    return p->vflip ? base - off : base + off;
}

/* Read @count 8-bit samples of line @row of SAND plane @n */
static void hvs_sand8_read(BCM2712HVSState *s, const HVSPlane *p, int n,
                           int row, int count, uint8_t *out)
{
    uint64_t line = hvs_sand_line(p, n, row);
    uint32_t pos = p->ptr[n] & (p->tile_w - 1);

    while (count > 0) {
        uint32_t within = pos % p->tile_w;
        int len = MIN(count, p->tile_w - within);

        hvs_dma_rw(s, line + pos / p->tile_w * p->col_stride[n] + within,
                   out, len, false);
        pos += len;
        out += len;
        count -= len;
    }
}

/* Read @count 10-bit samples (as 8-bit) of line @row of P030 plane @n */
static void hvs_sand10_read(BCM2712HVSState *s, const HVSPlane *p, int n,
                            int row, int count, uint8_t *out)
{
    uint64_t line = hvs_sand_line(p, n, row);
    uint32_t e = extract32(p->ptr[n], 5, 2) * 24 + MIN(p->ptr[n] & 31, 23);
    uint32_t words[32];

    while (count > 0) {
        uint32_t ee = e % 96;
        int len = MIN(count, 96 - ee);

        hvs_dma_rw(s, line + e / 96 * p->col_stride[n], words, 128, false);
        for (int k = 0; k < len; k++, ee++) {
            *out++ = extract32(le32_to_cpu(words[ee / 3]), 10 * (ee % 3) + 2,
                               8);
        }
        e += len;
        count -= len;
    }
}

/* Read @count samples (as 8-bit) of line @row of YUV plane @n */
static void hvs_yuv_read(BCM2712HVSState *s, const HVSPlane *p, int n,
                         int row, int count, uint8_t *out, uint8_t *tmp)
{
    if (p->fmt == FMT_YUV10_SAND) {
        hvs_sand10_read(s, p, n, row, count, out);
    } else if (p->tile_w) {
        hvs_sand8_read(s, p, n, row, count, out);
    } else if (p->fmt >= FMT_YUV420_15_6_2) {
        /* 10-16 bits in bits [15:6], [13:4], [11:2] or [9:0] */
        int shift = 8 - (p->fmt - FMT_YUV420_15_6_2) / 2 * 2;

        hvs_dma_rw(s, hvs_row_addr(p, n, row), tmp, 2 * count, false);
        for (int k = 0; k < count; k++) {
            out[k] = MIN(lduw_le_p(tmp + 2 * k) >> shift, 255);
        }
    } else {
        hvs_dma_rw(s, hvs_row_addr(p, n, row), out, count, false);
    }
}

/* Fetch source line @sy of YUV plane @p as 8-bit Y, Cb and Cr samples */
static void hvs_yuv_fetch(BCM2712HVSState *s, const HVSPlane *p, int sy,
                          uint8_t *y, uint8_t *cb, uint8_t *cr, uint8_t *tmp)
{
    int cw = (p->sw + 1) / 2;
    int cy = hvs_fmt_is_420(p->fmt) ? sy / 2 : sy;

    hvs_yuv_read(s, p, 0, sy, p->sw, y, tmp);
    if (p->nplanes == 3) {
        hvs_yuv_read(s, p, 1, cy, cw, cb, tmp);
        hvs_yuv_read(s, p, 2, cy, cw, cr, tmp);
    } else {
        uint8_t *c = tmp + 4 * cw;
        bool crcb = p->order & 1;           /* XYCRCB */

        hvs_yuv_read(s, p, 1, cy, 2 * cw, c, tmp);
        for (int k = 0; k < cw; k++) {
            cb[k] = c[2 * k + crcb];
            cr[k] = c[2 * k + !crcb];
        }
    }
}

static void hvs_ensure_src(BCM2712HVSState *s, size_t size)
{
    if (s->src_size < size) {
        s->src = g_realloc(s->src, size);
        s->src_size = size;
    }
}

/* Draw plane @p over @dst (@w x @h, @stride pixels per row) */
static void hvs_draw_plane(BCM2712HVSState *s, const HVSPlane *p,
                           uint32_t *dst, int stride, int w, int h)
{
    bool d0 = hvs_is_d0(s);
    bool yuv = hvs_fmt_is_yuv(p->fmt);
    bool fixed, premult = p->ctl2 & CTL2_ALPHA_PREMULT;
    uint32_t palpha = CTL2_ALPHA(p->ctl2) >> 4;
    int bpp = hvs_fmt_bpp(p->fmt);
    int x0 = p->x, x1 = MIN(p->x + p->dw, w);
    int y0 = p->y, y1 = MIN(p->y + p->dh, h);
    int csc = 0, cw = 0, last_sy = -1;
    bool full = false;
    uint8_t *ysrc, *usrc = NULL, *vsrc = NULL;
    size_t row_bytes;
    bool fast;

    if (!p->nplanes || p->sw <= 0 || p->sh <= 0 || x0 >= x1 || y0 >= y1 ||
        p->sw > HVS_MAX_WIDTH) {
        return;
    }
    if (d0) {
        fixed = CTL0_ALPHA_MASK(p->ctl0) == ALPHA_MASK_FIXED_6D;
    } else {
        fixed = CTL2_ALPHA_MODE(p->ctl2) == ALPHA_MODE_FIXED;
    }
    if (!hvs_fmt_has_alpha(p->fmt) || yuv) {
        fixed = true;
    }
    if (yuv) {
        bool en = d0 ? p->ctl2 & CTL2_6D_CSC_ENABLE :
                       p->ctl2 & CTL2_6C_CSC_ENABLE;

        csc = d0 ? CTL2_6D_CSC(p->ctl2) : CTL2_6C_CSC(p->ctl2);
        if (!en || csc > 5) {
            csc = 0;
        }
        full = csc >= 3;
        cw = (p->sw + 1) / 2;
    }

    row_bytes = (size_t)p->sw * bpp;
    /* RGB line or Y; Cb; Cr; scratch for hvs_yuv_fetch() */
    hvs_ensure_src(s, row_bytes + 2 * cw + 10 * cw + 16);
    ysrc = s->src;
    if (yuv) {
        usrc = ysrc + row_bytes;
        vsrc = usrc + cw;
    }
    fast = !yuv && p->fmt == FMT_RGBA8888 && p->order == ORD_ARGB &&
           fixed && palpha == 0xff && p->dw == p->sw && !p->hflip;

    for (int y = y0; y < y1; y++) {
        int sy = (int64_t)(y - p->y) * p->sh / p->dh;
        uint32_t *d = dst + (size_t)y * stride;

        if (sy != last_sy) {
            if (yuv) {
                hvs_yuv_fetch(s, p, sy, ysrc, usrc, vsrc, vsrc + cw);
            } else {
                hvs_dma_rw(s, hvs_row_addr(p, 0, sy), ysrc, row_bytes, false);
            }
            last_sy = sy;
        }
        if (fast) {
            memcpy(d + x0, ysrc + 4 * (x0 - p->x), 4 * (x1 - x0));
            continue;
        }
        for (int x = x0; x < x1; x++) {
            int sx = (int64_t)(x - p->x) * p->sw / p->dw;
            uint32_t px, a, o;

            if (p->hflip) {
                sx = p->sw - 1 - sx;
            }
            if (yuv) {
                px = hvs_yuv(hvs_csc[csc], full, ysrc[sx], usrc[sx / 2],
                             vsrc[sx / 2]);
            } else {
                px = hvs_unpack(p->fmt, p->order, ysrc + sx * bpp);
            }

            if (fixed) {
                a = palpha;
            } else {
                a = px >> 24;
                if (p->ctl2 & CTL2_ALPHA_MIX) {
                    a = a * palpha / 255;
                }
            }
            if (a == 0xff && (fixed || !premult || palpha == 0xff)) {
                d[x] = px & 0xffffff;
                continue;
            }
            o = d[x];
            {
                uint32_t sa = premult && !fixed ? palpha : a;
                uint32_t r = (((px >> 16) & 0xff) * sa +
                              ((o >> 16) & 0xff) * (255 - a)) / 255;
                uint32_t g = (((px >> 8) & 0xff) * sa +
                              ((o >> 8) & 0xff) * (255 - a)) / 255;
                uint32_t b = ((px & 0xff) * sa + (o & 0xff) * (255 - a)) / 255;

                d[x] = MIN(r, 255) << 16 | MIN(g, 255) << 8 | MIN(b, 255);
            }
        }
    }
}

static uint32_t hvs_background(BCM2712HVSState *s, int ch)
{
    uint32_t r, g, b;

    if (!(hvs_chan_get(s, ch, CH_CTRL1) & CTRL1_BGENB)) {
        return 0;
    }
    if (hvs_is_d0(s)) {
        uint32_t b0 = hvs_chan_get(s, ch, CH_BGND);
        uint32_t b1 = hvs_chan_get(s, ch, CH_BGND1);

        g = extract32(b0, 24, 8);
        b = extract32(b0, 8, 8);
        r = extract32(b1, 8, 8);
    } else {
        uint32_t bg = hvs_chan_get(s, ch, CH_BGND);

        r = extract32(bg, 16, 8);
        g = extract32(bg, 8, 8);
        b = extract32(bg, 0, 8);
    }
    return r << 16 | g << 8 | b;
}

/* Composite the frame channel @ch scans into @dst */
static void hvs_compose(BCM2712HVSState *s, int ch, uint32_t *dst,
                        int stride, int w, int h)
{
    uint32_t bg = hvs_background(s, ch);
    unsigned i = s->chan[ch].lact;
    HVSPlane p;
    int n;

    for (int y = 0; y < h; y++) {
        uint32_t *d = dst + (size_t)y * stride;

        for (int x = 0; x < w; x++) {
            d[x] = bg;
        }
    }
    for (int planes = 0; planes < 64; planes++) {
        n = hvs_parse_plane(s, i, &p);
        if (!n) {
            break;
        }
        hvs_draw_plane(s, &p, dst, stride, w, h);
        i += n;
    }
}

/* ---------------------------------------------------------------------- */
/* Consoles */

static bool hvs_output_active(BCM2712HVSState *s, int n)
{
    BCM2712HVSOutput *o = &s->out[n];

    return (s->regs[SCALER6_CONTROL / 4] & SCALER6_CONTROL_HVS_EN) &&
           (o->regs[PV_CONTROL / 4] & PV_CONTROL_EN) &&
           (o->regs[PV_V_CONTROL / 4] & PV_VCONTROL_VIDEN) &&
           hvs_chan_enabled(s, n) &&
           (!s->hdmi[n] || bcm2712_hdmi_connected(s->hdmi[n]));
}

static void hvs_output_invalidate(void *opaque)
{
}

static bool hvs_output_update(void *opaque)
{
    BCM2712HVSOutput *o = opaque;
    BCM2712HVSState *s = o->hvs;
    DisplaySurface *surface = qemu_console_surface(o->con);
    int w, h;

    if (!hvs_output_active(s, o->index)) {
        /* No signal */
        if (o->active || !surface ||
            surface_width(surface) != HVS_NO_SIGNAL_W ||
            surface_height(surface) != HVS_NO_SIGNAL_H) {
            qemu_console_resize(o->con, HVS_NO_SIGNAL_W, HVS_NO_SIGNAL_H);
            surface = qemu_console_surface(o->con);
            memset(surface_data(surface), 0,
                   surface_stride(surface) * surface_height(surface));
            qemu_console_update_full(o->con);
        }
        o->active = false;
        return true;
    }

    w = CTRL0_FWIDTH(hvs_chan_get(s, o->index, CH_CTRL0)) + 1;
    h = CTRL0_LINES(hvs_chan_get(s, o->index, CH_CTRL0)) + 1;
    if (!surface || surface_width(surface) != w ||
        surface_height(surface) != h) {
        qemu_console_resize(o->con, w, h);
        surface = qemu_console_surface(o->con);
    }
    hvs_compose(s, o->index, surface_data(surface),
                surface_stride(surface) / 4, w, h);
    qemu_console_update_full(o->con);
    o->active = true;
    return true;
}

static const GraphicHwOps hvs_output_ops = {
    .invalidate = hvs_output_invalidate,
    .gfx_update = hvs_output_update,
};

/* The OS drives the HVS: HDMI0 is its output from now on */
static void hvs_take_console(BCM2712HVSState *s)
{
    if (s->fb_taken || !s->fb || !s->fb->con) {
        return;
    }
    s->out[0].con = s->fb->con;
    s->out[0].active = true;            /* repaint at the next update */
    qemu_graphic_console_set_hwops(s->out[0].con, &hvs_output_ops,
                                   &s->out[0]);
    s->fb_taken = true;
}

static void hvs_release_console(BCM2712HVSState *s)
{
    if (s->fb_taken) {
        bcm2835_fb_reclaim_console(s->fb);
        s->fb_taken = false;
    }
}

/* ---------------------------------------------------------------------- */
/* HVS registers */

static uint64_t hvs_read(void *opaque, hwaddr addr, unsigned size)
{
    BCM2712HVSState *s = opaque;
    int ch, reg = hvs_chan_reg(s, addr, &ch);

    switch (reg) {
    case CH_STATUS:
        return hvs_chan_status(s, ch);
    case CH_DL:
        return s->chan[ch].lact;
    case CH_NONE:
        break;
    default:
        return s->regs[addr / 4];
    }
    switch (addr) {
    case SCALER6_VERSION:
        return hvs_is_d0(s) ? SCALER6_VERSION_D0 : SCALER6_VERSION_C0;
    case SCALER6_CXM_SIZE:
        return SCALER6_DLIST_WORDS;
    case SCALER6_LBM_SIZE:
        return 0x400;
    case SCALER6_UBM_SIZE:
        return 0x400;
    case SCALER6_COBA_SIZE:
    case SCALER6_COB_SIZE:
        return 0x7800;
    }
    return s->regs[addr / 4];
}

static void hvs_write(void *opaque, hwaddr addr, uint64_t value,
                      unsigned size)
{
    BCM2712HVSState *s = opaque;
    int ch, reg = hvs_chan_reg(s, addr, &ch);
    uint32_t old = s->regs[addr / 4];

    switch (reg) {
    case CH_STATUS:
    case CH_DL:
        return;
    case CH_CTRL0:
        if (value & CTRL0_RESET) {
            s->chan[ch].frcnt = 0;
        }
        value &= ~CTRL0_RESET;
        s->regs[addr / 4] = value;
        if ((value & CTRL0_ENB) && !(old & CTRL0_ENB)) {
            /* The channel starts with the list installed */
            s->chan[ch].lact = LPTRS_HEADE(hvs_chan_get(s, ch, CH_LPTRS));
            s->chan[ch].frame_start = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        }
        return;
    case CH_NONE:
        break;
    default:
        s->regs[addr / 4] = value;
        return;
    }
    switch (addr) {
    case SCALER6_VERSION:
    case SCALER6_CXM_SIZE:
    case SCALER6_LBM_SIZE:
    case SCALER6_UBM_SIZE:
    case SCALER6_COBA_SIZE:
    case SCALER6_COB_SIZE:
        return;
    }
    s->regs[addr / 4] = value;
    if (addr == SCALER6_CONTROL && (value & SCALER6_CONTROL_HVS_EN)) {
        hvs_take_console(s);
    }
}

static const MemoryRegionOps hvs_ops = {
    .read = hvs_read,
    .write = hvs_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

/* ---------------------------------------------------------------------- */
/* Pixel valves */

static void pv_update_irq(BCM2712HVSOutput *o)
{
    qemu_set_irq(o->hvs->irq[BCM2712_HVS_IRQ_PV0 + o->index],
                 !!(o->regs[PV_INTSTAT / 4] & o->regs[PV_INTEN / 4]));
}

static bool pv_running(BCM2712HVSOutput *o)
{
    return (o->regs[PV_CONTROL / 4] & PV_CONTROL_EN) &&
           (o->regs[PV_V_CONTROL / 4] & PV_VCONTROL_VIDEN);
}

static void pv_update_timer(BCM2712HVSOutput *o)
{
    BCM2712HVSState *s = o->hvs;
    BCM2712HVSChannel *c = &s->chan[o->index];
    uint32_t ha = o->regs[PV_HORZA / 4], hb = o->regs[PV_HORZB / 4];
    uint32_t va = o->regs[PV_VERTA / 4], vb = o->regs[PV_VERTB / 4];
    uint64_t htotal, vtotal, rate = 0;
    int64_t period;

    if (!pv_running(o)) {
        timer_del(o->timer);
        o->period_ns = 0;
        c->line_ns = 0;
        return;
    }
    htotal = (ha >> 16) + (ha & 0xffff) + (hb >> 16) + (hb & 0xffff);
    vtotal = (va >> 16) + (va & 0xffff) + (vb >> 16) + (vb & 0xffff);
    if (s->hdmi[o->index]) {
        rate = bcm2712_hdmi_pixel_rate(s->hdmi[o->index]);
    }
    if (rate && htotal && vtotal) {
        period = htotal * vtotal * NANOSECONDS_PER_SECOND / rate;
    } else {
        period = NANOSECONDS_PER_SECOND / 60;
    }
    period = MAX(period, NANOSECONDS_PER_SECOND / 1000);
    period = MIN(period, NANOSECONDS_PER_SECOND);
    c->vtotal = vtotal;
    c->line_ns = vtotal ? period / vtotal : 0;
    if (period != o->period_ns || !timer_pending(o->timer)) {
        o->period_ns = period;
        o->next_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + period;
        timer_mod(o->timer, o->next_ns);
    }
}

bool bcm2712_hvs_output_mode(BCM2712HVSState *s, int n, BCM2712HVSMode *m)
{
    BCM2712HVSOutput *o;
    uint32_t ha, hb, va, vb;

    if (n < 0 || n >= BCM2712_HVS_OUTPUTS) {
        return false;
    }
    o = &s->out[n];
    if (!pv_running(o) ||
        (s->hdmi[n] && !bcm2712_hdmi_connected(s->hdmi[n]))) {
        return false;
    }
    ha = o->regs[PV_HORZA / 4];
    hb = o->regs[PV_HORZB / 4];
    va = o->regs[PV_VERTA / 4];
    vb = o->regs[PV_VERTB / 4];
    /* HORZA: back porch, sync; HORZB: front porch, active (VERT alike) */
    m->hactive = hb & 0xffff;
    m->vactive = vb & 0xffff;
    m->htotal = (ha >> 16) + (ha & 0xffff) + (hb >> 16) + m->hactive;
    m->vtotal = (va >> 16) + (va & 0xffff) + (vb >> 16) + m->vactive;
    m->pixel_rate = s->hdmi[n] ? bcm2712_hdmi_pixel_rate(s->hdmi[n]) : 0;
    if (!m->pixel_rate && o->period_ns) {
        m->pixel_rate = (uint64_t)m->htotal * m->vtotal *
                        NANOSECONDS_PER_SECOND / o->period_ns;
    }
    return true;
}

/* Start of vertical front porch: a new frame for the HVS, and vblank */
static void pv_tick(void *opaque)
{
    BCM2712HVSOutput *o = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!pv_running(o) || !o->period_ns) {
        return;
    }
    hvs_chan_frame(o->hvs, o->index);
    o->regs[PV_INTSTAT / 4] |= PV_INT_VFP_START;
    pv_update_irq(o);
    o->next_ns += o->period_ns;
    if (o->next_ns <= now) {
        /* Fell behind (host load): skip the frames rather than catch up */
        o->next_ns = now + o->period_ns;
    }
    timer_mod(o->timer, o->next_ns);
}

static uint64_t pv_read(void *opaque, hwaddr addr, unsigned size)
{
    BCM2712HVSOutput *o = opaque;

    switch (addr) {
    case PV_CONTROL:
        return o->regs[addr / 4] & ~PV_CONTROL_FIFO_CLR;
    case PV_STAT:
        return 0;
    }
    return o->regs[addr / 4];
}

static void pv_write(void *opaque, hwaddr addr, uint64_t value,
                     unsigned size)
{
    BCM2712HVSOutput *o = opaque;

    switch (addr) {
    case PV_INTSTAT:
        o->regs[addr / 4] &= ~value;
        pv_update_irq(o);
        return;
    case PV_STAT:
        return;
    }
    o->regs[addr / 4] = value;
    switch (addr) {
    case PV_INTEN:
        pv_update_irq(o);
        break;
    case PV_CONTROL:
    case PV_V_CONTROL:
    case PV_HORZA:
    case PV_HORZB:
    case PV_VERTA:
    case PV_VERTB:
        pv_update_timer(o);
        break;
    }
}

static const MemoryRegionOps pv_ops = {
    .read = pv_read,
    .write = pv_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

/* ---------------------------------------------------------------------- */
/* MOP / MOPLET writeback */

static void txp_pack(uint32_t fmt, uint32_t px, bool alpha, uint8_t *d)
{
    uint32_t r = (px >> 16) & 0xff, g = (px >> 8) & 0xff, b = px & 0xff;
    uint32_t a = alpha ? 0xff : 0xff;

    switch (fmt) {
    case 13:        /* ARGB8888 */
        stl_le_p(d, a << 24 | r << 16 | g << 8 | b);
        break;
    case 12:        /* ABGR8888 */
        stl_le_p(d, a << 24 | b << 16 | g << 8 | r);
        break;
    case 15:        /* RGBA8888 */
        stl_le_p(d, r << 24 | g << 16 | b << 8 | a);
        break;
    case 14:        /* BGRA8888 */
        stl_le_p(d, b << 24 | g << 16 | r << 8 | a);
        break;
    case 9:         /* RGB888 */
        d[0] = b;
        d[1] = g;
        d[2] = r;
        break;
    case 8:         /* BGR888 */
        d[0] = r;
        d[1] = g;
        d[2] = b;
        break;
    case 7:         /* RGB565 */
        stw_le_p(d, (r >> 3) << 11 | (g >> 2) << 5 | (b >> 3));
        break;
    case 6:         /* BGR565 */
        stw_le_p(d, (b >> 3) << 11 | (g >> 2) << 5 | (r >> 3));
        break;
    default:
        stl_le_p(d, a << 24 | r << 16 | g << 8 | b);
        break;
    }
}

static int txp_bpp(uint32_t fmt)
{
    switch (fmt) {
    case 6: case 7: case 0: case 1: case 2: case 3:
        return 2;
    case 8: case 9:
        return 3;
    }
    return 4;
}

static void txp_go(BCM2712HVSState *s, int t)
{
    uint32_t *r = s->txp_regs[t];
    uint32_t ctrl = r[TXP_DST_CTRL / 4];
    int ch = t == 0 ? 2 : 1;
    hwaddr high = t == 0 ? TXP_DST_PTR_HIGH_MOP : TXP_DST_PTR_HIGH_MOPLET;
    uint64_t addr = (uint64_t)(r[high / 4] & 0xff) << 32 | r[TXP_DST_PTR / 4];
    uint32_t pitch = r[TXP_DST_PITCH / 4];
    int w = (r[TXP_DIM / 4] & 0xffff) + 1;
    int h = (r[TXP_DIM / 4] >> 16) + 1;
    uint32_t fmt = TXP_FORMAT(ctrl);
    int bpp = txp_bpp(fmt);
    g_autofree uint32_t *frame = NULL;
    g_autofree uint8_t *line = NULL;

    hvs_chan_frame(s, ch);
    if (hvs_chan_enabled(s, ch) && w <= HVS_MAX_WIDTH && h <= HVS_MAX_LINES) {
        frame = g_new(uint32_t, (size_t)w * h);
        line = g_malloc((size_t)w * bpp);
        hvs_compose(s, ch, frame, w, w, h);
        for (int y = 0; y < h; y++) {
            for (int x = 0; x < w; x++) {
                txp_pack(fmt, frame[(size_t)y * w + x],
                         ctrl & TXP_ALPHA_ENABLE, line + x * bpp);
            }
            hvs_dma_rw(s, addr + (uint64_t)y * pitch, line, (size_t)w * bpp,
                       true);
        }
    }
    r[TXP_DST_CTRL / 4] &= ~(TXP_GO | TXP_BUSY);
    if (ctrl & TXP_EI) {
        qemu_irq_pulse(s->irq[BCM2712_HVS_IRQ_MOP + t]);
    }
}

static uint64_t txp_read(void *opaque, hwaddr addr, unsigned size, int t)
{
    BCM2712HVSState *s = opaque;

    return s->txp_regs[t][addr / 4];
}

static void txp_write(void *opaque, hwaddr addr, uint64_t value,
                      unsigned size, int t)
{
    BCM2712HVSState *s = opaque;

    s->txp_regs[t][addr / 4] = value;
    if (addr == TXP_DST_CTRL && (value & TXP_GO)) {
        txp_go(s, t);
    }
}

static uint64_t mop_read(void *o, hwaddr a, unsigned sz)
{
    return txp_read(o, a, sz, 0);
}

static void mop_write(void *o, hwaddr a, uint64_t v, unsigned sz)
{
    txp_write(o, a, v, sz, 0);
}

static uint64_t moplet_read(void *o, hwaddr a, unsigned sz)
{
    return txp_read(o, a, sz, 1);
}

static void moplet_write(void *o, hwaddr a, uint64_t v, unsigned sz)
{
    txp_write(o, a, v, sz, 1);
}

static const MemoryRegionOps txp_ops[BCM2712_HVS_NUM_TXP] = {
    {
        .read = mop_read,
        .write = mop_write,
        .endianness = DEVICE_LITTLE_ENDIAN,
        .valid.min_access_size = 4,
        .valid.max_access_size = 4,
    }, {
        .read = moplet_read,
        .write = moplet_write,
        .endianness = DEVICE_LITTLE_ENDIAN,
        .valid.min_access_size = 4,
        .valid.max_access_size = 4,
    },
};

/* ---------------------------------------------------------------------- */

static void bcm2712_hvs_reset(DeviceState *dev)
{
    BCM2712HVSState *s = BCM2712_HVS(dev);

    memset(s->regs, 0, BCM2712_HVS_SIZE);
    memset(s->chan, 0, sizeof(s->chan));
    memset(s->txp_regs, 0, sizeof(s->txp_regs));
    for (int i = 0; i < BCM2712_HVS_OUTPUTS; i++) {
        memset(s->out[i].regs, 0, sizeof(s->out[i].regs));
        timer_del(s->out[i].timer);
        s->out[i].period_ns = 0;
    }
    for (int i = 0; i < BCM2712_HVS_NUM_IRQ; i++) {
        qemu_irq_lower(s->irq[i]);
    }
    hvs_release_console(s);
}

static void bcm2712_hvs_init(Object *obj)
{
    BCM2712HVSState *s = BCM2712_HVS(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    s->regs = g_malloc0(BCM2712_HVS_SIZE);
    memory_region_init_io(&s->hvs_mr, obj, &hvs_ops, s, "bcm2712-hvs",
                          BCM2712_HVS_SIZE);
    sysbus_init_mmio(sbd, &s->hvs_mr);
    for (int i = 0; i < BCM2712_HVS_OUTPUTS; i++) {
        g_autofree char *name = g_strdup_printf("bcm2712-pixelvalve%d", i);

        s->out[i].hvs = s;
        s->out[i].index = i;
        memory_region_init_io(&s->pv_mr[i], obj, &pv_ops, &s->out[i], name,
                              BCM2712_HVS_PV_SIZE);
        sysbus_init_mmio(sbd, &s->pv_mr[i]);
    }
    memory_region_init_io(&s->txp_mr[0], obj, &txp_ops[0], s, "bcm2712-mop",
                          BCM2712_HVS_TXP_SIZE);
    sysbus_init_mmio(sbd, &s->txp_mr[0]);
    memory_region_init_io(&s->txp_mr[1], obj, &txp_ops[1], s,
                          "bcm2712-moplet", BCM2712_HVS_TXP_SIZE);
    sysbus_init_mmio(sbd, &s->txp_mr[1]);
    for (int i = 0; i < BCM2712_HVS_NUM_IRQ; i++) {
        sysbus_init_irq(sbd, &s->irq[i]);
    }
}

static void bcm2712_hvs_realize(DeviceState *dev, Error **errp)
{
    BCM2712HVSState *s = BCM2712_HVS(dev);

    if (s->dma_mr) {
        address_space_init(&s->dma_as, s->dma_mr, "bcm2712-hvs-dma");
    }

    for (int i = 0; i < BCM2712_HVS_OUTPUTS; i++) {
        BCM2712HVSOutput *o = &s->out[i];

        o->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, pv_tick, o);
        if (i == 0 && s->fb) {
            continue;           /* HDMI0 borrows the fw frame buffer's */
        }
        o->con = qemu_graphic_console_create(dev, i, &hvs_output_ops, o);
        o->own_console = true;
        qemu_console_resize(o->con, HVS_NO_SIGNAL_W, HVS_NO_SIGNAL_H);
    }
}

static void bcm2712_hvs_finalize(Object *obj)
{
    BCM2712HVSState *s = BCM2712_HVS(obj);

    g_free(s->regs);
    g_free(s->src);
}

static int bcm2712_hvs_post_load(void *opaque, int version_id)
{
    BCM2712HVSState *s = opaque;

    if (s->regs[SCALER6_CONTROL / 4] & SCALER6_CONTROL_HVS_EN) {
        hvs_take_console(s);
    }
    return 0;
}

static const VMStateDescription vmstate_bcm2712_hvs_chan = {
    .name = "bcm2712-hvs-channel",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(frcnt, BCM2712HVSChannel),
        VMSTATE_UINT16(lact, BCM2712HVSChannel),
        VMSTATE_INT64(frame_start, BCM2712HVSChannel),
        VMSTATE_INT64(line_ns, BCM2712HVSChannel),
        VMSTATE_UINT32(vtotal, BCM2712HVSChannel),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_bcm2712_hvs_out = {
    .name = "bcm2712-hvs-output",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, BCM2712HVSOutput, BCM2712_HVS_PV_SIZE / 4),
        VMSTATE_TIMER_PTR(timer, BCM2712HVSOutput),
        VMSTATE_INT64(period_ns, BCM2712HVSOutput),
        VMSTATE_INT64(next_ns, BCM2712HVSOutput),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_bcm2712_hvs = {
    .name = TYPE_BCM2712_HVS,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = bcm2712_hvs_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_BUFFER_POINTER_UNSAFE(regs, BCM2712HVSState, 0,
                                      BCM2712_HVS_SIZE),
        VMSTATE_STRUCT_ARRAY(chan, BCM2712HVSState, BCM2712_HVS_CHANNELS, 1,
                             vmstate_bcm2712_hvs_chan, BCM2712HVSChannel),
        VMSTATE_STRUCT_ARRAY(out, BCM2712HVSState, BCM2712_HVS_OUTPUTS, 1,
                             vmstate_bcm2712_hvs_out, BCM2712HVSOutput),
        VMSTATE_UINT32_2DARRAY(txp_regs, BCM2712HVSState,
                               BCM2712_HVS_NUM_TXP, BCM2712_HVS_TXP_SIZE / 4),
        VMSTATE_END_OF_LIST()
    }
};

static const Property bcm2712_hvs_props[] = {
    DEFINE_PROP_UINT32("stepping", BCM2712HVSState, stepping, 0xd0),
    DEFINE_PROP_LINK("hdmi0", BCM2712HVSState, hdmi[0], TYPE_BCM2712_HDMI,
                     BCM2712HDMIState *),
    DEFINE_PROP_LINK("hdmi1", BCM2712HVSState, hdmi[1], TYPE_BCM2712_HDMI,
                     BCM2712HDMIState *),
    DEFINE_PROP_LINK("fb", BCM2712HVSState, fb, TYPE_BCM2835_FB,
                     BCM2835FBState *),
    DEFINE_PROP_LINK("dma-mr", BCM2712HVSState, dma_mr, TYPE_MEMORY_REGION,
                     MemoryRegion *),
};

static void bcm2712_hvs_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = bcm2712_hvs_realize;
    device_class_set_legacy_reset(dc, bcm2712_hvs_reset);
    device_class_set_props(dc, bcm2712_hvs_props);
    dc->vmsd = &vmstate_bcm2712_hvs;
    dc->desc = "BCM2712 HVS, pixel valves and MOP/MOPLET";
    dc->user_creatable = false;
}

static const TypeInfo bcm2712_hvs_info = {
    .name = TYPE_BCM2712_HVS,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(BCM2712HVSState),
    .instance_init = bcm2712_hvs_init,
    .instance_finalize = bcm2712_hvs_finalize,
    .class_init = bcm2712_hvs_class_init,
};

static void bcm2712_hvs_register_types(void)
{
    type_register_static(&bcm2712_hvs_info);
}

type_init(bcm2712_hvs_register_types)
