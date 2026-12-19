/*
 * Sony IMX708, IMX477 and IMX500 image sensors (Raspberry Pi Camera
 * Module 3, High Quality Camera and AI Camera)
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * These Sony sensors share the SMIA/CCS register layout Linux's imx708,
 * imx477 and imx500 drivers program (CCI: I2C, 16-bit register
 * addresses, auto-increment, big-endian multi-byte values):
 *
 *   0x0000      module id (imx708: bit 1 wide lens, bit 7 no IR filter)
 *   0x0016      chip id (0x0708, 0x0477, 0x0500)
 *   0x0100      mode select: 1 = streaming
 *   0x0101      orientation: bit 0 h-flip, bit 1 v-flip (the readout,
 *               so the Bayer order follows)
 *   0x0112      CSI data format (0x0a0a RAW10, 0x0c0c RAW12, 0x0808 RAW8)
 *   0x013a      temperature (degrees C, signed)
 *   0x0202      coarse integration time (lines)
 *   0x0204      analogue gain: 1024 / (1024 - x)
 *   0x020e      digital gain, 8.8 fixed point
 *   0x0220      imx708: bit 0 on-sensor HDR (2x2 combined output)
 *   0x0301..    PLL: the pixel rate is INCK / PRE_PLL_CLK_DIV (0x0305) *
 *               PLL_MULTIPLIER (0x0306) / VT_SYS_CLK_DIV (0x0303) /
 *               VT_PIX_CLK_DIV (0x0301) * 4 (pixels per clock)
 *   0x0340      frame length (lines), 0x0342 line length (pixel clocks)
 *   0x0344..    analogue crop (x/y start/end in the active array)
 *   0x034c      x/y output size
 *   0x0408..    digital crop (x/y offset, width, height) after binning
 *   0x0600      test pattern (1 solid, 2 colour bars, 3 grey fade, 4 PN9)
 *   0x0602..    test pattern R, Gr, B, Gb
 *   0x0900      binning enable, 0x0901 binning type (0x22: 2x2)
 *   0x3100      long exposure: frame length and exposure << this
 *
 * While streaming, each frame is sent as SMIA embedded data (CSI-2 data
 * type 0x12: the registers libcamera's helpers parse, tagged as the
 * sensor does it, with the dummy bytes of the RAW packing) and then the
 * Bayer image, cropped, binned and scaled from the pixel array as the
 * registers say.  The IMX708's embedded data also carries its PDAF line:
 * 16x12 phase/confidence regions saying how far the lens (a DW9817 VCM,
 * the "vcm" link) is from focusing the scene at "focus-mdioptres", and the
 * image is blurred by that same defocus, so libcamera's autofocus (PDAF
 * and contrast) converges on it.
 *
 * The array sees the scene of hw/media/camera_scene.c through the
 * inverse of the colour matrix of the module's Raspberry Pi tuning, a
 * reflectance of 1.0 reaching full scale in 10 ms at unity gain (twice
 * as fast in the IMX708's binned modes, as its tuning expects).  The
 * lens darkens the corners as the tuning's lens shading correction
 * expects ("shading" property).  The modules are mounted upside down
 * (the overlays' rotation=180) except the AI Camera; libcamera's flips
 * then make the image upright.
 */

#include "qemu/osdep.h"
#include <math.h>
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "hw/i2c/i2c.h"
#include "hw/core/qdev-properties.h"
#include "hw/media/camera_scene.h"
#include "hw/media/csi2.h"
#include "hw/media/sony_ccs.h"
#include "hw/media/dw9807.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "trace.h"

#define CCS_REGS                0x10000

#define R_MODULE_ID             0x0000
#define R_CHIP_ID               0x0016
#define R_MODE_SELECT           0x0100
#define R_ORIENTATION           0x0101
#define R_CSI_DATA_FORMAT       0x0112
#define R_TEMP_CTRL             0x0138
#define R_TEMPERATURE           0x013a
#define R_EXPOSURE              0x0202
#define R_ANALOG_GAIN           0x0204
#define R_DIGITAL_GAIN          0x020e
#define R_HDR_MODE              0x0220
#define R_HDR_RATIO             0x0222
#define R_VT_PIX_CLK_DIV        0x0301
#define R_VT_SYS_CLK_DIV        0x0303
#define R_PRE_PLL_CLK_DIV       0x0305
#define R_PLL_MULTIPLIER        0x0306
#define R_FRM_LENGTH            0x0340
#define R_LINE_LENGTH           0x0342
#define R_X_ADD_STA             0x0344
#define R_Y_ADD_STA             0x0346
#define R_X_ADD_END             0x0348
#define R_Y_ADD_END             0x034a
#define R_X_OUTPUT_SIZE         0x034c
#define R_Y_OUTPUT_SIZE         0x034e
#define R_DIG_CROP_X            0x0408
#define R_DIG_CROP_Y            0x040a
#define R_DIG_CROP_W            0x040c
#define R_DIG_CROP_H            0x040e
#define R_TEST_PATTERN          0x0600
#define R_TESTP_RED             0x0602
#define R_BINNING_MODE          0x0900
#define R_BINNING_TYPE          0x0901
#define R_LONG_EXP_SHIFT        0x3100

#define CCS_INCK_HZ             24000000.0
#define CCS_VT_LANES            4

/* SMIA embedded data tags */
#define EMB_LINE_START          0x0a
#define EMB_LINE_END            0x07
#define EMB_REG_HI              0xaa
#define EMB_REG_LO              0xa5
#define EMB_REG_VALUE           0x5a
#define EMB_DUMMY               0x55

/* IMX708 PDAF grid */
#define PDAF_COLS               16
#define PDAF_ROWS               12

typedef struct SonyCCSModel {
    const char *name;
    uint16_t chip_id;
    unsigned array_w, array_h;
    unsigned rotation;          /* as the overlay mounts it */
    double pixel_rate;          /* before the PLL is programmed */
    double binned_gain;         /* sensitivity of the binned modes */
    unsigned emb_lines;         /* embedded data lines per frame... */
    unsigned emb_max;           /* ...within the driver's buffer (bytes) */
    bool pdaf;                  /* IMX708: PDAF line, HDR mode */
} SonyCCSModel;

/* Per module variant: colour and the lens of an IMX708 */
typedef struct SonyCCSVariant {
    double ccm[3][3];
    double wb[2];               /* R/G, B/G */
    /* the tuning's lens map (dioptres -> VCM code) and PDAF gain */
    double map_d[2], map_lens[2];
    double pdaf_gain;
    double blur_per_dioptre;    /* full array pixels */
    double vignetting[10];      /* see camera_scene.h */
} SonyCCSVariant;

struct SonyCCSClass {
    I2CSlaveClass parent_class;
    const SonyCCSModel *model;
};

struct SonyCCSState {
    I2CSlave parent_obj;

    uint8_t regs[CCS_REGS];
    uint16_t addr;
    uint8_t nbytes;
    bool streaming;
    uint32_t sequence;
    int64_t next_frame;
    QEMUTimer *timer;

    CameraScene scene;
    const SonyCCSVariant *variant;
    uint16_t *frame, *tmp, *xmap;
    size_t frame_size;
    uint16_t *emb;
    size_t emb_size;

    CSI2FrameHandler *handler;
    void *handler_opaque;

    /* properties */
    char *image;
    uint32_t rotation;
    bool moving;
    bool noise;
    bool shading;
    bool wide;
    bool noir;
    int32_t temperature;
    uint32_t focus_mdioptres;   /* where the scene is, 1/1000 dioptre */
    DW9807State *vcm;
};

/* Colour matrices and grey of the Raspberry Pi tunings, near 4600 K */
static const SonyCCSVariant imx708_variants[4] = {
    [0] = {     /* imx708 */
        .ccm = { { 1.52972, -0.35168, -0.17804 },
                 { -0.28309, 1.67098, -0.38788 },
                 { 0.01695, -0.57209, 1.55515 } },
        .wb = { 0.5168, 0.5419 },
        .map_d = { 0.0, 15.0 }, .map_lens = { 445, 925 },
        .pdaf_gain = -0.016, .blur_per_dioptre = 12,
        .vignetting = { 0.99176, 1.32799, 0.35849, -0.06841, -0.29986,
                        0.03732, 0.21403, 0.01107, 0.21220, -0.02956 },
    },
    [1] = {     /* imx708_wide */
        .ccm = { { 1.55581, -0.35422, -0.20158 },
                 { -0.31805, 1.79309, -0.47505 },
                 { -0.01256, -0.54489, 1.55746 } },
        .wb = { 0.4482, 0.5813 },
        .map_d = { 0.0, 35.0 }, .map_lens = { 420, 920 },
        .pdaf_gain = -0.03, .blur_per_dioptre = 6,
        .vignetting = { 0.97552, 2.04956, 0.68671, -0.01097, 1.22392,
                        0.03567, -1.58451, -0.07761, -0.45690, 0.10223 },
    },
    [2] = {     /* imx708_noir */
        .ccm = { { 1.42941, -0.38178, -0.04764 },
                 { -0.31421, 1.55925, -0.24504 },
                 { -0.01141, -0.62987, 1.64129 } },
        .wb = { 0.5168, 0.5419 },
        .map_d = { 0.0, 15.0 }, .map_lens = { 445, 925 },
        .pdaf_gain = -0.016, .blur_per_dioptre = 12,
        .vignetting = { 0.99176, 1.32799, 0.35849, -0.06841, -0.29986,
                        0.03732, 0.21403, 0.01107, 0.21220, -0.02956 },
    },
    [3] = {     /* imx708_wide_noir */
        .ccm = { { 1.55581, -0.35422, -0.20158 },
                 { -0.31805, 1.79309, -0.47505 },
                 { -0.01256, -0.54489, 1.55746 } },
        .wb = { 0.4482, 0.5813 },
        .map_d = { 0.0, 35.0 }, .map_lens = { 420, 920 },
        .pdaf_gain = -0.03, .blur_per_dioptre = 6,
        .vignetting = { 0.97552, 2.04956, 0.68671, -0.01097, 1.22392,
                        0.03567, -1.58451, -0.07761, -0.45690, 0.10223 },
    },
};

static const SonyCCSVariant imx477_variant = {
    .ccm = { { 2.15423, -0.98143, -0.17279 },
             { -0.38131, 2.14763, -0.76632 },
             { -0.10069, -0.54383, 1.64452 } },
    .wb = { 0.3031, 0.6573 },
    .vignetting = { 1.00170, 0.30769, 0.19696, -0.11798, -0.03985, -0.06258,
                    0.02035, 0.02237, 0.06784, 0.11409 },
};

static const SonyCCSVariant imx500_variant = {
    .ccm = { { 1.61538, -0.38095, -0.23443 },
             { -0.38067, 1.96743, -0.58675 },
             { -0.05282, -0.52277, 1.57559 } },
    .wb = { 0.4752, 0.6046 },
    .vignetting = { 0.98625, 1.35544, 0.77743, -0.26525, 0.14818, 0.09248,
                    -0.10146, -0.10565, 0.31853, 0.30613 },
};

static const SonyCCSModel *ccs_model(SonyCCSState *s)
{
    return SONY_CCS_GET_CLASS(s)->model;
}

static unsigned ccs_r16(SonyCCSState *s, unsigned a)
{
    return s->regs[a] << 8 | s->regs[a + 1];
}

static void ccs_w16(SonyCCSState *s, unsigned a, unsigned v)
{
    s->regs[a] = v >> 8;
    s->regs[a + 1] = v;
}

/* ---------------------------------------------------------------------- */
/* Timing and geometry */

static double ccs_pixel_rate(SonyCCSState *s)
{
    unsigned pix = s->regs[R_VT_PIX_CLK_DIV], sys = s->regs[R_VT_SYS_CLK_DIV];
    unsigned pre = s->regs[R_PRE_PLL_CLK_DIV];
    unsigned mpy = ccs_r16(s, R_PLL_MULTIPLIER) & 0x7ff;

    if (!pix || !sys || !pre || !mpy) {
        return ccs_model(s)->pixel_rate;
    }
    return CCS_INCK_HZ / pre * mpy / sys / pix * CCS_VT_LANES;
}

static unsigned ccs_shift(SonyCCSState *s)
{
    return MIN(s->regs[R_LONG_EXP_SHIFT] & 7, 7);
}

static unsigned ccs_line_length(SonyCCSState *s)
{
    return MAX(ccs_r16(s, R_LINE_LENGTH), 256);
}

static int64_t ccs_frame_ns(SonyCCSState *s)
{
    uint64_t fll = (uint64_t)MAX(ccs_r16(s, R_FRM_LENGTH), 16) << ccs_shift(s);

    return (int64_t)((double)fll * ccs_line_length(s) / ccs_pixel_rate(s) *
                     1e9);
}

static bool ccs_hdr(SonyCCSState *s)
{
    return ccs_model(s)->pdaf && (s->regs[R_HDR_MODE] & 1);
}

typedef struct CCSWindow {
    unsigned w, h;              /* output */
    unsigned x0, y0, x1, y1;    /* analogue crop, in the array */
    unsigned binh, binv;
    unsigned dcx, dcy, dcw, dch;    /* digital crop, binned pixels */
} CCSWindow;

static bool ccs_window(SonyCCSState *s, CCSWindow *win)
{
    const SonyCCSModel *m = ccs_model(s);
    unsigned bw, bh;

    win->w = ccs_r16(s, R_X_OUTPUT_SIZE);
    win->h = ccs_r16(s, R_Y_OUTPUT_SIZE);
    win->x0 = MIN(ccs_r16(s, R_X_ADD_STA), m->array_w - 2);
    win->y0 = MIN(ccs_r16(s, R_Y_ADD_STA), m->array_h - 2);
    win->x1 = MIN(MAX(ccs_r16(s, R_X_ADD_END), win->x0 + 1), m->array_w - 1);
    win->y1 = MIN(MAX(ccs_r16(s, R_Y_ADD_END), win->y0 + 1), m->array_h - 1);
    win->binh = win->binv = 1;
    if (s->regs[R_BINNING_MODE] & 1) {
        win->binh = MAX(s->regs[R_BINNING_TYPE] >> 4, 1);
        win->binv = MAX(s->regs[R_BINNING_TYPE] & 15, 1);
    }
    if (ccs_hdr(s)) {
        /* the HDR mode combines each 2x2 quad of the Quad Bayer array */
        win->binh = win->binv = 2;
    }
    bw = (win->x1 - win->x0 + 1) / win->binh;
    bh = (win->y1 - win->y0 + 1) / win->binv;
    win->dcx = ccs_r16(s, R_DIG_CROP_X) & ~1;
    win->dcy = ccs_r16(s, R_DIG_CROP_Y) & ~1;
    if (win->dcx >= bw) {
        win->dcx = 0;
    }
    if (win->dcy >= bh) {
        win->dcy = 0;
    }
    win->dcw = ccs_r16(s, R_DIG_CROP_W);
    win->dch = ccs_r16(s, R_DIG_CROP_H);
    if (!win->dcw || win->dcx + win->dcw > bw) {
        win->dcw = bw - win->dcx;
    }
    if (!win->dch || win->dcy + win->dch > bh) {
        win->dch = bh - win->dcy;
    }
    if (!win->w || !win->h || win->w > m->array_w || win->h > m->array_h) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad output size %ux%u\n",
                      m->name, win->w, win->h);
        return false;
    }
    return true;
}

/* Array offset (from the readout start) of output pixel x of w */
static unsigned ccs_map(unsigned x, unsigned w, unsigned dc, unsigned dcw,
                        unsigned bin)
{
    /* whole Bayer quads, keeping the colour of the pixel within one */
    unsigned q = (unsigned)((uint64_t)(x >> 1) * (dcw / 2) / MAX(w / 2, 1));

    return ((dc >> 1) + q) * 2 * bin + (x & 1);
}

/* ---------------------------------------------------------------------- */
/* Lens (IMX708 + DW9817) */

static double ccs_lens_dioptres(SonyCCSState *s)
{
    const SonyCCSVariant *v = s->variant;
    double pos = dw9807_position(s->vcm);

    return v->map_d[0] + (pos - v->map_lens[0]) *
           (v->map_d[1] - v->map_d[0]) / (v->map_lens[1] - v->map_lens[0]);
}

/* How far, in dioptres, the lens is from focusing the scene */
static double ccs_defocus(SonyCCSState *s)
{
    if (!s->vcm) {
        return 0;
    }
    return ccs_lens_dioptres(s) - s->focus_mdioptres / 1000.0;
}

/*
 * Box blur of radius r over each colour plane of the Bayer frame: rows,
 * then columns (with running sums per column, row by row, to stay in the
 * cache).
 */
static void ccs_blur(SonyCCSState *s, unsigned w, unsigned h, unsigned r)
{
    uint32_t *acc;
    uint16_t *src = s->frame, *line;

    s->tmp = g_renew(uint16_t, s->tmp, (size_t)w * h + w);
    line = s->tmp + (size_t)w * h;
    for (unsigned y = 0; y < h; y++) {
        uint16_t *p = src + (size_t)y * w;

        memcpy(line, p, w * sizeof(*line));
        for (unsigned par = 0; par < 2 && par < w; par++) {
            unsigned cnt = (w - par + 1) / 2;
            uint32_t sum = 0;
            int lo = 0, hi = -1;

            for (unsigned i = 0; i < cnt; i++) {
                int want_lo = MAX((int)i - (int)r, 0);
                int want_hi = MIN(i + r, cnt - 1);

                while (hi < want_hi) {
                    sum += line[par + 2 * ++hi];
                }
                while (lo < want_lo) {
                    sum -= line[par + 2 * lo++];
                }
                p[par + 2 * i] = sum / (hi - lo + 1);
            }
        }
    }

    /* columns: the result goes to tmp, then back */
    acc = g_new(uint32_t, w);
    for (unsigned par = 0; par < 2 && par < h; par++) {
        unsigned cnt = (h - par + 1) / 2;
        int lo = 0, hi = -1;

        memset(acc, 0, w * sizeof(*acc));
        for (unsigned i = 0; i < cnt; i++) {
            int want_lo = MAX((int)i - (int)r, 0);
            int want_hi = MIN(i + r, cnt - 1);
            uint16_t *out = s->tmp + (size_t)(par + 2 * i) * w;
            unsigned n;

            while (hi < want_hi) {
                const uint16_t *row = src + (size_t)(par + 2 * ++hi) * w;

                for (unsigned x = 0; x < w; x++) {
                    acc[x] += row[x];
                }
            }
            while (lo < want_lo) {
                const uint16_t *row = src + (size_t)(par + 2 * lo++) * w;

                for (unsigned x = 0; x < w; x++) {
                    acc[x] -= row[x];
                }
            }
            n = hi - lo + 1;
            for (unsigned x = 0; x < w; x++) {
                out[x] = acc[x] / n;
            }
        }
    }
    g_free(acc);
    memcpy(src, s->tmp, (size_t)w * h * sizeof(*src));
}

/* ---------------------------------------------------------------------- */
/* Embedded data */

typedef struct EmbWriter {
    uint16_t *buf;
    size_t len, pos, line_start;
    unsigned bits;
} EmbWriter;

static bool emb_dummy_here(EmbWriter *e)
{
    size_t o = e->pos - e->line_start;

    switch (e->bits) {
    case 10:
        return (o + 1) % 5 == 0;
    case 12:
        return (o + 1) % 3 == 0;
    case 14:
        return o % 7 >= 4;
    default:
        return false;
    }
}

static void emb_byte(EmbWriter *e, uint8_t b)
{
    while (e->pos < e->len && emb_dummy_here(e)) {
        e->buf[e->pos++] = EMB_DUMMY;
    }
    if (e->pos < e->len) {
        e->buf[e->pos++] = b;
    }
}

static void emb_regs(EmbWriter *e, SonyCCSState *s, unsigned first,
                     unsigned count)
{
    emb_byte(e, EMB_REG_HI);
    emb_byte(e, first >> 8);
    emb_byte(e, EMB_REG_LO);
    emb_byte(e, first & 0xff);
    for (unsigned i = 0; i < count; i++) {
        emb_byte(e, EMB_REG_VALUE);
        emb_byte(e, s->regs[first + i]);
    }
}

/*
 * PDAF line of the IMX708: a 2-entry header, then per region an 11-bit
 * confidence and an 11-bit signed phase in the first 3 bytes of each
 * entry (bits / 2 bytes).  Phase times the tuning's pdaf_gain is the
 * focus change, in dioptres, that brings the scene into focus.
 */
static void ccs_pdaf_line(SonyCCSState *s, uint16_t *p, size_t len,
                          unsigned bits)
{
    size_t step = bits / 2;
    double defocus = ccs_defocus(s);
    int phase = lround(-defocus / s->variant->pdaf_gain);
    unsigned conf = 400;

    phase = MIN(MAX(phase, -1024), 1023);
    if (len < (2 + PDAF_COLS * PDAF_ROWS) * step) {
        return;
    }
    p[0] = 0;
    p[1] = 0x10;
    for (unsigned i = 0; i < PDAF_COLS * PDAF_ROWS; i++) {
        uint16_t *q = p + (2 + i) * step;

        q[0] = conf >> 3;
        q[1] = (conf & 7) << 5 | ((phase >> 6) & 0x1f);
        q[2] = (phase & 0x3f) << 2;
    }
}

static void ccs_send_embedded(SonyCCSState *s, unsigned w, unsigned bits)
{
    const SonyCCSModel *m = ccs_model(s);
    /* lines as long as the image's (16-byte aligned for the buffer) */
    size_t bpl = (size_t)w * bits / 8;
    size_t len = MIN(ROUND_UP(bpl, 16) * m->emb_lines, m->emb_max);
    EmbWriter e = { .bits = bits };
    CSI2Frame f;

    if (len > s->emb_size) {
        s->emb_size = len;
        s->emb = g_renew(uint16_t, s->emb, len);
    }
    for (size_t i = 0; i < len; i++) {
        s->emb[i] = EMB_LINE_END;
    }
    e.buf = s->emb;
    e.len = MIN(bpl, len);
    e.buf[e.pos++] = EMB_LINE_START;
    emb_regs(&e, s, 0x0000, 0x18);      /* module and chip id */
    emb_regs(&e, s, 0x0100, 0x02);      /* mode, orientation */
    emb_regs(&e, s, 0x0112, 0x02);      /* data format */
    emb_regs(&e, s, 0x0136, 0x06);      /* INCK, temperature */
    emb_regs(&e, s, 0x0200, 0x24);      /* integration, gains, HDR */
    emb_regs(&e, s, 0x0300, 0x10);      /* PLL */
    emb_regs(&e, s, 0x0340, 0x10);      /* frame and line length, crop */
    emb_regs(&e, s, 0x0900, 0x03);      /* binning */
    emb_byte(&e, EMB_LINE_END);
    emb_byte(&e, EMB_LINE_END);
    if (m->pdaf && len >= 3 * bpl) {
        ccs_pdaf_line(s, s->emb + 2 * bpl, len - 2 * bpl, bits);
    }

    f.width = len;
    f.height = 1;
    f.bits = 8;
    f.vc = 0;
    f.dt = CSI2_DT_EMBEDDED;
    f.sequence = s->sequence;
    f.pixels = s->emb;
    if (s->handler) {
        s->handler(s->handler_opaque, &f);
    }
}

/* ---------------------------------------------------------------------- */
/* Frames */

static uint16_t ccs_test_pattern(SonyCCSState *s, unsigned tp, unsigned x,
                                 unsigned y, unsigned w, unsigned h,
                                 unsigned c, unsigned site, unsigned max)
{
    switch (tp) {
    case 1:
        /* R, Gr, B, Gb */
        return MIN(ccs_r16(s, R_TESTP_RED + 2 * site), max);
    case 2:
        return camera_colour_bar(x, w, c) ? max : 0;
    case 3:
        return camera_colour_bar(x, w, c) ?
               max * (h - 1 - y) / MAX(h - 1, 1) : 0;
    default:
        return camera_hash32(y * w + x) & max;
    }
}

static void ccs_frame(void *opaque)
{
    SonyCCSState *s = opaque;
    const SonyCCSModel *m = ccs_model(s);
    unsigned bits = s->regs[R_CSI_DATA_FORMAT + 1];
    unsigned max, black, shift = ccs_shift(s);
    bool hflip = s->regs[R_ORIENTATION] & 1;
    bool vflip = s->regs[R_ORIENTATION] & 2;
    unsigned tp = ccs_r16(s, R_TEST_PATTERN);
    unsigned ag = MIN(ccs_r16(s, R_ANALOG_GAIN), 1008);
    double again = 1024.0 / (1024 - ag);
    double dgain = MAX(ccs_r16(s, R_DIGITAL_GAIN), 0x100) / 256.0;
    double line_s = ccs_line_length(s) / ccs_pixel_rate(s);
    double exposure = ((uint64_t)ccs_r16(s, R_EXPOSURE) << shift) * line_s;
    double gain;
    double knee = 0, top = 0;
    int64_t period = ccs_frame_ns(s);
    CCSWindow win;
    uint32_t scale;
    unsigned blur = 0;
    CSI2Frame f;

    if (!s->streaming) {
        return;
    }
    s->next_frame += period;

    if (bits != 8 && bits != 10 && bits != 12) {
        bits = 10;
    }
    if (!ccs_window(s, &win)) {
        timer_mod(s->timer, s->next_frame);
        return;
    }
    max = (1 << bits) - 1;
    black = 64 << bits >> 10;
    gain = again * dgain;
    if (win.binh * win.binv > 1) {
        gain *= m->binned_gain;
    }
    if (ccs_hdr(s)) {
        /*
         * The sensor merges a long and a short exposure (HDR ratio) and
         * compresses the result back into the output range: linear up to
         * a knee, then logarithmic up to ratio times full scale.
         */
        knee = (max - black) * 0.5;
        top = (max - black) * (double)MIN(MAX(s->regs[R_HDR_RATIO], 2), 16);
    }
    /* array value 16384 (reflectance 1) -> max - black in 10 ms */
    scale = MIN(exposure / 0.010 * gain * (max - black) / 16384 * 65536,
                (double)UINT32_MAX);

    if ((size_t)win.w * win.h > s->frame_size) {
        s->frame_size = (size_t)win.w * win.h;
        s->frame = g_renew(uint16_t, s->frame, s->frame_size);
    }
    s->xmap = g_renew(uint16_t, s->xmap, win.w);
    for (unsigned x = 0; x < win.w; x++) {
        unsigned wx = ccs_map(x, win.w, win.dcx, win.dcw, win.binh);

        s->xmap[x] = hflip ? win.x1 - MIN(wx, win.x1 - win.x0) :
                             win.x0 + MIN(wx, win.x1 - win.x0);
    }

    for (unsigned y = 0; y < win.h; y++) {
        unsigned wy = ccs_map(y, win.h, win.dcy, win.dch, win.binv);
        unsigned py = vflip ? win.y1 - MIN(wy, win.y1 - win.y0) :
                              win.y0 + MIN(wy, win.y1 - win.y0);
        uint16_t *out = s->frame + (size_t)y * win.w;

        for (unsigned x = 0; x < win.w; x++) {
            unsigned px = s->xmap[x];
            uint64_t v;

            if (tp) {
                unsigned c = camera_cfa_colour(px, py);
                unsigned site = (px & 1) ? ((py & 1) ? 3 : 1) :
                                           ((py & 1) ? 2 : 0);

                out[x] = ccs_test_pattern(s, tp, x, y, win.w, win.h, c,
                                          site, max);
                continue;
            }
            v = ((uint64_t)camera_scene_pixel(&s->scene, px, py,
                                              s->sequence) * scale) >> 16;
            if (knee && v > knee) {
                double t = MIN(v, top);

                v = knee + (max - black - knee) * log1p((t - knee) / knee) /
                    log1p((top - knee) / knee);
            }
            if (s->noise) {
                /* deterministic noise of about one 10-bit code */
                uint32_t r = camera_hash32(px * 2654435761u ^ py * 40503u ^
                                           s->sequence * 2246822519u);

                v += (((r & 0xff) + (r >> 8 & 0xff) + (r >> 16 & 0xff)) /
                      192) << bits >> 10;
            }
            out[x] = MIN(v + black, max);
        }
    }

    if (s->vcm && !tp) {
        /* defocus blur, scaled from the array to the output */
        double r = fabs(ccs_defocus(s)) * s->variant->blur_per_dioptre *
                   win.w / (win.x1 - win.x0 + 1) / 2;

        blur = MIN(lround(r), 64);
        if (blur) {
            ccs_blur(s, win.w, win.h, blur);
        }
    }

    ccs_send_embedded(s, win.w, bits);

    f.width = win.w;
    f.height = win.h;
    f.bits = bits;
    f.vc = 0;
    f.dt = bits == 8 ? CSI2_DT_RAW8 : bits == 12 ? CSI2_DT_RAW12 :
           CSI2_DT_RAW10;
    f.sequence = s->sequence;
    f.pixels = s->frame;
    trace_sony_ccs_frame(m->name, s->sequence, win.w, win.h, bits,
                         exposure * 1e6, again * 1000, dgain * 1000, blur);
    s->sequence++;
    if (s->handler) {
        s->handler(s->handler_opaque, &f);
    }

    /*
     * Making a frame may take longer than the frame time (full resolution
     * on a slow host): then frames are dropped rather than queued, so the
     * guest keeps running.
     */
    if (s->next_frame <= qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL)) {
        s->next_frame = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + period;
    }
    timer_mod(s->timer, s->next_frame);
}

static void ccs_set_streaming(SonyCCSState *s, bool on)
{
    if (on == s->streaming) {
        return;
    }
    s->streaming = on;
    trace_sony_ccs_streaming(ccs_model(s)->name, on,
                             (unsigned)(ccs_pixel_rate(s) / 1000),
                             ccs_frame_ns(s) / 1000);
    if (on) {
        s->sequence = 0;
        /* the first frame ends one frame time after streaming starts */
        s->next_frame = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                        ccs_frame_ns(s);
        timer_mod(s->timer, s->next_frame);
    } else {
        timer_del(s->timer);
    }
}

/* ---------------------------------------------------------------------- */
/* CCI */

static void ccs_write(SonyCCSState *s, unsigned a, uint8_t v)
{
    trace_sony_ccs_write(ccs_model(s)->name, a, v);
    switch (a) {
    case R_MODULE_ID ... R_MODULE_ID + 1:
    case R_CHIP_ID ... R_CHIP_ID + 1:
    case R_TEMPERATURE:
        return;
    case R_MODE_SELECT:
        s->regs[a] = v & 1;
        ccs_set_streaming(s, v & 1);
        return;
    }
    s->regs[a] = v;
}

static int ccs_event(I2CSlave *i2c, enum i2c_event event)
{
    SonyCCSState *s = SONY_CCS(i2c);

    if (event == I2C_START_SEND) {
        s->nbytes = 0;
    }
    return 0;
}

static int ccs_send(I2CSlave *i2c, uint8_t data)
{
    SonyCCSState *s = SONY_CCS(i2c);

    if (s->nbytes < 2) {
        s->addr = s->nbytes ? (s->addr & 0xff00) | data : data << 8;
        s->nbytes++;
        return 0;
    }
    ccs_write(s, s->addr++, data);
    return 0;
}

static uint8_t ccs_recv(I2CSlave *i2c)
{
    SonyCCSState *s = SONY_CCS(i2c);

    return s->regs[s->addr++];
}

/* ---------------------------------------------------------------------- */

static void ccs_connect(CSI2Source *src, CSI2FrameHandler *handler,
                        void *opaque)
{
    SonyCCSState *s = SONY_CCS(src);

    s->handler = handler;
    s->handler_opaque = opaque;
}

static void ccs_reset(DeviceState *dev)
{
    SonyCCSState *s = SONY_CCS(dev);
    const SonyCCSModel *m = ccs_model(s);

    ccs_set_streaming(s, false);
    memset(s->regs, 0, sizeof(s->regs));
    ccs_w16(s, R_CHIP_ID, m->chip_id);
    if (m->pdaf) {
        ccs_w16(s, R_MODULE_ID, (s->wide ? 0x02 : 0) | (s->noir ? 0x80 : 0));
    }
    s->regs[R_TEMPERATURE] = (int8_t)s->temperature;
    s->regs[R_CSI_DATA_FORMAT] = 0x0a;
    s->regs[R_CSI_DATA_FORMAT + 1] = 0x0a;
    ccs_w16(s, R_ANALOG_GAIN, 0);
    ccs_w16(s, R_DIGITAL_GAIN, 0x100);
    ccs_w16(s, R_EXPOSURE, 1000);
    ccs_w16(s, R_FRM_LENGTH, m->array_h + 64);
    ccs_w16(s, R_LINE_LENGTH, m->array_w * 2);
    ccs_w16(s, R_X_ADD_END, m->array_w - 1);
    ccs_w16(s, R_Y_ADD_END, m->array_h - 1);
    ccs_w16(s, R_X_OUTPUT_SIZE, m->array_w);
    ccs_w16(s, R_Y_OUTPUT_SIZE, m->array_h);
    s->regs[R_BINNING_TYPE] = 0x11;
    s->addr = 0;
    s->nbytes = 0;
}

static void ccs_realize(DeviceState *dev, Error **errp)
{
    SonyCCSState *s = SONY_CCS(dev);
    const SonyCCSModel *m = ccs_model(s);

    if (m->pdaf) {
        s->variant = &imx708_variants[(s->wide ? 1 : 0) | (s->noir ? 2 : 0)];
    } else if (m->chip_id == 0x0477) {
        s->variant = &imx477_variant;
    } else {
        s->variant = &imx500_variant;
    }
    s->scene.width = m->array_w;
    s->scene.height = m->array_h;
    s->scene.rotation = s->rotation == UINT32_MAX ? m->rotation : s->rotation;
    s->scene.moving = s->moving;
    s->scene.vignetting = s->shading ? s->variant->vignetting : NULL;
    if (!camera_scene_build(&s->scene, s->image, s->variant->ccm,
                            s->variant->wb, errp)) {
        return;
    }
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, ccs_frame, s);
}

static void ccs_unrealize(DeviceState *dev)
{
    SonyCCSState *s = SONY_CCS(dev);

    timer_free(s->timer);
    camera_scene_free(&s->scene);
    g_free(s->frame);
    g_free(s->tmp);
    g_free(s->xmap);
    g_free(s->emb);
}

static int ccs_post_load(void *opaque, int version_id)
{
    SonyCCSState *s = opaque;

    if (s->streaming) {
        timer_mod(s->timer, s->next_frame);
    }
    return 0;
}

static const VMStateDescription vmstate_sony_ccs = {
    .name = TYPE_SONY_CCS,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = ccs_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, SonyCCSState),
        VMSTATE_UINT8_ARRAY(regs, SonyCCSState, CCS_REGS),
        VMSTATE_UINT16(addr, SonyCCSState),
        VMSTATE_UINT8(nbytes, SonyCCSState),
        VMSTATE_BOOL(streaming, SonyCCSState),
        VMSTATE_UINT32(sequence, SonyCCSState),
        VMSTATE_INT64(next_frame, SonyCCSState),
        VMSTATE_UINT32(focus_mdioptres, SonyCCSState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property sony_ccs_props[] = {
    DEFINE_PROP_STRING("image", SonyCCSState, image),
    /* default: as the Raspberry Pi overlay mounts the module */
    DEFINE_PROP_UINT32("rotation", SonyCCSState, rotation, UINT32_MAX),
    DEFINE_PROP_BOOL("moving", SonyCCSState, moving, true),
    DEFINE_PROP_BOOL("noise", SonyCCSState, noise, true),
    DEFINE_PROP_BOOL("shading", SonyCCSState, shading, true),
    DEFINE_PROP_INT32("temperature", SonyCCSState, temperature, 35),
};

static const Property imx708_props[] = {
    DEFINE_PROP_BOOL("wide", SonyCCSState, wide, false),
    DEFINE_PROP_BOOL("noir", SonyCCSState, noir, false),
    DEFINE_PROP_LINK("vcm", SonyCCSState, vcm, TYPE_DW9807, DW9807State *),
};

static void ccs_get_lens(Object *obj, Visitor *v, const char *name,
                         void *opaque, Error **errp)
{
    SonyCCSState *s = SONY_CCS(obj);
    double d = s->vcm ? ccs_lens_dioptres(s) : 0;

    visit_type_number(v, name, &d, errp);
}

static void ccs_get_focus(Object *obj, Visitor *v, const char *name,
                          void *opaque, Error **errp)
{
    visit_type_uint32(v, name, &SONY_CCS(obj)->focus_mdioptres, errp);
}

static void ccs_set_focus(Object *obj, Visitor *v, const char *name,
                          void *opaque, Error **errp)
{
    uint32_t val;

    if (visit_type_uint32(v, name, &val, errp)) {
        SONY_CCS(obj)->focus_mdioptres = val;
    }
}

static void ccs_init(Object *obj)
{
    /* the scene is 0.5 m away: autofocus has to move the lens */
    SONY_CCS(obj)->focus_mdioptres = 2000;
}

static void sony_ccs_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(oc);
    CSI2SourceClass *cc = CSI2_SOURCE_CLASS(oc);

    dc->realize = ccs_realize;
    dc->unrealize = ccs_unrealize;
    dc->vmsd = &vmstate_sony_ccs;
    device_class_set_legacy_reset(dc, ccs_reset);
    device_class_set_props(dc, sony_ccs_props);
    k->event = ccs_event;
    k->send = ccs_send;
    k->recv = ccs_recv;
    cc->connect = ccs_connect;
}

static const SonyCCSModel imx708_model = {
    .name = "imx708", .chip_id = 0x0708,
    .array_w = 4608, .array_h = 2592, .rotation = 180,
    .pixel_rate = 595200000, .binned_gain = 2.0,
    /* 2 lines of registers, PDAF, 2 lines of AE histograms */
    .emb_lines = 5, .emb_max = 5 * 5760,
    .pdaf = true,
};

static const SonyCCSModel imx477_model = {
    .name = "imx477", .chip_id = 0x0477,
    .array_w = 4056, .array_h = 3040, .rotation = 180,
    .pixel_rate = 840000000, .binned_gain = 1.0,
    .emb_lines = 2, .emb_max = 16384,
};

static const SonyCCSModel imx500_model = {
    .name = "imx500", .chip_id = 0x0500,
    .array_w = 4056, .array_h = 3040, .rotation = 0,
    .pixel_rate = 744000000, .binned_gain = 1.0,
    .emb_lines = 2, .emb_max = 2 * ((4056 * 10 / 8 + 15) & ~15),
};

static void imx708_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    SONY_CCS_CLASS(oc)->model = &imx708_model;
    dc->desc = "Sony IMX708 image sensor (Camera Module 3)";
    device_class_set_props(dc, imx708_props);
    object_class_property_add(oc, "focus-mdioptres", "uint32", NULL,
                              ccs_get_focus, ccs_set_focus, NULL, NULL);
    object_class_property_set_description(oc, "focus-mdioptres",
        "Distance of the scene, in 1/1000 dioptre (1000 / metres), which "
        "the lens must focus at for a sharp image (default 2000: 0.5 m)");
    object_class_property_add(oc, "lens-dioptres", "number", NULL,
                              ccs_get_lens,
                              NULL, NULL, NULL);
    object_class_property_set_description(oc, "lens-dioptres",
        "Distance the lens focuses at, in dioptres (from the VCM position)");
}

static void imx477_class_init(ObjectClass *oc, const void *data)
{
    SONY_CCS_CLASS(oc)->model = &imx477_model;
    DEVICE_CLASS(oc)->desc = "Sony IMX477 image sensor (HQ Camera)";
}

static void imx500_class_init(ObjectClass *oc, const void *data)
{
    SONY_CCS_CLASS(oc)->model = &imx500_model;
    DEVICE_CLASS(oc)->desc = "Sony IMX500 image sensor (AI Camera)";
}

static const TypeInfo sony_ccs_types[] = {
    {
        .name = TYPE_SONY_CCS,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(SonyCCSState),
        .instance_init = ccs_init,
        .class_size = sizeof(SonyCCSClass),
        .class_init = sony_ccs_class_init,
        .abstract = true,
        .interfaces = (const InterfaceInfo[]) {
            { TYPE_CSI2_SOURCE },
            { }
        },
    }, {
        .name = TYPE_IMX708,
        .parent = TYPE_SONY_CCS,
        .class_init = imx708_class_init,
    }, {
        .name = TYPE_IMX477,
        .parent = TYPE_SONY_CCS,
        .class_init = imx477_class_init,
    }, {
        .name = TYPE_IMX500,
        .parent = TYPE_SONY_CCS,
        .class_init = imx500_class_init,
    },
};

DEFINE_TYPES(sony_ccs_types)
