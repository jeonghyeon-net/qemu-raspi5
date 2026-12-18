/*
 * Raspberry Pi PiSP Back End (BCM2712 ISP, "raspberrypi,pispbe")
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The ISP back end at 0x1000880000 (SPI 72), behind iommu2, as Linux's
 * pisp_be driver (drivers/media/platform/raspberrypi/pisp_be) and
 * libpisp program it:
 *
 *   0x00 VERSION     0x02252700 (C1) / 0x02252701 (D0)
 *   0x04 CONTROL     QUEUE_JOB | COPY_CONFIG | num_tiles << 16
 *   0x08 TILE_ADDR   address of the job's struct pisp_tile array
 *   0x10 STATUS      bit 0: a job is queued behind the running one
 *   0x14 BATCH_STATUS  done | started << 8 (8-bit job counters)
 *   0x18 INT_EN, 0x1c INT_STATUS (W1C; 1 = job done, 2 = job started)
 *   0x40..           struct pisp_be_config: the 13 buffer addresses in
 *                    its first bytes, then the processing configuration
 *
 * A job is run as a whole image rather than tile by tile: the tiles give
 * each output branch's crop of the input and the part of the output
 * image it fills. The Bayer pipeline does decompression, black level
 * correction, lens shading, white balance gains and demosaicing (bilinear,
 * or by binning when a branch downscales by 1.5 or more); the RGB
 * pipeline the colour matrix, gamma and each branch's colour space
 * conversion, scaling, flips and output format (YUV 4:2:0/4:2:2 planar,
 * semi-planar and interleaved, RGB888, 32-bit RGB, 16-bit RGB).
 * Not modelled: defective pixel correction, green equalisation, temporal
 * and spatial denoise, stitching, colour denoise, chromatic aberration,
 * tone mapping, sharpening, false colour, saturation control, HOG; their
 * enable bits are ignored (TDN/stitch output buffers are not written).
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/media/pisp_be.h"
#include "migration/vmstate.h"
#include "system/dma.h"
#include "trace.h"

#define BE_VERSION              0x00
#define BE_CONTROL              0x04
#define BE_TILE_ADDR_LO         0x08
#define BE_TILE_ADDR_HI         0x0c
#define BE_STATUS               0x10
#define BE_BATCH_STATUS         0x14
#define BE_INTERRUPT_EN         0x18
#define BE_INTERRUPT_STATUS     0x1c
#define BE_AXI                  0x20
#define BE_CONFIG_BASE          0x40

#define BE_CONTROL_QUEUE_JOB    BIT(0)
#define BE_CONTROL_COPY_CONFIG  BIT(1)
#define BE_STATUS_QUEUED        BIT(0)
#define BE_INT_DONE             BIT(0)
#define BE_INT_STARTED          BIT(1)

/* Indices of the buffer addresses */
#define ADDR_INPUT(p)           (p)
#define ADDR_OUTPUT(i, p)       (7 + 3 * (i) + (p))

/* last grid position, just short of the final vertex */
#define LSC_GRID_MAX            (PISP_BE_LSC_GRID_SIZE - 0.000001)

#define L16(x)                  le16_to_cpu(x)
#define L32(x)                  le32_to_cpu(x)

typedef struct PispBeRun {
    PispBeState *s;
    const PispBeConfig *c;
    const uint8_t *regs;
    PispBeTile *tiles;
    unsigned num_tiles;
    unsigned w, h;              /* input */
    unsigned order;
    uint16_t *bayer;            /* w * h, after the Bayer corrections */
    uint16_t *rgb;              /* w * h * 3 when demosaiced, else NULL */
    uint16_t gamma[65536];
    bool use_gamma;
} PispBeRun;

static void pisp_be_update_irq(PispBeState *s)
{
    qemu_set_irq(s->irq, !!(s->int_status & s->int_en));
}

static uint64_t pisp_be_addr(const PispBeRun *r, int n)
{
    return (uint64_t)(uint32_t)ldl_le_p(r->regs + 8 * n + 4) << 32 |
           (uint32_t)ldl_le_p(r->regs + 8 * n);
}

static void pisp_be_dma_write(PispBeState *s, uint64_t addr, const void *buf,
                              size_t len)
{
    if (dma_memory_write(&s->dma_as, addr, buf, len,
                         MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
        qemu_log_mask(LOG_GUEST_ERROR, "pisp-be: DMA write error at 0x%"
                      PRIx64 "\n", addr);
    }
}

/* ---------------------------------------------------------------------- */
/* Bayer pipeline */

static bool pisp_be_read_input(PispBeRun *r)
{
    const PispBeConfig *c = r->c;
    uint32_t fmt = L32(c->input_format.format);
    int32_t stride = L32(c->input_format.stride);
    uint64_t addr = pisp_be_addr(r, ADDR_INPUT(0));
    unsigned w = r->w, h = r->h;
    size_t bpl;
    g_autofree uint8_t *line = NULL;

    if (fmt & PISP_FMT_COMPRESSION_MASK) {
        bpl = ROUND_UP(w, 8);
    } else if ((fmt & PISP_FMT_BPS_MASK) == PISP_FMT_BPS_16) {
        bpl = 2 * w;
    } else if ((fmt & PISP_FMT_BPS_MASK) == PISP_FMT_BPS_8) {
        bpl = w;
    } else if ((fmt & PISP_FMT_BPS_MASK) == PISP_FMT_BPS_10) {
        bpl = DIV_ROUND_UP(w, 3) * 4;
    } else {
        bpl = DIV_ROUND_UP(w, 2) * 3;
    }
    line = g_malloc(bpl + 16);
    for (unsigned y = 0; y < h; y++) {
        uint16_t *out = r->bayer + (size_t)y * w;

        if (dma_memory_read(&r->s->dma_as, addr + (int64_t)y * stride, line,
                            bpl, MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            qemu_log_mask(LOG_GUEST_ERROR, "pisp-be: input read error at 0x%"
                          PRIx64 " (line %u of %ux%u, stride %d)\n",
                          addr + (int64_t)y * stride, y, w, h, stride);
            return false;
        }
        if (fmt & PISP_FMT_COMPRESSION_MASK) {
            pisp_decompress_line(line, out, w, L16(c->decompress.offset),
                                 (fmt & PISP_FMT_COMPRESSION_MASK) >>
                                 PISP_FMT_COMPRESSION_SHIFT);
        } else {
            switch (fmt & PISP_FMT_BPS_MASK) {
            case PISP_FMT_BPS_16:
                for (unsigned x = 0; x < w; x++) {
                    out[x] = lduw_le_p(line + 2 * x);
                }
                break;
            case PISP_FMT_BPS_8:
                for (unsigned x = 0; x < w; x++) {
                    out[x] = line[x] << 8;
                }
                break;
            case PISP_FMT_BPS_10:
                for (unsigned x = 0; x < w; x++) {
                    uint32_t v = ldl_le_p(line + x / 3 * 4);

                    out[x] = ((v >> (10 * (x % 3))) & 0x3ff) << 6;
                }
                break;
            default:
                for (unsigned x = 0; x < w; x++) {
                    const uint8_t *p = line + x / 2 * 3;
                    uint32_t v = p[0] | p[1] << 8 | p[2] << 16;

                    out[x] = ((v >> (12 * (x & 1))) & 0xfff) << 4;
                }
                break;
            }
        }
    }
    return true;
}

static float lsc_gain(uint32_t v, int ch)
{
    static const float scale[4] = { 1024, 512, 256, 128 };
    static const float offset[4] = { -511.5f, 0.5f, 0.5f, 0.5f };
    unsigned range = v >> 30, code = (v >> (10 * ch)) & 1023;

    return (code - offset[range]) / scale[range];
}

static void pisp_be_bayer(PispBeRun *r)
{
    const PispBeConfig *c = r->c;
    uint32_t en = L32(c->bayer_enables);
    unsigned w = r->w, h = r->h;
    unsigned bl[4] = { 0 }, obl = 0;       /* R, Gr, Gb, B */
    uint32_t blscale[4];
    uint32_t wbg[3] = { 1024, 1024, 1024 };
    float (*lsc)[PISP_BE_LSC_GRID_SIZE + 1][3] = NULL;
    double lsc_x0 = 0, lsc_y0 = 0, lsc_sx = 0, lsc_sy = 0;

    if (en & PISP_BE_BAYER_ENABLE_BLC) {
        bl[0] = L16(c->blc.black_level_r);
        bl[1] = L16(c->blc.black_level_gr);
        bl[2] = L16(c->blc.black_level_gb);
        bl[3] = L16(c->blc.black_level_b);
        obl = L16(c->blc.output_black_level);
    }
    for (int i = 0; i < 4; i++) {
        blscale[i] = (65536ull << 16) / (65536 - MIN(bl[i], 65000));
    }
    if (en & PISP_BE_BAYER_ENABLE_WBG) {
        wbg[0] = L16(c->wbg.gain_r);
        wbg[1] = L16(c->wbg.gain_g);
        wbg[2] = L16(c->wbg.gain_b);
    }
    if ((en & PISP_BE_BAYER_ENABLE_LSC) && L16(c->lsc.grid_step_x) &&
        L16(c->lsc.grid_step_y)) {
        lsc = g_malloc(sizeof(*lsc) * (PISP_BE_LSC_GRID_SIZE + 1));
        for (int y = 0; y <= PISP_BE_LSC_GRID_SIZE; y++) {
            for (int x = 0; x <= PISP_BE_LSC_GRID_SIZE; x++) {
                uint32_t v = L32(c->lsc.lut_packed[y][x]);

                for (int ch = 0; ch < 3; ch++) {
                    lsc[y][x][ch] = lsc_gain(v, ch);
                }
            }
        }
        lsc_sx = L16(c->lsc.grid_step_x) / (double)(1 << 18);
        lsc_sy = L16(c->lsc.grid_step_y) / (double)(1 << 18);
        if (r->num_tiles) {
            /* grid position of the image origin, from the first tile */
            const PispBeTile *t = &r->tiles[0];

            lsc_x0 = L32(t->lsc_grid_offset_x) / (double)(1 << 18) -
                     L16(t->input_offset_x) * lsc_sx;
            lsc_y0 = L32(t->lsc_grid_offset_y) / (double)(1 << 18) -
                     L16(t->input_offset_y) * lsc_sy;
        }
    }

    for (unsigned y = 0; y < h; y++) {
        uint16_t *row = r->bayer + (size_t)y * w;
        double gy = 0, fy = 0;
        unsigned iy = 0;

        if (lsc) {
            gy = MIN(MAX(lsc_y0 + y * lsc_sy, 0), LSC_GRID_MAX);
            iy = gy;
            fy = gy - iy;
        }
        for (unsigned x = 0; x < w; x++) {
            int col = pisp_bayer_colour(r->order, x, y);
            int site = col == 0 ? 0 : col == 2 ? 3 :
                       (pisp_bayer_colour(r->order, x ^ 1, y) == 0 ? 1 : 2);
            int64_t v = row[x];

            if (bl[site] || obl) {
                v = ((MAX(v - (int)bl[site], 0) * blscale[site]) >> 16) + obl;
            }
            if (lsc) {
                double gx = MIN(MAX(lsc_x0 + x * lsc_sx, 0), LSC_GRID_MAX);
                unsigned ix = gx;
                double fx = gx - ix;
                double g = (lsc[iy][ix][col] * (1 - fx) +
                            lsc[iy][ix + 1][col] * fx) * (1 - fy) +
                           (lsc[iy + 1][ix][col] * (1 - fx) +
                            lsc[iy + 1][ix + 1][col] * fx) * fy;

                v = v * g;
            }
            v = (v * wbg[col]) >> 10;
            row[x] = MIN(v, 0xffff);
        }
    }
    g_free(lsc);
}

/* Bilinear demosaic of the whole image into r->rgb */
static void pisp_be_demosaic(PispBeRun *r)
{
    unsigned w = r->w, h = r->h;
    const uint16_t *b = r->bayer;

    r->rgb = g_new(uint16_t, (size_t)w * h * 3);
    for (unsigned y = 0; y < h; y++) {
        unsigned ym = y ? y - 1 : y + 1, yp = y + 1 < h ? y + 1 : y - 1;

        for (unsigned x = 0; x < w; x++) {
            unsigned xm = x ? x - 1 : x + 1, xp = x + 1 < w ? x + 1 : x - 1;
            int col = pisp_bayer_colour(r->order, x, y);
            uint16_t *o = r->rgb + ((size_t)y * w + x) * 3;
#define B(xx, yy) ((uint32_t)b[(size_t)(yy) * w + (xx)])
            uint32_t cross = (B(xm, y) + B(xp, y) + B(x, ym) + B(x, yp)) / 4;
            uint32_t diag = (B(xm, ym) + B(xp, ym) + B(xm, yp) +
                             B(xp, yp)) / 4;
            uint32_t horiz = (B(xm, y) + B(xp, y)) / 2;
            uint32_t vert = (B(x, ym) + B(x, yp)) / 2;

            o[col] = B(x, y);
            if (col == 1) {
                /* green site: the colour on this row horizontally */
                int hcol = pisp_bayer_colour(r->order, x ^ 1, y);

                o[hcol] = horiz;
                o[2 - hcol] = vert;
            } else {
                o[1] = cross;
                o[2 - col] = diag;
            }
#undef B
        }
    }
}

/* Average RGB of the Bayer samples in [x0, x1) x [y0, y1) */
static void pisp_be_bin(const PispBeRun *r, unsigned x0, unsigned x1,
                        unsigned y0, unsigned y1, uint32_t out[3])
{
    uint32_t sum[3] = { 0 }, n[3] = { 0 };

    if (x1 - x0 < 2) {
        x1 = MIN(x0 + 2, r->w);
        x0 = x1 - 2;
    }
    if (y1 - y0 < 2) {
        y1 = MIN(y0 + 2, r->h);
        y0 = y1 - 2;
    }
    for (unsigned y = y0; y < y1; y++) {
        const uint16_t *row = r->bayer + (size_t)y * r->w;

        for (unsigned x = x0; x < x1; x++) {
            int col = pisp_bayer_colour(r->order, x, y);

            sum[col] += row[x];
            n[col]++;
        }
    }
    for (int i = 0; i < 3; i++) {
        out[i] = n[i] ? sum[i] / n[i] : 0;
    }
}

/* ---------------------------------------------------------------------- */
/* RGB pipeline */

static void ccm_apply(const PispBeCcm *m, const int32_t in[3], int32_t out[3])
{
    for (int i = 0; i < 3; i++) {
        int64_t v = (int64_t)(int16_t)L16(m->coeffs[3 * i]) * in[0] +
                    (int64_t)(int16_t)L16(m->coeffs[3 * i + 1]) * in[1] +
                    (int64_t)(int16_t)L16(m->coeffs[3 * i + 2]) * in[2] +
                    (int32_t)L32(m->offsets[i]);

        out[i] = MIN(MAX(v >> 10, 0), 0xffff);
    }
}

static void pisp_be_build_gamma(PispBeRun *r)
{
    const uint32_t *lut = r->c->gamma;

    for (unsigned x = 0; x < 65536; x++) {
        unsigned i, x0, sh;
        uint32_t e;

        if (x < 16384) {
            i = x >> 9;
            x0 = i << 9;
            sh = 9;
        } else if (x < 32768) {
            i = 32 + ((x - 16384) >> 10);
            x0 = 16384 + ((i - 32) << 10);
            sh = 10;
        } else {
            i = 48 + ((x - 32768) >> 11);
            x0 = 32768 + ((i - 48) << 11);
            sh = 11;
        }
        e = L32(lut[i]);
        r->gamma[x] = MIN((e & 0xffff) + (((e >> 16) * (x - x0)) >> sh),
                          0xffff);
    }
}

/* Colour of output pixel (ox, oy) of a branch, after the RGB pipeline */
static void pisp_be_pixel(const PispBeRun *r, int branch, double sx,
                          double sy, double fx0, double fy0, unsigned ox,
                          unsigned oy, bool bin, int32_t out[3])
{
    const PispBeConfig *c = r->c;
    uint32_t en = L32(c->rgb_enables);
    double fx = fx0 + ox * sx, fy = fy0 + oy * sy;
    int32_t rgb[3], t[3];

    if (bin) {
        uint32_t v[3];
        unsigned x0 = MAX(fx, 0), y0 = MAX(fy, 0);
        unsigned x1 = MIN((unsigned)(fx + sx), r->w);
        unsigned y1 = MIN((unsigned)(fy + sy), r->h);

        x0 = MIN(x0, r->w - 2);
        y0 = MIN(y0, r->h - 2);
        pisp_be_bin(r, x0, MAX(x1, x0 + 1), y0, MAX(y1, y0 + 1), v);
        for (int i = 0; i < 3; i++) {
            rgb[i] = v[i];
        }
    } else {
        /* bilinear on the demosaiced image, sample centres aligned */
        double px = MIN(MAX(fx + sx / 2 - 0.5, 0), r->w - 1);
        double py = MIN(MAX(fy + sy / 2 - 0.5, 0), r->h - 1);
        unsigned ix = px, iy = py;
        unsigned ix1 = MIN(ix + 1, r->w - 1), iy1 = MIN(iy + 1, r->h - 1);
        double ax = px - ix, ay = py - iy;
        const uint16_t *p00 = r->rgb + ((size_t)iy * r->w + ix) * 3;
        const uint16_t *p01 = r->rgb + ((size_t)iy * r->w + ix1) * 3;
        const uint16_t *p10 = r->rgb + ((size_t)iy1 * r->w + ix) * 3;
        const uint16_t *p11 = r->rgb + ((size_t)iy1 * r->w + ix1) * 3;

        for (int i = 0; i < 3; i++) {
            rgb[i] = (p00[i] * (1 - ax) + p01[i] * ax) * (1 - ay) +
                     (p10[i] * (1 - ax) + p11[i] * ax) * ay + 0.5;
        }
    }

    if (en & PISP_BE_RGB_ENABLE_CCM) {
        ccm_apply(&c->ccm, rgb, t);
        memcpy(rgb, t, sizeof(t));
    }
    /* YCbCr followed by its inverse (around sharpening) cancel out */
    if ((en & PISP_BE_RGB_ENABLE_YCBCR) &&
        !(en & PISP_BE_RGB_ENABLE_YCBCR_INVERSE)) {
        ccm_apply(&c->ycbcr, rgb, t);
        memcpy(rgb, t, sizeof(t));
    }
    if (r->use_gamma) {
        for (int i = 0; i < 3; i++) {
            rgb[i] = r->gamma[rgb[i]];
        }
    }
    if (en & PISP_BE_RGB_ENABLE_CSC(branch)) {
        ccm_apply(&c->csc[branch], rgb, out);
    } else {
        memcpy(out, rgb, sizeof(rgb));
    }
}

static inline uint8_t to8(int32_t v)
{
    return MIN((v + 128) >> 8, 255);
}

static void pisp_be_output(PispBeRun *r, int i)
{
    const PispBeConfig *c = r->c;
    const PispBeOutputFormat *of = &c->output_format[i];
    uint32_t fmt = L32(of->image.format);
    unsigned W = L16(of->image.width), H = L16(of->image.height);
    int32_t stride = L32(of->image.stride), stride2 = L32(of->image.stride2);
    unsigned cx0 = r->w, cx1 = 0, cy0 = r->h, cy1 = 0;
    unsigned ox0 = W, ox1 = 0, oy0 = H, oy1 = 0;
    bool hflip = of->transform & PISP_BE_TRANSFORM_HFLIP;
    bool vflip = of->transform & PISP_BE_TRANSFORM_VFLIP;
    double sx, sy;
    bool bin;
    unsigned sub_x, sub_y, nplanes;
    uint64_t a[3];
    int32_t (*px)[3];
    g_autofree uint8_t *line = NULL;

    if (!W || !H) {
        return;
    }
    /* Crop of the input and part of the output the tiles cover */
    for (unsigned t = 0; t < r->num_tiles; t++) {
        const PispBeTile *tl = &r->tiles[t];
        unsigned ow = L16(tl->output_width[i]), oh = L16(tl->output_height[i]);
        unsigned ix = L16(tl->input_offset_x), iy = L16(tl->input_offset_y);
        unsigned ox, oy;

        if (!ow || !oh) {
            continue;
        }
        cx0 = MIN(cx0, ix + L16(tl->crop_x_start[i]));
        cx1 = MAX(cx1, ix + L16(tl->input_width) - L16(tl->crop_x_end[i]));
        cy0 = MIN(cy0, iy + L16(tl->crop_y_start[i]));
        cy1 = MAX(cy1, iy + L16(tl->input_height) - L16(tl->crop_y_end[i]));
        ox = L16(tl->output_offset_x[i]);
        oy = L16(tl->output_offset_y[i]);
        ox0 = MIN(ox0, ox);
        ox1 = MAX(ox1, ox + ow);
        oy0 = MIN(oy0, oy);
        oy1 = MAX(oy1, oy + oh);
    }
    if (hflip || vflip) {
        /* the whole image is produced, then mirrored */
        ox0 = oy0 = 0;
        ox1 = W;
        oy1 = H;
    }
    if (cx1 <= cx0 || cy1 <= cy0 || ox1 <= ox0 || oy1 <= oy0) {
        cx0 = cy0 = ox0 = oy0 = 0;
        cx1 = r->w;
        cy1 = r->h;
        ox1 = W;
        oy1 = H;
    }
    ox1 = MIN(ox1, W);
    oy1 = MIN(oy1, H);
    cx1 = MIN(cx1, r->w);
    cy1 = MIN(cy1, r->h);
    sx = (double)(cx1 - cx0) / (ox1 - ox0);
    sy = (double)(cy1 - cy0) / (oy1 - oy0);
    bin = sx >= 1.5 && sy >= 1.5;
    if (!bin && !r->rgb) {
        pisp_be_demosaic(r);
    }
    trace_pisp_be_output(i, W, H, fmt, cx0, cy0, cx1 - cx0, cy1 - cy0, bin);

    switch (fmt & PISP_FMT_SAMPLING_MASK) {
    case PISP_FMT_SAMPLING_420:
        sub_x = sub_y = 2;
        break;
    case PISP_FMT_SAMPLING_422:
        sub_x = 2;
        sub_y = 1;
        break;
    default:
        sub_x = sub_y = 1;
        break;
    }
    nplanes = (fmt & PISP_FMT_PLANARITY_MASK) == PISP_FMT_PLANAR ? 3 :
              (fmt & PISP_FMT_PLANARITY_MASK) == PISP_FMT_SEMI_PLANAR ? 2 : 1;
    for (int p = 0; p < 3; p++) {
        a[p] = pisp_be_addr(r, ADDR_OUTPUT(i, p));
    }
    if (!stride2) {
        stride2 = stride;
    }

    /* two output rows at a time (4:2:0 chroma) */
    px = g_malloc(sizeof(*px) * 2 * (size_t)W);
    line = g_malloc((size_t)W * 8 + 64);
    for (unsigned y = oy0; y < oy1; y += sub_y) {
        unsigned rows = MIN(sub_y, oy1 - y);

        for (unsigned k = 0; k < rows; k++) {
            unsigned sy_out = y + k - oy0;

            for (unsigned x = ox0; x < ox1; x++) {
                unsigned sx_out = x - ox0;
                unsigned dx = hflip ? ox1 - 1 - sx_out : x;

                pisp_be_pixel(r, i, sx, sy, cx0, cy0, sx_out, sy_out, bin,
                              px[k * W + dx]);
            }
        }
        for (unsigned k = 0; k < rows; k++) {
            unsigned dy = vflip ? oy1 - 1 - (y + k - oy0) : y + k;
            int32_t (*row)[3] = px + k * W;
            uint64_t la = a[0] + (int64_t)dy * stride;
            size_t len = 0;

            if (!(fmt & PISP_FMT_THREE_CHANNEL)) {
                for (unsigned x = ox0; x < ox1; x++) {
                    line[len++] = to8(row[x][0]);
                }
                la += ox0;
            } else if (nplanes > 1) {
                for (unsigned x = ox0; x < ox1; x++) {
                    line[len++] = to8(row[x][0]);
                }
                la += ox0;
            } else if (sub_x == 2) {
                /* YUYV / UYVY */
                bool sw = fmt & PISP_FMT_ORDER_SWAPPED;

                for (unsigned x = ox0 & ~1; x + 1 < ox1 + 1; x += 2) {
                    unsigned x1 = MIN(x + 1, ox1 - 1);
                    uint8_t y0 = to8(row[x][0]), y1 = to8(row[x1][0]);
                    uint8_t u = to8((row[x][1] + row[x1][1]) / 2);
                    uint8_t v = to8((row[x][2] + row[x1][2]) / 2);

                    if (sw) {
                        line[len++] = u;
                        line[len++] = y0;
                        line[len++] = v;
                        line[len++] = y1;
                    } else {
                        line[len++] = y0;
                        line[len++] = u;
                        line[len++] = y1;
                        line[len++] = v;
                    }
                }
                la += (ox0 & ~1) * 2;
            } else if ((fmt & PISP_FMT_BPS_MASK) == PISP_FMT_BPS_16) {
                for (unsigned x = ox0; x < ox1; x++) {
                    for (int ch = 0; ch < 3; ch++) {
                        int c2 = (fmt & PISP_FMT_ORDER_SWAPPED) ? 2 - ch : ch;

                        stw_le_p(line + len, row[x][c2]);
                        len += 2;
                    }
                }
                la += ox0 * 6;
            } else if (fmt & PISP_FMT_BPP_32) {
                bool sw = fmt & PISP_FMT_ORDER_SWAPPED;

                for (unsigned x = ox0; x < ox1; x++) {
                    if (sw) {
                        line[len++] = 0xff;
                    }
                    for (int ch = 0; ch < 3; ch++) {
                        line[len++] = to8(row[x][ch]);
                    }
                    if (!sw) {
                        line[len++] = 0xff;
                    }
                }
                la += ox0 * 4;
            } else {
                bool sw = fmt & PISP_FMT_ORDER_SWAPPED;

                for (unsigned x = ox0; x < ox1; x++) {
                    for (int ch = 0; ch < 3; ch++) {
                        line[len++] = to8(row[x][sw ? 2 - ch : ch]);
                    }
                }
                la += ox0 * 3;
            }
            pisp_be_dma_write(r->s, la, line, len);
        }
        if ((fmt & PISP_FMT_THREE_CHANNEL) && nplanes > 1) {
            /* chroma for these rows */
            unsigned cy = (vflip ? oy1 - 1 - (y - oy0) - (rows - 1) : y) /
                          sub_y;
            unsigned cx0p = ox0 / sub_x, cx1p = DIV_ROUND_UP(ox1, sub_x);
            g_autofree uint8_t *u = g_malloc(cx1p + 1);
            g_autofree uint8_t *v = g_malloc(cx1p + 1);

            for (unsigned x = cx0p; x < cx1p; x++) {
                int32_t su = 0, sv = 0, n = 0;

                for (unsigned k = 0; k < rows; k++) {
                    for (unsigned j = 0; j < sub_x; j++) {
                        unsigned xx = MIN(x * sub_x + j, ox1 - 1);

                        su += px[k * W + xx][1];
                        sv += px[k * W + xx][2];
                        n++;
                    }
                }
                u[x] = to8(su / n);
                v[x] = to8(sv / n);
            }
            if (nplanes == 3) {
                pisp_be_dma_write(r->s, a[1] + (int64_t)cy * stride2 + cx0p,
                                  u + cx0p, cx1p - cx0p);
                pisp_be_dma_write(r->s, a[2] + (int64_t)cy * stride2 + cx0p,
                                  v + cx0p, cx1p - cx0p);
            } else {
                size_t len = 0;

                for (unsigned x = cx0p; x < cx1p; x++) {
                    line[len++] = u[x];
                    line[len++] = v[x];
                }
                pisp_be_dma_write(r->s,
                                  a[1] + (int64_t)cy * stride2 + 2 * cx0p,
                                  line, len);
            }
        }
    }
    g_free(px);
}

static void pisp_be_run(PispBeState *s, PispBeJob *job)
{
    int64_t t0 = g_get_monotonic_time();
    PispBeRun *r = g_new0(PispBeRun, 1);
    const PispBeConfig *c = (const PispBeConfig *)job->cfg;
    uint32_t ben = L32(c->bayer_enables), ren = L32(c->rgb_enables);

    r->s = s;
    r->c = c;
    r->regs = job->cfg;
    r->w = L16(c->input_format.width);
    r->h = L16(c->input_format.height);
    r->order = c->bayer_order & 3;
    r->num_tiles = MIN(job->num_tiles, PISP_BE_NUM_TILES);
    trace_pisp_be_job(r->w, r->h, ben, ren, r->num_tiles);

    if (!(ben & PISP_BE_BAYER_ENABLE_INPUT) || r->w < 2 || r->h < 2 ||
        (c->bayer_order & PISP_BAYER_GREYSCALE)) {
        qemu_log_mask(LOG_UNIMP, "pisp-be: job without Bayer input "
                      "(enables 0x%x/0x%x) not processed\n", ben, ren);
        goto out;
    }
    r->tiles = g_new0(PispBeTile, MAX(r->num_tiles, 1));
    if (r->num_tiles &&
        dma_memory_read(&s->dma_as, job->tiles, r->tiles,
                        r->num_tiles * sizeof(PispBeTile),
                        MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
        qemu_log_mask(LOG_GUEST_ERROR, "pisp-be: cannot read tiles\n");
        goto out;
    }
    r->bayer = g_new(uint16_t, (size_t)r->w * r->h);
    if (!pisp_be_read_input(r)) {
        goto out;
    }
    pisp_be_bayer(r);
    r->use_gamma = ren & PISP_BE_RGB_ENABLE_GAMMA;
    if (r->use_gamma) {
        pisp_be_build_gamma(r);
    }
    for (int i = 0; i < PISP_BE_NUM_OUTPUTS; i++) {
        if (ren & PISP_BE_RGB_ENABLE_OUTPUT(i)) {
            pisp_be_output(r, i);
        }
    }
out:
    g_free(r->tiles);
    g_free(r->bayer);
    g_free(r->rgb);
    g_free(r);
    trace_pisp_be_job_done(g_get_monotonic_time() - t0);
}

/* ---------------------------------------------------------------------- */
/* Job queue */

static void pisp_be_start(PispBeState *s, const PispBeJob *job)
{
    s->running = *job;
    s->running_valid = true;
    s->started++;
    s->int_status |= BE_INT_STARTED;
    pisp_be_update_irq(s);
    timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + s->job_ns);
}

static void pisp_be_job_done(void *opaque)
{
    PispBeState *s = opaque;

    if (!s->running_valid) {
        return;
    }
    pisp_be_run(s, &s->running);
    s->running_valid = false;
    s->done++;
    s->int_status |= BE_INT_DONE;
    if (s->queued_valid) {
        s->queued_valid = false;
        pisp_be_start(s, &s->queued);
    }
    pisp_be_update_irq(s);
}

static uint64_t pisp_be_read(void *opaque, hwaddr addr, unsigned size)
{
    PispBeState *s = opaque;

    switch (addr) {
    case BE_VERSION:
        return s->version;
    case BE_CONTROL:
        return s->control;
    case BE_TILE_ADDR_LO:
        return s->tile_addr[0];
    case BE_TILE_ADDR_HI:
        return s->tile_addr[1];
    case BE_STATUS:
        return s->queued_valid ? BE_STATUS_QUEUED : 0;
    case BE_BATCH_STATUS:
        return s->done | s->started << 8;
    case BE_INTERRUPT_EN:
        return s->int_en;
    case BE_INTERRUPT_STATUS:
        return s->int_status;
    case BE_AXI:
        return s->axi;
    }
    if (addr >= BE_CONFIG_BASE && addr - BE_CONFIG_BASE + 4 <= sizeof(s->cfg)) {
        return ldl_le_p(s->cfg + addr - BE_CONFIG_BASE);
    }
    return 0;
}

static void pisp_be_write(void *opaque, hwaddr addr, uint64_t val,
                          unsigned size)
{
    PispBeState *s = opaque;

    switch (addr) {
    case BE_CONTROL: {
        PispBeJob job;

        s->control = val;
        if (!(val & BE_CONTROL_QUEUE_JOB)) {
            return;
        }
        memcpy(job.cfg, s->cfg, sizeof(job.cfg));
        job.tiles = (uint64_t)s->tile_addr[1] << 32 | s->tile_addr[0];
        job.num_tiles = val >> 16;
        if (!s->running_valid) {
            pisp_be_start(s, &job);
        } else if (!s->queued_valid) {
            s->queued = job;
            s->queued_valid = true;
        } else {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "pisp-be: job queued while the queue is full\n");
        }
        return;
    }
    case BE_TILE_ADDR_LO:
        s->tile_addr[0] = val;
        return;
    case BE_TILE_ADDR_HI:
        s->tile_addr[1] = val;
        return;
    case BE_INTERRUPT_EN:
        s->int_en = val;
        pisp_be_update_irq(s);
        return;
    case BE_INTERRUPT_STATUS:
        s->int_status &= ~val;
        pisp_be_update_irq(s);
        return;
    case BE_AXI:
        s->axi = val;
        return;
    }
    if (addr >= BE_CONFIG_BASE && addr - BE_CONFIG_BASE + 4 <= sizeof(s->cfg)) {
        stl_le_p(s->cfg + addr - BE_CONFIG_BASE, val);
    }
}

static const MemoryRegionOps pisp_be_ops = {
    .read = pisp_be_read,
    .write = pisp_be_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void pisp_be_reset_hold(Object *obj, ResetType type)
{
    PispBeState *s = PISP_BE(obj);

    timer_del(s->timer);
    s->control = 0;
    s->tile_addr[0] = s->tile_addr[1] = 0;
    s->axi = 0;
    s->int_en = 0;
    s->int_status = 0;
    s->done = s->started = 0;
    memset(s->cfg, 0, sizeof(s->cfg));
    s->running_valid = s->queued_valid = false;
}

static void pisp_be_reset_exit(Object *obj, ResetType type)
{
    pisp_be_update_irq(PISP_BE(obj));
}

static void pisp_be_init(Object *obj)
{
    PispBeState *s = PISP_BE(obj);

    memory_region_init_io(&s->iomem, obj, &pisp_be_ops, s, "pisp-be",
                          PISP_BE_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static void pisp_be_realize(DeviceState *dev, Error **errp)
{
    PispBeState *s = PISP_BE(dev);

    if (!s->dma_mr) {
        error_setg(errp, "pisp-be: 'dma' link not set");
        return;
    }
    address_space_init(&s->dma_as, s->dma_mr, "pisp-be-dma");
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, pisp_be_job_done, s);
}

static void pisp_be_unrealize(DeviceState *dev)
{
    PispBeState *s = PISP_BE(dev);

    timer_free(s->timer);
    address_space_destroy(&s->dma_as);
}

static const VMStateDescription vmstate_pisp_be_job = {
    .name = "pisp-be-job",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(cfg, PispBeJob, PISP_BE_CFG_SIZE),
        VMSTATE_UINT64(tiles, PispBeJob),
        VMSTATE_UINT32(num_tiles, PispBeJob),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_pisp_be = {
    .name = TYPE_PISP_BE,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(control, PispBeState),
        VMSTATE_UINT32_ARRAY(tile_addr, PispBeState, 2),
        VMSTATE_UINT32(axi, PispBeState),
        VMSTATE_UINT32(int_en, PispBeState),
        VMSTATE_UINT32(int_status, PispBeState),
        VMSTATE_UINT8(done, PispBeState),
        VMSTATE_UINT8(started, PispBeState),
        VMSTATE_UINT8_ARRAY(cfg, PispBeState, PISP_BE_CFG_SIZE),
        VMSTATE_STRUCT(running, PispBeState, 1, vmstate_pisp_be_job,
                       PispBeJob),
        VMSTATE_STRUCT(queued, PispBeState, 1, vmstate_pisp_be_job,
                       PispBeJob),
        VMSTATE_BOOL(running_valid, PispBeState),
        VMSTATE_BOOL(queued_valid, PispBeState),
        VMSTATE_TIMER_PTR(timer, PispBeState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property pisp_be_props[] = {
    DEFINE_PROP_LINK("dma", PispBeState, dma_mr, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_UINT32("version", PispBeState, version, 0x02252701),
    DEFINE_PROP_UINT32("job-ns", PispBeState, job_ns, 1000000),
};

static void pisp_be_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->desc = "Raspberry Pi PiSP back end (BCM2712 ISP)";
    dc->realize = pisp_be_realize;
    dc->unrealize = pisp_be_unrealize;
    dc->vmsd = &vmstate_pisp_be;
    dc->user_creatable = false;
    rc->phases.hold = pisp_be_reset_hold;
    rc->phases.exit = pisp_be_reset_exit;
    device_class_set_props(dc, pisp_be_props);
}

static const TypeInfo pisp_be_types[] = {
    {
        .name = TYPE_PISP_BE,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(PispBeState),
        .instance_init = pisp_be_init,
        .class_init = pisp_be_class_init,
    },
};

DEFINE_TYPES(pisp_be_types)
