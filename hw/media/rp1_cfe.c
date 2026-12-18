/*
 * Raspberry Pi RP1 Camera Front End ("raspberrypi,rp1-cfe")
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * One of RP1's two MIPI blocks (csi@110000, csi@128000), as Linux's
 * rp1-cfe driver (drivers/media/platform/raspberrypi/rp1_cfe) drives it:
 *
 *  - DW CSI-2 host + D-PHY (reg 1): a register file with the version,
 *    lanes in stop state and no errors;
 *  - MIPICFG (reg 2): interrupt raw/enable/force/status for the CSI2 DMA
 *    (bit 0) and the Front End (bit 4).  The block is shared with the DSI
 *    host of the same MIPI port (rp1-dsi, dsi@110000/dsi@128000 map this
 *    MIPICFG too): its DSI DMA interrupt comes in on the
 *    RP1_CFE_DSI_DMA_IRQ GPIO input as INTR bit 1;
 *  - CSI2 DMA (reg 0): four channels matching a virtual channel and data
 *    type. A channel writes a frame to the buffer last armed by an ADDR0
 *    write (CSI-2 packed, re-mapped to 16 bits, or PiSP-compressed), or
 *    in FE_STREAMING mode passes it to the Front End;
 *  - PiSP Front End (reg 3): its configuration (struct pisp_fe_config) is
 *    the register file at 0x40; QUEUE takes a snapshot that the next frame
 *    uses. Per frame it applies black level adjustment, then per output
 *    branch crop, Bayer downscale and compression to memory, and computes
 *    the statistics (struct pisp_statistics) libcamera's IPA uses: AWB
 *    zones, the weighted Y histogram, AGC floating regions and row sums,
 *    and focus figures of merit.
 *
 * A frame arrives from the CSI-2 source in one piece: start and end of
 * frame are signalled together once its data is in memory. Channels and
 * the Front End only take a frame (and interrupt) when they have a
 * buffer or a queued job, so all of the driver's nodes see the same
 * frames.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/media/rp1_cfe.h"
#include "migration/vmstate.h"
#include "system/dma.h"
#include "trace.h"

/* CSI2 DMA */
#define CSI2_STATUS             0x000
#define CSI2_IRQ_MASK           0x020
#define CSI2_CTRL               0x024
#define CSI2_CH_CTRL(x)         ((x) * 0x40 + 0x28)
#define CSI2_CH_ADDR0(x)        ((x) * 0x40 + 0x2c)
#define CSI2_CH_STRIDE(x)       ((x) * 0x40 + 0x30)
#define CSI2_CH_LENGTH(x)       ((x) * 0x40 + 0x34)
#define CSI2_CH_DEBUG(x)        ((x) * 0x40 + 0x38)
#define CSI2_CH_ADDR1(x)        ((x) * 0x40 + 0x3c)
#define CSI2_CH_FRAME_SIZE(x)   ((x) * 0x40 + 0x40)
#define CSI2_CH_COMP_CTRL(x)    ((x) * 0x40 + 0x44)

#define IRQ_FS(x)               (BIT(0) << (x))
#define IRQ_FE(x)               (BIT(4) << (x))
#define IRQ_FE_ACK(x)           (BIT(8) << (x))

#define CH_DMA_EN               BIT(0)
#define CH_MODE_SHIFT           1
#define CH_FORCE                BIT(3)
#define CH_AUTO_ARM             BIT(4)
#define CH_VC_SHIFT             5
#define CH_DT_SHIFT             7
#define CH_IRQ_EN_FS            BIT(13)
#define CH_IRQ_EN_FE            BIT(14)
#define CH_IRQ_EN_FE_ACK        BIT(15)
#define CH_PACK_BYTES           BIT(30)

enum {
    CSI2_MODE_NORMAL = 0,
    CSI2_MODE_REMAP = 1,
    CSI2_MODE_COMPRESSED = 2,
    CSI2_MODE_FE_STREAMING = 3,
};

/* DW CSI-2 host */
#define DPHY_VERSION            0x000
#define DPHY_PHY_STOPSTATE      0x04c
#define DPHY_PHY_TST_CTRL1      0x054
#define DPHY_VERSION_VALUE      0x3133302a  /* "130*": v1.30 */

/* MIPICFG */
#define MIPICFG_INTR            0x028
#define MIPICFG_INTE            0x02c
#define MIPICFG_INTF            0x030
#define MIPICFG_INTS            0x034
#define MIPICFG_INT_CSI_DMA     BIT(0)
#define MIPICFG_INT_DSI_DMA     BIT(1)
#define MIPICFG_INT_CSI_HOST    BIT(2)
#define MIPICFG_INT_PISP_FE     BIT(4)

/* PiSP FE */
#define FE_VERSION              0x000
#define FE_CONTROL              0x004
#define FE_STATUS               0x008
#define FE_FRAME_STATUS         0x00c
#define FE_ERROR_STATUS         0x010
#define FE_OUTPUT_STATUS        0x014
#define FE_INT_EN               0x018
#define FE_INT_STATUS           0x01c
#define FE_CONFIG_BASE          0x040
#define FE_VERSION_VALUE        0x00114666

#define FE_CONTROL_QUEUE        BIT(0)
#define FE_CONTROL_ABORT        BIT(1)
#define FE_CONTROL_RESET        BIT(2)

#define FE_INT_EOF              BIT(0)
#define FE_INT_SOF              BIT(1)
#define FE_INT_LINES0           BIT(8)
#define FE_INT_LINES1           BIT(9)
#define FE_INT_STATS            BIT(16)

#define FE_STATUS_QUEUED        BIT(0)

#define L16(x)                  le16_to_cpu(x)
#define L32(x)                  le32_to_cpu(x)

/* ---------------------------------------------------------------------- */
/* Interrupts */

static void rp1_cfe_update_irq(RP1CFEState *s)
{
    uint32_t intr = 0;

    if (s->csi2[CSI2_STATUS / 4]) {
        intr |= MIPICFG_INT_CSI_DMA;
    }
    if (s->dsi_dma_irq) {
        intr |= MIPICFG_INT_DSI_DMA;
    }
    if (s->fe[FE_INT_STATUS / 4] & s->fe[FE_INT_EN / 4]) {
        intr |= MIPICFG_INT_PISP_FE;
    }
    s->mipicfg[MIPICFG_INTR / 4] = intr;
    s->mipicfg[MIPICFG_INTS / 4] = (intr | s->mipicfg[MIPICFG_INTF / 4]) &
                                   s->mipicfg[MIPICFG_INTE / 4];
    qemu_set_irq(s->irq, !!s->mipicfg[MIPICFG_INTS / 4]);
}

/* ---------------------------------------------------------------------- */
/* Memory writes */

static void *rp1_cfe_scratch(void **buf, size_t *size, size_t need)
{
    if (need > *size) {
        *buf = g_realloc(*buf, need);
        *size = need;
    }
    return *buf;
}

static void rp1_cfe_write(RP1CFEState *s, uint64_t addr, const void *buf,
                          size_t len)
{
    if (dma_memory_write(&s->dma_as, addr, buf, len,
                         MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
        qemu_log_mask(LOG_GUEST_ERROR, "rp1-cfe: DMA write error at 0x%"
                      PRIx64 "\n", addr);
    }
}

/* Write one line of 16-bit samples in a PiSP image format */
static void rp1_cfe_write_line(RP1CFEState *s, uint64_t addr,
                               const uint16_t *px, unsigned w,
                               uint32_t format, const PispCompressConfig *cc)
{
    uint8_t *buf = rp1_cfe_scratch((void **)&s->line, &s->line_size,
                                   ROUND_UP(w, 8) * 2 + 16);
    size_t len;

    if (format & PISP_FMT_COMPRESSION_MASK) {
        pisp_compress_line(px, buf, w, cc ? L16(cc->offset) : 0,
                           (format & PISP_FMT_COMPRESSION_MASK) >>
                           PISP_FMT_COMPRESSION_SHIFT);
        len = ROUND_UP(w, 8);
    } else {
        switch (format & PISP_FMT_BPS_MASK) {
        case PISP_FMT_BPS_8:
            for (unsigned x = 0; x < w; x++) {
                buf[x] = px[x] >> 8;
            }
            len = w;
            break;
        case PISP_FMT_BPS_10:   /* 3 samples in 32 bits */
            len = 0;
            for (unsigned x = 0; x < w; x += 3) {
                uint32_t v = 0;

                for (int i = 0; i < 3 && x + i < w; i++) {
                    v |= (uint32_t)(px[x + i] >> 6) << (10 * i);
                }
                stl_le_p(buf + len, v);
                len += 4;
            }
            break;
        case PISP_FMT_BPS_12:   /* 2 samples in 24 bits */
            len = 0;
            for (unsigned x = 0; x < w; x += 2) {
                uint32_t v = px[x] >> 4;

                if (x + 1 < w) {
                    v |= (uint32_t)(px[x + 1] >> 4) << 12;
                }
                buf[len++] = v;
                buf[len++] = v >> 8;
                buf[len++] = v >> 16;
            }
            break;
        default:
            for (unsigned x = 0; x < w; x++) {
                stw_le_p(buf + 2 * x, px[x]);
            }
            len = 2 * w;
            break;
        }
    }
    rp1_cfe_write(s, addr, buf, len);
}

/* ---------------------------------------------------------------------- */
/* PiSP Front End */

static void rp1_cfe_fe_stats(RP1CFEState *s, const PispFeConfig *c,
                             const uint16_t *img, unsigned w, unsigned h)
{
    uint32_t en = L32(c->enables);
    PispFeStats *st = g_new0(PispFeStats, 1);
    unsigned order = c->bayer_order & 3;
    unsigned cx = 0, cy = 0, cw = w, ch = h;
    bool dec = en & PISP_FE_ENABLE_DECIMATE;
    unsigned blc[4] = { 0 }, obl = 0;
    unsigned gr = 306, gg = 601, gb = 117;
    uint64_t addr = (uint64_t)L32(c->stats_addr[1]) << 32 |
                    L32(c->stats_addr[0]);

    if (en & PISP_FE_ENABLE_STATS_CROP) {
        cx = MIN(L16(c->stats_crop.offset_x) & ~1, w);
        cy = MIN(L16(c->stats_crop.offset_y) & ~1, h);
        cw = MIN(L16(c->stats_crop.width), w - cx);
        ch = MIN(L16(c->stats_crop.height), h - cy);
    }
    if (en & PISP_FE_ENABLE_BLC) {
        blc[0] = L16(c->blc.black_level_r);
        blc[1] = L16(c->blc.black_level_gr);
        blc[2] = L16(c->blc.black_level_gb);
        blc[3] = L16(c->blc.black_level_b);
        obl = L16(c->blc.output_black_level);
    }
    if (L16(c->rgby.gain_r) | L16(c->rgby.gain_g) | L16(c->rgby.gain_b)) {
        gr = L16(c->rgby.gain_r);
        gg = L16(c->rgby.gain_g);
        gb = L16(c->rgby.gain_b);
    }

    for (unsigned qy = 0; qy + 1 < ch; qy += 2) {
        const uint16_t *r0 = img + (size_t)(cy + qy) * w + cx;
        const uint16_t *r1 = r0 + w;
        /* stats coordinates: pixels, or quads when decimating */
        unsigned y = dec ? qy / 2 : qy;
        int arow = -1, rrow = -1;

        if (en & PISP_FE_ENABLE_AGC_STATS) {
            int oy = L16(c->agc.offset_y), sy = L16(c->agc.size_y);
            int roy = L16(c->agc.row_offset_y), rsy = L16(c->agc.row_size_y);

            if (sy && (int)y >= oy &&
                ((int)y - oy) / sy < PISP_AGC_STATS_SIZE) {
                arow = ((int)y - oy) / sy;
            }
            if (rsy && (int)y >= roy &&
                ((int)y - roy) / rsy < PISP_AGC_STATS_NUM_ROW_SUMS) {
                rrow = ((int)y - roy) / rsy;
            }
        }
        for (unsigned qx = 0; qx + 1 < cw; qx += 2) {
            unsigned v[4] = { r0[qx], r0[qx + 1], r1[qx], r1[qx + 1] };
            unsigned rgb[3] = { 0 }, n[3] = { 0 };
            unsigned x = dec ? qx / 2 : qx;
            unsigned yv;

            for (int i = 0; i < 4; i++) {
                int col = pisp_bayer_colour(order, cx + qx + (i & 1),
                                            cy + qy + (i >> 1));
                /* BLC black levels are given per R, Gr, Gb, B */
                int site = col == 0 ? 0 : col == 2 ? 3 : (n[1] ? 2 : 1);
                int val = (int)v[i] - (int)blc[site] + (int)obl;

                rgb[col] += MAX(val, 0);
                n[col]++;
            }
            rgb[1] /= MAX(n[1], 1);
            yv = MIN((gr * rgb[0] + gg * rgb[1] + gb * rgb[2]) >> 10, 0xffff);

            if (en & PISP_FE_ENABLE_AWB_STATS) {
                int ox = L16(c->awb.offset_x), oy = L16(c->awb.offset_y);
                int sx = L16(c->awb.size_x), sy = L16(c->awb.size_y);

                if (sx && sy && (int)x >= ox && (int)y >= oy &&
                    ((int)x - ox) / sx < PISP_AWB_STATS_SIZE &&
                    ((int)y - oy) / sy < PISP_AWB_STATS_SIZE &&
                    rgb[0] >= L16(c->awb.r_lo) && rgb[0] <= L16(c->awb.r_hi) &&
                    rgb[1] >= L16(c->awb.g_lo) && rgb[1] <= L16(c->awb.g_hi) &&
                    rgb[2] >= L16(c->awb.b_lo) && rgb[2] <= L16(c->awb.b_hi)) {
                    unsigned z = ((y - oy) / sy) * PISP_AWB_STATS_SIZE +
                                 (x - ox) / sx;

                    st->awb[z].r_sum += rgb[0] >> c->awb.shift;
                    st->awb[z].g_sum += rgb[1] >> c->awb.shift;
                    st->awb[z].b_sum += rgb[2] >> c->awb.shift;
                    st->awb[z].counted++;
                }
            }
            if (en & PISP_FE_ENABLE_AGC_STATS) {
                int ox = L16(c->agc.offset_x), sx = L16(c->agc.size_x);
                int rox = L16(c->agc.row_offset_x);
                int rsx = L16(c->agc.row_size_x);

                if (arow >= 0 && sx && (int)x >= ox &&
                    ((int)x - ox) / sx < PISP_AGC_STATS_SIZE) {
                    unsigned zone = arow * PISP_AGC_STATS_SIZE +
                                    ((int)x - ox) / sx;
                    unsigned wt = (c->agc.weights[zone / 2] >>
                                   ((zone & 1) * 4)) & 15;

                    st->histogram[yv >> 6] += wt;
                }
                if (rrow >= 0 && (int)x >= rox && (int)x < rox + rsx) {
                    st->row_sums[rrow] += yv >> c->agc.row_shift;
                }
                for (int f = 0; f < PISP_FLOATING_STATS_NUM_ZONES; f++) {
                    unsigned fx = L16(c->floating[f].offset_x);
                    unsigned fy = L16(c->floating[f].offset_y);

                    if (x >= fx && x < fx + L16(c->floating[f].size_x) &&
                        y >= fy && y < fy + L16(c->floating[f].size_y)) {
                        st->agc_floating[f].y_sum += yv >> c->agc.float_shift;
                        st->agc_floating[f].counted++;
                        st->awb_floating[f].r_sum += rgb[0];
                        st->awb_floating[f].g_sum += rgb[1];
                        st->awb_floating[f].b_sum += rgb[2];
                        st->awb_floating[f].counted++;
                    }
                }
            }
            if ((en & PISP_FE_ENABLE_CDAF_STATS) && qx + 3 < cw) {
                int ox = L16(c->cdaf.offset_x), oy = L16(c->cdaf.offset_y);
                int sx = L16(c->cdaf.size_x), sy = L16(c->cdaf.size_y);

                if (sx && sy && (int)x >= ox && (int)y >= oy &&
                    ((int)x - ox) / sx < PISP_CDAF_STATS_SIZE &&
                    ((int)y - oy) / sy < PISP_CDAF_STATS_SIZE) {
                    /* squared horizontal gradient of the first green */
                    int gx = pisp_bayer_colour(order, cx + qx, cy + qy) == 1 ?
                             0 : 1;
                    int d = (int)r0[qx + gx + 2] - (int)r0[qx + gx];
                    unsigned z = ((y - oy) / sy) * PISP_CDAF_STATS_SIZE +
                                 (x - ox) / sx;

                    st->foms[z] += (uint64_t)((int64_t)d * d);
                }
            }
        }
    }

    /* little-endian in memory */
    for (unsigned i = 0; i < sizeof(*st) / 4; i++) {
        uint32_t *p = (uint32_t *)st + i;

        *p = cpu_to_le32(*p);
    }
    if (HOST_BIG_ENDIAN) {
        /* 64-bit fields: swap the halves back into place */
        for (int i = 0; i < PISP_FLOATING_STATS_NUM_ZONES; i++) {
            uint32_t *p = (uint32_t *)&st->agc_floating[i].y_sum;
            uint32_t t = p[0];

            p[0] = p[1];
            p[1] = t;
        }
        for (int i = 0; i < PISP_CDAF_STATS_NUM_FOMS; i++) {
            uint32_t *p = (uint32_t *)&st->foms[i];
            uint32_t t = p[0];

            p[0] = p[1];
            p[1] = t;
        }
    }
    rp1_cfe_write(s, addr, st, sizeof(*st));
    g_free(st);
}

static void rp1_cfe_fe_output(RP1CFEState *s, const PispFeConfig *c, int i,
                              const uint16_t *img, unsigned w, unsigned h)
{
    uint32_t en = L32(c->enables);
    unsigned cx = 0, cy = 0, cw = w, chh = h, ow, oh;
    uint32_t fmt = L32(c->ch[i].format.format);
    int32_t stride = L32(c->ch[i].format.stride);
    uint64_t addr = (uint64_t)L32(c->output_addr[i][1]) << 32 |
                    L32(c->output_addr[i][0]);
    uint16_t *line;

    if (en & PISP_FE_ENABLE_CROP(i)) {
        cx = MIN(L16(c->ch[i].crop.offset_x) & ~1, w);
        cy = MIN(L16(c->ch[i].crop.offset_y) & ~1, h);
        cw = MIN(L16(c->ch[i].crop.width), w - cx);
        chh = MIN(L16(c->ch[i].crop.height), h - cy);
    }
    ow = cw;
    oh = chh;
    if (en & PISP_FE_ENABLE_DOWNSCALE(i)) {
        ow = MIN(L16(c->ch[i].downscale.output_width) & ~1, cw);
        oh = MIN(L16(c->ch[i].downscale.output_height) & ~1, chh);
    }
    ow = MIN(ow, L16(c->ch[i].format.width));
    oh = MIN(oh, L16(c->ch[i].format.height));
    if (!ow || !oh) {
        return;
    }
    line = rp1_cfe_scratch((void **)&s->out, &s->out_size,
                           ROUND_UP(ow, 8) * sizeof(uint16_t));

    for (unsigned y = 0; y < oh; y++) {
        if (ow == cw && oh == chh) {
            memcpy(line, img + (size_t)(cy + y) * w + cx, ow * 2);
        } else {
            /* Bayer-preserving box filter over the quads this one covers */
            unsigned qy0 = (y / 2) * (chh / 2) / (oh / 2);
            unsigned qy1 = MAX((y / 2 + 1) * (chh / 2) / (oh / 2), qy0 + 1);

            for (unsigned x = 0; x < ow; x++) {
                unsigned qx0 = (x / 2) * (cw / 2) / (ow / 2);
                unsigned qx1 = MAX((x / 2 + 1) * (cw / 2) / (ow / 2), qx0 + 1);
                uint32_t sum = 0, n = 0;

                for (unsigned qy = qy0; qy < qy1; qy++) {
                    const uint16_t *row = img + (size_t)(cy + 2 * qy +
                                                         (y & 1)) * w + cx;

                    for (unsigned qx = qx0; qx < qx1; qx++) {
                        sum += row[2 * qx + (x & 1)];
                        n++;
                    }
                }
                line[x] = sum / n;
            }
        }
        rp1_cfe_write_line(s, addr + (int64_t)y * stride, line, ow, fmt,
                           (en & PISP_FE_ENABLE_COMPRESS(i)) ?
                           &c->ch[i].compress : NULL);
    }
}

/* Process a frame with the queued job; false if there is none */
static bool rp1_cfe_fe_frame(RP1CFEState *s, const CSI2Frame *f)
{
    int64_t t0 = g_get_monotonic_time();
    const PispFeConfig *c = &s->fe_queued;
    uint32_t en;
    unsigned w = f->width, h = f->height;
    uint16_t *img;

    if (!s->fe_queued_valid) {
        trace_rp1_cfe_fe_drop(f->sequence);
        return false;
    }
    s->fe_queued_valid = false;
    s->fe[FE_STATUS / 4] &= ~FE_STATUS_QUEUED;
    en = L32(c->enables);

    /* the stream, left aligned to 16 bits */
    img = rp1_cfe_scratch((void **)&s->img, &s->img_size,
                          (size_t)w * h * sizeof(uint16_t));
    for (size_t i = 0; i < (size_t)w * h; i++) {
        img[i] = f->pixels[i] << (16 - f->bits);
    }
    if (en & PISP_FE_ENABLE_BLA) {
        unsigned bl[4] = {
            L16(c->bla.black_level_r), L16(c->bla.black_level_gr),
            L16(c->bla.black_level_gb), L16(c->bla.black_level_b),
        };
        int obl = L16(c->bla.output_black_level);
        unsigned order = c->bayer_order & 3;

        for (unsigned y = 0; y < h; y++) {
            for (unsigned x = 0; x < w; x++) {
                int col = pisp_bayer_colour(order, x, y);
                int site = col == 0 ? 0 : col == 2 ? 3 :
                           (pisp_bayer_colour(order, x ^ 1, y) == 0 ? 1 : 2);
                int v = img[(size_t)y * w + x] - (int)bl[site] + obl;

                img[(size_t)y * w + x] = MIN(MAX(v, 0), 0xffff);
            }
        }
    }

    for (int i = 0; i < PISP_FE_NUM_OUTPUTS; i++) {
        if (en & PISP_FE_ENABLE_OUTPUT(i)) {
            rp1_cfe_fe_output(s, c, i, img, w, h);
        }
    }
    if ((en & (PISP_FE_ENABLE_AWB_STATS | PISP_FE_ENABLE_AGC_STATS |
               PISP_FE_ENABLE_CDAF_STATS)) &&
        (L32(c->stats_addr[0]) | L32(c->stats_addr[1]))) {
        rp1_cfe_fe_stats(s, c, img, w, h);
    }

    s->fe_frames++;
    s->fe[FE_FRAME_STATUS / 4] = s->fe_frames & 0xffff;
    s->fe[FE_INT_STATUS / 4] |= FE_INT_SOF | FE_INT_EOF | FE_INT_STATS |
                                FE_INT_LINES0 | FE_INT_LINES1;
    trace_rp1_cfe_fe_frame(f->sequence, w, h, en,
                           g_get_monotonic_time() - t0);
    return true;
}

/* ---------------------------------------------------------------------- */
/* CSI2 DMA */

static void rp1_cfe_csi2_write_frame(RP1CFEState *s, int n, unsigned mode,
                                     const CSI2Frame *f)
{
    RP1CFEChannel *ch = &s->ch[n];
    uint32_t ctrl = s->csi2[CSI2_CH_CTRL(n) / 4];
    uint32_t comp = s->csi2[CSI2_CH_COMP_CTRL(n) / 4];
    unsigned w = f->width, h = f->height;
    uint64_t end = ch->addr + ch->length;
    size_t bpl;
    uint8_t *buf;

    if (f->dt == CSI2_DT_EMBEDDED || (ctrl & CH_PACK_BYTES)) {
        bpl = (size_t)w * f->bits / 8;
    } else {
        bpl = mode == CSI2_MODE_REMAP ? w * 2 :
              mode == CSI2_MODE_COMPRESSED ? ROUND_UP(w, 8) :
              (size_t)w * f->bits / 8;
    }
    buf = rp1_cfe_scratch((void **)&s->line, &s->line_size,
                          MAX(bpl, (size_t)ROUND_UP(w, 8) * 2) + 16);

    for (unsigned y = 0; y < h; y++) {
        const uint16_t *px = f->pixels + (size_t)y * w;
        uint64_t a = ch->addr + (ctrl & CH_PACK_BYTES ? y * bpl :
                                 (uint64_t)y * ch->stride);

        if (a + bpl > end) {
            break;
        }
        if (mode == CSI2_MODE_REMAP || mode == CSI2_MODE_COMPRESSED) {
            uint16_t *l16 = rp1_cfe_scratch((void **)&s->out, &s->out_size,
                                            ROUND_UP(w, 8) * 2);

            for (unsigned x = 0; x < w; x++) {
                l16[x] = px[x] << (16 - f->bits);
            }
            if (mode == CSI2_MODE_REMAP) {
                for (unsigned x = 0; x < w; x++) {
                    stw_le_p(buf + 2 * x, l16[x]);
                }
            } else {
                pisp_compress_line(l16, buf, w, comp & 0xffff,
                                   (comp >> 24) & 3);
            }
        } else if (f->bits == 10) {
            /* CSI-2 RAW10: 4 MSB bytes then a byte of the 4 LSB pairs */
            for (unsigned x = 0; x < w; x += 4) {
                uint8_t lsb = 0;

                for (int i = 0; i < 4; i++) {
                    uint16_t v = x + i < w ? px[x + i] : 0;

                    buf[x / 4 * 5 + i] = v >> 2;
                    lsb |= (v & 3) << (2 * i);
                }
                buf[x / 4 * 5 + 4] = lsb;
            }
        } else if (f->bits == 12) {
            for (unsigned x = 0; x < w; x += 2) {
                uint16_t v0 = px[x], v1 = x + 1 < w ? px[x + 1] : 0;

                buf[x / 2 * 3] = v0 >> 4;
                buf[x / 2 * 3 + 1] = v1 >> 4;
                buf[x / 2 * 3 + 2] = (v0 & 15) | (v1 & 15) << 4;
            }
        } else {
            for (unsigned x = 0; x < w; x++) {
                buf[x] = px[x];
            }
        }
        rp1_cfe_write(s, a, buf, bpl);
    }
}

static void rp1_cfe_rx_frame(void *opaque, const CSI2Frame *f)
{
    RP1CFEState *s = opaque;

    for (int n = 0; n < RP1_CFE_NUM_CHANNELS; n++) {
        RP1CFEChannel *ch = &s->ch[n];
        uint32_t ctrl = s->csi2[CSI2_CH_CTRL(n) / 4];
        unsigned mode = (ctrl >> CH_MODE_SHIFT) & 3;
        unsigned dt = (ctrl >> CH_DT_SHIFT) & 0x3f;
        unsigned vc = (ctrl >> CH_VC_SHIFT) & 3;
        bool done;

        if (!(ctrl & CH_DMA_EN) || vc != f->vc || (dt && dt != f->dt)) {
            continue;
        }
        if (mode == CSI2_MODE_FE_STREAMING) {
            done = rp1_cfe_fe_frame(s, f);
        } else {
            done = ch->armed;
            if (done) {
                rp1_cfe_csi2_write_frame(s, n, mode, f);
                ch->armed = !!(ctrl & CH_AUTO_ARM);
            } else {
                trace_rp1_cfe_csi2_drop(n, f->sequence);
            }
        }
        if (!done) {
            continue;
        }
        ch->frames++;
        s->csi2[CSI2_CH_DEBUG(n) / 4] = (ch->frames & 0xffff) << 16 |
                                        (f->height & 0xffff);
        if (ctrl & CH_IRQ_EN_FS) {
            s->csi2[CSI2_STATUS / 4] |= IRQ_FS(n);
        }
        if (ctrl & CH_IRQ_EN_FE) {
            s->csi2[CSI2_STATUS / 4] |= IRQ_FE(n);
        }
        if (ctrl & CH_IRQ_EN_FE_ACK) {
            s->csi2[CSI2_STATUS / 4] |= IRQ_FE_ACK(n);
        }
        trace_rp1_cfe_csi2_frame(n, mode, f->sequence, f->width, f->height);
    }
    rp1_cfe_update_irq(s);
}

void rp1_cfe_connect_sensor(RP1CFEState *s, Object *sensor)
{
    csi2_source_connect(sensor, rp1_cfe_rx_frame, s);
}

/* ---------------------------------------------------------------------- */
/* Register blocks */

static uint64_t rp1_cfe_csi2_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1CFEState *s = opaque;

    return s->csi2[addr / 4];
}

static void rp1_cfe_csi2_write(void *opaque, hwaddr addr, uint64_t val,
                               unsigned size)
{
    RP1CFEState *s = opaque;
    unsigned n = (addr - 0x28) / 0x40;

    trace_rp1_cfe_csi2_reg_write(addr, val);
    if (addr == CSI2_STATUS) {
        s->csi2[0] &= ~val;
        rp1_cfe_update_irq(s);
        return;
    }
    s->csi2[addr / 4] = val;
    if (addr >= 0x28 && n < RP1_CFE_NUM_CHANNELS &&
        addr == CSI2_CH_ADDR0(n)) {
        RP1CFEChannel *ch = &s->ch[n];
        uint32_t ctrl = s->csi2[CSI2_CH_CTRL(n) / 4];

        if (ctrl & CH_FORCE) {
            /* channel stopped */
            ch->armed = false;
            return;
        }
        ch->addr = ((uint64_t)s->csi2[CSI2_CH_ADDR1(n) / 4] << 32 | val) << 4;
        ch->stride = s->csi2[CSI2_CH_STRIDE(n) / 4] << 4;
        ch->length = s->csi2[CSI2_CH_LENGTH(n) / 4] << 4;
        ch->armed = true;
    }
}

static uint64_t rp1_cfe_dphy_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1CFEState *s = opaque;

    switch (addr) {
    case DPHY_VERSION:
        return DPHY_VERSION_VALUE;
    case DPHY_PHY_STOPSTATE:
        return 0x1000f;         /* clock and data lanes in stop state */
    case DPHY_PHY_TST_CTRL1:
        return s->dphy[addr / 4] & ~0xff00;     /* test data out: 0 */
    case 0x0e0 ... 0x12c:
        return 0;               /* error status: none */
    }
    return s->dphy[addr / 4];
}

static void rp1_cfe_dphy_write(void *opaque, hwaddr addr, uint64_t val,
                               unsigned size)
{
    RP1CFEState *s = opaque;

    s->dphy[addr / 4] = val;
}

static uint64_t rp1_cfe_mipicfg_read(void *opaque, hwaddr addr,
                                     unsigned size)
{
    RP1CFEState *s = opaque;

    return s->mipicfg[addr / 4];
}

static void rp1_cfe_mipicfg_write(void *opaque, hwaddr addr, uint64_t val,
                                  unsigned size)
{
    RP1CFEState *s = opaque;

    switch (addr) {
    case MIPICFG_INTR:
    case MIPICFG_INTS:
        return;
    }
    s->mipicfg[addr / 4] = val;
    rp1_cfe_update_irq(s);
}

static uint64_t rp1_cfe_fe_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1CFEState *s = opaque;

    if (addr == FE_VERSION) {
        return FE_VERSION_VALUE;
    }
    if (addr < FE_CONFIG_BASE) {
        return s->fe[addr / 4];
    }
    addr -= FE_CONFIG_BASE;
    if (addr + 4 <= sizeof(s->fe_cfg)) {
        return ldl_le_p((uint8_t *)&s->fe_cfg + addr);
    }
    return 0;
}

static void rp1_cfe_fe_write(void *opaque, hwaddr addr, uint64_t val,
                             unsigned size)
{
    RP1CFEState *s = opaque;

    if (addr >= FE_CONFIG_BASE) {
        addr -= FE_CONFIG_BASE;
        if (addr + 4 <= sizeof(s->fe_cfg)) {
            stl_le_p((uint8_t *)&s->fe_cfg + addr, val);
        }
        return;
    }
    switch (addr) {
    case FE_VERSION:
    case FE_STATUS:
        return;
    case FE_CONTROL:
        trace_rp1_cfe_fe_control(val);
        if (val & (FE_CONTROL_ABORT | FE_CONTROL_RESET)) {
            s->fe_queued_valid = false;
            s->fe[FE_STATUS / 4] = 0;
        }
        if (val & FE_CONTROL_QUEUE) {
            s->fe_queued = s->fe_cfg;
            s->fe_queued_valid = true;
            s->fe[FE_STATUS / 4] |= FE_STATUS_QUEUED;
        }
        return;
    case FE_INT_STATUS:
        s->fe[addr / 4] &= ~val;
        break;
    default:
        s->fe[addr / 4] = val;
        break;
    }
    rp1_cfe_update_irq(s);
}

#define RP1_CFE_OPS(name) \
    static const MemoryRegionOps rp1_cfe_##name##_ops = {               \
        .read = rp1_cfe_##name##_read,                                  \
        .write = rp1_cfe_##name##_write,                                \
        .endianness = DEVICE_LITTLE_ENDIAN,                             \
        .valid.min_access_size = 4,                                     \
        .valid.max_access_size = 4,                                     \
    }

RP1_CFE_OPS(csi2);
RP1_CFE_OPS(dphy);
RP1_CFE_OPS(mipicfg);
RP1_CFE_OPS(fe);

/* ---------------------------------------------------------------------- */

static void rp1_cfe_reset_hold(Object *obj, ResetType type)
{
    RP1CFEState *s = RP1_CFE(obj);

    memset(s->csi2, 0, sizeof(s->csi2));
    memset(s->ch, 0, sizeof(s->ch));
    memset(s->dphy, 0, sizeof(s->dphy));
    memset(s->mipicfg, 0, sizeof(s->mipicfg));
    memset(s->fe, 0, sizeof(s->fe));
    memset(&s->fe_cfg, 0, sizeof(s->fe_cfg));
    memset(&s->fe_queued, 0, sizeof(s->fe_queued));
    s->fe_queued_valid = false;
    s->fe_frames = 0;
}

static void rp1_cfe_reset_exit(Object *obj, ResetType type)
{
    rp1_cfe_update_irq(RP1_CFE(obj));
}

static void rp1_cfe_dsi_dma_irq(void *opaque, int n, int level)
{
    RP1CFEState *s = opaque;

    s->dsi_dma_irq = level;
    rp1_cfe_update_irq(s);
}

static void rp1_cfe_init(Object *obj)
{
    RP1CFEState *s = RP1_CFE(obj);

    memory_region_init(&s->container, obj, "rp1-cfe", RP1_CFE_SIZE);
    memory_region_init_io(&s->csi2_mr, obj, &rp1_cfe_csi2_ops, s,
                          "rp1-cfe.csi2-dma", sizeof(s->csi2));
    memory_region_init_io(&s->dphy_mr, obj, &rp1_cfe_dphy_ops, s,
                          "rp1-cfe.csi2-host", sizeof(s->dphy));
    memory_region_init_io(&s->mipicfg_mr, obj, &rp1_cfe_mipicfg_ops, s,
                          "rp1-cfe.mipicfg", sizeof(s->mipicfg));
    memory_region_init_io(&s->fe_mr, obj, &rp1_cfe_fe_ops, s,
                          "rp1-cfe.pisp-fe", 0x1000);
    memory_region_add_subregion(&s->container, RP1_CFE_CSI2_OFFSET,
                                &s->csi2_mr);
    memory_region_add_subregion(&s->container, RP1_CFE_DPHY_OFFSET,
                                &s->dphy_mr);
    memory_region_add_subregion(&s->container, RP1_CFE_MIPICFG_OFFSET,
                                &s->mipicfg_mr);
    memory_region_add_subregion(&s->container, RP1_CFE_FE_OFFSET,
                                &s->fe_mr);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->container);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    qdev_init_gpio_in_named(DEVICE(obj), rp1_cfe_dsi_dma_irq,
                            RP1_CFE_DSI_DMA_IRQ, 1);
}

static void rp1_cfe_realize(DeviceState *dev, Error **errp)
{
    RP1CFEState *s = RP1_CFE(dev);

    if (!s->dma_mr) {
        error_setg(errp, "rp1-cfe: 'dma' link not set");
        return;
    }
    address_space_init(&s->dma_as, s->dma_mr, "rp1-cfe-dma");
}

static void rp1_cfe_unrealize(DeviceState *dev)
{
    RP1CFEState *s = RP1_CFE(dev);

    address_space_destroy(&s->dma_as);
    g_free(s->img);
    g_free(s->out);
    g_free(s->line);
}

static const VMStateDescription vmstate_rp1_cfe_channel = {
    .name = "rp1-cfe-channel",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(armed, RP1CFEChannel),
        VMSTATE_UINT64(addr, RP1CFEChannel),
        VMSTATE_UINT32(stride, RP1CFEChannel),
        VMSTATE_UINT32(length, RP1CFEChannel),
        VMSTATE_UINT32(frames, RP1CFEChannel),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_rp1_cfe = {
    .name = TYPE_RP1_CFE,
    .version_id = 2,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(csi2, RP1CFEState, RP1_CFE_CSI2_REGS),
        VMSTATE_STRUCT_ARRAY(ch, RP1CFEState, RP1_CFE_NUM_CHANNELS, 1,
                             vmstate_rp1_cfe_channel, RP1CFEChannel),
        VMSTATE_UINT32_ARRAY(dphy, RP1CFEState, RP1_CFE_DPHY_REGS),
        VMSTATE_UINT32_ARRAY(mipicfg, RP1CFEState, RP1_CFE_MIPICFG_REGS),
        VMSTATE_UINT32_ARRAY(fe, RP1CFEState, RP1_CFE_FE_REGS),
        VMSTATE_BUFFER_UNSAFE(fe_cfg, RP1CFEState, 0, sizeof(PispFeConfig)),
        VMSTATE_BUFFER_UNSAFE(fe_queued, RP1CFEState, 0,
                              sizeof(PispFeConfig)),
        VMSTATE_BOOL(fe_queued_valid, RP1CFEState),
        VMSTATE_UINT32(fe_frames, RP1CFEState),
        VMSTATE_BOOL_V(dsi_dma_irq, RP1CFEState, 2),
        VMSTATE_END_OF_LIST()
    }
};

static const Property rp1_cfe_props[] = {
    DEFINE_PROP_LINK("dma", RP1CFEState, dma_mr, TYPE_MEMORY_REGION,
                     MemoryRegion *),
};

static void rp1_cfe_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->desc = "Raspberry Pi RP1 camera front end (CSI-2 + PiSP FE)";
    dc->realize = rp1_cfe_realize;
    dc->unrealize = rp1_cfe_unrealize;
    dc->vmsd = &vmstate_rp1_cfe;
    dc->user_creatable = false;
    rc->phases.hold = rp1_cfe_reset_hold;
    rc->phases.exit = rp1_cfe_reset_exit;
    device_class_set_props(dc, rp1_cfe_props);
}

static const TypeInfo rp1_cfe_types[] = {
    {
        .name = TYPE_RP1_CFE,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(RP1CFEState),
        .instance_init = rp1_cfe_init,
        .class_init = rp1_cfe_class_init,
    },
};

DEFINE_TYPES(rp1_cfe_types)
