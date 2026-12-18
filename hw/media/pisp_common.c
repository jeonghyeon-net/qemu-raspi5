/*
 * Raspberry Pi PiSP raw compression, shared by the Front End (which
 * compresses its Bayer output) and the Back End (which decompresses its
 * input). The decoder follows the reference in rpicam-apps (dng.cpp);
 * the encoder picks, for each 4-pixel sub-block, the quantisation mode
 * that reconstructs it best.
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "hw/media/pisp.h"

static unsigned postprocess(unsigned a, unsigned mode)
{
    if (mode & 2) {
        if (mode == 3 && a < 0x4000) {
            a >>= 2;
        } else if (a < 0x1000) {
            a >>= 4;
        } else if (a < 0x1800) {
            a = (a - 0x800) >> 3;
        } else if (a < 0x3000) {
            a = (a - 0x1000) >> 2;
        } else if (a < 0x6000) {
            a = (a - 0x2000) >> 1;
        } else if (a < 0xc000) {
            a = a - 0x4000;
        } else {
            a = 2 * (a - 0x8000);
        }
    }
    return a;
}

/* Inverse of postprocess(): linear (offset removed) -> coded domain */
static unsigned preprocess(unsigned l, unsigned mode)
{
    if (!(mode & 2)) {
        return l;
    }
    if (mode == 3 && l < 0x1000) {
        return l << 2;
    }
    if (l < 0x100) {
        return l << 4;
    } else if (l < 0x200) {
        return (l << 3) + 0x800;
    } else if (l < 0x800) {
        return (l << 2) + 0x1000;
    } else if (l < 0x2000) {
        return (l << 1) + 0x2000;
    } else if (l < 0x8000) {
        return l + 0x4000;
    }
    return MIN((l >> 1) + 0x8000, 0xffff);
}

static unsigned dequantize(unsigned q, unsigned qmode)
{
    switch (qmode) {
    case 0:
        return q < 320 ? 16 * q : 32 * (q - 160);
    case 1:
        return 64 * q;
    case 2:
        return 128 * q;
    default:
        return q < 94 ? 256 * q : MIN(0xffff, 512 * (q - 47));
    }
}

static unsigned quantize(unsigned v, unsigned qmode)
{
    switch (qmode) {
    case 0:
        return v < 5112 ? (v + 8) / 16 : 160 + (v + 16) / 32;
    case 1:
        return (v + 32) / 64;
    case 2:
        return (v + 64) / 128;
    default:
        return v < 23936 ? (v + 128) / 256 : MIN(175, 47 + (v + 256) / 512);
    }
}

/* Decode one sub-block word into 4 values */
static void decode_word(uint32_t w, unsigned d[4])
{
    int q[4];
    int qmode = w & 3;

    if (qmode < 3) {
        int field0 = (w >> 2) & 511;
        int field1 = (w >> 11) & 127;
        int field2 = (w >> 18) & 127;
        int field3 = (w >> 25) & 127;
        int p1, p2;

        if (qmode == 2 && field0 >= 384) {
            q[1] = field0;
            q[2] = field1 + 384;
        } else {
            q[1] = field1 >= 64 ? field0 : field0 + 64 - field1;
            q[2] = field1 >= 64 ? field0 + field1 - 64 : field0;
        }
        p1 = MAX(0, q[1] - 64);
        p2 = MAX(0, q[2] - 64);
        if (qmode == 2) {
            p1 = MIN(384, p1);
            p2 = MIN(384, p2);
        }
        q[0] = p1 + field2;
        q[3] = p2 + field3;
    } else {
        int pack0 = (w >> 2) & 32767;
        int pack1 = (w >> 17) & 32767;

        q[0] = (pack0 & 15) + 16 * ((pack0 >> 8) / 11);
        q[1] = (pack0 >> 4) % 176;
        q[2] = (pack1 & 15) + 16 * ((pack1 >> 8) / 11);
        q[3] = (pack1 >> 4) % 176;
    }
    for (int i = 0; i < 4; i++) {
        d[i] = dequantize(q[i], qmode);
    }
}

static uint32_t encode_mode(const unsigned a[4], unsigned qmode)
{
    int q[4];

    for (int i = 0; i < 4; i++) {
        q[i] = quantize(a[i], qmode);
    }
    if (qmode == 3) {
        uint32_t pack[2];

        for (int i = 0; i < 2; i++) {
            int lo = q[2 * i], hi = q[2 * i + 1];
            uint32_t x = hi + 176 * (lo >> 4);

            pack[i] = (x << 4) | (lo & 15);
        }
        return 3 | pack[0] << 2 | pack[1] << 17;
    } else {
        int f0, f1, f2, f3, q1, q2, p1, p2;
        int maxq = 511 + 63;

        q1 = MIN(q[1], maxq);
        q2 = MIN(q[2], maxq);
        if (qmode == 2 && q1 >= 384 && q2 >= 384) {
            f0 = MIN(q1, 511);
            f1 = MIN(q2 - 384, 127);
            q1 = f0;
            q2 = f1 + 384;
        } else if (q2 >= q1) {
            if (q2 - q1 > 63) {
                q1 = q2 - 63;
            }
            f0 = MIN(q1, 511);
            f1 = q2 - q1 + 64;
            q1 = f0;
            q2 = f0 + f1 - 64;
        } else {
            if (q1 - q2 > 64) {
                q2 = q1 - 64;
            }
            f0 = MIN(q2, 511);
            f1 = 64 - (q1 - q2);
            q2 = f0;
            q1 = f0 + 64 - f1;
        }
        p1 = MAX(0, q1 - 64);
        p2 = MAX(0, q2 - 64);
        if (qmode == 2) {
            p1 = MIN(384, p1);
            p2 = MIN(384, p2);
        }
        f2 = MIN(MAX(q[0] - p1, 0), 127);
        f3 = MIN(MAX(q[3] - p2, 0), 127);
        return qmode | f0 << 2 | f1 << 11 | f2 << 18 | (uint32_t)f3 << 25;
    }
}

static uint32_t encode_word(const unsigned a[4])
{
    uint32_t best = 0;
    unsigned best_err = UINT_MAX;

    for (unsigned qmode = 0; qmode < 4; qmode++) {
        uint32_t w = encode_mode(a, qmode);
        unsigned d[4], err = 0;

        decode_word(w, d);
        for (int i = 0; i < 4; i++) {
            err += ABS((int)d[i] - (int)a[i]);
        }
        if (err < best_err) {
            best_err = err;
            best = w;
            if (!err) {
                break;
            }
        }
    }
    return best;
}

void pisp_compress_line(const uint16_t *in, uint8_t *out, unsigned width,
                        unsigned offset, unsigned mode)
{
    for (unsigned x = 0; x < width; x += 8) {
        unsigned a[8];

        for (int i = 0; i < 8; i++) {
            unsigned v = in[MIN(x + i, width - 1)];

            a[i] = preprocess(v > offset ? v - offset : 0, mode);
        }
        if (mode & 1) {
            for (int s = 0; s < 2; s++) {
                unsigned sub[4] = { a[s], a[s + 2], a[s + 4], a[s + 6] };
                uint32_t w = encode_word(sub);

                stl_le_p(out + 4 * s, w);
            }
        } else {
            for (int i = 0; i < 8; i++) {
                out[i] = MIN((a[i] + 128) >> 8, 255);
            }
        }
        out += 8;
    }
}

void pisp_decompress_line(const uint8_t *in, uint16_t *out, unsigned width,
                          unsigned offset, unsigned mode)
{
    for (unsigned x = 0; x < width; x += 8) {
        unsigned d[8];

        if (mode & 1) {
            unsigned s0[4], s1[4];

            decode_word(ldl_le_p(in), s0);
            decode_word(ldl_le_p(in + 4), s1);
            for (int i = 0; i < 4; i++) {
                d[2 * i] = s0[i];
                d[2 * i + 1] = s1[i];
            }
        } else {
            for (int i = 0; i < 8; i++) {
                d[i] = in[i] << 8;
            }
        }
        for (int i = 0; i < 8 && x + i < width; i++) {
            out[x + i] = MIN(postprocess(d[i], mode) + offset, 0xffff);
        }
        in += 8;
    }
}
