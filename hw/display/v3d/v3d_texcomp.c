/*
 * BCM2712 V3D 7.1 GPU: block-compressed texture decoding
 *
 * ETC1/ETC2/EAC, BC1-3 (S3TC) and ASTC LDR blocks are decoded into RGBA
 * floats the way the TMU returns them.  Decoded blocks are kept in a small
 * per-thread cache keyed on the raw block bytes, so neighbouring fetches of
 * a filtered sample decode each block only once.
 *
 * Copyright (c) 2026 QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/host-utils.h"
#include "v3d_int.h"

#define ASTC_MAX_TEXELS     144
#define ASTC_MAX_WEIGHTS    64

/* ------------------------------------------------------------------ */
/* ETC2 / EAC */

static const int etc_mod[8][2] = {
    { 2, 8 }, { 5, 17 }, { 9, 29 }, { 13, 42 },
    { 18, 60 }, { 24, 80 }, { 33, 106 }, { 47, 183 },
};

static const int etc_dist[8] = { 3, 6, 11, 16, 23, 32, 41, 64 };

static const int eac_mod[16][8] = {
    { -3, -6, -9, -15, 2, 5, 8, 14 },
    { -3, -7, -10, -13, 2, 6, 9, 12 },
    { -2, -5, -8, -13, 1, 4, 7, 12 },
    { -2, -4, -6, -13, 1, 3, 5, 12 },
    { -3, -6, -8, -12, 2, 5, 7, 11 },
    { -3, -7, -9, -11, 2, 6, 8, 10 },
    { -4, -7, -8, -11, 3, 6, 7, 10 },
    { -3, -5, -8, -11, 2, 4, 7, 10 },
    { -2, -6, -8, -10, 1, 5, 7, 9 },
    { -2, -5, -8, -10, 1, 4, 7, 9 },
    { -2, -4, -8, -10, 1, 3, 7, 9 },
    { -2, -5, -7, -10, 1, 4, 6, 9 },
    { -3, -4, -7, -10, 2, 3, 6, 9 },
    { -1, -2, -3, -10, 0, 1, 2, 9 },
    { -4, -6, -8, -9, 3, 5, 7, 8 },
    { -3, -5, -7, -9, 2, 4, 6, 8 },
};

static inline int clamp255(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

static inline int ext4(int v)
{
    return v * 17;
}

static inline int ext5(int v)
{
    return (v << 3) | (v >> 2);
}

static inline int sext3(int v)
{
    return v & 4 ? v - 8 : v;
}

/*
 * ETC2 RGB block (ETC1 compatible); with punch-through alpha the
 * differential bit is the "opaque" flag.  Output is 16 texels of RGBA8,
 * texel (x, y) at index y * 4 + x.
 */
static void etc2_rgb(const uint8_t *b, bool punch, uint8_t out[16][4])
{
    uint32_t hi = ldl_be_p(b), lo = ldl_be_p(b + 4);
    bool diff = hi & 2, flip = hi & 1;
    bool opaque = punch ? diff : true;
    int base[2][3], cw[2];
    int r, g, bl, dr, dg, db;

    if (punch) {
        diff = true;
    }
    if (!diff) {
        for (int c = 0; c < 3; c++) {
            base[0][c] = ext4((hi >> (28 - c * 8)) & 0xf);
            base[1][c] = ext4((hi >> (24 - c * 8)) & 0xf);
        }
        goto etc1;
    }

    r = (hi >> 27) & 31;
    g = (hi >> 19) & 31;
    bl = (hi >> 11) & 31;
    dr = sext3((hi >> 24) & 7);
    dg = sext3((hi >> 16) & 7);
    db = sext3((hi >> 8) & 7);

    if (r + dr < 0 || r + dr > 31 || g + dg < 0 || g + dg > 31) {
        /* T (red overflow) or H (green overflow) mode */
        bool tmode = r + dr < 0 || r + dr > 31;
        int c1[3], c2[3], d, paint[4][3];

        if (tmode) {
            c1[0] = (((hi >> 27) & 3) << 2) | ((hi >> 24) & 3);
            c1[1] = (hi >> 20) & 0xf;
            c1[2] = (hi >> 16) & 0xf;
            c2[0] = (hi >> 12) & 0xf;
            c2[1] = (hi >> 8) & 0xf;
            c2[2] = (hi >> 4) & 0xf;
            d = etc_dist[(((hi >> 2) & 3) << 1) | (hi & 1)];
        } else {
            c1[0] = (hi >> 27) & 0xf;
            c1[1] = (((hi >> 24) & 7) << 1) | ((hi >> 20) & 1);
            c1[2] = (((hi >> 19) & 1) << 3) | ((hi >> 15) & 7);
            c2[0] = (hi >> 11) & 0xf;
            c2[1] = (hi >> 7) & 0xf;
            c2[2] = (hi >> 3) & 0xf;
            int di = (((hi >> 2) & 1) << 2) | ((hi & 1) << 1);
            if (((c1[0] << 8) | (c1[1] << 4) | c1[2]) >=
                ((c2[0] << 8) | (c2[1] << 4) | c2[2])) {
                di |= 1;
            }
            d = etc_dist[di];
        }
        for (int c = 0; c < 3; c++) {
            c1[c] = ext4(c1[c]);
            c2[c] = ext4(c2[c]);
            if (tmode) {
                paint[0][c] = c1[c];
                paint[1][c] = clamp255(c2[c] + d);
                paint[2][c] = c2[c];
                paint[3][c] = clamp255(c2[c] - d);
            } else {
                paint[0][c] = clamp255(c1[c] + d);
                paint[1][c] = clamp255(c1[c] - d);
                paint[2][c] = clamp255(c2[c] + d);
                paint[3][c] = clamp255(c2[c] - d);
            }
        }
        for (int x = 0; x < 4; x++) {
            for (int y = 0; y < 4; y++) {
                int i = x * 4 + y;
                int idx = (((lo >> (i + 16)) & 1) << 1) | ((lo >> i) & 1);
                uint8_t *o = out[y * 4 + x];
                if (!opaque && idx == 2) {
                    o[0] = o[1] = o[2] = o[3] = 0;
                    continue;
                }
                o[0] = paint[idx][0];
                o[1] = paint[idx][1];
                o[2] = paint[idx][2];
                o[3] = 255;
            }
        }
        return;
    }
    if (bl + db < 0 || bl + db > 31) {
        /* planar mode */
        int ro = (hi >> 25) & 63;
        int go = (((hi >> 24) & 1) << 6) | ((hi >> 17) & 63);
        int bo = (((hi >> 16) & 1) << 5) | (((hi >> 11) & 3) << 3) |
                 ((hi >> 7) & 7);
        int rh = (((hi >> 2) & 31) << 1) | (hi & 1);
        int gh = (lo >> 25) & 127, bh = (lo >> 19) & 63;
        int rv = (lo >> 13) & 63, gv = (lo >> 6) & 127, bv = lo & 63;
        int o6[3][3] = {
            { ro, rh, rv }, { go, gh, gv }, { bo, bh, bv },
        };

        for (int c = 0; c < 3; c++) {
            for (int k = 0; k < 3; k++) {
                int v = o6[c][k];
                o6[c][k] = c == 1 ? (v << 1) | (v >> 6) : (v << 2) | (v >> 4);
            }
        }
        for (int y = 0; y < 4; y++) {
            for (int x = 0; x < 4; x++) {
                uint8_t *o = out[y * 4 + x];
                for (int c = 0; c < 3; c++) {
                    int O = o6[c][0], H = o6[c][1], V = o6[c][2];
                    o[c] = clamp255((x * (H - O) + y * (V - O) + 4 * O + 2)
                                    >> 2);
                }
                o[3] = 255;
            }
        }
        return;
    }
    base[0][0] = ext5(r);
    base[0][1] = ext5(g);
    base[0][2] = ext5(bl);
    base[1][0] = ext5(r + dr);
    base[1][1] = ext5(g + dg);
    base[1][2] = ext5(bl + db);

etc1:
    cw[0] = (hi >> 5) & 7;
    cw[1] = (hi >> 2) & 7;
    for (int x = 0; x < 4; x++) {
        for (int y = 0; y < 4; y++) {
            int i = x * 4 + y;
            int sb = flip ? y >= 2 : x >= 2;
            int msb = (lo >> (i + 16)) & 1, lsb = (lo >> i) & 1;
            int m = etc_mod[cw[sb]][lsb];
            uint8_t *o = out[y * 4 + x];

            if (msb) {
                m = -m;
            }
            if (!opaque) {
                if (msb && !lsb) {
                    o[0] = o[1] = o[2] = o[3] = 0;
                    continue;
                }
                if (!lsb) {
                    m = 0;
                }
            }
            for (int c = 0; c < 3; c++) {
                o[c] = clamp255(base[sb][c] + m);
            }
            o[3] = 255;
        }
    }
}

/* EAC 8-bit alpha block into channel 3 */
static void eac_alpha(const uint8_t *b, uint8_t out[16][4])
{
    uint64_t bits = ldq_be_p(b);
    int base = b[0], mult = b[1] >> 4, tab = b[1] & 0xf;

    for (int x = 0; x < 4; x++) {
        for (int y = 0; y < 4; y++) {
            int i = x * 4 + y;
            int idx = (bits >> (45 - 3 * i)) & 7;
            out[y * 4 + x][3] = clamp255(base + eac_mod[tab][idx] * mult);
        }
    }
}

/* EAC 11-bit block, as a float in [0, 1] or [-1, 1] */
static void eac_r11(const uint8_t *b, bool is_signed, float out[16][4],
                    int ch)
{
    uint64_t bits = ldq_be_p(b);
    int mult = b[1] >> 4, tab = b[1] & 0xf;
    int base = is_signed ? (int8_t)b[0] : b[0];

    if (is_signed && base == -128) {
        base = -127;
    }
    for (int x = 0; x < 4; x++) {
        for (int y = 0; y < 4; y++) {
            int i = x * 4 + y;
            int idx = (bits >> (45 - 3 * i)) & 7;
            int m = eac_mod[tab][idx] * (mult ? mult * 8 : 1);
            float *o = out[y * 4 + x];

            if (is_signed) {
                int v = MIN(MAX(base * 8 + m, -1023), 1023);
                o[ch] = v / 1023.0f;
            } else {
                int v = MIN(MAX(base * 8 + 4 + m, 0), 2047);
                o[ch] = v / 2047.0f;
            }
        }
    }
}

/* ------------------------------------------------------------------ */
/* BC1-3 (S3TC) */

static void rgb565(uint16_t c, int *o)
{
    o[0] = ext5(c >> 11);
    o[1] = ((c >> 5) & 63) << 2 | ((c >> 9) & 3);
    o[2] = ext5(c & 31);
}

static void bc1_color(const uint8_t *b, bool four, uint8_t out[16][4])
{
    uint16_t c0 = lduw_le_p(b), c1 = lduw_le_p(b + 2);
    uint32_t idx = ldl_le_p(b + 4);
    int p[4][4];

    rgb565(c0, p[0]);
    rgb565(c1, p[1]);
    p[0][3] = p[1][3] = p[2][3] = p[3][3] = 255;
    if (four || c0 > c1) {
        for (int c = 0; c < 3; c++) {
            p[2][c] = (2 * p[0][c] + p[1][c]) / 3;
            p[3][c] = (p[0][c] + 2 * p[1][c]) / 3;
        }
    } else {
        for (int c = 0; c < 3; c++) {
            p[2][c] = (p[0][c] + p[1][c]) / 2;
            p[3][c] = 0;
        }
        p[3][3] = 0;
    }
    for (int i = 0; i < 16; i++) {
        int s = (idx >> (2 * i)) & 3;
        for (int c = 0; c < 4; c++) {
            out[i][c] = p[s][c];
        }
    }
}

static void bc2_alpha(const uint8_t *b, uint8_t out[16][4])
{
    uint64_t a = ldq_le_p(b);

    for (int i = 0; i < 16; i++) {
        out[i][3] = ((a >> (4 * i)) & 0xf) * 17;
    }
}

static void bc3_alpha(const uint8_t *b, uint8_t out[16][4])
{
    int a0 = b[0], a1 = b[1], p[8];
    uint64_t idx = ldq_le_p(b) >> 16;

    p[0] = a0;
    p[1] = a1;
    if (a0 > a1) {
        for (int k = 1; k < 7; k++) {
            p[k + 1] = ((7 - k) * a0 + k * a1) / 7;
        }
    } else {
        for (int k = 1; k < 5; k++) {
            p[k + 1] = ((5 - k) * a0 + k * a1) / 5;
        }
        p[6] = 0;
        p[7] = 255;
    }
    for (int i = 0; i < 16; i++) {
        out[i][3] = p[(idx >> (3 * i)) & 7];
    }
}

/* ------------------------------------------------------------------ */
/* ASTC (LDR profile, 2D blocks) */

/* n bits at pos; bits at or above end read as zero */
static uint32_t getbits_lim(const uint8_t *p, unsigned pos, unsigned n,
                            unsigned end)
{
    uint32_t v = 0;

    for (unsigned i = 0; i < n; i++, pos++) {
        if (pos < end) {
            v |= ((p[pos >> 3] >> (pos & 7)) & 1u) << i;
        }
    }
    return v;
}

static uint32_t getbits(const uint8_t *p, unsigned pos, unsigned n)
{
    return getbits_lim(p, pos, n, 128);
}

/* Integer sequence encoding: quantisation levels */
typedef struct ISERange {
    uint8_t trits, quints, bits;
} ISERange;

static const uint16_t ise_levels[21] = {
    2, 3, 4, 5, 6, 8, 10, 12, 16, 20, 24, 32, 40, 48, 64, 80, 96, 128,
    160, 192, 256,
};

static ISERange ise_range(unsigned levels)
{
    ISERange r = { 0, 0, 0 };

    if (levels % 3 == 0) {
        r.trits = 1;
        levels /= 3;
    } else if (levels % 5 == 0) {
        r.quints = 1;
        levels /= 5;
    }
    while (levels > 1) {
        r.bits++;
        levels >>= 1;
    }
    return r;
}

static unsigned ise_bits(ISERange r, unsigned n)
{
    unsigned b = n * r.bits;

    if (r.trits) {
        b += DIV_ROUND_UP(8 * n, 5);
    } else if (r.quints) {
        b += DIV_ROUND_UP(7 * n, 3);
    }
    return b;
}

static void trit_decode(unsigned T, unsigned t[5])
{
    unsigned C;

    if (((T >> 2) & 7) == 7) {
        C = (((T >> 5) & 7) << 2) | (T & 3);
        t[4] = 2;
        t[3] = 2;
    } else {
        C = T & 0x1f;
        if (((T >> 5) & 3) == 3) {
            t[4] = 2;
            t[3] = (T >> 7) & 1;
        } else {
            t[4] = (T >> 7) & 1;
            t[3] = (T >> 5) & 3;
        }
    }
    if ((C & 3) == 3) {
        t[2] = 2;
        t[1] = (C >> 4) & 1;
        t[0] = (((C >> 3) & 1) << 1) | (((C >> 2) & 1) & ~((C >> 3) & 1));
    } else if (((C >> 2) & 3) == 3) {
        t[2] = 2;
        t[1] = 2;
        t[0] = C & 3;
    } else {
        t[2] = (C >> 4) & 1;
        t[1] = (C >> 2) & 3;
        t[0] = (((C >> 1) & 1) << 1) | ((C & 1) & ~((C >> 1) & 1));
    }
}

static void quint_decode(unsigned Q, unsigned q[3])
{
    unsigned C;

    if (((Q >> 1) & 3) == 3 && ((Q >> 5) & 3) == 0) {
        unsigned q0 = Q & 1;
        q[2] = (q0 << 2) | ((((Q >> 4) & 1) & ~q0) << 1) |
               (((Q >> 3) & 1) & ~q0);
        q[1] = 4;
        q[0] = 4;
        return;
    }
    if (((Q >> 1) & 3) == 3) {
        q[2] = 4;
        C = (((Q >> 3) & 3) << 3) | ((~(Q >> 5) & 3) << 1) | (Q & 1);
    } else {
        q[2] = (Q >> 5) & 3;
        C = Q & 0x1f;
    }
    if ((C & 7) == 5) {
        q[1] = 4;
        q[0] = (C >> 3) & 3;
    } else {
        q[1] = (C >> 3) & 3;
        q[0] = C & 7;
    }
}

/*
 * Decode n values of an integer sequence starting at bit pos of p;
 * each output is (trit/quint << bits) | bits, plus the raw low bits.
 */
static void ise_decode(const uint8_t *p, unsigned pos, ISERange r,
                       unsigned n, unsigned *val, unsigned *low)
{
    unsigned i = 0, end = pos + ise_bits(r, n);

    while (i < n) {
        if (r.trits) {
            static const uint8_t tb[5] = { 2, 2, 1, 2, 1 };
            unsigned m[5], T = 0, sh = 0, t[5];
            for (int k = 0; k < 5; k++) {
                m[k] = getbits_lim(p, pos, r.bits, end);
                pos += r.bits;
                T |= getbits_lim(p, pos, tb[k], end) << sh;
                pos += tb[k];
                sh += tb[k];
            }
            trit_decode(T, t);
            for (int k = 0; k < 5 && i < n; k++, i++) {
                val[i] = (t[k] << r.bits) | m[k];
                low[i] = m[k];
            }
        } else if (r.quints) {
            static const uint8_t qb[3] = { 3, 2, 2 };
            unsigned m[3], Q = 0, sh = 0, q[3];
            for (int k = 0; k < 3; k++) {
                m[k] = getbits_lim(p, pos, r.bits, end);
                pos += r.bits;
                Q |= getbits_lim(p, pos, qb[k], end) << sh;
                pos += qb[k];
                sh += qb[k];
            }
            quint_decode(Q, q);
            for (int k = 0; k < 3 && i < n; k++, i++) {
                val[i] = (q[k] << r.bits) | m[k];
                low[i] = m[k];
            }
        } else {
            val[i] = low[i] = getbits_lim(p, pos, r.bits, end);
            pos += r.bits;
            i++;
        }
    }
}

/* Colour endpoint unquantisation to 0..255 */
static unsigned unq_color(ISERange r, unsigned v, unsigned m)
{
    unsigned A, B = 0, C = 0, D, T;
    unsigned a = m & 1, b = (m >> 1) & 1, c = (m >> 2) & 1;
    unsigned d = (m >> 3) & 1, e = (m >> 4) & 1, f = (m >> 5) & 1;

    if (!r.trits && !r.quints) {
        unsigned n = r.bits, out = 0;
        int s = 8;
        while (s > 0) {
            s -= n;
            out |= s >= 0 ? m << s : m >> -s;
        }
        return out & 0xff;
    }
    D = v >> r.bits;
    A = a ? 0x1ff : 0;
    if (r.trits) {
        switch (r.bits) {
        case 1:
            C = 204;
            break;
        case 2:
            C = 93;
            B = (b << 8) | (b << 4) | (b << 2) | (b << 1);
            break;
        case 3:
            C = 44;
            B = (c << 8) | (b << 7) | (c << 3) | (b << 2) | (c << 1) | b;
            break;
        case 4:
            C = 22;
            B = (d << 8) | (c << 7) | (b << 6) | (d << 2) | (c << 1) | b;
            break;
        case 5:
            C = 11;
            B = (e << 8) | (d << 7) | (c << 6) | (b << 5) | (e << 1) | d;
            break;
        case 6:
            C = 5;
            B = (f << 8) | (e << 7) | (d << 6) | (c << 5) | (b << 4) | f;
            break;
        }
    } else {
        switch (r.bits) {
        case 1:
            C = 113;
            break;
        case 2:
            C = 54;
            B = (b << 8) | (b << 3) | (b << 2);
            break;
        case 3:
            C = 26;
            B = (c << 8) | (b << 7) | (c << 2) | (b << 1) | c;
            break;
        case 4:
            C = 13;
            B = (d << 8) | (c << 7) | (b << 6) | (d << 1) | c;
            break;
        case 5:
            C = 6;
            B = (e << 8) | (d << 7) | (c << 6) | (b << 5) | e;
            break;
        }
    }
    T = D * C + B;
    T ^= A;
    return ((A & 0x80) | (T >> 2)) & 0xff;
}

/* Weight unquantisation to 0..64 */
static unsigned unq_weight(ISERange r, unsigned v, unsigned m)
{
    unsigned A, B = 0, C = 0, D, T;
    unsigned b = (m >> 1) & 1, c = (m >> 2) & 1;

    if (!r.trits && !r.quints) {
        unsigned n = r.bits, out = 0;
        int s = 6;
        while (s > 0) {
            s -= n;
            out |= s >= 0 ? m << s : m >> -s;
        }
        out &= 0x3f;
        return out > 32 ? out + 1 : out;
    }
    D = v >> r.bits;
    if (r.bits == 0) {
        return r.trits ? D * 32 : D * 16;
    }
    A = (m & 1) ? 0x7f : 0;
    if (r.trits) {
        switch (r.bits) {
        case 1:
            C = 50;
            break;
        case 2:
            C = 23;
            B = (b << 6) | (b << 2) | b;
            break;
        case 3:
            C = 11;
            B = (c << 6) | (b << 5) | (c << 1) | b;
            break;
        }
    } else {
        switch (r.bits) {
        case 1:
            C = 28;
            break;
        case 2:
            C = 13;
            B = (b << 6) | (b << 1);
            break;
        }
    }
    T = D * C + B;
    T ^= A;
    T = (A & 0x20) | (T >> 2);
    return T > 32 ? T + 1 : T;
}

static uint32_t astc_hash52(uint32_t p)
{
    p ^= p >> 15;
    p -= p << 17;
    p += p << 7;
    p += p << 4;
    p ^= p >> 5;
    p += p << 16;
    p ^= p >> 7;
    p ^= p >> 3;
    p ^= p << 6;
    p ^= p >> 17;
    return p;
}

static int astc_partition(int seed, int x, int y, int z, int count,
                          bool small)
{
    uint32_t rnum;
    uint8_t s[13];
    int sh1, sh2, sh3, a, b, c, d;

    if (count == 1) {
        return 0;
    }
    if (small) {
        x <<= 1;
        y <<= 1;
        z <<= 1;
    }
    seed += (count - 1) * 1024;
    rnum = astc_hash52(seed);
    s[1] = rnum & 0xf;
    s[2] = (rnum >> 4) & 0xf;
    s[3] = (rnum >> 8) & 0xf;
    s[4] = (rnum >> 12) & 0xf;
    s[5] = (rnum >> 16) & 0xf;
    s[6] = (rnum >> 20) & 0xf;
    s[7] = (rnum >> 24) & 0xf;
    s[8] = (rnum >> 28) & 0xf;
    s[9] = (rnum >> 18) & 0xf;
    s[10] = (rnum >> 22) & 0xf;
    s[11] = (rnum >> 26) & 0xf;
    s[12] = ((rnum >> 30) | (rnum << 2)) & 0xf;
    for (int i = 1; i <= 12; i++) {
        s[i] *= s[i];
    }
    if (seed & 1) {
        sh1 = seed & 2 ? 4 : 5;
        sh2 = count == 3 ? 6 : 5;
    } else {
        sh1 = count == 3 ? 6 : 5;
        sh2 = seed & 2 ? 4 : 5;
    }
    sh3 = seed & 0x10 ? sh1 : sh2;
    for (int i = 1; i <= 8; i++) {
        s[i] >>= (i & 1) ? sh1 : sh2;
    }
    for (int i = 9; i <= 12; i++) {
        s[i] >>= sh3;
    }
    a = (s[1] * x + s[2] * y + s[11] * z + (rnum >> 14)) & 0x3f;
    b = (s[3] * x + s[4] * y + s[12] * z + (rnum >> 10)) & 0x3f;
    c = (s[5] * x + s[6] * y + s[9] * z + (rnum >> 6)) & 0x3f;
    d = (s[7] * x + s[8] * y + s[10] * z + (rnum >> 2)) & 0x3f;
    if (count < 4) {
        d = 0;
    }
    if (count < 3) {
        c = 0;
    }
    if (a >= b && a >= c && a >= d) {
        return 0;
    } else if (b >= c && b >= d) {
        return 1;
    } else if (c >= d) {
        return 2;
    }
    return 3;
}

static void bit_transfer_signed(int *a, int *b)
{
    *b >>= 1;
    *b |= *a & 0x80;
    *a >>= 1;
    *a &= 0x3f;
    if (*a & 0x20) {
        *a -= 0x40;
    }
}

static void blue_contract(int *e)
{
    e[0] = (e[0] + e[2]) >> 1;
    e[1] = (e[1] + e[2]) >> 1;
}

/* LDR endpoint decoding; false for HDR modes */
static bool astc_endpoints(unsigned cem, const unsigned *vu, int e0[4],
                           int e1[4])
{
    int v[8];

    for (int i = 0; i < 8; i++) {
        v[i] = vu[i];
    }
    switch (cem) {
    case 0:
        e0[0] = e0[1] = e0[2] = v[0];
        e1[0] = e1[1] = e1[2] = v[1];
        e0[3] = e1[3] = 255;
        break;
    case 1: {
        int l0 = (v[0] >> 2) | (v[1] & 0xc0);
        int l1 = MIN(l0 + (v[1] & 0x3f), 255);
        e0[0] = e0[1] = e0[2] = l0;
        e1[0] = e1[1] = e1[2] = l1;
        e0[3] = e1[3] = 255;
        break;
    }
    case 4:
        e0[0] = e0[1] = e0[2] = v[0];
        e1[0] = e1[1] = e1[2] = v[1];
        e0[3] = v[2];
        e1[3] = v[3];
        break;
    case 5:
        bit_transfer_signed(&v[1], &v[0]);
        bit_transfer_signed(&v[3], &v[2]);
        e0[0] = e0[1] = e0[2] = v[0];
        e1[0] = e1[1] = e1[2] = v[0] + v[1];
        e0[3] = v[2];
        e1[3] = v[2] + v[3];
        break;
    case 6:
    case 10:
        e1[0] = v[0];
        e1[1] = v[1];
        e1[2] = v[2];
        for (int c = 0; c < 3; c++) {
            e0[c] = (v[c] * v[3]) >> 8;
        }
        e0[3] = cem == 10 ? v[4] : 255;
        e1[3] = cem == 10 ? v[5] : 255;
        break;
    case 8:
    case 12: {
        int a0 = cem == 12 ? v[6] : 255, a1 = cem == 12 ? v[7] : 255;
        if (v[1] + v[3] + v[5] >= v[0] + v[2] + v[4]) {
            e0[0] = v[0], e0[1] = v[2], e0[2] = v[4], e0[3] = a0;
            e1[0] = v[1], e1[1] = v[3], e1[2] = v[5], e1[3] = a1;
        } else {
            e0[0] = v[1], e0[1] = v[3], e0[2] = v[5], e0[3] = a1;
            e1[0] = v[0], e1[1] = v[2], e1[2] = v[4], e1[3] = a0;
            blue_contract(e0);
            blue_contract(e1);
        }
        break;
    }
    case 9:
    case 13: {
        bit_transfer_signed(&v[1], &v[0]);
        bit_transfer_signed(&v[3], &v[2]);
        bit_transfer_signed(&v[5], &v[4]);
        if (cem == 13) {
            bit_transfer_signed(&v[7], &v[6]);
        } else {
            v[6] = 255;
            v[7] = 0;
        }
        if (v[1] + v[3] + v[5] >= 0) {
            e0[0] = v[0], e0[1] = v[2], e0[2] = v[4], e0[3] = v[6];
            e1[0] = v[0] + v[1], e1[1] = v[2] + v[3];
            e1[2] = v[4] + v[5], e1[3] = v[6] + v[7];
        } else {
            e0[0] = v[0] + v[1], e0[1] = v[2] + v[3];
            e0[2] = v[4] + v[5], e0[3] = v[6] + v[7];
            e1[0] = v[0], e1[1] = v[2], e1[2] = v[4], e1[3] = v[6];
            blue_contract(e0);
            blue_contract(e1);
        }
        break;
    }
    default:
        return false;   /* HDR modes: the error colour in the LDR profile */
    }
    for (int c = 0; c < 4; c++) {
        e0[c] = clamp255(e0[c]);
        e1[c] = clamp255(e1[c]);
    }
    return true;
}

static void astc_fill(float out[][4], int n, float r, float g, float b,
                      float a)
{
    for (int i = 0; i < n; i++) {
        out[i][0] = r;
        out[i][1] = g;
        out[i][2] = b;
        out[i][3] = a;
    }
}

/* Weight grid size and range from the block mode; false if reserved */
static bool astc_block_mode(unsigned mode, unsigned *gw, unsigned *gh,
                            bool *dual, unsigned *levels)
{
    static const uint8_t lv[2][8] = {
        { 0, 0, 2, 3, 4, 5, 6, 8 },
        { 0, 0, 10, 12, 16, 20, 24, 32 },
    };
    unsigned R, H, D, A, B;

    H = (mode >> 9) & 1;
    D = (mode >> 10) & 1;
    A = (mode >> 5) & 3;
    if (mode & 3) {
        R = ((mode >> 4) & 1) | ((mode & 3) << 1);
        B = (mode >> 7) & 3;
        switch ((mode >> 2) & 3) {
        case 0:
            *gw = B + 4, *gh = A + 2;
            break;
        case 1:
            *gw = B + 8, *gh = A + 2;
            break;
        case 2:
            *gw = A + 2, *gh = B + 8;
            break;
        default:
            B &= 1;
            if (mode & 0x100) {
                *gw = B + 2, *gh = A + 2;
            } else {
                *gw = A + 2, *gh = B + 6;
            }
            break;
        }
    } else {
        R = ((mode >> 4) & 1) | (((mode >> 2) & 3) << 1);
        if (R < 2) {
            return false;
        }
        switch ((mode >> 7) & 3) {
        case 0:
            *gw = 12, *gh = A + 2;
            break;
        case 1:
            *gw = A + 2, *gh = 12;
            break;
        case 2:
            *gw = A + 6, *gh = ((mode >> 9) & 3) + 6;
            D = H = 0;
            break;
        default:
            if (A == 0) {
                *gw = 6, *gh = 10;
            } else if (A == 1) {
                *gw = 10, *gh = 6;
            } else {
                return false;
            }
            break;
        }
    }
    if (R < 2) {
        return false;
    }
    *dual = D;
    *levels = lv[H][R];
    return true;
}

static void astc_decode(const uint8_t *blk, unsigned bw, unsigned bh,
                        bool srgb, float out[][4])
{
    const int n = bw * bh;
    unsigned mode = getbits(blk, 0, 11);
    unsigned gw, gh, wlevels, nweights, wbits, parts, cem[4], ncv = 0;
    unsigned color_start, below, ccs = 0, seed = 0;
    bool dual;
    ISERange wr, cr;
    unsigned cval[18], clow[18], wval[ASTC_MAX_WEIGHTS], wlow[ASTC_MAX_WEIGHTS];
    unsigned w[ASTC_MAX_WEIGHTS];
    int e0[4][4], e1[4][4];
    uint8_t rev[16];

    if ((mode & 0x1ff) == 0x1fc) {
        /* void extent: a constant colour */
        uint64_t c = ldq_le_p(blk + 8);
        unsigned s0 = getbits(blk, 12, 13), s1 = getbits(blk, 25, 13);
        unsigned t0 = getbits(blk, 38, 13), t1 = getbits(blk, 51, 13);
        bool all_ones = (s0 & s1 & t0 & t1) == 0x1fff;
        /* HDR void extents are errors in the LDR profile */
        if ((mode & 0x200) || getbits(blk, 10, 2) != 3 ||
            (!all_ones && (s0 >= s1 || t0 >= t1))) {
            goto error;
        }
        float v[4];
        for (int i = 0; i < 4; i++) {
            unsigned u = (c >> (16 * i)) & 0xffff;
            v[i] = srgb ? (u >> 8) / 255.0f : u / 65535.0f;
        }
        astc_fill(out, n, v[0], v[1], v[2], v[3]);
        return;
    }
    if (!astc_block_mode(mode, &gw, &gh, &dual, &wlevels)) {
        goto error;
    }
    nweights = gw * gh * (dual ? 2 : 1);
    wr = ise_range(wlevels);
    wbits = ise_bits(wr, nweights);
    parts = getbits(blk, 11, 2) + 1;
    if (gw > bw || gh > bh || nweights > ASTC_MAX_WEIGHTS ||
        wbits < 24 || wbits > 96 || (dual && parts == 4)) {
        goto error;
    }

    below = 128 - wbits;
    if (parts == 1) {
        cem[0] = getbits(blk, 13, 4);
        color_start = 17;
    } else {
        unsigned sel = getbits(blk, 23, 6);
        seed = getbits(blk, 13, 10);
        color_start = 29;
        if ((sel & 3) == 0) {
            for (unsigned p = 0; p < parts; p++) {
                cem[p] = sel >> 2;
            }
        } else {
            unsigned extra = 3 * parts - 4;
            unsigned base = (sel & 3) - 1;
            below -= extra;
            unsigned enc = (sel >> 2) | (getbits(blk, below, extra) << 4);
            for (unsigned p = 0; p < parts; p++) {
                cem[p] = ((base + ((enc >> p) & 1)) << 2) |
                         ((enc >> (parts + 2 * p)) & 3);
            }
        }
    }
    if (dual) {
        below -= 2;
        ccs = getbits(blk, below, 2);
    }
    for (unsigned p = 0; p < parts; p++) {
        ncv += 2 * ((cem[p] >> 2) + 1);
    }
    if (ncv > 18 || below < color_start) {
        goto error;
    }

    /* the largest colour range that fits the space left */
    int ci;
    for (ci = ARRAY_SIZE(ise_levels) - 1; ci >= 0; ci--) {
        cr = ise_range(ise_levels[ci]);
        if (ise_bits(cr, ncv) <= below - color_start) {
            break;
        }
    }
    if (ci < 4) {   /* below 0..5 */
        goto error;
    }
    ise_decode(blk, color_start, cr, ncv, cval, clow);
    for (unsigned i = 0, k = 0; i < parts; i++) {
        unsigned nv = 2 * ((cem[i] >> 2) + 1), uv[8] = { 0 };
        for (unsigned j = 0; j < nv; j++, k++) {
            uv[j] = unq_color(cr, cval[k], clow[k]);
        }
        if (!astc_endpoints(cem[i], uv, e0[i], e1[i])) {
            goto error;
        }
    }

    /* weights are stored bit-reversed from the top of the block */
    for (int i = 0; i < 16; i++) {
        rev[i] = revbit8(blk[15 - i]);
    }
    ise_decode(rev, 0, wr, nweights, wval, wlow);
    for (unsigned i = 0; i < nweights; i++) {
        w[i] = unq_weight(wr, wval[i], wlow[i]);
    }

    unsigned ds = (1024 + bw / 2) / (bw - 1);
    unsigned dt = (1024 + bh / 2) / (bh - 1);
    unsigned planes = dual ? 2 : 1;
    for (unsigned y = 0; y < bh; y++) {
        for (unsigned x = 0; x < bw; x++) {
            unsigned gs = (ds * x * (gw - 1) + 32) >> 6;
            unsigned gt = (dt * y * (gh - 1) + 32) >> 6;
            unsigned js = gs >> 4, fs = gs & 0xf;
            unsigned jt = gt >> 4, ft = gt & 0xf;
            unsigned w11 = (fs * ft + 8) >> 4, w10 = ft - w11;
            unsigned w01 = fs - w11, w00 = 16 - fs - ft + w11;
            unsigned v0 = js + jt * gw;
            unsigned pw[2];
            int part = astc_partition(seed, x, y, 0, parts, n < 31);

            for (unsigned pl = 0; pl < planes; pl++) {
                unsigned p00 = w[v0 * planes + pl];
                unsigned p01 = js + 1 < gw ? w[(v0 + 1) * planes + pl] : 0;
                unsigned p10 = jt + 1 < gh ? w[(v0 + gw) * planes + pl] : 0;
                unsigned p11 = js + 1 < gw && jt + 1 < gh ?
                               w[(v0 + gw + 1) * planes + pl] : 0;
                pw[pl] = (p00 * w00 + p01 * w01 + p10 * w10 + p11 * w11 + 8)
                         >> 4;
            }
            for (unsigned c = 0; c < 4; c++) {
                unsigned wt = dual && c == ccs ? pw[1] : pw[0];
                unsigned c0 = e0[part][c], c1 = e1[part][c];
                c0 = srgb ? (c0 << 8) | 0x80 : (c0 << 8) | c0;
                c1 = srgb ? (c1 << 8) | 0x80 : (c1 << 8) | c1;
                unsigned v = (c0 * (64 - wt) + c1 * wt + 32) >> 6;
                out[y * bw + x][c] = srgb ? (v >> 8) / 255.0f : v / 65535.0f;
            }
        }
    }
    return;

error:
    astc_fill(out, n, 1.0f, 0.0f, 1.0f, 1.0f);
}

/* ------------------------------------------------------------------ */
/* Block cache and entry point */

#define CACHE_WAYS  8

typedef struct DecodedBlock {
    bool valid;
    uint8_t type;
    bool srgb;
    uint8_t raw[16];
    float texel[ASTC_MAX_TEXELS][4];
} DecodedBlock;

static __thread DecodedBlock *block_cache;

static void decode_block(uint32_t type, bool srgb, const uint8_t *b,
                         unsigned bw, unsigned bh, float out[][4])
{
    uint8_t px[16][4];

    switch (type) {
    case 32:    /* RGB8_ETC2 */
    case 33:    /* RGB8_PUNCHTHROUGH_ALPHA1 */
        etc2_rgb(b, type == 33, px);
        break;
    case 38:    /* RGBA8_ETC2_EAC */
        etc2_rgb(b + 8, false, px);
        eac_alpha(b, px);
        break;
    case 34:    /* R11_EAC */
    case 35:    /* SIGNED_R11_EAC */
    case 36:    /* RG11_EAC */
    case 37:    /* SIGNED_RG11_EAC */
        astc_fill(out, 16, 0.0f, 0.0f, 0.0f, 1.0f);
        eac_r11(b, type & 1, out, 0);
        if (type >= 36) {
            eac_r11(b + 8, type & 1, out, 1);
        }
        return;
    case 48:    /* BC1 */
        bc1_color(b, false, px);
        break;
    case 49:    /* BC2 */
        bc1_color(b + 8, true, px);
        bc2_alpha(b, px);
        break;
    case 50:    /* BC3 */
        bc1_color(b + 8, true, px);
        bc3_alpha(b, px);
        break;
    default:
        if (type >= 64 && type <= 77) {
            astc_decode(b, bw, bh, srgb, out);
        } else {
            astc_fill(out, bw * bh, 0.0f, 0.0f, 0.0f, 1.0f);
        }
        return;
    }
    for (int i = 0; i < 16; i++) {
        for (int c = 0; c < 4; c++) {
            out[i][c] = px[i][c] / 255.0f;
        }
    }
}

void v3d_texcomp_texel(uint32_t type, bool srgb, const uint8_t *blk,
                       unsigned cpp, unsigned bw, unsigned bh,
                       unsigned x, unsigned y, float out[4])
{
    DecodedBlock *d;
    uint32_t h = type * 31 + srgb;

    if (!block_cache) {
        block_cache = g_new0(DecodedBlock, CACHE_WAYS);
    }
    for (unsigned i = 0; i < cpp; i++) {
        h = h * 131 + blk[i];
    }
    d = &block_cache[h % CACHE_WAYS];
    if (!d->valid || d->type != type || d->srgb != srgb ||
        memcmp(d->raw, blk, cpp)) {
        decode_block(type, srgb, blk, bw, bh, d->texel);
        d->valid = true;
        d->type = type;
        d->srgb = srgb;
        memcpy(d->raw, blk, cpp);
    }
    memcpy(out, d->texel[y * bw + x], sizeof(float) * 4);
}
