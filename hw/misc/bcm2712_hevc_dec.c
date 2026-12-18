/*
 * HEVC (H.265 Main / Main 10, 4:2:0) slice-data decoder for the BCM2712
 * HEVC decoder model.  See bcm2712_hevc_dec.h.
 *
 * Written from ITU-T H.265 (clauses 6.4, 6.5, 7.3.8, 8.4-8.7, 9.3).
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifdef HEVCD_STANDALONE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static FILE *hevcd_trace;
#define TRACE(...) \
    do { if (hevcd_trace) fprintf(hevcd_trace, __VA_ARGS__); } while (0)
#else
#define TRACE(...) do { if (0) { printf(__VA_ARGS__); } } while (0)
#include "qemu/osdep.h"
#endif

#include "bcm2712_hevc_dec.h"

#ifndef MIN
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#endif
#ifndef MAX
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#endif

static inline int clip3(int lo, int hi, int v)
{
    return v < lo ? lo : v > hi ? hi : v;
}

static inline int sign3(int v)
{
    return (v > 0) - (v < 0);
}

/* ------------------------------------------------------------------ */
/* Tables */

static const uint8_t lps_range[64][4] = {
    {128, 176, 208, 240}, {128, 167, 197, 227}, {128, 158, 187, 216},
    {123, 150, 178, 205}, {116, 142, 169, 195}, {111, 135, 160, 185},
    {105, 128, 152, 175}, {100, 122, 144, 166}, {95, 116, 137, 158},
    {90, 110, 130, 150}, {85, 104, 123, 142}, {81, 99, 117, 135},
    {77, 94, 111, 128}, {73, 89, 105, 122}, {69, 85, 100, 116},
    {66, 80, 95, 110}, {62, 76, 90, 104}, {59, 72, 86, 99},
    {56, 69, 81, 94}, {53, 65, 77, 89}, {51, 62, 73, 85},
    {48, 59, 69, 80}, {46, 56, 66, 76}, {43, 53, 63, 72},
    {41, 50, 59, 69}, {39, 48, 56, 65}, {37, 45, 54, 62},
    {35, 43, 51, 59}, {33, 41, 48, 56}, {32, 39, 46, 53},
    {30, 37, 43, 50}, {29, 35, 41, 48}, {27, 33, 39, 45},
    {26, 31, 37, 43}, {24, 30, 35, 41}, {23, 28, 33, 39},
    {22, 27, 32, 37}, {21, 26, 30, 35}, {20, 24, 29, 33},
    {19, 23, 27, 31}, {18, 22, 26, 30}, {17, 21, 25, 28},
    {16, 20, 23, 27}, {15, 19, 22, 25}, {14, 18, 21, 24},
    {14, 17, 20, 23}, {13, 16, 19, 22}, {12, 15, 18, 21},
    {12, 14, 17, 20}, {11, 14, 16, 19}, {11, 13, 15, 18},
    {10, 12, 15, 17}, {10, 12, 14, 16}, {9, 11, 13, 15},
    {9, 11, 12, 14}, {8, 10, 12, 14}, {8, 9, 11, 13},
    {7, 9, 11, 12}, {7, 9, 10, 12}, {7, 8, 10, 11},
    {6, 8, 9, 11}, {6, 7, 9, 10}, {6, 7, 8, 9}, {2, 2, 2, 2},
};

static const uint8_t lps_next[64] = {
    0, 0, 1, 2, 2, 4, 4, 5, 6, 7, 8, 9, 9, 11, 11, 12,
    13, 13, 15, 15, 16, 16, 18, 18, 19, 19, 21, 21, 22, 22, 23, 24,
    24, 25, 26, 26, 27, 27, 28, 29, 29, 30, 30, 30, 31, 32, 32, 33,
    33, 33, 34, 34, 35, 35, 35, 36, 36, 36, 37, 37, 37, 38, 38, 63,
};

/*
 * Context layout of the hardware's 154-entry probability array (the order
 * the driver programs the initial states in, as (pStateIdx << 1) | valMps)
 */
enum {
    CTX_SAO_MERGE = 0,
    CTX_SAO_TYPE = 1,
    CTX_SPLIT_CU = 2,           /* 3 */
    CTX_SKIP = 5,               /* 3 */
    CTX_TQ_BYPASS = 8,
    CTX_PRED_MODE = 9,
    CTX_PART_MODE = 10,         /* 4 */
    CTX_PREV_INTRA = 14,
    CTX_CHROMA_MODE = 15,
    CTX_MERGE_FLAG = 16,
    CTX_MERGE_IDX = 17,
    CTX_INTER_DIR = 18,         /* 5 */
    CTX_REF_IDX = 23,           /* 2 */
    CTX_MVP_FLAG = 25,
    CTX_MVD_GT0 = 26,
    CTX_MVD_GT1 = 27,
    CTX_RQT_ROOT_CBF = 28,
    CTX_SPLIT_TU = 29,          /* 3 */
    CTX_CBF_LUMA = 32,          /* 2 */
    CTX_CBF_CHROMA = 34,        /* 4 */
    CTX_CU_QP_DELTA = 38,       /* 2 */
    CTX_GT1 = 40,               /* 24 */
    CTX_LAST_X = 64,            /* 18 */
    CTX_LAST_Y = 82,            /* 18 */
    CTX_CSBF = 100,             /* 4 */
    CTX_GT2 = 104,              /* 6 */
    CTX_TSKIP = 110,            /* 2 */
    CTX_SIG = 112,              /* 42 */
};

static const int8_t intra_angle[35] = {
    0, 0, 32, 26, 21, 17, 13, 9, 5, 2, 0, -2, -5, -9, -13, -17, -21, -26,
    -32, -26, -21, -17, -13, -9, -5, -2, 0, 2, 5, 9, 13, 17, 21, 26, 32,
};

static const int16_t inv_angle[35] = {
    [11] = -4096, [12] = -1638, [13] = -910, [14] = -630, [15] = -482,
    [16] = -390, [17] = -315, [18] = -256, [19] = -315, [20] = -390,
    [21] = -482, [22] = -630, [23] = -910, [24] = -1638, [25] = -4096,
};

static const int8_t luma_filter[4][8] = {
    { 0, 0, 0, 64, 0, 0, 0, 0 },
    { -1, 4, -10, 58, 17, -5, 1, 0 },
    { -1, 4, -11, 40, 40, -11, 4, -1 },
    { 0, 1, -5, 17, 58, -10, 4, -1 },
};

static const int8_t chroma_filter[8][4] = {
    { 0, 64, 0, 0 },
    { -2, 58, 10, -2 }, { -4, 54, 16, -2 }, { -6, 46, 28, -4 },
    { -4, 36, 36, -4 }, { -4, 28, 46, -6 }, { -2, 16, 54, -4 },
    { -2, 10, 58, -2 },
};

static const uint8_t beta_table[52] = {
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 20, 22, 24,
    26, 28, 30, 32, 34, 36, 38, 40, 42, 44, 46, 48, 50, 52, 54, 56,
    58, 60, 62, 64,
};

static const uint8_t tc_table[54] = {
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4,
    5, 5, 6, 6, 7, 8, 9, 10, 11, 13, 14, 16, 18, 20, 22, 24,
};

static const uint8_t qpc_table[14] = {
    29, 30, 31, 32, 33, 33, 34, 34, 35, 35, 36, 36, 37, 37,
};

static const uint8_t level_scale[6] = { 40, 45, 51, 57, 64, 72 };

static const uint8_t ctx_idx_map4x4[16] = {
    0, 1, 4, 5, 2, 3, 4, 5, 6, 6, 8, 8, 7, 7, 8, 8,
};

static const int8_t dst4[4][4] = {
    { 29, 55, 74, 84 },
    { 74, 74, 0, -74 },
    { 84, -29, -74, 55 },
    { 55, -84, 74, -29 },
};

/* Offsets of the scaling factor tables in the hardware layout */
static const uint16_t scaling_offset[4][6] = {
    { 0x0000, 0x0010, 0x0020, 0x0030, 0x0040, 0x0050 },
    { 0x0060, 0x00a0, 0x00e0, 0x0120, 0x0160, 0x01a0 },
    { 0x01e0, 0x02e0, 0x03e0, 0x04e0, 0x05e0, 0x06e0 },
    { 0x07e0, 0x0be0, 0, 0, 0, 0 },
};

static int8_t trans32[32][32];
/* scan[log2 size 0..3][scanIdx][pos] = x | y << 4 */
static uint8_t scan_pos[4][3][64];
static bool tables_ready;

static void init_tables(void)
{
    static const uint8_t c32[16] = {
        90, 90, 88, 85, 82, 78, 73, 67, 61, 54, 46, 38, 31, 22, 13, 4,
    };
    static const uint8_t c16[8] = { 90, 87, 80, 70, 57, 43, 25, 9 };
    static const uint8_t c8[4] = { 89, 75, 50, 18 };
    static const uint8_t c4[2] = { 83, 36 };

    if (tables_ready) {
        return;
    }
    for (int k = 0; k < 32; k++) {
        for (int n = 0; n < 32; n++) {
            int j = (k * (2 * n + 1)) % 128, s = 1, v;

            if (k == 0) {
                trans32[k][n] = 64;
                continue;
            }
            if (j > 64) {
                j = 128 - j;
            }
            if (j > 32) {
                j = 64 - j;
                s = -1;
            }
            if (j == 16) {
                v = 64;
            } else if (j & 1) {
                v = c32[j >> 1];
            } else if (j & 2) {
                v = c16[j >> 2];
            } else if (j & 4) {
                v = c8[j >> 3];
            } else {
                v = c4[j >> 4];
            }
            trans32[k][n] = s * v;
        }
    }
    for (int l = 0; l < 4; l++) {
        int n = 1 << l, i = 0, x = 0, y = 0;

        /* up-right diagonal */
        while (i < n * n) {
            while (y >= 0) {
                if (x < n && y < n) {
                    scan_pos[l][0][i++] = x | (y << 4);
                }
                y--;
                x++;
            }
            y = x;
            x = 0;
        }
        for (i = 0; i < n * n; i++) {
            scan_pos[l][1][i] = (i % n) | ((i / n) << 4);  /* horizontal */
            scan_pos[l][2][i] = (i / n) | ((i % n) << 4);  /* vertical */
        }
    }
    tables_ready = true;
}

/* ------------------------------------------------------------------ */
/* State */

enum { MODE_NONE = 0, MODE_INTER = 1, MODE_INTRA = 2 };

enum {
    PART_2Nx2N, PART_2NxN, PART_Nx2N, PART_NxN,
    PART_2NxnU, PART_2NxnD, PART_nLx2N, PART_nRx2N,
};

/* Per 4x4 block flags */
#define BF_PCM      0x01
#define BF_BYPASS   0x02
#define BF_CODED    0x04    /* luma TB has non-zero coefficients */
#define BF_SKIP     0x08

typedef struct MvField {
    int16_t mv[2][2];
    int8_t ref_idx[2];
    uint8_t pred;           /* bit 0: L0, bit 1: L1 */
    uint8_t dpb[2];
} MvField;

typedef struct SaoParams {
    uint8_t type[3];        /* 0 off, 1 band, 2 edge */
    uint8_t band_pos[3];
    uint8_t eo_class[3];
    int16_t offset[3][5];   /* SaoOffsetVal */
} SaoParams;

typedef struct Cabac {
    const uint8_t *buf;
    size_t size;
    size_t pos;             /* bit position */
    uint32_t range, offset;
    bool overrun;
} Cabac;

struct HevcdCtx {
    /* allocation sizes */
    int alloc_w4, alloc_h4, alloc_ctbs, alloc_tbs;

    const HevcdPicParams *pp;
    const HevcdSliceParams *sl;     /* current segment */
    const HevcdSliceParams *sl_all;
    int sl_idx;
    const HevcdFrame *const *refs;
    const uint8_t *col;
    size_t col_stride;
    HevcdFrame *out;

    int w, h, w4, h4;
    int ctb_size, ctb_w, ctb_h, nctb;
    int min_tb_w, min_tb_h;
    int qp_bd_y, qp_bd_c;

    /* picture maps */
    uint8_t *pred_mode;     /* per 4x4 */
    uint8_t *ct_depth;
    uint8_t *intra_mode;
    int8_t *qp_y;
    uint8_t *bflags;
    MvField *mvf;
    uint8_t *bs_v, *bs_h;   /* per 4x4: strength of left / top edge */
    int *min_tb_zs;         /* per min TB */
    int *rs_to_ts, *ts_to_rs, *tile_id;
    int *ctb_slice_addr;    /* per CTB, -1 = not decoded */
    int *ctb_seg;           /* per CTB: index of slice segment */
    SaoParams *sao;
    uint16_t *dbk_copy[3];  /* SAO input copy */
    int alloc_px;

    /* entropy decoding */
    Cabac cc;
    uint8_t ctx[HEVCD_NUM_CTX];
    uint8_t ctx_wpp[HEVCD_NUM_CTX];
    uint8_t ctx_ds[HEVCD_NUM_CTX];
    uint8_t ctx_init[HEVCD_NUM_CTX];
    int slice_qp_y;
    bool error;

    /* CTB / CU state */
    int ctb_addr_rs, ctb_addr_ts;
    int qp_prev;
    bool first_qg;          /* next QG is the first of slice/tile/row */
    int qpy_pred;
    int cu_qp_delta;
    bool is_cu_qp_delta_coded;
    int cur_qpy;
    /* current CU */
    int cu_x, cu_y, cu_log2;
    int cu_pred_mode, cu_part_mode;
    bool cu_bypass, cu_pcm;
    int intra_chroma_mode;  /* IntraPredModeC (of first PU) */
    bool merge_flag_2Nx2N;

    int32_t coeffs[32 * 32];
    int16_t mc_tmp[2][64 * 64];
};

/* ------------------------------------------------------------------ */
/* CABAC (9.3.4.3) */

static inline uint32_t read_bit(Cabac *c)
{
    uint32_t b;

    if (c->pos >= c->size * 8) {
        c->overrun = true;
        c->pos++;
        return 0;
    }
    b = (c->buf[c->pos >> 3] >> (7 - (c->pos & 7))) & 1;
    c->pos++;
    return b;
}

static uint32_t read_bits(Cabac *c, int n)
{
    uint32_t v = 0;

    while (n--) {
        v = (v << 1) | read_bit(c);
    }
    return v;
}

static void cabac_init_engine(Cabac *c)
{
    c->range = 510;
    c->offset = read_bits(c, 9);
}

/* Start the engine at a byte position */
static void cabac_start(Cabac *c, size_t byte)
{
    c->pos = byte * 8;
    cabac_init_engine(c);
}

static int decode_bin(HevcdCtx *s, int ctx)
{
    Cabac *c = &s->cc;
    uint8_t st = s->ctx[ctx];
    int pstate = st >> 1, mps = st & 1, bin;
    int r0 = c->range;
    uint32_t lps = lps_range[pstate][(c->range >> 6) & 3];

    c->range -= lps;
    if (c->offset >= c->range) {
        bin = !mps;
        c->offset -= c->range;
        c->range = lps;
        if (pstate == 0) {
            mps = !mps;
        }
        pstate = lps_next[pstate];
    } else {
        bin = mps;
        if (pstate < 62) {
            pstate++;
        }
    }
    s->ctx[ctx] = (pstate << 1) | mps;
    while (c->range < 256) {
        c->range <<= 1;
        c->offset = (c->offset << 1) | read_bit(c);
    }
    TRACE("C %d %d\n", bin, r0);
    return bin;
}

static int decode_bypass(HevcdCtx *s)
{
    Cabac *c = &s->cc;

    c->offset = (c->offset << 1) | read_bit(c);
    if (c->offset >= c->range) {
        c->offset -= c->range;
        TRACE("B 1\n");
        return 1;
    }
    TRACE("B 0\n");
    return 0;
}

static uint32_t decode_bypass_bits(HevcdCtx *s, int n)
{
    uint32_t v = 0;

    while (n--) {
        v = (v << 1) | decode_bypass(s);
    }
    return v;
}

static int decode_terminate(HevcdCtx *s)
{
    Cabac *c = &s->cc;

    c->range -= 2;
    if (c->offset >= c->range) {
        TRACE("T 1\n");
        return 1;
    }
    while (c->range < 256) {
        c->range <<= 1;
        c->offset = (c->offset << 1) | read_bit(c);
    }
    TRACE("T 0\n");
    return 0;
}

/*
 * After a terminating bin equal to 1 the next data (PCM samples or the
 * next substream) starts at the byte boundary following the stop bit,
 * which is the last bit the engine has read (the encoder's flush ends
 * with it, 9.3.4.3.5).
 */
static size_t cabac_end_byte(Cabac *c)
{
    return (c->pos + 7) / 8;
}

/* ------------------------------------------------------------------ */
/* Picture maps and availability (6.4) */

static inline int idx4(HevcdCtx *s, int x, int y)
{
    return (y >> 2) * s->w4 + (x >> 2);
}

static inline int ctb_rs_of(HevcdCtx *s, int x, int y)
{
    int l = s->pp->log2_ctb;

    return (y >> l) * s->ctb_w + (x >> l);
}

static inline int zs_of(HevcdCtx *s, int x, int y)
{
    int l = s->pp->log2_min_tb;

    return s->min_tb_zs[(y >> l) * s->min_tb_w + (x >> l)];
}

/* 6.4.1 z-scan order block availability */
static bool avail_zs(HevcdCtx *s, int xc, int yc, int xn, int yn)
{
    int cn, cc;

    if (xn < 0 || yn < 0 || xn >= s->w || yn >= s->h) {
        return false;
    }
    if (zs_of(s, xn, yn) > zs_of(s, xc, yc)) {
        return false;
    }
    cn = ctb_rs_of(s, xn, yn);
    cc = ctb_rs_of(s, xc, yc);
    if (s->ctb_slice_addr[cn] != s->ctb_slice_addr[cc] ||
        s->tile_id[s->rs_to_ts[cn]] != s->tile_id[s->rs_to_ts[cc]]) {
        return false;
    }
    return true;
}

/* 6.4.2 prediction block availability */
static bool avail_pb(HevcdCtx *s, int xcb, int ycb, int ncbs, int xpb, int ypb,
                     int npbw, int npbh, int part_idx, int xn, int yn)
{
    bool same_cb = xcb <= xn && ycb <= yn && xcb + ncbs > xn &&
                   ycb + ncbs > yn;
    bool avail;

    if (!same_cb) {
        avail = avail_zs(s, xpb, ypb, xn, yn);
    } else if ((npbw << 1) == ncbs && (npbh << 1) == ncbs && part_idx == 1 &&
               ycb + npbh <= yn && xcb + npbw > xn) {
        avail = false;
    } else {
        avail = true;
    }
    if (avail && s->pred_mode[idx4(s, xn, yn)] == MODE_INTRA) {
        avail = false;
    }
    return avail;
}

static void setup_maps(HevcdCtx *s)
{
    const HevcdPicParams *pp = s->pp;
    int ts = 0;

    /* 6.5.1 CTB raster and tile scanning */
    for (int ty = 0; ty < pp->num_tile_rows; ty++) {
        for (int tx = 0; tx < pp->num_tile_cols; tx++) {
            for (int y = pp->row_bd[ty]; y < pp->row_bd[ty + 1]; y++) {
                for (int x = pp->col_bd[tx]; x < pp->col_bd[tx + 1]; x++) {
                    int rs = y * s->ctb_w + x;

                    s->rs_to_ts[rs] = ts;
                    s->ts_to_rs[ts] = rs;
                    s->tile_id[ts] = ty * pp->num_tile_cols + tx;
                    ts++;
                }
            }
        }
    }
    /* 6.5.2 z-scan order array initialisation */
    for (int y = 0; y < s->min_tb_h; y++) {
        for (int x = 0; x < s->min_tb_w; x++) {
            int tbx = (x << pp->log2_min_tb) >> pp->log2_ctb;
            int tby = (y << pp->log2_min_tb) >> pp->log2_ctb;
            int ctb = s->rs_to_ts[tby * s->ctb_w + tbx];
            int v = ctb << ((pp->log2_ctb - pp->log2_min_tb) * 2);

            for (int i = 0; i < pp->log2_ctb - pp->log2_min_tb; i++) {
                int m = 1 << i;

                v += (m & x ? m * m : 0) + (m & y ? 2 * m * m : 0);
            }
            s->min_tb_zs[y * s->min_tb_w + x] = v;
        }
    }
}

static inline uint16_t *pel(HevcdCtx *s, int c, int x, int y)
{
    return s->out->plane[c] + y * s->out->stride[c] + x;
}

/* ------------------------------------------------------------------ */
/* Intra prediction (8.4.4.2) */

static bool intra_sample_avail(HevcdCtx *s, int xc, int yc, int xn, int yn)
{
    if (!avail_zs(s, xc, yc, xn, yn)) {
        return false;
    }
    if (s->pp->constrained_intra &&
        s->pred_mode[idx4(s, xn, yn)] != MODE_INTRA) {
        return false;
    }
    return true;
}

/* x0, y0 in component samples */
static void intra_pred(HevcdCtx *s, int x0, int y0, int log2, int c, int mode)
{
    const HevcdPicParams *pp = s->pp;
    int n = 1 << log2, sh = c ? 1 : 0;
    int bd = c ? pp->bit_depth_c : pp->bit_depth;
    /* ref[0] = p[-1][-1]; left[i] = p[-1][i]; top[i] = p[i][-1] */
    int left_b[2 * 32 + 1], top_b[2 * 32 + 1];
    int *left = left_b + 1, *top = top_b + 1;
    bool la[2 * 32 + 1], ta[2 * 32 + 1];
    bool *lav = la + 1, *tav = ta + 1;
    int xl = x0 << sh, yl = y0 << sh;    /* luma position of the block */
    int unit = c ? 2 : 4;               /* samples per 4x4 luma block */
    bool any = false;
    uint16_t *dst = pel(s, c, x0, y0);
    int stride = s->out->stride[c];
    int cw = s->w >> sh, ch = s->h >> sh;

    /* availability, in units of 4x4 luma blocks */
    lav[-1] = tav[-1] = intra_sample_avail(s, xl, yl, xl - 1, yl - 1);
    any = lav[-1];
    for (int i = 0; i < 2 * n; i += unit) {
        bool a = y0 + i < ch &&
                 intra_sample_avail(s, xl, yl, xl - 1, (y0 + i) << sh);
        bool b = x0 + i < cw &&
                 intra_sample_avail(s, xl, yl, (x0 + i) << sh, yl - 1);

        for (int k = i; k < i + unit; k++) {
            lav[k] = a;
            tav[k] = b;
        }
        any |= a | b;
    }

    if (!any) {
        for (int i = -1; i < 2 * n; i++) {
            left[i] = top[i] = 1 << (bd - 1);
        }
    } else {
        for (int i = -1; i < 2 * n; i++) {
            if (lav[i]) {
                left[i] = pel(s, c, x0 - 1, y0 + i)[0];
            }
            if (i >= 0 && tav[i]) {
                top[i] = pel(s, c, x0 + i, y0 - 1)[0];
            }
        }
        /* 8.4.4.2.2 substitution */
        if (!lav[2 * n - 1]) {
            int v = 0;
            bool found = false;

            for (int i = 2 * n - 1; i >= -1 && !found; i--) {
                if (lav[i]) {
                    v = left[i];
                    found = true;
                }
            }
            for (int i = 0; i < 2 * n && !found; i++) {
                if (tav[i]) {
                    v = top[i];
                    found = true;
                }
            }
            left[2 * n - 1] = v;
        }
        for (int i = 2 * n - 2; i >= -1; i--) {
            if (!lav[i]) {
                left[i] = left[i + 1];
            }
        }
        top[-1] = left[-1];
        for (int i = 0; i < 2 * n; i++) {
            if (!tav[i]) {
                top[i] = top[i - 1];
            }
        }
    }

    /* 8.4.4.2.3 filtering (luma only for 4:2:0) */
    if (c == 0 && mode != 1 && n != 4) {
        int dist = MIN(abs(mode - 26), abs(mode - 10));
        int thres = n == 8 ? 7 : n == 16 ? 1 : 0;

        if (dist > thres) {
            int fl_b[2 * 32 + 1], ft_b[2 * 32 + 1];
            int *fl = fl_b + 1, *ft = ft_b + 1;
            int t = 1 << (bd - 5);

            if (pp->strong_intra_smoothing && n == 32 &&
                abs(left[-1] + top[2 * n - 1] - 2 * top[n - 1]) < t &&
                abs(left[-1] + left[2 * n - 1] - 2 * left[n - 1]) < t) {
                fl[-1] = ft[-1] = left[-1];
                for (int i = 0; i < 63; i++) {
                    fl[i] = ((63 - i) * left[-1] + (i + 1) * left[63] +
                             32) >> 6;
                    ft[i] = ((63 - i) * top[-1] + (i + 1) * top[63] + 32) >> 6;
                }
                fl[63] = left[63];
                ft[63] = top[63];
            } else {
                fl[-1] = ft[-1] = (left[0] + 2 * left[-1] + top[0] + 2) >> 2;
                for (int i = 0; i < 2 * n - 1; i++) {
                    fl[i] = (left[i + 1] + 2 * left[i] + left[i - 1] + 2) >> 2;
                    ft[i] = (top[i + 1] + 2 * top[i] + top[i - 1] + 2) >> 2;
                }
                fl[2 * n - 1] = left[2 * n - 1];
                ft[2 * n - 1] = top[2 * n - 1];
            }
            memcpy(left_b, fl_b, sizeof(left_b));
            memcpy(top_b, ft_b, sizeof(top_b));
        }
    }

    if (mode == 0) {            /* planar */
        for (int y = 0; y < n; y++) {
            for (int x = 0; x < n; x++) {
                dst[y * stride + x] =
                    ((n - 1 - x) * left[y] + (x + 1) * top[n] +
                     (n - 1 - y) * top[x] + (y + 1) * left[n] + n) >>
                    (log2 + 1);
            }
        }
    } else if (mode == 1) {     /* DC */
        int sum = n, dc;

        for (int i = 0; i < n; i++) {
            sum += left[i] + top[i];
        }
        dc = sum >> (log2 + 1);
        for (int y = 0; y < n; y++) {
            for (int x = 0; x < n; x++) {
                dst[y * stride + x] = dc;
            }
        }
        if (c == 0 && n < 32) {
            dst[0] = (left[0] + 2 * dc + top[0] + 2) >> 2;
            for (int x = 1; x < n; x++) {
                dst[x] = (top[x] + 3 * dc + 2) >> 2;
            }
            for (int y = 1; y < n; y++) {
                dst[y * stride] = (left[y] + 3 * dc + 2) >> 2;
            }
        }
    } else {
        int angle = intra_angle[mode];
        int refb[3 * 32 + 1], *ref = refb + 32;
        const int *main_ = mode >= 18 ? top : left;
        const int *side = mode >= 18 ? left : top;
        int maxv = (1 << bd) - 1;

        for (int x = 0; x <= n; x++) {
            ref[x] = main_[x - 1];
        }
        if (angle < 0) {
            if (((n * angle) >> 5) < -1) {
                for (int x = (n * angle) >> 5; x <= -1; x++) {
                    ref[x] = side[-1 + ((x * inv_angle[mode] + 128) >> 8)];
                }
            }
        } else {
            for (int x = n + 1; x <= 2 * n; x++) {
                ref[x] = main_[x - 1];
            }
        }
        for (int j = 0; j < n; j++) {        /* j = y for vertical modes */
            int iidx = ((j + 1) * angle) >> 5;
            int ifact = ((j + 1) * angle) & 31;

            for (int i = 0; i < n; i++) {
                int v;

                if (ifact) {
                    v = ((32 - ifact) * ref[i + iidx + 1] +
                         ifact * ref[i + iidx + 2] + 16) >> 5;
                } else {
                    v = ref[i + iidx + 1];
                }
                if (mode >= 18) {
                    dst[j * stride + i] = v;
                } else {
                    dst[i * stride + j] = v;
                }
            }
        }
        if (c == 0 && n < 32) {
            if (mode == 26) {
                for (int y = 0; y < n; y++) {
                    dst[y * stride] = clip3(0, maxv,
                                    top[0] + ((left[y] - left[-1]) >> 1));
                }
            } else if (mode == 10) {
                for (int x = 0; x < n; x++) {
                    dst[x] = clip3(0, maxv,
                                   left[0] + ((top[x] - top[-1]) >> 1));
                }
            }
        }
    }
}

/* ------------------------------------------------------------------ */
/* Scaling, transformation and reconstruction (8.6) */

static int chroma_qp(HevcdCtx *s, int c)
{
    int off = c == 1 ? s->sl->cb_qp_offset : s->sl->cr_qp_offset;
    int qpi = clip3(-s->qp_bd_c, 57, s->cur_qpy + off), qpc;

    if (qpi < 30) {
        qpc = qpi;
    } else if (qpi > 43) {
        qpc = qpi - 6;
    } else {
        qpc = qpc_table[qpi - 30];
    }
    return qpc + s->qp_bd_c;
}

static void transform_1d(const int32_t *in, int in_step, int32_t *out,
                         int out_step, int log2, bool dst, int nz)
{
    int n = 1 << log2, step = 32 >> log2;

    for (int i = 0; i < n; i++) {
        int64_t sum = 0;

        for (int k = 0; k < nz; k++) {
            int coef = dst ? dst4[k][i] : trans32[k * step][i];

            sum += (int64_t)coef * in[k * in_step];
        }
        out[i * out_step] = (int32_t)sum;
    }
}

/*
 * Turn the coefficient levels in s->coeffs into residuals and add them to
 * component c at (x0, y0).
 */
static void reconstruct_residual(HevcdCtx *s, int x0, int y0, int log2, int c,
                                 bool tskip, bool intra)
{
    const HevcdPicParams *pp = s->pp;
    int n = 1 << log2, bd = c ? pp->bit_depth_c : pp->bit_depth;
    int32_t *d = s->coeffs;
    int32_t res[32 * 32];
    int maxv = (1 << bd) - 1;
    uint16_t *dst = pel(s, c, x0, y0);
    int stride = s->out->stride[c];

    if (s->cu_bypass) {
        memcpy(res, d, n * n * sizeof(int32_t));
    } else {
        int qp = c ? chroma_qp(s, c) : s->cur_qpy + s->qp_bd_y;
        int bdshift = bd + log2 - 5;
        int64_t scale = (int64_t)level_scale[qp % 6] << (qp / 6);
        const uint8_t *m = NULL;
        int bds = 20 - bd;

        if (pp->scaling_list && !(tskip && n > 4)) {
            int size_id = log2 - 2;
            int mid = size_id == 3 ? (intra ? 0 : 1) : c + (intra ? 0 : 3);

            m = pp->scaling + scaling_offset[size_id][mid];
        }
        for (int i = 0; i < n * n; i++) {
            if (d[i]) {
                int64_t v = (int64_t)d[i] * (m ? m[i] : 16) * scale;

                v = (v + ((int64_t)1 << (bdshift - 1))) >> bdshift;
                d[i] = clip3(-32768, 32767, (int)v);
            }
        }
        if (tskip) {
            for (int i = 0; i < n * n; i++) {
                res[i] = ((d[i] << 7) + (1 << (bds - 1))) >> bds;
            }
        } else {
            bool use_dst = c == 0 && intra && n == 4;
            int32_t tmp[32 * 32];
            int nzr = 0, nzc = 0;

            for (int y = 0; y < n; y++) {
                for (int x = 0; x < n; x++) {
                    if (d[y * n + x]) {
                        nzr = MAX(nzr, y + 1);
                        nzc = MAX(nzc, x + 1);
                    }
                }
            }
            /* vertical: each column x */
            for (int x = 0; x < n; x++) {
                if (x >= nzc) {
                    for (int y = 0; y < n; y++) {
                        tmp[y * n + x] = 0;
                    }
                    continue;
                }
                transform_1d(d + x, n, tmp + x, n, log2, use_dst, nzr);
                for (int y = 0; y < n; y++) {
                    tmp[y * n + x] = clip3(-32768, 32767,
                                           (tmp[y * n + x] + 64) >> 7);
                }
            }
            /* horizontal: each row y */
            for (int y = 0; y < n; y++) {
                transform_1d(tmp + y * n, 1, res + y * n, 1, log2, use_dst,
                             nzc);
                for (int x = 0; x < n; x++) {
                    res[y * n + x] = (res[y * n + x] + (1 << (bds - 1))) >> bds;
                }
            }
        }
    }
    for (int y = 0; y < n; y++) {
        for (int x = 0; x < n; x++) {
            dst[y * stride + x] = clip3(0, maxv, dst[y * stride + x] +
                                        res[y * n + x]);
        }
    }
}

/* ------------------------------------------------------------------ */
/* residual_coding() (7.3.8.11) */

static void residual_coding(HevcdCtx *s, int x0, int y0, int log2, int c,
                            int scan_idx, bool intra)
{
    const HevcdPicParams *pp = s->pp;
    int n = 1 << log2, nsb = 1 << (log2 - 2);
    int32_t *coef = s->coeffs;
    bool tskip = false;
    int last_x, last_y, pfx, ctx_off, ctx_shift, cmax;
    uint8_t csbf[8][8];
    int last_sb, last_pos;
    int greater1_ctx = 1;
    const uint8_t *sb_scan = scan_pos[log2 - 2][scan_idx];
    const uint8_t *pos_scan = scan_pos[2][scan_idx];

    memset(coef, 0, n * n * sizeof(int32_t));
    memset(csbf, 0, sizeof(csbf));

    if (pp->transform_skip && !s->cu_bypass && log2 == 2) {
        tskip = decode_bin(s, CTX_TSKIP + (c ? 1 : 0));
    }

    /* last_sig_coeff_{x,y}_prefix */
    cmax = (log2 << 1) - 1;
    if (c == 0) {
        ctx_off = 3 * (log2 - 2) + ((log2 - 1) >> 2);
        ctx_shift = (log2 + 1) >> 2;
    } else {
        ctx_off = 15;
        ctx_shift = log2 - 2;
    }
    for (pfx = 0; pfx < cmax &&
         decode_bin(s, CTX_LAST_X + ctx_off + (pfx >> ctx_shift)); pfx++) {
    }
    last_x = pfx;
    for (pfx = 0; pfx < cmax &&
         decode_bin(s, CTX_LAST_Y + ctx_off + (pfx >> ctx_shift)); pfx++) {
    }
    last_y = pfx;
    if (last_x > 3) {
        int nb = (last_x >> 1) - 1;
        int sfx = decode_bypass_bits(s, nb);

        last_x = (1 << nb) * (2 + (last_x & 1)) + sfx;
    }
    if (last_y > 3) {
        int nb = (last_y >> 1) - 1;
        int sfx = decode_bypass_bits(s, nb);

        last_y = (1 << nb) * (2 + (last_y & 1)) + sfx;
    }
    if (scan_idx == 2) {
        int t = last_x;

        last_x = last_y;
        last_y = t;
    }

    /* locate the last position */
    last_sb = nsb * nsb - 1;
    last_pos = 16;
    if (last_x >= n || last_y >= n) {
        s->error = true;
        return;
    }
    for (;;) {
        int xs, ys, xc, yc;

        if (last_pos == 0) {
            last_pos = 16;
            last_sb--;
        }
        last_pos--;
        xs = sb_scan[last_sb] & 15;
        ys = sb_scan[last_sb] >> 4;
        xc = (xs << 2) + (pos_scan[last_pos] & 15);
        yc = (ys << 2) + (pos_scan[last_pos] >> 4);
        if (xc == last_x && yc == last_y) {
            break;
        }
    }

    for (int i = last_sb; i >= 0; i--) {
        int xs = sb_scan[i] & 15, ys = sb_scan[i] >> 4;
        bool infer_dc = false;
        uint8_t sig[16];
        int abs_lvl[16];
        int nsig = 0, first_sig = 16, last_sig = -1;
        int last_g1 = -1;
        bool sign[16];
        int ctx_set;

        memset(sig, 0, sizeof(sig));
        if (i < last_sb && i > 0) {
            int csbf_ctx = 0;

            if (xs < nsb - 1) {
                csbf_ctx += csbf[xs + 1][ys];
            }
            if (ys < nsb - 1) {
                csbf_ctx += csbf[xs][ys + 1];
            }
            csbf[xs][ys] = decode_bin(s, CTX_CSBF + MIN(csbf_ctx, 1) +
                                      (c ? 2 : 0));
            infer_dc = true;
        } else {
            csbf[xs][ys] = 1;
        }

        for (int k = (i == last_sb) ? last_pos : 15; k >= 0; k--) {
            int xp = pos_scan[k] & 15, yp = pos_scan[k] >> 4;
            int xc = (xs << 2) + xp, yc = (ys << 2) + yp;

            if (i == last_sb && k == last_pos) {
                sig[k] = 1;
                continue;
            }
            if (!csbf[xs][ys]) {
                continue;
            }
            if (k > 0 || !infer_dc) {
                int sig_ctx;

                if (log2 == 2) {
                    sig_ctx = ctx_idx_map4x4[(yc << 2) + xc];
                } else if (xc + yc == 0) {
                    sig_ctx = 0;
                } else {
                    int prev = 0;

                    if (xs < nsb - 1) {
                        prev += csbf[xs + 1][ys];
                    }
                    if (ys < nsb - 1) {
                        prev += csbf[xs][ys + 1] << 1;
                    }
                    switch (prev) {
                    case 0:
                        sig_ctx = (xp + yp == 0) ? 2 : (xp + yp < 3) ? 1 : 0;
                        break;
                    case 1:
                        sig_ctx = yp == 0 ? 2 : yp == 1 ? 1 : 0;
                        break;
                    case 2:
                        sig_ctx = xp == 0 ? 2 : xp == 1 ? 1 : 0;
                        break;
                    default:
                        sig_ctx = 2;
                        break;
                    }
                    if (c == 0) {
                        if (xs + ys > 0) {
                            sig_ctx += 3;
                        }
                        sig_ctx += log2 == 3 ? (scan_idx == 0 ? 9 : 15) : 21;
                    } else {
                        sig_ctx += log2 == 3 ? (scan_idx == 0 ? 9 : 15) : 12;
                    }
                }
                sig[k] = decode_bin(s, CTX_SIG + (c ? 27 : 0) + sig_ctx);
                if (sig[k]) {
                    infer_dc = false;
                }
            } else {
                /* k == 0 and every other flag of the sub-block was 0 */
                sig[k] = 1;
            }
        }

        /* greater1 / greater2 */
        for (int k = 15; k >= 0; k--) {
            if (sig[k]) {
                if (last_sig < 0) {
                    last_sig = k;
                }
                first_sig = k;
                nsig++;
            }
            abs_lvl[k] = sig[k];
        }
        if (!nsig) {
            continue;
        }
        ctx_set = (i > 0 && c == 0) ? 2 : 0;
        if (greater1_ctx == 0) {
            ctx_set++;
        }
        greater1_ctx = 1;
        {
            int ng1 = 0;

            for (int k = 15; k >= 0; k--) {
                int f;

                if (!sig[k]) {
                    continue;
                }
                if (ng1 == 8) {
                    break;
                }
                ng1++;
                f = decode_bin(s, CTX_GT1 + ctx_set * 4 + greater1_ctx +
                               (c ? 16 : 0));
                abs_lvl[k] += f;
                if (f) {
                    greater1_ctx = 0;
                    if (last_g1 < 0) {
                        last_g1 = k;
                    }
                } else if (greater1_ctx > 0 && greater1_ctx < 3) {
                    greater1_ctx++;
                }
            }
        }
        if (last_g1 >= 0) {
            abs_lvl[last_g1] += decode_bin(s, CTX_GT2 + ctx_set +
                                           (c ? 4 : 0));
        }
        {
            bool hidden = pp->sign_hiding && !s->cu_bypass &&
                          last_sig - first_sig > 3;

            for (int k = 15; k >= 0; k--) {
                sign[k] = false;
                if (sig[k] && (!hidden || k != first_sig)) {
                    sign[k] = decode_bypass(s);
                }
            }
            {
                int num_sig = 0, sum_abs = 0, rice = 0;

                for (int k = 15; k >= 0; k--) {
                    int base, lvl;

                    if (!sig[k]) {
                        continue;
                    }
                    base = abs_lvl[k];
                    lvl = base;
                    if (base == ((num_sig < 8) ?
                                 ((k == last_g1) ? 3 : 2) : 1)) {
                        /* coeff_abs_level_remaining (9.3.3.11) */
                        int prefix = 0, rem;

                        while (prefix < 32 && decode_bypass(s)) {
                            prefix++;
                        }
                        if (prefix < 3) {
                            rem = (prefix << rice) +
                                  decode_bypass_bits(s, rice);
                        } else {
                            rem = (((1 << (prefix - 3)) + 3 - 1) << rice) +
                                  decode_bypass_bits(s, prefix - 3 + rice);
                        }
                        lvl = base + rem;
                        if (lvl > 3 * (1 << rice)) {
                            rice = MIN(rice + 1, 4);
                        }
                    }
                    {
                        int xc = (xs << 2) + (pos_scan[k] & 15);
                        int yc = (ys << 2) + (pos_scan[k] >> 4);
                        int v = sign[k] ? -lvl : lvl;

                        if (hidden) {
                            sum_abs += lvl;
                            if (k == first_sig && (sum_abs & 1)) {
                                v = -v;
                            }
                        }
                        coef[yc * n + xc] = v;
                    }
                    num_sig++;
                }
            }
        }
    }

    reconstruct_residual(s, x0, y0, log2, c, tskip, intra);
}

/* ------------------------------------------------------------------ */
/* Motion vector prediction (8.5.3.2) */

static void scale_mv(int16_t mv[2], int td, int tb)
{
    int tx, dsf;

    td = clip3(-128, 127, td);
    tb = clip3(-128, 127, tb);
    if (td == 0) {
        return;
    }
    tx = (16384 + (abs(td) >> 1)) / td;
    dsf = clip3(-4096, 4095, (tb * tx + 32) >> 6);
    for (int i = 0; i < 2; i++) {
        int v = dsf * mv[i];

        mv[i] = clip3(-32768, 32767, sign3(v) * ((abs(v) + 127) >> 8));
    }
}

static inline int16_t poc_diff(int16_t a, int16_t b)
{
    return (int16_t)(a - b);
}

/* Collocated motion of the 16x16 block covering (x, y) (8.5.3.2.9) */
static bool col_mv(HevcdCtx *s, int x, int y, int lx, int ref_idx,
                   int16_t mv[2])
{
    const uint8_t *e = s->col + (y >> 4) * s->col_stride +
                       (x >> 4) * HEVCD_COLMV_BYTES;
    uint8_t flags = e[12];
    int list, col_diff, cur_diff;
    const HevcdRef *r = &s->sl->refs[lx][ref_idx];

    if (!(flags & 3)) {
        return false;
    }
    if (!(flags & 1)) {
        list = 1;
    } else if (!(flags & 2)) {
        list = 0;
    } else if (s->sl->no_backward_pred) {
        list = lx;
    } else {
        list = s->sl->collocated_from_l0;
    }
    if (!!(flags & (4 << list)) != r->lt) {
        return false;
    }
    mv[0] = (int16_t)(e[list * 4] | (e[list * 4 + 1] << 8));
    mv[1] = (int16_t)(e[list * 4 + 2] | (e[list * 4 + 3] << 8));
    col_diff = (int16_t)(e[8 + list * 2] | (e[9 + list * 2] << 8));
    cur_diff = poc_diff(s->pp->cur_poc, r->poc);
    if (!r->lt && col_diff != cur_diff) {
        scale_mv(mv, col_diff, cur_diff);
    }
    return true;
}

/* 8.5.3.2.8 temporal luma motion vector prediction */
static bool temporal_mv(HevcdCtx *s, int xpb, int ypb, int w, int h, int lx,
                        int ref_idx, int16_t mv[2])
{
    int xbr = xpb + w, ybr = ypb + h, l = s->pp->log2_ctb;

    if (!s->pp->temporal_mvp || !s->col) {
        return false;
    }
    if ((ypb >> l) == (ybr >> l) && ybr < s->h && xbr < s->w &&
        col_mv(s, (xbr >> 4) << 4, (ybr >> 4) << 4, lx, ref_idx, mv)) {
        return true;
    }
    return col_mv(s, ((xpb + (w >> 1)) >> 4) << 4,
                  ((ypb + (h >> 1)) >> 4) << 4, lx, ref_idx, mv);
}

static bool same_motion(const MvField *a, const MvField *b)
{
    if (a->pred != b->pred) {
        return false;
    }
    for (int l = 0; l < 2; l++) {
        if ((a->pred & (1 << l)) &&
            (a->mv[l][0] != b->mv[l][0] || a->mv[l][1] != b->mv[l][1] ||
             a->ref_idx[l] != b->ref_idx[l])) {
            return false;
        }
    }
    return true;
}

static void merge_mode(HevcdCtx *s, int xcb, int ycb, int ncbs, int xpb,
                       int ypb, int w, int h, int part_idx, int merge_idx,
                       MvField *out)
{
    const HevcdSliceParams *sl = s->sl;
    int ow = w, oh = h, pm = s->cu_part_mode;
    int lpm = s->pp->log2_par_mrg_level;
    MvField cand[5 + 12 + 5];
    int n = 0;
    bool av_a1, av_b1, av_b0, av_a0, av_b2;
    const MvField *a1 = NULL, *b1 = NULL, *b0, *a0, *b2;
    int xn, yn;

    if (lpm > 2 && ncbs == 8) {
        xpb = xcb;
        ypb = ycb;
        w = h = ncbs;
        part_idx = 0;
    }
#define PAR_SAME(x_, y_) \
    ((xpb >> lpm) == ((x_) >> lpm) && (ypb >> lpm) == ((y_) >> lpm))

    /* A1 */
    xn = xpb - 1;
    yn = ypb + h - 1;
    av_a1 = !PAR_SAME(xn, yn) &&
            !(part_idx == 1 && (pm == PART_Nx2N || pm == PART_nLx2N ||
                                pm == PART_nRx2N)) &&
            avail_pb(s, xcb, ycb, ncbs, xpb, ypb, w, h, part_idx, xn, yn);
    if (av_a1) {
        a1 = &s->mvf[idx4(s, xn, yn)];
        cand[n++] = *a1;
    }
    /* B1 */
    xn = xpb + w - 1;
    yn = ypb - 1;
    av_b1 = !PAR_SAME(xn, yn) &&
            !(part_idx == 1 && (pm == PART_2NxN || pm == PART_2NxnU ||
                                pm == PART_2NxnD)) &&
            avail_pb(s, xcb, ycb, ncbs, xpb, ypb, w, h, part_idx, xn, yn);
    if (av_b1) {
        b1 = &s->mvf[idx4(s, xn, yn)];
        if (av_a1 && same_motion(a1, b1)) {
            av_b1 = false;
        } else {
            cand[n++] = *b1;
        }
    }
    /* B0 */
    xn = xpb + w;
    yn = ypb - 1;
    av_b0 = !PAR_SAME(xn, yn) &&
            avail_pb(s, xcb, ycb, ncbs, xpb, ypb, w, h, part_idx, xn, yn);
    if (av_b0) {
        b0 = &s->mvf[idx4(s, xn, yn)];
        if (b1 && same_motion(b1, b0)) {
            av_b0 = false;
        } else {
            cand[n++] = *b0;
        }
    }
    /* A0 */
    xn = xpb - 1;
    yn = ypb + h;
    av_a0 = !PAR_SAME(xn, yn) &&
            avail_pb(s, xcb, ycb, ncbs, xpb, ypb, w, h, part_idx, xn, yn);
    if (av_a0) {
        a0 = &s->mvf[idx4(s, xn, yn)];
        if (a1 && same_motion(a1, a0)) {
            av_a0 = false;
        } else {
            cand[n++] = *a0;
        }
    }
    /* B2 */
    xn = xpb - 1;
    yn = ypb - 1;
    av_b2 = !PAR_SAME(xn, yn) &&
            avail_pb(s, xcb, ycb, ncbs, xpb, ypb, w, h, part_idx, xn, yn);
    if (av_b2) {
        b2 = &s->mvf[idx4(s, xn, yn)];
        if ((a1 && same_motion(a1, b2)) || (b1 && same_motion(b1, b2)) ||
            av_a0 + av_a1 + av_b0 + av_b1 == 4) {
            av_b2 = false;
        } else {
            cand[n++] = *b2;
        }
    }
#undef PAR_SAME

    /* temporal */
    {
        MvField t = { .ref_idx = { 0, 0 } };

        if (temporal_mv(s, xpb, ypb, w, h, 0, 0, t.mv[0])) {
            t.pred |= 1;
        }
        if (sl->slice_type == HEVCD_SLICE_B &&
            temporal_mv(s, xpb, ypb, w, h, 1, 0, t.mv[1])) {
            t.pred |= 2;
        }
        if (t.pred) {
            cand[n++] = t;
        }
    }

    /* combined bi-predictive candidates */
    if (sl->slice_type == HEVCD_SLICE_B && n > 1 && n < sl->max_merge_cand) {
        static const uint8_t l0i[12] = { 0, 1, 0, 2, 1, 2, 0, 3, 1, 3, 2, 3 };
        static const uint8_t l1i[12] = { 1, 0, 2, 0, 2, 1, 3, 0, 3, 1, 3, 2 };
        int norig = n;

        for (int ci = 0; ci < norig * (norig - 1) && n < sl->max_merge_cand;
             ci++) {
            const MvField *l0 = &cand[l0i[ci]], *l1 = &cand[l1i[ci]];

            if ((l0->pred & 1) && (l1->pred & 2) &&
                (sl->refs[0][l0->ref_idx[0]].poc !=
                 sl->refs[1][l1->ref_idx[1]].poc ||
                 l0->mv[0][0] != l1->mv[1][0] ||
                 l0->mv[0][1] != l1->mv[1][1])) {
                MvField *c = &cand[n++];

                c->pred = 3;
                c->ref_idx[0] = l0->ref_idx[0];
                c->ref_idx[1] = l1->ref_idx[1];
                c->mv[0][0] = l0->mv[0][0];
                c->mv[0][1] = l0->mv[0][1];
                c->mv[1][0] = l1->mv[1][0];
                c->mv[1][1] = l1->mv[1][1];
            }
        }
    }

    /* zero candidates */
    {
        int nref = sl->slice_type == HEVCD_SLICE_P ? sl->nb_refs[0] :
                   MIN(sl->nb_refs[0], sl->nb_refs[1]);

        for (int zi = 0; n < sl->max_merge_cand && n < 5 + 12 + 5; zi++) {
            MvField *c = &cand[n++];
            int r = zi < nref ? zi : 0;

            memset(c, 0, sizeof(*c));
            c->ref_idx[0] = r;
            c->pred = 1;
            if (sl->slice_type == HEVCD_SLICE_B) {
                c->ref_idx[1] = r;
                c->pred = 3;
            }
        }
    }

    *out = cand[merge_idx < n ? merge_idx : 0];
    if (out->pred == 3 && ow + oh == 12) {
        out->pred = 1;
    }
    if (!(out->pred & 1)) {
        out->ref_idx[0] = -1;
    }
    if (!(out->pred & 2)) {
        out->ref_idx[1] = -1;
    }
}

/* Spatial AMVP candidate, 8.5.3.2.7; returns availability */
static bool amvp_nb_noscale(HevcdCtx *s, const MvField *nb, int lx,
                            int16_t target_poc, int16_t mv[2])
{
    for (int k = 0; k < 2; k++) {
        int l = k ? !lx : lx;

        if ((nb->pred & (1 << l)) &&
            s->sl->refs[l][nb->ref_idx[l]].poc == target_poc) {
            mv[0] = nb->mv[l][0];
            mv[1] = nb->mv[l][1];
            return true;
        }
    }
    return false;
}

static bool amvp_nb_scale(HevcdCtx *s, const MvField *nb, int lx,
                          const HevcdRef *target, int16_t mv[2])
{
    for (int k = 0; k < 2; k++) {
        int l = k ? !lx : lx;
        const HevcdRef *r;

        if (!(nb->pred & (1 << l))) {
            continue;
        }
        r = &s->sl->refs[l][nb->ref_idx[l]];
        if (r->lt != target->lt) {
            continue;
        }
        mv[0] = nb->mv[l][0];
        mv[1] = nb->mv[l][1];
        if (!r->lt && !target->lt) {
            scale_mv(mv, poc_diff(s->pp->cur_poc, r->poc),
                     poc_diff(s->pp->cur_poc, target->poc));
        }
        return true;
    }
    return false;
}

static void amvp(HevcdCtx *s, int xcb, int ycb, int ncbs, int xpb, int ypb,
                 int w, int h, int part_idx, int lx, int ref_idx, int mvp_flag,
                 int16_t mvp[2])
{
    const HevcdRef *target = &s->sl->refs[lx][ref_idx];
    int xa[2] = { xpb - 1, xpb - 1 }, ya[2] = { ypb + h, ypb + h - 1 };
    int xb[3] = { xpb + w, xpb + w - 1, xpb - 1 };
    int yb[3] = { ypb - 1, ypb - 1, ypb - 1 };
    bool ava[2], avb[3], is_scaled, fa = false, fb = false;
    int16_t mva[2] = { 0, 0 }, mvb[2] = { 0, 0 };
    int16_t list[3][2];
    int n = 0;

    for (int k = 0; k < 2; k++) {
        ava[k] = avail_pb(s, xcb, ycb, ncbs, xpb, ypb, w, h, part_idx,
                          xa[k], ya[k]);
    }
    is_scaled = ava[0] || ava[1];
    for (int k = 0; k < 2 && !fa; k++) {
        if (ava[k]) {
            fa = amvp_nb_noscale(s, &s->mvf[idx4(s, xa[k], ya[k])], lx,
                                 target->poc, mva);
        }
    }
    for (int k = 0; k < 2 && !fa; k++) {
        if (ava[k]) {
            fa = amvp_nb_scale(s, &s->mvf[idx4(s, xa[k], ya[k])], lx,
                               target, mva);
        }
    }
    for (int k = 0; k < 3; k++) {
        avb[k] = avail_pb(s, xcb, ycb, ncbs, xpb, ypb, w, h, part_idx,
                          xb[k], yb[k]);
    }
    for (int k = 0; k < 3 && !fb; k++) {
        if (avb[k]) {
            fb = amvp_nb_noscale(s, &s->mvf[idx4(s, xb[k], yb[k])], lx,
                                 target->poc, mvb);
        }
    }
    if (!is_scaled && fb) {
        fa = true;
        mva[0] = mvb[0];
        mva[1] = mvb[1];
    }
    if (!is_scaled) {
        fb = false;
        for (int k = 0; k < 3 && !fb; k++) {
            if (avb[k]) {
                fb = amvp_nb_scale(s, &s->mvf[idx4(s, xb[k], yb[k])], lx,
                                   target, mvb);
            }
        }
    }

    if (fa) {
        list[n][0] = mva[0];
        list[n][1] = mva[1];
        n++;
    }
    if (fb && !(fa && mva[0] == mvb[0] && mva[1] == mvb[1])) {
        list[n][0] = mvb[0];
        list[n][1] = mvb[1];
        n++;
    }
    if (n < 2) {
        int16_t t[2];

        if (temporal_mv(s, xpb, ypb, w, h, lx, ref_idx, t)) {
            list[n][0] = t[0];
            list[n][1] = t[1];
            n++;
        }
    }
    while (n < 2) {
        list[n][0] = list[n][1] = 0;
        n++;
    }
    mvp[0] = list[mvp_flag][0];
    mvp[1] = list[mvp_flag][1];
}

/* ------------------------------------------------------------------ */
/* Fractional sample interpolation and weighted prediction (8.5.3.3) */

static void mc_block(HevcdCtx *s, const HevcdFrame *ref, int c, int xb,
                     int yb, int w, int h, const int16_t mv[2], int16_t *dst)
{
    const HevcdPicParams *pp = s->pp;
    int bd = c ? pp->bit_depth_c : pp->bit_depth;
    int shift1 = MIN(4, bd - 8), shift3 = 14 - bd;
    int fb = c ? 3 : 2, taps = c ? 4 : 8, before = c ? 1 : 3;
    int fx = mv[0] & ((1 << fb) - 1), fy = mv[1] & ((1 << fb) - 1);
    int xi = xb + (mv[0] >> fb) - before, yi = yb + (mv[1] >> fb) - before;
    int pw = s->w >> (c ? 1 : 0), ph = s->h >> (c ? 1 : 0);
    int ww = w + taps - 1, wh = h + taps - 1;
    int32_t src[(64 + 7) * (64 + 7)], tmp[(64 + 7) * 64];
    const int8_t *hf = c ? chroma_filter[fx] : luma_filter[fx];
    const int8_t *vf = c ? chroma_filter[fy] : luma_filter[fy];

    for (int y = 0; y < wh; y++) {
        int yy = clip3(0, ph - 1, yi + y);
        const uint16_t *row = ref->plane[c] + yy * ref->stride[c];

        for (int x = 0; x < ww; x++) {
            src[y * ww + x] = row[clip3(0, pw - 1, xi + x)];
        }
    }
    if (!fx && !fy) {
        for (int y = 0; y < h; y++) {
            for (int x = 0; x < w; x++) {
                dst[y * w + x] = src[(y + before) * ww + x + before] << shift3;
            }
        }
        return;
    }
    if (!fy) {
        for (int y = 0; y < h; y++) {
            for (int x = 0; x < w; x++) {
                int sum = 0;

                for (int t = 0; t < taps; t++) {
                    sum += hf[t] * src[(y + before) * ww + x + t];
                }
                dst[y * w + x] = sum >> shift1;
            }
        }
        return;
    }
    if (!fx) {
        for (int y = 0; y < h; y++) {
            for (int x = 0; x < w; x++) {
                int sum = 0;

                for (int t = 0; t < taps; t++) {
                    sum += vf[t] * src[(y + t) * ww + x + before];
                }
                dst[y * w + x] = sum >> shift1;
            }
        }
        return;
    }
    for (int y = 0; y < wh; y++) {
        for (int x = 0; x < w; x++) {
            int sum = 0;

            for (int t = 0; t < taps; t++) {
                sum += hf[t] * src[y * ww + x + t];
            }
            tmp[y * w + x] = sum >> shift1;
        }
    }
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            int sum = 0;

            for (int t = 0; t < taps; t++) {
                sum += vf[t] * tmp[(y + t) * w + x];
            }
            dst[y * w + x] = sum >> 6;
        }
    }
}

static const HevcdFrame *ref_frame(HevcdCtx *s, int lx, int ref_idx)
{
    return s->refs[s->sl->refs[lx][ref_idx].dpb & (HEVCD_MAX_DPB - 1)];
}

static void predict_inter(HevcdCtx *s, int xpb, int ypb, int w, int h,
                          const MvField *mvf)
{
    const HevcdPicParams *pp = s->pp;

    for (int c = 0; c < 3; c++) {
        int bd = c ? pp->bit_depth_c : pp->bit_depth;
        int maxv = (1 << bd) - 1, sh = c ? 1 : 0;
        int bw = w >> sh, bh = h >> sh, xb = xpb >> sh, yb = ypb >> sh;
        int shift1 = 14 - bd;
        uint16_t *dst = pel(s, c, xb, yb);
        int stride = s->out->stride[c];
        const HevcdRef *r[2] = { NULL, NULL };
        bool weighted = false;

        for (int l = 0; l < 2; l++) {
            if (mvf->pred & (1 << l)) {
                const HevcdFrame *f = ref_frame(s, l, mvf->ref_idx[l]);

                r[l] = &s->sl->refs[l][mvf->ref_idx[l]];
                weighted |= r[l]->weighted;
                if (f) {
                    mc_block(s, f, c, xb, yb, bw, bh, mvf->mv[l],
                             s->mc_tmp[l]);
                } else {
                    for (int i = 0; i < bw * bh; i++) {
                        s->mc_tmp[l][i] = 1 << 13;
                    }
                }
            }
        }
        if (mvf->pred == 3) {
            const int16_t *p0 = s->mc_tmp[0], *p1 = s->mc_tmp[1];

            if (weighted) {
                int lwd = (c ? r[0]->chroma_log2_wd : r[0]->luma_log2_wd) +
                          shift1;
                int w0 = c ? r[0]->chroma_w[c - 1] : r[0]->luma_w;
                int w1 = c ? r[1]->chroma_w[c - 1] : r[1]->luma_w;
                int o0 = (c ? r[0]->chroma_o[c - 1] : r[0]->luma_o) *
                         (1 << (bd - 8));
                int o1 = (c ? r[1]->chroma_o[c - 1] : r[1]->luma_o) *
                         (1 << (bd - 8));

                for (int y = 0; y < bh; y++) {
                    for (int x = 0; x < bw; x++) {
                        int i = y * bw + x;

                        dst[y * stride + x] = clip3(0, maxv,
                            (p0[i] * w0 + p1[i] * w1 +
                             ((o0 + o1 + 1) << lwd)) >> (lwd + 1));
                    }
                }
            } else {
                int shift2 = 15 - bd, off2 = 1 << (shift2 - 1);

                for (int y = 0; y < bh; y++) {
                    for (int x = 0; x < bw; x++) {
                        int i = y * bw + x;

                        dst[y * stride + x] = clip3(0, maxv,
                                            (p0[i] + p1[i] + off2) >> shift2);
                    }
                }
            }
        } else {
            int l = mvf->pred == 2;
            const int16_t *p = s->mc_tmp[l];

            if (weighted) {
                int lwd = (c ? r[l]->chroma_log2_wd : r[l]->luma_log2_wd) +
                          shift1;
                int w0 = c ? r[l]->chroma_w[c - 1] : r[l]->luma_w;
                int o0 = (c ? r[l]->chroma_o[c - 1] : r[l]->luma_o) *
                         (1 << (bd - 8));

                for (int y = 0; y < bh; y++) {
                    for (int x = 0; x < bw; x++) {
                        int v = p[y * bw + x] * w0;

                        v = lwd >= 1 ? ((v + (1 << (lwd - 1))) >> lwd) : v;
                        dst[y * stride + x] = clip3(0, maxv, v + o0);
                    }
                }
            } else {
                int off1 = 1 << (shift1 - 1);

                for (int y = 0; y < bh; y++) {
                    for (int x = 0; x < bw; x++) {
                        dst[y * stride + x] = clip3(0, maxv,
                                            (p[y * bw + x] + off1) >> shift1);
                    }
                }
            }
        }
    }
}

/* ------------------------------------------------------------------ */
/* Coding tree syntax and reconstruction (7.3.8) */

#define EDGE_TU 1
#define EDGE_PU 2

static void set_block(uint8_t *map, HevcdCtx *s, int x0, int y0, int w,
                      int h, uint8_t v)
{
    for (int y = y0 >> 2; y < (y0 + h) >> 2 && y < s->h4; y++) {
        for (int x = x0 >> 2; x < (x0 + w) >> 2 && x < s->w4; x++) {
            map[y * s->w4 + x] = v;
        }
    }
}

static void or_block(uint8_t *map, HevcdCtx *s, int x0, int y0, int w,
                     int h, uint8_t v)
{
    for (int y = y0 >> 2; y < (y0 + h) >> 2 && y < s->h4; y++) {
        for (int x = x0 >> 2; x < (x0 + w) >> 2 && x < s->w4; x++) {
            map[y * s->w4 + x] |= v;
        }
    }
}

static void mark_edges(HevcdCtx *s, int x0, int y0, int w, int h, uint8_t f)
{
    for (int y = y0 >> 2; y < (y0 + h) >> 2 && y < s->h4; y++) {
        if ((x0 >> 2) < s->w4) {
            s->bs_v[y * s->w4 + (x0 >> 2)] |= f;
        }
    }
    for (int x = x0 >> 2; x < (x0 + w) >> 2 && x < s->w4; x++) {
        if ((y0 >> 2) < s->h4) {
            s->bs_h[(y0 >> 2) * s->w4 + x] |= f;
        }
    }
}

/* 8.6.1 derivation of the quantization parameter predictor */
static void start_qg(HevcdCtx *s, int xqg, int yqg)
{
    int qpa, qpb, mask = s->ctb_size - 1;

    if (s->first_qg) {
        s->qp_prev = s->slice_qp_y;
        s->first_qg = false;
    }
    qpa = (xqg & mask) ? s->qp_y[idx4(s, xqg - 1, yqg)] : s->qp_prev;
    qpb = (yqg & mask) ? s->qp_y[idx4(s, xqg, yqg - 1)] : s->qp_prev;
    s->qpy_pred = (qpa + qpb + 1) >> 1;
    s->cu_qp_delta = 0;
    s->is_cu_qp_delta_coded = false;
    s->cur_qpy = s->qpy_pred;
}

static void update_qpy(HevcdCtx *s)
{
    s->cur_qpy = ((s->qpy_pred + s->cu_qp_delta + 52 + 2 * s->qp_bd_y) %
                  (52 + s->qp_bd_y)) - s->qp_bd_y;
}

static int scan_idx_for(int log2, int c, int mode)
{
    if (log2 == 2 || (log2 == 3 && c == 0)) {
        if (mode >= 6 && mode <= 14) {
            return 2;
        }
        if (mode >= 22 && mode <= 30) {
            return 1;
        }
    }
    return 0;
}

static void transform_unit(HevcdCtx *s, int x0, int y0, int xb, int yb,
                           int log2, int depth, int blk, bool cbf_l,
                           bool cbf_cb, bool cbf_cr, bool pcbf_cb,
                           bool pcbf_cr)
{
    bool intra = s->cu_pred_mode == MODE_INTRA;
    int lmode = s->intra_mode[idx4(s, x0, y0)];
    bool cbf_chroma = log2 == 2 ? (pcbf_cb || pcbf_cr) : (cbf_cb || cbf_cr);
    int n = 1 << log2;

    mark_edges(s, x0, y0, n, n, EDGE_TU);

    if ((cbf_l || cbf_chroma) && s->pp->cu_qp_delta &&
        !s->is_cu_qp_delta_coded) {
        int v = 0;

        while (v < 5 && decode_bin(s, CTX_CU_QP_DELTA + (v ? 1 : 0))) {
            v++;
        }
        if (v == 5) {
            int k = 0;

            while (k < 16 && decode_bypass(s)) {
                v += 1 << k;
                k++;
            }
            v += decode_bypass_bits(s, k);
        }
        if (v && decode_bypass(s)) {
            v = -v;
        }
        if (v < -(26 + s->qp_bd_y / 2) || v > 25 + s->qp_bd_y / 2) {
            s->error = true;
            v = 0;
        }
        s->is_cu_qp_delta_coded = true;
        s->cu_qp_delta = v;
        update_qpy(s);
    }

    if (intra) {
        intra_pred(s, x0, y0, log2, 0, lmode);
    }
    if (cbf_l) {
        residual_coding(s, x0, y0, log2, 0,
                        intra ? scan_idx_for(log2, 0, lmode) : 0, intra);
        or_block(s->bflags, s, x0, y0, n, n, BF_CODED);
    }
    if (log2 > 2) {
        int xc = x0 >> 1, yc = y0 >> 1, l2c = log2 - 1;

        for (int c = 1; c < 3; c++) {
            if (intra) {
                intra_pred(s, xc, yc, l2c, c, s->intra_chroma_mode);
            }
            if (c == 1 ? cbf_cb : cbf_cr) {
                residual_coding(s, xc, yc, l2c, c,
                                intra ? scan_idx_for(l2c, c,
                                                     s->intra_chroma_mode) : 0,
                                intra);
            }
        }
    } else if (blk == 3) {
        int xc = xb >> 1, yc = yb >> 1;

        for (int c = 1; c < 3; c++) {
            if (intra) {
                intra_pred(s, xc, yc, 2, c, s->intra_chroma_mode);
            }
            if (c == 1 ? pcbf_cb : pcbf_cr) {
                residual_coding(s, xc, yc, 2, c,
                                intra ? scan_idx_for(2, c,
                                                     s->intra_chroma_mode) : 0,
                                intra);
            }
        }
    }
}

static void transform_tree(HevcdCtx *s, int x0, int y0, int xb, int yb,
                           int log2, int depth, int blk, int max_depth,
                           bool intra_split, bool pcbf_cb, bool pcbf_cr)
{
    const HevcdPicParams *pp = s->pp;
    bool split, cbf_cb = false, cbf_cr = false, cbf_l = true;

    if (s->error) {
        return;
    }
    if (log2 <= pp->log2_max_tb && log2 > pp->log2_min_tb &&
        depth < max_depth && !(intra_split && depth == 0)) {
        split = decode_bin(s, CTX_SPLIT_TU + 5 - log2);
    } else {
        bool inter_split = pp->max_th_depth_inter == 0 &&
                           s->cu_pred_mode == MODE_INTER &&
                           s->cu_part_mode != PART_2Nx2N && depth == 0;

        split = log2 > pp->log2_max_tb || (intra_split && depth == 0) ||
                inter_split;
    }
    if (log2 > 2) {
        if (depth == 0 || pcbf_cb) {
            cbf_cb = decode_bin(s, CTX_CBF_CHROMA + depth);
        }
        if (depth == 0 || pcbf_cr) {
            cbf_cr = decode_bin(s, CTX_CBF_CHROMA + depth);
        }
    }
    if (split) {
        int h = 1 << (log2 - 1);
        /* children of a 8x8 node see the parent's chroma flags */
        bool ccb = log2 > 2 ? cbf_cb : pcbf_cb;
        bool ccr = log2 > 2 ? cbf_cr : pcbf_cr;

        if (log2 == 3) {
            ccb = cbf_cb;
            ccr = cbf_cr;
        }
        transform_tree(s, x0, y0, x0, y0, log2 - 1, depth + 1, 0, max_depth,
                       intra_split, ccb, ccr);
        transform_tree(s, x0 + h, y0, x0, y0, log2 - 1, depth + 1, 1,
                       max_depth, intra_split, ccb, ccr);
        transform_tree(s, x0, y0 + h, x0, y0, log2 - 1, depth + 1, 2,
                       max_depth, intra_split, ccb, ccr);
        transform_tree(s, x0 + h, y0 + h, x0, y0, log2 - 1, depth + 1, 3,
                       max_depth, intra_split, ccb, ccr);
    } else {
        if (s->cu_pred_mode == MODE_INTRA || depth != 0 || cbf_cb || cbf_cr) {
            cbf_l = decode_bin(s, CTX_CBF_LUMA + (depth == 0 ? 1 : 0));
        }
        transform_unit(s, x0, y0, xb, yb, log2, depth, blk, cbf_l, cbf_cb,
                       cbf_cr, pcbf_cb, pcbf_cr);
    }
}

static void pcm_sample(HevcdCtx *s, int x0, int y0, int log2)
{
    const HevcdPicParams *pp = s->pp;
    Cabac *c = &s->cc;
    int n = 1 << log2;

    c->pos = cabac_end_byte(c) * 8;
    for (int y = 0; y < n; y++) {
        for (int x = 0; x < n; x++) {
            *pel(s, 0, x0 + x, y0 + y) =
                read_bits(c, pp->pcm_bd_y) << (pp->bit_depth - pp->pcm_bd_y);
        }
    }
    for (int cc = 1; cc < 3; cc++) {
        for (int y = 0; y < n / 2; y++) {
            for (int x = 0; x < n / 2; x++) {
                *pel(s, cc, x0 / 2 + x, y0 / 2 + y) =
                    read_bits(c, pp->pcm_bd_c) <<
                    (pp->bit_depth_c - pp->pcm_bd_c);
            }
        }
    }
    cabac_start(c, (c->pos + 7) / 8);
}

static int parse_mvd_comp(HevcdCtx *s, bool gt0, bool gt1)
{
    int v = 0;

    if (!gt0) {
        return 0;
    }
    v = 1;
    if (gt1) {
        int k = 1, e = 0;

        /* abs_mvd_minus2: EG1 */
        while (k < 32 && decode_bypass(s)) {
            e += 1 << k;
            k++;
        }
        e += decode_bypass_bits(s, k);
        v = e + 2;
    }
    return decode_bypass(s) ? -v : v;
}

static void parse_mvd(HevcdCtx *s, int16_t mvd[2])
{
    bool g0x = decode_bin(s, CTX_MVD_GT0);
    bool g0y = decode_bin(s, CTX_MVD_GT0);
    bool g1x = g0x ? decode_bin(s, CTX_MVD_GT1) : false;
    bool g1y = g0y ? decode_bin(s, CTX_MVD_GT1) : false;

    mvd[0] = parse_mvd_comp(s, g0x, g1x);
    mvd[1] = parse_mvd_comp(s, g0y, g1y);
}

static int parse_ref_idx(HevcdCtx *s, int nref)
{
    int i = 0, cmax = nref - 1;

    while (i < cmax) {
        int b = i < 2 ? decode_bin(s, CTX_REF_IDX + i) : decode_bypass(s);

        if (!b) {
            break;
        }
        i++;
    }
    return i;
}

static int parse_merge_idx(HevcdCtx *s)
{
    int i = 0, cmax = s->sl->max_merge_cand - 1;

    if (cmax <= 0) {
        return 0;
    }
    if (!decode_bin(s, CTX_MERGE_IDX)) {
        return 0;
    }
    i = 1;
    while (i < cmax && decode_bypass(s)) {
        i++;
    }
    return i;
}

static void prediction_unit(HevcdCtx *s, int xcb, int ycb, int ncbs,
                            int xpb, int ypb, int w, int h, int part_idx,
                            bool skip)
{
    const HevcdSliceParams *sl = s->sl;
    MvField mvf;
    bool merge;

    memset(&mvf, 0, sizeof(mvf));
    merge = skip || decode_bin(s, CTX_MERGE_FLAG);
    if (merge) {
        int mi = parse_merge_idx(s);

        if (part_idx == 0 && s->cu_part_mode == PART_2Nx2N) {
            s->merge_flag_2Nx2N = true;
        }
        merge_mode(s, xcb, ycb, ncbs, xpb, ypb, w, h, part_idx, mi, &mvf);
    } else {
        int dir = 0;    /* 0 L0, 1 L1, 2 BI */
        int16_t mvd[2][2] = { { 0, 0 }, { 0, 0 } };
        int ref[2] = { -1, -1 }, mvp_flag[2] = { 0, 0 };

        if (sl->slice_type == HEVCD_SLICE_B) {
            if (w + h != 12) {
                int depth = s->ct_depth[idx4(s, xcb, ycb)];

                if (decode_bin(s, CTX_INTER_DIR + depth)) {
                    dir = 2;
                } else {
                    dir = decode_bin(s, CTX_INTER_DIR + 4);
                }
            } else {
                dir = decode_bin(s, CTX_INTER_DIR + 4);
            }
        }
        for (int l = 0; l < 2; l++) {
            if (dir == !l) {
                continue;   /* dir 1 skips L0, dir 0 skips L1 */
            }
            ref[l] = sl->nb_refs[l] > 1 ? parse_ref_idx(s, sl->nb_refs[l]) : 0;
            if (l == 1 && sl->mvd_l1_zero && dir == 2) {
                mvd[1][0] = mvd[1][1] = 0;
            } else {
                parse_mvd(s, mvd[l]);
            }
            mvp_flag[l] = decode_bin(s, CTX_MVP_FLAG);
        }
        for (int l = 0; l < 2; l++) {
            int16_t mvp[2];

            if (ref[l] < 0) {
                mvf.ref_idx[l] = -1;
                continue;
            }
            amvp(s, xcb, ycb, ncbs, xpb, ypb, w, h, part_idx, l, ref[l],
                 mvp_flag[l], mvp);
            mvf.pred |= 1 << l;
            mvf.ref_idx[l] = ref[l];
            mvf.mv[l][0] = (int16_t)(uint16_t)(mvp[0] + mvd[l][0]);
            mvf.mv[l][1] = (int16_t)(uint16_t)(mvp[1] + mvd[l][1]);
        }
    }
    for (int l = 0; l < 2; l++) {
        if (mvf.pred & (1 << l)) {
            if (mvf.ref_idx[l] >= sl->nb_refs[l]) {
                mvf.ref_idx[l] = 0;
            }
            mvf.dpb[l] = sl->refs[l][mvf.ref_idx[l]].dpb;
        }
    }
    for (int y = ypb >> 2; y < (ypb + h) >> 2; y++) {
        for (int x = xpb >> 2; x < (xpb + w) >> 2; x++) {
            s->mvf[y * s->w4 + x] = mvf;
        }
    }
    set_block(s->pred_mode, s, xpb, ypb, w, h, MODE_INTER);
    mark_edges(s, xpb, ypb, w, h, EDGE_PU);
    predict_inter(s, xpb, ypb, w, h, &mvf);
}

static int intra_cand(HevcdCtx *s, int xpb, int ypb, int xn, int yn, bool above)
{
    int i;

    if (!avail_zs(s, xpb, ypb, xn, yn)) {
        return 1;
    }
    i = idx4(s, xn, yn);
    if (s->pred_mode[i] != MODE_INTRA || (s->bflags[i] & BF_PCM)) {
        return 1;
    }
    if (above && yn < ((ypb >> s->pp->log2_ctb) << s->pp->log2_ctb)) {
        return 1;
    }
    return s->intra_mode[i];
}

static void coding_unit(HevcdCtx *s, int x0, int y0, int log2)
{
    const HevcdPicParams *pp = s->pp;
    const HevcdSliceParams *sl = s->sl;
    int n = 1 << log2, i0 = idx4(s, x0, y0);
    bool skip = false;

    s->cu_x = x0;
    s->cu_y = y0;
    s->cu_log2 = log2;
    s->cu_bypass = false;
    s->cu_pcm = false;
    s->cu_part_mode = PART_2Nx2N;
    s->merge_flag_2Nx2N = false;

    if (pp->transquant_bypass) {
        s->cu_bypass = decode_bin(s, CTX_TQ_BYPASS);
    }
    set_block(s->bflags, s, x0, y0, n, n, s->cu_bypass ? BF_BYPASS : 0);
    if (sl->slice_type != HEVCD_SLICE_I) {
        int ctx = 0;

        if (avail_zs(s, x0, y0, x0 - 1, y0) &&
            (s->bflags[idx4(s, x0 - 1, y0)] & BF_SKIP)) {
            ctx++;
        }
        if (avail_zs(s, x0, y0, x0, y0 - 1) &&
            (s->bflags[idx4(s, x0, y0 - 1)] & BF_SKIP)) {
            ctx++;
        }
        skip = decode_bin(s, CTX_SKIP + ctx);
    }
    if (skip) {
        or_block(s->bflags, s, x0, y0, n, n, BF_SKIP);
    }
    s->cu_pred_mode = MODE_INTER;
    if (skip) {
        prediction_unit(s, x0, y0, n, x0, y0, n, n, 0, true);
        mark_edges(s, x0, y0, n, n, EDGE_TU);
    } else {
        int pm = PART_2Nx2N;

        if (sl->slice_type == HEVCD_SLICE_I || decode_bin(s, CTX_PRED_MODE)) {
            s->cu_pred_mode = MODE_INTRA;
        }
        if (s->cu_pred_mode != MODE_INTRA || log2 == pp->log2_min_cb) {
            if (decode_bin(s, CTX_PART_MODE)) {
                pm = PART_2Nx2N;
            } else if (s->cu_pred_mode == MODE_INTRA) {
                pm = PART_NxN;
            } else if (log2 == pp->log2_min_cb) {
                if (decode_bin(s, CTX_PART_MODE + 1)) {
                    pm = PART_2NxN;
                } else if (log2 == 3) {
                    pm = PART_Nx2N;
                } else {
                    pm = decode_bin(s, CTX_PART_MODE + 2) ? PART_Nx2N :
                                                           PART_NxN;
                }
            } else if (!pp->amp) {
                pm = decode_bin(s, CTX_PART_MODE + 1) ? PART_2NxN : PART_Nx2N;
            } else if (decode_bin(s, CTX_PART_MODE + 1)) {
                if (decode_bin(s, CTX_PART_MODE + 3)) {
                    pm = PART_2NxN;
                } else {
                    pm = decode_bypass(s) ? PART_2NxnD : PART_2NxnU;
                }
            } else {
                if (decode_bin(s, CTX_PART_MODE + 3)) {
                    pm = PART_Nx2N;
                } else {
                    pm = decode_bypass(s) ? PART_nRx2N : PART_nLx2N;
                }
            }
        }
        s->cu_part_mode = pm;

        if (s->cu_pred_mode == MODE_INTRA) {
            int nparts = pm == PART_NxN ? 4 : 1;
            int pb = pm == PART_NxN ? n / 2 : n;
            bool prev[4];

            set_block(s->pred_mode, s, x0, y0, n, n, MODE_INTRA);
            for (int y = y0 >> 2; y < (y0 + n) >> 2 && y < s->h4; y++) {
                for (int x = x0 >> 2; x < (x0 + n) >> 2 && x < s->w4; x++) {
                    memset(&s->mvf[y * s->w4 + x], 0, sizeof(MvField));
                }
            }
            if (pm == PART_2Nx2N && pp->pcm && log2 >= pp->log2_min_pcm &&
                log2 <= pp->log2_max_pcm) {
                s->cu_pcm = decode_terminate(s);
            }
            if (s->cu_pcm) {
                or_block(s->bflags, s, x0, y0, n, n, BF_PCM);
                set_block(s->intra_mode, s, x0, y0, n, n, 1);
                pcm_sample(s, x0, y0, log2);
            } else {
                for (int p = 0; p < nparts; p++) {
                    prev[p] = decode_bin(s, CTX_PREV_INTRA);
                }
                for (int p = 0; p < nparts; p++) {
                    int xp = x0 + (p & 1) * pb, yp = y0 + (p >> 1) * pb;
                    int a = intra_cand(s, xp, yp, xp - 1, yp, false);
                    int b = intra_cand(s, xp, yp, xp, yp - 1, true);
                    int cand[3], mode;

                    if (a == b) {
                        if (a < 2) {
                            cand[0] = 0;
                            cand[1] = 1;
                            cand[2] = 26;
                        } else {
                            cand[0] = a;
                            cand[1] = 2 + ((a + 29) % 32);
                            cand[2] = 2 + ((a - 2 + 1) % 32);
                        }
                    } else {
                        cand[0] = a;
                        cand[1] = b;
                        cand[2] = (a != 0 && b != 0) ? 0 :
                                  (a != 1 && b != 1) ? 1 : 26;
                    }
                    if (prev[p]) {
                        int mpm = 0;

                        if (decode_bypass(s)) {
                            mpm = 1 + decode_bypass(s);
                        }
                        mode = cand[mpm];
                    } else {
                        int t;

                        mode = decode_bypass_bits(s, 5);
                        if (cand[0] > cand[1]) {
                            t = cand[0]; cand[0] = cand[1]; cand[1] = t;
                        }
                        if (cand[0] > cand[2]) {
                            t = cand[0]; cand[0] = cand[2]; cand[2] = t;
                        }
                        if (cand[1] > cand[2]) {
                            t = cand[1]; cand[1] = cand[2]; cand[2] = t;
                        }
                        for (int k = 0; k < 3; k++) {
                            if (mode >= cand[k]) {
                                mode++;
                            }
                        }
                    }
                    set_block(s->intra_mode, s, xp, yp, pb, pb, mode);
                }
                {
                    int cm = 4, lm = s->intra_mode[i0];

                    if (decode_bin(s, CTX_CHROMA_MODE)) {
                        cm = decode_bypass_bits(s, 2);
                    }
                    if (cm == 4) {
                        s->intra_chroma_mode = lm;
                    } else {
                        static const uint8_t m[4] = { 0, 26, 10, 1 };

                        s->intra_chroma_mode = m[cm] == lm ? 34 : m[cm];
                    }
                }
            }
        } else {
            int h2 = n / 2, q = n / 4;

            switch (pm) {
            case PART_2Nx2N:
                prediction_unit(s, x0, y0, n, x0, y0, n, n, 0, false);
                break;
            case PART_2NxN:
                prediction_unit(s, x0, y0, n, x0, y0, n, h2, 0, false);
                prediction_unit(s, x0, y0, n, x0, y0 + h2, n, h2, 1, false);
                break;
            case PART_Nx2N:
                prediction_unit(s, x0, y0, n, x0, y0, h2, n, 0, false);
                prediction_unit(s, x0, y0, n, x0 + h2, y0, h2, n, 1, false);
                break;
            case PART_2NxnU:
                prediction_unit(s, x0, y0, n, x0, y0, n, q, 0, false);
                prediction_unit(s, x0, y0, n, x0, y0 + q, n, n - q, 1, false);
                break;
            case PART_2NxnD:
                prediction_unit(s, x0, y0, n, x0, y0, n, n - q, 0, false);
                prediction_unit(s, x0, y0, n, x0, y0 + n - q, n, q, 1, false);
                break;
            case PART_nLx2N:
                prediction_unit(s, x0, y0, n, x0, y0, q, n, 0, false);
                prediction_unit(s, x0, y0, n, x0 + q, y0, n - q, n, 1, false);
                break;
            case PART_nRx2N:
                prediction_unit(s, x0, y0, n, x0, y0, n - q, n, 0, false);
                prediction_unit(s, x0, y0, n, x0 + n - q, y0, q, n, 1, false);
                break;
            default: /* NxN */
                prediction_unit(s, x0, y0, n, x0, y0, h2, h2, 0, false);
                prediction_unit(s, x0, y0, n, x0 + h2, y0, h2, h2, 1, false);
                prediction_unit(s, x0, y0, n, x0, y0 + h2, h2, h2, 2, false);
                prediction_unit(s, x0, y0, n, x0 + h2, y0 + h2, h2, h2, 3,
                                false);
                break;
            }
        }

        if (!s->cu_pcm) {
            bool rqt_root_cbf = true;

            if (s->cu_pred_mode != MODE_INTRA &&
                !(pm == PART_2Nx2N && s->merge_flag_2Nx2N)) {
                rqt_root_cbf = decode_bin(s, CTX_RQT_ROOT_CBF);
            }
            if (rqt_root_cbf) {
                bool intra_split = s->cu_pred_mode == MODE_INTRA &&
                                   pm == PART_NxN;
                int max_depth = s->cu_pred_mode == MODE_INTRA ?
                                pp->max_th_depth_intra + intra_split :
                                pp->max_th_depth_inter;

                transform_tree(s, x0, y0, x0, y0, log2, 0, 0, max_depth,
                               intra_split, false, false);
            } else {
                mark_edges(s, x0, y0, n, n, EDGE_TU);
            }
        } else {
            mark_edges(s, x0, y0, n, n, EDGE_TU);
        }
    }
    TRACE("CU %d %d %d pm %d pred %d modes %d %d %d %d c %d\n", x0, y0, log2,
          s->cu_part_mode, s->cu_pred_mode == MODE_INTRA,
          s->intra_mode[idx4(s, x0, y0)],
          s->intra_mode[idx4(s, x0 + n / 2, y0)],
          s->intra_mode[idx4(s, x0, y0 + n / 2)],
          s->intra_mode[idx4(s, x0 + n / 2, y0 + n / 2)],
          s->intra_chroma_mode);

    if (pp->cu_qp_delta && !s->is_cu_qp_delta_coded) {
        update_qpy(s);
    }
    set_block((uint8_t *)s->qp_y, s, x0, y0, n, n, (uint8_t)s->cur_qpy);
    s->qp_prev = s->cur_qpy;
}

static void coding_quadtree(HevcdCtx *s, int x0, int y0, int log2, int depth)
{
    const HevcdPicParams *pp = s->pp;
    int n = 1 << log2;
    bool split;

    if (s->error) {
        return;
    }
    if (x0 + n <= s->w && y0 + n <= s->h && log2 > pp->log2_min_cb) {
        int ctx = 0;

        if (avail_zs(s, x0, y0, x0 - 1, y0) &&
            s->ct_depth[idx4(s, x0 - 1, y0)] > depth) {
            ctx++;
        }
        if (avail_zs(s, x0, y0, x0, y0 - 1) &&
            s->ct_depth[idx4(s, x0, y0 - 1)] > depth) {
            ctx++;
        }
        split = decode_bin(s, CTX_SPLIT_CU + ctx);
    } else {
        split = log2 > pp->log2_min_cb;
    }
    if (pp->cu_qp_delta && log2 >= pp->log2_min_cu_qp_delta) {
        start_qg(s, x0, y0);
    } else if (!pp->cu_qp_delta && log2 == pp->log2_ctb) {
        start_qg(s, x0, y0);
    }
    if (split) {
        int h = n / 2;

        coding_quadtree(s, x0, y0, log2 - 1, depth + 1);
        if (x0 + h < s->w) {
            coding_quadtree(s, x0 + h, y0, log2 - 1, depth + 1);
        }
        if (y0 + h < s->h) {
            coding_quadtree(s, x0, y0 + h, log2 - 1, depth + 1);
        }
        if (x0 + h < s->w && y0 + h < s->h) {
            coding_quadtree(s, x0 + h, y0 + h, log2 - 1, depth + 1);
        }
    } else {
        set_block(s->ct_depth, s, x0, y0, n, n, depth);
        coding_unit(s, x0, y0, log2);
    }
}

/* ------------------------------------------------------------------ */
/* sao() syntax (7.3.8.3) */

static void parse_sao(HevcdCtx *s, int rx, int ry)
{
    const HevcdSliceParams *sl = s->sl;
    int rs = s->ctb_addr_rs, ts = s->ctb_addr_ts;
    SaoParams *p = &s->sao[rs];
    bool merge_left = false, merge_up = false;

    memset(p, 0, sizeof(*p));
    if (rx > 0) {
        bool in_slice = rs > sl->slice_addr_rs;
        bool in_tile = s->tile_id[ts] == s->tile_id[s->rs_to_ts[rs - 1]];

        if (in_slice && in_tile) {
            merge_left = decode_bin(s, CTX_SAO_MERGE);
        }
    }
    if (ry > 0 && !merge_left) {
        bool in_slice = rs - s->ctb_w >= sl->slice_addr_rs;
        bool in_tile = s->tile_id[ts] ==
                       s->tile_id[s->rs_to_ts[rs - s->ctb_w]];

        if (in_slice && in_tile) {
            merge_up = decode_bin(s, CTX_SAO_MERGE);
        }
    }
    if (merge_left) {
        *p = s->sao[rs - 1];
        return;
    }
    if (merge_up) {
        *p = s->sao[rs - s->ctb_w];
        return;
    }
    for (int c = 0; c < 3; c++) {
        int bd = c ? s->pp->bit_depth_c : s->pp->bit_depth;
        int shift = MIN(bd, 10) - 5, cmax = (1 << shift) - 1;
        int abs_v[4];

        if (!(c == 0 ? sl->sao_luma : sl->sao_chroma)) {
            continue;
        }
        if (c == 2) {
            p->type[2] = p->type[1];
            p->eo_class[2] = p->eo_class[1];
        } else if (decode_bin(s, CTX_SAO_TYPE)) {
            p->type[c] = 1 + decode_bypass(s);
        }
        if (!p->type[c]) {
            continue;
        }
        for (int i = 0; i < 4; i++) {
            int v = 0;

            while (v < cmax && decode_bypass(s)) {
                v++;
            }
            abs_v[i] = v;
        }
        if (p->type[c] == 1) {
            for (int i = 0; i < 4; i++) {
                if (abs_v[i] && decode_bypass(s)) {
                    abs_v[i] = -abs_v[i];
                }
            }
            p->band_pos[c] = decode_bypass_bits(s, 5);
        } else {
            abs_v[2] = -abs_v[2];
            abs_v[3] = -abs_v[3];
            if (c == 0) {
                p->eo_class[0] = decode_bypass_bits(s, 2);
            } else if (c == 1) {
                p->eo_class[1] = decode_bypass_bits(s, 2);
            }
        }
        p->offset[c][0] = 0;
        for (int i = 0; i < 4; i++) {
            p->offset[c][i + 1] = abs_v[i] * (1 << (bd - MIN(bd, 10)));
        }
    }
}

/* ------------------------------------------------------------------ */
/* Slice segment decoding (7.3.8.1, 9.3.1) */

static void init_contexts(HevcdCtx *s, int x_ctb, int y_ctb, bool first_in_tile,
                          bool row_start, bool dep_start)
{
    int cs = s->ctb_size;

    if (first_in_tile) {
        memcpy(s->ctx, s->ctx_init, HEVCD_NUM_CTX);
    } else if (s->pp->wpp && row_start) {
        int x0 = x_ctb * cs, y0 = y_ctb * cs;

        if (avail_zs(s, x0, y0, x0 + cs, y0 - cs)) {
            memcpy(s->ctx, s->ctx_wpp, HEVCD_NUM_CTX);
        } else {
            memcpy(s->ctx, s->ctx_init, HEVCD_NUM_CTX);
        }
    } else if (dep_start) {
        memcpy(s->ctx, s->ctx_ds, HEVCD_NUM_CTX);
    } else {
        memcpy(s->ctx, s->ctx_init, HEVCD_NUM_CTX);
    }
}

static int tile_col_start(HevcdCtx *s, int x)
{
    const HevcdPicParams *pp = s->pp;

    for (int i = pp->num_tile_cols - 1; i >= 0; i--) {
        if (x >= pp->col_bd[i]) {
            return pp->col_bd[i];
        }
    }
    return 0;
}

static bool first_ctb_in_tile(HevcdCtx *s, int ts)
{
    return ts == 0 || s->tile_id[ts] != s->tile_id[ts - 1];
}

/* Reject what the syntax cannot express, so the parser can rely on it */
static bool pic_params_ok(const HevcdPicParams *pp)
{
    int mcb = 1 << pp->log2_min_cb;

    if (pp->width > HEVCD_MAX_SIZE || pp->height > HEVCD_MAX_SIZE ||
        pp->width % mcb || pp->height % mcb ||
        pp->chroma_format_idc != 1 ||
        pp->log2_min_tb >= pp->log2_min_cb ||
        pp->log2_max_tb > pp->log2_ctb ||
        pp->max_th_depth_inter < 0 || pp->max_th_depth_intra < 0 ||
        pp->max_th_depth_inter > pp->log2_ctb - pp->log2_min_tb ||
        pp->max_th_depth_intra > pp->log2_ctb - pp->log2_min_tb ||
        pp->log2_par_mrg_level > pp->log2_ctb) {
        return false;
    }
    if (pp->pcm &&
        (pp->pcm_bd_y < 1 || pp->pcm_bd_y > pp->bit_depth ||
         pp->pcm_bd_c < 1 || pp->pcm_bd_c > pp->bit_depth_c ||
         pp->log2_min_pcm < 3 || pp->log2_max_pcm > MIN(pp->log2_ctb, 5) ||
         pp->log2_min_pcm > pp->log2_max_pcm)) {
        return false;
    }
    if (pp->cu_qp_delta &&
        (pp->log2_min_cu_qp_delta < pp->log2_min_cb ||
         pp->log2_min_cu_qp_delta > pp->log2_ctb)) {
        return false;
    }
    if (pp->col_bd[0] != 0 || pp->row_bd[0] != 0) {
        return false;
    }
    for (int i = 0; i < pp->num_tile_cols; i++) {
        if (pp->col_bd[i + 1] <= pp->col_bd[i]) {
            return false;
        }
    }
    for (int i = 0; i < pp->num_tile_rows; i++) {
        if (pp->row_bd[i + 1] <= pp->row_bd[i]) {
            return false;
        }
    }
    return true;
}

static bool slice_params_ok(HevcdCtx *s, const HevcdSliceParams *sl)
{
    if (sl->slice_type < HEVCD_SLICE_B || sl->slice_type > HEVCD_SLICE_I ||
        (sl->has_qp && (sl->slice_qp_y < -s->qp_bd_y ||
                        sl->slice_qp_y > 51))) {
        return false;
    }
    if (sl->slice_type != HEVCD_SLICE_I &&
        (sl->max_merge_cand < 1 || sl->max_merge_cand > 5 ||
         sl->nb_refs[0] < 1 || sl->nb_refs[0] > HEVCD_MAX_REFS)) {
        return false;
    }
    if (sl->slice_type == HEVCD_SLICE_B &&
        (sl->nb_refs[1] < 1 || sl->nb_refs[1] > HEVCD_MAX_REFS)) {
        return false;
    }
    for (int l = 0; l < 2; l++) {
        for (int i = 0; i < HEVCD_MAX_REFS; i++) {
            const HevcdRef *r = &sl->refs[l][i];

            if (r->weighted && (r->luma_log2_wd > 7 || r->chroma_log2_wd > 7)) {
                return false;
            }
        }
    }
    return true;
}

static bool decode_segment(HevcdCtx *s, int idx)
{
    const HevcdSliceParams *sl = &s->sl_all[idx];
    int ts, rs;
    bool first = true;

    s->sl = sl;
    s->sl_idx = idx;
    s->error = false;
    if (!slice_params_ok(s, sl)) {
        return false;
    }
    if (sl->has_init) {
        for (int i = 0; i < HEVCD_NUM_CTX; i++) {
            /* pStateIdx 63 is reserved for the terminate bin */
            s->ctx_init[i] = MIN(sl->init[i], 125);
        }
    }
    if (sl->has_qp) {
        s->slice_qp_y = sl->slice_qp_y;
    }
    if (sl->ctb_addr_rs < 0 || sl->ctb_addr_rs >= s->nctb) {
        return false;
    }
    s->cc.buf = sl->data;
    s->cc.size = sl->size;
    s->cc.overrun = false;
    cabac_start(&s->cc, 0);

    rs = sl->ctb_addr_rs;
    ts = s->rs_to_ts[rs];
    for (;;) {
        int xc = rs % s->ctb_w, yc = rs / s->ctb_w;
        bool new_tile = first_ctb_in_tile(s, ts);
        bool row_start = xc == tile_col_start(s, xc);
        int end;

        s->ctb_addr_rs = rs;
        s->ctb_addr_ts = ts;
        s->ctb_slice_addr[rs] = sl->slice_addr_rs;
        s->ctb_seg[rs] = idx;

        if (first) {
            init_contexts(s, xc, yc, new_tile, row_start, sl->dependent);
            if (!sl->dependent || new_tile || (s->pp->wpp && row_start)) {
                s->first_qg = true;
            }
            first = false;
        }

        if (sl->sao_luma || sl->sao_chroma) {
            parse_sao(s, xc, yc);
        } else {
            memset(&s->sao[rs], 0, sizeof(SaoParams));
        }
#ifdef HEVCD_STANDALONE
        if (hevcd_trace) {
            SaoParams *p = &s->sao[rs];

            TRACE("SAO %d %d", xc, yc);
            for (int c = 0; c < 3; c++) {
                TRACE(" | %d %d %d %d %d %d %d", p->type[c],
                      p->type[c] == 1 ? p->band_pos[c] : p->eo_class[c],
                      p->offset[c][1], p->offset[c][2], p->offset[c][3],
                      p->offset[c][4], 0);
            }
            TRACE("\n");
        }
#endif
        coding_quadtree(s, xc << s->pp->log2_ctb, yc << s->pp->log2_ctb,
                        s->pp->log2_ctb, 0);
        if (s->error || s->cc.pos > s->cc.size * 8 + 32) {
            return false;
        }
        end = decode_terminate(s);
        if (s->pp->wpp && xc - tile_col_start(s, xc) == 1) {
            memcpy(s->ctx_wpp, s->ctx, HEVCD_NUM_CTX);
        }
        ts++;
        if (end || ts >= s->nctb) {
            break;
        }
        rs = s->ts_to_rs[ts];
        xc = rs % s->ctb_w;
        yc = rs / s->ctb_w;
        new_tile = first_ctb_in_tile(s, ts);
        row_start = xc == tile_col_start(s, xc);
        if (new_tile || (s->pp->wpp && row_start)) {
            decode_terminate(s);        /* end_of_subset_one_bit */
            cabac_start(&s->cc, cabac_end_byte(&s->cc));
            s->ctb_slice_addr[rs] = sl->slice_addr_rs;
            init_contexts(s, xc, yc, new_tile, row_start, false);
            s->first_qg = true;
            TRACE("REINIT %d %02x %02x\n", (int)(s->cc.pos / 8 - 2),
                  sl->data[s->cc.pos / 8 - 2], sl->data[s->cc.pos / 8 - 1]);
            TRACE("STATES SAO %d %d\n", s->ctx[0], s->ctx[1]);
        }
    }
    memcpy(s->ctx_ds, s->ctx, HEVCD_NUM_CTX);
    return true;
}

/* ------------------------------------------------------------------ */
/* Deblocking (8.7.2) */

static bool no_filter(HevcdCtx *s, int x, int y)
{
    uint8_t f = s->bflags[idx4(s, x, y)];

    return (f & BF_BYPASS) ||
           ((f & BF_PCM) && s->pp->pcm_loop_filter_disabled);
}

static int mv_differs(const int16_t a[2], const int16_t b[2])
{
    return abs(a[0] - b[0]) >= 4 || abs(a[1] - b[1]) >= 4;
}

static int motion_bs(const MvField *p, const MvField *q)
{
    int np = (p->pred & 1) + (p->pred >> 1);
    int nq = (q->pred & 1) + (q->pred >> 1);

    if (np != nq) {
        return 1;
    }
    if (np == 1) {
        int lp = p->pred == 2, lq = q->pred == 2;

        if (p->dpb[lp] != q->dpb[lq]) {
            return 1;
        }
        return mv_differs(p->mv[lp], q->mv[lq]);
    }
    /* two motion vectors each */
    {
        int a = p->dpb[0], b = p->dpb[1], c = q->dpb[0], d = q->dpb[1];

        if (!((a == c && b == d) || (a == d && b == c))) {
            return 1;
        }
        if (a != b) {
            if (a == c) {
                return mv_differs(p->mv[0], q->mv[0]) ||
                       mv_differs(p->mv[1], q->mv[1]);
            }
            return mv_differs(p->mv[0], q->mv[1]) ||
                   mv_differs(p->mv[1], q->mv[0]);
        }
        return (mv_differs(p->mv[0], q->mv[0]) ||
                mv_differs(p->mv[1], q->mv[1])) &&
               (mv_differs(p->mv[0], q->mv[1]) ||
                mv_differs(p->mv[1], q->mv[0]));
    }
}

static void compute_bs(HevcdCtx *s)
{
    for (int dir = 0; dir < 2; dir++) {
        uint8_t *arr = dir ? s->bs_h : s->bs_v;

        for (int y4 = 0; y4 < s->h4; y4++) {
            for (int x4 = 0; x4 < s->w4; x4++) {
                int i = y4 * s->w4 + x4, x = x4 * 4, y = y4 * 4;
                int xp = dir ? x : x - 1, yp = dir ? y - 1 : y;
                uint8_t f = arr[i];
                int cq, cp, bs;
                const HevcdSliceParams *sq;

                arr[i] = 0;
                if (!f || (dir ? (y & 7) || y == 0 : (x & 7) || x == 0)) {
                    continue;
                }
                cq = ctb_rs_of(s, x, y);
                cp = ctb_rs_of(s, xp, yp);
                if (s->ctb_seg[cq] < 0 || s->ctb_seg[cp] < 0) {
                    continue;
                }
                sq = &s->sl_all[s->ctb_seg[cq]];
                if (sq->dbf_disabled) {
                    continue;
                }
                if (s->ctb_slice_addr[cq] != s->ctb_slice_addr[cp] &&
                    !sq->lf_across_slices) {
                    continue;
                }
                if (s->tile_id[s->rs_to_ts[cq]] !=
                    s->tile_id[s->rs_to_ts[cp]] && !sq->lf_across_tiles) {
                    continue;
                }
                if (s->pred_mode[idx4(s, xp, yp)] == MODE_INTRA ||
                    s->pred_mode[i] == MODE_INTRA) {
                    bs = 2;
                } else if ((f & EDGE_TU) &&
                           ((s->bflags[i] | s->bflags[idx4(s, xp, yp)]) &
                            BF_CODED)) {
                    bs = 1;
                } else {
                    bs = motion_bs(&s->mvf[idx4(s, xp, yp)], &s->mvf[i]);
                }
                arr[i] = bs;
            }
        }
    }
}

/* Filter one 4-sample luma edge segment; xs steps across the edge */
static void filter_luma(uint16_t *pix, int xs, int ys, int beta, int tc,
                        bool np, bool nq, int maxv)
{
#define P(i, k) pix[(k) * ys - ((i) + 1) * xs]
#define Q(i, k) pix[(k) * ys + (i) * xs]
    int dp0 = abs(P(2, 0) - 2 * P(1, 0) + P(0, 0));
    int dp3 = abs(P(2, 3) - 2 * P(1, 3) + P(0, 3));
    int dq0 = abs(Q(2, 0) - 2 * Q(1, 0) + Q(0, 0));
    int dq3 = abs(Q(2, 3) - 2 * Q(1, 3) + Q(0, 3));
    int d = dp0 + dq0 + dp3 + dq3;
    bool strong, dep, deq;

    if (d >= beta) {
        return;
    }
#define DSAM(k, dpq) \
    (2 * (dpq) < (beta >> 2) && \
     abs(P(3, k) - P(0, k)) + abs(Q(0, k) - Q(3, k)) < (beta >> 3) && \
     abs(P(0, k) - Q(0, k)) < ((5 * tc + 1) >> 1))
    strong = DSAM(0, dp0 + dq0) && DSAM(3, dp3 + dq3);
#undef DSAM
    dep = dp0 + dp3 < ((beta + (beta >> 1)) >> 3);
    deq = dq0 + dq3 < ((beta + (beta >> 1)) >> 3);

    for (int k = 0; k < 4; k++) {
        int p0 = P(0, k), p1 = P(1, k), p2 = P(2, k), p3 = P(3, k);
        int q0 = Q(0, k), q1 = Q(1, k), q2 = Q(2, k), q3 = Q(3, k);

        if (strong) {
            if (!np) {
                P(0, k) = clip3(p0 - 2 * tc, p0 + 2 * tc,
                          (p2 + 2 * p1 + 2 * p0 + 2 * q0 + q1 + 4) >> 3);
                P(1, k) = clip3(p1 - 2 * tc, p1 + 2 * tc,
                          (p2 + p1 + p0 + q0 + 2) >> 2);
                P(2, k) = clip3(p2 - 2 * tc, p2 + 2 * tc,
                          (2 * p3 + 3 * p2 + p1 + p0 + q0 + 4) >> 3);
            }
            if (!nq) {
                Q(0, k) = clip3(q0 - 2 * tc, q0 + 2 * tc,
                          (p1 + 2 * p0 + 2 * q0 + 2 * q1 + q2 + 4) >> 3);
                Q(1, k) = clip3(q1 - 2 * tc, q1 + 2 * tc,
                          (p0 + q0 + q1 + q2 + 2) >> 2);
                Q(2, k) = clip3(q2 - 2 * tc, q2 + 2 * tc,
                          (p0 + q0 + q1 + 3 * q2 + 2 * q3 + 4) >> 3);
            }
        } else {
            int delta = (9 * (q0 - p0) - 3 * (q1 - p1) + 8) >> 4;

            if (abs(delta) >= tc * 10) {
                continue;
            }
            delta = clip3(-tc, tc, delta);
            if (!np) {
                P(0, k) = clip3(0, maxv, p0 + delta);
                if (dep) {
                    int dpv = clip3(-(tc >> 1), tc >> 1,
                                    (((p2 + p0 + 1) >> 1) - p1 + delta) >> 1);

                    P(1, k) = clip3(0, maxv, p1 + dpv);
                }
            }
            if (!nq) {
                Q(0, k) = clip3(0, maxv, q0 - delta);
                if (deq) {
                    int dqv = clip3(-(tc >> 1), tc >> 1,
                                    (((q2 + q0 + 1) >> 1) - q1 - delta) >> 1);

                    Q(1, k) = clip3(0, maxv, q1 + dqv);
                }
            }
        }
    }
}

static void filter_chroma(uint16_t *pix, int xs, int ys, int tc, bool np,
                          bool nq, int maxv)
{
    for (int k = 0; k < 4; k++) {
        int p0 = P(0, k), p1 = P(1, k), q0 = Q(0, k), q1 = Q(1, k);
        int delta = clip3(-tc, tc, ((((q0 - p0) * 4) + p1 - q1 + 4) >> 3));

        if (!np) {
            P(0, k) = clip3(0, maxv, p0 + delta);
        }
        if (!nq) {
            Q(0, k) = clip3(0, maxv, q0 - delta);
        }
    }
#undef P
#undef Q
}

static int chroma_qp_map(int qpi)
{
    if (qpi < 30) {
        return qpi;
    }
    if (qpi > 43) {
        return qpi - 6;
    }
    return qpc_table[qpi - 30];
}

static void deblock(HevcdCtx *s)
{
    const HevcdPicParams *pp = s->pp;
    int maxy = (1 << pp->bit_depth) - 1, maxc = (1 << pp->bit_depth_c) - 1;

    compute_bs(s);
    for (int dir = 0; dir < 2; dir++) {
        const uint8_t *arr = dir ? s->bs_h : s->bs_v;

        /* luma */
        for (int y4 = 0; y4 < s->h4; y4++) {
            for (int x4 = 0; x4 < s->w4; x4++) {
                int bs = arr[y4 * s->w4 + x4], x = x4 * 4, y = y4 * 4;
                int xp = dir ? x : x - 1, yp = dir ? y - 1 : y;
                const HevcdSliceParams *sq;
                int qpl, q, beta, tc;

                if (!bs) {
                    continue;
                }
                sq = &s->sl_all[s->ctb_seg[ctb_rs_of(s, x, y)]];
                qpl = (s->qp_y[idx4(s, x, y)] + s->qp_y[idx4(s, xp, yp)] + 1)
                      >> 1;
                q = clip3(0, 51, qpl + 2 * sq->beta_offset_div2);
                beta = beta_table[q] * (1 << (pp->bit_depth - 8));
                q = clip3(0, 53, qpl + 2 * (bs - 1) + 2 * sq->tc_offset_div2);
                tc = tc_table[q] * (1 << (pp->bit_depth - 8));
                filter_luma(pel(s, 0, x, y), dir ? s->out->stride[0] : 1,
                            dir ? 1 : s->out->stride[0], beta, tc,
                            no_filter(s, xp, yp), no_filter(s, x, y), maxy);
            }
        }
        /* chroma: edges on the 8x8 chroma grid, 4 chroma lines at a time */
        for (int y = 0; y < s->h; y += dir ? 16 : 8) {
            for (int x = 0; x < s->w; x += dir ? 8 : 16) {
                int bs = arr[idx4(s, x, y)];
                int xp = dir ? x : x - 1, yp = dir ? y - 1 : y;
                const HevcdSliceParams *sq;
                int qpl;

                if (bs != 2) {
                    continue;
                }
                sq = &s->sl_all[s->ctb_seg[ctb_rs_of(s, x, y)]];
                qpl = (s->qp_y[idx4(s, x, y)] + s->qp_y[idx4(s, xp, yp)] + 1)
                      >> 1;
                for (int c = 1; c < 3; c++) {
                    int off = c == 1 ? pp->pps_cb_qp_offset :
                                       pp->pps_cr_qp_offset;
                    int qpc = chroma_qp_map(qpl + off);
                    int q = clip3(0, 53, qpc + 2 + 2 * sq->tc_offset_div2);
                    int tc = tc_table[q] * (1 << (pp->bit_depth_c - 8));
                    int lines = MIN(4, ((dir ? s->w - x : s->h - y) + 1) >> 1);

                    if (lines < 4) {
                        /* picture sizes are multiples of 8: never here */
                        continue;
                    }
                    filter_chroma(pel(s, c, x >> 1, y >> 1),
                                  dir ? s->out->stride[c] : 1,
                                  dir ? 1 : s->out->stride[c], tc,
                                  no_filter(s, xp, yp), no_filter(s, x, y),
                                  maxc);
                }
            }
        }
    }
}

/* ------------------------------------------------------------------ */
/* Sample adaptive offset (8.7.3) */

static bool sao_skip_nb(HevcdCtx *s, int xl, int yl, int xnl, int ynl)
{
    int cc = ctb_rs_of(s, xl, yl), cn = ctb_rs_of(s, xnl, ynl);

    if (cc == cn) {
        return false;
    }
    if (s->ctb_seg[cn] < 0) {
        return true;
    }
    if (s->ctb_slice_addr[cc] != s->ctb_slice_addr[cn]) {
        int zc = zs_of(s, xl, yl), zn = zs_of(s, xnl, ynl);
        const HevcdSliceParams *slc = &s->sl_all[s->ctb_seg[cc]];
        const HevcdSliceParams *sln = &s->sl_all[s->ctb_seg[cn]];

        if ((zn < zc && !slc->lf_across_slices) ||
            (zc < zn && !sln->lf_across_slices)) {
            return true;
        }
    }
    if (s->tile_id[s->rs_to_ts[cc]] != s->tile_id[s->rs_to_ts[cn]] &&
        !s->sl_all[s->ctb_seg[cc]].lf_across_tiles) {
        return true;
    }
    return false;
}

static void sao_apply(HevcdCtx *s)
{
    static const int8_t hpos[4][2] = { { -1, 1 }, { 0, 0 }, { -1, 1 },
                                       { 1, -1 } };
    static const int8_t vpos[4][2] = { { 0, 0 }, { -1, 1 }, { -1, 1 },
                                       { -1, 1 } };
    const HevcdPicParams *pp = s->pp;
    bool any = false;

    for (int i = 0; i < s->nctb && !any; i++) {
        any = s->ctb_seg[i] >= 0 &&
              (s->sao[i].type[0] || s->sao[i].type[1] || s->sao[i].type[2]);
    }
    if (!any) {
        return;
    }
    for (int c = 0; c < 3; c++) {
        int sh = c ? 1 : 0, cw = s->w >> sh, ch = s->h >> sh;

        for (int y = 0; y < ch; y++) {
            memcpy(s->dbk_copy[c] + y * cw, pel(s, c, 0, y),
                   cw * sizeof(uint16_t));
        }
    }
    for (int rs = 0; rs < s->nctb; rs++) {
        const SaoParams *p = &s->sao[rs];

        if (s->ctb_seg[rs] < 0) {
            continue;
        }
        for (int c = 0; c < 3; c++) {
            int sh = c ? 1 : 0, cw = s->w >> sh, ch = s->h >> sh;
            int cs = s->ctb_size >> sh;
            int x0 = (rs % s->ctb_w) * cs, y0 = (rs / s->ctb_w) * cs;
            int bd = c ? pp->bit_depth_c : pp->bit_depth;
            int maxv = (1 << bd) - 1;
            const uint16_t *src = s->dbk_copy[c];
            int band_table[32];

            if (!p->type[c]) {
                continue;
            }
            if (p->type[c] == 1) {
                memset(band_table, 0, sizeof(band_table));
                for (int k = 0; k < 4; k++) {
                    band_table[(k + p->band_pos[c]) & 31] = k + 1;
                }
            }
            for (int y = y0; y < MIN(y0 + cs, ch); y++) {
                for (int x = x0; x < MIN(x0 + cs, cw); x++) {
                    int xl = x << sh, yl = y << sh;
                    int cur = src[y * cw + x], idx;

                    if (no_filter(s, xl, yl)) {
                        continue;
                    }
                    if (p->type[c] == 1) {
                        idx = band_table[cur >> (bd - 5)];
                    } else {
                        int e = 2;
                        bool skip = false;

                        for (int k = 0; k < 2; k++) {
                            int xn = x + hpos[p->eo_class[c]][k];
                            int yn = y + vpos[p->eo_class[c]][k];

                            if (xn < 0 || yn < 0 || xn >= cw || yn >= ch ||
                                sao_skip_nb(s, xl, yl, xn << sh, yn << sh)) {
                                skip = true;
                                break;
                            }
                            e += sign3(cur - src[yn * cw + xn]);
                        }
                        if (skip) {
                            continue;
                        }
                        idx = e <= 2 ? (e == 2 ? 0 : e + 1) : e;
                    }
                    if (idx) {
                        *pel(s, c, x, y) = clip3(0, maxv,
                                                 cur + p->offset[c][idx]);
                    }
                }
            }
        }
    }
}

/* ------------------------------------------------------------------ */
/* Motion storage for temporal prediction */

static void store_motion(HevcdCtx *s, uint8_t *out, size_t stride)
{
    for (int by = 0; by < (s->h + 15) / 16; by++) {
        for (int bx = 0; bx < (s->w + 15) / 16; bx++) {
            uint8_t *e = out + by * stride + bx * HEVCD_COLMV_BYTES;
            int i = idx4(s, bx * 16, by * 16);
            const MvField *m = &s->mvf[i];
            int seg = s->ctb_seg[ctb_rs_of(s, bx * 16, by * 16)];
            uint8_t flags = 0;

            memset(e, 0, HEVCD_COLMV_BYTES);
            if (s->pred_mode[i] != MODE_INTER || seg < 0) {
                continue;
            }
            for (int l = 0; l < 2; l++) {
                const HevcdRef *r;
                int16_t d;

                if (!(m->pred & (1 << l))) {
                    continue;
                }
                r = &s->sl_all[seg].refs[l][m->ref_idx[l]];
                d = poc_diff(s->pp->cur_poc, r->poc);
                flags |= (1 << l) | (r->lt ? 4 << l : 0);
                e[l * 4] = m->mv[l][0];
                e[l * 4 + 1] = (uint16_t)m->mv[l][0] >> 8;
                e[l * 4 + 2] = m->mv[l][1];
                e[l * 4 + 3] = (uint16_t)m->mv[l][1] >> 8;
                e[8 + l * 2] = d;
                e[9 + l * 2] = (uint16_t)d >> 8;
            }
            e[12] = flags;
        }
    }
}

/* ------------------------------------------------------------------ */
/* Top level */

HevcdCtx *hevcd_new(void)
{
    init_tables();
    return calloc(1, sizeof(HevcdCtx));
}

static void free_maps(HevcdCtx *s)
{
    free(s->pred_mode);
    free(s->ct_depth);
    free(s->intra_mode);
    free(s->qp_y);
    free(s->bflags);
    free(s->mvf);
    free(s->bs_v);
    free(s->bs_h);
    free(s->min_tb_zs);
    free(s->rs_to_ts);
    free(s->ts_to_rs);
    free(s->tile_id);
    free(s->ctb_slice_addr);
    free(s->ctb_seg);
    free(s->sao);
    for (int c = 0; c < 3; c++) {
        free(s->dbk_copy[c]);
        s->dbk_copy[c] = NULL;
    }
    s->alloc_w4 = s->alloc_h4 = s->alloc_ctbs = s->alloc_tbs = 0;
    s->alloc_px = 0;
}

void hevcd_free(HevcdCtx *s)
{
    if (s) {
        free_maps(s);
        free(s);
    }
}

static bool alloc_maps(HevcdCtx *s)
{
    int n4 = s->w4 * s->h4, ntb = s->min_tb_w * s->min_tb_h;

    if (s->alloc_w4 == s->w4 && s->alloc_h4 == s->h4 &&
        s->alloc_ctbs == s->nctb && s->alloc_tbs == ntb &&
        s->alloc_px == s->w * s->h) {
        return true;
    }
    free_maps(s);
    s->pred_mode = calloc(n4, 1);
    s->ct_depth = calloc(n4, 1);
    s->intra_mode = calloc(n4, 1);
    s->qp_y = calloc(n4, 1);
    s->bflags = calloc(n4, 1);
    s->mvf = calloc(n4, sizeof(MvField));
    s->bs_v = calloc(n4, 1);
    s->bs_h = calloc(n4, 1);
    s->min_tb_zs = calloc(ntb, sizeof(int));
    s->rs_to_ts = calloc(s->nctb, sizeof(int));
    s->ts_to_rs = calloc(s->nctb, sizeof(int));
    s->tile_id = calloc(s->nctb, sizeof(int));
    s->ctb_slice_addr = calloc(s->nctb, sizeof(int));
    s->ctb_seg = calloc(s->nctb, sizeof(int));
    s->sao = calloc(s->nctb, sizeof(SaoParams));
    s->dbk_copy[0] = calloc(s->w * s->h, sizeof(uint16_t));
    s->dbk_copy[1] = calloc(s->w * s->h / 4 + 1, sizeof(uint16_t));
    s->dbk_copy[2] = calloc(s->w * s->h / 4 + 1, sizeof(uint16_t));
    if (!s->pred_mode || !s->ct_depth || !s->intra_mode || !s->qp_y ||
        !s->bflags || !s->mvf || !s->bs_v || !s->bs_h || !s->min_tb_zs ||
        !s->rs_to_ts || !s->ts_to_rs || !s->tile_id || !s->ctb_slice_addr ||
        !s->ctb_seg || !s->sao || !s->dbk_copy[0] || !s->dbk_copy[1] ||
        !s->dbk_copy[2]) {
        free_maps(s);
        return false;
    }
    s->alloc_w4 = s->w4;
    s->alloc_h4 = s->h4;
    s->alloc_ctbs = s->nctb;
    s->alloc_tbs = ntb;
    s->alloc_px = s->w * s->h;
    return true;
}

int hevcd_decode(HevcdCtx *s, const HevcdPicParams *pp,
                 const HevcdSliceParams *sl, int nslices,
                 const HevcdFrame *const refs[HEVCD_MAX_DPB],
                 const uint8_t *col, size_t col_stride,
                 HevcdFrame *out, uint8_t *mv_out, size_t mv_stride)
{
    int errors = 0, n4;

    if (pp->width < 8 || pp->height < 8 || pp->log2_ctb < 4 ||
        pp->log2_ctb > 6 || pp->log2_min_cb < 3 ||
        pp->log2_min_cb > pp->log2_ctb || pp->log2_min_tb < 2 ||
        pp->log2_max_tb > 5 || pp->log2_min_tb > pp->log2_max_tb ||
        pp->bit_depth < 8 || pp->bit_depth > 12 || pp->bit_depth_c < 8 ||
        pp->bit_depth_c > 12 || pp->num_tile_cols < 1 ||
        pp->num_tile_rows < 1 || pp->num_tile_cols > HEVCD_MAX_TILE_COLS ||
        pp->num_tile_rows > HEVCD_MAX_TILE_ROWS ||
        pp->log2_par_mrg_level < 2 || !pic_params_ok(pp)) {
        return nslices;
    }
    s->pp = pp;
    s->sl_all = sl;
    s->refs = refs;
    s->col = col;
    s->col_stride = col_stride;
    s->out = out;
    s->w = pp->width;
    s->h = pp->height;
    s->w4 = (s->w + 3) >> 2;
    s->h4 = (s->h + 3) >> 2;
    s->ctb_size = 1 << pp->log2_ctb;
    s->ctb_w = (s->w + s->ctb_size - 1) >> pp->log2_ctb;
    s->ctb_h = (s->h + s->ctb_size - 1) >> pp->log2_ctb;
    s->nctb = s->ctb_w * s->ctb_h;
    s->min_tb_w = s->ctb_w << (pp->log2_ctb - pp->log2_min_tb);
    s->min_tb_h = s->ctb_h << (pp->log2_ctb - pp->log2_min_tb);
    s->qp_bd_y = 6 * (pp->bit_depth - 8);
    s->qp_bd_c = 6 * (pp->bit_depth_c - 8);
    if (pp->col_bd[pp->num_tile_cols] != s->ctb_w ||
        pp->row_bd[pp->num_tile_rows] != s->ctb_h) {
        return nslices;
    }
    if (!alloc_maps(s)) {
        return nslices;
    }
    n4 = s->w4 * s->h4;
    memset(s->pred_mode, 0, n4);
    memset(s->ct_depth, 0, n4);
    memset(s->intra_mode, 1, n4);
    memset(s->qp_y, 0, n4);
    memset(s->bflags, 0, n4);
    memset(s->mvf, 0, n4 * sizeof(MvField));
    memset(s->bs_v, 0, n4);
    memset(s->bs_h, 0, n4);
    for (int i = 0; i < s->nctb; i++) {
        s->ctb_slice_addr[i] = -1;
        s->ctb_seg[i] = -1;
    }
    memset(s->sao, 0, s->nctb * sizeof(SaoParams));
    setup_maps(s);

#ifdef HEVCD_STANDALONE
    if (getenv("HEVCD_TRACE") && !hevcd_trace) {
        hevcd_trace = fopen(getenv("HEVCD_TRACE"), "w");
    }
    TRACE("PIC poc %d\n", pp->cur_poc);
#endif
    memset(s->ctx_init, 0, sizeof(s->ctx_init));
    memset(s->ctx_ds, 0, sizeof(s->ctx_ds));
    memset(s->ctx_wpp, 0, sizeof(s->ctx_wpp));
    s->slice_qp_y = 26;
    s->qp_prev = 26;
    for (int i = 0; i < nslices; i++) {
        if (!decode_segment(s, i)) {
            errors++;
        }
    }
#ifdef HEVCD_STANDALONE
    if (!getenv("HEVCD_NOLF"))
#endif
    {
        deblock(s);
        sao_apply(s);
    }
    if (mv_out) {
        store_motion(s, mv_out, mv_stride);
    }
    return errors;
}
