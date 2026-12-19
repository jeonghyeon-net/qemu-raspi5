/*
 * Broadcom V3D 7.1 GPU: TMU texture lookups
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Texture state, sampler state and the TMU configuration words follow
 * Mesa's src/broadcom/cle/v3d_packet.xml.  The mipmap layout is computed
 * the way the hardware expects it, which Mesa mirrors in
 * v3d_setup_slices() (src/gallium/drivers/v3d/v3d_resource.c): levels are
 * stored from the smallest up to level 0, which the texture base pointer
 * addresses; levels >= 2 are padded to powers of two; each level picks
 * lineartile, UB-linear or UIF tiling from its size.  1D textures (image
 * height 0, the height field holding the upper bits of the width) are
 * raster.
 */

#include "qemu/osdep.h"
#include "qemu/atomic.h"
#include "qemu/log.h"
#include "qemu/host-utils.h"
#include "v3d_qpu.h"
#include "v3d_tiling.h"
#include "mesa/qpu_instr.h"
#include <math.h>

#define PAGE_UB_ROWS_TIMES_1_5      6       /* 1.5 * 4096 / 1024 */
#define PAGE_CACHE_UB_ROWS          32      /* 8 banks of 4096 / 1024 */
#define PAGE_CACHE_MINUS_1_5_UB_ROWS 26
#define MAX_LEVELS                  15

/* Texel encodings */
enum TexKind {
    TK_UNORM, TK_SNORM, TK_FLOAT, TK_UINT, TK_SINT, TK_RAW, TK_SPECIAL,
    TK_COMPRESSED, TK_UNSUPPORTED,
};

typedef struct TexFormat {
    uint8_t cpp;                /* bytes per block */
    uint8_t bw, bh;             /* block size */
    uint8_t kind;
    uint8_t nc;                 /* channels */
    uint8_t bits;               /* bits per channel (simple formats) */
} TexFormat;

/*
 * Texture data types (V3D71_TEXTURE_SHADER_STATE texture_type), from Mesa's
 * v3d_formats.c and v3d_tiling.c; cpp 0 marks an unknown type.  Packed and
 * depth formats (TK_SPECIAL) are decoded case by case; block-compressed
 * ones (ETC2/EAC, BC1-3, ASTC) are decoded in v3d_texcomp.c.
 */
static const TexFormat tex_formats[128] = {
    [0] = { 1, 1, 1, TK_UNORM, 1, 8 },
    [1] = { 1, 1, 1, TK_SNORM, 1, 8 },
    [2] = { 2, 1, 1, TK_UNORM, 2, 8 },
    [3] = { 2, 1, 1, TK_SNORM, 2, 8 },
    [4] = { 4, 1, 1, TK_UNORM, 4, 8 },
    [5] = { 4, 1, 1, TK_SNORM, 4, 8 },
    [6] = { 2, 1, 1, TK_SPECIAL, 4, 0 },
    [7] = { 2, 1, 1, TK_SPECIAL, 4, 0 },
    [8] = { 2, 1, 1, TK_SPECIAL, 4, 0 },
    [9] = { 4, 1, 1, TK_SPECIAL, 4, 0 },
    [10] = { 2, 1, 1, TK_UNORM, 1, 16 },
    [11] = { 2, 1, 1, TK_SNORM, 1, 16 },
    [12] = { 4, 1, 1, TK_UNORM, 2, 16 },
    [13] = { 4, 1, 1, TK_SNORM, 2, 16 },
    [14] = { 8, 1, 1, TK_UNORM, 4, 16 },
    [15] = { 8, 1, 1, TK_SNORM, 4, 16 },
    [16] = { 2, 1, 1, TK_FLOAT, 1, 16 },
    [17] = { 4, 1, 1, TK_FLOAT, 2, 16 },
    [18] = { 8, 1, 1, TK_FLOAT, 4, 16 },
    [19] = { 4, 1, 1, TK_SPECIAL, 4, 0 },
    [20] = { 4, 1, 1, TK_SPECIAL, 4, 0 },
    [21] = { 2, 1, 1, TK_SPECIAL, 4, 0 },
    [22] = { 4, 1, 1, TK_SPECIAL, 4, 0 },
    [23] = { 4, 1, 1, TK_SPECIAL, 4, 0 },
    [24] = { 4, 1, 1, TK_SPECIAL, 4, 0 },
    [27] = { 1, 1, 1, TK_RAW, 1, 8 },
    [28] = { 2, 1, 1, TK_RAW, 1, 16 },
    [29] = { 4, 1, 1, TK_RAW, 1, 32 },
    [30] = { 8, 1, 1, TK_RAW, 2, 32 },
    [31] = { 16, 1, 1, TK_RAW, 4, 32 },
    [32] = { 8, 4, 4, TK_COMPRESSED, 4, 0 },
    [33] = { 8, 4, 4, TK_COMPRESSED, 4, 0 },
    [34] = { 8, 4, 4, TK_COMPRESSED, 4, 0 },
    [35] = { 8, 4, 4, TK_COMPRESSED, 4, 0 },
    [36] = { 16, 4, 4, TK_COMPRESSED, 4, 0 },
    [37] = { 16, 4, 4, TK_COMPRESSED, 4, 0 },
    [38] = { 16, 4, 4, TK_COMPRESSED, 4, 0 },
    [48] = { 8, 4, 4, TK_COMPRESSED, 4, 0 },
    [49] = { 16, 4, 4, TK_COMPRESSED, 4, 0 },
    [50] = { 16, 4, 4, TK_COMPRESSED, 4, 0 },
    [96] = { 1, 1, 1, TK_SINT, 1, 8 },
    [97] = { 1, 1, 1, TK_UINT, 1, 8 },
    [98] = { 2, 1, 1, TK_SINT, 2, 8 },
    [99] = { 2, 1, 1, TK_UINT, 2, 8 },
    [100] = { 4, 1, 1, TK_SINT, 4, 8 },
    [101] = { 4, 1, 1, TK_UINT, 4, 8 },
    [102] = { 2, 1, 1, TK_SINT, 1, 16 },
    [103] = { 2, 1, 1, TK_UINT, 1, 16 },
    [104] = { 4, 1, 1, TK_SINT, 2, 16 },
    [105] = { 4, 1, 1, TK_UINT, 2, 16 },
    [106] = { 8, 1, 1, TK_SINT, 4, 16 },
    [107] = { 8, 1, 1, TK_UINT, 4, 16 },
    [108] = { 4, 1, 1, TK_SINT, 1, 32 },
    [109] = { 4, 1, 1, TK_UINT, 1, 32 },
    [110] = { 8, 1, 1, TK_SINT, 2, 32 },
    [111] = { 8, 1, 1, TK_UINT, 2, 32 },
    [112] = { 16, 1, 1, TK_SINT, 4, 32 },
    [113] = { 16, 1, 1, TK_UINT, 4, 32 },
    [114] = { 4, 1, 1, TK_SPECIAL, 4, 0 },
    [115] = { 2, 1, 1, TK_SPECIAL, 4, 0 },
};

static TexFormat tex_format(uint32_t type)
{
    static const uint8_t astc[14][2] = {
        { 4, 4 }, { 5, 4 }, { 5, 5 }, { 6, 5 }, { 6, 6 }, { 8, 5 },
        { 8, 6 }, { 8, 8 }, { 10, 5 }, { 10, 6 }, { 10, 8 },
        { 10, 10 }, { 12, 10 }, { 12, 12 },
    };
    TexFormat f = { 4, 1, 1, TK_UNSUPPORTED, 4, 8 };

    if (type >= 64 && type <= 77) {
        f = (TexFormat){ 16, astc[type - 64][0], astc[type - 64][1],
                         TK_COMPRESSED, 4, 0 };
    } else if (type < ARRAY_SIZE(tex_formats) && tex_formats[type].cpp) {
        f = tex_formats[type];
    }
    return f;
}

/* ------------------------------------------------------------------ */
/* Layout */

typedef struct TexLevel {
    uint32_t addr;
    uint32_t w, h, d;           /* padded, in blocks */
    uint32_t layout;
    uint32_t stride;            /* bytes per row */
    uint32_t mb_h;              /* UIF: padded height in UIF blocks */
    uint32_t size;              /* bytes per 2D slice */
} TexLevel;

typedef struct TexInfo {
    struct V3D71_TEXTURE_SHADER_STATE ts;
    TexFormat fmt;
    uint32_t base;
    uint32_t width, height, depth;      /* level 0, texels */
    uint32_t array_stride;
    bool is_3d, raster;
    bool rgba8;                 /* sample_rgba8() can sample it */
    bool swizzled;              /* swz is not the identity */
    uint8_t swz[4];             /* source of each channel, 4: 0, 5: 1 */
    unsigned nlevels;
    TexLevel lv[MAX_LEVELS + 1];
} TexInfo;

static uint32_t minify(uint32_t v, unsigned l)
{
    return MAX(v >> l, 1u);
}

/* Mesa v3d_get_dimension_mpad() for level 1 */
static uint32_t mpad(uint32_t dim, uint32_t block)
{
    return block * pow2ceil(DIV_ROUND_UP(minify(dim, 1), block));
}

/* Mesa v3d_get_ub_pad() */
static uint32_t ub_pad(uint32_t height_ub)
{
    uint32_t off = height_ub % PAGE_CACHE_UB_ROWS;

    if (off == 0) {
        return 0;
    }
    if (off < PAGE_UB_ROWS_TIMES_1_5) {
        return height_ub < PAGE_CACHE_UB_ROWS ? 0 :
               PAGE_UB_ROWS_TIMES_1_5 - off;
    }
    if (off > PAGE_CACHE_MINUS_1_5_UB_ROWS) {
        return PAGE_CACHE_UB_ROWS - off;
    }
    return 0;
}

static void tex_layout(TexInfo *ti)
{
    const TexFormat *f = &ti->fmt;
    uint32_t cpp = f->cpp;
    uint32_t uw = v3d_utile_w(cpp), uh = v3d_utile_h(cpp);
    uint32_t ubw = uw * 2, ubh = uh * 2;
    uint32_t pot_w = 2 * mpad(ti->width, f->bw);
    uint32_t pot_h = 2 * mpad(ti->height, f->bh);
    uint32_t pot_d = 2 * mpad(ti->depth, 1);
    uint32_t total[MAX_LEVELS + 1];
    bool uif_top = ti->ts.level_0_is_strictly_uif;
    unsigned last = MIN(ti->ts.max_level, MAX_LEVELS);

    ti->nlevels = last + 1;
    for (int i = last; i >= 0; i--) {
        TexLevel *l = &ti->lv[i];
        uint32_t lw, lh, ld;

        if (i < 2) {
            lw = minify(ti->width, i);
            lh = minify(ti->height, i);
        } else {
            lw = minify(pot_w, i);
            lh = minify(pot_h, i);
        }
        ld = i < 1 ? ti->depth : minify(pot_d, i);
        if (!ti->is_3d) {
            ld = 1;
        }
        lw = DIV_ROUND_UP(lw, f->bw);
        lh = DIV_ROUND_UP(lh, f->bh);
        l->mb_h = 0;

        if (ti->raster) {
            l->layout = V3D_LAYOUT_RASTER;
            lw = ROUND_UP(lw, MAX(64 / cpp, 1));
        } else if ((i != 0 || !uif_top) && (lw <= uw || lh <= uh)) {
            l->layout = V3D_LAYOUT_LINEARTILE;
            lw = ROUND_UP(lw, uw);
            lh = ROUND_UP(lh, uh);
        } else if ((i != 0 || !uif_top) && lw <= ubw) {
            l->layout = V3D_LAYOUT_UBLINEAR_1;
            lw = ROUND_UP(lw, ubw);
            lh = ROUND_UP(lh, ubh);
        } else if ((i != 0 || !uif_top) && lw <= 2 * ubw) {
            l->layout = V3D_LAYOUT_UBLINEAR_2;
            lw = ROUND_UP(lw, 2 * ubw);
            lh = ROUND_UP(lh, ubh);
        } else {
            bool top = i == 0 && uif_top;
            bool xor;

            lw = ROUND_UP(lw, 4 * ubw);
            lh = ROUND_UP(lh, ubh);
            lh += (top ? ti->ts.level_0_ub_pad : ub_pad(lh / ubh)) * ubh;
            xor = top ? ti->ts.level_0_xor_enable
                      : (lh / ubh) % PAGE_CACHE_UB_ROWS == 0;
            if (ti->ts.uif_xor_disable) {
                xor = false;
            }
            l->layout = xor ? V3D_LAYOUT_UIF_XOR : V3D_LAYOUT_UIF_NO_XOR;
            l->mb_h = lh / ubh;
        }
        l->w = lw;
        l->h = lh;
        l->d = ld;
        l->stride = lw * cpp;
        l->size = lh * l->stride;
        total[i] = l->size * ld;
        if (i == 1 && lw > 4 * ubw &&
            lh > PAGE_CACHE_MINUS_1_5_UB_ROWS * ubh) {
            total[i] = ROUND_UP(total[i], 4096);
        }
    }
    /* level 0 at the base, smaller levels below it */
    ti->lv[0].addr = ti->base;
    for (unsigned i = 1; i <= last; i++) {
        ti->lv[i].addr = ti->lv[i - 1].addr - total[i];
    }
}

/* ------------------------------------------------------------------ */
/* Texel decode */

typedef union Texel {
    float f[4];
    uint32_t u[4];
} Texel;

static inline float unorm_f(uint32_t v, unsigned bits)
{
    return (float)v / (float)((1ull << bits) - 1);
}

static inline float snorm_f(int32_t v, unsigned bits)
{
    float f = (float)v / (float)((1u << (bits - 1)) - 1);
    return f < -1.0f ? -1.0f : f;
}

static float small_float(uint32_t v, unsigned mbits)
{
    unsigned e = v >> mbits, m = v & ((1u << mbits) - 1);

    if (e == 0) {
        return ldexpf((float)m / (1 << mbits), -14);
    }
    if (e == 31) {
        return m ? NAN : INFINITY;
    }
    return ldexpf(1.0f + (float)m / (1 << mbits), (int)e - 15);
}

static bool fmt_is_int(const TexInfo *ti)
{
    return ti->fmt.kind == TK_UINT || ti->fmt.kind == TK_SINT ||
           ti->fmt.kind == TK_RAW || ti->ts.texture_type == 114;
}

static void decode(const TexInfo *ti, const uint8_t *p, Texel *o)
{
    const TexFormat *f = &ti->fmt;
    uint32_t w;

    o->f[0] = o->f[1] = o->f[2] = 0.0f;
    o->f[3] = 1.0f;
    switch (f->kind) {
    case TK_UNORM:
    case TK_SNORM:
    case TK_FLOAT:
        for (unsigned c = 0; c < f->nc; c++) {
            uint32_t raw = f->bits == 8 ? p[c] : lduw_le_p(p + c * 2);
            if (f->kind == TK_UNORM) {
                o->f[c] = unorm_f(raw, f->bits);
            } else if (f->kind == TK_SNORM) {
                o->f[c] = snorm_f(sextract32(raw, 0, f->bits), f->bits);
            } else {
                o->f[c] = v3d_f16_to_f32(raw);
            }
        }
        return;
    case TK_UINT:
    case TK_SINT:
    case TK_RAW:
        o->u[0] = o->u[1] = o->u[2] = 0;
        o->u[3] = f->kind == TK_RAW && f->bits == 32 ? v3d_fui(1.0f) : 1;
        for (unsigned c = 0; c < f->nc; c++) {
            uint32_t raw = f->bits == 8 ? p[c] : f->bits == 16 ?
                           lduw_le_p(p + c * 2) : ldl_le_p(p + c * 4);
            if (f->kind == TK_SINT && f->bits < 32) {
                raw = sextract32(raw, 0, f->bits);
            }
            o->u[c] = raw;
        }
        return;
    case TK_SPECIAL:
        break;
    default:
        return;
    }

    w = f->cpp == 2 ? lduw_le_p(p) : ldl_le_p(p);
    switch (ti->ts.texture_type) {
    case 6:     /* RGB565, B in the low bits */
        o->f[2] = unorm_f(w & 31, 5);
        o->f[1] = unorm_f((w >> 5) & 63, 6);
        o->f[0] = unorm_f((w >> 11) & 31, 5);
        break;
    case 7:     /* RGBA4, A low */
        o->f[3] = unorm_f(w & 15, 4);
        o->f[2] = unorm_f((w >> 4) & 15, 4);
        o->f[1] = unorm_f((w >> 8) & 15, 4);
        o->f[0] = unorm_f((w >> 12) & 15, 4);
        break;
    case 8:     /* RGB5_A1, A low */
        o->f[3] = w & 1;
        o->f[2] = unorm_f((w >> 1) & 31, 5);
        o->f[1] = unorm_f((w >> 6) & 31, 5);
        o->f[0] = unorm_f((w >> 11) & 31, 5);
        break;
    case 115:   /* A1_RGB5 */
        o->f[0] = unorm_f(w & 31, 5);
        o->f[1] = unorm_f((w >> 5) & 31, 5);
        o->f[2] = unorm_f((w >> 10) & 31, 5);
        o->f[3] = (w >> 15) & 1;
        break;
    case 9:     /* RGB10_A2 */
        o->f[0] = unorm_f(w & 0x3ff, 10);
        o->f[1] = unorm_f((w >> 10) & 0x3ff, 10);
        o->f[2] = unorm_f((w >> 20) & 0x3ff, 10);
        o->f[3] = unorm_f(w >> 30, 2);
        break;
    case 114:   /* RGB10_A2UI */
        o->u[0] = w & 0x3ff;
        o->u[1] = (w >> 10) & 0x3ff;
        o->u[2] = (w >> 20) & 0x3ff;
        o->u[3] = w >> 30;
        break;
    case 19:    /* R11F_G11F_B10F */
        o->f[0] = small_float(w & 0x7ff, 6);
        o->f[1] = small_float((w >> 11) & 0x7ff, 6);
        o->f[2] = small_float((w >> 22) & 0x3ff, 5);
        break;
    case 20: {  /* RGB9_E5 */
        int e = (int)(w >> 27) - 15 - 9;
        o->f[0] = ldexpf((float)(w & 0x1ff), e);
        o->f[1] = ldexpf((float)((w >> 9) & 0x1ff), e);
        o->f[2] = ldexpf((float)((w >> 18) & 0x1ff), e);
        break;
    }
    case 21:    /* DEPTH COMP16 */
        o->f[0] = unorm_f(w & 0xffff, 16);
        break;
    case 22:    /* DEPTH COMP24 */
        o->f[0] = unorm_f(w & 0xffffff, 24);
        break;
    case 23:    /* DEPTH COMP32F */
        o->f[0] = v3d_uif(w);
        break;
    case 24:    /* DEPTH24_X8: X low, D high */
        o->f[0] = unorm_f(w >> 8, 24);
        break;
    default:
        break;
    }
}

static uint32_t texel_addr(const TexInfo *ti, unsigned level, int x, int y,
                           int z)
{
    const TexLevel *l = &ti->lv[level];

    return l->addr + v3d_tiled_offset(l->layout, ti->fmt.cpp, x, y,
                                      l->stride, l->mb_h) +
           (ti->is_3d ? z * l->size : z * ti->array_stride);
}

/*
 * Decoded texels, per thread: neighbouring fragments and filter taps read
 * the same texels. Entries are valid for one memory epoch.
 */
#define TEXEL_CACHE_BITS 12
typedef struct TexelCacheEntry {
    uint64_t key;
    uint32_t epoch;
    Texel t;
} TexelCacheEntry;

static __thread TexelCacheEntry *texel_cache;

static void fetch_texel_raw(V3DQPU *q, const TexInfo *ti, unsigned level,
                            int x, int y, int z, Texel *o);

static void fetch_texel(V3DQPU *q, const TexInfo *ti, unsigned level,
                        int x, int y, int z, Texel *o)
{
    uint32_t epoch = qatomic_read(&q->s->mem_epoch);
    unsigned bw = ti->fmt.bw, bh = ti->fmt.bh;
    uint64_t key;
    uint32_t h;
    TexelCacheEntry *e;

    if (ti->fmt.kind == TK_UNSUPPORTED) {
        fetch_texel_raw(q, ti, level, x, y, z, o);
        return;
    }
    if (ti->ts.flip_texture_x_axis) {
        x = minify(ti->width, level) - 1 - x;
    }
    if (ti->ts.flip_texture_y_axis) {
        y = minify(ti->height, level) - 1 - y;
    }
    key = texel_addr(ti, level, x / bw, y / bh, z) |
          (uint64_t)ti->ts.texture_type << 32 |
          (uint64_t)((x % bw) | (y % bh) << 4) << 40 | 1ull << 63;
    if (!texel_cache) {
        texel_cache = g_new0(TexelCacheEntry, 1u << TEXEL_CACHE_BITS);
    }
    h = (uint32_t)((key ^ (key >> 29)) * 0x9e3779b97f4a7c15ull >> 40);
    e = &texel_cache[h & ((1u << TEXEL_CACHE_BITS) - 1)];
    if (e->key == key && e->epoch == epoch) {
        *o = e->t;
        return;
    }
    fetch_texel_raw(q, ti, level, x, y, z, o);
    e->key = key;
    e->epoch = epoch;
    e->t = *o;
}

/* x, y are after flipping */
static void fetch_texel_raw(V3DQPU *q, const TexInfo *ti, unsigned level,
                            int x, int y, int z, Texel *o)
{
    uint8_t buf[16];

    if (ti->fmt.kind == TK_UNSUPPORTED) {
        o->f[0] = o->f[1] = o->f[2] = 0.0f;
        o->f[3] = 1.0f;
        return;
    }
    if (ti->fmt.kind == TK_COMPRESSED) {
        unsigned bw = ti->fmt.bw, bh = ti->fmt.bh;
        v3d_mem_read(q->mem, texel_addr(ti, level, x / bw, y / bh, z), buf,
                     ti->fmt.cpp);
        v3d_texcomp_texel(ti->ts.texture_type, ti->ts.transfer_func == 1,
                          buf, ti->fmt.cpp, bw, bh, x % bw, y % bh, o->f);
        return;
    }
    v3d_mem_read(q->mem, texel_addr(ti, level, x, y, z), buf, ti->fmt.cpp);
    decode(ti, buf, o);
}

/* ------------------------------------------------------------------ */
/* Sampling */

typedef struct Sampler {
    struct V3D71_SAMPLER_STATE ss;
    bool unnormalized;
    bool out32;
    bool srgb;                  /* decode sRGB texels before filtering */
} Sampler;

static int wrap_coord(int i, int size, unsigned mode, bool *border)
{
    switch (mode) {
    case 0: {   /* repeat */
        int m = i % size;
        return m < 0 ? m + size : m;
    }
    case 2: {   /* mirror */
        int p = 2 * size;
        int m = i % p;
        m = m < 0 ? m + p : m;
        return m < size ? m : p - 1 - m;
    }
    case 3:     /* border */
        if (i < 0 || i >= size) {
            *border = true;
        }
        return MIN(MAX(i, 0), size - 1);
    case 4: {   /* mirror once */
        int m = i < 0 ? -1 - i : i;
        return MIN(m, size - 1);
    }
    default:    /* clamp to edge */
        return MIN(MAX(i, 0), size - 1);
    }
}

static void border_color(const Sampler *sm, bool is_int, Texel *o)
{
    uint32_t one = is_int ? 1 : v3d_fui(1.0f);

    switch (sm->ss.border_color_mode) {
    case 0:
        o->u[0] = o->u[1] = o->u[2] = o->u[3] = 0;
        break;
    case 1:
        o->u[0] = o->u[1] = o->u[2] = 0;
        o->u[3] = one;
        break;
    case 2:
        o->u[0] = o->u[1] = o->u[2] = o->u[3] = one;
        break;
    default:
        o->u[0] = sm->ss.border_color_word_0;
        o->u[1] = sm->ss.border_color_word_1;
        o->u[2] = sm->ss.border_color_word_2;
        o->u[3] = sm->ss.border_color_word_3;
        break;
    }
}

static float srgb_to_linear(float c)
{
    return c <= 0.04045f ? c / 12.92f : powf((c + 0.055f) / 1.055f, 2.4f);
}

static void srgb_decode(Texel *o)
{
    for (int c = 0; c < 3; c++) {
        o->f[c] = srgb_to_linear(o->f[c]);
    }
}

static void texel_wrapped(V3DQPU *q, const TexInfo *ti, const Sampler *sm,
                          unsigned level, int x, int y, int z, Texel *o)
{
    bool border = false;

    x = wrap_coord(x, minify(ti->width, level), sm->ss.wrap_s, &border);
    y = wrap_coord(y, minify(ti->height, level), sm->ss.wrap_t, &border);
    if (ti->is_3d) {
        z = wrap_coord(z, minify(ti->depth, level), sm->ss.wrap_r, &border);
    } else {
        z = MIN(MAX(z, 0), (int)ti->depth * 6);
    }
    if (border) {
        border_color(sm, fmt_is_int(ti), o);
        return;
    }
    fetch_texel(q, ti, level, x, y, z, o);
    if (sm->srgb) {
        srgb_decode(o);
    }
}

static bool cmp_func(uint32_t func, float a, float b)
{
    switch (func) {
    case 0:
        return false;
    case 1:
        return a < b;
    case 2:
        return a == b;
    case 3:
        return a <= b;
    case 4:
        return a > b;
    case 5:
        return a != b;
    case 6:
        return a >= b;
    default:
        return true;
    }
}

/* Sample one level; u, v, w in texels */
static void sample_level(V3DQPU *q, const TexInfo *ti, const Sampler *sm,
                         unsigned level, bool linear, float u, float v,
                         float w, int layer, bool has_dref, float dref,
                         int gather, Texel *o)
{
    int z = ti->is_3d ? (int)floorf(w) : layer;
    bool slice = gather <= -2;
    Texel t[4];

    if (slice) {
        /* internal: bilinear on slice z = -2 - gather */
        z = -2 - gather;
        gather = -1;
    }

    if (fmt_is_int(ti) && gather < 0) {
        linear = false;
    }
    if (!linear && gather < 0) {
        texel_wrapped(q, ti, sm, level, (int)floorf(u), (int)floorf(v), z, o);
        if (has_dref) {
            o->f[0] = cmp_func(sm->ss.depth_compare_function, dref,
                               o->f[0]) ? 1.0f : 0.0f;
        }
        return;
    }

    float fu = u - 0.5f, fv = v - 0.5f;
    int x0 = (int)floorf(fu), y0 = (int)floorf(fv);
    float a = fu - x0, b = fv - y0;

    texel_wrapped(q, ti, sm, level, x0, y0, z, &t[0]);
    texel_wrapped(q, ti, sm, level, x0 + 1, y0, z, &t[1]);
    if (!ti->raster) {
        texel_wrapped(q, ti, sm, level, x0, y0 + 1, z, &t[2]);
        texel_wrapped(q, ti, sm, level, x0 + 1, y0 + 1, z, &t[3]);
    } else {
        t[2] = t[0];
        t[3] = t[1];
        b = 0.0f;
    }
    if (gather >= 0) {
        /* (i0, j1), (i1, j1), (i1, j0), (i0, j0) */
        static const int order[4] = { 2, 3, 1, 0 };
        uint32_t r[4];
        for (int i = 0; i < 4; i++) {
            r[i] = t[order[i]].u[gather & 3];
            if (has_dref) {
                r[i] = v3d_fui(cmp_func(sm->ss.depth_compare_function, dref,
                                        v3d_uif(r[i])) ? 1.0f : 0.0f);
            }
        }
        memcpy(o->u, r, sizeof(r));
        return;
    }
    if (has_dref) {
        for (int i = 0; i < 4; i++) {
            t[i].f[0] = cmp_func(sm->ss.depth_compare_function, dref,
                                 t[i].f[0]) ? 1.0f : 0.0f;
        }
    }
    for (int c = 0; c < 4; c++) {
        o->f[c] = (t[0].f[c] * (1 - a) + t[1].f[c] * a) * (1 - b) +
                  (t[2].f[c] * (1 - a) + t[3].f[c] * a) * b;
    }
    if (ti->is_3d && !slice) {
        /* linear in z too: blend the two nearest slices */
        float wz = w - 0.5f;
        int z0 = (int)floorf(wz);
        float c = wz - z0;
        Texel s0, s1;
        sample_level(q, ti, sm, level, true, u, v, 0.0f, 0, has_dref, dref,
                     -2 - z0, &s0);
        sample_level(q, ti, sm, level, true, u, v, 0.0f, 0, has_dref, dref,
                     -3 - z0, &s1);
        for (int k = 0; k < 4; k++) {
            o->f[k] = s0.f[k] * (1 - c) + s1.f[k] * c;
        }
    }
}

/*
 * sample_level() for the most common textures: 2D RGBA8 without sRGB
 * decoding, border colours, comparison or gathering.  The arithmetic is
 * the same.
 */
static void sample_rgba8(V3DQPU *q, const TexInfo *ti, const Sampler *sm,
                         unsigned level, bool linear, float u, float v,
                         int layer, Texel *o)
{
    const TexLevel *l = &ti->lv[level];
    int lw = minify(ti->width, level), lh = minify(ti->height, level);
    int z = MIN(MAX(layer, 0), (int)ti->depth * 6);
    uint32_t base = l->addr + z * ti->array_stride;
    bool border;

    if (!linear) {
        int x = wrap_coord((int)floorf(u), lw, sm->ss.wrap_s, &border);
        int y = wrap_coord((int)floorf(v), lh, sm->ss.wrap_t, &border);
        const uint8_t *p = v3d_mem_ro(q->mem, base +
                                      v3d_tiled_offset4(l->layout, x, y,
                                                        l->stride, l->mb_h));
        for (int c = 0; c < 4; c++) {
            o->f[c] = unorm_f(p[c], 8);
        }
        return;
    }

    float fu = u - 0.5f, fv = v - 0.5f;
    int x0 = (int)floorf(fu), y0 = (int)floorf(fv);
    float a = fu - x0, b = fv - y0;
    int x[2] = {
        wrap_coord(x0, lw, sm->ss.wrap_s, &border),
        wrap_coord(x0 + 1, lw, sm->ss.wrap_s, &border),
    };
    int y[2] = {
        wrap_coord(y0, lh, sm->ss.wrap_t, &border),
        wrap_coord(y0 + 1, lh, sm->ss.wrap_t, &border),
    };
    uint8_t raw[16];
    Texel t[4];

    for (int i = 0; i < 4; i++) {
        memcpy(raw + i * 4,
               v3d_mem_ro(q->mem, base +
                          v3d_tiled_offset4(l->layout, x[i & 1], y[i >> 1],
                                            l->stride, l->mb_h)), 4);
    }
    for (int i = 0; i < 16; i++) {
        t[i >> 2].f[i & 3] = unorm_f(raw[i], 8);
    }
    for (int c = 0; c < 4; c++) {
        o->f[c] = (t[0].f[c] * (1 - a) + t[1].f[c] * a) * (1 - b) +
                  (t[2].f[c] * (1 - a) + t[3].f[c] * a) * b;
    }
}

/* Cube face selection (GL table 8.19); returns the face, s/t in [0, 1] */
static unsigned cube_face(float x, float y, float z, float *s, float *t)
{
    float ax = fabsf(x), ay = fabsf(y), az = fabsf(z);
    float ma, sc, tc;
    unsigned face;

    if (ax >= ay && ax >= az) {
        ma = ax;
        face = x >= 0 ? 0 : 1;
        sc = x >= 0 ? -z : z;
        tc = -y;
    } else if (ay >= az) {
        ma = ay;
        face = y >= 0 ? 2 : 3;
        sc = x;
        tc = y >= 0 ? z : -z;
    } else {
        ma = az;
        face = z >= 0 ? 4 : 5;
        sc = z >= 0 ? x : -x;
        tc = -y;
    }
    if (ma == 0.0f) {
        ma = 1.0f;
    }
    *s = (sc / ma + 1.0f) * 0.5f;
    *t = (tc / ma + 1.0f) * 0.5f;
    return face;
}

static void swizzle_setup(TexInfo *ti)
{
    const struct V3D71_TEXTURE_SHADER_STATE *ts = &ti->ts;
    unsigned sw[4] = { ts->swizzle_r, ts->swizzle_g, ts->swizzle_b,
                       ts->swizzle_a };

    ti->swizzled = false;
    for (int c = 0; c < 4; c++) {
        if (sw[c] < 2) {
            ti->swz[c] = 4 + sw[c];
        } else {
            unsigned i = (sw[c] - 2) & 3;
            if (ts->r_b_swap && !(i & 1)) {
                i ^= 2;
            }
            ti->swz[c] = ts->reverse ? 3 - i : i;
        }
        ti->swizzled |= ti->swz[c] != c;
    }
}

static void apply_swizzle(const TexInfo *ti, bool is_int, Texel *t)
{
    uint32_t in[6];

    memcpy(in, t->u, sizeof(t->u));
    in[4] = 0;
    in[5] = is_int ? 1 : v3d_fui(1.0f);
    for (int c = 0; c < 4; c++) {
        t->u[c] = in[ti->swz[c]];
    }
}

/* Decoded texture states, per thread (the layouts are costly to compute) */
#define TEX_CACHE_SIZE 16
typedef struct TexCacheEntry {
    bool valid;
    bool is_3d;
    uint8_t raw[V3D71_TEXTURE_SHADER_STATE_length];
    TexInfo ti;
} TexCacheEntry;

static __thread TexCacheEntry *tex_cache;

/* The decoded texture state at addr, valid until the next load_tex() */
static const TexInfo *load_tex(V3DQPU *q, uint32_t addr, bool is_3d)
{
    uint8_t buf[V3D71_TEXTURE_SHADER_STATE_length];
    TexCacheEntry *e;
    TexInfo *ti;

    v3d_mem_read(q->mem, addr, buf, sizeof(buf));
    if (!tex_cache) {
        tex_cache = g_new0(TexCacheEntry, TEX_CACHE_SIZE);
    }
    e = &tex_cache[((addr >> 5) ^ (addr >> 11)) % TEX_CACHE_SIZE];
    if (e->valid && e->is_3d == is_3d && !memcmp(e->raw, buf, sizeof(buf))) {
        return &e->ti;
    }
    ti = &e->ti;
    e->valid = false;
    memset(ti, 0, sizeof(*ti));
    V3D71_TEXTURE_SHADER_STATE_unpack(buf, &ti->ts);
    ti->fmt = tex_format(ti->ts.texture_type);
    ti->base = ldl_le_p(buf) & ~0x3fu;
    ti->raster = ti->ts.image_height == 0;
    ti->width = MAX(ti->ts.image_width, 1);
    ti->height = ti->raster ? 1 : ti->ts.image_height;
    ti->depth = MAX(ti->ts.image_depth, 1);
    ti->is_3d = is_3d;
    ti->array_stride = ti->ts.array_stride_64_byte_aligned * 64;
    if (ti->fmt.kind == TK_UNSUPPORTED) {
        qemu_log_mask(LOG_UNIMP, "v3d: texture format %u not supported\n",
                      ti->ts.texture_type);
    }
    tex_layout(ti);
    swizzle_setup(ti);
    ti->rgba8 = ti->fmt.kind == TK_UNORM && ti->fmt.bits == 8 &&
                ti->fmt.nc == 4 && !ti->raster && !ti->is_3d &&
                !ti->ts.flip_texture_x_axis && !ti->ts.flip_texture_y_axis;
    e->valid = true;
    e->is_3d = is_3d;
    memcpy(e->raw, buf, sizeof(buf));
    return ti;
}

/* Unpacked sampler state and lookup configuration, per thread */
typedef struct SamplerCache {
    bool valid, c2_valid;
    uint8_t raw[V3D71_SAMPLER_STATE_length];
    uint32_t p2;
    struct V3D71_SAMPLER_STATE ss;
    struct V3D71_TMU_CONFIG_PARAMETER_2 c2;
} SamplerCache;

static __thread SamplerCache sampler_cache;

static void push_result(V3DQPU *q, const Texel *res, bool is_int,
                        uint32_t words, bool out32)
{
    uint32_t *row[4] = { NULL };

    for (unsigned w = 0; w < 4; w++) {
        if (words & (1u << w)) {
            row[w] = v3d_tmu_push(q);
        }
    }
    for (int l = 0; l < V3D_LANES; l++) {
        const Texel *t = &res[l];
        for (unsigned w = 0; w < 4; w++) {
            if (!row[w]) {
                continue;
            }
            if (out32) {
                row[w][l] = t->u[w];
            } else if (w < 2) {
                uint32_t a = t->u[w * 2], b = t->u[w * 2 + 1];
                if (!is_int) {
                    a = v3d_f32_to_f16(v3d_uif(a));
                    b = v3d_f32_to_f16(v3d_uif(b));
                }
                row[w][l] = (a & 0xffff) | (b << 16);
            } else {
                row[w][l] = 0;
            }
        }
    }
}

/* Image store through the texture path (regular op with TMUD data) */
static void tex_store(V3DQPU *q, const TexInfo *ti, const uint32_t *s,
                      uint16_t lanes)
{
    V3DTMUState *t = &q->tmu;
    const TexFormat *f = &ti->fmt;

    /* image stores: cached texels may be stale */
    qatomic_inc(&q->s->mem_epoch);

    if (f->kind == TK_UNSUPPORTED || f->kind == TK_COMPRESSED) {
        return;
    }
    for (int l = 0; l < V3D_LANES; l++) {
        uint8_t buf[16] = { 0 };
        int x = s[l], y = (t->written & V3D_TMU_W_T) ? (int)t->t[l] : 0;
        int z = (t->written & V3D_TMU_W_R) ? (int)t->r[l] :
                (t->written & V3D_TMU_W_I) ? (int)t->i[l] : 0;
        if (!(lanes & (1u << l)) || x < 0 || y < 0 ||
            x >= (int)ti->width || y >= (int)ti->height) {
            continue;
        }
        /* the shader packs the data to the format's bit layout */
        for (unsigned i = 0; i < DIV_ROUND_UP(f->cpp, 4) && i < t->nd; i++) {
            stl_le_p(buf + i * 4, t->d[i][l]);
        }
        v3d_mem_write(q->mem, texel_addr(ti, 0, x, y, z), buf, f->cpp);
    }
}

void v3d_tmu_texture(V3DQPU *q, uint32_t waddr, uint16_t lanes,
                     const uint32_t *s_coord)
{
    V3DTMUState *t = &q->tmu;
    uint32_t p0 = t->ncfg > 0 ? t->cfg[0] : 0;
    uint32_t p1 = t->ncfg > 1 ? t->cfg[1] : 4;
    uint32_t p2 = t->ncfg > 2 ? t->cfg[2] : (15u << 20);
    struct V3D71_TMU_CONFIG_PARAMETER_2 c2;
    const TexInfo *ti;
    Sampler sm;
    Texel res[V3D_LANES];
    bool cube = waddr == V3D_QPU_WADDR_TMUSCM ||
                waddr == V3D_QPU_WADDR_TMUHSCM;
    bool fetch = waddr == V3D_QPU_WADDR_TMUSF ||
                 waddr == V3D_QPU_WADDR_TMUHSF;
    bool exp_lod = waddr == V3D_QPU_WADDR_TMUSLOD ||
                   waddr == V3D_QPU_WADDR_TMUHSLOD;
    bool is_3d = !cube && (t->written & V3D_TMU_W_R);
    uint32_t words;
    bool is_int;
    float u[V3D_LANES], v[V3D_LANES], w[V3D_LANES];
    int layer[V3D_LANES];
    SamplerCache *sc = &sampler_cache;

    if (!sc->c2_valid || sc->p2 != p2) {
        uint8_t b2[4];

        stl_le_p(b2, p2);
        V3D71_TMU_CONFIG_PARAMETER_2_unpack(b2, &sc->c2);
        sc->p2 = p2;
        sc->c2_valid = true;
    }
    c2 = sc->c2;
    memset(&sm, 0, sizeof(sm));
    sm.out32 = p1 & 1;
    sm.unnormalized = p1 & 2;
    if (p1 & ~0x7u) {
        uint8_t buf[V3D71_SAMPLER_STATE_length];
        v3d_mem_read(q->mem, p1 & ~0x7u, buf, sizeof(buf));
        if (!sc->valid || memcmp(sc->raw, buf, sizeof(buf))) {
            V3D71_SAMPLER_STATE_unpack(buf, &sc->ss);
            memcpy(sc->raw, buf, sizeof(buf));
            sc->valid = true;
        }
        sm.ss = sc->ss;
    } else {
        sm.ss.mag_filter_nearest = sm.ss.min_filter_nearest = true;
        sm.ss.mip_filter_nearest = true;
        sm.ss.wrap_s = sm.ss.wrap_t = sm.ss.wrap_r = 1;
        sm.ss.max_level_of_detail = 15.0f;
    }
    ti = load_tex(q, p0 & ~0xfu, is_3d);
    is_int = fmt_is_int(ti);
    sm.srgb = ti->ts.transfer_func == 1 && !sm.ss.srgb_disable && !is_int;
    words = p0 & 0xf;
    if (!words) {
        words = sm.out32 ? 0xf : 0x3;
    }

    if (t->nd > 0) {
        tex_store(q, ti, s_coord, lanes);
        return;
    }

    for (int l = 0; l < V3D_LANES; l++) {
        float s = v3d_uif(s_coord[l]);
        float tt = (t->written & V3D_TMU_W_T) ? v3d_uif(t->t[l]) : 0.0f;
        float r = (t->written & V3D_TMU_W_R) ? v3d_uif(t->r[l]) : 0.0f;
        layer[l] = 0;
        if (t->written & V3D_TMU_W_I) {
            layer[l] = fetch ? (int)t->i[l] : (int)lrintf(v3d_uif(t->i[l]));
        }
        if (cube) {
            layer[l] = layer[l] * 6 + cube_face(s, tt, r, &s, &tt);
            r = 0.0f;
        }
        u[l] = s;
        v[l] = tt;
        w[l] = r;
    }

    unsigned maxl = MIN(ti->ts.max_level, ti->nlevels - 1);
    unsigned basel = MIN(ti->ts.base_level, maxl);
    bool rgba8 = ti->rgba8 && !sm.srgb && !c2.gather_mode &&
                 !(t->written & V3D_TMU_W_DREF) &&
                 sm.ss.wrap_s != 3 && sm.ss.wrap_t != 3;
    float quad_lod = 0.0f;      /* of the quad auto_quad */
    int auto_quad = -1;
    for (int l = 0; l < V3D_LANES; l++) {
        Texel *o = &res[l];
        int ox = c2.offset_s, oy = c2.offset_t, oz = c2.offset_r;

        if (!(lanes & (1u << l))) {
            memset(o, 0, sizeof(*o));   /* nobody reads it */
            continue;
        }

        if (t->written & V3D_TMU_W_OFF) {
            ox += sextract32(t->off[l], 0, 4);
            oy += sextract32(t->off[l], 4, 4);
            oz += sextract32(t->off[l], 8, 4);
        }

        if (fetch) {
            int lod = (t->written & V3D_TMU_W_B) ? (int)t->b[l] : 0;
            unsigned level = MIN(MAX((int)basel + lod, 0), (int)maxl);
            int x = (int32_t)s_coord[l] + ox;
            int y = ((t->written & V3D_TMU_W_T) ? (int32_t)t->t[l] : 0) + oy;
            int z = ti->is_3d ? (int32_t)t->r[l] + oz : layer[l];
            x = MIN(MAX(x, 0), (int)minify(ti->width, level) - 1);
            y = MIN(MAX(y, 0), (int)minify(ti->height, level) - 1);
            fetch_texel(q, ti, level, x, y, MAX(z, 0), o);
            if (sm.srgb) {
                srgb_decode(o);
            }
        } else {
            float sw = ti->width, sh = ti->height;
            float lod;

            if (sm.unnormalized) {
                sw = sh = 1.0f;
            }
            if (exp_lod) {
                lod = v3d_uif(t->b[l]);
            } else if (q->stage == V3D_STAGE_FS && !c2.disable_autolod) {
                int b0 = l & ~3;
                if (auto_quad != b0) {
                    float dsx = (u[b0 + 1] - u[b0]) * sw;
                    float dtx = (v[b0 + 1] - v[b0]) * sh;
                    float dsy = (u[b0 + 2] - u[b0]) * sw;
                    float dty = (v[b0 + 2] - v[b0]) * sh;
                    float rho2 = MAX(dsx * dsx + dtx * dtx,
                                     dsy * dsy + dty * dty);
                    quad_lod = rho2 > 0.0f ? 0.5f * log2f(rho2) : -100.0f;
                    auto_quad = b0;
                }
                lod = quad_lod;
                if (t->written & V3D_TMU_W_B) {
                    lod += v3d_uif(t->b[l]);
                }
            } else {
                lod = (t->written & V3D_TMU_W_B) ? v3d_uif(t->b[l]) : 0.0f;
            }
            lod += sm.ss.fixed_bias;
            lod = MAX(lod, sm.ss.min_level_of_detail);
            lod = MIN(lod, sm.ss.max_level_of_detail);

            bool mag = lod <= 0.0f;
            bool linear = mag ? !sm.ss.mag_filter_nearest
                              : !sm.ss.min_filter_nearest;
            bool has_dref = t->written & V3D_TMU_W_DREF;
            float dref = has_dref ? v3d_uif(t->dref[l]) : 0.0f;
            int gather = c2.gather_mode ? (int)c2.gather_component : -1;
            float flev = MIN(basel + MAX(lod, 0.0f), (float)maxl);
            unsigned l0, l1;
            float frac = 0.0f;

            if (mag || maxl == basel) {
                l0 = l1 = basel;
            } else if (sm.ss.mip_filter_nearest || gather >= 0) {
                l0 = l1 = MIN((unsigned)lrintf(flev), maxl);
            } else {
                l0 = (unsigned)floorf(flev);
                l1 = MIN(l0 + 1, maxl);
                frac = flev - l0;
            }

            Texel ta, tb;
            int passes = (l0 != l1 && frac > 0.0f) ? 2 : 1;
            for (int pass = 0; pass < passes; pass++) {
                unsigned lev = pass ? l1 : l0;
                float lw = minify(ti->width, lev), lh = minify(ti->height, lev);
                float ld = minify(ti->depth, lev);
                float uu = sm.unnormalized ? u[l] : u[l] * lw;
                float vv = sm.unnormalized ? v[l] : v[l] * lh;
                float ww = sm.unnormalized ? w[l] : w[l] * ld;
                if (rgba8) {
                    sample_rgba8(q, ti, &sm, lev, linear, uu + ox, vv + oy,
                                 layer[l], pass ? &tb : &ta);
                    continue;
                }
                sample_level(q, ti, &sm, lev, linear, uu + ox, vv + oy,
                             ww + oz, layer[l], has_dref, dref, gather,
                             pass ? &tb : &ta);
            }
            if (passes == 2 && !is_int) {
                for (int c = 0; c < 4; c++) {
                    o->f[c] = ta.f[c] * (1 - frac) + tb.f[c] * frac;
                }
            } else {
                *o = ta;
            }
            if (has_dref && gather < 0) {
                o->f[1] = o->f[2] = o->f[0];
                o->f[3] = 1.0f;
            }
        }
        if (!c2.gather_mode && ti->swizzled) {
            apply_swizzle(ti, is_int, o);
        }
    }
    push_result(q, res, is_int, words, sm.out32);
    if (q->s->debug & V3D_DBG_TMU) {
        fprintf(stderr, "v3d: tmu tex %08x fmt %u %ux%u lv %u words %x "
                "-> %08x\n", p0 & ~0xfu, ti->ts.texture_type, ti->width,
                ti->height, ti->nlevels, words, res[0].u[0]);
    }
}

/* ------------------------------------------------------------------ */
/*
 * Texture Formatting Unit (TFU): copies with retiling and mipmap
 * generation.  Register layout from Mesa's src/broadcom/common/v3d_tfu.h
 * and v3dx_tfu.c (V3D 7.1).
 */

#define TFU_IOC_DIMTW           (1u << 0)
#define TFU_FMT_RASTER          0
#define TFU_FMT_CONSTANT        2

static uint32_t to_unorm_bits(float f, unsigned bits)
{
    if (!(f > 0.0f)) {
        return 0;
    }
    if (f >= 1.0f) {
        return (1u << bits) - 1;
    }
    return (uint32_t)lrintf(f * (float)((1u << bits) - 1));
}

static int32_t to_snorm_bits(float f, unsigned bits)
{
    float m = (float)((1u << (bits - 1)) - 1);
    f = f < -1.0f ? -1.0f : f > 1.0f ? 1.0f : f;
    return (int32_t)lrintf(f * m);
}

/* Inverse of decode() for the formats the TFU can filter */
static bool encode(const TexInfo *ti, const Texel *t, uint8_t *p)
{
    const TexFormat *f = &ti->fmt;
    uint32_t w;

    switch (f->kind) {
    case TK_UNORM:
    case TK_SNORM:
    case TK_FLOAT:
        for (unsigned c = 0; c < f->nc; c++) {
            uint32_t raw;
            if (f->kind == TK_UNORM) {
                raw = to_unorm_bits(t->f[c], f->bits);
            } else if (f->kind == TK_SNORM) {
                raw = to_snorm_bits(t->f[c], f->bits);
            } else {
                raw = v3d_f32_to_f16(t->f[c]);
            }
            if (f->bits == 8) {
                p[c] = raw;
            } else {
                stw_le_p(p + c * 2, raw);
            }
        }
        return true;
    case TK_SPECIAL:
        break;
    default:
        return false;
    }
    switch (ti->ts.texture_type) {
    case 6:
        w = to_unorm_bits(t->f[2], 5) | to_unorm_bits(t->f[1], 6) << 5 |
            to_unorm_bits(t->f[0], 5) << 11;
        break;
    case 7:
        w = to_unorm_bits(t->f[3], 4) | to_unorm_bits(t->f[2], 4) << 4 |
            to_unorm_bits(t->f[1], 4) << 8 | to_unorm_bits(t->f[0], 4) << 12;
        break;
    case 8:
        w = to_unorm_bits(t->f[3], 1) | to_unorm_bits(t->f[2], 5) << 1 |
            to_unorm_bits(t->f[1], 5) << 6 | to_unorm_bits(t->f[0], 5) << 11;
        break;
    case 9:
        w = to_unorm_bits(t->f[0], 10) | to_unorm_bits(t->f[1], 10) << 10 |
            to_unorm_bits(t->f[2], 10) << 20 | to_unorm_bits(t->f[3], 2) << 30;
        break;
    case 19: {
        uint32_t h[3];
        for (int i = 0; i < 3; i++) {
            h[i] = v3d_f32_to_f16(t->f[i] > 0.0f ? t->f[i] : 0.0f);
        }
        w = ((h[0] >> 4) & 0x7ff) | ((h[1] >> 4) & 0x7ff) << 11 |
            ((h[2] >> 5) & 0x3ff) << 22;
        break;
    }
    default:
        return false;
    }
    if (f->cpp == 2) {
        stw_le_p(p, w);
    } else {
        stl_le_p(p, w);
    }
    return true;
}

static uint32_t tfu_layout(uint32_t fmt)
{
    /* LINEARTILE = 3 ... UIF_XOR = 7 map onto V3D_LAYOUT_* 1..5 */
    return fmt >= 3 ? fmt - 2 : V3D_LAYOUT_RASTER;
}

void v3d_exec_tfu(BCM2712V3DState *s, V3DJob *job)
{
    uint32_t iia = job->r[0], iis = job->r[2], ioc = job->r[4];
    uint32_t ioa = job->r[5], ios = job->r[6], icfg = job->r[11];
    uint32_t w = ios & 0xffff, h = ios >> 16;
    uint32_t ifmt = (icfg >> 23) & 0xf;
    uint32_t otype = (icfg >> 16) & 0x7f;
    uint32_t ofmt = (ioc >> 12) & 0x7;
    uint32_t ostride = ioc >> 16;
    unsigned nummm = (ioc & TFU_IOC_DIMTW) ? (ioc >> 4) & 0xf : 0;
    V3DMem mem;
    V3DQPU *q = g_new0(V3DQPU, 1);
    TexInfo *dst = g_new0(TexInfo, 1);
    TexLevel src;
    uint8_t buf[16];

    v3d_mem_init(&mem, s, job);
    q->s = s;
    q->mem = &mem;

    v3d_dbg(s, V3D_DBG_JOBS, "tfu %ux%u in %08x fmt %u stride %u -> "
            "%08x fmt %u stride %u type %u mips %u\n", w, h, iia, ifmt, iis,
            ioa, ofmt, ostride, otype, nummm);

    /* destination: the texture layout rules with level 0 as given */
    dst->ts.texture_type = otype;
    dst->ts.max_level = nummm;
    dst->fmt = tex_format(otype);
    dst->width = MAX(w, 1);
    dst->height = MAX(h, 1);
    dst->depth = 1;
    dst->base = ioa;
    dst->raster = ofmt == TFU_FMT_RASTER;
    if (tfu_layout(ofmt) >= V3D_LAYOUT_UIF_NO_XOR) {
        uint32_t ubh = 2 * v3d_utile_h(dst->fmt.cpp);
        uint32_t implicit = DIV_ROUND_UP(DIV_ROUND_UP(h, dst->fmt.bh), ubh);
        dst->ts.level_0_is_strictly_uif = true;
        dst->ts.level_0_xor_enable = tfu_layout(ofmt) == V3D_LAYOUT_UIF_XOR;
        dst->ts.level_0_ub_pad = ostride > implicit ? ostride - implicit : 0;
    }
    tex_layout(dst);
    /* level 0 exactly as programmed */
    dst->lv[0].layout = tfu_layout(ofmt);
    if (dst->raster) {
        dst->lv[0].stride = ostride * dst->fmt.cpp;
    }

    /* source */
    memset(&src, 0, sizeof(src));
    src.addr = iia;
    src.layout = tfu_layout(ifmt);
    if (src.layout == V3D_LAYOUT_RASTER) {
        src.stride = iis * dst->fmt.cpp;
    } else {
        src.mb_h = iis;
    }

    uint32_t bw = DIV_ROUND_UP(w, dst->fmt.bw);
    uint32_t bh = DIV_ROUND_UP(h, dst->fmt.bh);
    for (uint32_t y = 0; y < bh; y++) {
        for (uint32_t x = 0; x < bw; x++) {
            if (ifmt == TFU_FMT_CONSTANT) {
                for (int i = 0; i < 4; i++) {
                    stl_le_p(buf + i * 4, job->r[12 + i]);
                }
            } else {
                v3d_mem_read(&mem, iia + v3d_tiled_offset(src.layout,
                             dst->fmt.cpp, x, y, src.stride, src.mb_h),
                             buf, dst->fmt.cpp);
            }
            v3d_mem_write(&mem, texel_addr(dst, 0, x, y, 0), buf,
                          dst->fmt.cpp);
        }
        if (v3d_job_aborted(s, job)) {
            goto out;
        }
    }

    /* mipmap generation with a 2x2 box filter */
    for (unsigned lv = 1; lv <= nummm; lv++) {
        uint32_t lw = minify(w, lv), lh = minify(h, lv);
        qatomic_inc(&s->mem_epoch);     /* level lv - 1 was just written */
        uint32_t pw = minify(w, lv - 1), ph = minify(h, lv - 1);
        for (uint32_t y = 0; y < lh; y++) {
            for (uint32_t x = 0; x < lw; x++) {
                Texel acc = { .f = { 0, 0, 0, 0 } }, t;
                for (int k = 0; k < 4; k++) {
                    uint32_t sx = MIN(x * 2 + (k & 1), pw - 1);
                    uint32_t sy = MIN(y * 2 + (k >> 1), ph - 1);
                    fetch_texel(q, dst, lv - 1, sx, sy, 0, &t);
                    for (int c = 0; c < 4; c++) {
                        acc.f[c] += t.f[c] * 0.25f;
                    }
                }
                memset(buf, 0, sizeof(buf));
                if (!encode(dst, &acc, buf)) {
                    qemu_log_mask(LOG_UNIMP, "v3d: TFU mipmaps for format "
                                  "%u\n", otype);
                    goto out;
                }
                v3d_mem_write(&mem, texel_addr(dst, lv, x, y, 0), buf,
                              dst->fmt.cpp);
            }
        }
    }
out:
    g_free(dst);
    g_free(q);
    v3d_mem_finish(&mem);
}
