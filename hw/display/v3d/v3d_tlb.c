/*
 * Broadcom V3D 7.1 GPU: tile buffer (TLB) loads, stores, clears and
 * colour writes with blending
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The tile buffer keeps colour as floats (normalised and float internal
 * types, quantised to the internal precision) or integers, depth as a
 * float quantised to the internal depth type and 8-bit stencil.  Memory
 * layouts (raster, lineartile, UB-linear, UIF with and without XOR) follow
 * Mesa's src/broadcom/common/v3d_tiling.c.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "v3d_render.h"
#include "v3d_tiling.h"
#include <math.h>

/* ------------------------------------------------------------------ */
/* Memory layouts */

uint32_t v3d_tiled_offset(uint32_t layout, uint32_t cpp, uint32_t x,
                          uint32_t y, uint32_t stride, uint32_t mb_h)
{
    /* the layout maths reduces to shifts when cpp is a constant */
    switch (cpp) {
    case 1:
        return v3d_tiled_offset_cpp(layout, 1, x, y, stride, mb_h);
    case 2:
        return v3d_tiled_offset_cpp(layout, 2, x, y, stride, mb_h);
    case 4:
        return v3d_tiled_offset_cpp(layout, 4, x, y, stride, mb_h);
    case 8:
        return v3d_tiled_offset_cpp(layout, 8, x, y, stride, mb_h);
    default:
        return v3d_tiled_offset_cpp(layout, cpp, x, y, stride, mb_h);
    }
}

/* ------------------------------------------------------------------ */
/* Format helpers */

static inline float unorm(uint32_t v, unsigned bits)
{
    return (float)v / (float)((1u << bits) - 1);
}

static inline uint32_t to_unorm(float f, unsigned bits)
{
    if (!(f > 0.0f)) {
        return 0;
    }
    if (f >= 1.0f) {
        return (1u << bits) - 1;
    }
    return (uint32_t)lrintf(f * (float)((1u << bits) - 1));
}

/* to_unorm(f, 8) for a loop that the compiler can vectorise */
static inline uint32_t to_unorm8(float f)
{
    f = f > 0.0f ? f : 0.0f;
    f = f < 1.0f ? f : 1.0f;
    return (uint32_t)rintf(f * 255.0f);
}

static float srgb_to_linear(float c)
{
    return c <= 0.04045f ? c / 12.92f : powf((c + 0.055f) / 1.055f, 2.4f);
}

static float linear_to_srgb(float c)
{
    if (!(c > 0.0f)) {
        return 0.0f;
    }
    if (c >= 1.0f) {
        return 1.0f;
    }
    return c < 0.0031308f ? c * 12.92f :
           1.055f * powf(c, 1.0f / 2.4f) - 0.055f;
}

static bool type_is_int(uint32_t type)
{
    return type != V3D_IT_8 && type != V3D_IT_16F && type != V3D_IT_32F;
}

/* Quantise a value to what the TLB stores for this render target */
static void rt_quantize(const V3DRTConfig *rt, V3DColor *c)
{
    if (rt->type == V3D_IT_8) {
        for (int i = 0; i < 4; i++) {
            c->f[i] = (float)to_unorm8(c->f[i]) / 255.0f;
        }
        return;
    }
    for (int i = 0; i < 4; i++) {
        switch (rt->type) {
        case V3D_IT_16F: {
            float f = c->f[i];
            if (rt->clamp_norm) {
                f = f > 0.0f ? (f > 1.0f ? 1.0f : f) : 0.0f;
            } else if (rt->clamp_pos) {
                f = f > 0.0f ? f : 0.0f;
            }
            c->f[i] = v3d_f16_to_f32(v3d_f32_to_f16(f));
            break;
        }
        case V3D_IT_32F:
            break;
        case V3D_IT_8I:
        case V3D_IT_16I: {
            int bits = rt->type == V3D_IT_8I ? 8 : 16;
            int32_t v = c->u[i];
            if (rt->clamp_int) {
                int32_t lo = -(1 << (bits - 1)), hi = (1 << (bits - 1)) - 1;
                v = v < lo ? lo : (v > hi ? hi : v);
            } else {
                v = sextract32(v, 0, bits);
            }
            c->u[i] = v;
            break;
        }
        case V3D_IT_8UI:
        case V3D_IT_16UI: {
            int bits = rt->type == V3D_IT_8UI ? 8 : 16;
            uint32_t v = c->u[i], hi = (1u << bits) - 1;
            c->u[i] = rt->clamp_int ? MIN(v, hi) : (v & hi);
            break;
        }
        default:
            break;
        }
    }
}

void v3d_tlb_rt_setup(V3DRTConfig *rt)
{
    uint32_t tc = rt->type;     /* raw Render Target Type Clamp */
    const uint32_t *r = rt->clear_raw;

    rt->clamp_int = rt->clamp_norm = rt->clamp_pos = false;
    switch (tc) {
    case 0:
    case 16:
        rt->type = V3D_IT_8I;
        break;
    case 1:
    case 17:
        rt->type = V3D_IT_16I;
        break;
    case 2:
    case 18:
        rt->type = V3D_IT_32I;
        break;
    case 4:
    case 20:
        rt->type = V3D_IT_8UI;
        break;
    case 5:
    case 21:
        rt->type = V3D_IT_16UI;
        break;
    case 6:
    case 22:
        rt->type = V3D_IT_32UI;
        break;
    case 8:
        rt->type = V3D_IT_8;
        break;
    case 9:
        rt->type = V3D_IT_16F;
        break;
    case 24:
        rt->type = V3D_IT_16F;
        rt->clamp_norm = true;
        break;
    case 25:
    case 26:
    case 27:
        rt->type = V3D_IT_16F;
        rt->clamp_pos = true;
        break;
    default:
        rt->type = V3D_IT_32F;
        break;
    }
    if (tc >= 16 && tc <= 22) {
        rt->clamp_int = true;
    }

    /* Decode the packed internal clear colour */
    V3DColor c;
    switch (rt->type) {
    case V3D_IT_8:
        for (int i = 0; i < 4; i++) {
            c.f[i] = unorm((r[0] >> (i * 8)) & 0xff, 8);
        }
        break;
    case V3D_IT_8I:
        for (int i = 0; i < 4; i++) {
            c.u[i] = (int32_t)(int8_t)(r[0] >> (i * 8));
        }
        break;
    case V3D_IT_8UI:
        for (int i = 0; i < 4; i++) {
            c.u[i] = (r[0] >> (i * 8)) & 0xff;
        }
        break;
    case V3D_IT_16F:
        for (int i = 0; i < 4; i++) {
            c.f[i] = v3d_f16_to_f32(r[i / 2] >> ((i & 1) * 16));
        }
        break;
    case V3D_IT_16I:
        for (int i = 0; i < 4; i++) {
            c.u[i] = (int32_t)(int16_t)(r[i / 2] >> ((i & 1) * 16));
        }
        break;
    case V3D_IT_16UI:
        for (int i = 0; i < 4; i++) {
            c.u[i] = (r[i / 2] >> ((i & 1) * 16)) & 0xffff;
        }
        break;
    default:
        memcpy(c.u, r, sizeof(c.u));
        break;
    }
    memcpy(rt->clear, c.u, sizeof(rt->clear));
}

float v3d_depth_quantize(uint32_t type, float z)
{
    if (type == V3D_DEPTH_32F) {
        return z;
    }
    unsigned bits = type == V3D_DEPTH_16 ? 16 : 24;
    return unorm(to_unorm(z, bits), bits);
}

const float v3d_sample_pos[V3D_MAX_SAMPLES][2] = {
    { 0.375f, 0.125f }, { 0.875f, 0.375f },
    { 0.125f, 0.625f }, { 0.625f, 0.875f },
};

/* Grid entries of the tile buffer in use: rows of gw entries, gh rows */
static void tile_grid(const V3DFrame *f, int *gw, int *gh)
{
    int sc = f->msaa ? 2 : 1;

    *gw = MIN((int)f->tile_w * sc, V3D_TILE_GRID);
    *gh = MIN((int)f->tile_h * sc, V3D_TILE_GRID);
}

static void clear_rt(V3DTile *t, const V3DFrame *f, unsigned rt)
{
    V3DColor c;
    int gw, gh;

    if (t->clean & V3D_CLEAN_RT(rt)) {
        return;
    }
    t->clean |= V3D_CLEAN_RT(rt);
    memcpy(c.u, f->rt[rt].clear, sizeof(c.u));
    tile_grid(f, &gw, &gh);
    for (int y = 0; y < gh; y++) {
        V3DColor *row = &t->color[rt][y * V3D_TILE_GRID];
        for (int x = 0; x < gw; x++) {
            row[x] = c;
        }
    }
}

void v3d_tlb_clear(V3DTile *t, const V3DFrame *f, bool color, bool zs)
{
    int gw, gh;

    tile_grid(f, &gw, &gh);
    if (color) {
        for (unsigned rt = 0; rt < f->num_rts && rt < V3D_MAX_RT; rt++) {
            clear_rt(t, f, rt);
        }
    }
    if (zs && !(t->clean & V3D_CLEAN_ZS)) {
        float z = v3d_depth_quantize(f->depth_type, f->z_clear);

        t->clean |= V3D_CLEAN_ZS;
        for (int y = 0; y < gh; y++) {
            for (int x = 0; x < gw; x++) {
                t->z[y * V3D_TILE_GRID + x] = z;
            }
            memset(&t->st[y * V3D_TILE_GRID], f->s_clear, gw);
        }
    }
}

/* Copy the tile buffer contents the frame uses */
void v3d_tlb_copy(V3DTile *dst, const V3DTile *src, const V3DFrame *f)
{
    /* clean in both: the same contents */
    uint32_t same = dst->clean & src->clean;
    int gw, gh;

    tile_grid(f, &gw, &gh);
    dst->x0 = src->x0;
    dst->y0 = src->y0;
    for (unsigned rt = 0; rt < f->num_rts && rt < V3D_MAX_RT; rt++) {
        if (same & V3D_CLEAN_RT(rt)) {
            continue;
        }
        for (int y = 0; y < gh; y++) {
            unsigned o = y * V3D_TILE_GRID;
            memcpy(&dst->color[rt][o], &src->color[rt][o],
                   gw * sizeof(V3DColor));
        }
    }
    if (!(same & V3D_CLEAN_ZS)) {
        for (int y = 0; y < gh; y++) {
            unsigned o = y * V3D_TILE_GRID;
            memcpy(&dst->z[o], &src->z[o], gw * sizeof(float));
            memcpy(&dst->st[o], &src->st[o], gw);
        }
    }
    dst->clean = src->clean;
}

/* Output image formats */
enum {
    OF_SRGB8_ALPHA8 = 0, OF_SRGB = 1, OF_RGB10_A2UI = 2, OF_RGB10_A2 = 3,
    OF_ABGR1555 = 4, OF_ABGR1555_AM = 5, OF_ABGR4444 = 6, OF_BGR565 = 7,
    OF_R11G11B10F = 8, OF_RGBA32F = 9, OF_RG32F = 10, OF_R32F = 11,
    OF_RGBA32I = 12, OF_RG32I = 13, OF_R32I = 14, OF_RGBA32UI = 15,
    OF_RG32UI = 16, OF_R32UI = 17, OF_RGBA16F = 18, OF_RG16F = 19,
    OF_R16F = 20, OF_RGBA16I = 21, OF_RG16I = 22, OF_R16I = 23,
    OF_RGBA16UI = 24, OF_RG16UI = 25, OF_R16UI = 26, OF_RGBA8 = 27,
    OF_RGB8 = 28, OF_RG8 = 29, OF_R8 = 30, OF_RGBA8I = 31, OF_RG8I = 32,
    OF_R8I = 33, OF_RGBA8UI = 34, OF_RG8UI = 35, OF_R8UI = 36,
    OF_D32F = 40, OF_D24 = 41, OF_D16 = 42, OF_D24S8 = 43, OF_S8 = 44,
    OF_RGBA5551 = 45,
};

static uint32_t of_cpp(uint32_t fmt)
{
    switch (fmt) {
    case OF_RGBA32F: case OF_RGBA32I: case OF_RGBA32UI:
        return 16;
    case OF_RG32F: case OF_RG32I: case OF_RG32UI:
    case OF_RGBA16F: case OF_RGBA16I: case OF_RGBA16UI:
        return 8;
    case OF_ABGR1555: case OF_ABGR1555_AM: case OF_ABGR4444: case OF_BGR565:
    case OF_RG16F: case OF_R16F: case OF_RG16I: case OF_R16I:
    case OF_RG16UI: case OF_R16UI: case OF_RG8: case OF_RG8I: case OF_RG8UI:
    case OF_D16: case OF_RGBA5551:
        return 2;
    case OF_R8: case OF_R8I: case OF_R8UI: case OF_S8:
        return 1;
    case OF_RGB8:
        return 3;
    default:
        return 4;
    }
}

/* Pack a TLB colour into memory format bytes */
static void color_encode(uint32_t fmt, const V3DColor *c, bool is_int,
                         uint8_t *out)
{
    const float *f = c->f;
    const uint32_t *u = c->u;
    uint32_t w = 0;
    float ff[4];

    if (is_int) {
        for (int i = 0; i < 4; i++) {
            ff[i] = (float)(int32_t)u[i];
        }
        f = ff;
    }
    switch (fmt) {
    case OF_SRGB8_ALPHA8:
    case OF_SRGB:
        for (int i = 0; i < 4; i++) {
            out[i] = to_unorm(i < 3 ? linear_to_srgb(f[i]) : f[i], 8);
        }
        return;
    case OF_RGBA8:
    case OF_RGB8:
    case OF_RG8:
    case OF_R8:
        for (unsigned i = 0; i < of_cpp(fmt); i++) {
            out[i] = to_unorm(f[i], 8);
        }
        return;
    case OF_RGB10_A2:
        w = to_unorm(f[0], 10) | to_unorm(f[1], 10) << 10 |
            to_unorm(f[2], 10) << 20 | to_unorm(f[3], 2) << 30;
        break;
    case OF_RGB10_A2UI:
        w = (u[0] & 0x3ff) | (u[1] & 0x3ff) << 10 | (u[2] & 0x3ff) << 20 |
            (u[3] & 3) << 30;
        break;
    case OF_ABGR1555:
    case OF_ABGR1555_AM:
        w = to_unorm(f[3], 1) | to_unorm(f[2], 5) << 1 |
            to_unorm(f[1], 5) << 6 | to_unorm(f[0], 5) << 11;
        break;
    case OF_RGBA5551:
        w = to_unorm(f[0], 5) | to_unorm(f[1], 5) << 5 |
            to_unorm(f[2], 5) << 10 | to_unorm(f[3], 1) << 15;
        break;
    case OF_ABGR4444:
        w = to_unorm(f[3], 4) | to_unorm(f[2], 4) << 4 |
            to_unorm(f[1], 4) << 8 | to_unorm(f[0], 4) << 12;
        break;
    case OF_BGR565:
        w = to_unorm(f[2], 5) | to_unorm(f[1], 6) << 5 |
            to_unorm(f[0], 5) << 11;
        break;
    case OF_R11G11B10F: {
        /* via half floats */
        uint32_t h[3];
        for (int i = 0; i < 3; i++) {
            h[i] = v3d_f32_to_f16(f[i] > 0.0f ? f[i] : 0.0f);
        }
        w = ((h[0] >> 4) & 0x7ff) | ((h[1] >> 4) & 0x7ff) << 11 |
            ((h[2] >> 5) & 0x3ff) << 22;
        break;
    }
    case OF_RGBA32F: case OF_RG32F: case OF_R32F:
    case OF_RGBA32I: case OF_RG32I: case OF_R32I:
    case OF_RGBA32UI: case OF_RG32UI: case OF_R32UI:
        for (unsigned i = 0; i < of_cpp(fmt) / 4; i++) {
            stl_le_p(out + i * 4, u[i]);
        }
        return;
    case OF_RGBA16F: case OF_RG16F: case OF_R16F:
        for (unsigned i = 0; i < of_cpp(fmt) / 2; i++) {
            stw_le_p(out + i * 2, v3d_f32_to_f16(f[i]));
        }
        return;
    case OF_RGBA16I: case OF_RG16I: case OF_R16I:
    case OF_RGBA16UI: case OF_RG16UI: case OF_R16UI:
        for (unsigned i = 0; i < of_cpp(fmt) / 2; i++) {
            stw_le_p(out + i * 2, u[i]);
        }
        return;
    case OF_RGBA8I: case OF_RG8I: case OF_R8I:
    case OF_RGBA8UI: case OF_RG8UI: case OF_R8UI:
        for (unsigned i = 0; i < of_cpp(fmt); i++) {
            out[i] = u[i];
        }
        return;
    default:
        w = 0;
        break;
    }
    if (of_cpp(fmt) == 2) {
        stw_le_p(out, w);
    } else {
        stl_le_p(out, w);
    }
}

static void color_decode(uint32_t fmt, const uint8_t *in, V3DColor *c,
                         bool is_int)
{
    uint32_t w = of_cpp(fmt) == 2 ? lduw_le_p(in) :
                 of_cpp(fmt) == 1 ? in[0] : ldl_le_p(in);
    float *f = c->f;
    uint32_t *u = c->u;

    f[0] = f[1] = f[2] = 0.0f;
    f[3] = 1.0f;
    switch (fmt) {
    case OF_SRGB8_ALPHA8:
    case OF_SRGB:
        for (int i = 0; i < 4; i++) {
            f[i] = unorm(in[i], 8);
            if (i < 3) {
                f[i] = srgb_to_linear(f[i]);
            }
        }
        break;
    case OF_RGBA8: case OF_RGB8: case OF_RG8: case OF_R8:
        for (unsigned i = 0; i < of_cpp(fmt); i++) {
            f[i] = unorm(in[i], 8);
        }
        break;
    case OF_RGB10_A2:
        f[0] = unorm(w & 0x3ff, 10);
        f[1] = unorm((w >> 10) & 0x3ff, 10);
        f[2] = unorm((w >> 20) & 0x3ff, 10);
        f[3] = unorm(w >> 30, 2);
        break;
    case OF_RGB10_A2UI:
        u[0] = w & 0x3ff;
        u[1] = (w >> 10) & 0x3ff;
        u[2] = (w >> 20) & 0x3ff;
        u[3] = w >> 30;
        return;
    case OF_ABGR1555:
    case OF_ABGR1555_AM:
        f[3] = w & 1;
        f[2] = unorm((w >> 1) & 31, 5);
        f[1] = unorm((w >> 6) & 31, 5);
        f[0] = unorm((w >> 11) & 31, 5);
        break;
    case OF_RGBA5551:
        f[0] = unorm(w & 31, 5);
        f[1] = unorm((w >> 5) & 31, 5);
        f[2] = unorm((w >> 10) & 31, 5);
        f[3] = (w >> 15) & 1;
        break;
    case OF_ABGR4444:
        f[3] = unorm(w & 15, 4);
        f[2] = unorm((w >> 4) & 15, 4);
        f[1] = unorm((w >> 8) & 15, 4);
        f[0] = unorm((w >> 12) & 15, 4);
        break;
    case OF_BGR565:
        f[2] = unorm(w & 31, 5);
        f[1] = unorm((w >> 5) & 63, 6);
        f[0] = unorm((w >> 11) & 31, 5);
        break;
    case OF_R11G11B10F:
        f[0] = v3d_f16_to_f32((w & 0x7ff) << 4);
        f[1] = v3d_f16_to_f32(((w >> 11) & 0x7ff) << 4);
        f[2] = v3d_f16_to_f32(((w >> 22) & 0x3ff) << 5);
        break;
    case OF_RGBA32F: case OF_RG32F: case OF_R32F:
    case OF_RGBA32I: case OF_RG32I: case OF_R32I:
    case OF_RGBA32UI: case OF_RG32UI: case OF_R32UI:
        if (is_int) {
            u[0] = u[1] = u[2] = 0;
            u[3] = 1;
        }
        for (unsigned i = 0; i < of_cpp(fmt) / 4; i++) {
            u[i] = ldl_le_p(in + i * 4);
        }
        return;
    case OF_RGBA16F: case OF_RG16F: case OF_R16F:
        for (unsigned i = 0; i < of_cpp(fmt) / 2; i++) {
            f[i] = v3d_f16_to_f32(lduw_le_p(in + i * 2));
        }
        break;
    case OF_RGBA16I: case OF_RG16I: case OF_R16I:
        u[0] = u[1] = u[2] = 0;
        u[3] = 1;
        for (unsigned i = 0; i < of_cpp(fmt) / 2; i++) {
            u[i] = (int32_t)(int16_t)lduw_le_p(in + i * 2);
        }
        return;
    case OF_RGBA16UI: case OF_RG16UI: case OF_R16UI:
        u[0] = u[1] = u[2] = 0;
        u[3] = 1;
        for (unsigned i = 0; i < of_cpp(fmt) / 2; i++) {
            u[i] = lduw_le_p(in + i * 2);
        }
        return;
    case OF_RGBA8I: case OF_RG8I: case OF_R8I:
        u[0] = u[1] = u[2] = 0;
        u[3] = 1;
        for (unsigned i = 0; i < of_cpp(fmt); i++) {
            u[i] = (int32_t)(int8_t)in[i];
        }
        return;
    case OF_RGBA8UI: case OF_RG8UI: case OF_R8UI:
        u[0] = u[1] = u[2] = 0;
        u[3] = 1;
        for (unsigned i = 0; i < of_cpp(fmt); i++) {
            u[i] = in[i];
        }
        return;
    default:
        break;
    }
    if (is_int) {
        for (int i = 0; i < 4; i++) {
            u[i] = (uint32_t)(int32_t)f[i];
        }
    }
}

/* Common walk over the pixels of the tile for a load or store */
typedef struct TileXfer {
    uint32_t buffer, layout, fmt, addr, stride_or_ub, height;
    bool rb_swap, reverse, flip_y, clear_after, force_a1;
    uint8_t decimate;           /* V3D_DECIMATE_MODE_* */
} TileXfer;

static void xfer_unpack(const uint8_t *p, TileXfer *x, bool store)
{
    if (store) {
        struct V3D71_STORE_TILE_BUFFER_GENERAL st;
        V3D71_STORE_TILE_BUFFER_GENERAL_unpack(p, &st);
        x->buffer = st.buffer_to_store;
        x->layout = st.memory_format;
        x->fmt = st.output_image_format;
        x->addr = st.address;
        x->stride_or_ub = st.height_in_ub_or_stride;
        x->height = st.height;
        x->rb_swap = st.r_b_swap;
        x->reverse = st.channel_reverse;
        x->flip_y = st.flip_y;
        x->clear_after = st.clear_buffer_being_stored;
        x->force_a1 = false;
        x->decimate = st.decimate_mode;
    } else {
        struct V3D71_LOAD_TILE_BUFFER_GENERAL ld;
        V3D71_LOAD_TILE_BUFFER_GENERAL_unpack(p, &ld);
        x->buffer = ld.buffer_to_load;
        x->layout = ld.memory_format;
        x->fmt = ld.input_image_format;
        x->addr = ld.address;
        x->stride_or_ub = ld.height_in_ub_or_stride;
        x->height = ld.height;
        x->rb_swap = ld.r_b_swap;
        x->reverse = ld.channel_reverse;
        x->flip_y = ld.flip_y;
        x->clear_after = false;
        x->force_a1 = ld.force_alpha_1;
        x->decimate = ld.decimate_mode;
    }
}

/*
 * Move one pixel (tile buffer index idx) to or from memory: wp is where a
 * store writes its cpp bytes, rp where a load (or a read-modify-write
 * store) reads them.  A store may pass the colour to write in rc (a
 * multisample resolve).
 */
static void xfer_pixel(V3DTile *t, const V3DFrame *f, const TileXfer *xp,
                       bool store, int idx, uint8_t *wp, const uint8_t *rp,
                       uint32_t cpp, const V3DColor *rc)
{
    uint8_t buf[16];

    if (xp->buffer < V3D_MAX_RT) {
        const V3DRTConfig *rt = &f->rt[xp->buffer];
        bool is_int = type_is_int(rt->type);
        V3DColor c;
        if (store) {
            c = rc ? *rc : t->color[xp->buffer][idx];
            if (xp->rb_swap) {
                uint32_t tmp = c.u[0];
                c.u[0] = c.u[2];
                c.u[2] = tmp;
            }
            color_encode(xp->fmt, &c, is_int, buf);
            memcpy(wp, buf, cpp);
        } else {
            memcpy(buf, rp, cpp);
            color_decode(xp->fmt, buf, &c, is_int);
            if (xp->rb_swap) {
                uint32_t tmp = c.u[0];
                c.u[0] = c.u[2];
                c.u[2] = tmp;
            }
            if (xp->force_a1) {
                if (is_int) {
                    c.u[3] = 1;
                } else {
                    c.f[3] = 1.0f;
                }
            }
            rt_quantize(rt, &c);
            t->color[xp->buffer][idx] = c;
        }
        return;
    }

    /* depth / stencil */
    bool do_z = xp->buffer == 9 || xp->buffer == 11;
    bool do_s = xp->buffer == 10 || xp->buffer == 11;
    if (store) {
        uint32_t v;
        switch (xp->fmt) {
        case OF_D32F:
            if (do_z) {
                v = v3d_fui(t->z[idx]);
                memcpy(wp, &v, 4);
            }
            break;
        case OF_D16:
            if (do_z) {
                uint16_t hv = to_unorm(t->z[idx], 16);
                memcpy(wp, &hv, 2);
            }
            break;
        case OF_S8:
            if (do_s) {
                *wp = t->st[idx];
            }
            break;
        default:        /* d24s8, d24 */
            v = (do_z && do_s) ? 0 : ldl_le_p(rp);
            if (do_z) {
                v = (v & 0xff) | to_unorm(t->z[idx], 24) << 8;
            }
            if (do_s) {
                v = (v & ~0xffu) | t->st[idx];
            }
            stl_le_p(wp, v);
            break;
        }
    } else {
        switch (xp->fmt) {
        case OF_D32F:
            if (do_z) {
                t->z[idx] = v3d_depth_quantize(f->depth_type,
                                               v3d_uif(ldl_le_p(rp)));
            }
            break;
        case OF_D16: {
            uint16_t hv;
            memcpy(&hv, rp, 2);
            if (do_z) {
                t->z[idx] = v3d_depth_quantize(f->depth_type,
                                unorm(le16_to_cpu(hv), 16));
            }
            break;
        }
        case OF_S8:
            if (do_s) {
                t->st[idx] = *rp;
            }
            break;
        default: {
            uint32_t v = ldl_le_p(rp);
            if (do_z) {
                t->z[idx] = v3d_depth_quantize(f->depth_type,
                                               unorm(v >> 8, 24));
            }
            if (do_s) {
                t->st[idx] = v;
            }
            break;
        }
        }
    }
}

/* The guest page a load or store is working on, mapped once */
typedef struct XferPage {
    uint32_t page;              /* va >> 12, UINT32_MAX when none */
    uint8_t *w;                 /* stores write here */
    const uint8_t *r;           /* loads (and depth stores) read here */
} XferPage;

/* Move one pixel to or from va */
static void xfer_va(V3DMem *mem, V3DTile *t, const V3DFrame *f,
                    const TileXfer *x, bool store, int idx, uint32_t va,
                    uint32_t cpp, const V3DColor *rc, XferPage *pg)
{
    uint32_t off = va & 0xfff;
    bool reads = !store || x->buffer >= V3D_MAX_RT;

    if (off + cpp > 4096) {
        /* straddles two pages */
        uint8_t b[16];
        if (reads) {
            v3d_mem_read(mem, va, b, cpp);
        }
        xfer_pixel(t, f, x, store, idx, b, b, cpp, rc);
        if (store) {
            v3d_mem_write(mem, va, b, cpp);
        }
        return;
    }
    if (pg->page != va >> 12) {
        pg->page = va >> 12;
        pg->w = store ? v3d_mem_page(mem, va & ~0xfffu, true) : NULL;
        pg->r = reads ? v3d_mem_page(mem, va & ~0xfffu, false) : NULL;
    }
    xfer_pixel(t, f, x, store, idx, pg->w ? pg->w + off : NULL,
               pg->r ? pg->r + off : NULL, cpp, rc);
}

/* Ways to move the rows of a utile other than pixel by pixel */
typedef struct UtileXfer {
    enum {
        UX_PIXELS,              /* xfer_pixel() for each */
        UX_FILL,                /* store of a cleared colour buffer */
        UX_STORE_RGBA8,         /* float colours to 8-bit unorm */
        UX_LOAD_RGBA8,          /* 8-bit unorm to an 8-bit buffer */
    } kind;
    uint8_t fill[16];
} UtileXfer;

static void utile_setup(UtileXfer *u, V3DTile *t, const V3DFrame *f,
                        const TileXfer *x, bool store, uint32_t cpp)
{
    u->kind = UX_PIXELS;
    if (x->buffer >= V3D_MAX_RT) {
        return;
    }
    if (store && (t->clean & V3D_CLEAN_RT(x->buffer))) {
        xfer_pixel(t, f, x, true, 0, u->fill, NULL, cpp, NULL);
        u->kind = UX_FILL;
    } else if (x->fmt == OF_RGBA8) {
        uint8_t type = f->rt[x->buffer].type;
        if (store && !type_is_int(type)) {
            u->kind = UX_STORE_RGBA8;
        } else if (!store && type == V3D_IT_8) {
            u->kind = UX_LOAD_RGBA8;
        }
    }
}

/* Move n pixels of a utile row between p and tile buffer index idx on */
static void utile_row(const UtileXfer *u, V3DTile *t, const TileXfer *x,
                      uint8_t *p, int idx, unsigned n, uint32_t cpp)
{
    V3DColor *c = &t->color[x->buffer][idx];
    /* the channels that byte 0 and byte 2 hold */
    unsigned c0 = x->rb_swap ? 2 : 0, c2 = 2 - c0;

    switch (u->kind) {
    case UX_FILL:
        for (unsigned i = 0; i < n; i++) {
            memcpy(p + i * cpp, u->fill, cpp);
        }
        break;
    case UX_STORE_RGBA8:
        for (unsigned i = 0; i < n; i++) {
            stl_le_p(p + i * 4, to_unorm8(c[i].f[c0]) |
                                to_unorm8(c[i].f[1]) << 8 |
                                to_unorm8(c[i].f[c2]) << 16 |
                                to_unorm8(c[i].f[3]) << 24);
        }
        break;
    case UX_LOAD_RGBA8:
        for (unsigned i = 0; i < n; i++) {
            uint32_t v = ldl_le_p(p + i * 4);
            c[i].f[c0] = (float)(v & 0xff) / 255.0f;
            c[i].f[1] = (float)((v >> 8) & 0xff) / 255.0f;
            c[i].f[c2] = (float)((v >> 16) & 0xff) / 255.0f;
            c[i].f[3] = x->force_a1 ? 1.0f : (float)(v >> 24) / 255.0f;
        }
        break;
    default:
        g_assert_not_reached();
    }
}

static void tlb_xfer(V3DMem *mem, V3DTile *t, const V3DFrame *f,
                     const uint8_t *packet, bool store)
{
    TileXfer x;
    XferPage pg = { .page = UINT32_MAX };
    uint32_t cpp, stride = 0, mb_h = 0;
    uint32_t w = MIN(f->tile_w, f->width > (uint32_t)t->x0 ?
                     f->width - t->x0 : 0);
    uint32_t h = MIN(f->tile_h, f->height > (uint32_t)t->y0 ?
                     f->height - t->y0 : 0);

    xfer_unpack(packet, &x, store);
    if (x.buffer == 8) {        /* NONE */
        return;
    }
    if (x.buffer == 10 && x.fmt != OF_S8 && x.fmt != OF_D24S8) {
        x.fmt = OF_S8;
    }
    cpp = of_cpp(x.fmt);
    if (!store) {
        t->clean &= x.buffer < V3D_MAX_RT ? ~V3D_CLEAN_RT(x.buffer) :
                                            ~V3D_CLEAN_ZS;
    }
    if (x.layout == V3D_LAYOUT_RASTER) {
        stride = x.stride_or_ub;
    } else {
        mb_h = x.stride_or_ub;
    }

    if (!f->msaa && x.decimate != V3D_DECIMATE_MODE_ALL_SAMPLES &&
        !(x.flip_y && x.height) && x.layout != V3D_LAYOUT_RASTER) {
        /*
         * One sample per pixel in a tiled image: go through it a utile at
         * a time, the pixels of a utile follow each other in memory.
         */
        uint32_t uw = v3d_utile_w(cpp), uh = v3d_utile_h(cpp);
        UtileXfer u;

        utile_setup(&u, t, f, &x, store, cpp);
        for (uint32_t by = 0; by < h; by += uh) {
            for (uint32_t bx = 0; bx < w; bx += uw) {
                uint32_t base = x.addr +
                    v3d_tiled_offset(x.layout, cpp, t->x0 + bx, t->y0 + by,
                                     stride, mb_h);
                if (u.kind != UX_PIXELS && !(base & 63)) {
                    uint8_t *p = v3d_mem_page(mem, base, store);
                    unsigned nx = MIN(uw, w - bx), ny = MIN(uh, h - by);

                    for (unsigned y = 0; y < ny; y++) {
                        utile_row(&u, t, &x, p + y * uw * cpp,
                                  (by + y) * V3D_TILE_GRID + bx, nx, cpp);
                    }
                    continue;
                }
                for (uint32_t py = by; py < MIN(by + uh, h); py++) {
                    for (uint32_t px = bx; px < MIN(bx + uw, w); px++) {
                        uint32_t off = v3d_utile_off(cpp, px - bx, py - by);

                        xfer_va(mem, t, f, &x, store, py * V3D_TILE_GRID + px,
                                base + off, cpp, NULL, &pg);
                    }
                }
            }
        }
        goto done;
    }
    if (!f->msaa && x.decimate != V3D_DECIMATE_MODE_ALL_SAMPLES &&
        x.layout == V3D_LAYOUT_RASTER) {
        /* the same for a raster image: up to the end of a page at a time */
        UtileXfer u;

        utile_setup(&u, t, f, &x, store, cpp);
        for (uint32_t py = 0; py < h; py++) {
            uint32_t my = t->y0 + py;
            uint32_t va, px = 0;

            if (x.flip_y && x.height) {
                my = x.height - 1 - my;
            }
            va = x.addr + my * stride + t->x0 * cpp;
            while (px < w) {
                unsigned n = MIN((4096 - (va & 0xfff)) / cpp, w - px);
                int idx = py * V3D_TILE_GRID + px;

                if (u.kind != UX_PIXELS && n) {
                    utile_row(&u, t, &x, v3d_mem_page(mem, va, store), idx, n,
                              cpp);
                } else {
                    n = 1;
                    xfer_va(mem, t, f, &x, store, idx, va, cpp, NULL, &pg);
                }
                px += n;
                va += n * cpp;
            }
        }
        goto done;
    }

    for (uint32_t py = 0; py < h; py++) {
        for (uint32_t px = 0; px < w; px++) {
            uint32_t mx = t->x0 + px, my = t->y0 + py;
            unsigned ns = 1, sc = 1;
            V3DColor avg, *rc = NULL;

            if (x.decimate == V3D_DECIMATE_MODE_ALL_SAMPLES) {
                /* each pixel is a 2x2 block of samples in memory */
                ns = V3D_MAX_SAMPLES;
                sc = 2;
            } else if (f->msaa && store && x.buffer < V3D_MAX_RT &&
                       x.decimate == V3D_DECIMATE_MODE_4X &&
                       !type_is_int(f->rt[x.buffer].type)) {
                /* resolve: the average of the four samples */
                memset(&avg, 0, sizeof(avg));
                for (int s = 0; s < V3D_MAX_SAMPLES; s++) {
                    const V3DColor *c =
                        &t->color[x.buffer][v3d_tile_idx(f, px, py, s)];
                    for (int i = 0; i < 4; i++) {
                        avg.f[i] += c->f[i] * 0.25f;
                    }
                }
                rc = &avg;
            }
            for (unsigned s = 0; s < ns; s++) {
                /*
                 * Without MSAA in the tile buffer a 4x image gets the pixel
                 * in all its samples, and loads take sample 0.
                 */
                int idx = v3d_tile_idx(f, px, py, f->msaa ? s : 0);
                uint32_t xx = mx * sc + (s & 1);
                uint32_t y = my * sc + (s >> 1);
                if (!store && !f->msaa && s) {
                    break;
                }
                if (x.flip_y && x.height) {
                    y = x.height - 1 - y;
                }
                xfer_va(mem, t, f, &x, store, idx,
                        x.addr + v3d_tiled_offset(x.layout, cpp, xx, y,
                                                  stride, mb_h), cpp, rc,
                        &pg);
            }
            if (!store && f->msaa && ns == 1) {
                /* a single-sampled image fills all samples */
                int i0 = v3d_tile_idx(f, px, py, 0);
                for (int s = 1; s < V3D_MAX_SAMPLES; s++) {
                    int i = v3d_tile_idx(f, px, py, s);
                    if (x.buffer < V3D_MAX_RT) {
                        t->color[x.buffer][i] = t->color[x.buffer][i0];
                    } else {
                        t->z[i] = t->z[i0];
                        t->st[i] = t->st[i0];
                    }
                }
            }
        }
    }

done:
    if (store && x.clear_after) {
        if (x.buffer < V3D_MAX_RT) {
            clear_rt(t, f, x.buffer);
        } else {
            v3d_tlb_clear(t, f, false, true);
        }
    }
}

void v3d_tlb_load(V3DMem *mem, V3DTile *t, const V3DFrame *f,
                  const uint8_t *packet)
{
    tlb_xfer(mem, t, f, packet, false);
}

void v3d_tlb_store(V3DMem *mem, V3DTile *t, const V3DFrame *f,
                   const uint8_t *packet)
{
    tlb_xfer(mem, t, f, packet, true);
}

/* ------------------------------------------------------------------ */
/* Colour writes */

static float blend_factor(uint32_t fac, int ch, const float *s,
                          const float *d, const float *k)
{
    switch (fac) {
    case 0:
        return 0.0f;
    case 1:
        return 1.0f;
    case 2:
        return s[ch];
    case 3:
        return 1.0f - s[ch];
    case 4:
        return d[ch];
    case 5:
        return 1.0f - d[ch];
    case 6:
        return s[3];
    case 7:
        return 1.0f - s[3];
    case 8:
        return d[3];
    case 9:
        return 1.0f - d[3];
    case 10:
        return k[ch];
    case 11:
        return 1.0f - k[ch];
    case 12:
        return k[3];
    case 13:
        return 1.0f - k[3];
    case 14:
        return ch == 3 ? 1.0f : MIN(s[3], 1.0f - d[3]);
    default:
        return 0.0f;
    }
}

static float blend_op(uint32_t mode, float s, float fs, float d, float fd)
{
    switch (mode) {
    case 0:
        return s * fs + d * fd;
    case 1:
        return s * fs - d * fd;
    case 2:
        return d * fd - s * fs;
    case 3:
        return MIN(s, d);
    case 4:
        return MAX(s, d);
    case 5:
        return s * d;
    case 6:
        return s + d - s * d;
    case 7:
        return MIN(s, d);
    case 8:
        return MAX(s, d);
    default:
        return s;
    }
}

void v3d_tlb_color_write(V3DTile *t, const V3DFrame *f,
                         const V3DDrawState *st, int rt, int idx,
                         const V3DColor *src, bool src_is_f32)
{
    const V3DRTConfig *cfg = &f->rt[rt];
    V3DColor *dst = &t->color[rt][idx];
    V3DColor res = *src;
    uint32_t wmask = (st->color_mask >> (rt * 4)) & 0xf;
    bool is_int = type_is_int(cfg->type);

    t->clean &= ~V3D_CLEAN_RT(rt);

    if (!is_int && (st->cfg & (1u << 27)) && (st->blend_enables & (1u << rt))) {
        const V3DBlendCfg *b = &st->blend[rt];
        float s[4], d[4];
        for (int i = 0; i < 4; i++) {
            s[i] = src->f[i];
            d[i] = dst->f[i];
            if (cfg->type == V3D_IT_8 || cfg->clamp_norm) {
                s[i] = s[i] > 0.0f ? (s[i] > 1.0f ? 1.0f : s[i]) : 0.0f;
            }
        }
        for (int i = 0; i < 4; i++) {
            bool a = i == 3;
            uint32_t mode = a ? b->amode : b->cmode;
            float fs = blend_factor(a ? b->asrc : b->csrc, i, s, d,
                                    st->blend_color);
            float fd = blend_factor(a ? b->adst : b->cdst, i, s, d,
                                    st->blend_color);
            res.f[i] = blend_op(mode, s[i], fs, d[i], fd);
        }
    }
    rt_quantize(cfg, &res);
    for (int i = 0; i < 4; i++) {
        if (!(wmask & (1u << i))) {
            dst->u[i] = res.u[i];
        }
    }
}
