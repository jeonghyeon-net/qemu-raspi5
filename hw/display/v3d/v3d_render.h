/*
 * Broadcom V3D 7.1 GPU: binning/rendering pipeline internals
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_DISPLAY_V3D_RENDER_H
#define HW_DISPLAY_V3D_RENDER_H

#include "v3d_qpu.h"

#define V3D_MAX_RT          8
#define V3D_MAX_TILE_DIM    64
#define V3D_TILE_PIXELS     (V3D_MAX_TILE_DIM * V3D_MAX_TILE_DIM)
#define V3D_MAX_VARYINGS    128

/* Internal types (V3D_INTERNAL_TYPE_*) */
enum {
    V3D_IT_8I = 0, V3D_IT_8UI = 1, V3D_IT_8 = 2,
    V3D_IT_16I = 4, V3D_IT_16UI = 5, V3D_IT_16F = 6,
    V3D_IT_32I = 8, V3D_IT_32UI = 9, V3D_IT_32F = 10,
};

/* Depth internal types */
enum { V3D_DEPTH_32F = 0, V3D_DEPTH_24 = 1, V3D_DEPTH_16 = 2 };

typedef struct V3DRTConfig {
    bool used;
    uint8_t type;               /* V3D_IT_* */
    bool clamp_int;             /* clamp to the integer range */
    bool clamp_norm;            /* f16 clamped to [0, 1] */
    bool clamp_pos;             /* f16 clamped to [0, inf] */
    uint8_t bpp;                /* 0: 32, 1: 64, 2: 128 */
    uint32_t clear_raw[4];      /* packed internal clear colour */
    uint32_t clear[4];          /* clear colour as TLB values */
} V3DRTConfig;

/* A TLB colour sample: floats for normalised/float types, else integers */
typedef union V3DColor {
    float f[4];
    uint32_t u[4];
} V3DColor;

/*
 * The tile buffer is a grid of samples with a fixed row stride.  Without
 * multisampling a grid entry is a pixel; in 4x MSAA mode (tiles are at most
 * half as large) sample s of tile pixel (x, y) is at (2x + (s & 1),
 * 2y + (s >> 1)), the same 2x2 arrangement as multisampled images in memory.
 */
#define V3D_TILE_GRID       (2 * V3D_MAX_TILE_DIM)
#define V3D_TILE_SAMPLES    (V3D_TILE_GRID * V3D_TILE_GRID)
#define V3D_MAX_SAMPLES     4

/* V3DTile.clean: buffers that hold the clear value of the frame all over */
#define V3D_CLEAN_RT(rt)    (1u << (rt))
#define V3D_CLEAN_ZS        (1u << V3D_MAX_RT)

typedef struct V3DTile {
    int x0, y0;                 /* pixel origin of the current tile */
    uint32_t clean;             /* V3D_CLEAN_*, reset when written */
    V3DColor color[V3D_MAX_RT][V3D_TILE_SAMPLES];
    float z[V3D_TILE_SAMPLES];
    uint8_t st[V3D_TILE_SAMPLES];
} V3DTile;

/* Per-frame (render job) configuration from the RCL */
typedef struct V3DFrame {
    uint32_t tile_w, tile_h;    /* pixels */
    uint32_t width, height;     /* image */
    uint32_t num_rts;
    uint32_t depth_type;
    bool early_ds_clear;
    bool msaa;
    float z_clear;
    uint8_t s_clear;
    V3DRTConfig rt[V3D_MAX_RT];
} V3DFrame;

/* Sample positions within a pixel in 4x MSAA mode */
extern const float v3d_sample_pos[V3D_MAX_SAMPLES][2];

/* Tile buffer index of sample s of tile pixel (x, y) */
static inline int v3d_tile_idx(const V3DFrame *f, int x, int y, int s)
{
    if (f->msaa) {
        x = 2 * x + (s & 1);
        y = 2 * y + (s >> 1);
    }
    return y * V3D_TILE_GRID + x;
}

typedef struct V3DStencilCfg {
    uint8_t func, sfail, zfail, pass;
    uint8_t ref, mask, wmask;
} V3DStencilCfg;

typedef struct V3DBlendCfg {
    uint8_t cmode, csrc, cdst;
    uint8_t amode, asrc, adst;
} V3DBlendCfg;

/* Binning state captured for a draw */
typedef struct V3DDrawState {
    uint32_t shader_rec;
    uint32_t num_attrs;
    uint32_t cfg;               /* CFG_BITS bits 8..31 */
    int32_t clip_x, clip_y, clip_w, clip_h;
    bool clip_set;
    float vp_half_w, vp_half_h; /* in 1/64 pixel */
    float vp_x, vp_y;           /* viewport centre, pixels */
    float vp_zscale, vp_zoff;
    float zmin, zmax;
    uint32_t flat[V3D_MAX_VARYINGS / 32];
    uint32_t noperspective[V3D_MAX_VARYINGS / 32];
    uint32_t centroid[V3D_MAX_VARYINGS / 32];
    V3DStencilCfg stencil[2];   /* front, back */
    uint8_t blend_enables;
    V3DBlendCfg blend[V3D_MAX_RT];
    float blend_color[4];
    uint32_t color_mask;        /* 4 bits per RT, set = disabled */
    float point_size, line_width;
    float depth_offset_factor, depth_offset_units, depth_offset_limit;
    uint32_t occlusion_addr;
    uint32_t sample_mask;
    uint32_t index_addr, index_size;
    int32_t base_vertex;
    uint32_t base_instance;
    float depth_bounds[2];
    uint32_t gs_rec;            /* geometry shader state, 0 without GS */
} V3DDrawState;

#define V3D_MAX_ATTRS       16
#define V3D_SHADER_REC_LEN  32
#define V3D_ATTR_REC_LEN    16
/*
 * GEOMETRY_SHADER_STATE_RECORD, common and 2x shader params before the GL
 * shader state record
 */
#define V3D_GS_PREFIX_LEN   36

typedef struct V3DDraw {
    V3DDrawState st;
    /* GL shader state record and attribute records, copied at bin time */
    uint8_t rec[V3D_SHADER_REC_LEN + V3D_MAX_ATTRS * V3D_ATTR_REC_LEN];
    bool has_gs;
    uint8_t gs[V3D_GS_PREFIX_LEN];
    uint8_t mode;               /* V3D_PRIM_* */
    bool indexed;
    bool restart;
    uint8_t index_size;         /* bytes */
    uint32_t count;
    uint32_t first;             /* first vertex or index byte offset */
    uint32_t instances;
    uint32_t first_instance_id; /* for single-instance draws */
} V3DDraw;

/* Recorded bin job */
typedef struct V3DBinList {
    uint32_t key;               /* tile allocation address */
    bool valid;
    bool busy;                  /* being filled or rendered: not evictable */
    uint32_t width, height;     /* from TILE_BINNING_MODE_CFG */
    uint32_t layers;
    GArray *draws;              /* V3DDraw */
    uint64_t seq;
} V3DBinList;

/*
 * Transform feedback state of a bin job: the specs pick coordinate shader
 * outputs, written per vertex of each primitive to up to four buffers.
 */
#define V3D_TF_MAX_SPECS    16
#define V3D_TF_BUFFERS      4

enum {                          /* Mesa's V3D_PRIM_COUNTS_* */
    V3D_PC_TF_WORDS0 = 0,       /* .. 3: words written per buffer */
    V3D_PC_WRITTEN = 4,         /* primitives generated */
    V3D_PC_TF_WRITTEN = 5,      /* primitives written to the buffers */
    V3D_PC_TF_OVERFLOW = 6,     /* primitives that did not fit */
    V3D_PC_NUM = 7,
};

typedef struct V3DTFState {
    bool enable;
    unsigned nspecs;
    struct {
        uint8_t first, count, buf;
    } spec[V3D_TF_MAX_SPECS];
    struct {
        uint32_t addr, size, used;  /* size and used in 32-bit words */
    } buf[V3D_TF_BUFFERS];
    uint32_t counts[V3D_PC_NUM];
} V3DTFState;

/* Bin and render job entry points shared between files */
V3DBinList *v3d_bin_acquire(BCM2712V3DState *s, uint32_t key);
void v3d_bin_release(BCM2712V3DState *s, V3DBinList *b, bool consumed);

/* Tile buffer (v3d_tlb.c) */
void v3d_tlb_rt_setup(V3DRTConfig *rt);
void v3d_tlb_copy(V3DTile *dst, const V3DTile *src, const V3DFrame *f);
void v3d_tlb_clear(V3DTile *t, const V3DFrame *f, bool color, bool zs);
void v3d_tlb_load(V3DMem *mem, V3DTile *t, const V3DFrame *f,
                  const uint8_t *packet);
void v3d_tlb_store(V3DMem *mem, V3DTile *t, const V3DFrame *f,
                   const uint8_t *packet);
float v3d_depth_quantize(uint32_t type, float z);
void v3d_tlb_color_write(V3DTile *t, const V3DFrame *f,
                         const V3DDrawState *st, int rt, int idx,
                         const V3DColor *src, bool src_is_f32);

/* Geometry, rasterisation and fragment shading (v3d_raster.c) */
typedef struct V3DRender V3DRender;
V3DRender *v3d_render_new(BCM2712V3DState *s, V3DMem *mem, V3DFrame *f,
                          V3DTile *tile, V3DBinList *bin);
/* Shade vertices on pool (worker w accessing memory through wmem[w]) */
void v3d_render_set_pool(V3DRender *r, V3DPool *pool, V3DMem **wmem);
void v3d_render_prepare(V3DRender *r);
void v3d_render_tile(V3DRender *shared, V3DTile *tile, V3DMem *mem,
                     int tx, int ty, unsigned layer);
void v3d_render_free(V3DRender *r);
void v3d_tf_draw(BCM2712V3DState *s, V3DMem *mem, const V3DDraw *d,
                 V3DTFState *tf);
uint32_t v3d_count_prims(BCM2712V3DState *s, V3DMem *mem, const V3DDraw *d);

#endif
