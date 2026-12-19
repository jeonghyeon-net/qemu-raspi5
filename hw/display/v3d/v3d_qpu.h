/*
 * Broadcom V3D 7.1 GPU: QPU (shader processor) interpreter
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_DISPLAY_V3D_QPU_H
#define HW_DISPLAY_V3D_QPU_H

#include "v3d_int.h"

#define V3D_LANES       16
#define V3D_TMU_FIFO    32

typedef struct V3DQPU V3DQPU;

enum V3DStage {
    V3D_STAGE_CS,
    V3D_STAGE_VS,      /* also used for coordinate (bin) shaders */
    V3D_STAGE_GS,
    V3D_STAGE_FS,
};

/* Fixed-function hooks of the unit that runs the shader */
typedef struct V3DQPUEnv {
    /* ldvary: next varying (vary * W + C), C is the delayed rf0 write */
    void (*ldvary)(V3DQPU *q, uint32_t *vary, uint32_t *c);
    /* write to TLB/TLBU; cfg is ~0 when no new config was given */
    void (*tlb_write)(V3DQPU *q, const uint32_t *val, uint16_t lanes,
                      bool has_cfg, uint32_t cfg);
    /* ldtlb/ldtlbu */
    void (*tlb_read)(V3DQPU *q, uint32_t *out, bool has_cfg, uint32_t cfg);
    /* VPM input reads of geometry shaders (generic: row, column) */
    uint32_t (*vpm_in)(V3DQPU *q, int lane, uint32_t row, uint32_t col,
                       bool generic);
} V3DQPUEnv;

typedef struct V3DTMUState {
    uint32_t d[8][V3D_LANES];   /* TMUD pushes */
    unsigned nd;
    uint32_t t[V3D_LANES], r[V3D_LANES], i[V3D_LANES], b[V3D_LANES];
    uint32_t dref[V3D_LANES], off[V3D_LANES];
    uint32_t written;           /* V3D_TMU_W_* */
    uint32_t cfg[3];
    unsigned ncfg;
} V3DTMUState;

#define V3D_TMU_W_T     (1u << 0)
#define V3D_TMU_W_R     (1u << 1)
#define V3D_TMU_W_I     (1u << 2)
#define V3D_TMU_W_B     (1u << 3)
#define V3D_TMU_W_DREF  (1u << 4)
#define V3D_TMU_W_OFF   (1u << 5)

struct V3DQPU {
    BCM2712V3DState *s;
    V3DMem *mem;
    const V3DQPUEnv *env;
    void *opaque;
    enum V3DStage stage;

    uint32_t rf[64][V3D_LANES];
    uint64_t rf_dirty;          /* registers written since v3d_qpu_init */
    uint16_t fa, fb;            /* condition flags, one bit per lane */
    uint8_t msf[V3D_LANES];     /* multisample (coverage) flags */
    uint16_t valid;             /* lanes that hold a real item */
    bool revf;                  /* back-facing primitive */
    uint32_t pc, unif, unifa;
    uint32_t lr;
    uint32_t rtop[V3D_LANES];
    uint32_t tidx;
    int32_t xc[V3D_LANES], yc[V3D_LANES];   /* FS pixel coordinates */
    float xoff, yoff;           /* FXCD/FYCD offset: pixel centre or sample */
    uint8_t sampid;             /* sample being shaded (sample rate shading) */
    uint32_t iid;               /* instance id */
    uint32_t nnmode;            /* v8dot signedness */

    /* VPM segments as seen by this batch: [row][lane] */
    uint32_t (*vpm_in)[V3D_LANES];
    unsigned vpm_in_rows;
    uint32_t (*vpm_out)[V3D_LANES];
    unsigned vpm_out_rows;
    unsigned vpm_out_used;      /* rows below this may have been written */

    /* control */
    bool ended;
    bool fault;
    bool at_barrier;
    bool barrier_pending;
    bool in_final;
    bool final_after_switch;
    bool prev_thrsw;
    int switch_cd, end_cd, branch_cd;
    uint32_t branch_target;
    bool rf0_pending;
    uint32_t rf0_val[V3D_LANES];

    V3DTMUState tmu;
    uint32_t tmu_fifo[V3D_TMU_FIFO][V3D_LANES];
    unsigned tmu_head, tmu_count;

    uint64_t icount;

    /* host pages of the code and uniform streams */
    uint32_t code_page, unif_page;
    const uint8_t *code_host, *unif_host;
};

/* q must be zero-initialised before its first use */
void v3d_qpu_init(V3DQPU *q, BCM2712V3DState *s, V3DMem *mem,
                  enum V3DStage stage, uint32_t pc, uint32_t unif,
                  bool single_seg);
/*
 * Run until the thread ends, waits at a barrier or exceeds the
 * instruction budget.  Returns false on a fatal error (bad instruction,
 * budget exhausted).
 */
bool v3d_qpu_run(V3DQPU *q, uint64_t budget);

/* Texture lookups (v3d_tex.c) */
void v3d_tmu_texture(V3DQPU *q, uint32_t waddr, uint16_t lanes,
                     const uint32_t *s_coord);

/* Half-float helpers */
uint16_t v3d_f32_to_f16_soft(float f);
float v3d_f16_to_f32_soft(uint16_t h);

/* IEEE half floats, round to nearest even; in hardware where possible */
static inline uint16_t v3d_f32_to_f16(float f)
{
#ifdef __ARM_FP16_FORMAT_IEEE
    __fp16 h = f;
    uint16_t r;
    memcpy(&r, &h, sizeof(r));
    return r;
#else
    return v3d_f32_to_f16_soft(f);
#endif
}

static inline float v3d_f16_to_f32(uint16_t v)
{
#ifdef __ARM_FP16_FORMAT_IEEE
    __fp16 h;
    memcpy(&h, &v, sizeof(h));
    return h;
#else
    return v3d_f16_to_f32_soft(v);
#endif
}

static inline float v3d_uif(uint32_t u)
{
    union { uint32_t u; float f; } x = { .u = u };
    return x.f;
}

static inline uint32_t v3d_fui(float f)
{
    union { uint32_t u; float f; } x = { .f = f };
    return x.u;
}

/* Push one row of TMU results */
static inline uint32_t *v3d_tmu_push(V3DQPU *q)
{
    unsigned idx = (q->tmu_head + q->tmu_count) % V3D_TMU_FIFO;

    if (q->tmu_count < V3D_TMU_FIFO) {
        q->tmu_count++;
    }
    return q->tmu_fifo[idx];
}

#endif
