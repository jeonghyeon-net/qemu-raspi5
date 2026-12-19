/*
 * Broadcom V3D 7.1 GPU: QPU (shader processor) interpreter
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Executes V3D 7.x QPU code one 64-bit instruction at a time for a batch
 * of 16 lanes.  Instruction decoding uses Mesa's qpu_pack.c (MIT).  The
 * semantics follow what Mesa's compiler (src/broadcom/compiler) relies on:
 *
 *  - 64-entry register file per lane, no accumulators; ALU results and
 *    signal loads land at the end of the instruction, except the C
 *    coefficient of ldvary which lands in rf0 one instruction later.
 *  - ldunif/ldunifa write rf0, ldunifrf/ldunifarf/ldtmu/ldvary/ldtlb write
 *    the register named by the signal address.
 *  - Branches have 3 delay slots, thrsw has 2.  Two consecutive thrsw mark
 *    the last thread switch; a thrsw in the final section ends the thread.
 *  - TMU operations complete immediately; their results queue in a FIFO
 *    popped by ldtmu.
 *
 * Threads of a batch are run one after the other; only barriers need
 * co-operative scheduling, which the caller does by re-running threads
 * that stopped at a barrier.
 */

#include "qemu/osdep.h"
#include "qemu/atomic.h"
#include "qemu/log.h"
#include "qemu/host-utils.h"
#include "v3d_qpu.h"
#include "mesa/qpu_instr.h"
#include "mesa/qpu_disasm.h"
#include <math.h>

static const struct v3d_device_info v3d71_devinfo = {
    .ver = 71, .rev = 7, .compat_rev = 0,
};

/* ------------------------------------------------------------------ */
/* Half floats */

uint16_t v3d_f32_to_f16_soft(float f)
{
    uint32_t x = v3d_fui(f);
    uint32_t sign = (x >> 16) & 0x8000;
    int32_t exp = (x >> 23) & 0xff;
    uint32_t man = x & 0x7fffff;

    if (exp == 0xff) {
        return sign | 0x7c00 | (man ? 0x200 | (man >> 13) : 0);
    }
    exp = exp - 127 + 15;
    if (exp >= 0x1f) {
        return sign | 0x7c00;
    }
    if (exp <= 0) {
        /* denormal or zero: round to nearest even */
        if (exp < -10) {
            return sign;
        }
        man |= 0x800000;
        uint32_t shift = 14 - exp;
        uint32_t h = man >> shift;
        uint32_t rem = man & ((1u << shift) - 1);
        uint32_t half = 1u << (shift - 1);
        if (rem > half || (rem == half && (h & 1))) {
            h++;
        }
        return sign | h;
    }
    uint32_t h = (exp << 10) | (man >> 13);
    uint32_t rem = man & 0x1fff;
    if (rem > 0x1000 || (rem == 0x1000 && (h & 1))) {
        h++;    /* may carry into the exponent, which is right */
    }
    return sign | h;
}

float v3d_f16_to_f32_soft(uint16_t h)
{
    uint32_t sign = (uint32_t)(h & 0x8000) << 16;
    uint32_t exp = (h >> 10) & 0x1f;
    uint32_t man = h & 0x3ff;

    if (exp == 0x1f) {
        return v3d_uif(sign | 0x7f800000 | (man << 13));
    }
    if (exp == 0) {
        if (!man) {
            return v3d_uif(sign);
        }
        float v = ldexpf((float)man, -24);
        return sign ? -v : v;
    }
    return v3d_uif(sign | ((exp - 15 + 127) << 23) | (man << 13));
}

static inline float sat01(float f)
{
    if (!(f > 0.0f)) {
        return 0.0f;
    }
    return f > 1.0f ? 1.0f : f;
}

/* ------------------------------------------------------------------ */
/* Decode cache */

#define DCACHE_BITS 14
typedef struct DecodedInst {
    uint64_t raw;
    bool valid;
    bool ok;
    /* precomputed from in */
    uint8_t an, mn;             /* sources of the add and mul ops */
    bool add_dst, mul_dst;      /* the ops write their destination */
    bool imm[4];                /* add a, add b, mul a, mul b */
    uint32_t immv[4];           /* small immediate, unpacked */
    struct v3d_qpu_instr in;
} DecodedInst;

/* per thread: the units run shaders concurrently */
static __thread DecodedInst *dcache;

static uint32_t unpack_in(uint32_t v, enum v3d_qpu_input_unpack u);
static uint32_t small_imm(uint8_t idx);

static void qpu_predecode(DecodedInst *d)
{
    const struct v3d_qpu_instr *in = &d->in;

    d->an = d->mn = 0;
    d->add_dst = d->mul_dst = false;
    memset(d->imm, 0, sizeof(d->imm));
    if (in->type != V3D_QPU_INSTR_TYPE_ALU) {
        return;
    }
    d->an = v3d_qpu_add_op_num_src(in->alu.add.op);
    d->mn = v3d_qpu_mul_op_num_src(in->alu.mul.op);
    d->add_dst = v3d_qpu_add_op_has_dst(in->alu.add.op);
    d->mul_dst = v3d_qpu_mul_op_has_dst(in->alu.mul.op);
    d->imm[0] = in->sig.small_imm_a;
    d->imm[1] = in->sig.small_imm_b;
    d->imm[2] = in->sig.small_imm_c;
    d->imm[3] = in->sig.small_imm_d;
    d->immv[0] = unpack_in(small_imm(in->alu.add.a.raddr),
                           in->alu.add.a.unpack);
    d->immv[1] = unpack_in(small_imm(in->alu.add.b.raddr),
                           in->alu.add.b.unpack);
    d->immv[2] = unpack_in(small_imm(in->alu.mul.a.raddr),
                           in->alu.mul.a.unpack);
    d->immv[3] = unpack_in(small_imm(in->alu.mul.b.raddr),
                           in->alu.mul.b.unpack);
}

static const DecodedInst *qpu_decode(uint64_t raw)
{
    uint32_t h = (uint32_t)(raw ^ (raw >> 29) ^ (raw >> 47)) * 0x9e3779b1u;
    DecodedInst *d;

    if (!dcache) {
        dcache = g_new0(DecodedInst, 1u << DCACHE_BITS);
    }
    d = &dcache[h >> (32 - DCACHE_BITS)];
    if (!d->valid || d->raw != raw) {
        d->raw = raw;
        d->valid = true;
        memset(&d->in, 0, sizeof(d->in));
        d->ok = v3d_qpu_instr_unpack(&v3d71_devinfo, raw, &d->in);
        if (d->ok) {
            qpu_predecode(d);
        }
    }
    return d->ok ? d : NULL;
}

/* ------------------------------------------------------------------ */

void v3d_qpu_init(V3DQPU *q, BCM2712V3DState *s, V3DMem *mem,
                  enum V3DStage stage, uint32_t pc, uint32_t unif,
                  bool single_seg)
{
    uint64_t dirty = q->rf_dirty | 0xe;     /* rf1-3: payload */

    memset(q, 0, offsetof(V3DQPU, rf));
    while (dirty) {
        int r = ctz64(dirty);
        memset(q->rf[r], 0, sizeof(q->rf[r]));
        dirty &= dirty - 1;
    }
    q->rf_dirty = 0;
    q->fa = q->fb = 0;
    memset(q->msf, 0, sizeof(q->msf));
    q->valid = 0xffff;
    q->revf = false;
    q->pc = pc;
    q->unif = unif;
    q->unifa = 0;
    q->lr = 0;
    memset(q->rtop, 0, sizeof(q->rtop));
    q->tidx = 0;
    memset(q->xc, 0, sizeof(q->xc));
    memset(q->yc, 0, sizeof(q->yc));
    q->xoff = q->yoff = 0.5f;
    q->sampid = 0;
    q->iid = 0;
    q->vpm_in = q->vpm_out = NULL;
    q->vpm_in_rows = q->vpm_out_rows = 0;
    q->vpm_out_used = 0;
    q->ended = q->fault = q->at_barrier = q->barrier_pending = false;
    q->in_final = single_seg;
    q->final_after_switch = q->prev_thrsw = false;
    q->switch_cd = q->end_cd = q->branch_cd = 0;
    q->rf0_pending = false;
    memset(&q->tmu, 0, sizeof(q->tmu));
    q->tmu_head = q->tmu_count = 0;
    q->icount = 0;
    q->code_page = q->unif_page = UINT32_MAX;
    q->s = s;
    q->mem = mem;
    q->stage = stage;
}

static inline uint32_t unif_next(V3DQPU *q)
{
    uint32_t va = q->unif & ~3u;
    uint32_t v;

    if (q->unif_page != va >> 12) {
        q->unif_page = va >> 12;
        q->unif_host = v3d_mem_page(q->mem, va & ~0xfffu, false);
    }
    v = ldl_le_p(q->unif_host + (va & 0xfff));
    q->unif += 4;
    return v;
}

/* Lanes that take part in side effects (memory, TLB) */
static uint16_t qpu_live_lanes(V3DQPU *q)
{
    uint16_t m = q->valid;

    if (q->stage == V3D_STAGE_FS) {
        uint16_t c = 0;
        for (int l = 0; l < V3D_LANES; l++) {
            if (q->msf[l]) {
                c |= 1u << l;
            }
        }
        m &= c;
    }
    return m;
}

static uint16_t qpu_quad_live_lanes(V3DQPU *q)
{
    uint16_t m = qpu_live_lanes(q);
    uint16_t r = 0;

    for (int i = 0; i < 4; i++) {
        if (m & (0xfu << (i * 4))) {
            r |= 0xfu << (i * 4);
        }
    }
    return r & q->valid;
}

static uint16_t cond_mask(V3DQPU *q, enum v3d_qpu_cond c)
{
    switch (c) {
    case V3D_QPU_COND_IFA:
        return q->fa;
    case V3D_QPU_COND_IFB:
        return q->fb;
    case V3D_QPU_COND_IFNA:
        return ~q->fa;
    case V3D_QPU_COND_IFNB:
        return ~q->fb;
    default:
        return 0xffff;
    }
}

/* ------------------------------------------------------------------ */
/* TMU general memory access */

#define GENERAL_TYPE_8I     0
#define GENERAL_TYPE_16I    1
#define GENERAL_TYPE_VEC2   2
#define GENERAL_TYPE_VEC3   3
#define GENERAL_TYPE_VEC4   4
#define GENERAL_TYPE_8UI    5
#define GENERAL_TYPE_16UI   6
#define GENERAL_TYPE_32UI   7

static uint32_t tmu_atomic(uint32_t op, uint32_t old, uint32_t d0,
                           uint32_t d1, bool has_data)
{
    if (!has_data) {
        switch (op) {
        case 8:                 /* read INC */
            return old + 1;
        case 9:                 /* read DEC */
            return old - 1;
        case 10:                /* read NOT */
            return ~old;
        case 1:                 /* read clear */
            return 0;
        default:
            return old;
        }
    }
    switch (op) {
    case 0:
        return old + d0;
    case 1:
        return old - d0;
    case 2:
        return d0;
    case 3:
        return old == d0 ? d1 : old;
    case 4:
        return MIN(old, d0);
    case 5:
        return MAX(old, d0);
    case 6:
        return (int32_t)old < (int32_t)d0 ? old : d0;
    case 7:
        return (int32_t)old > (int32_t)d0 ? old : d0;
    case 8:
        return old & d0;
    case 9:
        return old | d0;
    case 10:
        return old ^ d0;
    default:
        return old;
    }
}

static void tmu_general(V3DQPU *q, const uint32_t *addr, uint16_t cond,
                        uint32_t cfg)
{
    V3DTMUState *t = &q->tmu;
    uint32_t type = cfg & 7;
    uint32_t op = (cfg >> 3) & 0xf;
    bool per_pixel = cfg & 0x80;
    uint16_t lanes = (per_pixel ? qpu_live_lanes(q) : qpu_quad_live_lanes(q))
                     & cond;
    unsigned words = type >= GENERAL_TYPE_VEC2 && type <= GENERAL_TYPE_VEC4 ?
                     type : 1;
    bool has_data = t->nd > 0;
    bool regular = op == 15;
    uint32_t *res[4] = { NULL };
    unsigned nres;

    if (regular) {
        nres = has_data ? 0 : words;
    } else {
        nres = 1;
    }
    for (unsigned i = 0; i < nres; i++) {
        res[i] = v3d_tmu_push(q);
        memset(res[i], 0, sizeof(uint32_t) * V3D_LANES);
    }
    if (has_data || !regular) {
        /* stores and atomics: cached texels may be stale */
        qatomic_inc(&q->s->mem_epoch);
    }

    for (int l = 0; l < V3D_LANES; l++) {
        if (!(lanes & (1u << l))) {
            continue;
        }
        uint32_t a = addr[l];
        if (regular && has_data) {
            /* store */
            for (unsigned i = 0; i < t->nd && i < 4; i++) {
                uint32_t v = t->d[i][l];
                switch (type) {
                case GENERAL_TYPE_8I:
                case GENERAL_TYPE_8UI: {
                    uint8_t b = v;
                    v3d_mem_write(q->mem, a + i, &b, 1);
                    break;
                }
                case GENERAL_TYPE_16I:
                case GENERAL_TYPE_16UI: {
                    uint16_t hv = cpu_to_le16(v);
                    v3d_mem_write(q->mem, a + i * 2, &hv, 2);
                    break;
                }
                default: {
                    uint32_t wv = cpu_to_le32(v);
                    v3d_mem_write(q->mem, a + i * 4, &wv, 4);
                    break;
                }
                }
            }
        } else if (regular) {
            /* load */
            for (unsigned i = 0; i < nres; i++) {
                uint32_t v;
                switch (type) {
                case GENERAL_TYPE_8I: {
                    int8_t b;
                    v3d_mem_read(q->mem, a, &b, 1);
                    v = (int32_t)b;
                    break;
                }
                case GENERAL_TYPE_8UI: {
                    uint8_t b;
                    v3d_mem_read(q->mem, a, &b, 1);
                    v = b;
                    break;
                }
                case GENERAL_TYPE_16I: {
                    uint16_t hv;
                    v3d_mem_read(q->mem, a, &hv, 2);
                    v = (int32_t)(int16_t)le16_to_cpu(hv);
                    break;
                }
                case GENERAL_TYPE_16UI: {
                    uint16_t hv;
                    v3d_mem_read(q->mem, a, &hv, 2);
                    v = le16_to_cpu(hv);
                    break;
                }
                default: {
                    uint32_t wv;
                    v3d_mem_read(q->mem, a + i * 4, &wv, 4);
                    v = le32_to_cpu(wv);
                    break;
                }
                }
                res[i][l] = v;
            }
        } else {
            /* atomic (32-bit) */
            uint32_t old = v3d_ld32(q->mem, a);
            uint32_t nv = tmu_atomic(op, old, t->d[0][l], t->d[1][l],
                                     has_data);
            if (nv != old || has_data) {
                v3d_st32(q->mem, a, nv);
            }
            res[0][l] = old;
        }
    }
    v3d_dbg(q->s, V3D_DBG_TMU,
            "tmu general cfg %08x lanes %04x addr0 %08x nd %u\n",
            cfg, lanes, addr[ctz32(lanes | 0x10000) & 15], t->nd);
    t->nd = 0;
    t->written = 0;
    t->ncfg = 0;
}

/* ------------------------------------------------------------------ */
/* ALU */

enum { FL_INT, FL_FLOAT };

typedef struct AluOut {
    uint32_t v[V3D_LANES];
    uint16_t carry;
    uint8_t ftype;
    bool has_dst;
} AluOut;

static uint32_t unpack_in(uint32_t v, enum v3d_qpu_input_unpack u)
{
    switch (u) {
    case V3D_QPU_UNPACK_NONE:
        return v;
    case V3D_QPU_UNPACK_ABS:
        return v & 0x7fffffff;
    case V3D_QPU_UNPACK_L:
        return v3d_fui(v3d_f16_to_f32(v & 0xffff));
    case V3D_QPU_UNPACK_H:
        return v3d_fui(v3d_f16_to_f32(v >> 16));
    case V3D71_QPU_UNPACK_SAT:
        return v3d_fui(sat01(v3d_uif(v)));
    case V3D71_QPU_UNPACK_NSAT: {
        float f = v3d_uif(v);
        if (!(f > -1.0f)) {
            f = isnan(f) ? 0.0f : -1.0f;
        } else if (f > 1.0f) {
            f = 1.0f;
        }
        return v3d_fui(f);
    }
    case V3D71_QPU_UNPACK_MAX0: {
        float f = v3d_uif(v);
        return v3d_fui(f > 0.0f ? f : 0.0f);
    }
    case V3D_QPU_UNPACK_REPLICATE_32F_16: {
        uint32_t h = v3d_f32_to_f16(v3d_uif(v));
        return h | (h << 16);
    }
    case V3D_QPU_UNPACK_REPLICATE_L_16:
        return (v & 0xffff) * 0x10001;
    case V3D_QPU_UNPACK_REPLICATE_H_16:
        return (v >> 16) * 0x10001;
    case V3D_QPU_UNPACK_SWAP_16:
        return (v >> 16) | (v << 16);
    case V3D_QPU_UNPACK_UL:
        return v & 0xffff;
    case V3D_QPU_UNPACK_UH:
        return v >> 16;
    case V3D_QPU_UNPACK_IL:
        return (int32_t)(int16_t)v;
    case V3D_QPU_UNPACK_IH:
        return (int32_t)(int16_t)(v >> 16);
    default:
        return v;
    }
}

static uint32_t small_imm(uint8_t idx)
{
    uint32_t v = 0;
    v3d_qpu_small_imm_unpack(&v3d71_devinfo, idx, &v);
    return v;
}

/*
 * The lanes of a source operand: the register itself when it is read as
 * is (registers are only written once the instruction's ALU ops are
 * done), else buf filled with the unpacked values.
 */
static inline const uint32_t *read_src(V3DQPU *q, uint8_t raddr, bool is_imm,
                                       uint32_t immv,
                                       enum v3d_qpu_input_unpack u,
                                       uint32_t *buf)
{
    if (is_imm) {
        for (int l = 0; l < V3D_LANES; l++) {
            buf[l] = immv;
        }
        return buf;
    }
    if (u == V3D_QPU_UNPACK_NONE) {
        return q->rf[raddr & 63];
    }
    for (int l = 0; l < V3D_LANES; l++) {
        buf[l] = unpack_in(q->rf[raddr & 63][l], u);
    }
    return buf;
}

static inline uint32_t vf16_op(uint32_t a, uint32_t b,
                               float (*fn)(float, float))
{
    float lo = fn(v3d_f16_to_f32(a & 0xffff), v3d_f16_to_f32(b & 0xffff));
    float hi = fn(v3d_f16_to_f32(a >> 16), v3d_f16_to_f32(b >> 16));
    return v3d_f32_to_f16(lo) | ((uint32_t)v3d_f32_to_f16(hi) << 16);
}

static float f_add(float a, float b)
{
    return a + b;
}

static float f_sub(float a, float b)
{
    return a - b;
}

static float f_mul(float a, float b)
{
    return a * b;
}

static float f_min(float a, float b)
{
    return fminf(a, b);
}

static float f_max(float a, float b)
{
    return fmaxf(a, b);
}

static uint32_t vfsat(uint32_t a)
{
    float lo = sat01(v3d_f16_to_f32(a & 0xffff));
    float hi = sat01(v3d_f16_to_f32(a >> 16));
    return v3d_f32_to_f16(lo) | ((uint32_t)v3d_f32_to_f16(hi) << 16);
}

static int32_t f2i_sat(float f)
{
    if (isnan(f)) {
        return 0;
    }
    if (f >= 2147483648.0f) {
        return INT32_MAX;
    }
    if (f <= -2147483648.0f) {
        return INT32_MIN;
    }
    return (int32_t)f;
}

static uint32_t f2u_sat(float f)
{
    if (!(f > 0.0f)) {
        return 0;
    }
    if (f >= 4294967296.0f) {
        return UINT32_MAX;
    }
    return (uint32_t)f;
}

static uint32_t unorm_to_bits(float f, unsigned bits)
{
    float m = (float)((1u << bits) - 1);
    return (uint32_t)lrintf(sat01(f) * m);
}

static uint32_t snorm_to_bits(float f, unsigned bits)
{
    float m = (float)((1u << (bits - 1)) - 1);
    if (isnan(f)) {
        f = 0;
    }
    f = f < -1.0f ? -1.0f : (f > 1.0f ? 1.0f : f);
    return (uint32_t)(int32_t)lrintf(f * m) & ((1u << bits) - 1);
}

static uint32_t f11_from_f16(uint16_t h)
{
    /* f16 -> unsigned 11-bit float (5e6m), round to nearest even */
    if (h & 0x8000) {
        return (h & 0x7c00) == 0x7c00 && (h & 0x3ff) ? 0x7c1 : 0;
    }
    uint32_t e = (h >> 10) & 0x1f;
    uint32_t m = h & 0x3ff;
    if (e == 0x1f) {
        return m ? 0x7c1 : 0x7c0;
    }
    uint32_t v = (e << 6) | (m >> 4);
    uint32_t rem = m & 0xf;
    if (rem > 8 || (rem == 8 && (v & 1))) {
        v++;
    }
    return v;
}

static uint32_t f10_from_f16(uint16_t h)
{
    if (h & 0x8000) {
        return (h & 0x7c00) == 0x7c00 && (h & 0x3ff) ? 0x3e1 : 0;
    }
    uint32_t e = (h >> 10) & 0x1f;
    uint32_t m = h & 0x3ff;
    if (e == 0x1f) {
        return m ? 0x3e1 : 0x3e0;
    }
    uint32_t v = (e << 5) | (m >> 5);
    uint32_t rem = m & 0x1f;
    if (rem > 16 || (rem == 16 && (v & 1))) {
        v++;
    }
    return v;
}

static uint32_t ftoc(float a)
{
    /* alpha to coverage: number of the 4 samples to keep */
    int n = (int)lrintf(sat01(a) * 4.0f);
    return (1u << n) - 1;
}

/* Value of the first lane in mask */
static int first_lane(uint16_t m)
{
    return m ? ctz32(m) : -1;
}

/* Lanes that count for cross-lane operations */
static uint16_t xlane_active(V3DQPU *q, uint16_t cond)
{
    if (q->stage == V3D_STAGE_FS) {
        return qpu_quad_live_lanes(q) & cond;
    }
    return cond & q->valid;
}

static bool do_add(V3DQPU *q, const struct v3d_qpu_instr *in,
                   const uint32_t *a, const uint32_t *b, uint16_t cond,
                   AluOut *restrict o)
{
    enum v3d_qpu_add_op op = in->alu.add.op;

    o->ftype = FL_INT;
    o->carry = 0;
    o->has_dst = true;

#define LANES for (int l = 0; l < V3D_LANES; l++)
#define FA v3d_uif(a[l])
#define FB v3d_uif(b[l])
    switch (op) {
    case V3D_QPU_A_FADD:
    case V3D_QPU_A_FADDNF:
        o->ftype = FL_FLOAT;
        LANES o->v[l] = v3d_fui(FA + FB);
        break;
    case V3D_QPU_A_FSUB:
        o->ftype = FL_FLOAT;
        LANES o->v[l] = v3d_fui(FA - FB);
        break;
    case V3D_QPU_A_FMIN:
        o->ftype = FL_FLOAT;
        LANES {
            o->v[l] = v3d_fui(fminf(FA, FB));
            if (FA > FB) {
                o->carry |= 1u << l;
            }
        }
        break;
    case V3D_QPU_A_FMAX:
        o->ftype = FL_FLOAT;
        LANES {
            o->v[l] = v3d_fui(fmaxf(FA, FB));
            if (FA < FB) {
                o->carry |= 1u << l;
            }
        }
        break;
    case V3D_QPU_A_FCMP:
        /* flags only meaningful: Z a==b, N a<b, C a<=b */
        o->ftype = FL_FLOAT;
        LANES {
            float d = FA - FB;
            o->v[l] = v3d_fui(FA == FB ? 0.0f : (FA < FB ? -1.0f :
                              (isnan(d) ? d : 1.0f)));
            if (FA <= FB) {
                o->carry |= 1u << l;
            }
        }
        break;
    case V3D_QPU_A_VFPACK:
        LANES {
            o->v[l] = v3d_f32_to_f16(FA) |
                      ((uint32_t)v3d_f32_to_f16(FB) << 16);
        }
        break;
    case V3D_QPU_A_VFADD:
        LANES o->v[l] = vf16_op(a[l], b[l], f_add);
        break;
    case V3D_QPU_A_VFSUB:
        LANES o->v[l] = vf16_op(a[l], b[l], f_sub);
        break;
    case V3D_QPU_A_VFMIN:
        LANES o->v[l] = vf16_op(a[l], b[l], f_min);
        break;
    case V3D_QPU_A_VFMAX:
        LANES o->v[l] = vf16_op(a[l], b[l], f_max);
        break;
    case V3D_QPU_A_VFCMP:
        LANES o->v[l] = vf16_op(a[l], b[l], f_sub);
        break;
    case V3D_QPU_A_VFMOV:
        LANES o->v[l] = a[l];
        break;
    case V3D_QPU_A_VFABS:
        LANES o->v[l] = a[l] & 0x7fff7fff;
        break;
    case V3D_QPU_A_VFNEG:
        LANES o->v[l] = a[l] ^ 0x80008000;
        break;
    case V3D_QPU_A_VFNAB:
        LANES o->v[l] = a[l] | 0x80008000;
        break;
    case V3D_QPU_A_ADD:
        LANES {
            uint64_t r = (uint64_t)a[l] + b[l];
            o->v[l] = r;
            if (r >> 32) {
                o->carry |= 1u << l;
            }
        }
        break;
    case V3D_QPU_A_SUB:
        LANES {
            o->v[l] = a[l] - b[l];
            if (a[l] < b[l]) {
                o->carry |= 1u << l;
            }
        }
        break;
    case V3D_QPU_A_MIN:
        LANES {
            o->v[l] = MIN((int32_t)a[l], (int32_t)b[l]);
            if ((int32_t)a[l] > (int32_t)b[l]) {
                o->carry |= 1u << l;
            }
        }
        break;
    case V3D_QPU_A_MAX:
        LANES {
            o->v[l] = MAX((int32_t)a[l], (int32_t)b[l]);
            if ((int32_t)a[l] < (int32_t)b[l]) {
                o->carry |= 1u << l;
            }
        }
        break;
    case V3D_QPU_A_UMIN:
        LANES {
            o->v[l] = MIN(a[l], b[l]);
            if (a[l] > b[l]) {
                o->carry |= 1u << l;
            }
        }
        break;
    case V3D_QPU_A_UMAX:
        LANES {
            o->v[l] = MAX(a[l], b[l]);
            if (a[l] < b[l]) {
                o->carry |= 1u << l;
            }
        }
        break;
    case V3D_QPU_A_SHL:
        LANES o->v[l] = a[l] << (b[l] & 31);
        break;
    case V3D_QPU_A_SHR:
        LANES o->v[l] = a[l] >> (b[l] & 31);
        break;
    case V3D_QPU_A_ASR:
        LANES o->v[l] = (int32_t)a[l] >> (b[l] & 31);
        break;
    case V3D_QPU_A_ROR:
        LANES o->v[l] = ror32(a[l], b[l] & 31);
        break;
    case V3D_QPU_A_AND:
        LANES o->v[l] = a[l] & b[l];
        break;
    case V3D_QPU_A_OR:
        LANES o->v[l] = a[l] | b[l];
        break;
    case V3D_QPU_A_XOR:
        LANES o->v[l] = a[l] ^ b[l];
        break;
    case V3D_QPU_A_VADD:
        LANES o->v[l] = ((a[l] + b[l]) & 0xffff) |
                        ((a[l] & 0xffff0000) + (b[l] & 0xffff0000));
        break;
    case V3D_QPU_A_VSUB:
        LANES o->v[l] = ((a[l] - b[l]) & 0xffff) |
                        (((a[l] >> 16) - (b[l] >> 16)) << 16);
        break;
    case V3D_QPU_A_NOT:
        LANES o->v[l] = ~a[l];
        break;
    case V3D_QPU_A_NEG:
        LANES o->v[l] = -a[l];
        break;
    case V3D_QPU_A_MOV:
        LANES o->v[l] = a[l];
        break;
    case V3D_QPU_A_FMOV:
        o->ftype = FL_FLOAT;
        LANES o->v[l] = a[l];
        break;
    case V3D_QPU_A_FLAPUSH:
        LANES o->v[l] = (q->fa >> l) & 1;
        break;
    case V3D_QPU_A_FLBPUSH:
        LANES o->v[l] = (q->fb >> l) & 1;
        break;
    case V3D_QPU_A_FLPOP:
        LANES o->v[l] = (q->fa >> l) & 1;
        break;
    case V3D_QPU_A_RECIP:
        o->ftype = FL_FLOAT;
        LANES o->v[l] = v3d_fui(1.0f / FA);
        break;
    case V3D_QPU_A_RSQRT:
    case V3D_QPU_A_RSQRT2:
        o->ftype = FL_FLOAT;
        LANES o->v[l] = v3d_fui(1.0f / sqrtf(FA));
        break;
    case V3D_QPU_A_EXP:
        o->ftype = FL_FLOAT;
        LANES o->v[l] = v3d_fui(exp2f(FA));
        break;
    case V3D_QPU_A_LOG:
        o->ftype = FL_FLOAT;
        LANES o->v[l] = v3d_fui(log2f(FA));
        break;
    case V3D_QPU_A_SIN:
        o->ftype = FL_FLOAT;
        LANES o->v[l] = v3d_fui(sinf(FA * (float)M_PI));
        break;
    case V3D_QPU_A_SETMSF:
        LANES {
            if (cond & (1u << l)) {
                q->msf[l] = a[l] & 0xf;
            }
            o->v[l] = a[l];
        }
        break;
    case V3D_QPU_A_SETREVF:
        o->has_dst = false;
        q->revf = a[0] & 1;
        break;
    case V3D_QPU_A_NOP:
        o->has_dst = false;
        break;
    case V3D_QPU_A_TIDX:
        LANES o->v[l] = q->tidx;
        break;
    case V3D_QPU_A_EIDX:
        LANES o->v[l] = l;
        break;
    case V3D_QPU_A_LR:
        LANES o->v[l] = q->lr;
        break;
    case V3D_QPU_A_VFLA:
        LANES o->v[l] = (q->fa >> l) & 1;
        break;
    case V3D_QPU_A_VFLNA:
        LANES o->v[l] = !((q->fa >> l) & 1);
        break;
    case V3D_QPU_A_VFLB:
        LANES o->v[l] = (q->fb >> l) & 1;
        break;
    case V3D_QPU_A_VFLNB:
        LANES o->v[l] = !((q->fb >> l) & 1);
        break;
    case V3D_QPU_A_FLAFIRST: {
        int f = first_lane(q->fa);
        LANES o->v[l] = l == f;
        break;
    }
    case V3D_QPU_A_FLNAFIRST: {
        int f = first_lane(~q->fa & 0xffff);
        LANES o->v[l] = l == f;
        break;
    }
    case V3D_QPU_A_FXCD:
        o->ftype = FL_FLOAT;
        LANES o->v[l] = v3d_fui((float)q->xc[l] + q->xoff);
        break;
    case V3D_QPU_A_FYCD:
        o->ftype = FL_FLOAT;
        LANES o->v[l] = v3d_fui((float)q->yc[l] + q->yoff);
        break;
    case V3D_QPU_A_XCD:
        LANES o->v[l] = q->xc[l];
        break;
    case V3D_QPU_A_YCD:
        LANES o->v[l] = q->yc[l];
        break;
    case V3D_QPU_A_MSF:
        LANES o->v[l] = q->msf[l];
        break;
    case V3D_QPU_A_REVF:
        LANES o->v[l] = q->revf;
        break;
    case V3D_QPU_A_IID:
        LANES o->v[l] = q->iid;
        break;
    case V3D_QPU_A_SAMPID:
        LANES o->v[l] = q->sampid;
        break;
    case V3D_QPU_A_BARRIERID:
        LANES o->v[l] = 0;
        break;
    case V3D_QPU_A_VDWWT:
    case V3D_QPU_A_TMUWT:
    case V3D_QPU_A_VPMWT:
        LANES o->v[l] = 0;
        break;
    case V3D_QPU_A_VPMSETUP:
        o->has_dst = false;
        break;
    case V3D_QPU_A_LDVPMV_IN:
    case V3D_QPU_A_LDVPMD_IN:
    case V3D_QPU_A_LDVPMV_OUT:
    case V3D_QPU_A_LDVPMD_OUT:
    case V3D_QPU_A_LDVPMP: {
        bool out = op == V3D_QPU_A_LDVPMV_OUT || op == V3D_QPU_A_LDVPMD_OUT;
        uint32_t (*seg)[V3D_LANES] = out ? q->vpm_out : q->vpm_in;
        unsigned rows = out ? q->vpm_out_rows : q->vpm_in_rows;
        if (!out && op != V3D_QPU_A_LDVPMP && q->env && q->env->vpm_in) {
            LANES o->v[l] = q->env->vpm_in(q, l, a[l], 0, false);
            break;
        }
        LANES {
            uint32_t row = a[l];
            o->v[l] = seg && row < rows ? seg[row][l] : 0;
        }
        break;
    }
    case V3D_QPU_A_LDVPMG_IN:
    case V3D_QPU_A_LDVPMG_OUT: {
        /* generic: row a, column (lane) b */
        bool out = op == V3D_QPU_A_LDVPMG_OUT;
        uint32_t (*seg)[V3D_LANES] = out ? q->vpm_out : q->vpm_in;
        unsigned rows = out ? q->vpm_out_rows : q->vpm_in_rows;
        if (!out && q->env && q->env->vpm_in) {
            LANES o->v[l] = q->env->vpm_in(q, l, a[l], b[l], true);
            break;
        }
        LANES {
            uint32_t row = a[l], col = b[l] & 15;
            o->v[l] = seg && row < rows ? seg[row][col] : 0;
        }
        break;
    }
    case V3D_QPU_A_STVPMV:
    case V3D_QPU_A_STVPMD:
    case V3D_QPU_A_STVPMP:
        o->has_dst = false;
        LANES {
            if (!(cond & (1u << l))) {
                continue;
            }
            uint32_t row = a[l];
            if (q->vpm_out && row < q->vpm_out_rows) {
                q->vpm_out[row][l] = b[l];
                q->vpm_out_used = MAX(q->vpm_out_used, row + 1);
            }
        }
        break;
    case V3D_QPU_A_FROUND:
        o->ftype = FL_FLOAT;
        LANES o->v[l] = v3d_fui(rintf(FA));
        break;
    case V3D_QPU_A_FTRUNC:
        o->ftype = FL_FLOAT;
        LANES o->v[l] = v3d_fui(truncf(FA));
        break;
    case V3D_QPU_A_FFLOOR:
        o->ftype = FL_FLOAT;
        LANES o->v[l] = v3d_fui(floorf(FA));
        break;
    case V3D_QPU_A_FCEIL:
        o->ftype = FL_FLOAT;
        LANES o->v[l] = v3d_fui(ceilf(FA));
        break;
    case V3D_QPU_A_FTOIN:
        LANES o->v[l] = f2i_sat(rintf(FA));
        break;
    case V3D_QPU_A_FTOIZ:
        LANES o->v[l] = f2i_sat(FA);
        break;
    case V3D_QPU_A_FTOUZ:
        LANES o->v[l] = f2u_sat(FA);
        break;
    case V3D_QPU_A_FTOC:
        LANES o->v[l] = ftoc(FA);
        break;
    case V3D_QPU_A_FDX:
        o->ftype = FL_FLOAT;
        LANES {
            int base = (l & ~3) | (l & 2);
            o->v[l] = v3d_fui(v3d_uif(a[base + 1]) - v3d_uif(a[base]));
        }
        break;
    case V3D_QPU_A_FDY:
        o->ftype = FL_FLOAT;
        LANES {
            int base = (l & ~3) | (l & 1);
            o->v[l] = v3d_fui(v3d_uif(a[base + 2]) - v3d_uif(a[base]));
        }
        break;
    case V3D_QPU_A_ITOF:
        o->ftype = FL_FLOAT;
        LANES o->v[l] = v3d_fui((float)(int32_t)a[l]);
        break;
    case V3D_QPU_A_UTOF:
        o->ftype = FL_FLOAT;
        LANES o->v[l] = v3d_fui((float)a[l]);
        break;
    case V3D_QPU_A_CLZ:
        LANES o->v[l] = clz32(a[l]);
        break;
    case V3D_QPU_A_VPACK:
        LANES o->v[l] = (a[l] & 0xffff) | (b[l] << 16);
        break;
    case V3D_QPU_A_V8PACK:
        LANES o->v[l] = (a[l] & 0xff) | ((a[l] & 0x00ff0000) >> 8) |
                        ((b[l] & 0xff) << 16) | ((b[l] & 0x00ff0000) << 8);
        break;
    case V3D_QPU_A_V10PACK:
        LANES o->v[l] = (a[l] & 0x3ff) | ((a[l] >> 16) & 0x3ff) << 10 |
                        (b[l] & 0x3ff) << 20 | ((b[l] >> 16) & 0x3) << 30;
        break;
    case V3D_QPU_A_V11FPACK:
        LANES o->v[l] = f11_from_f16(a[l] & 0xffff) |
                        f11_from_f16(a[l] >> 16) << 11 |
                        f10_from_f16(b[l] & 0xffff) << 22;
        break;
    case V3D_QPU_A_BALLOT: {
        uint16_t act = xlane_active(q, cond);
        uint32_t m = 0;
        LANES {
            if ((act & (1u << l)) && a[l]) {
                m |= 1u << l;
            }
        }
        LANES o->v[l] = m;
        break;
    }
    case V3D_QPU_A_BCASTF: {
        int f = first_lane(xlane_active(q, cond));
        LANES o->v[l] = f >= 0 ? a[f] : 0;
        break;
    }
    case V3D_QPU_A_ALLEQ:
    case V3D_QPU_A_ALLFEQ: {
        uint16_t act = xlane_active(q, cond);
        int f = first_lane(act);
        bool eq = true;
        LANES {
            if (!(act & (1u << l))) {
                continue;
            }
            if (op == V3D_QPU_A_ALLEQ ? a[l] != a[f] : FA != v3d_uif(a[f])) {
                eq = false;
            }
        }
        LANES o->v[l] = eq;
        break;
    }
    case V3D_QPU_A_ROTQ:
        LANES o->v[l] = a[(l & ~3) | ((l + b[0]) & 3)];
        break;
    case V3D_QPU_A_ROT:
        LANES o->v[l] = a[(l + b[0]) & 15];
        break;
    case V3D_QPU_A_SHUFFLE:
        LANES o->v[l] = a[b[l] & 15];
        break;
    case V3D_QPU_A_SETNNMODE_UU:
    case V3D_QPU_A_SETNNMODE_SU:
    case V3D_QPU_A_SETNNMODE_US:
    case V3D_QPU_A_SETNNMODE_SS:
        o->has_dst = false;
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "v3d: QPU add op %s not implemented\n",
                      v3d_qpu_add_op_name(op));
        LANES o->v[l] = 0;
        break;
    }
    return true;
}

static void do_mul(V3DQPU *q, const struct v3d_qpu_instr *in,
                   const uint32_t *a, const uint32_t *b, AluOut *restrict o)
{
    enum v3d_qpu_mul_op op = in->alu.mul.op;

    o->ftype = FL_INT;
    o->carry = 0;
    o->has_dst = true;

    switch (op) {
    case V3D_QPU_M_ADD:
        LANES {
            uint64_t r = (uint64_t)a[l] + b[l];
            o->v[l] = r;
            if (r >> 32) {
                o->carry |= 1u << l;
            }
        }
        break;
    case V3D_QPU_M_SUB:
        LANES {
            o->v[l] = a[l] - b[l];
            if (a[l] < b[l]) {
                o->carry |= 1u << l;
            }
        }
        break;
    case V3D_QPU_M_UMUL24:
    case V3D_QPU_M_UMUL24_RTOP0:
        LANES {
            o->v[l] = (a[l] & 0xffffff) * (b[l] & 0xffffff) + q->rtop[l];
            q->rtop[l] = 0;
        }
        break;
    case V3D_QPU_M_SMUL24:
        LANES o->v[l] = (uint32_t)(sextract32(a[l], 0, 24) *
                                   sextract32(b[l], 0, 24));
        break;
    case V3D_QPU_M_MULTOP:
        o->has_dst = false;
        LANES q->rtop[l] = a[l] * b[l] - (a[l] & 0xffffff) * (b[l] & 0xffffff);
        break;
    case V3D_QPU_M_FMUL:
        o->ftype = FL_FLOAT;
        LANES o->v[l] = v3d_fui(FA * FB);
        break;
    case V3D_QPU_M_VFMUL:
        LANES o->v[l] = vf16_op(a[l], b[l], f_mul);
        break;
    case V3D_QPU_M_MOV:
        LANES o->v[l] = a[l];
        break;
    case V3D_QPU_M_FMOV:
        o->ftype = FL_FLOAT;
        LANES o->v[l] = a[l];
        break;
    case V3D_QPU_M_NOP:
        o->has_dst = false;
        break;
    case V3D_QPU_M_FTOUNORM16:
        LANES o->v[l] = unorm_to_bits(FA, 16);
        break;
    case V3D_QPU_M_FTOSNORM16:
        LANES o->v[l] = snorm_to_bits(FA, 16);
        break;
    case V3D_QPU_M_VFTOUNORM8:
        LANES o->v[l] = unorm_to_bits(v3d_f16_to_f32(a[l] & 0xffff), 8) |
                        unorm_to_bits(v3d_f16_to_f32(a[l] >> 16), 8) << 16;
        break;
    case V3D_QPU_M_VFTOSNORM8:
        LANES o->v[l] = snorm_to_bits(v3d_f16_to_f32(a[l] & 0xffff), 8) |
                        snorm_to_bits(v3d_f16_to_f32(a[l] >> 16), 8) << 16;
        break;
    case V3D_QPU_M_FUNPACKUNORMLO:
        o->ftype = FL_FLOAT;
        LANES o->v[l] = v3d_fui((a[l] & 0xffff) / 65535.0f);
        break;
    case V3D_QPU_M_FUNPACKUNORMHI:
        o->ftype = FL_FLOAT;
        LANES o->v[l] = v3d_fui((a[l] >> 16) / 65535.0f);
        break;
    case V3D_QPU_M_FUNPACKSNORMLO:
        o->ftype = FL_FLOAT;
        LANES o->v[l] = v3d_fui(MAX((int16_t)a[l] / 32767.0f, -1.0f));
        break;
    case V3D_QPU_M_FUNPACKSNORMHI:
        o->ftype = FL_FLOAT;
        LANES o->v[l] = v3d_fui(MAX((int16_t)(a[l] >> 16) / 32767.0f, -1.0f));
        break;
    case V3D_QPU_M_VFTOUNORM10LO:
        LANES o->v[l] = vf16_op(vfsat(a[l]), 0x03ff03ff, f_mul);
        break;
    case V3D_QPU_M_VFTOUNORM10HI:
        LANES o->v[l] = vf16_op(vfsat(a[l]), 0x000303ff, f_mul);
        break;
    case V3D_QPU_M_V8DOT:
        LANES {
            int32_t sum = 0;
            for (int i = 0; i < 4; i++) {
                int32_t x = (a[l] >> (i * 8)) & 0xff;
                int32_t y = (b[l] >> (i * 8)) & 0xff;
                if (q->nnmode & 2) {
                    x = (int8_t)x;
                }
                if (q->nnmode & 1) {
                    y = (int8_t)y;
                }
                sum += x * y;
            }
            o->v[l] = sum;
        }
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "v3d: QPU mul op %s not implemented\n",
                      v3d_qpu_mul_op_name(op));
        LANES o->v[l] = 0;
        break;
    }
}
#undef FA
#undef FB

/* Flag computation */
static void flags_of(const AluOut *o, uint16_t *z, uint16_t *n, uint16_t *c)
{
    uint16_t zz = 0, nn = 0;

    *c = o->carry;
    if (o->ftype == FL_FLOAT) {
        LANES {
            float f = v3d_uif(o->v[l]);
            zz |= (f == 0.0f) << l;
            nn |= (f < 0.0f) << l;
        }
    } else {
        LANES {
            zz |= (o->v[l] == 0) << l;
            nn |= (o->v[l] >> 31) << l;
        }
    }
    *z = zz;
    *n = nn;
}

static void apply_flags(V3DQPU *q, const AluOut *o, enum v3d_qpu_pf pf,
                        enum v3d_qpu_uf uf)
{
    uint16_t z, n, c, x = 0;

    if (pf == V3D_QPU_PF_NONE && uf == V3D_QPU_UF_NONE) {
        return;
    }
    flags_of(o, &z, &n, &c);
    if (pf != V3D_QPU_PF_NONE) {
        switch (pf) {
        case V3D_QPU_PF_PUSHZ:
            x = z;
            break;
        case V3D_QPU_PF_PUSHN:
            x = n;
            break;
        case V3D_QPU_PF_PUSHC:
            x = c;
            break;
        default:
            break;
        }
        q->fb = q->fa;
        q->fa = x;
        return;
    }
    switch (uf) {
    case V3D_QPU_UF_ANDZ:
        q->fa &= z;
        break;
    case V3D_QPU_UF_ANDNZ:
        q->fa &= ~z;
        break;
    case V3D_QPU_UF_NORNZ:
        q->fa = ~q->fa & z;
        break;
    case V3D_QPU_UF_NORZ:
        q->fa = ~q->fa & ~z;
        break;
    case V3D_QPU_UF_ANDN:
        q->fa &= n;
        break;
    case V3D_QPU_UF_ANDNN:
        q->fa &= ~n;
        break;
    case V3D_QPU_UF_NORNN:
        q->fa = ~q->fa & n;
        break;
    case V3D_QPU_UF_NORN:
        q->fa = ~q->fa & ~n;
        break;
    case V3D_QPU_UF_ANDC:
        q->fa &= c;
        break;
    case V3D_QPU_UF_ANDNC:
        q->fa &= ~c;
        break;
    case V3D_QPU_UF_NORNC:
        q->fa = ~q->fa & c;
        break;
    case V3D_QPU_UF_NORC:
        q->fa = ~q->fa & ~c;
        break;
    default:
        break;
    }
}

static uint32_t pack_out(uint32_t old, uint32_t v,
                         enum v3d_qpu_output_pack p)
{
    switch (p) {
    case V3D_QPU_PACK_L:
        return (old & 0xffff0000) | v3d_f32_to_f16(v3d_uif(v));
    case V3D_QPU_PACK_H:
        return (old & 0xffff) | ((uint32_t)v3d_f32_to_f16(v3d_uif(v)) << 16);
    default:
        return v;
    }
}

/* Uniform consumed by a magic write, if any; fetched once per instruction */
typedef struct InstCtx {
    bool unif_loaded;
    uint32_t unif;
} InstCtx;

static uint32_t ctx_unif(V3DQPU *q, InstCtx *ctx)
{
    if (!ctx->unif_loaded) {
        ctx->unif = unif_next(q);
        ctx->unif_loaded = true;
    }
    return ctx->unif;
}

static void magic_write(V3DQPU *q, InstCtx *ctx, uint8_t waddr,
                        const uint32_t *v, uint16_t cond)
{
    V3DTMUState *t = &q->tmu;

    switch (waddr) {
    case V3D_QPU_WADDR_NOP:
        break;
    case V3D_QPU_WADDR_TLB:
    case V3D_QPU_WADDR_TLBU: {
        bool has_cfg = waddr == V3D_QPU_WADDR_TLBU;
        uint32_t cfg = has_cfg ? ctx_unif(q, ctx) : ~0u;
        if (q->env && q->env->tlb_write) {
            q->env->tlb_write(q, v, cond, has_cfg, cfg);
        }
        break;
    }
    case V3D_QPU_WADDR_UNIFA: {
        int f = first_lane(cond);
        q->unifa = v[f < 0 ? 0 : f];
        break;
    }
    case V3D_QPU_WADDR_TMUD:
        if (t->nd < 8) {
            memcpy(t->d[t->nd], v, sizeof(uint32_t) * V3D_LANES);
            t->nd++;
        }
        break;
    case V3D_QPU_WADDR_TMUA:
        tmu_general(q, v, cond, ~0u);
        break;
    case V3D_QPU_WADDR_TMUAU:
        tmu_general(q, v, cond, ctx_unif(q, ctx));
        break;
    case V3D_QPU_WADDR_SYNC:
        break;
    case V3D_QPU_WADDR_SYNCU:
        ctx_unif(q, ctx);
        break;
    case V3D_QPU_WADDR_SYNCB:
        q->barrier_pending = true;
        break;
    case V3D_QPU_WADDR_VPMU:
        ctx_unif(q, ctx);
        break;
    case V3D_QPU_WADDR_TMUC:
        break;
    case V3D_QPU_WADDR_TMUT:
        memcpy(t->t, v, sizeof(t->t));
        t->written |= V3D_TMU_W_T;
        break;
    case V3D_QPU_WADDR_TMUR:
        memcpy(t->r, v, sizeof(t->r));
        t->written |= V3D_TMU_W_R;
        break;
    case V3D_QPU_WADDR_TMUI:
        memcpy(t->i, v, sizeof(t->i));
        t->written |= V3D_TMU_W_I;
        break;
    case V3D_QPU_WADDR_TMUB:
        memcpy(t->b, v, sizeof(t->b));
        t->written |= V3D_TMU_W_B;
        break;
    case V3D_QPU_WADDR_TMUDREF:
        memcpy(t->dref, v, sizeof(t->dref));
        t->written |= V3D_TMU_W_DREF;
        break;
    case V3D_QPU_WADDR_TMUOFF:
        memcpy(t->off, v, sizeof(t->off));
        t->written |= V3D_TMU_W_OFF;
        break;
    case V3D_QPU_WADDR_TMUS:
    case V3D_QPU_WADDR_TMUSCM:
    case V3D_QPU_WADDR_TMUSF:
    case V3D_QPU_WADDR_TMUSLOD:
    case V3D_QPU_WADDR_TMUHS:
    case V3D_QPU_WADDR_TMUHSCM:
    case V3D_QPU_WADDR_TMUHSF:
    case V3D_QPU_WADDR_TMUHSLOD:
        v3d_tmu_texture(q, waddr, cond, v);
        t->nd = 0;
        t->written = 0;
        t->ncfg = 0;
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "v3d: QPU magic write %d not implemented\n",
                      waddr);
        break;
    }
}

static void write_dst(V3DQPU *q, InstCtx *ctx, uint8_t waddr, bool magic,
                      enum v3d_qpu_output_pack pack, const uint32_t *v,
                      uint16_t cond)
{
    if (magic) {
        magic_write(q, ctx, waddr, v, cond);
        return;
    }
    uint32_t *r = q->rf[waddr & 63];
    q->rf_dirty |= 1ull << (waddr & 63);
    if (cond == 0xffff && pack == V3D_QPU_PACK_NONE) {
        memcpy(r, v, sizeof(uint32_t) * V3D_LANES);
        return;
    }
    LANES {
        if (cond & (1u << l)) {
            r[l] = pack_out(r[l], v[l], pack);
        }
    }
}

static bool branch_cond(V3DQPU *q, const struct v3d_qpu_instr *in)
{
    uint16_t consider = 0xffff;
    uint16_t a = q->fa;

    if (in->branch.msfign == V3D_QPU_MSFIGN_P) {
        consider = 0;
        LANES {
            if (q->msf[l]) {
                consider |= 1u << l;
            }
        }
    } else if (in->branch.msfign == V3D_QPU_MSFIGN_Q) {
        consider = 0;
        for (int i = 0; i < 4; i++) {
            for (int j = 0; j < 4; j++) {
                if (q->msf[i * 4 + j]) {
                    consider |= 0xfu << (i * 4);
                }
            }
        }
    }
    switch (in->branch.cond) {
    case V3D_QPU_BRANCH_COND_ALWAYS:
        return true;
    case V3D_QPU_BRANCH_COND_A0:
        return a & 1;
    case V3D_QPU_BRANCH_COND_NA0:
        return !(a & 1);
    case V3D_QPU_BRANCH_COND_ALLA:
        return (a & consider) == consider;
    case V3D_QPU_BRANCH_COND_ANYNA:
        return (~a & consider) != 0;
    case V3D_QPU_BRANCH_COND_ANYA:
        return (a & consider) != 0;
    case V3D_QPU_BRANCH_COND_ALLNA:
        return (a & consider) == 0;
    default:
        return false;
    }
}

static void qpu_trace(V3DQPU *q, uint32_t pc, uint64_t raw)
{
    const char *s = v3d_qpu_disasm(&v3d71_devinfo, raw);
    fprintf(stderr, "v3d: qpu %08x: %s\n", pc, s);
    free((void *)s);
}

/* Execute one instruction */
static bool qpu_step(V3DQPU *q)
{
    uint32_t pc = q->pc;
    uint64_t raw;
    const DecodedInst *di;
    const struct v3d_qpu_instr *in;
    InstCtx ctx = { 0 };
    bool rf0_was_pending = q->rf0_pending;

    if (q->code_page != pc >> 12) {
        q->code_page = pc >> 12;
        q->code_host = v3d_mem_page(q->mem, pc & ~0xfffu, false);
    }
    if ((pc & 0xfff) <= 0xff8) {
        raw = ldq_le_p(q->code_host + (pc & 0xfff));
    } else {
        raw = ldq_le_p(v3d_mem_page(q->mem, pc, false));
    }
    di = qpu_decode(raw);
    in = di ? &di->in : NULL;
    if (!in) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "v3d: undecodable QPU instruction %016" PRIx64
                      " at %08x\n", raw, pc);
        return false;
    }
    if (unlikely(q->s->debug & V3D_DBG_QPU)) {
        qpu_trace(q, pc, raw);
    }
    q->pc += 8;
    q->icount++;

    if (in->type == V3D_QPU_INSTR_TYPE_BRANCH) {
        uint32_t ubval = 0;
        if (in->branch.ub) {
            ubval = unif_next(q);
        }
        if (branch_cond(q, in)) {
            uint32_t target;
            switch (in->branch.bdi) {
            case V3D_QPU_BRANCH_DEST_ABS:
                target = in->branch.offset;
                break;
            case V3D_QPU_BRANCH_DEST_REL:
                target = pc + 32 + in->branch.offset;
                break;
            case V3D_QPU_BRANCH_DEST_LINK_REG:
                target = q->lr;
                break;
            default:
                target = q->rf[in->branch.raddr_a & 63][0];
                break;
            }
            if (in->branch.ub) {
                switch (in->branch.bdu) {
                case V3D_QPU_BRANCH_DEST_ABS:
                    q->unif = ubval;
                    break;
                case V3D_QPU_BRANCH_DEST_REL:
                    q->unif = q->unif + ubval;
                    break;
                case V3D_QPU_BRANCH_DEST_REGFILE:
                    q->unif = q->rf[in->branch.raddr_a & 63][0];
                    break;
                default:
                    break;
                }
            }
            q->lr = pc + 32;
            q->branch_target = target;
            q->branch_cd = 4;
        }
        goto delays;
    }

    {
        const struct v3d_qpu_sig *sig = &in->sig;
        /* operands an operation does not have read as zero */
        static const uint32_t none[V3D_LANES];
        QEMU_UNINITIALIZED uint32_t a0b[V3D_LANES], b0b[V3D_LANES];
        QEMU_UNINITIALIZED uint32_t a1b[V3D_LANES], b1b[V3D_LANES];
        const uint32_t *a0 = none, *b0 = none, *a1 = none, *b1 = none;
        AluOut ao, mo;
        uint16_t acond = cond_mask(q, in->flags.ac);
        uint16_t mcond = cond_mask(q, in->flags.mc);
        int an = di->an;
        int mn = di->mn;
        QEMU_UNINITIALIZED uint32_t sigval[V3D_LANES], rf0val[V3D_LANES];
        bool sig_write = false;
        bool sig_rf0 = false;
        QEMU_UNINITIALIZED uint32_t vary_c[V3D_LANES];
        bool have_vary = false;

        /* sources */
        if (an > 0) {
            a0 = read_src(q, in->alu.add.a.raddr, di->imm[0], di->immv[0],
                          in->alu.add.a.unpack, a0b);
        }
        if (an > 1) {
            b0 = read_src(q, in->alu.add.b.raddr, di->imm[1], di->immv[1],
                          in->alu.add.b.unpack, b0b);
        }
        if (mn > 0) {
            a1 = read_src(q, in->alu.mul.a.raddr, di->imm[2], di->immv[2],
                          in->alu.mul.a.unpack, a1b);
        }
        if (mn > 1) {
            b1 = read_src(q, in->alu.mul.b.raddr, di->imm[3], di->immv[3],
                          in->alu.mul.b.unpack, b1b);
        }

        /*
         * Signals that load values.  ldunif/ldunifa write rf0 implicitly
         * and may be combined with one signal that has a write address
         * (ldtmu, ldvary, ...), so they are kept apart.
         */
        if (sig->ldunif || sig->ldunifrf) {
            uint32_t v = unif_next(q);
            if (sig->ldunif) {
                LANES rf0val[l] = v;
                sig_rf0 = true;
            } else {
                LANES sigval[l] = v;
                sig_write = true;
            }
        } else if (sig->ldunifa || sig->ldunifarf) {
            uint32_t v = v3d_ld32(q->mem, q->unifa);
            q->unifa += 4;
            if (sig->ldunifa) {
                LANES rf0val[l] = v;
                sig_rf0 = true;
            } else {
                LANES sigval[l] = v;
                sig_write = true;
            }
        }
        if (sig->ldtmu) {
            if (q->tmu_count) {
                memcpy(sigval, q->tmu_fifo[q->tmu_head], sizeof(sigval));
                q->tmu_head = (q->tmu_head + 1) % V3D_TMU_FIFO;
                q->tmu_count--;
            } else {
                qemu_log_mask(LOG_GUEST_ERROR, "v3d: ldtmu with empty FIFO\n");
                memset(sigval, 0, sizeof(sigval));
            }
            sig_write = true;
        }
        if (sig->ldvary) {
            if (q->env && q->env->ldvary) {
                q->env->ldvary(q, sigval, vary_c);
            } else {
                memset(sigval, 0, sizeof(sigval));
                memset(vary_c, 0, sizeof(vary_c));
            }
            sig_write = true;
            have_vary = true;
        }
        if (sig->ldtlb || sig->ldtlbu) {
            bool has_cfg = sig->ldtlbu;
            uint32_t cfg = has_cfg ? ctx_unif(q, &ctx) : ~0u;
            if (q->env && q->env->tlb_read) {
                q->env->tlb_read(q, sigval, has_cfg, cfg);
            } else {
                memset(sigval, 0, sizeof(sigval));
            }
            sig_write = true;
        }
        if (sig->wrtmuc) {
            uint32_t v = ctx_unif(q, &ctx);
            if (q->tmu.ncfg < 3) {
                q->tmu.cfg[q->tmu.ncfg++] = v;
            }
        }

        /* ALU */
        do_add(q, in, a0, b0, acond, &ao);
        do_mul(q, in, a1, b1, &mo);

        if (in->alu.add.op == V3D_QPU_A_SETNNMODE_UU) {
            q->nnmode = 0;
        } else if (in->alu.add.op == V3D_QPU_A_SETNNMODE_SU) {
            q->nnmode = 2;
        } else if (in->alu.add.op == V3D_QPU_A_SETNNMODE_US) {
            q->nnmode = 1;
        } else if (in->alu.add.op == V3D_QPU_A_SETNNMODE_SS) {
            q->nnmode = 3;
        }

        /* write back */
        if (ao.has_dst && di->add_dst) {
            write_dst(q, &ctx, in->alu.add.waddr, in->alu.add.magic_write,
                      in->alu.add.output_pack, ao.v, acond);
        }
        if (mo.has_dst && di->mul_dst) {
            write_dst(q, &ctx, in->alu.mul.waddr, in->alu.mul.magic_write,
                      in->alu.mul.output_pack, mo.v, mcond);
        }
        if (sig_rf0) {
            memcpy(q->rf[0], rf0val, sizeof(rf0val));
            q->rf_dirty |= 1;
        }
        if (sig_write) {
            if (in->sig_magic) {
                magic_write(q, &ctx, in->sig_addr, sigval, 0xffff);
            } else {
                memcpy(q->rf[in->sig_addr & 63], sigval, sizeof(sigval));
                q->rf_dirty |= 1ull << (in->sig_addr & 63);
            }
        }
        apply_flags(q, &ao, in->flags.apf, in->flags.auf);
        apply_flags(q, &mo, in->flags.mpf, in->flags.muf);

        /* delayed rf0 write from the previous ldvary */
        if (rf0_was_pending) {
            memcpy(q->rf[0], q->rf0_val, sizeof(q->rf0_val));
            q->rf_dirty |= 1;
            q->rf0_pending = false;
        }
        if (have_vary) {
            memcpy(q->rf0_val, vary_c, sizeof(vary_c));
            q->rf0_pending = true;
        }

        /* thread switch / end */
        if (sig->thrsw) {
            if (q->prev_thrsw) {
                q->final_after_switch = true;
                q->prev_thrsw = false;
            } else if (q->in_final) {
                q->end_cd = 3;
            } else {
                q->switch_cd = 3;
                q->prev_thrsw = true;
            }
        } else {
            q->prev_thrsw = false;
        }
    }

delays:
    if (q->branch_cd && --q->branch_cd == 0) {
        q->pc = q->branch_target;
    }
    if (q->switch_cd && --q->switch_cd == 0) {
        if (q->final_after_switch) {
            q->in_final = true;
            q->final_after_switch = false;
        }
    }
    if (q->barrier_pending) {
        /* TSY barrier: the QPU stalls until the supergroup arrives */
        q->barrier_pending = false;
        q->at_barrier = true;
    }
    if (q->end_cd && --q->end_cd == 0) {
        q->ended = true;
    }
    return true;
}
#undef LANES

bool v3d_qpu_run(V3DQPU *q, uint64_t budget)
{
    uint64_t end = q->icount + budget;

    q->at_barrier = false;
    while (!q->ended && !q->at_barrier) {
        if (!qpu_step(q)) {
            q->fault = true;
            q->ended = true;
            return false;
        }
        if (q->icount >= end) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "v3d: shader exceeded its instruction budget "
                          "(pc %08x)\n", q->pc);
            q->fault = true;
            q->ended = true;
            return false;
        }
    }
    return true;
}
