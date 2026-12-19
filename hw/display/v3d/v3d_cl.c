/*
 * Broadcom V3D 7.1 GPU: control list execution (binning and rendering)
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The binning job is not emulated literally: instead of running the
 * coordinate shaders and writing tile lists into the tile allocation
 * memory, the binning control list is walked to record every draw call
 * together with a snapshot of the state that applies to it.  The record
 * is keyed by the tile allocation address (CT0QMA), which the render
 * control list names again in MULTICORE_RENDERING_TILE_LIST_SET_BASE.
 * BRANCH_TO_IMPLICIT_TILE_LIST in the render list then rasterises the
 * recorded draws clipped to the current tile, which gives the same result
 * as replaying the per-tile lists the hardware would have built.
 *
 * Packet layouts are Mesa's src/broadcom/cle/v3d_packet.xml (V3D 7.1).
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "v3d_render.h"
#include "v3d_tiling.h"

/*
 * Binning may run ahead of rendering (Mesa only makes render jobs wait for
 * the previous job): keep the lists of that many jobs.
 */
#define V3D_BIN_SLOTS       64
#define V3D_CL_MAX_PACKETS  (1u << 24)
#define V3D_CL_STACK        8

struct V3DBinCache {
    V3DBinList list[V3D_BIN_SLOTS];
    uint64_t seq;
};

/* Packet lengths in bytes, including the opcode; 0 = invalid */
static const uint8_t v3d_pkt_len[256] = {
    [0] = 1, [1] = 1, [4] = 1, [5] = 1, [6] = 1, [7] = 1, [8] = 1,
    [9] = 1, [10] = 1, [11] = 1, [12] = 1, [13] = 1, [14] = 2,
    [15] = 5, [16] = 5, [17] = 5, [18] = 1, [19] = 1, [20] = 9,
    [21] = 2, [22] = 8, [23] = 3, [25] = 1, [26] = 1, [27] = 1,
    [29] = 13, [30] = 13, [31] = 1, [32] = 10, [33] = 11, [34] = 14,
    [36] = 10, [37] = 11, [38] = 14, [39] = 14, [43] = 9, [44] = 9,
    [54] = 5, [55] = 5, [56] = 2, [57] = 5, [64] = 5, [65] = 5,
    [66] = 5, [67] = 5, [71] = 2, [72] = 5, [73] = 9, [74] = 2,
    [75] = 1, [76] = 3, [77] = 10, [80] = 6, [83] = 2, [84] = 5,
    [86] = 9, [87] = 5, [88] = 1, [89] = 5, [91] = 5, [92] = 5,
    [93] = 9, [96] = 4, [97] = 1, [98] = 5, [99] = 1, [100] = 5,
    [104] = 5, [105] = 5, [106] = 9, [107] = 9, [108] = 9, [109] = 9,
    [110] = 9, [111] = 9, [112] = 9, [119] = 2, [120] = 9, [121] = 9,
    [122] = 9, [123] = 5, [124] = 4, [125] = 1, [126] = 2,
};

enum {
    OP_HALT = 0, OP_NOP = 1, OP_FLUSH = 4, OP_START_TILE_BINNING = 6,
    OP_END_OF_RENDERING = 13, OP_BRANCH = 16, OP_BRANCH_TO_SUB_LIST = 17,
    OP_RETURN = 18, OP_START_GENERIC_TILE_LIST = 20,
    OP_BRANCH_TO_IMPLICIT_TILE_LIST = 21, OP_SUPERTILE_COORDINATES = 23,
    OP_CLEAR_RENDER_TARGETS = 25, OP_END_OF_LOADS = 26,
    OP_END_OF_TILE_MARKER = 27, OP_STORE = 29, OP_LOAD = 30,
    OP_INDEXED_PRIM_LIST = 32, OP_INDIRECT_INDEXED = 33,
    OP_INDEXED_INSTANCED = 34, OP_VERTEX_ARRAY_PRIMS = 36,
    OP_INDIRECT_VERTEX_ARRAY = 37, OP_VERTEX_ARRAY_INSTANCED = 38,
    OP_VERTEX_ARRAY_SINGLE_INSTANCE = 39, OP_BASE_VERTEX_BASE_INSTANCE = 43,
    OP_INDEX_BUFFER_SETUP = 44, OP_GL_SHADER_STATE = 64,
    OP_GL_SHADER_STATE_TS_GS = 67, OP_TF_SPECS = 74,
    OP_PRIM_COUNTS_FEEDBACK = 72, OP_TF_BUFFER = 73,
    OP_STENCIL_CFG = 80, OP_BLEND_ENABLES = 83, OP_BLEND_CFG = 84,
    OP_BLEND_CONSTANT_COLOR = 86, OP_COLOR_WRITE_MASKS = 87,
    OP_ZERO_ALL_CENTROID = 88, OP_CENTROID_FLAGS = 89,
    OP_SAMPLE_STATE = 91, OP_OCCLUSION_QUERY_COUNTER = 92,
    OP_DEPTH_BOUNDS = 93, OP_CFG_BITS = 96, OP_ZERO_ALL_FLAT = 97,
    OP_FLAT_SHADE_FLAGS = 98, OP_ZERO_ALL_NONPERSP = 99,
    OP_NON_PERSPECTIVE_FLAGS = 100, OP_POINT_SIZE = 104,
    OP_LINE_WIDTH = 105, OP_DEPTH_OFFSET = 106, OP_CLIP_WINDOW = 107,
    OP_VIEWPORT_OFFSET = 108, OP_CLIPPER_Z_MIN_MAX = 109,
    OP_CLIPPER_XY_SCALING = 110, OP_CLIPPER_Z_SCALE_OFFSET = 111,
    OP_CLIPPER_Z_SCALE_OFFSET_NG = 112, OP_NUMBER_OF_LAYERS = 119,
    OP_TILE_BINNING_MODE_CFG = 120, OP_TILE_RENDERING_MODE_CFG = 121,
    OP_SUPERTILE_CFG = 122, OP_TILE_LIST_SET_BASE = 123,
    OP_TILE_COORDINATES = 124, OP_TILE_COORDINATES_IMPLICIT = 125,
};

/* A control list reader with sub-list calls */
typedef struct CLReader {
    BCM2712V3DState *s;
    V3DMem *mem;
    int ct;
    uint32_t addr, end;
    uint32_t stack[V3D_CL_STACK];
    int sp;
    uint32_t count;
    uint8_t pkt[16];
    V3DTFState *tf;             /* bin: transform feedback state */
    uint32_t counted;           /* bin: draws counted into the prim counts */
} CLReader;

/* Fetch the next packet; false at the end of the list or on error */
static bool cl_next(CLReader *r)
{
    uint8_t op;
    uint32_t len;

    if (r->addr == r->end && r->sp == 0) {
        return false;
    }
    if (++r->count > V3D_CL_MAX_PACKETS) {
        qemu_log_mask(LOG_GUEST_ERROR, "v3d: CL%d too long, aborting\n",
                      r->ct);
        return false;
    }
    v3d_mem_read(r->mem, r->addr, &op, 1);
    len = v3d_pkt_len[op];
    if (!len) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "v3d: CL%d unknown packet %u at 0x%08x\n",
                      r->ct, op, r->addr);
        return false;
    }
    memset(r->pkt, 0, sizeof(r->pkt));
    v3d_mem_read(r->mem, r->addr, r->pkt, len);
    v3d_dbg(r->s, V3D_DBG_CL, "CL%d %08x: op %u\n", r->ct, r->addr, op);
    r->addr += len;
    if ((r->count & 0xfff) == 0) {
        v3d_report_ct_progress(r->s, r->ct, r->addr);
    }
    return true;
}

/* Control flow packets common to all lists; true if handled */
static bool cl_flow(CLReader *r)
{
    uint32_t target = ldl_le_p(r->pkt + 1);

    switch (r->pkt[0]) {
    case OP_BRANCH:
        r->addr = target;
        return true;
    case OP_BRANCH_TO_SUB_LIST:
        if (r->sp >= V3D_CL_STACK) {
            qemu_log_mask(LOG_GUEST_ERROR, "v3d: CL sub-list overflow\n");
            return true;
        }
        r->stack[r->sp++] = r->addr;
        r->addr = target;
        return true;
    case OP_RETURN:
        if (r->sp > 0) {
            r->addr = r->stack[--r->sp];
        }
        return true;
    case OP_NOP:
        return true;
    default:
        return false;
    }
}

/* ------------------------------------------------------------------ */
/* Binning */

static V3DBinCache *bin_cache(BCM2712V3DState *s)
{
    if (!s->bins) {
        s->bins = g_new0(V3DBinCache, 1);
    }
    return s->bins;
}

/*
 * The bin and render units run on different threads: the cache is
 * protected by bins_lock, and a list being filled or rendered is busy and
 * never recycled.
 */
static V3DBinList *bin_new(BCM2712V3DState *s, uint32_t key)
{
    V3DBinCache *c;
    V3DBinList *victim = NULL;

    qemu_mutex_lock(&s->bins_lock);
    c = bin_cache(s);
    for (int i = 0; i < V3D_BIN_SLOTS; i++) {
        V3DBinList *b = &c->list[i];
        if (b->busy) {
            continue;
        }
        if (b->valid && b->key == key) {
            victim = b;
            break;
        }
        if (!victim || !b->valid || (victim->valid && b->seq < victim->seq)) {
            victim = b;
        }
    }
    if (!victim) {
        qemu_mutex_unlock(&s->bins_lock);
        qemu_log_mask(LOG_GUEST_ERROR, "v3d: no free binning slot\n");
        return NULL;
    }
    if (victim->valid && victim->key != key) {
        qemu_log_mask(LOG_UNIMP, "v3d: binning ran %u jobs ahead of rendering:"
                      " dropping the list of %08x\n", V3D_BIN_SLOTS,
                      victim->key);
    }
    /* an older list for the same tile allocation is now stale */
    for (int i = 0; i < V3D_BIN_SLOTS; i++) {
        if (&c->list[i] != victim && !c->list[i].busy &&
            c->list[i].key == key) {
            c->list[i].valid = false;
        }
    }
    if (!victim->draws) {
        victim->draws = g_array_new(false, false, sizeof(V3DDraw));
    }
    g_array_set_size(victim->draws, 0);
    victim->key = key;
    victim->valid = false;
    victim->busy = true;
    victim->width = victim->height = 0;
    victim->layers = 1;
    victim->seq = ++c->seq;
    qemu_mutex_unlock(&s->bins_lock);
    return victim;
}

/* Take the binned list for a tile allocation address for rendering */
V3DBinList *v3d_bin_acquire(BCM2712V3DState *s, uint32_t key)
{
    V3DBinCache *c;
    V3DBinList *r = NULL;

    qemu_mutex_lock(&s->bins_lock);
    c = bin_cache(s);
    for (int i = 0; i < V3D_BIN_SLOTS; i++) {
        V3DBinList *b = &c->list[i];
        if (b->valid && !b->busy && b->key == key) {
            b->busy = true;
            r = b;
            break;
        }
    }
    qemu_mutex_unlock(&s->bins_lock);
    return r;
}

/* Done with a list: consumed (rendered) lists are dropped */
void v3d_bin_release(BCM2712V3DState *s, V3DBinList *b, bool consumed)
{
    qemu_mutex_lock(&s->bins_lock);
    b->busy = false;
    b->valid = !consumed;
    qemu_mutex_unlock(&s->bins_lock);
}

static void apply_flag_packet(uint32_t *bits, const uint8_t *p)
{
    unsigned group = p[1] & 0xf;
    unsigned lower = (p[1] >> 4) & 3;
    unsigned higher = (p[1] >> 6) & 3;
    uint32_t flags = p[2] | p[3] << 8 | p[4] << 16;

    for (unsigned i = 0; i < V3D_MAX_VARYINGS; i++) {
        unsigned g = i / 24;
        bool set;
        if (g == group) {
            set = flags & (1u << (i % 24));
        } else {
            unsigned act = g < group ? lower : higher;
            if (act == 0) {
                continue;
            }
            set = act == 2;
        }
        if (set) {
            bits[i / 32] |= 1u << (i % 32);
        } else {
            bits[i / 32] &= ~(1u << (i % 32));
        }
    }
}

static void draw_state_init(V3DDrawState *st)
{
    memset(st, 0, sizeof(*st));
    st->color_mask = 0;
    st->point_size = 1.0f;
    st->line_width = 1.0f;
    st->sample_mask = 0xf;
    st->zmax = 1.0f;
    st->vp_zscale = 1.0f;
    for (int i = 0; i < 2; i++) {
        st->stencil[i].func = 7;
        st->stencil[i].sfail = st->stencil[i].zfail = st->stencil[i].pass = 1;
        st->stencil[i].mask = st->stencil[i].wmask = 0xff;
    }
}

static void bin_state(V3DDrawState *st, const uint8_t *p)
{
    switch (p[0]) {
    case OP_STENCIL_CFG: {
        struct V3D71_STENCIL_CFG v;
        V3D71_STENCIL_CFG_unpack(p, &v);
        for (int i = 0; i < 2; i++) {
            if (i == 0 ? !v.front_config : !v.back_config) {
                continue;
            }
            st->stencil[i].func = v.stencil_test_function;
            st->stencil[i].sfail = v.stencil_test_fail_op;
            st->stencil[i].zfail = v.depth_test_fail_op;
            st->stencil[i].pass = v.stencil_pass_op;
            st->stencil[i].ref = v.stencil_ref_value;
            st->stencil[i].mask = v.stencil_test_mask;
            st->stencil[i].wmask = v.stencil_write_mask;
        }
        break;
    }
    case OP_BLEND_ENABLES:
        st->blend_enables = p[1];
        break;
    case OP_BLEND_CFG: {
        struct V3D71_BLEND_CFG v;
        V3D71_BLEND_CFG_unpack(p, &v);
        for (int rt = 0; rt < V3D_MAX_RT; rt++) {
            if (v.render_target_mask & (1u << rt)) {
                V3DBlendCfg *b = &st->blend[rt];
                b->cmode = v.color_blend_mode;
                b->csrc = v.color_blend_src_factor;
                b->cdst = v.color_blend_dst_factor;
                b->amode = v.alpha_blend_mode;
                b->asrc = v.alpha_blend_src_factor;
                b->adst = v.alpha_blend_dst_factor;
            }
        }
        break;
    }
    case OP_BLEND_CONSTANT_COLOR:
        for (int i = 0; i < 4; i++) {
            st->blend_color[i] = v3d_f16_to_f32(lduw_le_p(p + 1 + i * 2));
        }
        break;
    case OP_COLOR_WRITE_MASKS:
        st->color_mask = ldl_le_p(p + 1);
        break;
    case OP_ZERO_ALL_CENTROID:
        memset(st->centroid, 0, sizeof(st->centroid));
        break;
    case OP_CENTROID_FLAGS:
        apply_flag_packet(st->centroid, p);
        break;
    case OP_ZERO_ALL_FLAT:
        memset(st->flat, 0, sizeof(st->flat));
        break;
    case OP_FLAT_SHADE_FLAGS:
        apply_flag_packet(st->flat, p);
        break;
    case OP_ZERO_ALL_NONPERSP:
        memset(st->noperspective, 0, sizeof(st->noperspective));
        break;
    case OP_NON_PERSPECTIVE_FLAGS:
        apply_flag_packet(st->noperspective, p);
        break;
    case OP_SAMPLE_STATE:
        st->sample_mask = p[1] & 0xf;
        break;
    case OP_OCCLUSION_QUERY_COUNTER:
        st->occlusion_addr = ldl_le_p(p + 1);
        break;
    case OP_DEPTH_BOUNDS:
        st->depth_bounds[0] = v3d_uif(ldl_le_p(p + 1));
        st->depth_bounds[1] = v3d_uif(ldl_le_p(p + 5));
        break;
    case OP_CFG_BITS:
        st->cfg = ldl_le_p(p);
        break;
    case OP_POINT_SIZE:
        st->point_size = v3d_uif(ldl_le_p(p + 1));
        break;
    case OP_LINE_WIDTH:
        st->line_width = v3d_uif(ldl_le_p(p + 1));
        break;
    case OP_DEPTH_OFFSET: {
        struct V3D71_DEPTH_OFFSET v;
        V3D71_DEPTH_OFFSET_unpack(p, &v);
        st->depth_offset_factor = v.depth_offset_factor;
        st->depth_offset_units = v.depth_offset_units;
        st->depth_offset_limit = v.limit;
        break;
    }
    case OP_CLIP_WINDOW: {
        struct V3D71_CLIP_WINDOW v;
        V3D71_CLIP_WINDOW_unpack(p, &v);
        st->clip_x = v.clip_window_left_pixel_coordinate;
        st->clip_y = v.clip_window_bottom_pixel_coordinate;
        st->clip_w = v.clip_window_width_in_pixels;
        st->clip_h = v.clip_window_height_in_pixels;
        st->clip_set = true;
        break;
    }
    case OP_VIEWPORT_OFFSET: {
        struct V3D71_VIEWPORT_OFFSET v;
        V3D71_VIEWPORT_OFFSET_unpack(p, &v);
        st->vp_x = v.coarse_x * 64.0f + v.fine_x;
        st->vp_y = v.coarse_y * 64.0f + v.fine_y;
        break;
    }
    case OP_CLIPPER_Z_MIN_MAX:
        st->zmin = v3d_uif(ldl_le_p(p + 1));
        st->zmax = v3d_uif(ldl_le_p(p + 5));
        break;
    case OP_CLIPPER_XY_SCALING:
        st->vp_half_w = v3d_uif(ldl_le_p(p + 1));
        st->vp_half_h = v3d_uif(ldl_le_p(p + 5));
        break;
    case OP_CLIPPER_Z_SCALE_OFFSET:
    case OP_CLIPPER_Z_SCALE_OFFSET_NG:
        st->vp_zscale = v3d_uif(ldl_le_p(p + 1));
        st->vp_zoff = v3d_uif(ldl_le_p(p + 5));
        break;
    case OP_BASE_VERTEX_BASE_INSTANCE:
        st->base_vertex = (int32_t)ldl_le_p(p + 1);
        st->base_instance = ldl_le_p(p + 5);
        break;
    case OP_INDEX_BUFFER_SETUP:
        st->index_addr = ldl_le_p(p + 1);
        st->index_size = ldl_le_p(p + 5);
        break;
    default:
        break;
    }
}

static void bin_add_draw(CLReader *r, V3DBinList *bl, V3DDrawState *st,
                         uint8_t mode, bool indexed, bool restart,
                         uint8_t index_type, uint32_t count, uint32_t first,
                         uint32_t instances, uint32_t iid0)
{
    V3DDraw d;

    if (!st->shader_rec || !count || !instances) {
        return;
    }
    memset(&d, 0, sizeof(d));
    d.st = *st;
    v3d_mem_read(r->mem, st->shader_rec, d.rec,
                 V3D_SHADER_REC_LEN +
                 MIN(st->num_attrs, V3D_MAX_ATTRS) * V3D_ATTR_REC_LEN);
    if (st->gs_rec) {
        d.has_gs = true;
        v3d_mem_read(r->mem, st->gs_rec, d.gs, V3D_GS_PREFIX_LEN);
    }
    d.mode = mode & 0xf;
    d.indexed = indexed;
    d.restart = restart;
    d.index_size = index_type == 0 ? 1 : index_type == 1 ? 2 : 4;
    d.count = count;
    d.first = first;
    d.instances = instances;
    d.first_instance_id = iid0;
    g_array_append_val(bl->draws, d);
    v3d_dbg(r->s, V3D_DBG_CL, "draw mode %u count %u first %u inst %u%s\n",
            d.mode, count, first, instances, indexed ? " indexed" : "");
    if (r->tf && r->tf->enable && r->tf->nspecs) {
        /* the buffers are written during binning, before later draws */
        v3d_tf_draw(r->s, r->mem, &d, r->tf);
    }
}

/* PRIMITIVE_COUNTS_FEEDBACK: store the job's primitive counters */
static void bin_prim_counts(CLReader *r, V3DBinList *bl, const uint8_t *p)
{
    struct V3D71_PRIMITIVE_COUNTS_FEEDBACK v;
    V3DTFState *tf = r->tf;
    uint32_t buf[V3D_PC_NUM + 1] = { 0 };

    V3D71_PRIMITIVE_COUNTS_FEEDBACK_unpack(p, &v);
    for (; r->counted < bl->draws->len; r->counted++) {
        tf->counts[V3D_PC_WRITTEN] +=
            v3d_count_prims(r->s, r->mem,
                            &g_array_index(bl->draws, V3DDraw, r->counted));
    }
    switch (v.op) {
    case 0:     /* store */
    case 1:     /* store and zero */
        for (int i = 0; i < V3D_PC_NUM; i++) {
            buf[i] = cpu_to_le32(tf->counts[i]);
        }
        v3d_mem_write(r->mem, v.address, buf, sizeof(buf));
        if (v.op == 1) {
            memset(tf->counts, 0, sizeof(tf->counts));
        }
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "v3d: primitive counts op %u\n", v.op);
        break;
    }
}

void v3d_exec_bin(BCM2712V3DState *s, V3DJob *job)
{
    V3DMem mem;
    CLReader r = { .s = s, .mem = &mem, .ct = 0 };
    V3DBinList *bl;
    V3DDrawState *st = g_new(V3DDrawState, 1);
    V3DTFState *tf = g_new0(V3DTFState, 1);

    v3d_mem_init(&mem, s, job);
    r.addr = job->r[0];
    r.end = job->r[1];
    r.tf = tf;
    bl = bin_new(s, job->r[2]);
    if (!bl) {
        g_free(tf);
        g_free(st);
        v3d_mem_finish(&mem);
        return;
    }
    draw_state_init(st);

    v3d_dbg(s, V3D_DBG_JOBS, "bin %08x..%08x qma %08x\n", r.addr, r.end,
            job->r[2]);

    while (cl_next(&r)) {
        const uint8_t *p = r.pkt;

        if (cl_flow(&r)) {
            continue;
        }
        if (v3d_job_aborted(s, job)) {
            break;
        }
        switch (p[0]) {
        case OP_HALT:
            goto out;
        case OP_TILE_BINNING_MODE_CFG: {
            struct V3D71_TILE_BINNING_MODE_CFG v;
            V3D71_TILE_BINNING_MODE_CFG_unpack(p, &v);
            bl->width = v.width_in_pixels;
            bl->height = v.height_in_pixels;
            break;
        }
        case OP_NUMBER_OF_LAYERS:
            bl->layers = p[1] + 1;
            break;
        case OP_GL_SHADER_STATE:
        case OP_GL_SHADER_STATE + 1:
        case OP_GL_SHADER_STATE + 2:
        case OP_GL_SHADER_STATE_TS_GS: {
            struct V3D71_GL_SHADER_STATE v;
            V3D71_GL_SHADER_STATE_unpack(p, &v);
            if (p[0] != OP_GL_SHADER_STATE &&
                p[0] != OP_GL_SHADER_STATE + 2) {
                qemu_log_mask(LOG_UNIMP,
                              "v3d: tessellation shaders not supported\n");
                st->shader_rec = 0;
                break;
            }
            /* with a geometry shader its state comes first */
            st->gs_rec = p[0] == OP_GL_SHADER_STATE ? 0 : v.address;
            st->shader_rec = v.address +
                             (st->gs_rec ? V3D_GS_PREFIX_LEN : 0);
            st->num_attrs = v.number_of_attribute_arrays;
            break;
        }
        case OP_VERTEX_ARRAY_PRIMS: {
            struct V3D71_VERTEX_ARRAY_PRIMS v;
            V3D71_VERTEX_ARRAY_PRIMS_unpack(p, &v);
            bin_add_draw(&r, bl, st, v.mode, false, false, 0, v.length,
                         v.index_of_first_vertex, 1, 0);
            break;
        }
        case OP_VERTEX_ARRAY_INSTANCED: {
            struct V3D71_VERTEX_ARRAY_INSTANCED_PRIMS v;
            V3D71_VERTEX_ARRAY_INSTANCED_PRIMS_unpack(p, &v);
            bin_add_draw(&r, bl, st, v.mode, false, false, 0,
                         v.instance_length, v.index_of_first_vertex,
                         v.number_of_instances, 0);
            break;
        }
        case OP_VERTEX_ARRAY_SINGLE_INSTANCE: {
            struct V3D71_VERTEX_ARRAY_SINGLE_INSTANCE_PRIMS v;
            V3D71_VERTEX_ARRAY_SINGLE_INSTANCE_PRIMS_unpack(p, &v);
            bin_add_draw(&r, bl, st, v.mode, false, false, 0,
                         v.instance_length, v.index_of_first_vertex,
                         1, v.instance_id);
            break;
        }
        case OP_INDEXED_PRIM_LIST: {
            struct V3D71_INDEXED_PRIM_LIST v;
            V3D71_INDEXED_PRIM_LIST_unpack(p, &v);
            bin_add_draw(&r, bl, st, v.mode, true,
                         v.enable_primitive_restarts, v.index_type,
                         v.length, v.index_offset, 1, 0);
            break;
        }
        case OP_INDEXED_INSTANCED: {
            struct V3D71_INDEXED_INSTANCED_PRIM_LIST v;
            V3D71_INDEXED_INSTANCED_PRIM_LIST_unpack(p, &v);
            bin_add_draw(&r, bl, st, v.mode, true,
                         v.enable_primitive_restarts, v.index_type,
                         v.instance_length, v.index_offset,
                         v.number_of_instances, 0);
            break;
        }
        case OP_INDIRECT_VERTEX_ARRAY: {
            struct V3D71_INDIRECT_VERTEX_ARRAY_INSTANCED_PRIMS v;
            V3D71_INDIRECT_VERTEX_ARRAY_INSTANCED_PRIMS_unpack(p, &v);
            uint32_t stride = v.stride_in_multiples_of_4_bytes * 4;
            for (uint32_t i = 0;
                 i < v.number_of_draw_indirect_array_records; i++) {
                uint32_t rec[4];
                v3d_mem_read(&mem, v.address + i * stride, rec, 16);
                V3DDrawState tmp = *st;
                tmp.base_instance = le32_to_cpu(rec[3]);
                bin_add_draw(&r, bl, &tmp, v.mode, false, false, 0,
                             le32_to_cpu(rec[0]), le32_to_cpu(rec[2]),
                             le32_to_cpu(rec[1]), 0);
            }
            break;
        }
        case OP_INDIRECT_INDEXED: {
            struct V3D71_INDIRECT_INDEXED_INSTANCED_PRIM_LIST v;
            V3D71_INDIRECT_INDEXED_INSTANCED_PRIM_LIST_unpack(p, &v);
            uint32_t stride = v.stride_in_multiples_of_4_bytes * 4;
            uint32_t isz = v.index_type == 0 ? 1 : v.index_type == 1 ? 2 : 4;
            for (uint32_t i = 0;
                 i < v.number_of_draw_indirect_indexed_records; i++) {
                uint32_t rec[5];
                v3d_mem_read(&mem, v.address + i * stride, rec, 20);
                V3DDrawState tmp = *st;
                tmp.base_vertex = (int32_t)le32_to_cpu(rec[3]);
                tmp.base_instance = le32_to_cpu(rec[4]);
                bin_add_draw(&r, bl, &tmp, v.mode, true,
                             v.enable_primitive_restarts, v.index_type,
                             le32_to_cpu(rec[0]), le32_to_cpu(rec[2]) * isz,
                             le32_to_cpu(rec[1]), 0);
            }
            break;
        }
        case OP_TF_SPECS: {
            /* followed by n 16-bit TRANSFORM_FEEDBACK_OUTPUT_DATA_SPECs */
            unsigned n = p[1] & 0x1f;
            tf->enable = p[1] & 0x80;
            tf->nspecs = 0;
            for (unsigned i = 0; i < n; i++) {
                uint8_t b[2];
                struct V3D71_TRANSFORM_FEEDBACK_OUTPUT_DATA_SPEC sp;
                v3d_mem_read(&mem, r.addr + 2 * i, b, 2);
                V3D71_TRANSFORM_FEEDBACK_OUTPUT_DATA_SPEC_unpack(b, &sp);
                if (i < V3D_TF_MAX_SPECS) {
#define NVALUES number_of_consecutive_vertex_values_to_output_as_32_bit_values
                    tf->spec[i].first = sp.first_shaded_vertex_value_to_output;
                    tf->spec[i].count = sp.NVALUES;
#undef NVALUES
                    tf->spec[i].buf = sp.output_buffer_to_write_to;
                    tf->nspecs = i + 1;
                }
            }
            r.addr += 2 * n;
            break;
        }
        case OP_TF_BUFFER: {
            struct V3D71_TRANSFORM_FEEDBACK_BUFFER v;
            V3D71_TRANSFORM_FEEDBACK_BUFFER_unpack(p, &v);
            tf->buf[v.buffer_number].addr = v.buffer_address;
            tf->buf[v.buffer_number].size = v.buffer_size_in_32_bit_words;
            tf->buf[v.buffer_number].used = 0;
            break;
        }
        case OP_PRIM_COUNTS_FEEDBACK:
            bin_prim_counts(&r, bl, p);
            break;
        default:
            bin_state(st, p);
            break;
        }
    }
out:
    v3d_dbg(s, V3D_DBG_JOBS, "bin done: %u draws\n", bl->draws->len);
    v3d_bin_release(s, bl, false);
    g_free(tf);
    g_free(st);
    v3d_mem_finish(&mem);
}

/* ------------------------------------------------------------------ */
/* Rendering */

typedef struct RenderCtx {
    BCM2712V3DState *s;
    V3DJob *job;
    V3DMem *mem;
    V3DFrame f;
    V3DTile *tile;
    bool cfg_done;
    uint32_t log2_tw, log2_th;
    uint32_t st_w, st_h;        /* supertile size in tiles */
    uint32_t frame_tw, frame_th;
    uint32_t gtl_start, gtl_end;
    V3DBinList *bin;
    V3DRender *render;
    int layer;                  /* layer of the bin list being rendered */
    uint32_t tl_block;          /* initial tile list block size, bytes */
    int tx, ty;
    /* tiles of supertiles waiting to be rendered in parallel */
    GArray *pending;            /* uint32_t ty << 16 | tx */
    GHashTable *pending_set;
    /* per pool worker: tile buffer and memory view */
    struct RenderWorker *workers;
    V3DMem **wmem;              /* memory view of each worker */
    V3DTile *snap;              /* the tile buffer when the batch started */
    bool snap_valid;            /* tiles of this batch start from snap */
    int last_worker;            /* rendered the last tile of the batch */
} RenderCtx;

typedef struct RenderWorker {
    V3DTile *tile;
    V3DMem mem;
    bool mem_init;
} RenderWorker;

/* The render state of the current bin list, created on first use */
static V3DRender *render_get(RenderCtx *c)
{
    if (!c->render) {
        int n = v3d_pool_workers(c->s->tile_pool);

        c->render = v3d_render_new(c->s, c->mem, &c->f, c->tile, c->bin);
        if (!c->wmem) {
            c->wmem = g_new(V3DMem *, n);
            for (int i = 0; i < n; i++) {
                RenderWorker *rw = &c->workers[i];
                if (i && !rw->mem_init) {
                    v3d_mem_init(&rw->mem, c->s, c->job);
                    rw->mem_init = true;
                }
                c->wmem[i] = i ? &rw->mem : c->mem;
            }
        }
        v3d_render_set_pool(c->render, c->s->tile_pool, c->wmem);
    }
    return c->render;
}

static void render_finish_cfg(RenderCtx *c)
{
    if (c->cfg_done) {
        return;
    }
    c->cfg_done = true;
    for (unsigned i = 0; i < V3D_MAX_RT; i++) {
        if (c->f.rt[i].used) {
            v3d_tlb_rt_setup(&c->f.rt[i]);
        }
    }
}

static void render_cfg(RenderCtx *c, const uint8_t *p)
{
    unsigned sub = p[1] & 7;

    c->cfg_done = false;
    /* the clear values may change */
    c->tile->clean = 0;
    if (c->snap) {
        c->snap->clean = 0;
    }
    for (int i = 0; i < v3d_pool_workers(c->s->tile_pool); i++) {
        if (c->workers[i].tile) {
            c->workers[i].tile->clean = 0;
        }
    }
    switch (sub) {
    case 0: {
        struct V3D71_TILE_RENDERING_MODE_CFG_COMMON v;
        V3D71_TILE_RENDERING_MODE_CFG_COMMON_unpack(p, &v);
        c->f.width = v.image_width_pixels;
        c->f.height = v.image_height_pixels;
        c->f.num_rts = v.number_of_render_targets;
        c->f.tile_w = 8u << v.log2_tile_width;
        c->f.tile_h = 8u << v.log2_tile_height;
        if (c->f.tile_w > V3D_MAX_TILE_DIM) {
            c->f.tile_w = V3D_MAX_TILE_DIM;
        }
        if (c->f.tile_h > V3D_MAX_TILE_DIM) {
            c->f.tile_h = V3D_MAX_TILE_DIM;
        }
        c->f.depth_type = v.internal_depth_type;
        c->f.early_ds_clear = v.early_depth_stencil_clear;
        c->f.msaa = v.multisample_mode_4x;
        break;
    }
    case 1: {
        struct V3D71_TILE_RENDERING_MODE_CFG_ZS_CLEAR_VALUES v;
        V3D71_TILE_RENDERING_MODE_CFG_ZS_CLEAR_VALUES_unpack(p, &v);
        c->f.z_clear = v.z_clear_value;
        c->f.s_clear = v.stencil_clear_value;
        break;
    }
    case 2: {
        struct V3D71_TILE_RENDERING_MODE_CFG_RENDER_TARGET_PART1 v;
        V3D71_TILE_RENDERING_MODE_CFG_RENDER_TARGET_PART1_unpack(p, &v);
        V3DRTConfig *rt = &c->f.rt[v.render_target_number];
        rt->used = true;
        rt->type = v.internal_type_and_clamping;
        rt->bpp = v.internal_bpp;
        memset(rt->clear_raw, 0, sizeof(rt->clear_raw));
        rt->clear_raw[0] = v.clear_color_low_bits;
        break;
    }
    case 3: {
        struct V3D71_TILE_RENDERING_MODE_CFG_RENDER_TARGET_PART2 v;
        V3D71_TILE_RENDERING_MODE_CFG_RENDER_TARGET_PART2_unpack(p, &v);
        V3DRTConfig *rt = &c->f.rt[v.render_target_number];
        rt->clear_raw[1] = v.clear_color_mid_bits;
        rt->clear_raw[2] = (rt->clear_raw[2] & ~0xffu) |
                           (uint32_t)(v.clear_color_mid_bits >> 32);
        break;
    }
    case 4: {
        struct V3D71_TILE_RENDERING_MODE_CFG_RENDER_TARGET_PART3 v;
        V3D71_TILE_RENDERING_MODE_CFG_RENDER_TARGET_PART3_unpack(p, &v);
        V3DRTConfig *rt = &c->f.rt[v.render_target_number];
        uint64_t top = v.clear_color_top_bits;
        rt->clear_raw[2] = (rt->clear_raw[2] & 0xffu) |
                           (uint32_t)(top << 8);
        rt->clear_raw[3] = (uint32_t)(top >> 24);
        break;
    }
    default:
        break;
    }
}

static void tile_begin(RenderCtx *c, int tx, int ty)
{
    c->tx = tx;
    c->ty = ty;
    c->tile->x0 = tx * c->f.tile_w;
    c->tile->y0 = ty * c->f.tile_h;
    if (c->f.early_ds_clear) {
        v3d_tlb_clear(c->tile, &c->f, false, true);
    }
}

/* Packets valid inside a tile (explicit or generic tile list) */
static bool tile_packet(RenderCtx *c, const uint8_t *p)
{
    switch (p[0]) {
    case OP_TILE_COORDINATES: {
        struct V3D71_TILE_COORDINATES v;
        V3D71_TILE_COORDINATES_unpack(p, &v);
        render_finish_cfg(c);
        tile_begin(c, v.tile_column_number, v.tile_row_number);
        return true;
    }
    case OP_TILE_COORDINATES_IMPLICIT:
        render_finish_cfg(c);
        tile_begin(c, c->tx, c->ty);
        return true;
    case OP_LOAD:
        render_finish_cfg(c);
        v3d_tlb_load(c->mem, c->tile, &c->f, p);
        return true;
    case OP_STORE:
        render_finish_cfg(c);
        v3d_tlb_store(c->mem, c->tile, &c->f, p);
        return true;
    case OP_CLEAR_RENDER_TARGETS:
        render_finish_cfg(c);
        v3d_tlb_clear(c->tile, &c->f, true, true);
        return true;
    case OP_BRANCH_TO_IMPLICIT_TILE_LIST:
        render_finish_cfg(c);
        if (c->bin && c->layer >= 0 && c->bin->draws->len) {
            v3d_render_tile(render_get(c), c->tile, c->mem, c->tx, c->ty,
                            c->layer);
        }
        return true;
    case OP_END_OF_LOADS:
    case OP_END_OF_TILE_MARKER:
    case 56:    /* PRIM_LIST_FORMAT */
    case 54:    /* SET_INSTANCEID */
    case 55:    /* SET_PRIMITIVEID */
    case 19:    /* FLUSH_VCD_CACHE */
        return true;
    default:
        return false;
    }
}

static void run_generic_tile_list(RenderCtx *c, int tx, int ty)
{
    CLReader r = { .s = c->s, .mem = c->mem, .ct = 1 };

    if (!c->gtl_start) {
        return;
    }
    r.addr = c->gtl_start;
    r.end = c->gtl_end;
    c->tx = tx;
    c->ty = ty;
    while (cl_next(&r)) {
        if (r.pkt[0] == OP_RETURN && r.sp == 0) {
            break;
        }
        if (cl_flow(&r)) {
            continue;
        }
        if (!tile_packet(c, r.pkt)) {
            qemu_log_mask(LOG_UNIMP, "v3d: tile list packet %u ignored\n",
                          r.pkt[0]);
        }
    }
}

/* Render a pending tile on pool worker w */
static void render_pending_tile(void *opaque, int w, int item)
{
    RenderCtx *c = opaque;
    RenderWorker *rw = &c->workers[w];
    uint32_t t = g_array_index(c->pending, uint32_t, item);
    RenderCtx tc = *c;

    if (v3d_job_aborted(c->s, c->job)) {
        return;
    }
    if (c->snap_valid) {
        if (!rw->tile) {
            V3DTile **kept = &c->s->worker_tile[w];

            if (!*kept) {
                *kept = g_new(V3DTile, 1);
            }
            rw->tile = *kept;
            rw->tile->clean = 0;
        }
        /*
         * Tiles start with what the previous tile left in the tile
         * buffer (normally cleared at its end).  So that the result does
         * not depend on which worker renders which tile, every tile of
         * the batch starts from the state the buffer had when the batch
         * began.
         */
        v3d_tlb_copy(rw->tile, c->snap, &c->f);
        tc.tile = rw->tile;
        if (item == c->pending->len - 1) {
            c->last_worker = w;
        }
    }
    if (w) {
        if (!rw->mem_init) {
            v3d_mem_init(&rw->mem, c->s, c->job);
            rw->mem_init = true;
        }
        tc.mem = &rw->mem;
    }
    run_generic_tile_list(&tc, t & 0xffff, t >> 16);
    v3d_report_ct_tick(c->s, 1);
}

/* Render the pending tiles, spread over the tile pool */
static void flush_tiles(RenderCtx *c)
{
    if (!c->pending->len) {
        return;
    }
    render_finish_cfg(c);
    if (c->bin && c->layer >= 0 && c->bin->draws->len) {
        v3d_render_prepare(render_get(c));
    }
    c->snap_valid = c->pending->len > 1 &&
                    v3d_pool_workers(c->s->tile_pool) > 1;
    if (c->snap_valid) {
        if (!c->snap) {
            c->snap = g_new0(V3DTile, 1);
        }
        v3d_tlb_copy(c->snap, c->tile, &c->f);
    }
    v3d_pool_run(c->s->tile_pool, c->pending->len, render_pending_tile, c);
    if (c->snap_valid) {
        /* the buffer is left as the last tile in list order left it */
        v3d_tlb_copy(c->tile, c->workers[c->last_worker].tile, &c->f);
        c->snap_valid = false;
    }
    g_array_set_size(c->pending, 0);
    g_hash_table_remove_all(c->pending_set);
}

static void queue_tile(RenderCtx *c, unsigned tx, unsigned ty)
{
    uint32_t t = ty << 16 | tx;

    if (g_hash_table_contains(c->pending_set, GUINT_TO_POINTER(t + 1))) {
        /* the same tile again: keep the order */
        flush_tiles(c);
    }
    g_array_append_val(c->pending, t);
    g_hash_table_add(c->pending_set, GUINT_TO_POINTER(t + 1));
}

void v3d_exec_render(BCM2712V3DState *s, V3DJob *job)
{
    V3DMem mem;
    RenderCtx *c = g_new0(RenderCtx, 1);
    CLReader r = { .s = s, .mem = &mem, .ct = 1 };
    V3DBinList *used_bin = NULL;

    v3d_mem_init(&mem, s, job);
    c->s = s;
    c->job = job;
    c->mem = &mem;
    c->tile = g_new0(V3DTile, 1);
    c->pending = g_array_new(false, false, sizeof(uint32_t));
    c->pending_set = g_hash_table_new(NULL, NULL);
    c->workers = g_new0(RenderWorker, v3d_pool_workers(s->tile_pool));
    c->f.tile_w = c->f.tile_h = 64;
    c->st_w = c->st_h = 1;
    r.addr = job->r[0];
    r.end = job->r[1];

    v3d_dbg(s, V3D_DBG_JOBS, "render %08x..%08x\n", r.addr, r.end);

    while (cl_next(&r)) {
        const uint8_t *p = r.pkt;

        if (cl_flow(&r)) {
            continue;
        }
        if (v3d_job_aborted(s, job)) {
            break;
        }
        if (p[0] != OP_SUPERTILE_COORDINATES) {
            flush_tiles(c);
        }
        if (tile_packet(c, p)) {
            continue;
        }
        switch (p[0]) {
        case OP_HALT:
        case OP_END_OF_RENDERING:
            goto out;
        case OP_TILE_RENDERING_MODE_CFG:
            render_cfg(c, p);
            break;
        case OP_TILE_LIST_SET_BASE: {
            struct V3D71_MULTICORE_RENDERING_TILE_LIST_SET_BASE v;
            V3D71_MULTICORE_RENDERING_TILE_LIST_SET_BASE_unpack(p, &v);
            V3DBinList *b = used_bin && used_bin->key == v.address ?
                            used_bin : v3d_bin_acquire(s, v.address);
            if (b) {
                if (c->bin != b && c->render) {
                    v3d_render_free(c->render);
                    c->render = NULL;
                }
                if (used_bin && used_bin != b) {
                    v3d_bin_release(s, used_bin, true);
                }
                c->bin = b;
                c->layer = 0;
                used_bin = b;
            } else if (used_bin) {
                /*
                 * A further layer of the same frame: its tile lists follow
                 * those of layer 0 in the tile allocation.
                 */
                uint32_t tw = c->frame_tw ? c->frame_tw :
                              DIV_ROUND_UP(c->f.width, c->f.tile_w);
                uint32_t th = c->frame_th ? c->frame_th :
                              DIV_ROUND_UP(c->f.height, c->f.tile_h);
                uint32_t stride = MAX(tw * th, 1u) *
                                  (c->tl_block ? c->tl_block : 128);
                uint32_t off = v.address - used_bin->key;
                c->layer = v.address > used_bin->key && off % stride == 0 &&
                           off / stride < used_bin->layers ?
                           (int)(off / stride) : -1;
            } else {
                c->bin = NULL;
            }
            break;
        }
        case OP_SUPERTILE_CFG: {
            struct V3D71_MULTICORE_RENDERING_SUPERTILE_CFG v;
            V3D71_MULTICORE_RENDERING_SUPERTILE_CFG_unpack(p, &v);
            c->st_w = v.supertile_width_in_tiles;
            c->st_h = v.supertile_height_in_tiles;
            c->frame_tw = v.total_frame_width_in_tiles;
            c->frame_th = v.total_frame_height_in_tiles;
            break;
        }
        case OP_START_GENERIC_TILE_LIST: {
            struct V3D71_START_ADDRESS_OF_GENERIC_TILE_LIST v;
            V3D71_START_ADDRESS_OF_GENERIC_TILE_LIST_unpack(p, &v);
            c->gtl_start = v.start;
            c->gtl_end = v.end;
            break;
        }
        case OP_SUPERTILE_COORDINATES: {
            unsigned sx = p[1], sy = p[2];
            render_finish_cfg(c);
            for (unsigned y = 0; y < c->st_h; y++) {
                for (unsigned x = 0; x < c->st_w; x++) {
                    unsigned tx = sx * c->st_w + x, ty = sy * c->st_h + y;
                    if ((c->frame_tw && tx >= c->frame_tw) ||
                        (c->frame_th && ty >= c->frame_th)) {
                        continue;
                    }
                    if (c->gtl_start) {
                        queue_tile(c, tx, ty);
                    }
                }
            }
            break;
        }
        case 126: { /* TILE_LIST_INITIAL_BLOCK_SIZE */
            struct V3D71_TILE_LIST_INITIAL_BLOCK_SIZE v;
            V3D71_TILE_LIST_INITIAL_BLOCK_SIZE_unpack(p, &v);
            c->tl_block = 64u << v.size_of_first_block_in_chained_tile_lists;
            break;
        }
        case 4:     /* FLUSH */
        case 7:     /* INCREMENT_SEMAPHORE */
        case 8:     /* WAIT_ON_SEMAPHORE */
        case 119:   /* NUMBER_OF_LAYERS */
            break;
        default:
            qemu_log_mask(LOG_UNIMP, "v3d: RCL packet %u ignored\n", p[0]);
            break;
        }
    }
out:
    flush_tiles(c);
    for (int i = 0; i < v3d_pool_workers(s->tile_pool); i++) {
        if (c->workers[i].mem_init) {
            v3d_mem_finish(&c->workers[i].mem);
        }
    }
    g_free(c->workers);
    g_free(c->wmem);
    g_free(c->snap);
    g_array_free(c->pending, true);
    g_hash_table_destroy(c->pending_set);
    if (c->render) {
        v3d_render_free(c->render);
    }
    if (used_bin) {
        v3d_bin_release(s, used_bin, true);
    }
    g_free(c->tile);
    g_free(c);
    v3d_mem_finish(&mem);
}
