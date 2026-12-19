/*
 * Broadcom V3D 7.1 GPU: vertex processing, clipping, rasterisation and
 * fragment shading
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Vertex shaders are run once per render job and draw.  Their VPM output
 * for the rendering (non-coordinate) shader is, per Mesa's
 * v3d_nir_lower_io.c: Xs, Ys (screen position relative to the viewport
 * centre in 1/64 pixel, integers), Zs (window z), 1/Wc, the point size
 * when "point size in shaded vertex data" is set, then the varyings in
 * fragment shader input order.  Coordinate shaders write the clip-space
 * position Xc Yc Zc Wc first; they are only run when a primitive crosses
 * w = 0 and its clip coordinates cannot be recovered from the
 * rendering shader output.
 *
 * Fragments are shaded 16 at a time (a 4x4 block made of four 2x2 quads,
 * lane = quad * 4 + y * 2 + x).  The thread payload is rf1 = W (centroid),
 * rf2 = Z and rf3 = W, as Mesa's nir_to_vir.c expects for V3D 7.x.
 * ldvary returns vary such that the shader computes vary * W + C.
 */

#include "qemu/osdep.h"
#include "qemu/atomic.h"
#include "qemu/log.h"
#include "v3d_render.h"
#include "v3d_tiling.h"
#include <math.h>

#define VS_BUDGET       (1ull << 24)
#define FS_BUDGET       (1ull << 22)
#define VPM_ROWS        256
#define GUARDBAND_PX    16384.0f

typedef struct RVert {
    float x, y;                 /* pixels */
    float z;                    /* window z */
    float invw;
    float psize;
} RVert;

typedef struct RPrim {
    uint32_t v[3];
    uint32_t prov;              /* vertex holding flat values */
    uint32_t prim_id;
    uint8_t nv;
    bool back;
    uint8_t layer;              /* framebuffer layer (geometry shaders) */
    uint16_t tx0, ty0, tx1, ty1;
} RPrim;

typedef struct RDraw {
    const V3DDraw *d;
    struct V3D71_GL_SHADER_STATE_RECORD rec;
    struct V3D71_GL_SHADER_STATE_ATTRIBUTE_RECORD attr[V3D_MAX_ATTRS];
    struct V3D71_GEOMETRY_SHADER_STATE_RECORD gs;
    struct V3D71_TESSELLATION_GEOMETRY_COMMON_PARAMS gsc;
    unsigned nattr;
    unsigned nvary;             /* varyings per vertex */
    unsigned vary_row;          /* first varying row in the VS output */
    GArray *verts;              /* RVert */
    GArray *vary;               /* uint32_t, nvary per vertex */
    GArray *prims;              /* RPrim */
    /* primitives touching each tile: tile_prims[tile_start[t]...] */
    uint32_t *tile_start;
    uint32_t *tile_prims;
    unsigned tiles_x, tiles_y;
    uint64_t samples_passed;
    bool prepared;
} RDraw;

struct V3DRender {
    BCM2712V3DState *s;
    V3DMem *mem;
    V3DFrame *f;
    V3DTile *t;
    V3DBinList *bin;
    RDraw *draws;
    unsigned ndraws;
    uint64_t fs_batches;
    V3DPool *pool;              /* shades vertices in parallel, or NULL */
    V3DMem **wmem;              /* memory view of each pool worker */
};

/* ------------------------------------------------------------------ */
/* Vertex fetch and shading */

static float attr_norm(int64_t v, unsigned bits, bool is_signed)
{
    if (is_signed) {
        float f = (float)v / (float)((1ull << (bits - 1)) - 1);
        return f < -1.0f ? -1.0f : f;
    }
    return (float)v / (float)((1ull << bits) - 1);
}

static void fetch_attr(V3DMem *mem,
                       const struct V3D71_GL_SHADER_STATE_ATTRIBUTE_RECORD *a,
                       uint32_t index, uint32_t out[4])
{
    unsigned n = a->vec_size ? a->vec_size : 4;
    uint32_t addr = a->address + index * a->stride;
    bool as_int = a->read_as_int_uint;
    uint8_t buf[16];

    out[0] = out[1] = out[2] = 0;
    out[3] = as_int ? 1 : v3d_fui(1.0f);

    switch (a->type) {
    case 1:     /* half float */
        v3d_mem_read(mem, addr, buf, n * 2);
        for (unsigned i = 0; i < n; i++) {
            out[i] = v3d_fui(v3d_f16_to_f32(lduw_le_p(buf + i * 2)));
        }
        break;
    case 2:     /* float */
        v3d_mem_read(mem, addr, buf, n * 4);
        for (unsigned i = 0; i < n; i++) {
            out[i] = ldl_le_p(buf + i * 4);
        }
        break;
    case 3:     /* 16.16 fixed */
        v3d_mem_read(mem, addr, buf, n * 4);
        for (unsigned i = 0; i < n; i++) {
            out[i] = v3d_fui((int32_t)ldl_le_p(buf + i * 4) / 65536.0f);
        }
        break;
    case 4:     /* byte */
    case 5:     /* short */
    case 6: {   /* int */
        unsigned sz = a->type == 4 ? 1 : a->type == 5 ? 2 : 4;
        unsigned bits = sz * 8;
        v3d_mem_read(mem, addr, buf, n * sz);
        for (unsigned i = 0; i < n; i++) {
            uint32_t raw = sz == 1 ? buf[i] : sz == 2 ?
                           lduw_le_p(buf + i * 2) : ldl_le_p(buf + i * 4);
            int64_t v = a->signed_int_type ? (int64_t)sextract32(raw, 0, bits)
                                           : (int64_t)raw;
            if (as_int) {
                out[i] = (uint32_t)v;
            } else if (a->normalized_int_type) {
                out[i] = v3d_fui(attr_norm(v, bits, a->signed_int_type));
            } else {
                out[i] = v3d_fui((float)v);
            }
        }
        break;
    }
    case 7: {   /* 2_10_10_10 */
        uint32_t w;
        static const unsigned sh[4] = { 0, 10, 20, 30 };
        static const unsigned bw[4] = { 10, 10, 10, 2 };
        v3d_mem_read(mem, addr, &w, 4);
        w = le32_to_cpu(w);
        for (unsigned i = 0; i < 4; i++) {
            uint32_t raw = extract32(w, sh[i], bw[i]);
            int64_t v = a->signed_int_type ?
                        (int64_t)sextract32(raw, 0, bw[i]) : (int64_t)raw;
            if (as_int) {
                out[i] = (uint32_t)v;
            } else if (a->normalized_int_type) {
                out[i] = v3d_fui(attr_norm(v, bw[i], a->signed_int_type));
            } else {
                out[i] = v3d_fui((float)v);
            }
        }
        break;
    }
    default:
        break;
    }
}

/*
 * Vertex shading state of a thread: QPU and VPM segments.  The VPM rows
 * that may be non-zero are tracked so that only they are cleared before
 * the next batch.
 */
typedef struct VSScratch {
    V3DQPU q;
    uint32_t vpm_in[VPM_ROWS][V3D_LANES];
    uint32_t vpm_out[VPM_ROWS][V3D_LANES];
    unsigned in_rows, out_rows;
} VSScratch;

static __thread VSScratch *vs_scratch;

/* Vertices shaded by one work item of the tile pool */
#define VS_CHUNK        (4 * V3D_LANES)

/*
 * Run the vertex (or coordinate) shader of a draw over vertices
 * vidx[first..end-1]; out receives out_rows values per vertex.
 */
static void shade_range(V3DRender *r, RDraw *rd, V3DMem *mem, bool coord,
                        const uint32_t *vidx, uint32_t first, uint32_t end,
                        uint32_t iid, unsigned out_rows, uint32_t *out)
{
    const struct V3D71_GL_SHADER_STATE_RECORD *rec = &rd->rec;
    const V3DDrawState *st = &rd->d->st;
    VSScratch *vs = vs_scratch;
    V3DQPU *q;
    bool rd_iid = coord ? rec->instance_id_read_by_coordinate_shader
                        : rec->instance_id_read_by_vertex_shader;
    bool rd_biid = coord ? rec->base_instance_id_read_by_coordinate_shader
                         : rec->base_instance_id_read_by_vertex_shader;
    bool rd_vid = coord ? rec->vertex_id_read_by_coordinate_shader
                        : rec->vertex_id_read_by_vertex_shader;
    uint32_t pc = coord ? rec->coordinate_shader_code_address
                        : rec->vertex_shader_code_address;
    uint32_t unif = coord ? rec->coordinate_shader_uniforms_address
                          : rec->vertex_shader_uniforms_address;
    bool single_seg = coord ?
        rec->coordinate_shader_start_in_final_thread_section :
        rec->vertex_shader_start_in_final_thread_section;

    if (!vs) {
        vs = vs_scratch = g_new0(VSScratch, 1);
    }
    q = &vs->q;
    for (uint32_t base = first; base < end; base += V3D_LANES) {
        unsigned cnt = MIN(V3D_LANES, end - base);
        unsigned rows = 0;

        memset(vs->vpm_in, 0, sizeof(vs->vpm_in[0]) * vs->in_rows);
        for (unsigned l = 0; l < cnt; l++) {
            uint32_t vi = vidx[base + l];
            unsigned rr = 0;
            if (rd_iid) {
                vs->vpm_in[rr++][l] = iid;
            }
            if (rd_biid) {
                vs->vpm_in[rr++][l] = st->base_instance;
            }
            if (rd_vid) {
                vs->vpm_in[rr++][l] = vi;
            }
            for (unsigned a = 0; a < rd->nattr; a++) {
                const struct V3D71_GL_SHADER_STATE_ATTRIBUTE_RECORD *ar =
                    &rd->attr[a];
                unsigned nv = coord ?
                    ar->number_of_values_read_by_coordinate_shader :
                    ar->number_of_values_read_by_vertex_shader;
                uint32_t idx, v[4];
                if (!nv) {
                    continue;
                }
                if (ar->instance_divisor) {
                    idx = st->base_instance + iid / ar->instance_divisor;
                } else {
                    idx = vi;
                }
                if (idx > ar->maximum_index) {
                    idx = ar->maximum_index;
                }
                fetch_attr(mem, ar, idx, v);
                for (unsigned c = 0; c < nv && rr < VPM_ROWS; c++) {
                    vs->vpm_in[rr++][l] = v[c & 3];
                }
            }
            rows = MAX(rows, rr);
        }
        vs->in_rows = rows;

        memset(vs->vpm_out, 0, sizeof(vs->vpm_out[0]) * vs->out_rows);
        v3d_qpu_init(q, r->s, mem, V3D_STAGE_VS, pc, unif, single_seg);
        q->valid = (1u << cnt) - 1;
        q->iid = iid;
        q->vpm_in = vs->vpm_in;
        q->vpm_in_rows = VPM_ROWS;
        q->vpm_out = vs->vpm_out;
        q->vpm_out_rows = VPM_ROWS;
        if (!v3d_qpu_run(q, VS_BUDGET) || !q->ended) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "v3d: %s shader at 0x%08x did not finish\n",
                          coord ? "coordinate" : "vertex", pc);
        }
        vs->out_rows = q->vpm_out_used;
        if (r->s->debug & V3D_DBG_TMU) {
            fprintf(stderr, "v3d: %cs out lane0:", coord ? 'c' : 'v');
            for (unsigned o = 0; o < out_rows; o++) {
                fprintf(stderr, " %08x", vs->vpm_out[o][0]);
            }
            fprintf(stderr, "\n");
        }
        for (unsigned l = 0; l < cnt; l++) {
            for (unsigned o = 0; o < out_rows; o++) {
                out[(base + l) * out_rows + o] = vs->vpm_out[o][l];
            }
        }
    }
}

typedef struct VSJob {
    V3DRender *r;
    RDraw *rd;
    bool coord;
    const uint32_t *vidx;
    uint32_t n, iid;
    unsigned out_rows;
    uint32_t *out;
} VSJob;

static void shade_chunk(void *opaque, int worker, int item)
{
    VSJob *j = opaque;
    uint32_t first = item * VS_CHUNK;

    shade_range(j->r, j->rd, j->r->wmem[worker], j->coord, j->vidx, first,
                MIN(first + VS_CHUNK, j->n), j->iid, j->out_rows, j->out);
}

/*
 * Run the vertex (or coordinate) shader of a draw over n vertices, spread
 * over the tile pool when there is one.  out receives out_rows values per
 * vertex.
 */
static void shade_vertices(V3DRender *r, RDraw *rd, bool coord,
                           const uint32_t *vidx, uint32_t n, uint32_t iid,
                           unsigned out_rows, uint32_t *out)
{
    VSJob j = {
        .r = r, .rd = rd, .coord = coord, .vidx = vidx, .n = n, .iid = iid,
        .out_rows = out_rows, .out = out,
    };

    if (!r->pool || n <= VS_CHUNK) {
        shade_range(r, rd, r->mem, coord, vidx, 0, n, iid, out_rows, out);
        return;
    }
    v3d_pool_run(r->pool, DIV_ROUND_UP(n, VS_CHUNK), shade_chunk, &j);
}

/* ------------------------------------------------------------------ */
/* Primitive assembly and clipping */

typedef struct ClipV {
    float c[4];                 /* clip coordinates */
    float b[3];                 /* weights of the original vertices */
} ClipV;

static float plane_dist(const float *c, int plane, float gx, float gy,
                        int zmode)
{
    switch (plane) {
    case 0:
        return c[3] - 1e-6f * fabsf(c[3]) - 1e-30f;
    case 1:
        return zmode == 2 ? c[2] : c[2] + c[3];
    case 2:
        return c[3] - c[2];
    case 3:
        return gx * c[3] - c[0];
    case 4:
        return gx * c[3] + c[0];
    case 5:
        return gy * c[3] - c[1];
    default:
        return gy * c[3] + c[1];
    }
}

/* Sutherland-Hodgman; n = 2 (segment) or 3 (polygon) input vertices */
static int clip_poly(ClipV *v, int n, bool closed, float gx, float gy,
                     int zmode)
{
    ClipV tmp[16];

    for (int plane = 0; plane < 7 && n > 0; plane++) {
        int m = 0;
        if ((plane == 1 || plane == 2) && zmode == 0) {
            continue;
        }
        int edges = closed ? n : n - 1;
        if (!closed && n == 2) {
            float d0 = plane_dist(v[0].c, plane, gx, gy, zmode);
            float d1 = plane_dist(v[1].c, plane, gx, gy, zmode);
            if (d0 < 0 && d1 < 0) {
                return 0;
            }
            if (d0 < 0 || d1 < 0) {
                float t = d0 / (d0 - d1);
                ClipV nv;
                for (int k = 0; k < 4; k++) {
                    nv.c[k] = v[0].c[k] + t * (v[1].c[k] - v[0].c[k]);
                }
                for (int k = 0; k < 3; k++) {
                    nv.b[k] = v[0].b[k] + t * (v[1].b[k] - v[0].b[k]);
                }
                v[d0 < 0 ? 0 : 1] = nv;
            }
            continue;
        }
        for (int i = 0; i < edges; i++) {
            ClipV *a = &v[i], *b = &v[(i + 1) % n];
            float da = plane_dist(a->c, plane, gx, gy, zmode);
            float db = plane_dist(b->c, plane, gx, gy, zmode);
            if (da >= 0 && m < 16) {
                tmp[m++] = *a;
            }
            if ((da >= 0) != (db >= 0) && m < 16) {
                float t = da / (da - db);
                ClipV *nv = &tmp[m++];
                for (int k = 0; k < 4; k++) {
                    nv->c[k] = a->c[k] + t * (b->c[k] - a->c[k]);
                }
                for (int k = 0; k < 3; k++) {
                    nv->b[k] = a->b[k] + t * (b->b[k] - a->b[k]);
                }
            }
        }
        memcpy(v, tmp, sizeof(ClipV) * m);
        n = m;
    }
    return n;
}

static void prim_bbox(V3DRender *r, RDraw *rd, RPrim *p)
{
    float x0 = INFINITY, y0 = INFINITY, x1 = -INFINITY, y1 = -INFINITY;
    float pad = 0.0f;

    for (int i = 0; i < p->nv; i++) {
        RVert *v = &g_array_index(rd->verts, RVert, p->v[i]);
        x0 = MIN(x0, v->x);
        y0 = MIN(y0, v->y);
        x1 = MAX(x1, v->x);
        y1 = MAX(y1, v->y);
        if (p->nv == 1) {
            pad = MAX(pad, v->psize * 0.5f + 1.0f);
        }
    }
    if (p->nv == 2) {
        pad = rd->d->st.line_width * 0.5f + 1.0f;
    }
    x0 = MAX(x0 - pad, 0.0f);
    y0 = MAX(y0 - pad, 0.0f);
    x1 = MIN(x1 + pad, (float)r->f->width);
    y1 = MIN(y1 + pad, (float)r->f->height);
    if (x1 < x0 || y1 < y0) {
        p->tx0 = p->ty0 = 1;
        p->tx1 = p->ty1 = 0;
        return;
    }
    p->tx0 = (int)x0 / r->f->tile_w;
    p->ty0 = (int)y0 / r->f->tile_h;
    p->tx1 = (int)x1 / r->f->tile_w;
    p->ty1 = (int)y1 / r->f->tile_h;
}

typedef struct Assembly {
    V3DRender *r;
    RDraw *rd;
    uint32_t vbase;             /* first vertex of this instance */
    uint32_t nverts;
    const uint32_t *vs_out;     /* VS output rows */
    unsigned vs_rows;
    uint32_t *cs_out;           /* coordinate shader output, lazily */
    const uint32_t *vidx;
    uint32_t iid;
    uint32_t prim_id;
    int zmode;
    float gx, gy;
    uint8_t layer;
} Assembly;

static bool vert_needs_cs(Assembly *as, uint32_t v)
{
    float iw = v3d_uif(as->vs_out[v * as->vs_rows + 3]);
    return !(iw > 0.0f) || !isfinite(iw);
}

static void clip_coords(Assembly *as, uint32_t v, float c[4])
{
    const V3DDrawState *st = &as->rd->d->st;
    const uint32_t *o = &as->vs_out[v * as->vs_rows];

    if (as->cs_out) {
        for (int i = 0; i < 4; i++) {
            c[i] = v3d_uif(as->cs_out[v * 4 + i]);
        }
        return;
    }
    float w = 1.0f / v3d_uif(o[3]);
    c[0] = st->vp_half_w ? (int32_t)o[0] / st->vp_half_w * w : 0.0f;
    c[1] = st->vp_half_h ? (int32_t)o[1] / st->vp_half_h * w : 0.0f;
    c[2] = st->vp_zscale ? (v3d_uif(o[2]) - st->vp_zoff) / st->vp_zscale * w
                         : 0.0f;
    c[3] = w;
}

static void ensure_cs(Assembly *as)
{
    if (as->cs_out) {
        return;
    }
    as->cs_out = g_new0(uint32_t, as->nverts * 4);
    shade_vertices(as->r, as->rd, true, as->vidx, as->nverts, as->iid, 4,
                   as->cs_out);
}

/* Screen space vertex for clip coordinates c with varyings from weights */
static uint32_t emit_clipped_vert(Assembly *as, const ClipV *cv,
                                  const uint32_t *src)
{
    RDraw *rd = as->rd;
    const V3DDrawState *st = &rd->d->st;
    RVert nv;
    uint32_t idx = rd->verts->len;
    float iw = 1.0f / cv->c[3];

    nv.x = cv->c[0] * iw * st->vp_half_w / 64.0f + st->vp_x;
    nv.y = cv->c[1] * iw * st->vp_half_h / 64.0f + st->vp_y;
    nv.z = cv->c[2] * iw * st->vp_zscale + st->vp_zoff;
    nv.invw = iw;
    nv.psize = g_array_index(rd->verts, RVert, src[0]).psize;
    g_array_append_val(rd->verts, nv);
    for (unsigned i = 0; i < rd->nvary; i++) {
        float acc = 0.0f;
        for (int k = 0; k < 3; k++) {
            acc += cv->b[k] *
                   v3d_uif(g_array_index(rd->vary, uint32_t,
                                         src[k] * rd->nvary + i));
        }
        uint32_t u = v3d_fui(acc);
        g_array_append_val(rd->vary, u);
    }
    return idx;
}

static bool vert_outside(Assembly *as, uint32_t v)
{
    const RVert *rv = &g_array_index(as->rd->verts, RVert, as->vbase + v);
    const V3DDrawState *st = &as->rd->d->st;

    if (fabsf(rv->x - st->vp_x) > GUARDBAND_PX ||
        fabsf(rv->y - st->vp_y) > GUARDBAND_PX) {
        return true;
    }
    if (as->zmode && st->vp_zscale) {
        float nz = (rv->z - st->vp_zoff) / st->vp_zscale;
        float lo = as->zmode == 2 ? 0.0f : -1.0f;
        if (nz < lo - 1e-6f || nz > 1.0f + 1e-6f) {
            return true;
        }
    }
    return false;
}

static void add_prim(Assembly *as, int nv, const uint32_t *v, uint32_t prov)
{
    RDraw *rd = as->rd;
    uint32_t g[3];
    bool clip = false, need_cs = false;
    uint32_t prim_id = as->prim_id++;

    for (int i = 0; i < nv; i++) {
        g[i] = as->vbase + v[i];
        if (vert_needs_cs(as, v[i])) {
            need_cs = clip = true;
        } else if (rd->rec.enable_clipping && vert_outside(as, v[i])) {
            clip = true;
        }
    }
    if (need_cs && nv == 1) {
        return;
    }

    if (!clip) {
        RPrim p = { .nv = nv, .prov = as->vbase + prov, .prim_id = prim_id,
                    .layer = as->layer };
        memcpy(p.v, g, sizeof(uint32_t) * nv);
        if (nv == 3) {
            RVert *a = &g_array_index(rd->verts, RVert, g[0]);
            RVert *b = &g_array_index(rd->verts, RVert, g[1]);
            RVert *c = &g_array_index(rd->verts, RVert, g[2]);
            float area = (b->x - a->x) * (c->y - a->y) -
                         (c->x - a->x) * (b->y - a->y);
            const V3DDrawState *st = &rd->d->st;
            bool cw = st->cfg & (1u << 10);
            bool front = cw ? area < 0 : area > 0;
            if (area == 0.0f || !isfinite(area)) {
                return;
            }
            p.back = !front;
            if ((front && !(st->cfg & (1u << 8))) ||
                (!front && !(st->cfg & (1u << 9)))) {
                return;
            }
        }
        prim_bbox(as->r, rd, &p);
        g_array_append_val(rd->prims, p);
        return;
    }

    if (nv == 1) {
        return;     /* points outside the clip volume are dropped */
    }
    if (need_cs) {
        ensure_cs(as);
    }

    ClipV cv[16];
    for (int i = 0; i < nv; i++) {
        clip_coords(as, v[i], cv[i].c);
        memset(cv[i].b, 0, sizeof(cv[i].b));
        cv[i].b[i] = 1.0f;
    }
    int n = clip_poly(cv, nv, nv == 3, as->gx, as->gy, as->zmode);
    if (n < nv) {
        return;
    }
    uint32_t src[3] = { g[0], g[1], nv == 3 ? g[2] : g[1] };
    uint32_t out[16];
    for (int i = 0; i < n; i++) {
        out[i] = emit_clipped_vert(as, &cv[i], src);
    }
    if (nv == 2) {
        RPrim p = { .nv = 2, .v = { out[0], out[1] }, .layer = as->layer,
                    .prov = as->vbase + prov, .prim_id = prim_id };
        prim_bbox(as->r, rd, &p);
        g_array_append_val(rd->prims, p);
        return;
    }
    /* face from the whole clipped polygon */
    float area = 0.0f;
    for (int i = 0; i < n; i++) {
        RVert *a = &g_array_index(rd->verts, RVert, out[i]);
        RVert *b = &g_array_index(rd->verts, RVert, out[(i + 1) % n]);
        area += a->x * b->y - b->x * a->y;
    }
    const V3DDrawState *st = &rd->d->st;
    bool cw = st->cfg & (1u << 10);
    bool front = cw ? area < 0 : area > 0;
    if (area == 0.0f || !isfinite(area)) {
        return;
    }
    if ((front && !(st->cfg & (1u << 8))) ||
        (!front && !(st->cfg & (1u << 9)))) {
        return;
    }
    for (int i = 1; i + 1 < n; i++) {
        RPrim p = { .nv = 3, .v = { out[0], out[i], out[i + 1] },
                    .layer = as->layer,
                    .prov = as->vbase + prov, .prim_id = prim_id,
                    .back = !front };
        prim_bbox(as->r, rd, &p);
        g_array_append_val(rd->prims, p);
    }
}

#define RESTART_SLOT UINT32_MAX

static void assemble(Assembly *as, const uint32_t *slot, uint32_t count,
                     uint8_t mode, bool first_pv)
{
    uint32_t start = 0;

    while (start < count) {
        uint32_t end = start;
        while (end < count && slot[end] != RESTART_SLOT) {
            end++;
        }
        const uint32_t *s = slot + start;
        uint32_t n = end - start;
        uint32_t v[3];

        switch (mode) {
        case 0:     /* points */
            for (uint32_t i = 0; i < n; i++) {
                add_prim(as, 1, &s[i], s[i]);
            }
            break;
        case 1:     /* lines */
            for (uint32_t i = 0; i + 1 < n; i += 2) {
                add_prim(as, 2, &s[i], first_pv ? s[i] : s[i + 1]);
            }
            break;
        case 2:     /* line loop */
        case 3:     /* line strip */
            for (uint32_t i = 0; i + 1 < n; i++) {
                add_prim(as, 2, &s[i], first_pv ? s[i] : s[i + 1]);
            }
            if (mode == 2 && n > 2) {
                v[0] = s[n - 1];
                v[1] = s[0];
                add_prim(as, 2, v, first_pv ? v[0] : v[1]);
            }
            break;
        case 4:     /* triangles */
            for (uint32_t i = 0; i + 2 < n; i += 3) {
                add_prim(as, 3, &s[i], first_pv ? s[i] : s[i + 2]);
            }
            break;
        case 5:     /* strip */
            for (uint32_t i = 0; i + 2 < n; i++) {
                v[0] = s[i];
                v[1] = s[i + 1 + (i & 1)];
                v[2] = s[i + 2 - (i & 1)];
                add_prim(as, 3, v, first_pv ? s[i] : s[i + 2]);
            }
            break;
        case 6:     /* fan */
            for (uint32_t i = 0; i + 2 < n; i++) {
                v[0] = s[i + 1];
                v[1] = s[i + 2];
                v[2] = s[0];
                add_prim(as, 3, v, first_pv ? s[i + 1] : s[i + 2]);
            }
            break;
        default:
            qemu_log_mask(LOG_UNIMP, "v3d: primitive mode %u\n", mode);
            return;
        }
        start = end + 1;
    }
}

static uint32_t read_index(V3DMem *mem, const V3DDraw *d, uint32_t i)
{
    uint32_t addr = d->st.index_addr + d->first + i * d->index_size;
    uint32_t v = 0;

    v3d_mem_read(mem, addr, &v, d->index_size);
    return le32_to_cpu(v);
}

static void rdraw_unpack(RDraw *rd)
{
    const V3DDraw *d = rd->d;

    V3D71_GL_SHADER_STATE_RECORD_unpack(d->rec, &rd->rec);
    if (d->has_gs) {
        V3D71_GEOMETRY_SHADER_STATE_RECORD_unpack(d->gs, &rd->gs);
        V3D71_TESSELLATION_GEOMETRY_COMMON_PARAMS_unpack(
            d->gs + V3D71_GEOMETRY_SHADER_STATE_RECORD_length, &rd->gsc);
    }
    rd->nattr = MIN(d->st.num_attrs, V3D_MAX_ATTRS);
    for (unsigned a = 0; a < rd->nattr; a++) {
        V3D71_GL_SHADER_STATE_ATTRIBUTE_RECORD_unpack(
            d->rec + V3D_SHADER_REC_LEN + a * V3D_ATTR_REC_LEN, &rd->attr[a]);
    }
}

/*
 * The draw's vertex list: slot[i] is the unique vertex of element i (or
 * RESTART_SLOT), uniq[] the vertex indices to shade.
 */
static uint32_t gather_vertices(V3DMem *mem, const V3DDraw *d,
                                uint32_t *slot, uint32_t *uniq)
{
    uint32_t restart = d->index_size == 1 ? 0xff :
                       d->index_size == 2 ? 0xffff : 0xffffffff;
    uint32_t nuniq = 0;

    if (!d->indexed) {
        for (uint32_t i = 0; i < d->count; i++) {
            slot[i] = i;
            uniq[i] = d->first + i;
        }
        return d->count;
    }

    GHashTable *map = g_hash_table_new(NULL, NULL);
    for (uint32_t i = 0; i < d->count; i++) {
        uint32_t raw = read_index(mem, d, i);
        if (d->restart && raw == restart) {
            slot[i] = RESTART_SLOT;
            continue;
        }
        uint32_t vi = raw + d->st.base_vertex;
        gpointer val;
        if (g_hash_table_lookup_extended(map, GUINT_TO_POINTER(vi + 1),
                                         NULL, &val)) {
            slot[i] = GPOINTER_TO_UINT(val);
        } else {
            slot[i] = nuniq;
            uniq[nuniq++] = vi;
            g_hash_table_insert(map, GUINT_TO_POINTER(vi + 1),
                                GUINT_TO_POINTER(slot[i]));
        }
    }
    g_hash_table_destroy(map);
    return nuniq;
}

static void prepare_draw_gs(V3DRender *r, RDraw *rd, const uint32_t *slot,
                            const uint32_t *uniq, uint32_t nuniq);

static void prepare_draw(V3DRender *r, RDraw *rd)
{
    const V3DDraw *d = rd->d;
    const V3DDrawState *st = &d->st;
    bool first_pv = st->cfg & (1u << 29);
    unsigned rows;
    uint32_t *slot = g_new(uint32_t, d->count);

    rd->prepared = true;
    rdraw_unpack(rd);
    rd->nvary = rd->rec.number_of_varyings_in_fragment_shader;
    rd->vary_row = 4 + (rd->rec.point_size_in_shaded_vertex_data ? 1 : 0);
    rows = rd->vary_row + rd->nvary;
    rd->verts = g_array_new(false, false, sizeof(RVert));
    rd->vary = g_array_new(false, false, sizeof(uint32_t));
    rd->prims = g_array_new(false, false, sizeof(RPrim));

    /*
     * Points and lines need forward facing primitives enabled; with both
     * facings disabled (rasterizer discard) nothing is drawn.
     */
    if (!(st->cfg & (1u << 8)) &&
        (d->mode < 4 || !(st->cfg & (1u << 9)))) {
        g_free(slot);
        return;
    }

    /* Gather the vertex indices once; they are the same per instance */
    uint32_t *uniq = g_new(uint32_t, d->count);
    uint32_t nuniq = gather_vertices(r->mem, d, slot, uniq);

    if (d->has_gs) {
        prepare_draw_gs(r, rd, slot, uniq, nuniq);
        g_free(uniq);
        g_free(slot);
        return;
    }

    uint32_t *vs_out = g_new(uint32_t, (size_t)MAX(nuniq, 1) * rows);
    int zmode = (st->cfg >> 30) & 3;
    for (uint32_t inst = 0; inst < d->instances; inst++) {
        uint32_t iid = d->first_instance_id + inst;
        Assembly as = {
            .r = r, .rd = rd, .vbase = rd->verts->len, .nverts = nuniq,
            .vs_out = vs_out, .vs_rows = rows, .vidx = uniq, .iid = iid,
            .zmode = zmode == 3 ? 1 : zmode,
        };
        as.gx = st->vp_half_w ? GUARDBAND_PX * 64.0f / fabsf(st->vp_half_w)
                              : 1e6f;
        as.gy = st->vp_half_h ? GUARDBAND_PX * 64.0f / fabsf(st->vp_half_h)
                              : 1e6f;

        shade_vertices(r, rd, false, uniq, nuniq, iid, rows, vs_out);
        for (uint32_t v = 0; v < nuniq; v++) {
            const uint32_t *o = &vs_out[v * rows];
            RVert rv;
            rv.x = (int32_t)o[0] / 64.0f + st->vp_x;
            rv.y = (int32_t)o[1] / 64.0f + st->vp_y;
            rv.z = v3d_uif(o[2]);
            rv.invw = v3d_uif(o[3]);
            rv.psize = rd->rec.point_size_in_shaded_vertex_data ?
                       v3d_uif(o[4]) : st->point_size;
            g_array_append_val(rd->verts, rv);
            g_array_append_vals(rd->vary, o + rd->vary_row, rd->nvary);
        }
        assemble(&as, slot, d->count, d->mode, first_pv);
        g_free(as.cs_out);
    }
    v3d_dbg(r->s, V3D_DBG_CL, "draw: %u verts, %u prims\n", rd->verts->len,
            rd->prims->len);
    g_free(vs_out);
    g_free(uniq);
    g_free(slot);
}

/* ------------------------------------------------------------------ */
/* Per-fragment operations */

static bool compare(uint32_t func, float a, float b)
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

static uint8_t stencil_op(uint32_t op, uint8_t s, uint8_t ref)
{
    switch (op) {
    case 0:
        return 0;
    case 2:
        return ref;
    case 3:
        return s == 0xff ? s : s + 1;
    case 4:
        return s == 0 ? 0 : s - 1;
    case 5:
        return ~s;
    case 6:
        return s + 1;
    case 7:
        return s - 1;
    default:
        return s;
    }
}

/* Depth/stencil test and update of one pixel; true if it passes */
static bool ds_test(V3DRender *r, RDraw *rd, bool back, int idx, float z)
{
    const V3DDrawState *st = &rd->d->st;
    V3DTile *t = r->t;
    uint32_t zfunc = (st->cfg >> 20) & 7;
    bool zwrite = st->cfg & (1u << 23);
    bool sten = st->cfg & (1u << 26);

    z = v3d_depth_quantize(r->f->depth_type, z);
    if (sten || zwrite) {
        t->clean &= ~V3D_CLEAN_ZS;
    }
    if (sten) {
        const V3DStencilCfg *sc = &st->stencil[back ? 1 : 0];
        uint8_t s = t->st[idx];
        uint8_t ns;
        bool pass = compare(sc->func, (float)(sc->ref & sc->mask),
                            (float)(s & sc->mask));
        bool zpass = pass && compare(zfunc, z, t->z[idx]);
        if (!pass) {
            ns = stencil_op(sc->sfail, s, sc->ref);
        } else if (!zpass) {
            ns = stencil_op(sc->zfail, s, sc->ref);
        } else {
            ns = stencil_op(sc->pass, s, sc->ref);
        }
        t->st[idx] = (s & ~sc->wmask) | (ns & sc->wmask);
        if (!zpass) {
            return false;
        }
    } else if (!compare(zfunc, z, t->z[idx])) {
        return false;
    }
    if (zwrite) {
        t->z[idx] = z;
    }
    return true;
}

/* ------------------------------------------------------------------ */
/* Fragment shading */

typedef struct FSCtx {
    V3DRender *r;
    RDraw *rd;
    RPrim *p;
    double lam[3][V3D_LANES];
    float w[V3D_LANES];
    float z[V3D_LANES];         /* at the pixel centre */
    float zs[V3D_MAX_SAMPLES][V3D_LANES];   /* at each sample (MSAA) */
    uint8_t smask[V3D_LANES];   /* covered samples (bit 0 without MSAA) */
    int tx[V3D_LANES], ty[V3D_LANES];   /* tile pixel, tx < 0 outside */
    float pc[2][V3D_LANES];     /* point / line coordinates */
    unsigned vary_idx;
    unsigned implicit;          /* implicit varyings still to deliver */
    unsigned implicit_total;
    bool late_z;
    /* TLB write state */
    uint32_t wcfg;
    uint8_t wspec;
    unsigned wleft, wn, wsample;
    uint32_t wbuf[4][V3D_LANES];
    /* TLB read state */
    uint32_t rcfg;
    unsigned rleft, rn;
    uint32_t rbuf[4 * V3D_MAX_SAMPLES][V3D_LANES];
    V3DQPU *q;                  /* fragment shader state, reused */
    uint64_t samples;           /* passing samples of the current draw */
} FSCtx;

/* Number of samples per pixel in the tile buffer */
static inline int frame_samples(const V3DFrame *f)
{
    return f->msaa ? V3D_MAX_SAMPLES : 1;
}

/* Samples of lane l the shader still covers (its MSF) */
static inline unsigned lane_samples(V3DQPU *q, FSCtx *x, int l)
{
    if (x->tx[l] < 0 || !q->msf[l]) {
        return 0;
    }
    return x->r->f->msaa ? q->msf[l] : 1;
}

static inline int lane_idx(FSCtx *x, int l, int s)
{
    return v3d_tile_idx(x->r->f, x->tx[l], x->ty[l], s);
}

static bool flag_bit(const uint32_t *bits, unsigned i)
{
    return i < V3D_MAX_VARYINGS && (bits[i / 32] & (1u << (i % 32)));
}

static void fs_ldvary(V3DQPU *q, uint32_t *vary, uint32_t *c)
{
    FSCtx *x = q->opaque;
    RDraw *rd = x->rd;
    RPrim *p = x->p;
    const V3DDrawState *st = &rd->d->st;

    if (x->implicit) {
        unsigned k = x->implicit_total - x->implicit--;
        bool pid =
            rd->rec.insert_primitive_id_as_first_varying_to_fragment_shader;
        for (int l = 0; l < V3D_LANES; l++) {
            vary[l] = 0;
            if (pid && k == 0) {
                c[l] = p->prim_id;
            } else {
                unsigned comp = k - (pid ? 1 : 0);
                c[l] = v3d_fui(x->pc[comp & 1][l]);
            }
        }
        return;
    }

    unsigned i = x->vary_idx++;
    if (i >= rd->nvary) {
        memset(vary, 0, sizeof(uint32_t) * V3D_LANES);
        memset(c, 0, sizeof(uint32_t) * V3D_LANES);
        return;
    }
    const uint32_t *va = &g_array_index(rd->vary, uint32_t, 0);
    if (flag_bit(st->flat, i)) {
        uint32_t cv = va[p->prov * rd->nvary + i];
        for (int l = 0; l < V3D_LANES; l++) {
            vary[l] = 0;
            c[l] = cv;
        }
        return;
    }
    float a[3], iw[3];
    double dk[3];
    for (int k = 0; k < p->nv; k++) {
        a[k] = v3d_uif(va[p->v[k] * rd->nvary + i]);
        iw[k] = g_array_index(rd->verts, RVert, p->v[k]).invw;
    }
    bool noperspective = flag_bit(st->noperspective, i);
    /* a0 term: lambda0 * (a0 - a0) / w0 = 0 */
    for (int k = 1; k < p->nv; k++) {
        double d = a[k] - a[0];
        dk[k] = noperspective ? d : d * iw[k];
    }
    for (int l = 0; l < V3D_LANES; l++) {
        double acc = 0.0;
        for (int k = 1; k < p->nv; k++) {
            acc += x->lam[k][l] * dk[k];
        }
        vary[l] = v3d_fui((float)acc);
        c[l] = v3d_fui(a[0]);
    }
}

/* Decode a TLB specifier: number of 32-bit words it takes */
static unsigned spec_words(uint8_t spec)
{
    switch (spec >> 6) {
    case 3:
        return (spec & 1) ? 2 : 1;
    case 0:
    case 1:
        return (spec & 3) + 1;
    default:
        return 1;
    }
}

/* TLB specifier bit 2: one value for the pixel, else one per sample */
#define SPEC_PER_PIXEL  (1u << 2)

static void fs_apply_write(V3DQPU *q, FSCtx *x, uint16_t lanes)
{
    V3DRender *r = x->r;
    RDraw *rd = x->rd;
    uint8_t spec = x->wspec;
    unsigned type = spec >> 6;
    const V3DDrawState *st = &rd->d->st;

    if (type == 2) {
        if (((spec >> 4) & 3) != 0) {
            qemu_log_mask(LOG_UNIMP, "v3d: TLB stencil write\n");
            return;
        }
        bool qpu_z = spec & 8;      /* else the rasterised Z */
        for (int l = 0; l < V3D_LANES; l++) {
            unsigned m = lane_samples(q, x, l);
            if (!(lanes & (1u << l)) || !m) {
                continue;
            }
            for (int smp = 0; smp < frame_samples(r->f); smp++) {
                if (!(m & (1u << smp))) {
                    continue;
                }
                float z = qpu_z ? v3d_uif(x->wbuf[0][l]) : x->zs[smp][l];
                if (st->cfg & (1u << 18)) {
                    z = MIN(MAX(z, st->zmin), st->zmax);
                }
                if (r->f->depth_type != V3D_DEPTH_32F) {
                    z = MIN(MAX(z, 0.0f), 1.0f);
                }
                if (ds_test(r, rd, x->p->back, lane_idx(x, l, smp), z)) {
                    x->samples++;
                } else {
                    m &= ~(1u << smp);
                }
            }
            if (r->f->msaa) {
                q->msf[l] = m;
            } else if (!m) {
                q->msf[l] = 0;
            }
        }
        return;
    }

    int rt = 7 - ((spec >> 3) & 7);
    if (rt >= (int)r->f->num_rts || !r->f->rt[rt].used) {
        return;
    }
    /* per-sample writes go to sample wsample only */
    unsigned only = (r->f->msaa && !(spec & SPEC_PER_PIXEL)) ?
                    1u << x->wsample : 0xf;
    for (int l = 0; l < V3D_LANES; l++) {
        V3DColor c;
        unsigned m = lane_samples(q, x, l) & only;
        if (!(lanes & (1u << l)) || !m) {
            continue;
        }
        if (type == 3) {
            bool swap = spec & 2;
            for (unsigned w = 0; w < 2; w++) {
                uint32_t v = w < x->wn ? x->wbuf[w][l] : 0x3c000000;
                uint16_t lo = v, hi = v >> 16;
                c.f[w * 2 + 0] = v3d_f16_to_f32(swap ? lo : hi);
                c.f[w * 2 + 1] = v3d_f16_to_f32(swap ? hi : lo);
            }
        } else {
            c.u[0] = c.u[1] = c.u[2] = 0;
            c.u[3] = type == 0 ? v3d_fui(1.0f) : 1;
            for (unsigned w = 0; w < x->wn && w < 4; w++) {
                c.u[w] = x->wbuf[w][l];
            }
        }
        for (int smp = 0; smp < frame_samples(r->f); smp++) {
            if (m & (1u << smp)) {
                v3d_tlb_color_write(r->t, r->f, st, rt, lane_idx(x, l, smp),
                                    &c, type == 0);
            }
        }
    }
}

static void fs_tlb_write(V3DQPU *q, const uint32_t *val, uint16_t lanes,
                         bool has_cfg, uint32_t cfg)
{
    FSCtx *x = q->opaque;

    if (has_cfg) {
        x->wcfg = cfg;
    }
    if (!x->wleft) {
        uint8_t spec = x->wspec;
        /* per-sample colour writes repeat the specifier for each sample */
        if (x->r->f->msaa && x->wn && (spec >> 6) != 2 &&
            !(spec & SPEC_PER_PIXEL) && x->wsample + 1 < V3D_MAX_SAMPLES) {
            x->wsample++;
        } else {
            x->wspec = x->wcfg & 0xff;
            x->wcfg = (x->wcfg >> 8) | 0xff000000u;
            x->wsample = 0;
        }
        x->wleft = spec_words(x->wspec);
        x->wn = 0;
    }
    memcpy(x->wbuf[x->wn++ & 3], val, sizeof(uint32_t) * V3D_LANES);
    if (--x->wleft == 0) {
        fs_apply_write(q, x, lanes);
    }
}

static void fs_tlb_read(V3DQPU *q, uint32_t *out, bool has_cfg, uint32_t cfg)
{
    FSCtx *x = q->opaque;
    V3DRender *r = x->r;

    if (has_cfg) {
        x->rcfg = cfg;
    }
    if (!x->rleft) {
        uint8_t spec = x->rcfg & 0xff;
        unsigned type = spec >> 6;
        unsigned words = spec_words(spec);
        /* per-sample reads return each sample in turn */
        unsigned ns = r->f->msaa && !(spec & SPEC_PER_PIXEL) ?
                      V3D_MAX_SAMPLES : 1;
        x->rcfg = (x->rcfg >> 8) | 0xff000000u;
        x->rleft = words * ns;
        x->rn = 0;
        for (unsigned smp = 0; smp < ns; smp++) {
            uint32_t (*rb)[V3D_LANES] = &x->rbuf[smp * words];
            for (int l = 0; l < V3D_LANES; l++) {
                int idx = x->tx[l] < 0 ? 0 : lane_idx(x, l, ns > 1 ? smp :
                                                      q->sampid);
                if (type == 2) {
                    rb[0][l] = ((spec >> 4) & 3) ? r->t->st[idx]
                                                 : v3d_fui(r->t->z[idx]);
                    continue;
                }
                int rt = 7 - ((spec >> 3) & 7);
                static const V3DColor none;
                const V3DColor *c = rt < (int)r->f->num_rts ?
                                    &r->t->color[rt][idx] : &none;
                if (type == 3) {
                    bool swap = spec & 2;
                    for (unsigned w = 0; w < 2 && w < words; w++) {
                        uint16_t a = v3d_f32_to_f16(c->f[w * 2]);
                        uint16_t b = v3d_f32_to_f16(c->f[w * 2 + 1]);
                        rb[w][l] = swap ? (a | (uint32_t)b << 16)
                                        : (b | (uint32_t)a << 16);
                    }
                } else {
                    for (unsigned w = 0; w < 4 && w < words; w++) {
                        rb[w][l] = c->u[w];
                    }
                }
            }
        }
    }
    memcpy(out, x->rbuf[x->rn++ % (4 * V3D_MAX_SAMPLES)],
           sizeof(uint32_t) * V3D_LANES);
    x->rleft--;
}

static const V3DQPUEnv fs_env = {
    .ldvary = fs_ldvary,
    .tlb_write = fs_tlb_write,
    .tlb_read = fs_tlb_read,
};

/*
 * Shade one 4x4 block; px/py are pixel coordinates per lane, x->smask the
 * covered samples and x->zs their depth.
 */
static void shade_block(V3DRender *r, RDraw *rd, RPrim *p, FSCtx *x,
                        const int *px, const int *py, uint16_t cov)
{
    const V3DDrawState *st = &rd->d->st;
    V3DTile *t = r->t;
    V3DQPU *q;
    bool late = rd->rec.fragment_shader_does_z_writes;
    bool ms = r->f->msaa;
    int ns = frame_samples(r->f);
    /* sample rate shading: one invocation per covered sample */
    int passes = ms && rd->rec.enable_sample_rate_shading ? ns : 1;

    for (int l = 0; l < V3D_LANES; l++) {
        int tx = px[l] - t->x0, ty = py[l] - t->y0;
        bool in = tx >= 0 && ty >= 0 && tx < (int)r->f->tile_w &&
                  ty < (int)r->f->tile_h;
        x->tx[l] = in ? tx : -1;
        x->ty[l] = ty;
        if (!in || !(cov & (1u << l))) {
            cov &= ~(1u << l);
            x->smask[l] = 0;
        }
        for (int smp = 0; smp < ns; smp++) {
            float *z = &x->zs[smp][l];
            if (st->cfg & (1u << 18)) {
                *z = MIN(MAX(*z, st->zmin), st->zmax);
            }
            if (r->f->depth_type != V3D_DEPTH_32F) {
                *z = MIN(MAX(*z, 0.0f), 1.0f);
            }
        }
        if (st->cfg & (1u << 18)) {
            x->z[l] = MIN(MAX(x->z[l], st->zmin), st->zmax);
        }
        if (r->f->depth_type != V3D_DEPTH_32F) {
            x->z[l] = MIN(MAX(x->z[l], 0.0f), 1.0f);
        }
    }

    if (!late) {
        for (int l = 0; l < V3D_LANES; l++) {
            if (!(cov & (1u << l))) {
                continue;
            }
            for (int smp = 0; smp < ns; smp++) {
                if ((x->smask[l] & (1u << smp)) &&
                    !ds_test(r, rd, p->back, lane_idx(x, l, smp),
                             x->zs[smp][l])) {
                    x->smask[l] &= ~(1u << smp);
                }
            }
            x->samples += ctpop8(x->smask[l]);
            if (!x->smask[l]) {
                cov &= ~(1u << l);
            }
        }
    }
    if (!cov) {
        return;
    }

    if (!x->q) {
        x->q = g_new0(V3DQPU, 1);
    }
    q = x->q;
    for (int pass = 0; pass < passes; pass++) {
        uint16_t pcov = 0;
        for (int l = 0; l < V3D_LANES; l++) {
            if ((cov & (1u << l)) &&
                (passes == 1 || (x->smask[l] & (1u << pass)))) {
                pcov |= 1u << l;
            }
        }
        if (!pcov) {
            continue;
        }
        v3d_qpu_init(q, r->s, r->mem, V3D_STAGE_FS,
                     rd->rec.fragment_shader_code_address,
                     rd->rec.fragment_shader_uniforms_address,
                     rd->rec.fragment_shader_start_in_final_thread_section);
        q->env = &fs_env;
        q->opaque = x;
        q->revf = p->back;
        if (passes > 1) {
            q->sampid = pass;
            q->xoff = v3d_sample_pos[pass][0];
            q->yoff = v3d_sample_pos[pass][1];
        }
        for (int l = 0; l < V3D_LANES; l++) {
            q->xc[l] = px[l];
            q->yc[l] = py[l];
            if (!(pcov & (1u << l))) {
                q->msf[l] = 0;
            } else if (!ms) {
                q->msf[l] = 0xf;
            } else {
                q->msf[l] = passes > 1 ? 1u << pass : x->smask[l];
            }
            q->rf[1][l] = v3d_fui(x->w[l]);
            q->rf[2][l] = v3d_fui(passes > 1 ? x->zs[pass][l] : x->z[l]);
            q->rf[3][l] = v3d_fui(x->w[l]);
        }
        x->vary_idx = 0;
        x->implicit = x->implicit_total;
        x->wcfg = x->rcfg = 0xffffffffu;
        x->wleft = x->rleft = 0;
        x->wn = x->wsample = 0;
        x->late_z = late;
        if (!v3d_qpu_run(q, FS_BUDGET) || !q->ended) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "v3d: fragment shader at 0x%08x did not finish\n",
                          rd->rec.fragment_shader_code_address);
        }
    }
    if ((++r->fs_batches & 0x3ff) == 0) {
        v3d_report_ct_tick(r->s, 1);
    }
}

typedef struct Bounds {
    int x0, y0, x1, y1;         /* inclusive-exclusive pixel bounds */
} Bounds;

static void tile_bounds(V3DRender *r, RDraw *rd, Bounds *b)
{
    const V3DDrawState *st = &rd->d->st;

    b->x0 = r->t->x0;
    b->y0 = r->t->y0;
    b->x1 = MIN(r->t->x0 + (int)r->f->tile_w, (int)r->f->width);
    b->y1 = MIN(r->t->y0 + (int)r->f->tile_h, (int)r->f->height);
    if (st->clip_set) {
        b->x0 = MAX(b->x0, st->clip_x);
        b->y0 = MAX(b->y0, st->clip_y);
        b->x1 = MIN(b->x1, st->clip_x + st->clip_w);
        b->y1 = MIN(b->y1, st->clip_y + st->clip_h);
    }
}

static unsigned implicit_count(RDraw *rd, unsigned nv)
{
    unsigned n = rd->rec.insert_primitive_id_as_first_varying_to_fragment_shader
                 ? 1 : 0;
    if (!rd->rec.disable_implicit_point_line_varyings) {
        n += nv == 1 ? 2 : nv == 2 ? 1 : 0;
    }
    return n;
}

static void lane_xy(int bx, int by, int *px, int *py)
{
    for (int l = 0; l < V3D_LANES; l++) {
        int qd = l >> 2;
        px[l] = bx + (qd & 1) * 2 + (l & 1);
        py[l] = by + (qd >> 1) * 2 + ((l >> 1) & 1);
    }
}

static void raster_tri(V3DRender *r, RDraw *rd, RPrim *p, const Bounds *bd,
                       FSCtx *x)
{
    const RVert *v[3];
    int64_t X[3], Y[3];
    const V3DDrawState *st = &rd->d->st;

    for (int i = 0; i < 3; i++) {
        v[i] = &g_array_index(rd->verts, RVert, p->v[i]);
        X[i] = llrint((double)v[i]->x * 256.0);
        Y[i] = llrint((double)v[i]->y * 256.0);
    }
    int64_t area = (X[1] - X[0]) * (Y[2] - Y[0]) -
                   (X[2] - X[0]) * (Y[1] - Y[0]);
    if (area == 0) {
        return;
    }
    /* order so that the edge functions are positive inside */
    int o[3] = { 0, 1, 2 };
    if (area < 0) {
        o[1] = 2;
        o[2] = 1;
        area = -area;
    }
    int64_t ex[3], ey[3], ec[3];
    bool tl[3];
    for (int e = 0; e < 3; e++) {
        int a = o[e], b = o[(e + 1) % 3];
        int64_t dx = X[b] - X[a], dy = Y[b] - Y[a];
        /* E(p) = dx * (py - Ya) - dy * (px - Xa) */
        ex[e] = -dy;
        ey[e] = dx;
        ec[e] = dy * X[a] - dx * Y[a];
        tl[e] = dy < 0 || (dy == 0 && dx > 0);
    }

    /* bounding box */
    double fx0 = MIN(MIN(v[0]->x, v[1]->x), v[2]->x);
    double fy0 = MIN(MIN(v[0]->y, v[1]->y), v[2]->y);
    double fx1 = MAX(MAX(v[0]->x, v[1]->x), v[2]->x);
    double fy1 = MAX(MAX(v[0]->y, v[1]->y), v[2]->y);
    int x0 = MAX(bd->x0, (int)floor(fx0));
    int y0 = MAX(bd->y0, (int)floor(fy0));
    int x1 = MIN(bd->x1, (int)ceil(fx1) + 1);
    int y1 = MIN(bd->y1, (int)ceil(fy1) + 1);
    if (x0 >= x1 || y0 >= y1) {
        return;
    }

    /* depth offset */
    float zoff = 0.0f;
    if (st->cfg & (1u << 11)) {
        double fa = (double)(v[1]->x - v[0]->x) * (v[2]->y - v[0]->y) -
                    (double)(v[2]->x - v[0]->x) * (v[1]->y - v[0]->y);
        double dzdx = ((v[1]->z - v[0]->z) * (v[2]->y - v[0]->y) -
                       (v[2]->z - v[0]->z) * (v[1]->y - v[0]->y)) / fa;
        double dzdy = ((v[2]->z - v[0]->z) * (v[1]->x - v[0]->x) -
                       (v[1]->z - v[0]->z) * (v[2]->x - v[0]->x)) / fa;
        double m = MAX(fabs(dzdx), fabs(dzdy));
        zoff = st->depth_offset_factor * m +
               st->depth_offset_units / 16777216.0;
        if (st->depth_offset_limit > 0) {
            zoff = MIN(zoff, st->depth_offset_limit);
        } else if (st->depth_offset_limit < 0) {
            zoff = MAX(zoff, st->depth_offset_limit);
        }
    }

    /* multisampling: coverage and depth at each sample (1/256 pixel) */
    bool ms = r->f->msaa, ovs = ms && ((st->cfg >> 14) & 3);
    int sp[V3D_MAX_SAMPLES][2];
    for (int smp = 0; smp < V3D_MAX_SAMPLES; smp++) {
        sp[smp][0] = (int)(v3d_sample_pos[smp][0] * 256.0f);
        sp[smp][1] = (int)(v3d_sample_pos[smp][1] * 256.0f);
    }

    x->implicit_total = implicit_count(rd, 3);

    /*
     * Edge functions at the pixel centres of a 4x4 block relative to its
     * first pixel, biased so that a covered pixel is >= 0 for all three,
     * and their maximum over the block (over the samples with MSAA).
     */
    int ox[V3D_LANES], oy[V3D_LANES];
    int64_t eo[3][V3D_LANES], bias[3], emax[3];
    double vz[3], viw[3];
    lane_xy(0, 0, ox, oy);
    for (int k = 0; k < 3; k++) {
        for (int l = 0; l < V3D_LANES; l++) {
            eo[k][l] = (ex[k] * ox[l] + ey[k] * oy[l]) * 256;
        }
        bias[k] = tl[k] ? 0 : -1;
        emax[k] = (MAX(ex[k], 0) + MAX(ey[k], 0)) * 768 + bias[k];
        if (ms) {
            emax[k] += (ABS(ex[k]) + ABS(ey[k])) * 128;
        }
        vz[k] = v[k]->z;
        viw[k] = v[k]->invw;
    }

    int bx0 = x0 & ~3, by0 = y0 & ~3;
    for (int by = by0; by < y1; by += 4) {
        for (int bx = bx0; bx < x1; bx += 4) {
            int px[V3D_LANES], py[V3D_LANES];
            int64_t eb[3], e[3][V3D_LANES], acc[V3D_LANES];
            uint16_t cov = 0;

            for (int k = 0; k < 3; k++) {
                eb[k] = ex[k] * ((int64_t)bx * 256 + 128) +
                        ey[k] * ((int64_t)by * 256 + 128) + ec[k];
            }
            if (((eb[0] + emax[0]) | (eb[1] + emax[1]) |
                 (eb[2] + emax[2])) < 0) {
                continue;       /* outside of an edge */
            }
            for (int l = 0; l < V3D_LANES; l++) {
                px[l] = bx + ox[l];
                py[l] = by + oy[l];
                acc[l] = px[l] >= x0 && px[l] < x1 &&
                         py[l] >= y0 && py[l] < y1 ? 0 : -1;
            }
            for (int k = 0; k < 3; k++) {
                for (int l = 0; l < V3D_LANES; l++) {
                    e[k][l] = eb[k] + eo[k][l];
                    acc[l] |= e[k][l] + bias[k];
                }
            }
            if (!ms) {
                for (int l = 0; l < V3D_LANES; l++) {
                    x->smask[l] = acc[l] >= 0;
                    cov |= (acc[l] >= 0) << l;
                }
                if (!cov) {
                    continue;
                }
            }

            /* barycentrics: edge opposite to each vertex */
            for (int l = 0; l < V3D_LANES; l++) {
                x->lam[o[2]][l] = (double)e[0][l] / area;
                x->lam[o[0]][l] = (double)e[1][l] / area;
                x->lam[o[1]][l] = (double)e[2][l] / area;
            }
            for (int l = 0; l < V3D_LANES; l++) {
                double sw = 0.0, z = 0.0;
                for (int k = 0; k < 3; k++) {
                    sw += x->lam[k][l] * viw[k];
                    z += x->lam[k][l] * vz[k];
                }
                x->w[l] = sw != 0.0 ? (float)(1.0 / sw) : 0.0f;
                x->z[l] = (float)z + zoff;
                x->zs[0][l] = x->z[l];
            }
            for (int l = 0; ms && l < V3D_LANES; l++) {
                bool in = px[l] >= x0 && px[l] < x1 &&
                          py[l] >= y0 && py[l] < y1;

                x->smask[l] = 0;
                for (int smp = 0; smp < V3D_MAX_SAMPLES; smp++) {
                    int64_t qx = (int64_t)px[l] * 256 +
                                 (ovs ? sp[smp][0] : 128);
                    int64_t qy = (int64_t)py[l] * 256 +
                                 (ovs ? sp[smp][1] : 128);
                    int64_t es[3];
                    bool sin = in;
                    for (int k = 0; k < 3; k++) {
                        es[k] = ex[k] * qx + ey[k] * qy + ec[k];
                        if (es[k] < 0 || (es[k] == 0 && !tl[k])) {
                            sin = false;
                        }
                    }
                    x->smask[l] |= sin << smp;
                    x->zs[smp][l] = (float)((es[0] * (double)v[o[2]]->z +
                                             es[1] * (double)v[o[0]]->z +
                                             es[2] * (double)v[o[1]]->z) /
                                            area) + zoff;
                }
                x->smask[l] &= st->sample_mask;
                if (x->smask[l]) {
                    cov |= 1u << l;
                }
            }
            if (cov) {
                shade_block(r, rd, p, x, px, py, cov);
            }
        }
    }
}

static void raster_point(V3DRender *r, RDraw *rd, RPrim *p, const Bounds *bd,
                         FSCtx *x)
{
    const RVert *v = &g_array_index(rd->verts, RVert, p->v[0]);
    float size = MAX(v->psize, 1.0f);
    float left = v->x - size * 0.5f, top = v->y - size * 0.5f;
    int x0 = MAX(bd->x0, (int)ceilf(left - 0.5f));
    int y0 = MAX(bd->y0, (int)ceilf(top - 0.5f));
    int x1 = MIN(bd->x1, (int)ceilf(left + size - 0.5f));
    int y1 = MIN(bd->y1, (int)ceilf(top + size - 0.5f));

    if (r->f->msaa) {
        /* pixels with any sample inside */
        x0 = MAX(bd->x0, (int)floorf(left - 0.125f));
        y0 = MAX(bd->y0, (int)floorf(top - 0.125f));
        x1 = MIN(bd->x1, (int)ceilf(left + size) + 1);
        y1 = MIN(bd->y1, (int)ceilf(top + size) + 1);
    }
    if (x0 >= x1 || y0 >= y1) {
        return;
    }
    x->implicit_total = implicit_count(rd, 1);
    for (int by = y0 & ~3; by < y1; by += 4) {
        for (int bx = x0 & ~3; bx < x1; bx += 4) {
            int px[V3D_LANES], py[V3D_LANES];
            uint16_t cov = 0;
            lane_xy(bx, by, px, py);
            for (int l = 0; l < V3D_LANES; l++) {
                bool in = px[l] >= x0 && px[l] < x1 &&
                          py[l] >= y0 && py[l] < y1;
                x->smask[l] = in;
                if (r->f->msaa && (rd->d->st.cfg >> 14) & 3) {
                    /* samples inside the point's square */
                    x->smask[l] = 0;
                    for (int smp = 0; smp < V3D_MAX_SAMPLES; smp++) {
                        float sx = px[l] + v3d_sample_pos[smp][0];
                        float sy = py[l] + v3d_sample_pos[smp][1];
                        bool sin = sx >= left && sx < left + size &&
                                   sy >= top && sy < top + size &&
                                   px[l] >= bd->x0 && px[l] < bd->x1 &&
                                   py[l] >= bd->y0 && py[l] < bd->y1;
                        x->smask[l] |= sin << smp;
                    }
                } else if (r->f->msaa && in) {
                    x->smask[l] = 0xf;
                }
                if (r->f->msaa) {
                    x->smask[l] &= rd->d->st.sample_mask;
                }
                if (x->smask[l]) {
                    cov |= 1u << l;
                }
                for (int smp = 0; smp < V3D_MAX_SAMPLES; smp++) {
                    x->zs[smp][l] = v->z;
                }
                x->lam[0][l] = 1.0;
                x->lam[1][l] = x->lam[2][l] = 0.0;
                x->w[l] = v->invw ? 1.0f / v->invw : 1.0f;
                x->z[l] = v->z;
                x->pc[0][l] = (px[l] + 0.5f - left) / size;
                x->pc[1][l] = (py[l] + 0.5f - top) / size;
            }
            if (cov) {
                shade_block(r, rd, p, x, px, py, cov);
            }
        }
    }
}

static void raster_line(V3DRender *r, RDraw *rd, RPrim *p, const Bounds *bd,
                        FSCtx *x)
{
    const RVert *a = &g_array_index(rd->verts, RVert, p->v[0]);
    const RVert *b = &g_array_index(rd->verts, RVert, p->v[1]);
    float dx = b->x - a->x, dy = b->y - a->y;
    float len2 = dx * dx + dy * dy;
    float hw = MAX(rd->d->st.line_width, 1.0f) * 0.5f;

    if (len2 <= 0.0f) {
        return;
    }
    float len = sqrtf(len2);
    int x0 = MAX(bd->x0, (int)floorf(MIN(a->x, b->x) - hw));
    int y0 = MAX(bd->y0, (int)floorf(MIN(a->y, b->y) - hw));
    int x1 = MIN(bd->x1, (int)ceilf(MAX(a->x, b->x) + hw) + 1);
    int y1 = MIN(bd->y1, (int)ceilf(MAX(a->y, b->y) + hw) + 1);
    bool xmajor = fabsf(dx) >= fabsf(dy);

    if (x0 >= x1 || y0 >= y1) {
        return;
    }
    x->implicit_total = implicit_count(rd, 2);
    for (int by = y0 & ~3; by < y1; by += 4) {
        for (int bx = x0 & ~3; bx < x1; bx += 4) {
            int px[V3D_LANES], py[V3D_LANES];
            uint16_t cov = 0;
            lane_xy(bx, by, px, py);
            for (int l = 0; l < V3D_LANES; l++) {
                float cx = px[l] + 0.5f - a->x, cy = py[l] + 0.5f - a->y;
                /* position along the major axis */
                float t = xmajor ? cx / dx : cy / dy;
                /*
                 * Signed distance along the minor axis, half-open so a line
                 * on a pixel boundary still covers one row (column)
                 */
                float d = xmajor ? cy - t * dy : cx - t * dx;
                bool in = px[l] >= x0 && px[l] < x1 &&
                          py[l] >= y0 && py[l] < y1;
                x->smask[l] = in && t >= 0.0f && t < 1.0f && d >= -hw &&
                              d < hw;
                if (r->f->msaa) {
                    bool ovs = (rd->d->st.cfg >> 14) & 3;
                    x->smask[l] = 0;
                    for (int smp = 0; smp < V3D_MAX_SAMPLES; smp++) {
                        float sx = (ovs ? v3d_sample_pos[smp][0] : 0.5f) +
                                   px[l] - a->x;
                        float sy = (ovs ? v3d_sample_pos[smp][1] : 0.5f) +
                                   py[l] - a->y;
                        /* multisampled lines cover a rectangle */
                        float st = (sx * dx + sy * dy) / len2;
                        float sd = fabsf(sx * dy - sy * dx) / len;
                        x->smask[l] |= (in && st >= 0.0f && st < 1.0f &&
                                        sd < hw) << smp;
                    }
                    x->smask[l] &= rd->d->st.sample_mask;
                }
                if (x->smask[l]) {
                    cov |= 1u << l;
                }
                double tl = MIN(MAX(t, 0.0f), 1.0f);
                x->lam[0][l] = 1.0 - tl;
                x->lam[1][l] = tl;
                x->lam[2][l] = 0.0;
                double sw = (1.0 - tl) * a->invw + tl * b->invw;
                x->w[l] = sw != 0.0 ? (float)(1.0 / sw) : 1.0f;
                x->z[l] = (float)((1.0 - tl) * a->z + tl * b->z);
                for (int smp = 0; smp < V3D_MAX_SAMPLES; smp++) {
                    x->zs[smp][l] = x->z[l];
                }
                x->pc[0][l] = t * len;
                x->pc[1][l] = 0.0f;
            }
            if (cov) {
                shade_block(r, rd, p, x, px, py, cov);
            }
        }
    }
}

/* ------------------------------------------------------------------ */

V3DRender *v3d_render_new(BCM2712V3DState *s, V3DMem *mem, V3DFrame *f,
                          V3DTile *tile, V3DBinList *bin)
{
    V3DRender *r = g_new0(V3DRender, 1);

    r->s = s;
    r->mem = mem;
    r->f = f;
    r->t = tile;
    r->bin = bin;
    r->ndraws = bin->draws->len;
    r->draws = g_new0(RDraw, r->ndraws);
    for (unsigned i = 0; i < r->ndraws; i++) {
        r->draws[i].d = &g_array_index(bin->draws, V3DDraw, i);
    }
    return r;
}

void v3d_render_set_pool(V3DRender *r, V3DPool *pool, V3DMem **wmem)
{
    r->pool = pool;
    r->wmem = wmem;
}

/* Sort the primitives of a draw into per-tile lists, keeping their order */
static void bin_prims(V3DRender *r, RDraw *rd)
{
    unsigned tw = DIV_ROUND_UP(r->f->width, r->f->tile_w);
    unsigned th = DIV_ROUND_UP(r->f->height, r->f->tile_h);
    unsigned n = tw * th;
    uint32_t total = 0;

    if (!rd->prims || !rd->prims->len || !n) {
        return;
    }
    rd->tiles_x = tw;
    rd->tiles_y = th;
    rd->tile_start = g_new0(uint32_t, n + 1);
    for (int pass = 0; pass < 2; pass++) {
        for (unsigned k = 0; k < rd->prims->len; k++) {
            RPrim *p = &g_array_index(rd->prims, RPrim, k);
            unsigned x1 = MIN(p->tx1, tw - 1), y1 = MIN(p->ty1, th - 1);
            for (unsigned ty = p->ty0; ty <= y1; ty++) {
                for (unsigned tx = p->tx0; tx <= x1; tx++) {
                    unsigned t = ty * tw + tx;
                    if (pass == 0) {
                        rd->tile_start[t + 1]++;
                    } else {
                        rd->tile_prims[rd->tile_start[t]++] = k;
                    }
                }
            }
        }
        if (pass == 0) {
            for (unsigned t = 0; t < n; t++) {
                rd->tile_start[t + 1] += rd->tile_start[t];
            }
            total = rd->tile_start[n];
            rd->tile_prims = g_new(uint32_t, MAX(total, 1));
        }
    }
    /* the fill pass advanced each start to the next tile's start */
    memmove(rd->tile_start + 1, rd->tile_start, n * sizeof(uint32_t));
    rd->tile_start[0] = 0;
}

/* Shade and bin the vertices of all draws (before rendering in parallel) */
void v3d_render_prepare(V3DRender *r)
{
    for (unsigned i = 0; i < r->ndraws; i++) {
        if (!r->draws[i].prepared) {
            prepare_draw(r, &r->draws[i]);
            bin_prims(r, &r->draws[i]);
        }
    }
}

/*
 * Render one tile into tile, with memory accesses through mem. Different
 * tiles can be rendered concurrently once the draws are prepared.
 */
void v3d_render_tile(V3DRender *shared, V3DTile *tile, V3DMem *mem,
                     int tx, int ty, unsigned layer)
{
    FSCtx *x = g_new0(FSCtx, 1);
    V3DRender view = *shared;
    V3DRender *r = &view;

    v3d_render_prepare(shared);
    r->t = tile;
    r->mem = mem;
    r->fs_batches = 0;
    x->r = r;
    for (unsigned i = 0; i < r->ndraws; i++) {
        RDraw *rd = &r->draws[i];
        Bounds bd;

        tile_bounds(r, rd, &bd);
        if (bd.x0 >= bd.x1 || bd.y0 >= bd.y1) {
            continue;
        }
        x->rd = rd;
        if (!rd->tile_start || tx < 0 || ty < 0 ||
            tx >= (int)rd->tiles_x || ty >= (int)rd->tiles_y) {
            continue;
        }
        unsigned t = ty * rd->tiles_x + tx;
        for (unsigned j = rd->tile_start[t]; j < rd->tile_start[t + 1]; j++) {
            unsigned k = rd->tile_prims[j];
            RPrim *p = &g_array_index(rd->prims, RPrim, k);
            if (tx < p->tx0 || tx > p->tx1 || ty < p->ty0 || ty > p->ty1 ||
                p->layer != layer) {
                continue;
            }
            x->p = p;
            switch (p->nv) {
            case 1:
                raster_point(r, rd, p, &bd, x);
                break;
            case 2:
                raster_line(r, rd, p, &bd, x);
                break;
            default:
                raster_tri(r, rd, p, &bd, x);
                break;
            }
        }
        if (x->samples) {
            qatomic_add(&rd->samples_passed, x->samples);
            x->samples = 0;
        }
    }
    g_free(x->q);
    g_free(x);
}

void v3d_render_free(V3DRender *r)
{
    for (unsigned i = 0; i < r->ndraws; i++) {
        RDraw *rd = &r->draws[i];
        uint32_t qa = rd->d->st.occlusion_addr;
        if (qa && rd->samples_passed) {
            v3d_st32(r->mem, qa, v3d_ld32(r->mem, qa) +
                     (uint32_t)rd->samples_passed);
        }
        g_free(rd->tile_start);
        g_free(rd->tile_prims);
        if (rd->verts) {
            g_array_free(rd->verts, true);
            g_array_free(rd->vary, true);
            g_array_free(rd->prims, true);
        }
    }
    g_free(r->draws);
    g_free(r);
}

/* ------------------------------------------------------------------ */
/* Transform feedback and primitive counts (at bin time) */

typedef void (*PrimFn)(void *opaque, unsigned nv, const uint32_t *v);

/*
 * Split a draw into independent primitives in the order OpenGL defines
 * for transform feedback (it keeps the provoking vertex convention).
 */
static void decompose(const uint32_t *slot, uint32_t count, uint8_t mode,
                      bool first_pv, PrimFn fn, void *opaque)
{
    uint32_t start = 0;

    while (start < count) {
        uint32_t end = start;
        while (end < count && slot[end] != RESTART_SLOT) {
            end++;
        }
        const uint32_t *s = slot + start;
        uint32_t n = end - start;
        uint32_t v[3];

        switch (mode) {
        case 0:
            for (uint32_t i = 0; i < n; i++) {
                fn(opaque, 1, &s[i]);
            }
            break;
        case 1:
            for (uint32_t i = 0; i + 1 < n; i += 2) {
                fn(opaque, 2, &s[i]);
            }
            break;
        case 2:
        case 3:
            for (uint32_t i = 0; i + 1 < n; i++) {
                fn(opaque, 2, &s[i]);
            }
            if (mode == 2 && n > 2) {
                v[0] = s[n - 1];
                v[1] = s[0];
                fn(opaque, 2, v);
            }
            break;
        case 4:
            for (uint32_t i = 0; i + 2 < n; i += 3) {
                fn(opaque, 3, &s[i]);
            }
            break;
        case 5:
            for (uint32_t i = 0; i + 2 < n; i++) {
                if (first_pv) {
                    v[0] = s[i];
                    v[1] = s[i + 1 + (i & 1)];
                    v[2] = s[i + 2 - (i & 1)];
                } else {
                    v[0] = s[i + (i & 1)];
                    v[1] = s[i + 1 - (i & 1)];
                    v[2] = s[i + 2];
                }
                fn(opaque, 3, v);
            }
            break;
        case 6:
            for (uint32_t i = 0; i + 2 < n; i++) {
                if (first_pv) {
                    v[0] = s[i + 1];
                    v[1] = s[i + 2];
                    v[2] = s[0];
                } else {
                    v[0] = s[0];
                    v[1] = s[i + 1];
                    v[2] = s[i + 2];
                }
                fn(opaque, 3, v);
            }
            break;
        default:
            break;
        }
        start = end + 1;
    }
}

static void count_prim(void *opaque, unsigned nv, const uint32_t *v)
{
    (*(uint32_t *)opaque)++;
}

/* Number of primitives a draw generates (all instances) */
static uint32_t gs_count_prims(BCM2712V3DState *s, V3DMem *mem,
                               const V3DDraw *d);

uint32_t v3d_count_prims(BCM2712V3DState *s, V3DMem *mem, const V3DDraw *d)
{
    uint32_t n = 0, *slot;

    if (d->has_gs) {
        return gs_count_prims(s, mem, d);
    }

    if (!d->indexed || !d->restart) {
        uint32_t c = d->count, per;
        switch (d->mode) {
        case 0:
            per = c;
            break;
        case 1:
            per = c / 2;
            break;
        case 2:
            per = c < 2 ? 0 : c > 2 ? c : 1;
            break;
        case 3:
            per = c < 2 ? 0 : c - 1;
            break;
        case 4:
            per = c / 3;
            break;
        case 5:
        case 6:
            per = c < 3 ? 0 : c - 2;
            break;
        default:
            per = 0;
            break;
        }
        return per * d->instances;
    }
    slot = g_new(uint32_t, d->count);
    uint32_t *uniq = g_new(uint32_t, d->count);
    gather_vertices(mem, d, slot, uniq);
    decompose(slot, d->count, d->mode, false, count_prim, &n);
    g_free(uniq);
    g_free(slot);
    return n * d->instances;
}

typedef struct TFCtx {
    V3DMem *mem;
    V3DTFState *tf;
    const uint32_t *out;        /* coordinate shader outputs */
    unsigned rows;
} TFCtx;

static void tf_prim(void *opaque, unsigned nv, const uint32_t *v)
{
    TFCtx *c = opaque;
    V3DTFState *tf = c->tf;
    uint32_t words[V3D_TF_BUFFERS] = { 0 };

    for (unsigned i = 0; i < tf->nspecs; i++) {
        words[tf->spec[i].buf] += tf->spec[i].count;
    }
    for (unsigned b = 0; b < V3D_TF_BUFFERS; b++) {
        if (words[b] &&
            (uint64_t)tf->buf[b].used + nv * words[b] > tf->buf[b].size) {
            tf->counts[V3D_PC_TF_OVERFLOW]++;
            return;
        }
    }
    for (unsigned k = 0; k < nv; k++) {
        const uint32_t *o = c->out + (size_t)v[k] * c->rows;
        for (unsigned i = 0; i < tf->nspecs; i++) {
            unsigned b = tf->spec[i].buf, n = tf->spec[i].count;
            uint32_t data[16];
            for (unsigned j = 0; j < n; j++) {
                data[j] = cpu_to_le32(o[tf->spec[i].first + j]);
            }
            v3d_mem_write(c->mem, tf->buf[b].addr + tf->buf[b].used * 4,
                          data, n * 4);
            tf->buf[b].used += n;
            tf->counts[V3D_PC_TF_WORDS0 + b] += n;
        }
    }
    tf->counts[V3D_PC_TF_WRITTEN]++;
}

/*
 * Run a draw's coordinate shader and write the transform feedback outputs.
 * The specs index the coordinate shader's VPM output (Xc, Yc, Zc, Wc, Xs,
 * Ys, [point size], varyings).
 */
static void gs_tf_draw(BCM2712V3DState *s, V3DMem *mem, const V3DDraw *d,
                       V3DTFState *tf);

void v3d_tf_draw(BCM2712V3DState *s, V3DMem *mem, const V3DDraw *d,
                 V3DTFState *tf)
{
    RDraw rd = { .d = d };
    V3DRender r = { .s = s, .mem = mem };
    unsigned rows = 1;

    if (d->has_gs) {
        gs_tf_draw(s, mem, d, tf);
        return;
    }
    for (unsigned i = 0; i < tf->nspecs; i++) {
        rows = MAX(rows, tf->spec[i].first + tf->spec[i].count);
    }
    if (rows > VPM_ROWS || !d->count) {
        return;
    }
    rdraw_unpack(&rd);

    uint32_t *slot = g_new(uint32_t, d->count);
    uint32_t *uniq = g_new(uint32_t, d->count);
    uint32_t nuniq = gather_vertices(mem, d, slot, uniq);
    uint32_t *out = g_new(uint32_t, (size_t)MAX(nuniq, 1) * rows);
    TFCtx c = { .mem = mem, .tf = tf, .out = out, .rows = rows };

    for (uint32_t inst = 0; inst < d->instances; inst++) {
        shade_vertices(&r, &rd, true, uniq, nuniq,
                       d->first_instance_id + inst, rows, out);
        decompose(slot, d->count, d->mode, d->st.cfg & (1u << 29),
                  tf_prim, &c);
    }
    g_free(out);
    g_free(uniq);
    g_free(slot);
}

/* ------------------------------------------------------------------ */
/* Geometry shaders */

#define GS_VPM_ROWS     2048    /* output header and vertices of a lane */
#define GS_IN_ROWS      64      /* VS output words per vertex read by a GS */

typedef struct GSPrim {
    uint8_t nv, layer;
    uint32_t v[3];              /* output vertices */
    uint32_t prov;              /* provoking vertex */
} GSPrim;

typedef struct GSOut {
    GArray *data;               /* uint32_t, vsize words per vertex */
    unsigned vsize;
    uint32_t nverts;
    GArray *prims;              /* GSPrim */
} GSOut;

typedef struct GSIn {
    const uint32_t *vs_out;     /* GS_IN_ROWS words per vertex */
    const uint32_t *pv;         /* nin vertices per input primitive */
    unsigned nin;
    uint32_t nprims;
    uint32_t first;             /* input primitive of lane 0 */
} GSIn;

static uint32_t gs_vpm_in(V3DQPU *q, int l, uint32_t row, uint32_t col,
                          bool generic)
{
    GSIn *g = q->opaque;

    if (!generic) {
        /* the primitive ID is in the first word of the input header */
        return row == 0 ? g->first + l : 0;
    }
    if (col >= g->nin || row >= GS_IN_ROWS || g->first + l >= g->nprims) {
        return 0;
    }
    uint32_t v = g->pv[(g->first + l) * g->nin + col];
    return g->vs_out[(size_t)v * GS_IN_ROWS + row];
}

static const V3DQPUEnv gs_env = {
    .vpm_in = gs_vpm_in,
};

/* Input primitives of a draw as the geometry shader sees them */
static unsigned gs_in_verts(uint8_t mode)
{
    static const uint8_t n[16] = {
        1, 2, 2, 2, 3, 3, 3, 0, 4, 4, 6, 6, 0, 0, 0, 0,
    };
    return n[mode & 15];
}

static void gs_collect(void *opaque, unsigned nv, const uint32_t *v)
{
    g_array_append_vals(opaque, v, nv);
}

static void gs_inputs(const uint32_t *slot, uint32_t count, uint8_t mode,
                      bool first_pv, GArray *pv)
{
    uint32_t start = 0;

    if (mode < 7) {
        decompose(slot, count, mode, first_pv, gs_collect, pv);
        return;
    }
    while (start < count) {
        uint32_t end = start;
        while (end < count && slot[end] != RESTART_SLOT) {
            end++;
        }
        const uint32_t *s = slot + start;
        uint32_t n = end - start;
        switch (mode) {
        case 8:     /* lines with adjacency */
            for (uint32_t i = 0; i + 3 < n; i += 4) {
                g_array_append_vals(pv, &s[i], 4);
            }
            break;
        case 9:     /* line strip with adjacency */
            for (uint32_t i = 0; i + 3 < n; i++) {
                g_array_append_vals(pv, &s[i], 4);
            }
            break;
        case 10:    /* triangles with adjacency */
            for (uint32_t i = 0; i + 5 < n; i += 6) {
                g_array_append_vals(pv, &s[i], 6);
            }
            break;
        case 11: {  /* triangle strip with adjacency (GL table 10.1) */
            uint32_t nt = n >= 6 ? (n - 4) / 2 : 0;
            for (uint32_t i = 0; i < nt; i++) {
                uint32_t v[6], j = 2 * i;
                bool odd = i & 1;
                v[0] = odd ? j + 2 : j;
                v[2] = odd ? j : j + 2;
                v[4] = j + 4;
                v[1] = i == 0 ? 1 : j - 2;
                if (nt == 1) {
                    v[3] = 5;
                    v[5] = 3;
                } else if (i == 0) {
                    v[3] = 6;
                    v[5] = 3;
                } else if (i == nt - 1) {
                    v[3] = odd ? j + 3 : j + 5;
                    v[5] = odd ? j + 5 : j + 3;
                } else {
                    v[3] = odd ? j + 3 : j + 6;
                    v[5] = odd ? j + 6 : j + 3;
                }
                for (int k = 0; k < 6; k++) {
                    v[k] = s[v[k]];
                }
                g_array_append_vals(pv, v, 6);
            }
            break;
        }
        default:
            qemu_log_mask(LOG_UNIMP, "v3d: GS input primitive %u\n", mode);
            return;
        }
        start = end + 1;
    }
}

/* Collect the vertices of one GS lane into output primitives */
static void gs_parse(uint32_t (*vpm)[V3D_LANES], int l, unsigned fmt,
                     bool first_pv, GSOut *out)
{
    uint32_t h0 = vpm[0][l];
    unsigned count = h0 >> 16, hsize = h0 & 0xffff;
    uint32_t strip[3];
    unsigned len = 0;

    for (unsigned k = 0; k < count && 1 + k < hsize; k++) {
        uint32_t vh = vpm[1 + k][l];
        unsigned dlen = (vh >> 8) & 0xff, layer = (vh >> 16) & 0xff;
        unsigned base = hsize + k * dlen;
        uint32_t v;

        if (!dlen || base + dlen > GS_VPM_ROWS) {
            break;
        }
        if (vh & 1) {
            len = 0;            /* a new primitive (strip) starts */
        }
        if (!out->vsize) {
            out->vsize = dlen;
        }
        for (unsigned j = 0; j < out->vsize; j++) {
            uint32_t w = j < dlen ? vpm[base + j][l] : 0;
            g_array_append_val(out->data, w);
        }
        v = out->nverts++;

        GSPrim p = { .layer = layer };
        if (len < 3) {
            strip[len] = v;
        } else {
            strip[0] = strip[1];
            strip[1] = strip[2];
            strip[2] = v;
        }
        len++;
        switch (fmt) {
        case 0:     /* points */
            p.nv = 1;
            p.v[0] = p.prov = v;
            break;
        case 1:     /* line strip */
            if (len < 2) {
                continue;
            }
            p.nv = 2;
            p.v[0] = strip[MIN(len, 3) - 2];
            p.v[1] = v;
            p.prov = first_pv ? p.v[0] : v;
            break;
        default:    /* triangle strip, keeping the winding */
            if (len < 3) {
                continue;
            }
            p.nv = 3;
            if ((len - 3) & 1) {
                p.v[0] = strip[1];
                p.v[1] = strip[0];
            } else {
                p.v[0] = strip[0];
                p.v[1] = strip[1];
            }
            p.v[2] = v;
            p.prov = first_pv ? strip[0] : v;
            break;
        }
        g_array_append_val(out->prims, p);
    }
}

/*
 * Run the geometry shader (bin or render mode) over the input primitives
 * pv of one instance; vs_out holds the outputs of the shaded vertices.
 */
static void gs_run(V3DRender *r, RDraw *rd, bool bin, const uint32_t *vs_out,
                   GArray *pv, unsigned nin, GSOut *out)
{
    const struct V3D71_GEOMETRY_SHADER_STATE_RECORD *g = &rd->gs;
    unsigned ninv = MAX(rd->gsc.geometry_shader_instances, 1);
    uint32_t nprims = nin ? pv->len / nin : 0;
    uint32_t pc = bin ? g->geometry_bin_mode_shader_code_address
                      : g->geometry_render_mode_shader_code_address;
    uint32_t unif = bin ? g->geometry_bin_mode_shader_uniforms_address
                        : g->geometry_render_mode_shader_uniforms_address;
    bool single = bin ?
        g->geometry_bin_mode_shader_start_in_final_thread_section :
        g->geometry_render_mode_shader_start_in_final_thread_section;
    bool first_pv = rd->d->st.cfg & (1u << 29);
    size_t lane_buf = sizeof(uint32_t) * V3D_LANES * GS_VPM_ROWS;
    uint32_t (*vpm)[V3D_LANES] = g_malloc(lane_buf * ninv);
    V3DQPU *q = g_new0(V3DQPU, 1);
    GSIn in = { .vs_out = vs_out, .pv = (const uint32_t *)pv->data,
                .nin = nin, .nprims = nprims };

    for (uint32_t base = 0; base < nprims; base += V3D_LANES) {
        unsigned cnt = MIN(V3D_LANES, nprims - base);

        in.first = base;
        for (unsigned inv = 0; inv < ninv; inv++) {
            uint32_t (*o)[V3D_LANES] = vpm + inv * GS_VPM_ROWS;
            memset(o, 0, lane_buf);
            v3d_qpu_init(q, r->s, r->mem, V3D_STAGE_GS, pc, unif, single);
            q->env = &gs_env;
            q->opaque = &in;
            q->valid = (1u << cnt) - 1;
            q->iid = inv;
            q->vpm_out = o;
            q->vpm_out_rows = GS_VPM_ROWS;
            if (!v3d_qpu_run(q, VS_BUDGET) || !q->ended) {
                qemu_log_mask(LOG_GUEST_ERROR,
                              "v3d: geometry shader at 0x%08x did not "
                              "finish\n", pc);
            }
        }
        /* primitives in order, the invocations of each one in turn */
        for (unsigned l = 0; l < cnt; l++) {
            for (unsigned inv = 0; inv < ninv; inv++) {
                gs_parse(vpm + inv * GS_VPM_ROWS, l,
                         rd->gsc.geometry_shader_output_format, first_pv,
                         out);
            }
        }
    }
    g_free(q);
    g_free(vpm);
}

static void gs_out_init(GSOut *o)
{
    o->data = g_array_new(false, false, sizeof(uint32_t));
    o->prims = g_array_new(false, false, sizeof(GSPrim));
    o->vsize = 0;
    o->nverts = 0;
}

static void gs_out_reset(GSOut *o)
{
    g_array_set_size(o->data, 0);
    g_array_set_size(o->prims, 0);
    o->vsize = 0;
    o->nverts = 0;
}

static void gs_out_free(GSOut *o)
{
    g_array_free(o->data, true);
    g_array_free(o->prims, true);
}

/* Render: shade, run both geometry shader variants and assemble */
static void prepare_draw_gs(V3DRender *r, RDraw *rd, const uint32_t *slot,
                            const uint32_t *uniq, uint32_t nuniq)
{
    const V3DDraw *d = rd->d;
    const V3DDrawState *st = &d->st;
    bool first_pv = st->cfg & (1u << 29);
    unsigned nin = gs_in_verts(d->mode);
    GArray *pv = g_array_new(false, false, sizeof(uint32_t));
    uint32_t *vs_out = g_new0(uint32_t, (size_t)MAX(nuniq, 1) * GS_IN_ROWS);
    uint32_t *cs_out = g_new0(uint32_t, (size_t)MAX(nuniq, 1) * GS_IN_ROWS);
    int zmode = (st->cfg >> 30) & 3;
    GSOut ro, bo;

    if (!nin) {
        qemu_log_mask(LOG_UNIMP, "v3d: GS with primitive mode %u\n",
                      d->mode);
        goto out;
    }
    gs_inputs(slot, d->count, d->mode, first_pv, pv);
    gs_out_init(&ro);
    gs_out_init(&bo);
    for (uint32_t inst = 0; inst < d->instances; inst++) {
        uint32_t iid = d->first_instance_id + inst;

        shade_vertices(r, rd, false, uniq, nuniq, iid, GS_IN_ROWS, vs_out);
        shade_vertices(r, rd, true, uniq, nuniq, iid, GS_IN_ROWS, cs_out);
        gs_out_reset(&ro);
        gs_out_reset(&bo);
        gs_run(r, rd, false, vs_out, pv, nin, &ro);
        gs_run(r, rd, true, cs_out, pv, nin, &bo);

        const uint32_t *rv = (const uint32_t *)ro.data->data;
        Assembly as = {
            .r = r, .rd = rd, .vbase = rd->verts->len, .nverts = ro.nverts,
            .vs_out = rv, .vs_rows = ro.vsize, .iid = iid,
            .zmode = zmode == 3 ? 1 : zmode,
        };
        as.gx = st->vp_half_w ? GUARDBAND_PX * 64.0f / fabsf(st->vp_half_w)
                              : 1e6f;
        as.gy = st->vp_half_h ? GUARDBAND_PX * 64.0f / fabsf(st->vp_half_h)
                              : 1e6f;
        if (bo.nverts == ro.nverts && bo.vsize >= 4) {
            /* clip coordinates from the bin mode shader */
            as.cs_out = g_new(uint32_t, (size_t)MAX(ro.nverts, 1) * 4);
            for (uint32_t v = 0; v < bo.nverts; v++) {
                memcpy(&as.cs_out[v * 4],
                       &g_array_index(bo.data, uint32_t, v * bo.vsize),
                       sizeof(uint32_t) * 4);
            }
        } else if (bo.nverts != ro.nverts) {
            qemu_log_mask(LOG_GUEST_ERROR, "v3d: GS bin/render outputs "
                          "differ (%u/%u vertices)\n", bo.nverts, ro.nverts);
        }
        for (uint32_t v = 0; v < ro.nverts; v++) {
            const uint32_t *o = &rv[v * ro.vsize];
            uint32_t vary[V3D_MAX_VARYINGS] = { 0 };
            RVert vt;
            vt.x = (int32_t)o[0] / 64.0f + st->vp_x;
            vt.y = (int32_t)o[1] / 64.0f + st->vp_y;
            vt.z = v3d_uif(o[2]);
            vt.invw = v3d_uif(o[3]);
            vt.psize = rd->rec.point_size_in_shaded_vertex_data ?
                       v3d_uif(o[4]) : st->point_size;
            g_array_append_val(rd->verts, vt);
            for (unsigned i = 0; i < rd->nvary && i < V3D_MAX_VARYINGS; i++) {
                if (rd->vary_row + i < ro.vsize) {
                    vary[i] = o[rd->vary_row + i];
                }
            }
            g_array_append_vals(rd->vary, vary, rd->nvary);
        }
        v3d_dbg(r->s, V3D_DBG_CL, "gs draw: fmt %u, %u/%u verts (%u/%u "
                "words), %u prims\n", rd->gsc.geometry_shader_output_format,
                ro.nverts, bo.nverts, ro.vsize, bo.vsize, ro.prims->len);
        for (unsigned k = 0; k < ro.prims->len; k++) {
            GSPrim *p = &g_array_index(ro.prims, GSPrim, k);
            as.layer = p->layer;
            add_prim(&as, p->nv, p->v, p->prov);
        }
        g_free(as.cs_out);
    }
    gs_out_free(&ro);
    gs_out_free(&bo);
out:
    g_array_free(pv, true);
    g_free(vs_out);
    g_free(cs_out);
}

/* Bin mode geometry shader outputs of a whole draw */
static void gs_bin_outputs(BCM2712V3DState *s, V3DMem *mem, const V3DDraw *d,
                           void (*fn)(void *, GSOut *), void *opaque)
{
    RDraw rd = { .d = d };
    V3DRender r = { .s = s, .mem = mem };
    unsigned nin = gs_in_verts(d->mode);

    if (!nin || !d->count) {
        return;
    }
    rdraw_unpack(&rd);

    uint32_t *slot = g_new(uint32_t, d->count);
    uint32_t *uniq = g_new(uint32_t, d->count);
    uint32_t nuniq = gather_vertices(mem, d, slot, uniq);
    uint32_t *cs = g_new0(uint32_t, (size_t)MAX(nuniq, 1) * GS_IN_ROWS);
    GArray *pv = g_array_new(false, false, sizeof(uint32_t));
    GSOut bo;

    gs_inputs(slot, d->count, d->mode, d->st.cfg & (1u << 29), pv);
    gs_out_init(&bo);
    for (uint32_t inst = 0; inst < d->instances; inst++) {
        shade_vertices(&r, &rd, true, uniq, nuniq,
                       d->first_instance_id + inst, GS_IN_ROWS, cs);
        gs_out_reset(&bo);
        gs_run(&r, &rd, true, cs, pv, nin, &bo);
        fn(opaque, &bo);
    }
    gs_out_free(&bo);
    g_array_free(pv, true);
    g_free(cs);
    g_free(uniq);
    g_free(slot);
}

static void gs_count_fn(void *opaque, GSOut *o)
{
    *(uint32_t *)opaque += o->prims->len;
}

static uint32_t gs_count_prims(BCM2712V3DState *s, V3DMem *mem,
                               const V3DDraw *d)
{
    uint32_t n = 0;

    gs_bin_outputs(s, mem, d, gs_count_fn, &n);
    return n;
}

static void gs_tf_fn(void *opaque, GSOut *o)
{
    TFCtx *c = opaque;
    unsigned need = 0;

    for (unsigned i = 0; i < c->tf->nspecs; i++) {
        need = MAX(need, c->tf->spec[i].first + c->tf->spec[i].count);
    }
    if (need > o->vsize) {
        return;
    }
    c->out = (const uint32_t *)o->data->data;
    c->rows = o->vsize;
    for (unsigned k = 0; k < o->prims->len; k++) {
        GSPrim *p = &g_array_index(o->prims, GSPrim, k);
        tf_prim(c, p->nv, p->v);
    }
}

static void gs_tf_draw(BCM2712V3DState *s, V3DMem *mem, const V3DDraw *d,
                       V3DTFState *tf)
{
    TFCtx c = { .mem = mem, .tf = tf };

    gs_bin_outputs(s, mem, d, gs_tf_fn, &c);
}
