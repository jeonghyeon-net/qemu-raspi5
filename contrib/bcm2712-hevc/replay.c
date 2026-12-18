/*
 * Host replay tool for the BCM2712 HEVC decoder model.
 *
 * Run QEMU with "-global bcm2712-hevc.dump=FILE" to record every picture
 * the guest decodes (picture parameters, slice parameters and slice data,
 * see dump_job() in hw/misc/bcm2712_hevc.c), then decode them again on the
 * host, outside QEMU:
 *
 *   cc -O2 -DHEVCD_STANDALONE -Ihw/misc -o hevc-replay \
 *      contrib/bcm2712-hevc/replay.c hw/misc/bcm2712_hevc_dec.c
 *   ./hevc-replay FILE out.yuv [max-pictures] > pocs.txt
 *
 * Pictures are written in decode order (8-bit or 16-bit planar 4:2:0);
 * stdout lists "index POC".  Reference pictures are matched by their
 * output buffer address, collocated motion by its buffer address.
 * Environment: HEVCD_TRACE=file (syntax/bin trace), HEVCD_NOLF=1 (skip
 * in-loop filters), FUZZ_SEED=n (corrupt the input; for sanitizer runs).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "bcm2712_hevc_dec.h"

#define DUMP_MAGIC  0x31435648  /* "HVC1" */
#define MAX_PICS    64
#define P2_WORDS    (0x50 / 4)
#define P2(r)       p2[((r) - 0x8000) / 4]

typedef struct Pic {
    uint32_t ybase;
    HevcdFrame *f;
} Pic;

typedef struct MvBuf {
    uint32_t base;
    uint8_t *buf;
} MvBuf;

static Pic pics[MAX_PICS];
static int npics;
static MvBuf mvbufs[MAX_PICS];
static int nmv;

static HevcdFrame *frame_new(int w, int h)
{
    HevcdFrame *f = calloc(1, sizeof(*f));

    f->plane[0] = calloc((size_t)w * h, 2);
    f->plane[1] = calloc((size_t)w * h / 4 + 1, 2);
    f->plane[2] = calloc((size_t)w * h / 4 + 1, 2);
    f->stride[0] = w;
    f->stride[1] = f->stride[2] = w / 2;
    return f;
}

static Pic *find_pic(uint32_t ybase)
{
    for (int i = 0; i < npics; i++) {
        if (pics[i].ybase == ybase) {
            return &pics[i];
        }
    }
    return NULL;
}

static uint8_t *find_mv(uint32_t base, size_t size, int create)
{
    for (int i = 0; i < nmv; i++) {
        if (mvbufs[i].base == base) {
            return mvbufs[i].buf;
        }
    }
    if (!create || nmv == MAX_PICS) {
        return NULL;
    }
    mvbufs[nmv].base = base;
    mvbufs[nmv].buf = calloc(size, 1);
    return mvbufs[nmv++].buf;
}

static int rnd(int n)
{
    return rand() % n;
}

/* Corrupt slice data and parameters the way a guest could */
static void fuzz(HevcdPicParams *pp, HevcdSliceParams *sl, int nsl)
{
    int r = rnd(8);

    for (int i = 0; i < nsl; i++) {
        uint8_t *d = (uint8_t *)sl[i].data;
        int nm = 1 + rnd(20);

        for (int k = 0; k < nm && sl[i].size; k++) {
            d[rnd(sl[i].size)] ^= 1 << rnd(8);
        }
        switch (r) {
        case 1:
            sl[i].max_merge_cand = rnd(16);
            break;
        case 2:
            sl[i].nb_refs[0] = rnd(16);
            sl[i].nb_refs[1] = rnd(16);
            break;
        case 3:
            sl[i].slice_type = rnd(4);
            break;
        case 4:
            for (int k = 0; k < HEVCD_NUM_CTX; k++) {
                sl[i].init[k] = rnd(256);
            }
            break;
        case 5:
            sl[i].slice_qp_y = rnd(128) - 64;
            sl[i].cb_qp_offset = rnd(256) - 128;
            sl[i].cr_qp_offset = rnd(256) - 128;
            sl[i].beta_offset_div2 = rnd(16) - 8;
            sl[i].tc_offset_div2 = rnd(16) - 8;
            break;
        case 6:
            sl[i].ctb_addr_rs = rnd(200);
            sl[i].slice_addr_rs = rnd(200);
            sl[i].dependent = rnd(2);
            break;
        case 7:
            for (int l = 0; l < 2; l++) {
                for (int k = 0; k < HEVCD_MAX_REFS; k++) {
                    HevcdRef *rr = &sl[i].refs[l][k];

                    rr->dpb = rnd(16);
                    rr->weighted = rnd(2);
                    rr->lt = rnd(2);
                    rr->poc = rand();
                    rr->luma_log2_wd = rnd(8);
                    rr->chroma_log2_wd = rnd(8);
                    rr->luma_w = rnd(512) - 256;
                    rr->luma_o = rnd(256) - 128;
                    rr->chroma_w[0] = rnd(512) - 256;
                    rr->chroma_o[1] = rnd(256) - 128;
                }
            }
            break;
        }
    }
    if (r != 0) {
        return;
    }
    switch (rnd(10)) {
    case 0:
        pp->log2_min_cb = rnd(16);
        break;
    case 1:
        pp->log2_min_tb = rnd(16);
        pp->log2_max_tb = rnd(16);
        break;
    case 2:
        pp->max_th_depth_inter = rnd(16);
        pp->max_th_depth_intra = rnd(16);
        break;
    case 3:
        pp->pcm = 1;
        pp->pcm_bd_y = rnd(16);
        pp->pcm_bd_c = rnd(16);
        pp->log2_min_pcm = rnd(16);
        pp->log2_max_pcm = rnd(16);
        break;
    case 4:
        pp->cu_qp_delta = 1;
        pp->log2_min_cu_qp_delta = rnd(16);
        break;
    case 5:
        pp->amp ^= 1;
        pp->transquant_bypass ^= 1;
        pp->transform_skip ^= 1;
        pp->sign_hiding ^= 1;
        pp->constrained_intra ^= 1;
        pp->scaling_list ^= 1;
        break;
    case 6:
        pp->log2_par_mrg_level = rnd(8);
        break;
    case 7:
        pp->wpp ^= 1;
        break;
    case 8:
        pp->temporal_mvp ^= 1;
        break;
    default:
        pp->pps_cb_qp_offset = rnd(32) - 16;
        break;
    }
}

static void write_frame(FILE *out, const HevcdFrame *f, int w, int h, int bd)
{
    for (int p = 0; p < 3; p++) {
        int pw = p ? w / 2 : w, ph = p ? h / 2 : h;

        for (int y = 0; y < ph; y++) {
            for (int x = 0; x < pw; x++) {
                uint16_t v = f->plane[p][y * f->stride[p] + x];

                if (bd > 8) {
                    fwrite(&v, 2, 1, out);
                } else {
                    fputc(v, out);
                }
            }
        }
    }
}

int main(int argc, char **argv)
{
    static uint8_t scaling[HEVCD_SCALING_SIZE];
    HevcdCtx *c = hevcd_new();
    int maxpics = argc > 3 ? atoi(argv[3]) : 1 << 30;
    FILE *in, *out;

    if (argc < 3) {
        fprintf(stderr, "usage: %s DUMP OUT.yuv [max-pictures]\n", argv[0]);
        return 1;
    }
    in = fopen(argv[1], "rb");
    out = fopen(argv[2], "wb");
    if (!in || !out || !c) {
        perror("hevc-replay");
        return 1;
    }
    if (getenv("FUZZ_SEED")) {
        srand(atoi(getenv("FUZZ_SEED")));
    }

    for (int n = 0; n < maxpics; n++) {
        uint32_t hdr[4], p2[P2_WORDS], refy[HEVCD_MAX_DPB];
        const HevcdFrame *refs[HEVCD_MAX_DPB];
        HevcdSliceParams *sl;
        HevcdPicParams pp;
        HevcdFrame *f;
        uint8_t *col, *mv;
        size_t stride;
        Pic *op;
        int w, h, err;

        if (fread(hdr, sizeof(hdr), 1, in) != 1) {
            break;
        }
        if (hdr[0] != DUMP_MAGIC || hdr[2] != sizeof(HevcdPicParams) ||
            hdr[3] != sizeof(HevcdSliceParams)) {
            fprintf(stderr, "dump does not match this build\n");
            return 1;
        }
        if (fread(p2, sizeof(p2), 1, in) != 1 ||
            fread(refy, sizeof(refy), 1, in) != 1 ||
            fread(&pp, sizeof(pp), 1, in) != 1 ||
            fread(scaling, sizeof(scaling), 1, in) != 1) {
            break;
        }
        pp.scaling = scaling;
        sl = calloc(hdr[1] ? hdr[1] : 1, sizeof(*sl));
        for (uint32_t i = 0; i < hdr[1]; i++) {
            uint32_t sz;
            uint8_t *d;

            if (fread(&sl[i], sizeof(sl[i]), 1, in) != 1 ||
                fread(&sz, 4, 1, in) != 1) {
                return 1;
            }
            d = calloc(sz + 8, 1);
            if (sz && fread(d, sz, 1, in) != 1) {
                return 1;
            }
            sl[i].data = d;
            sl[i].size = sz;
        }
        if (getenv("FUZZ_SEED")) {
            fuzz(&pp, sl, hdr[1]);
        }

        w = pp.width;
        h = pp.height;
        stride = (w + 63) & ~63;
        op = find_pic(P2(0x8018));
        if (!op && npics < MAX_PICS) {
            op = &pics[npics++];
            op->ybase = P2(0x8018);
            op->f = frame_new(w, h);
        }
        for (int i = 0; i < HEVCD_MAX_DPB; i++) {
            Pic *r = find_pic(refy[i]);

            refs[i] = r ? r->f : NULL;
        }
        col = pp.temporal_mvp ? find_mv(P2(0x8038), 0, 0) : NULL;
        mv = P2(0x8030) ? find_mv(P2(0x8030), stride * ((h + 15) / 16), 1) :
                          NULL;
        f = frame_new(w, h);
        err = hevcd_decode(c, &pp, sl, hdr[1], refs, col, stride, f, mv,
                           stride);
        if (op) {
            memcpy(op->f->plane[0], f->plane[0], (size_t)w * h * 2);
            memcpy(op->f->plane[1], f->plane[1], (size_t)w * h / 2);
            memcpy(op->f->plane[2], f->plane[2], (size_t)w * h / 2);
        }
        fprintf(stderr, "picture %d poc %d segments %u errors %d %dx%d "
                "bit depth %d\n", n, pp.cur_poc, hdr[1], err, w, h,
                pp.bit_depth);
        write_frame(out, f, w, h, pp.bit_depth);
        printf("%d %d\n", n, pp.cur_poc);

        for (int p = 0; p < 3; p++) {
            free(f->plane[p]);
        }
        free(f);
        for (uint32_t i = 0; i < hdr[1]; i++) {
            free((void *)sl[i].data);
        }
        free(sl);
    }
    fclose(out);
    return 0;
}
