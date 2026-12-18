/*
 * HEVC (H.265 Main / Main 10) slice-data decoder used by the BCM2712 HEVC
 * decoder model ("raspberrypi,hevc-dec").
 *
 * The model hands this core exactly what the hardware is given by the
 * kernel driver: per-picture configuration registers, per-slice-segment
 * registers and slice "messages" (reference lists, weights, deblocking
 * parameters), the initial CABAC context states and the slice segment
 * data.  The core performs entropy decoding, reconstruction, deblocking
 * and SAO, reading reference pictures and collocated motion through the
 * caller.  It has no QEMU dependencies so it can be unit-tested on the
 * host (define HEVCD_STANDALONE).
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_BCM2712_HEVC_DEC_H
#define HW_MISC_BCM2712_HEVC_DEC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define HEVCD_NUM_CTX       154     /* hardware context array layout */
#define HEVCD_MAX_DPB       16
#define HEVCD_MAX_REFS      16
#define HEVCD_MAX_SIZE      8192    /* largest picture dimension */
#define HEVCD_SCALING_SIZE  4064
#define HEVCD_MAX_TILE_COLS 20
#define HEVCD_MAX_TILE_ROWS 22
/* Bytes of motion stored per 16x16 block for temporal MV prediction */
#define HEVCD_COLMV_BYTES   16

enum {
    HEVCD_SLICE_B = 0,
    HEVCD_SLICE_P = 1,
    HEVCD_SLICE_I = 2,
};

typedef struct HevcdRef {
    uint8_t dpb;            /* DPB entry (0..15) */
    bool lt;                /* long-term reference */
    bool weighted;          /* explicit weights below are valid */
    int16_t poc;            /* PicOrderCntVal, low 16 bits */
    uint8_t luma_log2_wd;   /* luma_log2_weight_denom */
    uint8_t chroma_log2_wd; /* ChromaLog2WeightDenom */
    int16_t luma_w, luma_o;
    int16_t chroma_w[2], chroma_o[2];
} HevcdRef;

typedef struct HevcdPicParams {
    int width, height;
    int bit_depth, bit_depth_c;
    int chroma_format_idc;
    int log2_min_cb, log2_ctb, log2_min_tb, log2_max_tb;
    int max_th_depth_inter, max_th_depth_intra;
    bool amp, pcm, scaling_list, strong_intra_smoothing;
    bool pcm_loop_filter_disabled;
    int pcm_bd_y, pcm_bd_c, log2_min_pcm, log2_max_pcm;
    int log2_min_cu_qp_delta;
    bool cu_qp_delta, transquant_bypass, transform_skip, sign_hiding;
    bool constrained_intra;
    int pps_cb_qp_offset, pps_cr_qp_offset;   /* deblocking only */
    int log2_par_mrg_level;
    bool temporal_mvp;
    bool wpp;
    int num_tile_cols, num_tile_rows;
    uint16_t col_bd[HEVCD_MAX_TILE_COLS + 1];  /* in CTBs */
    uint16_t row_bd[HEVCD_MAX_TILE_ROWS + 1];
    const uint8_t *scaling;                     /* HEVCD_SCALING_SIZE */
    int16_t cur_poc;
} HevcdPicParams;

typedef struct HevcdSliceParams {
    const uint8_t *data;    /* slice segment data, emulation prevention */
    size_t size;            /* already removed */
    int ctb_addr_rs;        /* slice_segment_address */
    int slice_addr_rs;      /* address of the containing independent slice */
    bool dependent;
    bool has_init;          /* init[] valid (else inherited) */
    uint8_t init[HEVCD_NUM_CTX];
    bool has_qp;
    int slice_qp_y;         /* SliceQpY */
    int slice_type;
    bool sao_luma, sao_chroma, mvd_l1_zero;
    int max_merge_cand;
    int nb_refs[2];
    bool collocated_from_l0, no_backward_pred;
    HevcdRef refs[2][HEVCD_MAX_REFS];
    int cb_qp_offset, cr_qp_offset;     /* pps + slice */
    int beta_offset_div2, tc_offset_div2;
    bool dbf_disabled, lf_across_slices, lf_across_tiles;
} HevcdSliceParams;

/* A picture: 16-bit samples, 4:2:0, planes [Y, Cb, Cr] */
typedef struct HevcdFrame {
    uint16_t *plane[3];
    int stride[3];          /* in samples */
} HevcdFrame;

typedef struct HevcdCtx HevcdCtx;

HevcdCtx *hevcd_new(void);
void hevcd_free(HevcdCtx *c);

/*
 * Decode one picture.  refs[i] is DPB entry i (may be NULL), col is the
 * collocated picture's motion (HEVCD_COLMV_BYTES per 16x16 block, rows
 * col_stride bytes apart; NULL if none), mv_out receives this picture's
 * motion in the same format (NULL: don't store).  Returns the number of
 * slice segments that hit a bitstream error.
 */
int hevcd_decode(HevcdCtx *c, const HevcdPicParams *pp,
                 const HevcdSliceParams *sl, int nslices,
                 const HevcdFrame *const refs[HEVCD_MAX_DPB],
                 const uint8_t *col, size_t col_stride,
                 HevcdFrame *out, uint8_t *mv_out, size_t mv_stride);

#endif
