/*
 * aptX and aptX HD decoder
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_CHAR_BT_APTX_H
#define HW_CHAR_BT_APTX_H

typedef struct AptxSubband {
    int32_t q;                      /* quantized sample of this block */
    int32_t dither;
    /* inverse quantizer */
    int32_t factor;
    int32_t factor_select;
    int32_t difference;             /* reconstructed difference */
    /* adaptive predictor */
    int32_t prev_sign[2];
    int32_t s_weight[2];
    int32_t d_weight[24];
    int pos;
    int32_t differences[48];        /* two copies of the last @order */
    int32_t prev_sample;            /* previous reconstructed sample */
    int32_t pred_difference;
    int32_t pred_sample;
} AptxSubband;

typedef struct AptxQmfSignal {
    int pos;
    int32_t buf[32];                /* 16 taps, stored twice */
} AptxQmfSignal;

typedef struct AptxChannel {
    int32_t codeword_history;
    int32_t dither_parity;
    AptxSubband sb[4];
    AptxQmfSignal outer[2];
    AptxQmfSignal inner[2][2];
} AptxChannel;

typedef struct AptxDecoder {
    bool hd;
    int sync_idx;
    uint64_t sync_errors;           /* parity checks that failed */
    AptxChannel ch[2];
} AptxDecoder;

void aptx_decoder_init(AptxDecoder *d, bool hd);

/* Bytes of one stereo block: 4 samples of each channel */
static inline int aptx_block_size(const AptxDecoder *d)
{
    return d->hd ? 6 : 4;
}

/*
 * Decode the stereo block at @in into 4 interleaved stereo S16 sample
 * pairs (@pcm[8]).  Returns false if the block's parity is wrong (the
 * stream is not aligned to blocks, or corrupted); it is decoded anyway.
 */
bool aptx_decode_block(AptxDecoder *d, const uint8_t *in, int16_t *pcm);
/* The same, with the decoder's 24 bit samples */
bool aptx_decode_block24(AptxDecoder *d, const uint8_t *in, int32_t *pcm);

#endif
