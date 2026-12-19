/*
 * SBC (A2DP low complexity subband codec) decoder and encoder
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_CHAR_BT_SBC_H
#define HW_CHAR_BT_SBC_H

#define SBC_MAX_SAMPLES     (16 * 8)        /* per channel and frame */

typedef struct SbcDecoder {
    float v[2][160];                        /* synthesis filter state */
} SbcDecoder;

typedef struct SbcFrameInfo {
    int rate;
    int channels;
    int samples;                            /* per channel */
} SbcFrameInfo;

void sbc_decoder_reset(SbcDecoder *d);

/*
 * Decode the frame at @buf into @pcm (interleaved, up to
 * 2 * SBC_MAX_SAMPLES values).  Returns the frame length or -1 if @buf
 * does not hold a valid, complete frame.
 */
int sbc_decode_frame(SbcDecoder *d, const uint8_t *buf, size_t len,
                     int16_t *pcm, SbcFrameInfo *info);

/* Encoder */
enum { SBC_MODE_MONO, SBC_MODE_DUAL, SBC_MODE_STEREO, SBC_MODE_JOINT };

typedef struct SbcParams {
    int rate;                       /* 0: 16, 1: 32, 2: 44.1, 3: 48 kHz */
    int blocks;                             /* 4, 8, 12, 16 */
    int mode;                               /* SBC_MODE_* */
    bool snr;                               /* SNR, else loudness allocation */
    int subbands;                           /* 4 or 8 */
    int bitpool;
    bool msbc;                              /* mSBC: the fields above fixed */
} SbcParams;

/* mSBC: 16 kHz mono, 15 blocks, 8 subbands, loudness, bitpool 26 */
#define SBC_PARAMS_MSBC \
    ((SbcParams){ 0, 15, SBC_MODE_MONO, false, 8, 26, true })

typedef struct SbcEncoder {
    float x[2][80];                         /* analysis filter state */
} SbcEncoder;

void sbc_encoder_reset(SbcEncoder *e);
int sbc_frame_length(const SbcParams *p);

/*
 * Encode subbands * blocks samples per channel (interleaved) from @pcm
 * into @out; returns the frame length.  Joint stereo frames join no
 * subbands.
 */
int sbc_encode_frame(SbcEncoder *e, const SbcParams *p, const int16_t *pcm,
                     uint8_t *out);

#endif
