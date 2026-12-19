/*
 * SBC (A2DP low complexity subband codec) decoder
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

#endif
