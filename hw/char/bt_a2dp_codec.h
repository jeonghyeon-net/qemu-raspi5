/*
 * A2DP media codecs of the virtual Bluetooth speaker
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_CHAR_BT_A2DP_CODEC_H
#define HW_CHAR_BT_A2DP_CODEC_H

/* The codecs, by the names PipeWire gives them */
typedef enum A2dpCodecId {
    A2DP_CODEC_SBC,             /* "sbc" (also PipeWire's "sbc_xq") */
    A2DP_CODEC_APTX,            /* "aptx" */
    A2DP_CODEC_APTX_HD,         /* "aptx_hd" */
    A2DP_CODEC_APTX_LL,         /* "aptx_ll", "aptx_ll_duplex" */
    A2DP_CODEC_FASTSTREAM,      /* "faststream", "faststream_duplex" */
    A2DP_CODEC_LDAC,            /* "ldac" */
    A2DP_CODEC_OPUS_05,         /* "opus_05", "opus_05_duplex" */
    A2DP_CODEC_OPUS_G,          /* "opus_g" */
    A2DP_NUM_CODECS
} A2dpCodecId;

/* Largest Media Codec capability (LOSC) we use */
#define A2DP_CODEC_ELEM_MAX     32

const char *a2dp_codec_name(A2dpCodecId id);
int a2dp_codec_by_name(const char *name);
/* Built in (Opus needs libopus) */
bool a2dp_codec_supported(A2dpCodecId id);
/* Decoded to audio (everything supported but LDAC) */
bool a2dp_codec_decoded(A2dpCodecId id);

/*
 * The Media Codec service capability (media type, codec type and codec
 * specific information elements) the sink advertises; returns its length
 */
size_t a2dp_codec_caps(A2dpCodecId id, uint8_t *elem);

/* @elem is a configuration of codec @id the sink accepts */
bool a2dp_codec_config_ok(A2dpCodecId id, const uint8_t *elem, size_t len);

/* A configured stream: depacketizer, decoder and statistics */
typedef struct A2dpStream A2dpStream;

/* Decoded audio: @frames interleaved stereo S16 sample pairs */
typedef void A2dpPcmFn(void *opaque, const int16_t *pcm, int frames);

A2dpStream *a2dp_stream_new(A2dpCodecId id, const uint8_t *elem,
                            size_t len);
void a2dp_stream_free(A2dpStream *s);
A2dpCodecId a2dp_stream_codec(A2dpStream *s);
/* Sampling rate of the decoded audio */
int a2dp_stream_rate(A2dpStream *s);
void a2dp_stream_reset(A2dpStream *s);

/*
 * One media packet (an L2CAP SDU of the media transport channel).  Its
 * codec frames, without RTP and payload headers, are appended to @raw
 * if not NULL.
 */
void a2dp_stream_recv(A2dpStream *s, const uint8_t *d, size_t len,
                      A2dpPcmFn *pcm_fn, void *opaque, GByteArray *raw);

/* e.g. "aptX HD 48000 Hz stereo, 576 kbit/s, 1234 packets" */
char *a2dp_stream_info(A2dpStream *s);

/*
 * Return direction (FastStream voice, aptX LL mSBC, Opus 05 duplex): the
 * rate of the mono audio the sink sends back, 0 if none, and the number
 * of samples each packet carries.
 */
int a2dp_stream_return_rate(A2dpStream *s);
int a2dp_stream_return_samples(A2dpStream *s);
/* Encode a return packet from @pcm (mono S16); returns its length */
size_t a2dp_stream_return_packet(A2dpStream *s, const int16_t *pcm,
                                 uint8_t *out, size_t max);

#endif
