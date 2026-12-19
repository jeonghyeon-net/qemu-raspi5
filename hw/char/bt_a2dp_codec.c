/*
 * A2DP media codecs of the virtual Bluetooth speaker
 *
 * The codecs a current pair of headphones offers and PipeWire's BlueZ
 * plugins negotiate, each one stream end point of the speaker:
 *
 *   SBC          RTP, payload header, SBC frames (bt_sbc.c)
 *   aptX         raw 4 byte stereo blocks, no RTP (bt_aptx.c)
 *   aptX HD      RTP, raw 6 byte stereo blocks
 *   aptX LL      as aptX; the duplex variant returns mSBC frames
 *   FastStream   raw SBC frames padded to an even length, no RTP; the
 *                duplex variant returns 16 kHz SBC voice frames
 *   LDAC         RTP, payload header, LDAC frames: there is no free LDAC
 *                decoder this file could use (see below), so the frames
 *                are only parsed (rate, channels, frame length and hence
 *                the quality mode) and can be written out raw
 *   Opus 05      PipeWire's vendor codec: RTP, payload header with
 *                fragmentation, Opus multistream packets (libopus); the
 *                duplex variant returns mono Opus
 *   Opus G       Google's: RTP, payload header, one Opus packet
 *
 * LDAC: Sony publishes only an encoder (libldac, Apache-2.0).  The known
 * free decoders are reverse engineered and take their tables from it, and
 * Apache-2.0 code cannot be combined with GPLv2 QEMU.
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/host-utils.h"
#include "bt_a2dp_codec.h"
#include "bt_sbc.h"
#include "bt_aptx.h"
#ifdef CONFIG_OPUS
#include <opus.h>
#include <opus_multistream.h>
#endif

#define MEDIA_AUDIO             0x00
#define CODEC_SBC               0x00
#define CODEC_VENDOR            0xff

#define RTP_HEADER              12

/* Opus: at most 120 ms of 48 kHz audio per packet */
#define OPUS_MAX_SAMPLES        5760

typedef struct A2dpCodecDesc {
    const char *name;
    const char *desc;
    uint8_t type;
    uint32_t vendor;
    uint16_t vcodec;
    uint8_t len;                /* of the codec specific information */
    uint8_t caps[A2DP_CODEC_ELEM_MAX];
} A2dpCodecDesc;

/*
 * Capabilities as a pair of current headphones would have them.  aptX
 * and aptX HD byte: sampling rates (high nibble: 0x2 44.1, 0x1 48 kHz),
 * channel modes (low nibble: 0x2 stereo).
 */
static const A2dpCodecDesc codecs[A2DP_NUM_CODECS] = {
    [A2DP_CODEC_SBC] = {
        "sbc", "SBC", CODEC_SBC, 0, 0, 4,
        { 0xff, 0xff, 2, 53 },          /* everything, bitpool 2..53 */
    },
    [A2DP_CODEC_APTX] = {
        "aptx", "aptX", CODEC_VENDOR, 0x4f, 0x0001, 1, { 0x32 },
    },
    [A2DP_CODEC_APTX_HD] = {
        "aptx_hd", "aptX HD", CODEC_VENDOR, 0xd7, 0x0024, 5,
        { 0x32, 0, 0, 0, 0 },
    },
    [A2DP_CODEC_APTX_LL] = {
        /* + bidirectional link, no new capabilities */
        "aptx_ll", "aptX LL", CODEC_VENDOR, 0x0a, 0x0002, 2, { 0x32, 0x01 },
    },
    [A2DP_CODEC_FASTSTREAM] = {
        /* sink and source; sink 44.1 and 48 kHz, source 16 kHz */
        "faststream", "FastStream", CODEC_VENDOR, 0x0a, 0x0001, 2,
        { 0x03, 0x23 },
    },
    [A2DP_CODEC_LDAC] = {
        /* 44.1, 48, 88.2, 96 kHz; mono, dual channel, stereo */
        "ldac", "LDAC", CODEC_VENDOR, 0x12d, 0x00aa, 2, { 0x3c, 0x07 },
    },
    [A2DP_CODEC_OPUS_05] = {
        /*
         * main: 2 channels, Front Left + Right, all frame durations, any
         * bitrate; return: 1 channel, 10..40 ms frames
         */
        "opus_05", "Opus 05", CODEC_VENDOR, 0x5f1, 0x1005, 18,
        { 2, 0, 0x03, 0, 0, 0, 0x1f, 0, 0,
          1, 0, 0, 0, 0, 0, 0x1c, 0, 0 },
    },
    [A2DP_CODEC_OPUS_G] = {
        /* 48 kHz, 10 and 20 ms, mono or stereo */
        "opus_g", "Opus G", CODEC_VENDOR, 0xe0, 0x0001, 1, { 0x9b },
    },
};

const char *a2dp_codec_name(A2dpCodecId id)
{
    return codecs[id].name;
}

int a2dp_codec_by_name(const char *name)
{
    int i;

    for (i = 0; i < A2DP_NUM_CODECS; i++) {
        if (!strcmp(name, codecs[i].name)) {
            return i;
        }
    }
    return -1;
}

bool a2dp_codec_supported(A2dpCodecId id)
{
#ifndef CONFIG_OPUS
    if (id == A2DP_CODEC_OPUS_05 || id == A2DP_CODEC_OPUS_G) {
        return false;
    }
#endif
    return true;
}

bool a2dp_codec_decoded(A2dpCodecId id)
{
    return a2dp_codec_supported(id) && id != A2DP_CODEC_LDAC;
}

static size_t codec_header(A2dpCodecId id, uint8_t *e)
{
    const A2dpCodecDesc *c = &codecs[id];

    e[0] = MEDIA_AUDIO << 4;
    e[1] = c->type;
    if (c->type != CODEC_VENDOR) {
        return 2;
    }
    stl_le_p(&e[2], c->vendor);
    stw_le_p(&e[6], c->vcodec);
    return 8;
}

size_t a2dp_codec_caps(A2dpCodecId id, uint8_t *elem)
{
    size_t n = codec_header(id, elem);

    memcpy(elem + n, codecs[id].caps, codecs[id].len);
    return n + codecs[id].len;
}

static bool one_bit(uint8_t v, uint8_t allowed)
{
    return ctpop8(v) == 1 && (v & allowed);
}

/* Exactly one bit of each field, bitpool within our range */
static bool sbc_config_ok(const uint8_t *c)
{
    return one_bit(c[0] & 0xf0, 0xf0) && one_bit(c[0] & 0x0f, 0x0f) &&
           one_bit(c[1] & 0xf0, 0xf0) && one_bit(c[1] & 0x0c, 0x0c) &&
           one_bit(c[1] & 0x03, 0x03) && c[2] >= 2 && c[2] <= c[3] &&
           c[3] <= 250;
}

bool a2dp_codec_config_ok(A2dpCodecId id, const uint8_t *elem, size_t len)
{
    const A2dpCodecDesc *c = &codecs[id];
    uint8_t hdr[8];
    size_t hl = codec_header(id, hdr);
    const uint8_t *v = elem + hl;

    if (len < hl + c->len || memcmp(elem, hdr, 2) != 0) {
        return false;
    }
    if (c->type == CODEC_VENDOR && memcmp(elem, hdr, hl) != 0 &&
        !(id == A2DP_CODEC_APTX_LL && ldl_le_p(&elem[2]) == 0xd7 &&
          lduw_le_p(&elem[6]) == c->vcodec)) {
        return false;                   /* aptX LL has two vendor IDs */
    }
    if (len != hl + c->len) {
        return false;
    }
    switch (id) {
    case A2DP_CODEC_SBC:
        return sbc_config_ok(v);
    case A2DP_CODEC_APTX:
    case A2DP_CODEC_APTX_HD:
    case A2DP_CODEC_APTX_LL:
        return one_bit(v[0] & 0xf0, c->caps[0] & 0xf0) &&
               (v[0] & 0x0f) == 0x02;
    case A2DP_CODEC_FASTSTREAM:
        return (v[0] & 1) && !(v[0] & ~3) &&
               one_bit(v[1] & 0x0f, c->caps[1] & 0x0f) &&
               (!(v[0] & 2) || (v[1] & 0xf0) == 0x20);
    case A2DP_CODEC_LDAC:
        return one_bit(v[0], c->caps[0]) && one_bit(v[1], c->caps[1]);
    case A2DP_CODEC_OPUS_05:
        /* main 1 or 2 channels, return none or mono */
        return v[0] >= 1 && v[0] <= 2 && v[1] <= v[0] / 2 &&
               one_bit(v[6], c->caps[6]) && v[9] <= 1 && v[10] == 0 &&
               (!v[9] || one_bit(v[15], c->caps[15]));
    case A2DP_CODEC_OPUS_G:
        return (v[0] & 0x80) && one_bit(v[0] & 0x18, 0x18) &&
               one_bit(v[0] & 0x07, 0x07);
    default:
        return false;
    }
}

/* ------------------------------------------------------------------ */
/* Streams                                                            */

struct A2dpStream {
    A2dpCodecId id;
    uint8_t cfg[A2DP_CODEC_ELEM_MAX];   /* codec specific information */
    int rate;
    int channels;                       /* of the stream as configured */

    SbcDecoder sbc;
    AptxDecoder aptx;
#ifdef CONFIG_OPUS
    OpusMSDecoder *opus_ms;
    OpusDecoder *opus;
    OpusEncoder *opus_enc;              /* Opus 05 return direction */
#endif
    GByteArray *frag;                   /* Opus 05: fragmented packet */
    int frag_left;

    /* return direction */
    int ret_rate;
    int ret_samples;
    SbcEncoder ret_sbc;
    uint16_t ret_seq;
    uint32_t ret_ts;

    /* statistics */
    uint64_t packets;
    uint64_t bad_packets;
    uint64_t bytes;                     /* codec payload */
    uint64_t frames;                    /* codec frames */
    uint64_t samples;                   /* per channel */
    int sbc_bitpool;                    /* of the last SBC frame */
    int ldac_frame_len;                 /* of the last LDAC frame */
    int ldac_frame_samples;
    int ldac_channels;
    uint64_t returned;                  /* return packets */
};

static int bit_rate(uint8_t v, const int *rates, int n)
{
    int i;

    for (i = 0; i < n; i++) {
        if (v & (1 << i)) {
            return rates[i];
        }
    }
    return 0;
}

A2dpStream *a2dp_stream_new(A2dpCodecId id, const uint8_t *elem, size_t len)
{
    static const int sbc_rates[4] = { 48000, 44100, 32000, 16000 };
    static const int aptx_rates[4] = { 48000, 44100, 32000, 16000 };
    static const int ldac_rates[6] = {
        192000, 176400, 96000, 88200, 48000, 44100
    };
    A2dpStream *s = g_new0(A2dpStream, 1);
    uint8_t hdr[8];
    const uint8_t *v = elem + codec_header(id, hdr);

    s->id = id;
    memcpy(s->cfg, v, MIN(len - (v - elem), sizeof(s->cfg)));
    v = s->cfg;
    s->channels = 2;
    switch (id) {
    case A2DP_CODEC_SBC:
        s->rate = bit_rate(v[0] >> 4, sbc_rates, 4);
        s->channels = v[0] & 0x08 ? 1 : 2;
        break;
    case A2DP_CODEC_APTX:
    case A2DP_CODEC_APTX_HD:
    case A2DP_CODEC_APTX_LL:
        s->rate = bit_rate(v[0] >> 4, aptx_rates, 4);
        if (id == A2DP_CODEC_APTX_LL && (v[1] & 1)) {
            s->ret_rate = 16000;        /* mSBC */
            s->ret_samples = 120;
        }
        break;
    case A2DP_CODEC_FASTSTREAM:
        s->rate = v[1] & 0x01 ? 48000 : 44100;
        if (v[0] & 2) {
            s->ret_rate = 16000;        /* SBC voice */
            s->ret_samples = 128;
        }
        break;
    case A2DP_CODEC_LDAC:
        s->rate = bit_rate(v[0], ldac_rates, 6);
        s->channels = v[1] & 0x04 ? 1 : 2;
        break;
    case A2DP_CODEC_OPUS_05:
        s->rate = 48000;
        s->channels = v[0];
        if (v[9]) {
            static const int dms[5] = { 25, 50, 100, 200, 400 };

            s->ret_rate = 48000;
            s->ret_samples = bit_rate(v[15], dms, 5) * 48 / 10;
        }
        break;
    case A2DP_CODEC_OPUS_G:
        s->rate = 48000;
        s->channels = (v[0] & 0x07) == 0x02 ? 2 : 1;
        break;
    default:
        break;
    }
    s->frag = g_byte_array_new();
    a2dp_stream_reset(s);
    return s;
}

static void stream_close_decoders(A2dpStream *s)
{
#ifdef CONFIG_OPUS
    if (s->opus_ms) {
        opus_multistream_decoder_destroy(s->opus_ms);
        s->opus_ms = NULL;
    }
    if (s->opus) {
        opus_decoder_destroy(s->opus);
        s->opus = NULL;
    }
    if (s->opus_enc) {
        opus_encoder_destroy(s->opus_enc);
        s->opus_enc = NULL;
    }
#endif
}

void a2dp_stream_reset(A2dpStream *s)
{
    sbc_decoder_reset(&s->sbc);
    sbc_encoder_reset(&s->ret_sbc);
    aptx_decoder_init(&s->aptx, s->id == A2DP_CODEC_APTX_HD);
    g_byte_array_set_size(s->frag, 0);
    s->frag_left = 0;
    stream_close_decoders(s);
#ifdef CONFIG_OPUS
    {
        int err;

        if (s->id == A2DP_CODEC_OPUS_05) {
            static const unsigned char map[2] = { 0, 1 };
            int coupled = s->cfg[1];

            s->opus_ms = opus_multistream_decoder_create(48000, s->channels,
                                                         s->channels - coupled,
                                                         coupled, map, &err);
            if (s->ret_rate) {
                s->opus_enc = opus_encoder_create(48000, 1,
                                                  OPUS_APPLICATION_AUDIO,
                                                  &err);
                if (s->opus_enc) {
                    opus_encoder_ctl(s->opus_enc, OPUS_SET_BITRATE(32000));
                }
            }
        } else if (s->id == A2DP_CODEC_OPUS_G) {
            s->opus = opus_decoder_create(48000, s->channels, &err);
        }
    }
#endif
}

void a2dp_stream_free(A2dpStream *s)
{
    if (s) {
        stream_close_decoders(s);
        g_byte_array_free(s->frag, true);
        g_free(s);
    }
}

A2dpCodecId a2dp_stream_codec(A2dpStream *s)
{
    return s->id;
}

int a2dp_stream_rate(A2dpStream *s)
{
    return s->rate;
}

int a2dp_stream_return_rate(A2dpStream *s)
{
    return s->ret_rate;
}

int a2dp_stream_return_samples(A2dpStream *s)
{
    return s->ret_samples;
}

/* The header of an RTP packet; -1 if it is not one */
static int rtp_header_len(const uint8_t *d, size_t len)
{
    size_t hl;

    if (len < RTP_HEADER || (d[0] >> 6) != 2) {
        return -1;
    }
    hl = RTP_HEADER + 4 * (d[0] & 0x0f);
    return hl <= len ? hl : -1;
}

static void stream_pcm(A2dpStream *s, const int16_t *pcm, int n, int nch,
                       A2dpPcmFn *fn, void *opaque)
{
    int16_t st[2 * OPUS_MAX_SAMPLES];
    int i;

    s->samples += n;
    if (nch == 2) {
        fn(opaque, pcm, n);
        return;
    }
    for (i = 0; i < n; i++) {
        st[2 * i] = st[2 * i + 1] = pcm[i * nch];
    }
    fn(opaque, st, n);
}

/* SBC frames: A2DP SBC (@pad: FastStream, which pads frames to even) */
static bool stream_sbc(A2dpStream *s, const uint8_t *d, size_t len,
                       int nframes, bool pad, A2dpPcmFn *fn, void *opaque)
{
    int16_t pcm[2 * SBC_MAX_SAMPLES];
    SbcFrameInfo fi;
    int n;

    while (len && nframes) {
        if (pad && d[0] != 0x9c) {
            d++;
            len--;
            continue;
        }
        n = sbc_decode_frame(&s->sbc, d, len, pcm, &fi);
        if (n < 0) {
            return false;
        }
        s->frames++;
        s->sbc_bitpool = d[2];
        stream_pcm(s, pcm, fi.samples, fi.channels, fn, opaque);
        d += n;
        len -= n;
        nframes--;
    }
    return true;
}

static void stream_aptx(A2dpStream *s, const uint8_t *d, size_t len,
                        A2dpPcmFn *fn, void *opaque)
{
    int bs = aptx_block_size(&s->aptx), n = 0;
    int16_t pcm[2 * 4 * 64];

    while (len >= bs) {
        aptx_decode_block(&s->aptx, d, &pcm[8 * n]);
        s->frames++;
        d += bs;
        len -= bs;
        if (++n == 64 || len < bs) {
            stream_pcm(s, pcm, 4 * n, 2, fn, opaque);
            n = 0;
        }
    }
}

/* LDAC frames: only their headers are parsed */
static bool stream_ldac(A2dpStream *s, const uint8_t *d, size_t len,
                        int nframes)
{
    static const int spp[4] = { 128, 128, 256, 256 };

    while (len >= 3 && nframes--) {
        int flen;

        if (d[0] != 0xaa) {
            return false;
        }
        /* rate 3 bits, channels 2, frame length - 1 9 bits, status 2 */
        flen = (((d[1] & 0x07) << 6) | (d[2] >> 2)) + 1 + 3;
        if (flen > len || (d[1] >> 5) > 3) {
            return false;
        }
        s->ldac_frame_len = flen;
        s->ldac_frame_samples = spp[d[1] >> 5];
        s->ldac_channels = ((d[1] >> 3) & 3) ? 2 : 1;
        s->samples += s->ldac_frame_samples;
        s->frames++;
        d += flen;
        len -= flen;
    }
    return true;
}

#ifdef CONFIG_OPUS
static void stream_opus(A2dpStream *s, const uint8_t *d, size_t len,
                        A2dpPcmFn *fn, void *opaque)
{
    int16_t pcm[2 * OPUS_MAX_SAMPLES];
    int n;

    if (s->opus_ms) {
        n = opus_multistream_decode(s->opus_ms, d, len, pcm,
                                    OPUS_MAX_SAMPLES, 0);
    } else if (s->opus) {
        n = opus_decode(s->opus, d, len, pcm, OPUS_MAX_SAMPLES, 0);
    } else {
        return;
    }
    if (n < 0) {
        s->bad_packets++;
        return;
    }
    s->frames++;
    stream_pcm(s, pcm, n, s->channels, fn, opaque);
}
#endif

void a2dp_stream_recv(A2dpStream *s, const uint8_t *d, size_t len,
                      A2dpPcmFn *fn, void *opaque, GByteArray *raw)
{
    int hl = 0, nframes = 0;
    bool ok = true;

    s->packets++;
    switch (s->id) {
    case A2DP_CODEC_SBC:
    case A2DP_CODEC_APTX_HD:
    case A2DP_CODEC_LDAC:
    case A2DP_CODEC_OPUS_05:
    case A2DP_CODEC_OPUS_G:
        hl = rtp_header_len(d, len);
        if (hl < 0) {
            s->bad_packets++;
            return;
        }
        if (s->id != A2DP_CODEC_APTX_HD) {
            /* payload header: fragmentation flags, frame count */
            if (len < hl + 1) {
                s->bad_packets++;
                return;
            }
            nframes = d[hl] & 0x0f;
            if ((d[hl] & 0x80) && s->id != A2DP_CODEC_OPUS_05) {
                s->bad_packets++;       /* fragmented frames */
                return;
            }
            hl++;
        }
        break;
    default:
        break;
    }
    d += hl;
    len -= hl;
    s->bytes += len;
    if (raw && s->id != A2DP_CODEC_OPUS_05 && s->id != A2DP_CODEC_OPUS_G) {
        g_byte_array_append(raw, d, len);
    }

    switch (s->id) {
    case A2DP_CODEC_SBC:
        ok = stream_sbc(s, d, len, nframes, false, fn, opaque);
        break;
    case A2DP_CODEC_FASTSTREAM:
        ok = stream_sbc(s, d, len, INT_MAX, true, fn, opaque);
        break;
    case A2DP_CODEC_APTX:
    case A2DP_CODEC_APTX_HD:
    case A2DP_CODEC_APTX_LL:
        stream_aptx(s, d, len, fn, opaque);
        break;
    case A2DP_CODEC_LDAC:
        ok = stream_ldac(s, d, len, nframes);
        break;
    case A2DP_CODEC_OPUS_05: {
        uint8_t ph = d[-1];

        if (ph & 0x80) {                /* fragment */
            if (ph & 0x40) {
                g_byte_array_set_size(s->frag, 0);
            } else if (!s->frag->len || nframes + 1 != s->frag_left) {
                g_byte_array_set_size(s->frag, 0);
                s->bad_packets++;
                return;
            }
            s->frag_left = nframes;
            g_byte_array_append(s->frag, d, len);
            if (nframes != 1 || !(ph & 0x20)) {
                return;
            }
            d = s->frag->data;
            len = s->frag->len;
        }
        if (raw) {
            uint8_t l[2];

            stw_le_p(l, len);           /* length prefixed packets */
            g_byte_array_append(raw, l, 2);
            g_byte_array_append(raw, d, len);
        }
#ifdef CONFIG_OPUS
        stream_opus(s, d, len, fn, opaque);
#endif
        g_byte_array_set_size(s->frag, 0);
        break;
    }
    case A2DP_CODEC_OPUS_G:
        if (raw) {
            uint8_t l[2];

            stw_le_p(l, len);
            g_byte_array_append(raw, l, 2);
            g_byte_array_append(raw, d, len);
        }
#ifdef CONFIG_OPUS
        stream_opus(s, d, len, fn, opaque);
#endif
        break;
    default:
        break;
    }
    if (!ok) {
        s->bad_packets++;
    }
}

size_t a2dp_stream_return_packet(A2dpStream *s, const int16_t *pcm,
                                 uint8_t *out, size_t max)
{
    size_t n = 0;

    switch (s->id) {
    case A2DP_CODEC_FASTSTREAM: {
        /* 16 kHz mono, 16 blocks, 8 subbands, loudness, bitpool 32 */
        SbcParams p = { 0, 16, SBC_MODE_MONO, false, 8, 32, false };

        if (max < sbc_frame_length(&p) + 1) {
            return 0;
        }
        n = sbc_encode_frame(&s->ret_sbc, &p, pcm, out);
        if (n & 1) {
            out[n++] = 0;
        }
        break;
    }
    case A2DP_CODEC_APTX_LL: {
        SbcParams p = SBC_PARAMS_MSBC;

        if (max < 58) {
            return 0;
        }
        n = sbc_encode_frame(&s->ret_sbc, &p, pcm, out);
        out[n++] = 0;                   /* 57 byte frame, 1 byte pad */
        break;
    }
#ifdef CONFIG_OPUS
    case A2DP_CODEC_OPUS_05: {
        int r;

        if (!s->opus_enc || max < RTP_HEADER + 2) {
            return 0;
        }
        memset(out, 0, RTP_HEADER + 1);
        out[0] = 0x80;
        out[1] = 96;
        stw_be_p(&out[2], s->ret_seq++);
        stl_be_p(&out[4], s->ret_ts);
        s->ret_ts += s->ret_samples;
        out[RTP_HEADER] = 1;            /* one packet, not fragmented */
        r = opus_encode(s->opus_enc, pcm, s->ret_samples,
                        out + RTP_HEADER + 1, max - RTP_HEADER - 1);
        if (r < 0) {
            return 0;
        }
        n = RTP_HEADER + 1 + r;
        break;
    }
#endif
    default:
        return 0;
    }
    s->returned++;
    return n;
}

char *a2dp_stream_info(A2dpStream *s)
{
    static const char *const sbc_modes[4] = {
        "joint-stereo", "stereo", "dual-channel", "mono"
    };
    static const char *const ldac_modes[3] = { "stereo", "dual", "mono" };
    g_autofree char *mode = NULL, *ret = NULL;
    int rate = s->rate, i, kbps = 0;

    switch (s->id) {
    case A2DP_CODEC_SBC:
        for (i = 0; i < 4; i++) {
            if (s->cfg[0] & (1 << i)) {
                mode = g_strdup_printf("%s, %d blocks, %d subbands, %s, "
                                       "bitpool %d (%d-%d)", sbc_modes[i],
                                       4 * (ctz32(s->cfg[1] >> 4) ^ 3) + 4,
                                       s->cfg[1] & 0x04 ? 8 : 4,
                                       s->cfg[1] & 0x02 ? "SNR" : "loudness",
                                       s->sbc_bitpool, s->cfg[2], s->cfg[3]);
            }
        }
        break;
    case A2DP_CODEC_LDAC:
        for (i = 0; i < 3; i++) {
            if (s->cfg[1] & (1 << i)) {
                mode = g_strdup(ldac_modes[i]);
            }
        }
        if (s->ldac_frame_samples) {
            int k = s->ldac_frame_len * 8 * rate / s->ldac_frame_samples / 1000;
            /* the quality modes are 990/660/330 kbit/s at 48 or 96 kHz */
            int ref = rate % 48000 ? 909 : 990;
            char *m = g_strdup_printf("%s, %d byte frames (%s, %d kbit/s), "
                                      "not decoded", mode, s->ldac_frame_len,
                                      k > ref * 5 / 6 ? "HQ" :
                                      k > ref / 2 ? "SQ" : "MQ", k);

            g_free(mode);
            mode = m;
        }
        break;
    case A2DP_CODEC_OPUS_05:
        mode = g_strdup_printf("%d channels, %d coupled", s->cfg[0],
                               s->cfg[1]);
        break;
    default:
        mode = g_strdup(s->channels == 2 ? "stereo" : "mono");
        break;
    }
    if (s->samples && rate) {
        kbps = s->bytes * 8 * rate / s->samples / 1000;
    }
    if (s->ret_rate) {
        ret = g_strdup_printf(", return %d Hz mono: %" PRIu64 " packets",
                              s->ret_rate, s->returned);
    }
    return g_strdup_printf("%s %d Hz %s, %d kbit/s, %" PRIu64 " packets, %"
                           PRIu64 " frames, %" PRIu64 " bad packets%s",
                           codecs[s->id].desc, rate, mode ?: "", kbps,
                           s->packets, s->frames, s->bad_packets,
                           ret ?: "");
}
