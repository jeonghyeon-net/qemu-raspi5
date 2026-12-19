/*
 * A2DP sink and AVRCP target of the virtual Bluetooth speaker
 *
 *   - AVDTP signalling (1.3): one sink stream end point per codec (SBC,
 *     aptX, aptX HD, aptX LL, FastStream, LDAC, Opus 05, Opus G: see
 *     bt_a2dp_codec.c), of which one at a time streams; discover, (all)
 *     capabilities, set/get configuration, reconfigure, open, start,
 *     suspend, close, abort, delay report
 *   - the AVDTP media channel: decoded and played through a QEMU audio
 *     backend, and/or written as received to a WAV file (not paced by any
 *     audio clock: handy for tests), and/or the codec frames written raw;
 *     duplex codecs get the microphone (bt_mic.c) sent back
 *   - AVCTP/AVRCP 1.6 target (category 2, amplifier): unit/subunit info,
 *     pass through, GetCapabilities, absolute volume with notifications
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/host-utils.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "qemu/audio.h"
#include "qemu/timer.h"
#include "bt_a2dp.h"
#include "bt_a2dp_codec.h"
#include "bt_mic.h"
#include "trace.h"

/* ---- AVDTP ---- */
#define AVDTP_DISCOVER              0x01
#define AVDTP_GET_CAPABILITIES      0x02
#define AVDTP_SET_CONFIGURATION     0x03
#define AVDTP_GET_CONFIGURATION     0x04
#define AVDTP_RECONFIGURE           0x05
#define AVDTP_OPEN                  0x06
#define AVDTP_START                 0x07
#define AVDTP_CLOSE                 0x08
#define AVDTP_SUSPEND               0x09
#define AVDTP_ABORT                 0x0a
#define AVDTP_GET_ALL_CAPABILITIES  0x0c
#define AVDTP_DELAYREPORT           0x0d

#define AVDTP_MSG_CMD               0
#define AVDTP_MSG_GEN_REJECT        1
#define AVDTP_MSG_ACCEPT            2
#define AVDTP_MSG_REJECT            3

#define AVDTP_ERR_BAD_ACP_SEID      0x12
#define AVDTP_ERR_SEP_IN_USE        0x13
#define AVDTP_ERR_NOT_SUPPORTED     0x19
#define AVDTP_ERR_BAD_LENGTH        0x11
#define AVDTP_ERR_BAD_STATE         0x31
#define AVDTP_ERR_UNSUPPORTED_CFG   0x29
#define AVDTP_ERR_INVALID_CODEC     0xc1

#define AVDTP_CAT_MEDIA_TRANSPORT   0x01
#define AVDTP_CAT_MEDIA_CODEC       0x07
#define AVDTP_CAT_DELAY_REPORTING   0x08

/* Stream end point of codec c: SEID c + 1 */
#define SEID(c)                     ((c) + 1)
#define SEID_CODEC(seid)            ((seid) - 1)
#define DELAY_REPORT                1500    /* 150 ms, in 1/10 ms */
#define MIC_RETURN                  1       /* bt_mic stream of return audio */

typedef enum {
    STREAM_IDLE, STREAM_CONFIGURED, STREAM_OPEN, STREAM_STREAMING
} StreamState;

static const char *const state_names[] = {
    "idle", "configured", "open", "streaming"
};

/* ---- AVCTP / AVRCP ---- */
#define AVRCP_PID                   0x110e
#define AVC_CTYPE_CONTROL           0x0
#define AVC_CTYPE_STATUS            0x1
#define AVC_CTYPE_NOTIFY            0x3
#define AVC_NOT_IMPLEMENTED         0x8
#define AVC_ACCEPTED                0x9
#define AVC_REJECTED                0xa
#define AVC_STABLE                  0xc
#define AVC_CHANGED                 0xd
#define AVC_INTERIM                 0xf
#define AVC_OP_VENDOR               0x00
#define AVC_OP_UNIT_INFO            0x30
#define AVC_OP_SUBUNIT_INFO         0x31
#define AVC_OP_PASSTHROUGH          0x7c
#define AVRCP_GET_CAPABILITIES      0x10
#define AVRCP_REGISTER_NOTIFICATION 0x31
#define AVRCP_SET_ABSOLUTE_VOLUME   0x50
#define AVRCP_EVENT_VOLUME_CHANGED  0x0d
#define AVRCP_STATUS_INVALID_CMD    0x00
#define AVRCP_STATUS_INVALID_PARAM  0x01

#define RING_FRAMES                 65536   /* stereo S16 frames */
#define PREBUFFER_MS                60
#define MAX_BUFFER_MS               400

struct BTA2dpSink {
    BTA2dpSendFn *send;
    void *opaque;
    BTMic *mic;

    /* AVDTP */
    uint32_t codecs;                    /* the SEPs we have, by codec */
    uint16_t sig_lcid, sig_rcid;
    uint16_t media_lcid, media_rcid, media_rmtu;
    StreamState state;
    int codec;                          /* of the configured SEP, or -1 */
    uint8_t int_seid;
    uint8_t label;                      /* of our own commands */
    bool delay_reporting;
    uint8_t cfg[A2DP_CODEC_ELEM_MAX];   /* Media Codec configuration */
    uint8_t cfg_len;
    A2dpStream *stream;
    uint64_t packets;
    uint64_t dropped;                   /* PCM frames, host ahead */
    uint64_t underruns;
    QEMUTimer *ret_timer;               /* return direction audio */
    int64_t ret_next;                   /* ns */

    /* AVCTP */
    uint16_t avctp_lcid, avctp_rcid;
    uint8_t volume;
    int vol_label;                      /* registered notification, or -1 */

    /* audio */
    char *audiodev;
    AudioBackend *be;
    SWVoiceOut *voice;
    int voice_rate;
    int16_t *ring;
    unsigned rd, fill;
    bool primed;

    /* WAV dump */
    char *wav_path;
    FILE *wav;
    int wav_rate;
    uint32_t wav_bytes;

    /* raw codec frames */
    char *raw_path;
    FILE *raw;
    GByteArray *raw_buf;
};

/* ------------------------------------------------------------------ */
/* Audio                                                              */

static int a2dp_rate(BTA2dpSink *a)
{
    return a->stream ? a2dp_stream_rate(a->stream) : 44100;
}

static void a2dp_audio_cb(void *opaque, int avail)
{
    BTA2dpSink *a = opaque;
    unsigned want = avail / 4, n, done;

    if (!a->primed) {
        if (a->fill < a->voice_rate * PREBUFFER_MS / 1000) {
            return;
        }
        a->primed = true;
    }
    while (want && a->fill) {
        n = MIN(MIN(want, a->fill), RING_FRAMES - a->rd);
        done = audio_be_write(a->be, a->voice, &a->ring[a->rd * 2], n * 4) / 4;
        if (!done) {
            break;
        }
        a->rd = (a->rd + done) % RING_FRAMES;
        a->fill -= done;
        want -= done;
    }
    if (!a->fill) {
        a->primed = false;
        a->underruns++;
    }
}

static void a2dp_apply_volume(BTA2dpSink *a)
{
    Volume vol = { .channels = 2 };

    if (a->voice) {
        vol.vol[0] = vol.vol[1] = a->volume * 255 / 127;
        audio_be_set_volume_out(a->be, a->voice, &vol);
    }
}

static void a2dp_audio_start(BTA2dpSink *a)
{
    struct audsettings as = {
        .freq = a2dp_rate(a),
        .nchannels = 2,
        .fmt = AUDIO_FORMAT_S16,
        .big_endian = HOST_BIG_ENDIAN,
    };
    Error *err = NULL;

    if (!a->be) {
        a->be = a->audiodev ? audio_be_by_name(a->audiodev, &err) : NULL;
        if (err || !audio_be_check(&a->be, &err)) {
            warn_reportf_err(err, "bt-a2dp: no audio backend: ");
            a->be = NULL;
            return;
        }
    }
    if (!a->voice || a->voice_rate != as.freq) {
        a->voice = audio_be_open_out(a->be, a->voice, "bt-a2dp", a,
                                     a2dp_audio_cb, &as);
        a->voice_rate = as.freq;
        a2dp_apply_volume(a);
    }
    a->rd = a->fill = 0;
    a->primed = false;
    if (a->voice) {
        audio_be_set_active_out(a->be, a->voice, true);
    }
}

static void a2dp_audio_stop(BTA2dpSink *a)
{
    if (a->voice) {
        audio_be_set_active_out(a->be, a->voice, false);
    }
    a->fill = 0;
    a->primed = false;
}

static void a2dp_queue(BTA2dpSink *a, const int16_t *pcm, int n)
{
    unsigned max = a2dp_rate(a) * MAX_BUFFER_MS / 1000, wr;
    int i;

    for (i = 0; i < n; i++) {
        if (a->fill >= max) {           /* the host runs ahead: drop */
            a->rd = (a->rd + 1) % RING_FRAMES;
            a->fill--;
            a->dropped++;
        }
        wr = (a->rd + a->fill) % RING_FRAMES;
        a->ring[wr * 2] = pcm[i * 2];
        a->ring[wr * 2 + 1] = pcm[i * 2 + 1];
        a->fill++;
    }
}

static void a2dp_wav_header(BTA2dpSink *a)
{
    uint8_t h[44];

    memcpy(h, "RIFF", 4);
    stl_le_p(h + 4, 36 + a->wav_bytes);
    memcpy(h + 8, "WAVEfmt ", 8);
    stl_le_p(h + 16, 16);
    stw_le_p(h + 20, 1);                /* PCM */
    stw_le_p(h + 22, 2);
    stl_le_p(h + 24, a->wav_rate);
    stl_le_p(h + 28, a->wav_rate * 4);
    stw_le_p(h + 32, 4);
    stw_le_p(h + 34, 16);
    memcpy(h + 36, "data", 4);
    stl_le_p(h + 40, a->wav_bytes);
    if (fseek(a->wav, 0, SEEK_SET) || fwrite(h, 44, 1, a->wav) != 1 ||
        fseek(a->wav, 0, SEEK_END) || fflush(a->wav)) {
        warn_report("bt-a2dp: cannot write %s", a->wav_path);
    }
}

static void a2dp_wav_close(BTA2dpSink *a)
{
    if (a->wav) {
        a2dp_wav_header(a);
        fclose(a->wav);
        a->wav = NULL;
    }
}

/* Stereo S16LE; a new file whenever the sampling rate changes */
static void a2dp_wav_write(BTA2dpSink *a, const int16_t *pcm, int n)
{
    g_autofree uint8_t *buf = NULL;
    int i;

    if (!a->wav_path) {
        return;
    }
    if (a->wav && a->wav_rate != a2dp_rate(a)) {
        a2dp_wav_close(a);
    }
    if (!a->wav) {
        a->wav = fopen(a->wav_path, "wb");
        if (!a->wav) {
            warn_report("bt-a2dp: cannot create %s", a->wav_path);
            g_free(a->wav_path);
            a->wav_path = NULL;
            return;
        }
        a->wav_rate = a2dp_rate(a);
        a->wav_bytes = 0;
        a2dp_wav_header(a);
    }
    buf = g_malloc(4 * n);
    for (i = 0; i < 2 * n; i++) {
        stw_le_p(&buf[2 * i], pcm[i]);
    }
    if (fwrite(buf, 4, n, a->wav) == n) {
        a->wav_bytes += 4 * n;
    }
}

static void a2dp_pcm(void *opaque, const int16_t *pcm, int n)
{
    BTA2dpSink *a = opaque;

    if (a->voice) {
        a2dp_queue(a, pcm, n);
    }
    a2dp_wav_write(a, pcm, n);
}

static void a2dp_raw_flush(BTA2dpSink *a)
{
    if (a->raw && a->raw_buf->len) {
        if (fwrite(a->raw_buf->data, 1, a->raw_buf->len, a->raw) !=
            a->raw_buf->len || fflush(a->raw)) {
            warn_report("bt-a2dp: cannot write %s", a->raw_path);
        }
    }
    g_byte_array_set_size(a->raw_buf, 0);
}

static void a2dp_media_recv(BTA2dpSink *a, const uint8_t *d, size_t len)
{
    if (a->state != STREAM_STREAMING || !a->stream) {
        return;
    }
    a->packets++;
    if (a->raw_path && !a->raw) {
        a->raw = fopen(a->raw_path, "wb");
        if (!a->raw) {
            warn_report("bt-a2dp: cannot create %s", a->raw_path);
            g_free(a->raw_path);
            a->raw_path = NULL;
        }
    }
    a2dp_stream_recv(a->stream, d, len, a2dp_pcm, a,
                     a->raw ? a->raw_buf : NULL);
    a2dp_raw_flush(a);
}

/* Duplex codecs: send the microphone back on the media channel */
static void a2dp_return_cb(void *opaque)
{
    BTA2dpSink *a = opaque;
    int rate, n;
    int16_t pcm[2048];
    uint8_t pkt[1024];
    size_t len;

    if (a->state != STREAM_STREAMING || !a->stream || !a->media_lcid) {
        return;
    }
    rate = a2dp_stream_return_rate(a->stream);
    n = MIN(a2dp_stream_return_samples(a->stream), ARRAY_SIZE(pcm));
    bt_mic_read(a->mic, MIC_RETURN, rate, pcm, n);
    len = a2dp_stream_return_packet(a->stream, pcm, pkt,
                                    MIN(sizeof(pkt), a->media_rmtu));
    if (len) {
        a->send(a->opaque, a->media_rcid, pkt, len);
    }
    a->ret_next += (int64_t)n * NANOSECONDS_PER_SECOND / rate;
    timer_mod(a->ret_timer, a->ret_next);
}

/* ------------------------------------------------------------------ */
/* AVDTP signalling                                                   */

static void avdtp_send(BTA2dpSink *a, uint8_t label, uint8_t msg, uint8_t sig,
                       const uint8_t *params, size_t len)
{
    uint8_t buf[64];

    assert(len <= sizeof(buf) - 2);
    buf[0] = label << 4 | msg;
    buf[1] = sig;
    memcpy(buf + 2, params, len);
    a->send(a->opaque, a->sig_rcid, buf, len + 2);
}

static size_t avdtp_caps(BTA2dpSink *a, int codec, uint8_t *r, bool all,
                         bool config)
{
    size_t n = 0;

    r[n++] = AVDTP_CAT_MEDIA_TRANSPORT;
    r[n++] = 0;
    r[n++] = AVDTP_CAT_MEDIA_CODEC;
    if (config) {
        r[n++] = a->cfg_len;
        memcpy(&r[n], a->cfg, a->cfg_len);
        n += a->cfg_len;
    } else {
        r[n] = a2dp_codec_caps(codec, &r[n + 1]);
        n += 1 + r[n];
    }
    if (all) {
        r[n++] = AVDTP_CAT_DELAY_REPORTING;
        r[n++] = 0;
    }
    return n;
}

/* Parse the service capabilities of (RE)SET_CONFIGURATION */
static uint8_t avdtp_parse_config(BTA2dpSink *a, int codec, const uint8_t *d,
                                  size_t len, uint8_t *bad_cat)
{
    bool have_codec = false;

    while (len >= 2) {
        uint8_t cat = d[0], l = d[1];

        if (l > len - 2) {
            *bad_cat = cat;
            return AVDTP_ERR_BAD_LENGTH;
        }
        if (cat == AVDTP_CAT_DELAY_REPORTING) {
            a->delay_reporting = true;
        } else if (cat == AVDTP_CAT_MEDIA_CODEC) {
            if (l > sizeof(a->cfg) ||
                !a2dp_codec_config_ok(codec, d + 2, l)) {
                *bad_cat = cat;
                return AVDTP_ERR_INVALID_CODEC;
            }
            memcpy(a->cfg, d + 2, l);
            a->cfg_len = l;
            have_codec = true;
        } else if (cat != AVDTP_CAT_MEDIA_TRANSPORT) {
            *bad_cat = cat;
            return AVDTP_ERR_UNSUPPORTED_CFG;
        }
        d += 2 + l;
        len -= 2 + l;
    }
    if (!have_codec) {
        *bad_cat = AVDTP_CAT_MEDIA_CODEC;
        return AVDTP_ERR_INVALID_CODEC;
    }
    return 0;
}

/* (Re)create the stream for the configured codec */
static void a2dp_new_stream(BTA2dpSink *a, int codec)
{
    a2dp_stream_free(a->stream);
    a->codec = codec;
    a->stream = a2dp_stream_new(codec, a->cfg, a->cfg_len);
}

static void a2dp_set_state(BTA2dpSink *a, StreamState st)
{
    if (a->state == st) {
        return;
    }
    trace_bt_a2dp_state(state_names[a->state], state_names[st]);
    if (st == STREAM_STREAMING) {
        a2dp_stream_reset(a->stream);
        a2dp_audio_start(a);
        if (a2dp_stream_return_rate(a->stream)) {
            a->ret_next = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            timer_mod(a->ret_timer, a->ret_next);
        }
    } else if (a->state == STREAM_STREAMING) {
        a2dp_audio_stop(a);
        timer_del(a->ret_timer);
        if (a->wav) {
            a2dp_wav_header(a);         /* a valid file between streams */
        }
    }
    a->state = st;
    if (st == STREAM_IDLE) {
        a2dp_stream_free(a->stream);
        a->stream = NULL;
        a->codec = -1;
    }
}

static bool a2dp_has_seid(BTA2dpSink *a, int seid)
{
    return seid >= 1 && seid <= A2DP_NUM_CODECS &&
           (a->codecs & (1u << SEID_CODEC(seid)));
}

static void avdtp_sig_recv(BTA2dpSink *a, const uint8_t *d, size_t len)
{
    uint8_t label, sig, r[64], err = 0, cat = 0, seid;
    size_t n = 0;
    int c;

    if (len < 2) {
        return;
    }
    label = d[0] >> 4;
    sig = d[1] & 0x3f;
    if ((d[0] & 0x0c) || (d[0] & 3) != AVDTP_MSG_CMD) {
        return;                         /* fragments, or answers to nothing */
    }
    trace_bt_a2dp_avdtp(sig, label, state_names[a->state]);
    d += 2;
    len -= 2;

    /* all but DISCOVER name a SEP first */
    seid = len ? d[0] >> 2 : 0;
    c = SEID_CODEC(seid);
    if (sig != AVDTP_DISCOVER && sig <= AVDTP_DELAYREPORT &&
        (len < 1 || !a2dp_has_seid(a, seid))) {
        err = len < 1 ? AVDTP_ERR_BAD_LENGTH : AVDTP_ERR_BAD_ACP_SEID;
        goto reject;
    }
    /* ...and all but these the one that is configured */
    if (sig != AVDTP_DISCOVER && sig != AVDTP_GET_CAPABILITIES &&
        sig != AVDTP_GET_ALL_CAPABILITIES && sig != AVDTP_SET_CONFIGURATION &&
        sig != AVDTP_ABORT && sig <= AVDTP_DELAYREPORT && c != a->codec) {
        err = AVDTP_ERR_BAD_STATE;
        if (sig == AVDTP_START || sig == AVDTP_SUSPEND) {
            r[0] = seid << 2;
            r[1] = err;
            avdtp_send(a, label, AVDTP_MSG_REJECT, sig, r, 2);
            return;
        }
        goto reject;
    }

    switch (sig) {
    case AVDTP_DISCOVER:
        for (c = 0; c < A2DP_NUM_CODECS; c++) {
            if (a->codecs & (1u << c)) {
                r[n++] = SEID(c) << 2 |
                         (a->state != STREAM_IDLE && c == a->codec) << 1;
                r[n++] = 0x00 << 4 | 1 << 3;    /* audio, sink */
            }
        }
        break;
    case AVDTP_GET_CAPABILITIES:
    case AVDTP_GET_ALL_CAPABILITIES:
        n = avdtp_caps(a, c, r, sig == AVDTP_GET_ALL_CAPABILITIES, false);
        break;
    case AVDTP_SET_CONFIGURATION:
        if (len < 2) {
            err = AVDTP_ERR_BAD_LENGTH;
        } else if (a->state != STREAM_IDLE) {
            err = AVDTP_ERR_SEP_IN_USE;
        } else {
            a->delay_reporting = false;
            err = avdtp_parse_config(a, c, d + 2, len - 2, &cat);
        }
        if (err) {
            r[0] = cat;
            r[1] = err;
            avdtp_send(a, label, AVDTP_MSG_REJECT, sig, r, 2);
            return;
        }
        a->int_seid = d[1] >> 2;
        a2dp_new_stream(a, c);
        a2dp_set_state(a, STREAM_CONFIGURED);
        avdtp_send(a, label, AVDTP_MSG_ACCEPT, sig, NULL, 0);
        if (a->delay_reporting) {
            r[0] = a->int_seid << 2;
            stw_be_p(&r[1], DELAY_REPORT);
            a->label = (a->label + 1) & 0x0f;
            avdtp_send(a, a->label, AVDTP_MSG_CMD, AVDTP_DELAYREPORT, r, 3);
        }
        return;
    case AVDTP_GET_CONFIGURATION:
        if (a->state == STREAM_IDLE) {
            err = AVDTP_ERR_BAD_STATE;
            goto reject;
        }
        n = avdtp_caps(a, c, r, false, true);
        break;
    case AVDTP_RECONFIGURE:
        if (a->state != STREAM_OPEN) {
            err = AVDTP_ERR_BAD_STATE;
        } else {
            err = avdtp_parse_config(a, c, d + 1, len - 1, &cat);
        }
        if (err) {
            r[0] = cat;
            r[1] = err;
            avdtp_send(a, label, AVDTP_MSG_REJECT, sig, r, 2);
            return;
        }
        a2dp_new_stream(a, c);
        break;
    case AVDTP_OPEN:
        if (a->state != STREAM_CONFIGURED) {
            err = AVDTP_ERR_BAD_STATE;
            goto reject;
        }
        a2dp_set_state(a, STREAM_OPEN);
        break;
    case AVDTP_START:
    case AVDTP_SUSPEND:
        if (a->state != (sig == AVDTP_START ? STREAM_OPEN : STREAM_STREAMING)) {
            r[0] = seid << 2;
            r[1] = AVDTP_ERR_BAD_STATE;
            avdtp_send(a, label, AVDTP_MSG_REJECT, sig, r, 2);
            return;
        }
        a2dp_set_state(a, sig == AVDTP_START ? STREAM_STREAMING : STREAM_OPEN);
        break;
    case AVDTP_CLOSE:
        if (a->state < STREAM_OPEN) {
            err = AVDTP_ERR_BAD_STATE;
            goto reject;
        }
        a2dp_set_state(a, STREAM_IDLE);
        break;
    case AVDTP_ABORT:
        a2dp_set_state(a, STREAM_IDLE);
        break;
    case AVDTP_DELAYREPORT:
        break;
    default:
        avdtp_send(a, label, AVDTP_MSG_GEN_REJECT, sig, NULL, 0);
        return;
    }
    avdtp_send(a, label, AVDTP_MSG_ACCEPT, sig, r, n);
    return;

reject:
    r[0] = err;
    avdtp_send(a, label, AVDTP_MSG_REJECT, sig, r, 1);
}

/* ------------------------------------------------------------------ */
/* AVRCP target                                                       */

static void avctp_send(BTA2dpSink *a, uint8_t label, bool ipid,
                       const uint8_t *avc, size_t len)
{
    uint8_t buf[64];

    assert(len <= sizeof(buf) - 3);
    buf[0] = label << 4 | 1 << 1 | ipid;   /* single packet, response */
    stw_be_p(&buf[1], AVRCP_PID);
    memcpy(buf + 3, avc, len);
    a->send(a->opaque, a->avctp_rcid, buf, len + 3);
}

/* Vendor dependent AVRCP response with @plen bytes of parameters */
static void avrcp_rsp(BTA2dpSink *a, uint8_t label, uint8_t ctype, uint8_t pdu,
                      const uint8_t *params, size_t plen)
{
    uint8_t r[48] = { ctype, 0x48, AVC_OP_VENDOR, 0x00, 0x19, 0x58, pdu, 0 };

    stw_be_p(&r[8], plen);
    memcpy(&r[10], params, plen);
    avctp_send(a, label, false, r, plen + 10);
}

static void avrcp_vendor(BTA2dpSink *a, uint8_t label, uint8_t ctype,
                         const uint8_t *d, size_t len)
{
    uint8_t pdu, r[8];
    uint16_t plen;

    if (len < 7 || d[0] || d[1] != 0x19 || d[2] != 0x58) {
        r[0] = AVRCP_STATUS_INVALID_CMD;
        avrcp_rsp(a, label, AVC_REJECTED, len > 3 ? d[3] : 0, r, 1);
        return;
    }
    pdu = d[3];
    plen = lduw_be_p(d + 5);
    d += 7;
    len -= 7;
    if (plen > len) {
        r[0] = AVRCP_STATUS_INVALID_PARAM;
        avrcp_rsp(a, label, AVC_REJECTED, pdu, r, 1);
        return;
    }
    trace_bt_a2dp_avrcp(pdu, ctype);

    switch (pdu) {
    case AVRCP_GET_CAPABILITIES:
        if (plen >= 1 && d[0] == 0x02) {            /* company IDs */
            uint8_t c[5] = { 0x02, 1, 0x00, 0x19, 0x58 };

            avrcp_rsp(a, label, AVC_STABLE, pdu, c, 5);
            return;
        } else if (plen >= 1 && d[0] == 0x03) {     /* events */
            uint8_t c[3] = { 0x03, 1, AVRCP_EVENT_VOLUME_CHANGED };

            avrcp_rsp(a, label, AVC_STABLE, pdu, c, 3);
            return;
        }
        break;
    case AVRCP_REGISTER_NOTIFICATION:
        if (ctype == AVC_CTYPE_NOTIFY && plen >= 5 &&
            d[0] == AVRCP_EVENT_VOLUME_CHANGED) {
            r[0] = AVRCP_EVENT_VOLUME_CHANGED;
            r[1] = a->volume;
            a->vol_label = label;
            avrcp_rsp(a, label, AVC_INTERIM, pdu, r, 2);
            return;
        }
        break;
    case AVRCP_SET_ABSOLUTE_VOLUME:
        if (ctype == AVC_CTYPE_CONTROL && plen >= 1) {
            a->volume = d[0] & 0x7f;
            a2dp_apply_volume(a);
            r[0] = a->volume;
            avrcp_rsp(a, label, AVC_ACCEPTED, pdu, r, 1);
            return;
        }
        break;
    default:
        r[0] = AVRCP_STATUS_INVALID_CMD;
        avrcp_rsp(a, label, AVC_REJECTED, pdu, r, 1);
        return;
    }
    r[0] = AVRCP_STATUS_INVALID_PARAM;
    avrcp_rsp(a, label, AVC_REJECTED, pdu, r, 1);
}

static void avctp_recv(BTA2dpSink *a, const uint8_t *d, size_t len)
{
    uint8_t label, r[16];

    if (len < 6 || (d[0] & 0x0e)) {
        return;                         /* fragments or responses */
    }
    label = d[0] >> 4;
    if (lduw_be_p(d + 1) != AVRCP_PID) {
        avctp_send(a, label, true, NULL, 0);
        return;
    }
    d += 3;
    len -= 3;
    switch (d[2]) {
    case AVC_OP_VENDOR:
        avrcp_vendor(a, label, d[0] & 0x0f, d + 3, len - 3);
        return;
    case AVC_OP_UNIT_INFO:
    case AVC_OP_SUBUNIT_INFO:
        r[0] = AVC_STABLE;
        r[1] = 0xff;
        r[2] = d[2];
        r[3] = 0x07;
        r[4] = 0x48;                    /* panel */
        memset(&r[5], 0xff, 3);
        avctp_send(a, label, false, r, 8);
        return;
    case AVC_OP_PASSTHROUGH:
        memcpy(r, d, MIN(len, sizeof(r)));
        r[0] = AVC_ACCEPTED;
        avctp_send(a, label, false, r, MIN(len, sizeof(r)));
        return;
    default:
        memcpy(r, d, MIN(len, sizeof(r)));
        r[0] = AVC_NOT_IMPLEMENTED;
        avctp_send(a, label, false, r, MIN(len, sizeof(r)));
        return;
    }
}

/* ------------------------------------------------------------------ */
/* Channels                                                           */

void bt_a2dp_chan_opened(BTA2dpSink *a, uint16_t psm, uint16_t lcid,
                         uint16_t rcid, uint16_t rmtu)
{
    if (psm == PSM_AVCTP) {
        a->avctp_lcid = lcid;
        a->avctp_rcid = rcid;
        a->vol_label = -1;
    } else if (!a->sig_lcid) {
        a->sig_lcid = lcid;
        a->sig_rcid = rcid;
    } else {
        a->media_lcid = lcid;
        a->media_rcid = rcid;
        a->media_rmtu = rmtu;
    }
}

void bt_a2dp_chan_closed(BTA2dpSink *a, uint16_t lcid)
{
    if (lcid == a->avctp_lcid) {
        a->avctp_lcid = 0;
        a->vol_label = -1;
    } else if (lcid == a->media_lcid) {
        a->media_lcid = 0;
        if (a->state >= STREAM_OPEN) {
            a2dp_set_state(a, STREAM_IDLE);
        }
    } else if (lcid == a->sig_lcid) {
        a->sig_lcid = 0;
        a2dp_set_state(a, STREAM_IDLE);
    }
}

void bt_a2dp_recv(BTA2dpSink *a, uint16_t lcid, const uint8_t *d, size_t len)
{
    if (!lcid) {
        return;
    }
    if (lcid == a->sig_lcid) {
        avdtp_sig_recv(a, d, len);
    } else if (lcid == a->media_lcid) {
        a2dp_media_recv(a, d, len);
    } else if (lcid == a->avctp_lcid) {
        avctp_recv(a, d, len);
    }
}

void bt_a2dp_disconnected(BTA2dpSink *a)
{
    a2dp_set_state(a, STREAM_IDLE);
    a->sig_lcid = a->media_lcid = a->avctp_lcid = 0;
    a->vol_label = -1;
}

void bt_a2dp_set_volume(BTA2dpSink *a, uint8_t vol)
{
    uint8_t r[2];

    a->volume = MIN(vol, 127);
    a2dp_apply_volume(a);
    if (a->avctp_lcid && a->vol_label >= 0) {
        r[0] = AVRCP_EVENT_VOLUME_CHANGED;
        r[1] = a->volume;
        avrcp_rsp(a, a->vol_label, AVC_CHANGED, AVRCP_REGISTER_NOTIFICATION,
                  r, 2);
        a->vol_label = -1;              /* the host registers again */
    }
}

uint8_t bt_a2dp_get_volume(BTA2dpSink *a)
{
    return a->volume;
}

void bt_a2dp_set_audiodev(BTA2dpSink *a, const char *id, Error **errp)
{
    if (id && *id && !audio_be_by_name(id, errp)) {
        return;
    }
    if (a->voice) {
        audio_be_close_out(a->be, a->voice);
        a->voice = NULL;
    }
    a->be = NULL;
    g_free(a->audiodev);
    a->audiodev = id && *id ? g_strdup(id) : NULL;
    if (a->state == STREAM_STREAMING) {
        a2dp_audio_start(a);
    }
}

const char *bt_a2dp_get_audiodev(BTA2dpSink *a)
{
    return a->audiodev ?: "";
}

void bt_a2dp_set_wav(BTA2dpSink *a, const char *path)
{
    a2dp_wav_close(a);
    g_free(a->wav_path);
    a->wav_path = path && *path ? g_strdup(path) : NULL;
}

const char *bt_a2dp_get_wav(BTA2dpSink *a)
{
    return a->wav_path ?: "";
}

char *bt_a2dp_status(BTA2dpSink *a)
{
    g_autofree char *info = NULL;

    if (a->state == STREAM_IDLE || !a->stream) {
        return g_strdup_printf("idle, %" PRIu64 " packets", a->packets);
    }
    info = a2dp_stream_info(a->stream);
    return g_strdup_printf("%s %s, %" PRIu64 " samples dropped, %" PRIu64
                           " underruns", state_names[a->state], info,
                           a->dropped, a->underruns);
}

bool bt_a2dp_set_codecs(BTA2dpSink *a, const char *list, Error **errp)
{
    g_auto(GStrv) names = NULL;
    uint32_t mask = 0;
    int i, c;

    if (!list || !*list || !strcmp(list, "default")) {
        for (c = 0; c < A2DP_NUM_CODECS; c++) {
            if (a2dp_codec_decoded(c)) {
                mask |= 1u << c;
            }
        }
    } else if (!strcmp(list, "all")) {
        for (c = 0; c < A2DP_NUM_CODECS; c++) {
            if (a2dp_codec_supported(c)) {
                mask |= 1u << c;
            }
        }
    } else {
        names = g_strsplit(list, ",", -1);
        for (i = 0; names[i]; i++) {
            c = a2dp_codec_by_name(g_strstrip(names[i]));
            if (c < 0 || !a2dp_codec_supported(c)) {
                error_setg(errp, "unknown or unsupported A2DP codec '%s'",
                           names[i]);
                return false;
            }
            mask |= 1u << c;
        }
    }
    if (!(mask & (1u << A2DP_CODEC_SBC))) {
        error_setg(errp, "SBC is mandatory for an A2DP sink");
        return false;
    }
    a->codecs = mask;
    return true;
}

char *bt_a2dp_get_codecs(BTA2dpSink *a)
{
    GString *s = g_string_new(NULL);
    int c;

    for (c = 0; c < A2DP_NUM_CODECS; c++) {
        if (a->codecs & (1u << c)) {
            g_string_append_printf(s, "%s%s", s->len ? "," : "",
                                   a2dp_codec_name(c));
        }
    }
    return g_string_free(s, false);
}

void bt_a2dp_set_raw(BTA2dpSink *a, const char *path)
{
    if (a->raw) {
        fclose(a->raw);
        a->raw = NULL;
    }
    g_free(a->raw_path);
    a->raw_path = path && *path ? g_strdup(path) : NULL;
}

const char *bt_a2dp_get_raw(BTA2dpSink *a)
{
    return a->raw_path ?: "";
}

BTA2dpSink *bt_a2dp_sink_new(BTA2dpSendFn *send, void *opaque, BTMic *mic)
{
    BTA2dpSink *a = g_new0(BTA2dpSink, 1);

    a->send = send;
    a->opaque = opaque;
    a->mic = mic;
    a->codec = -1;
    bt_a2dp_set_codecs(a, NULL, &error_abort);
    a->ret_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, a2dp_return_cb, a);
    a->raw_buf = g_byte_array_new();
    a->volume = 100;
    a->vol_label = -1;
    a->ring = g_new0(int16_t, RING_FRAMES * 2);
    return a;
}

void bt_a2dp_sink_free(BTA2dpSink *a)
{
    if (a->voice) {
        audio_be_close_out(a->be, a->voice);
    }
    a2dp_wav_close(a);
    bt_a2dp_set_raw(a, NULL);
    timer_free(a->ret_timer);
    a2dp_stream_free(a->stream);
    g_byte_array_free(a->raw_buf, true);
    g_free(a->wav_path);
    g_free(a->audiodev);
    g_free(a->ring);
    g_free(a);
}
