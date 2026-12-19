/*
 * A2DP sink and AVRCP target of the virtual Bluetooth speaker
 *
 *   - AVDTP signalling (1.3): one SBC sink stream end point; discover,
 *     (all) capabilities, set/get configuration, reconfigure, open, start,
 *     suspend, close, abort, delay report
 *   - the AVDTP media channel: RTP + A2DP SBC payload, decoded (bt_sbc.c)
 *     and played through a QEMU audio backend, and/or written as received
 *     to a WAV file (not paced by any audio clock: handy for tests)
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
#include "bt_a2dp.h"
#include "bt_sbc.h"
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

#define SEID                        1
#define DELAY_REPORT                1500    /* 150 ms, in 1/10 ms */

/* SBC capabilities: all modes, 2..53 bitpool */
static const uint8_t sbc_caps[4] = { 0xff, 0xff, 2, 53 };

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

    /* AVDTP */
    uint16_t sig_lcid, sig_rcid;
    uint16_t media_lcid, media_rcid;
    StreamState state;
    uint8_t int_seid;
    uint8_t label;                      /* of our own commands */
    bool delay_reporting;
    uint8_t cfg[4];                     /* SBC configuration */
    SbcDecoder sbc;
    uint64_t frames;
    uint64_t bad_packets;
    uint64_t dropped;                   /* PCM frames, host ahead */
    uint64_t underruns;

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
};

/* ------------------------------------------------------------------ */
/* Audio                                                              */

static int a2dp_rate(BTA2dpSink *a)
{
    static const int rates[4] = { 48000, 44100, 32000, 16000 };
    int i;

    for (i = 0; i < 4; i++) {
        if (a->cfg[0] & (0x10 << i)) {
            return rates[i];
        }
    }
    return 44100;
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

static void a2dp_queue(BTA2dpSink *a, const int16_t *pcm, int n, int nch)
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
        a->ring[wr * 2] = pcm[i * nch];
        a->ring[wr * 2 + 1] = pcm[i * nch + nch - 1];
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
static void a2dp_wav_write(BTA2dpSink *a, const int16_t *pcm, int n, int nch)
{
    uint8_t buf[4 * SBC_MAX_SAMPLES];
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
    for (i = 0; i < n; i++) {
        stw_le_p(&buf[4 * i], pcm[i * nch]);
        stw_le_p(&buf[4 * i + 2], pcm[i * nch + nch - 1]);
    }
    if (fwrite(buf, 4, n, a->wav) == n) {
        a->wav_bytes += 4 * n;
    }
}

/* RTP packet with an A2DP SBC payload */
static void a2dp_media_recv(BTA2dpSink *a, const uint8_t *d, size_t len)
{
    int16_t pcm[2 * SBC_MAX_SAMPLES];
    SbcFrameInfo fi;
    size_t hl;
    int nframes, n;

    if (a->state != STREAM_STREAMING || len < 13 || (d[0] >> 6) != 2) {
        a->bad_packets++;
        return;
    }
    hl = 12 + 4 * (d[0] & 0x0f);
    if (len <= hl || (d[hl] & 0x80)) {  /* fragmented frames: unsupported */
        a->bad_packets++;
        return;
    }
    nframes = d[hl] & 0x0f;
    d += hl + 1;
    len -= hl + 1;
    while (nframes-- && len) {
        n = sbc_decode_frame(&a->sbc, d, len, pcm, &fi);
        if (n < 0) {
            a->bad_packets++;
            return;
        }
        if (a->voice) {
            a2dp_queue(a, pcm, fi.samples, fi.channels);
        }
        a2dp_wav_write(a, pcm, fi.samples, fi.channels);
        a->frames++;
        d += n;
        len -= n;
    }
}

/* ------------------------------------------------------------------ */
/* AVDTP signalling                                                   */

static void avdtp_send(BTA2dpSink *a, uint8_t label, uint8_t msg, uint8_t sig,
                       const uint8_t *params, size_t len)
{
    uint8_t buf[32];

    assert(len <= sizeof(buf) - 2);
    buf[0] = label << 4 | msg;
    buf[1] = sig;
    memcpy(buf + 2, params, len);
    a->send(a->opaque, a->sig_rcid, buf, len + 2);
}

static size_t avdtp_caps(BTA2dpSink *a, uint8_t *r, bool all, bool config)
{
    size_t n = 0;

    r[n++] = AVDTP_CAT_MEDIA_TRANSPORT;
    r[n++] = 0;
    r[n++] = AVDTP_CAT_MEDIA_CODEC;
    r[n++] = 6;
    r[n++] = 0x00;                      /* audio */
    r[n++] = 0x00;                      /* SBC */
    memcpy(&r[n], config ? a->cfg : sbc_caps, 4);
    n += 4;
    if (all) {
        r[n++] = AVDTP_CAT_DELAY_REPORTING;
        r[n++] = 0;
    }
    return n;
}

/* Exactly one bit of each field, bitpool within our range */
static bool sbc_config_ok(const uint8_t *c)
{
    return ctpop8(c[0] & 0xf0) == 1 && ctpop8(c[0] & 0x0f) == 1 &&
           ctpop8(c[1] & 0xf0) == 1 && ctpop8(c[1] & 0x0c) == 1 &&
           ctpop8(c[1] & 0x03) == 1 && c[2] >= 2 && c[2] <= c[3] &&
           c[3] <= 250;
}

/* Parse the service capabilities of (RE)SET_CONFIGURATION */
static uint8_t avdtp_parse_config(BTA2dpSink *a, const uint8_t *d, size_t len,
                                  uint8_t *bad_cat)
{
    bool codec = false;

    while (len >= 2) {
        uint8_t cat = d[0], l = d[1];

        if (l > len - 2) {
            *bad_cat = cat;
            return AVDTP_ERR_BAD_LENGTH;
        }
        if (cat == AVDTP_CAT_DELAY_REPORTING) {
            a->delay_reporting = true;
        } else if (cat == AVDTP_CAT_MEDIA_CODEC) {
            if (l != 6 || d[2] != 0x00 || d[3] != 0x00 ||
                !sbc_config_ok(d + 4)) {
                *bad_cat = cat;
                return AVDTP_ERR_INVALID_CODEC;
            }
            memcpy(a->cfg, d + 4, 4);
            codec = true;
        } else if (cat != AVDTP_CAT_MEDIA_TRANSPORT) {
            *bad_cat = cat;
            return AVDTP_ERR_UNSUPPORTED_CFG;
        }
        d += 2 + l;
        len -= 2 + l;
    }
    if (!codec) {
        *bad_cat = AVDTP_CAT_MEDIA_CODEC;
        return AVDTP_ERR_INVALID_CODEC;
    }
    return 0;
}

static void a2dp_set_state(BTA2dpSink *a, StreamState st)
{
    if (a->state == st) {
        return;
    }
    trace_bt_a2dp_state(state_names[a->state], state_names[st]);
    if (st == STREAM_STREAMING) {
        sbc_decoder_reset(&a->sbc);
        a2dp_audio_start(a);
    } else if (a->state == STREAM_STREAMING) {
        a2dp_audio_stop(a);
        if (a->wav) {
            a2dp_wav_header(a);         /* a valid file between streams */
        }
    }
    a->state = st;
}

static void avdtp_sig_recv(BTA2dpSink *a, const uint8_t *d, size_t len)
{
    uint8_t label, sig, r[32], err = 0, cat = 0;
    size_t n = 0;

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

    /* all but DISCOVER name our SEP first */
    if (sig != AVDTP_DISCOVER && sig <= AVDTP_DELAYREPORT &&
        (len < 1 || (d[0] >> 2) != SEID)) {
        err = len < 1 ? AVDTP_ERR_BAD_LENGTH : AVDTP_ERR_BAD_ACP_SEID;
        goto reject;
    }

    switch (sig) {
    case AVDTP_DISCOVER:
        r[n++] = SEID << 2 | (a->state != STREAM_IDLE) << 1;
        r[n++] = 0x00 << 4 | 1 << 3;    /* audio, sink */
        break;
    case AVDTP_GET_CAPABILITIES:
    case AVDTP_GET_ALL_CAPABILITIES:
        n = avdtp_caps(a, r, sig == AVDTP_GET_ALL_CAPABILITIES, false);
        break;
    case AVDTP_SET_CONFIGURATION:
        if (len < 2) {
            err = AVDTP_ERR_BAD_LENGTH;
        } else if (a->state != STREAM_IDLE) {
            err = AVDTP_ERR_SEP_IN_USE;
        } else {
            a->delay_reporting = false;
            err = avdtp_parse_config(a, d + 2, len - 2, &cat);
        }
        if (err) {
            r[0] = cat;
            r[1] = err;
            avdtp_send(a, label, AVDTP_MSG_REJECT, sig, r, 2);
            return;
        }
        a->int_seid = d[1] >> 2;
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
        n = avdtp_caps(a, r, false, true);
        break;
    case AVDTP_RECONFIGURE:
        if (a->state != STREAM_OPEN) {
            err = AVDTP_ERR_BAD_STATE;
        } else {
            err = avdtp_parse_config(a, d + 1, len - 1, &cat);
        }
        if (err) {
            r[0] = cat;
            r[1] = err;
            avdtp_send(a, label, AVDTP_MSG_REJECT, sig, r, 2);
            return;
        }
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
            r[0] = SEID << 2;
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
                         uint16_t rcid)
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
    static const char *const modes[4] = {
        "joint-stereo", "stereo", "dual-channel", "mono"
    };
    const char *mode = "?";
    int i;

    if (a->state == STREAM_IDLE) {
        return g_strdup_printf("idle, %" PRIu64 " frames", a->frames);
    }
    for (i = 0; i < 4; i++) {
        if (a->cfg[0] & (1 << i)) {
            mode = modes[i];
        }
    }
    return g_strdup_printf("%s SBC %d Hz %s bitpool %d-%d, %" PRIu64
                           " frames, %" PRIu64 " bad packets, %" PRIu64
                           " samples dropped, %" PRIu64 " underruns",
                           state_names[a->state], a2dp_rate(a), mode,
                           a->cfg[2], a->cfg[3], a->frames, a->bad_packets,
                           a->dropped, a->underruns);
}

BTA2dpSink *bt_a2dp_sink_new(BTA2dpSendFn *send, void *opaque)
{
    BTA2dpSink *a = g_new0(BTA2dpSink, 1);

    a->send = send;
    a->opaque = opaque;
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
    g_free(a->wav_path);
    g_free(a->audiodev);
    g_free(a->ring);
    g_free(a);
}
