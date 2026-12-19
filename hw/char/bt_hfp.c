/*
 * Hands-Free unit (HFP 1.7 HF) of the virtual Bluetooth headset
 *
 *   - the service level connection over RFCOMM: AT+BRSF, AT+BAC (CVSD,
 *     mSBC), AT+CIND, AT+CMER; codec selection (+BCS / AT+BCS) and speaker
 *     and microphone gains (+VGS, +VGM)
 *   - audio over the synchronous (SCO/eSCO) link the gateway sets up:
 *     CVSD as 16 bit linear PCM at 8 kHz, or mSBC (16 kHz) in 60 byte H2
 *     frames; what arrives is decoded and written to a WAV file, the
 *     microphone (bt_mic.c) is sent back, paced by a virtual clock timer
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/error-report.h"
#include "qemu/timer.h"
#include "bt_hfp.h"
#include "bt_mic.h"
#include "bt_sbc.h"
#include "trace.h"

/* HF supported features (AT+BRSF) */
#define HF_FEAT_CLI                 (1 << 2)
#define HF_FEAT_VOLUME              (1 << 4)
#define HF_FEAT_ECS                 (1 << 5)
#define HF_FEAT_CODEC_NEG           (1 << 7)
#define HF_FEAT_ESCO_S4             (1 << 9)
#define HF_FEATURES                 (HF_FEAT_CLI | HF_FEAT_VOLUME | \
                                     HF_FEAT_ECS | HF_FEAT_CODEC_NEG | \
                                     HF_FEAT_ESCO_S4)
#define AG_FEAT_CODEC_NEG           (1 << 9)

#define CODEC_CVSD                  1
#define CODEC_MSBC                  2

#define H2_LEN                      60      /* mSBC frame in an H2 header */
#define MSBC_FRAME_LEN              57
#define MSBC_SAMPLES                120     /* 7.5 ms at 16 kHz */
#define CVSD_PACKET                 60      /* 30 samples, 3.75 ms */
#define MIC_STREAM                  0       /* bt_mic stream of the SCO link */

typedef enum {
    SLC_IDLE,
    SLC_BRSF,
    SLC_BAC,
    SLC_CIND_TEST,
    SLC_CIND,
    SLC_CMER,
    SLC_UP,
} SlcState;

struct BTHfp {
    BTHfpAtFn *at_send;
    BTHfpScoFn *sco_send;
    void *opaque;
    BTMic *mic;

    /* service level connection */
    bool rfcomm_up;
    SlcState slc;
    GString *line;                      /* AT response being received */
    GQueue cmds;                        /* AT commands waiting to be sent */
    bool cmd_pending;                   /* ...and one waiting for OK */
    uint32_t ag_features;
    int codec;                          /* the gateway's choice */
    int vgs, vgm;

    /* audio */
    bool sco_up;
    bool transparent;
    GByteArray *rx;                     /* mSBC: H2 frame reassembly */
    SbcDecoder dec;
    SbcEncoder enc;
    int seq;                            /* H2 sequence number */
    QEMUTimer *mic_timer;
    int64_t mic_next;
    uint64_t rx_bytes, rx_frames, rx_bad, tx_packets;

    /* WAV dump */
    char *wav_path;
    FILE *wav;
    int wav_rate;
    uint32_t wav_bytes;
};

static const uint8_t h2_sn[4] = { 0x08, 0x38, 0xc8, 0xf8 };

/* ------------------------------------------------------------------ */
/* WAV                                                                */

static void hfp_wav_header(BTHfp *h)
{
    uint8_t b[44];

    memcpy(b, "RIFF", 4);
    stl_le_p(b + 4, 36 + h->wav_bytes);
    memcpy(b + 8, "WAVEfmt ", 8);
    stl_le_p(b + 16, 16);
    stw_le_p(b + 20, 1);                /* PCM */
    stw_le_p(b + 22, 1);                /* mono */
    stl_le_p(b + 24, h->wav_rate);
    stl_le_p(b + 28, h->wav_rate * 2);
    stw_le_p(b + 32, 2);
    stw_le_p(b + 34, 16);
    memcpy(b + 36, "data", 4);
    stl_le_p(b + 40, h->wav_bytes);
    if (fseek(h->wav, 0, SEEK_SET) || fwrite(b, 44, 1, h->wav) != 1 ||
        fseek(h->wav, 0, SEEK_END) || fflush(h->wav)) {
        warn_report("bt-hfp: cannot write %s", h->wav_path);
    }
}

static void hfp_wav_close(BTHfp *h)
{
    if (h->wav) {
        hfp_wav_header(h);
        fclose(h->wav);
        h->wav = NULL;
    }
}

/* A new file whenever the sampling rate (the codec) changes */
static void hfp_wav_write(BTHfp *h, const int16_t *pcm, int n, int rate)
{
    g_autofree uint8_t *buf = NULL;
    int i;

    if (!h->wav_path) {
        return;
    }
    if (h->wav && h->wav_rate != rate) {
        hfp_wav_close(h);
    }
    if (!h->wav) {
        h->wav = fopen(h->wav_path, "wb");
        if (!h->wav) {
            warn_report("bt-hfp: cannot create %s", h->wav_path);
            g_free(h->wav_path);
            h->wav_path = NULL;
            return;
        }
        h->wav_rate = rate;
        h->wav_bytes = 0;
        hfp_wav_header(h);
    }
    buf = g_malloc(2 * n);
    for (i = 0; i < n; i++) {
        stw_le_p(&buf[2 * i], pcm[i]);
    }
    if (fwrite(buf, 2, n, h->wav) == n) {
        h->wav_bytes += 2 * n;
    }
}

void bt_hfp_set_wav(BTHfp *h, const char *path)
{
    hfp_wav_close(h);
    g_free(h->wav_path);
    h->wav_path = path && *path ? g_strdup(path) : NULL;
}

const char *bt_hfp_get_wav(BTHfp *h)
{
    return h->wav_path ?: "";
}

/* ------------------------------------------------------------------ */
/* Service level connection                                           */

static void hfp_send_next(BTHfp *h)
{
    g_autofree char *cmd = NULL;

    if (h->cmd_pending || !h->rfcomm_up || g_queue_is_empty(&h->cmds)) {
        return;
    }
    cmd = g_queue_pop_head(&h->cmds);
    trace_bt_hfp_at(1, cmd);
    h->cmd_pending = true;
    h->at_send(h->opaque, (const uint8_t *)cmd, strlen(cmd));
    h->at_send(h->opaque, (const uint8_t *)"\r", 1);
}

static void G_GNUC_PRINTF(3, 4) hfp_cmd(BTHfp *h, bool first,
                                        const char *fmt, ...)
{
    va_list ap;
    char *cmd;

    va_start(ap, fmt);
    cmd = g_strdup_vprintf(fmt, ap);
    va_end(ap);
    if (first) {
        g_queue_push_head(&h->cmds, cmd);
    } else {
        g_queue_push_tail(&h->cmds, cmd);
    }
    hfp_send_next(h);
}

/* The gateway answered our last command */
static void hfp_cmd_done(BTHfp *h, bool ok)
{
    h->cmd_pending = false;

    switch (h->slc) {
    case SLC_BRSF:
        if (h->ag_features & AG_FEAT_CODEC_NEG) {
            h->slc = SLC_BAC;
            hfp_cmd(h, false, "AT+BAC=%d,%d", CODEC_CVSD, CODEC_MSBC);
            break;
        }
        /* fall through */
    case SLC_BAC:
        h->slc = SLC_CIND_TEST;
        hfp_cmd(h, false, "AT+CIND=?");
        break;
    case SLC_CIND_TEST:
        h->slc = SLC_CIND;
        hfp_cmd(h, false, "AT+CIND?");
        break;
    case SLC_CIND:
        h->slc = SLC_CMER;
        hfp_cmd(h, false, "AT+CMER=3,0,0,1");
        break;
    case SLC_CMER:
        if (!ok) {
            warn_report("bt-hfp: the audio gateway refused AT+CMER");
        }
        h->slc = SLC_UP;
        trace_bt_hfp_slc(h->ag_features);
        /* our gains, as remote volume control asks */
        hfp_cmd(h, false, "AT+VGS=%d", h->vgs);
        hfp_cmd(h, false, "AT+VGM=%d", h->vgm);
        break;
    default:
        break;
    }
    hfp_send_next(h);
}

static bool hfp_parse_int(const char *s, const char *prefix, int *v)
{
    size_t n = strlen(prefix);

    if (strncmp(s, prefix, n) || (s[n] != ':' && s[n] != '=')) {
        return false;
    }
    s += n + 1;
    while (*s == ' ') {
        s++;
    }
    return sscanf(s, "%d", v) == 1;
}

static void hfp_line(BTHfp *h, const char *l)
{
    int v;

    trace_bt_hfp_at(0, l);
    if (!strcmp(l, "OK")) {
        hfp_cmd_done(h, true);
    } else if (!strcmp(l, "ERROR") || g_str_has_prefix(l, "+CME ERROR")) {
        hfp_cmd_done(h, false);
    } else if (hfp_parse_int(l, "+BRSF", &v)) {
        h->ag_features = v;
    } else if (hfp_parse_int(l, "+BCS", &v)) {
        /* codec selection: confirm what we can do, else offer ours again */
        if (v == CODEC_CVSD || v == CODEC_MSBC) {
            h->codec = v;
            hfp_cmd(h, true, "AT+BCS=%d", v);
        } else {
            hfp_cmd(h, true, "AT+BAC=%d,%d", CODEC_CVSD, CODEC_MSBC);
        }
    } else if (hfp_parse_int(l, "+VGS", &v)) {
        h->vgs = MIN(MAX(v, 0), 15);
    } else if (hfp_parse_int(l, "+VGM", &v)) {
        h->vgm = MIN(MAX(v, 0), 15);
    }
    /* +CIND, +CIEV, RING, +CLIP...: nothing to do for a headset */
}

void bt_hfp_at_recv(BTHfp *h, const uint8_t *d, size_t len)
{
    size_t i;

    for (i = 0; i < len; i++) {
        if (d[i] == '\r' || d[i] == '\n') {
            if (h->line->len) {
                hfp_line(h, h->line->str);
                g_string_truncate(h->line, 0);
            }
        } else if (h->line->len < 256) {
            g_string_append_c(h->line, d[i]);
        }
    }
}

static void hfp_reset(BTHfp *h)
{
    h->slc = SLC_IDLE;
    h->cmd_pending = false;
    h->ag_features = 0;
    h->codec = CODEC_CVSD;
    g_string_truncate(h->line, 0);
    g_queue_clear_full(&h->cmds, g_free);
}

void bt_hfp_connected(BTHfp *h)
{
    hfp_reset(h);
    h->rfcomm_up = true;
    h->slc = SLC_BRSF;
    hfp_cmd(h, false, "AT+BRSF=%d", HF_FEATURES);
}

void bt_hfp_disconnected(BTHfp *h)
{
    h->rfcomm_up = false;
    hfp_reset(h);
}

/* ------------------------------------------------------------------ */
/* Audio                                                              */

static void hfp_mic_cb(void *opaque)
{
    BTHfp *h = opaque;
    int16_t pcm[MSBC_SAMPLES];
    uint8_t pkt[H2_LEN];
    int i, n, rate;

    if (!h->sco_up) {
        return;
    }
    if (h->transparent) {
        rate = 16000;
        n = MSBC_SAMPLES;
        bt_mic_read(h->mic, MIC_STREAM, rate, pcm, n);
        pkt[0] = 0x01;
        pkt[1] = h2_sn[h->seq++ & 3];
        sbc_encode_frame(&h->enc, &SBC_PARAMS_MSBC, pcm, &pkt[2]);
        pkt[H2_LEN - 1] = 0;
    } else {
        rate = 8000;
        n = CVSD_PACKET / 2;
        bt_mic_read(h->mic, MIC_STREAM, rate, pcm, n);
        for (i = 0; i < n; i++) {
            stw_le_p(&pkt[2 * i], pcm[i]);
        }
    }
    h->sco_send(h->opaque, pkt, sizeof(pkt));
    h->tx_packets++;
    h->mic_next += (int64_t)n * NANOSECONDS_PER_SECOND / rate;
    timer_mod(h->mic_timer, h->mic_next);
}

bool bt_hfp_sco_connected(BTHfp *h, bool transparent)
{
    h->sco_up = true;
    h->transparent = transparent;
    h->seq = 0;
    h->rx_bytes = h->rx_frames = h->rx_bad = h->tx_packets = 0;
    g_byte_array_set_size(h->rx, 0);
    sbc_decoder_reset(&h->dec);
    sbc_encoder_reset(&h->enc);
    trace_bt_hfp_sco(1, transparent);
    h->mic_next = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    timer_mod(h->mic_timer, h->mic_next);
    return true;
}

void bt_hfp_sco_disconnected(BTHfp *h)
{
    if (!h->sco_up) {
        return;
    }
    trace_bt_hfp_sco(0, h->transparent);
    h->sco_up = false;
    timer_del(h->mic_timer);
    if (h->wav) {
        hfp_wav_header(h);
    }
}

/* mSBC: find the H2 synchronisation header, then decode its frame */
static void hfp_msbc_recv(BTHfp *h)
{
    int16_t pcm[2 * SBC_MAX_SAMPLES];
    SbcFrameInfo fi;
    GByteArray *b = h->rx;
    size_t i = 0;

    while (b->len - i >= H2_LEN) {
        if (b->data[i] != 0x01 || (b->data[i + 1] & 0x0f) != 0x08 ||
            b->data[i + 2] != 0xad) {
            i++;
            continue;
        }
        if (sbc_decode_frame(&h->dec, &b->data[i + 2], MSBC_FRAME_LEN,
                             pcm, &fi) > 0) {
            h->rx_frames++;
            hfp_wav_write(h, pcm, fi.samples, 16000);
        } else {
            h->rx_bad++;
        }
        i += H2_LEN;
    }
    g_byte_array_remove_range(b, 0, i);
}

void bt_hfp_sco_recv(BTHfp *h, const uint8_t *d, size_t len)
{
    int16_t pcm[128];
    size_t i;

    if (!h->sco_up) {
        return;
    }
    h->rx_bytes += len;
    if (h->transparent) {
        g_byte_array_append(h->rx, d, len);
        hfp_msbc_recv(h);
        return;
    }
    len = MIN(len, 2 * ARRAY_SIZE(pcm)) & ~1;
    for (i = 0; i < len / 2; i++) {
        pcm[i] = lduw_le_p(&d[2 * i]);
    }
    h->rx_frames++;
    hfp_wav_write(h, pcm, len / 2, 8000);
}

char *bt_hfp_status(BTHfp *h)
{
    static const char *const slc_names[] = {
        "idle", "BRSF", "BAC", "CIND=?", "CIND?", "CMER", "up"
    };

    if (!h->rfcomm_up) {
        return g_strdup("disconnected");
    }
    if (!h->sco_up) {
        return g_strdup_printf("SLC %s, codec %s, VGS %d, VGM %d, no audio",
                               slc_names[h->slc],
                               h->codec == CODEC_MSBC ? "mSBC" : "CVSD",
                               h->vgs, h->vgm);
    }
    return g_strdup_printf("SLC %s, VGS %d, VGM %d, audio %s: %" PRIu64
                           " bytes, %" PRIu64 " %s in, %" PRIu64
                           " bad, %" PRIu64 " packets out",
                           slc_names[h->slc], h->vgs, h->vgm,
                           h->transparent ? "mSBC 16000 Hz" : "CVSD 8000 Hz",
                           h->rx_bytes, h->rx_frames,
                           h->transparent ? "frames" : "packets",
                           h->rx_bad, h->tx_packets);
}

BTHfp *bt_hfp_new(BTHfpAtFn *at, BTHfpScoFn *sco, void *opaque, BTMic *mic)
{
    BTHfp *h = g_new0(BTHfp, 1);

    h->at_send = at;
    h->sco_send = sco;
    h->opaque = opaque;
    h->mic = mic;
    h->line = g_string_new(NULL);
    g_queue_init(&h->cmds);
    h->rx = g_byte_array_new();
    h->vgs = 12;
    h->vgm = 12;
    h->mic_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, hfp_mic_cb, h);
    hfp_reset(h);
    return h;
}

void bt_hfp_free(BTHfp *h)
{
    hfp_reset(h);
    hfp_wav_close(h);
    timer_free(h->mic_timer);
    g_byte_array_free(h->rx, true);
    g_string_free(h->line, true);
    g_free(h->wav_path);
    g_free(h);
}
