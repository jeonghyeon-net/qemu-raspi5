/*
 * Microphone of the virtual Bluetooth headset: a test tone or a WAV file
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include <math.h>
#include "qemu/bswap.h"
#include "qapi/error.h"
#include "bt_mic.h"

#define MIC_STREAMS     2

struct BTMic {
    char *spec;
    double freq;
    double amp;
    int16_t *wav;               /* mono samples */
    size_t wav_len;
    int wav_rate;
    double pos[MIC_STREAMS];    /* tone phase (cycles) or WAV position */
};

BTMic *bt_mic_new(void)
{
    BTMic *m = g_new0(BTMic, 1);

    bt_mic_set(m, "tone", &error_abort);
    return m;
}

void bt_mic_free(BTMic *m)
{
    if (m) {
        g_free(m->wav);
        g_free(m->spec);
        g_free(m);
    }
}

static bool mic_load_wav(BTMic *m, const char *path, Error **errp)
{
    g_autofree char *d = NULL;
    size_t len, o = 12;
    int ch = 0, bits = 0;
    size_t i;

    if (!g_file_get_contents(path, &d, &len, NULL) || len < 12 ||
        memcmp(d, "RIFF", 4) || memcmp(d + 8, "WAVE", 4)) {
        error_setg(errp, "%s: not a WAV file", path);
        return false;
    }
    while (o + 8 <= len) {
        uint32_t cl = ldl_le_p(d + o + 4);

        if (!memcmp(d + o, "fmt ", 4) && cl >= 16 && o + 24 <= len) {
            ch = lduw_le_p(d + o + 10);
            m->wav_rate = ldl_le_p(d + o + 12);
            bits = lduw_le_p(d + o + 22);
        } else if (!memcmp(d + o, "data", 4) && ch && bits == 16) {
            size_t n = MIN(cl, len - o - 8) / (2 * ch);

            g_free(m->wav);
            m->wav = g_new(int16_t, n ?: 1);
            for (i = 0; i < n; i++) {
                m->wav[i] = lduw_le_p(d + o + 8 + 2 * ch * i);
            }
            m->wav_len = n;
            return n > 0 && m->wav_rate > 0;
        }
        o += 8 + cl + (cl & 1);
    }
    error_setg(errp, "%s: no 16 bit PCM data", path);
    return false;
}

bool bt_mic_set(BTMic *m, const char *spec, Error **errp)
{
    double freq = 1000, dbfs = -12;

    if (g_str_has_prefix(spec, "wav:")) {
        if (!mic_load_wav(m, spec + 4, errp)) {
            return false;
        }
        m->freq = 0;
        m->amp = 0;
    } else if (!strcmp(spec, "silence")) {
        m->freq = 0;
        m->amp = 0;
        g_free(m->wav);
        m->wav = NULL;
    } else if (!strcmp(spec, "tone") || g_str_has_prefix(spec, "tone:")) {
        if (spec[4] && sscanf(spec + 5, "%lf:%lf", &freq, &dbfs) < 1) {
            error_setg(errp, "bad tone '%s', expected tone:FREQ[:DBFS]", spec);
            return false;
        }
        if (freq <= 0 || freq > 20000 || dbfs > 0) {
            error_setg(errp, "tone frequency or level out of range");
            return false;
        }
        m->freq = freq;
        m->amp = 32767 * pow(10, dbfs / 20);
        g_free(m->wav);
        m->wav = NULL;
    } else {
        error_setg(errp, "microphone must be tone[:FREQ[:DBFS]], wav:FILE or "
                   "silence");
        return false;
    }
    g_free(m->spec);
    m->spec = g_strdup(spec);
    memset(m->pos, 0, sizeof(m->pos));
    return true;
}

const char *bt_mic_get(BTMic *m)
{
    return m->spec;
}

void bt_mic_read(BTMic *m, int stream, int rate, int16_t *pcm, int n)
{
    double *pos = &m->pos[MIN(stream, MIC_STREAMS - 1)];
    int i;

    for (i = 0; i < n; i++) {
        if (m->wav) {
            /* nearest sample: good enough for speech and test signals */
            pcm[i] = m->wav[(size_t)*pos % m->wav_len];
            *pos += (double)m->wav_rate / rate;
            if (*pos >= m->wav_len) {
                *pos -= m->wav_len;
            }
        } else {
            pcm[i] = m->amp * sin(2 * M_PI * *pos);
            *pos += m->freq / rate;
            *pos -= floor(*pos);
        }
    }
}
