/*
 * Microphone of the virtual Bluetooth headset: a test tone or a WAV file
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_CHAR_BT_MIC_H
#define HW_CHAR_BT_MIC_H

typedef struct BTMic BTMic;

BTMic *bt_mic_new(void);
void bt_mic_free(BTMic *m);

/*
 * "tone" or "tone:FREQ[:DBFS]" (a sine, default 1000 Hz at -12 dBFS),
 * "wav:FILE" (16 bit PCM, played in a loop, first channel) or "silence"
 */
bool bt_mic_set(BTMic *m, const char *spec, Error **errp);
const char *bt_mic_get(BTMic *m);

/*
 * The next @n samples at @rate for the user @stream (each keeps its own
 * position: the headset's SCO link and an A2DP return channel)
 */
void bt_mic_read(BTMic *m, int stream, int rate, int16_t *pcm, int n);

#endif
