/*
 * A2DP sink (AVDTP, SBC, aptX, LDAC, Opus...) and AVRCP target of the
 * virtual Bluetooth speaker
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_CHAR_BT_A2DP_H
#define HW_CHAR_BT_A2DP_H

#define PSM_AVCTP               0x0017
#define PSM_AVDTP               0x0019

typedef struct BTA2dpSink BTA2dpSink;
typedef struct BTMic BTMic;

/* Send an L2CAP SDU on the host's channel @rcid */
typedef void BTA2dpSendFn(void *opaque, uint16_t rcid, const uint8_t *d,
                          size_t len);

/* @mic: what duplex codecs send back */
BTA2dpSink *bt_a2dp_sink_new(BTA2dpSendFn *send, void *opaque, BTMic *mic);
void bt_a2dp_sink_free(BTA2dpSink *a);

/* L2CAP channels on PSM_AVDTP / PSM_AVCTP */
void bt_a2dp_chan_opened(BTA2dpSink *a, uint16_t psm, uint16_t lcid,
                         uint16_t rcid, uint16_t rmtu);
void bt_a2dp_chan_closed(BTA2dpSink *a, uint16_t lcid);
void bt_a2dp_recv(BTA2dpSink *a, uint16_t lcid, const uint8_t *d, size_t len);
void bt_a2dp_disconnected(BTA2dpSink *a);

/* Audio backend for the decoded stream (NULL: the default one) */
void bt_a2dp_set_audiodev(BTA2dpSink *a, const char *id, Error **errp);
const char *bt_a2dp_get_audiodev(BTA2dpSink *a);

/* Also write the decoded stream to this WAV file (NULL: don't) */
void bt_a2dp_set_wav(BTA2dpSink *a, const char *path);
const char *bt_a2dp_get_wav(BTA2dpSink *a);

/* AVRCP absolute volume 0..127; changes are notified to the host */
void bt_a2dp_set_volume(BTA2dpSink *a, uint8_t vol);
uint8_t bt_a2dp_get_volume(BTA2dpSink *a);

/*
 * The codecs (stream end points) the speaker offers: a comma separated
 * list of sbc, aptx, aptx_hd, aptx_ll, faststream, ldac, opus_05, opus_g;
 * "default" (or empty): all that are decoded (all but LDAC), "all": all.
 * Takes effect at the host's next discovery.
 */
bool bt_a2dp_set_codecs(BTA2dpSink *a, const char *list, Error **errp);
char *bt_a2dp_get_codecs(BTA2dpSink *a);

/* Also write the received codec frames, as they are, to this file */
void bt_a2dp_set_raw(BTA2dpSink *a, const char *path);
const char *bt_a2dp_get_raw(BTA2dpSink *a);

/* e.g. "streaming aptX HD 48000 Hz stereo, 576 kbit/s, 1234 packets..." */
char *bt_a2dp_status(BTA2dpSink *a);

#endif
