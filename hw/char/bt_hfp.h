/*
 * Hands-Free unit (HFP 1.7 HF) of the virtual Bluetooth headset
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_CHAR_BT_HFP_H
#define HW_CHAR_BT_HFP_H

typedef struct BTHfp BTHfp;
typedef struct BTMic BTMic;

/* Bytes for the RFCOMM channel to the audio gateway (AT commands) */
typedef void BTHfpAtFn(void *opaque, const uint8_t *data, size_t len);
/* One SCO packet for the host (the microphone) */
typedef void BTHfpScoFn(void *opaque, const uint8_t *data, size_t len);

BTHfp *bt_hfp_new(BTHfpAtFn *at, BTHfpScoFn *sco, void *opaque, BTMic *mic);
void bt_hfp_free(BTHfp *h);

/* The RFCOMM channel opened (the HF starts the service level connection) */
void bt_hfp_connected(BTHfp *h);
void bt_hfp_disconnected(BTHfp *h);
void bt_hfp_at_recv(BTHfp *h, const uint8_t *data, size_t len);

/*
 * The audio gateway set up a synchronous link: @transparent for mSBC (else
 * CVSD as 16 bit linear PCM at 8 kHz).  Returns false to refuse it.
 */
bool bt_hfp_sco_connected(BTHfp *h, bool transparent);
void bt_hfp_sco_disconnected(BTHfp *h);
void bt_hfp_sco_recv(BTHfp *h, const uint8_t *data, size_t len);

/* Write what the speaker receives, decoded, to this (mono) WAV file */
void bt_hfp_set_wav(BTHfp *h, const char *path);
const char *bt_hfp_get_wav(BTHfp *h);

/* e.g. "SLC up, codec mSBC, SCO up: 1234 frames in, 1234 packets out" */
char *bt_hfp_status(BTHfp *h);

#endif
