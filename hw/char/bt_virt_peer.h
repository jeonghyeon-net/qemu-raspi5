/*
 * Virtual Bluetooth peer devices for the emulated BCM4345C0 controller
 *
 * These are the "far side" host stacks of the remote devices that the
 * emulated controller pretends to be connected to: a BR/EDR HID keyboard
 * (L2CAP signalling, SDP server, HIDP, RFCOMM), a BR/EDR speaker (A2DP
 * sink, AVRCP target), an LE peripheral and an LE HID mouse/keyboard (ATT/
 * GATT server, SMP responder).  The controller model owns the links and
 * hands complete L2CAP frames to and from these peers.
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_CHAR_BT_VIRT_PEER_H
#define HW_CHAR_BT_VIRT_PEER_H

typedef struct BTVirtPeer BTVirtPeer;

#include "bt_a2dp.h"

typedef enum BTVirtPeerKind {
    BT_PEER_HID_KEYBOARD,       /* BR/EDR */
    BT_PEER_LE_PERIPHERAL,      /* LE: battery/device information */
    BT_PEER_A2DP_SINK,          /* BR/EDR speaker */
    BT_PEER_LE_HID,             /* LE: HID over GATT mouse + keyboard */
} BTVirtPeerKind;

typedef struct BTVirtPeerOps {
    /* Send one complete L2CAP frame on channel @cid to the host */
    void (*send)(void *opaque, uint16_t cid, const uint8_t *data, size_t len);
    /* The peer wants the link gone (e.g. HID virtual cable unplug) */
    void (*disconnect)(void *opaque);
    /*
     * The peer wants to (re)connect to the host, like a bonded keyboard on
     * a key press.  Returns false if the host is not connectable.  On
     * success bt_virt_peer_connected() follows with @initiator set.
     */
    bool (*page_host)(void *opaque);
} BTVirtPeerOps;

BTVirtPeer *bt_virt_peer_new(BTVirtPeerKind kind, const uint8_t addr[6],
                             const char *name, const BTVirtPeerOps *ops,
                             void *opaque);
void bt_virt_peer_free(BTVirtPeer *p);

/* Link events (host_addr is the address the host used on this link) */
void bt_virt_peer_connected(BTVirtPeer *p, const uint8_t host_addr[6],
                            uint8_t host_addr_type, bool initiator);
void bt_virt_peer_disconnected(BTVirtPeer *p);
/* A link the peer initiated is authenticated and encrypted */
void bt_virt_peer_link_ready(BTVirtPeer *p);
void bt_virt_peer_recv(BTVirtPeer *p, uint16_t cid,
                       const uint8_t *data, size_t len);

/*
 * BR/EDR link key the device stores for @host_addr after Secure Simple
 * Pairing.  It is derived from both addresses so a bond survives QEMU
 * restarts as long as the guest keeps its key.
 */
void bt_virt_peer_link_key(BTVirtPeer *p, const uint8_t host_addr[6],
                           uint8_t key[16]);

/*
 * LE: the host started encryption with this key.  Returns false if the
 * device does not know the key (the controller then reports PIN or Key
 * Missing).  bt_virt_peer_le_encrypted() is called once the controller
 * has reported the encryption change to the host.
 *
 * Legacy pairing keys are derived from the addresses.  Secure Connections
 * keys come from an ECDH exchange, so the device has to remember them; as
 * QEMU itself may have been restarted since the pairing (the launcher does
 * that on a guest reboot), a device that has no key for the host adopts
 * the one the host presents, like a device with its bonds in flash would.
 */
bool bt_virt_peer_le_check_key(BTVirtPeer *p, const uint8_t rand[8],
                               uint16_t ediv, const uint8_t ltk[16]);
void bt_virt_peer_le_encrypted(BTVirtPeer *p);

/*
 * HID keyboard (classic or LE): type @text (C-style escapes \n \t \b \e
 * \\ allowed).  If the classic keyboard is not connected it pages the host
 * first, as a bonded keyboard does when a key is pressed.
 */
bool bt_virt_peer_hid_type(BTVirtPeer *p, const char *text, Error **errp);
bool bt_virt_peer_hid_connected(BTVirtPeer *p);

/* Serial port (RFCOMM channel 1 of the keyboard): send @text to the host */
bool bt_virt_peer_spp_send(BTVirtPeer *p, const char *text, Error **errp);

/* LE HID: mouse movement/buttons (bit 0 left, 1 right, 2 middle) */
bool bt_virt_peer_le_mouse(BTVirtPeer *p, int dx, int dy, int buttons,
                           int wheel, Error **errp);

/* The speaker's A2DP sink */
BTA2dpSink *bt_virt_peer_a2dp(BTVirtPeer *p);

/* LE peripherals: battery level (notifies the host if subscribed) */
void bt_virt_peer_set_battery(BTVirtPeer *p, uint8_t level);
uint8_t bt_virt_peer_get_battery(BTVirtPeer *p);

#endif
