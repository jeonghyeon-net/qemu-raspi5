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
#include "bt_hfp.h"

typedef enum BTVirtPeerKind {
    BT_PEER_HID_KEYBOARD,       /* BR/EDR */
    BT_PEER_LE_PERIPHERAL,      /* LE: battery/device information */
    BT_PEER_A2DP_SINK,          /* BR/EDR speaker */
    BT_PEER_LE_HID,             /* LE: HID over GATT mouse + keyboard */
} BTVirtPeerKind;

/* IO capabilities (the SMP / Secure Simple Pairing values) */
typedef enum BTIOCap {
    BT_IOCAP_DISPLAY_ONLY,
    BT_IOCAP_DISPLAY_YESNO,
    BT_IOCAP_KEYBOARD_ONLY,
    BT_IOCAP_NONE,
    BT_IOCAP_KEYBOARD_DISPLAY,
} BTIOCap;

/* What the device's "user" is asked during pairing */
typedef enum BTPairUI {
    BT_PAIR_UI_NONE,
    BT_PAIR_UI_CONFIRM,         /* numeric comparison: confirm passkey */
    BT_PAIR_UI_ENTRY,           /* type the passkey the host shows */
    BT_PAIR_UI_DISPLAY,         /* show passkey for the host to enter */
} BTPairUI;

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
    /* BR/EDR pairing: the device's user answered (see bt_virt_peer_pair_ui) */
    void (*pair_reply)(void *opaque, bool ok, uint32_t passkey);
    /* The bonds changed (to be saved) */
    void (*bonds_changed)(void *opaque);
    /* One packet on the synchronous (SCO/eSCO) link to the host */
    void (*sco_send)(void *opaque, const uint8_t *data, size_t len);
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
 * Bonds.  Without persistence the keys a device hands out are derived
 * from both addresses, so a bond survives QEMU restarts as long as the
 * guest keeps its key.  With persistence (a bond file) keys are random,
 * kept in bt_virt_peer_bonds_save() lines and unknown keys are refused,
 * as on a real device.
 */
void bt_virt_peer_set_persistent(BTVirtPeer *p, bool persistent);
/* One "ADDR key=value..." line per bond */
void bt_virt_peer_bonds_save(BTVirtPeer *p, GString *out);
bool bt_virt_peer_bond_load(BTVirtPeer *p, const char *line);
void bt_virt_peer_bonds_clear(BTVirtPeer *p);

/* BR/EDR: the link key for @host_addr; false if there is no bond */
bool bt_virt_peer_link_key(BTVirtPeer *p, const uint8_t host_addr[6],
                           uint8_t key[16]);
/* BR/EDR: Secure Simple Pairing with @host_addr succeeded: a new key */
void bt_virt_peer_new_link_key(BTVirtPeer *p, const uint8_t host_addr[6],
                               uint8_t key_type, uint8_t key[16]);

/*
 * Pairing user interface.  The controller (BR/EDR) or the SMP responder
 * (LE) sets what the device shows; bt_virt_peer_pair_answer() is the user
 * confirming (@ok) or entering @passkey.
 */
void bt_virt_peer_set_io_cap(BTVirtPeer *p, BTIOCap cap);
BTIOCap bt_virt_peer_io_cap(BTVirtPeer *p);
void bt_virt_peer_pair_show(BTVirtPeer *p, BTPairUI ui, uint32_t passkey);
BTPairUI bt_virt_peer_pair_ui(BTVirtPeer *p, uint32_t *passkey);
void bt_virt_peer_pair_answer(BTVirtPeer *p, bool ok, uint32_t passkey);

/*
 * LE: the host started encryption with this key.  Returns false if the
 * device does not know the key (the controller then reports PIN or Key
 * Missing).  bt_virt_peer_le_encrypted() is called once the controller
 * has reported the encryption change to the host.
 *
 * Without persistence, as QEMU itself may have been restarted since the
 * pairing (the launcher does that on a guest reboot), a device that has no
 * Secure Connections key for the host adopts the one the host presents.
 */
bool bt_virt_peer_le_check_key(BTVirtPeer *p, const uint8_t rand[8],
                               uint16_t ediv, const uint8_t ltk[16]);
void bt_virt_peer_le_encrypted(BTVirtPeer *p);

/*
 * LE Secure Connections out of band data (Core Vol 3 Part H 2.3.5.6.4),
 * in the byte order of SMP and the kernel's management interface.
 *
 * bt_virt_peer_le_oob_local() is the confirm value Cb = f4(PKb, PKb, rb, 0)
 * and the random rb the device would hand over out of band (an NFC tag,
 * say).  The first call makes the device's P-256 key pair, which its
 * pairings use from then on, so that the host can check it against Cb.
 *
 * bt_virt_peer_set_le_oob_remote() gives the device the host's Ca and ra
 * (NULL: forget them); it then says so in its Pairing Response and checks
 * the host's public key against Ca.  A pairing is out of band if either
 * side has the other's data.
 */
void bt_virt_peer_le_oob_local(BTVirtPeer *p, uint8_t confirm[16],
                               uint8_t rand[16]);
void bt_virt_peer_set_le_oob_remote(BTVirtPeer *p, const uint8_t confirm[16],
                                    const uint8_t rand[16]);
bool bt_virt_peer_le_oob_remote(BTVirtPeer *p, uint8_t confirm[16],
                                uint8_t rand[16]);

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

/* The speaker's A2DP sink, hands-free unit and microphone */
BTA2dpSink *bt_virt_peer_a2dp(BTVirtPeer *p);
BTHfp *bt_virt_peer_hfp(BTVirtPeer *p);
BTMic *bt_virt_peer_mic(BTVirtPeer *p);

/*
 * The host set up a synchronous link to the peer (@transparent: mSBC
 * air mode, else CVSD); false if the peer has no use for one
 */
bool bt_virt_peer_sco_connected(BTVirtPeer *p, bool transparent);
void bt_virt_peer_sco_disconnected(BTVirtPeer *p);
void bt_virt_peer_sco_recv(BTVirtPeer *p, const uint8_t *data, size_t len);

/*
 * LE: GAP Appearance (advertised and in GATT).  Desktop Bluetooth UIs
 * only offer devices BlueZ has an icon for, i.e. with a class of device
 * or an appearance in the phone, computer, display, media player, scanner
 * or HID categories; tags and sensors (like real ones) are not listed.
 */
uint16_t bt_virt_peer_appearance(BTVirtPeer *p);
void bt_virt_peer_set_appearance(BTVirtPeer *p, uint16_t appearance);

/* LE peripherals: battery level (notifies the host if subscribed) */
void bt_virt_peer_set_battery(BTVirtPeer *p, uint8_t level);
uint8_t bt_virt_peer_get_battery(BTVirtPeer *p);

#endif
