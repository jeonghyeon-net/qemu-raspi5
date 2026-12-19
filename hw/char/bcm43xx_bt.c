/*
 * Broadcom/Cypress BCM4345C0 Bluetooth controller (HCI over H4 UART)
 *
 * This is the Bluetooth half of the CYW43455 combo chip found on the
 * Raspberry Pi 3B+/4/5.  It is implemented as a character device backend
 * so that it can be plugged behind any UART model: the guest's hci_uart
 * (hci_bcm) driver talks H4 to it exactly as it would to the real chip.
 *
 * Emulated:
 *   - the Broadcom vendor init sequence used by btbcm/hci_bcm (baud rate,
 *     UART clock, verbose config, controller features, minidriver/patchram
 *     download and launch -- the .hcd patch is accepted and discarded);
 *   - a BR/EDR + LE controller that answers the Linux/BlueZ init sequence,
 *     with event masks, names, class etc. stored but otherwise ignored;
 *   - discovery: an HCI Inquiry reports the emulated BR/EDR peers (a
 *     keyboard and a speaker) and LE scanning the emulated advertisers (a
 *     beacon and a HID mouse), all with names, so that "bluetoothctl scan
 *     on" finds something;
 *   - ACL links to those virtual peers (see bt_virt_peer.c for their host
 *     stacks): Create Connection / LE Create Connection (also through the
 *     filter accept list), remote features/version, Secure Simple Pairing
 *     (Just Works, numeric comparison or passkey entry, depending on the
 *     peers' IO capability), link keys, authentication and encryption, LE
 *     encryption with the key the host got through SMP, ACL
 *     fragmentation/reassembly and host flow control;
 *   - synchronous (eSCO) links to the speaker's hands-free unit: Setup
 *     Synchronous Connection (CVSD or transparent air mode), SCO data over
 *     HCI unless the host routes SCO to the PCM pins (vendor command
 *     0xfc1c; by default SCO goes over HCI, which is what BlueZ/PipeWire
 *     need, as bthelper used to set on older Raspberry Pi OS).
 *
 * The air interface is not modelled: there is no real link-layer
 * encryption, the controller simply checks keys against what the virtual
 * peer would use.
 *
 * QOM properties (e.g. "qom-set /chardevs/bcm43455-bt hid-type hello\n"):
 *   hid-type       text typed on the virtual keyboard (when connected)
 *   hid-connected  whether the keyboard's HIDP channels are open
 *   spp-send       text sent from the keyboard's serial port (RFCOMM
 *                  channel 1, which otherwise echoes what it receives)
 *   battery-level  the LE peripheral's Battery Level (notified if subscribed)
 *   a2dp-audiodev  audiodev the speaker plays to (default: the default one)
 *   a2dp-wav       file the speaker also writes the decoded stream to
 *   a2dp-volume    the speaker's AVRCP absolute volume, 0..127
 *   a2dp-status    the speaker's stream state, codec, bitrate, frame count
 *   a2dp-codecs    the codecs it offers (default: all it decodes)
 *   a2dp-raw       file the speaker writes the received codec frames to
 *   mic            the headset's microphone: tone[:FREQ[:DBFS]], wav:FILE
 *   hfp-wav        file the hands-free unit writes what it receives to
 *   hfp-status     its service level connection, codec and audio link
 *   le-mouse       "dx dy [buttons [wheel]]": move/click the LE mouse
 *   le-type        text typed on the LE mouse's keyboard part
 *   le-hid-connected  whether the LE HID device reports are subscribed
 *   le-appearance  GAP Appearance of the LE peripheral
 *   io-cap         IO capability of the devices for pairing (default none:
 *                  Just Works), e.g. "display-yesno" or "keyboard=keyboard"
 *   pair-state     what a pairing device asks its user, e.g.
 *                  "mouse: confirm passkey 123456"
 *   pair-passkey   the passkey a pairing device shows
 *   pair-confirm   the device's user answers "yes" or "no"
 *   pair-passkey-entry  ...or types the passkey the host shows
 *   bond-file      file the devices keep their bonds in: then keys are
 *                  random and a key a device does not know is refused, as
 *                  on real devices (remove the device in the guest and pair
 *                  again); without it keys are derived from the addresses
 *   bonds          the bonds; "clear" forgets them all
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/main-loop.h"
#include "qemu/guest-random.h"
#include "qemu/cutils.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "qemu/bswap.h"
#include "crypto/aes.h"
#include "chardev/char.h"
#include "chardev/char-serial.h"
#include "qom/object.h"
#include "qapi/visitor.h"
#include "qapi/qapi-builtin-type-infos.h"
#include "hw/char/bcm43xx_bt.h"
#include "bt_virt_peer.h"
#include "bt_mic.h"
#include "trace.h"

#define H4_CMD      0x01
#define H4_ACL      0x02
#define H4_SCO      0x03
#define H4_EVT      0x04

#define EVT_INQUIRY_COMPLETE        0x01
#define EVT_CONN_COMPLETE           0x03
#define EVT_CONN_REQUEST            0x04
#define EVT_DISCONN_COMPLETE        0x05
#define EVT_AUTH_COMPLETE           0x06
#define EVT_REMOTE_NAME_REQ_COMPLETE 0x07
#define EVT_ENCRYPT_CHANGE          0x08
#define EVT_REMOTE_FEATURES         0x0b
#define EVT_REMOTE_VERSION          0x0c
#define EVT_CMD_COMPLETE            0x0e
#define EVT_CMD_STATUS              0x0f
#define EVT_HARDWARE_ERROR          0x10
#define EVT_ROLE_CHANGE             0x12
#define EVT_NUM_COMP_PKTS           0x13
#define EVT_MODE_CHANGE             0x14
#define EVT_LINK_KEY_REQ            0x17
#define EVT_LINK_KEY_NOTIFY         0x18
#define EVT_CLOCK_OFFSET            0x1c
#define EVT_PKT_TYPE_CHANGE         0x1d
#define EVT_INQUIRY_RESULT_RSSI     0x22
#define EVT_REMOTE_EXT_FEATURES     0x23
#define EVT_SYNC_CONN_COMPLETE      0x2c
#define EVT_EXT_INQUIRY_RESULT      0x2f
#define EVT_KEY_REFRESH_COMPLETE    0x30
#define EVT_IO_CAPA_REQUEST         0x31
#define EVT_IO_CAPA_REPLY           0x32
#define EVT_USER_CONFIRM_REQ        0x33
#define EVT_USER_PASSKEY_REQ        0x34
#define EVT_SIMPLE_PAIR_COMPLETE    0x36
#define EVT_USER_PASSKEY_NOTIFY     0x3b
#define EVT_LE_META                 0x3e
#define EVT_VENDOR                  0xff

#define LE_CONN_COMPLETE            0x01
#define LE_ADV_REPORT               0x02
#define LE_CONN_UPDATE_COMPLETE     0x03
#define LE_REMOTE_FEATURES          0x04

#define HCI_ERR_UNKNOWN_CMD         0x01
#define HCI_ERR_UNKNOWN_CONN        0x02
#define HCI_ERR_PAGE_TIMEOUT        0x04
#define HCI_ERR_AUTH_FAILURE        0x05
#define HCI_ERR_KEY_MISSING         0x06
#define HCI_ERR_ACL_EXISTS          0x0b
#define HCI_ERR_CMD_DISALLOWED      0x0c
#define HCI_ERR_REMOTE_USER_TERM    0x13
#define HCI_ERR_LOCAL_HOST_TERM     0x16
#define HCI_ERR_CONN_FAIL_EST       0x3e

/* ACL links to the virtual peers: one per peer, handle = base + index */
enum { PEER_KBD, PEER_LE, PEER_SPK, PEER_HOG, BT_NUM_PEERS };
#define CONN_HANDLE_BASE            0x0040
#define SCO_HANDLE_BASE             0x0080  /* the synchronous link, if any */

#define ACL_MTU_BREDR               1021
#define ACL_MTU_LE                  251

#define OGF(op)     ((op) >> 10)
#define OCF(op)     ((op) & 0x3ff)

/* Broadcom LMP sub-versions (see btbcm.c) */
#define BCM4345C0_SUBVER            0x6119
#define BCM4345C0_ROM_REV           0x0000
#define BCM4345C0_PATCH_REV         0x017e  /* "build 0382" */
/* The name the Raspberry Pi patch (BCM4345C0.hcd) gives the controller */
#define BCM4345C0_PATCH_NAME        "BCM43455 37.4MHz Raspberry Pi 3+-0190"

typedef struct BTPeerDesc {
    BTVirtPeerKind kind;
    bool le;
    const char *name;
    uint8_t addr[6];            /* LSB first; LE: static random */
    uint8_t cod[3];             /* BR/EDR class of device */
    uint8_t nuuids;
    uint16_t uuids[4];          /* advertised 16-bit service UUIDs */
} BTPeerDesc;

static const BTPeerDesc bt_peers[BT_NUM_PEERS] = {
    [PEER_KBD] = {
        BT_PEER_HID_KEYBOARD, false, "QEMU Virtual Keyboard",
        { 0x01, 0xee, 0xff, 0x54, 0x00, 0x52 },     /* 52:00:54:FF:EE:01 */
        { 0x40, 0x05, 0x00 }, 2, { 0x1124, 0x1200 }
    },
    [PEER_LE] = {
        BT_PEER_LE_PERIPHERAL, true, "QEMU Virtual Beacon",
        { 0x02, 0xee, 0xff, 0x54, 0x00, 0xd2 },     /* D2:00:54:FF:EE:02 */
        { 0 }, 2, { 0x180f, 0x180a }
    },
    [PEER_SPK] = {
        BT_PEER_A2DP_SINK, false, "QEMU Virtual Speaker",
        { 0x03, 0xee, 0xff, 0x54, 0x00, 0x52 },     /* 52:00:54:FF:EE:03 */
        { 0x04, 0x04, 0x24 }, 4, { 0x110b, 0x110c, 0x110e, 0x111e }
    },
    [PEER_HOG] = {
        BT_PEER_LE_HID, true, "QEMU LE Mouse",
        { 0x04, 0xee, 0xff, 0x54, 0x00, 0xd2 },     /* D2:00:54:FF:EE:04 */
        { 0 }, 2, { 0x1812, 0x180f }
    },
};

typedef struct BCM43xxBTChardev BCM43xxBTChardev;

typedef struct BTConn {
    BCM43xxBTChardev *s;
    int idx;
    bool up;
    bool encrypted;
    bool auth_pending;
    bool paging;                /* the peer paged the host */
    bool peer_auth;             /* ...and is authenticating the link */
    /* Secure Simple Pairing in progress */
    bool ssp_passkey_entry;     /* passkey entry, else numeric comparison */
    bool host_answered;
    bool peer_answered;
    uint32_t host_passkey;
    uint32_t peer_passkey;
    uint8_t ssp_key_type;
    QEMUTimer *page_timer;
    GByteArray *rx;             /* L2CAP frame reassembly */
    bool sco_up;                /* the synchronous link too */
} BTConn;

struct BCM43xxBTChardev {
    Chardev parent;

    GByteArray *in;     /* bytes written by the guest (H4 from host) */
    GByteArray *out;    /* bytes waiting to be delivered to the guest */
    QEMUBH *flush_bh;
    QEMUTimer *inquiry_timer;
    QEMUTimer *le_scan_timer;

    uint8_t bdaddr[6];
    char local_name[248];
    uint8_t class_of_dev[3];
    uint8_t scan_enable;
    uint8_t inquiry_mode;
    uint8_t le_scan_enable;
    uint8_t le_scan_filter_dup;
    bool le_scan_active;
    bool patch_ram_running;     /* between Download Minidriver and Launch */
    bool patched;
    unsigned le_reports;

    uint8_t random_addr[6];
    bool le_create_pending;
    uint8_t le_accept_list;     /* bitmap of LE peers in the list */
    char *bond_file;
    uint8_t sco_pcm[5];         /* SCO PCM Int Params; [0]: routing */
    BTVirtPeer *peers[BT_NUM_PEERS];
    BTConn conns[BT_NUM_PEERS];
};

OBJECT_DECLARE_SIMPLE_TYPE(BCM43xxBTChardev, CHARDEV_BCM43XX_BT)

/* LMP features page 0 as reported by a real BCM4345C0 */
static const uint8_t bt_lmp_features[8] = {
    0xbf, 0xfe, 0xcf, 0xfe, 0xdb, 0xff, 0x7b, 0x87
};

/* LE features: encryption, conn param request, ext reject, slave features */
static const uint8_t bt_le_features[8] = { 0x1f, 0x00, 0, 0, 0, 0, 0, 0 };

static const uint8_t bt_le_states[8] = {
    0xff, 0xff, 0xff, 0xff, 0xff, 0x03, 0x00, 0x00
};

/* Commands we claim in Read Local Supported Commands (octet, bit) */
static const uint8_t bt_supported_cmds[][2] = {
    { 0, 0 }, { 0, 1 }, { 0, 4 }, { 0, 5 }, { 0, 7 },     /* inquiry, conn */
    { 1, 0 }, { 1, 1 }, { 1, 2 }, { 1, 3 }, { 1, 4 }, { 1, 5 }, { 1, 7 },
    { 2, 0 }, { 2, 3 }, { 2, 4 }, { 2, 5 }, { 2, 6 }, { 2, 7 },
    { 3, 0 },
    { 4, 7 },
    { 5, 0 }, { 5, 1 }, { 5, 2 }, { 5, 3 }, { 5, 4 }, { 5, 6 }, { 5, 7 },
    { 6, 0 }, { 6, 5 }, { 6, 7 },
    { 7, 0 }, { 7, 1 }, { 7, 2 }, { 7, 3 }, { 7, 4 }, { 7, 5 }, { 7, 6 },
    { 7, 7 },
    { 8, 0 }, { 8, 1 }, { 8, 2 }, { 8, 3 }, { 8, 4 }, { 8, 5 },
    { 9, 0 }, { 9, 1 }, { 9, 2 }, { 9, 3 },
    { 10, 2 },
    { 11, 2 }, { 11, 3 }, { 11, 4 },
    { 12, 6 }, { 12, 7 },
    { 13, 0 }, { 13, 1 },
    { 14, 3 }, { 14, 5 }, { 14, 6 }, { 14, 7 },
    { 15, 1 }, { 15, 5 },
    { 16, 3 }, { 16, 4 }, { 16, 5 },                       /* sync conn */
    { 17, 0 }, { 17, 1 }, { 17, 5 }, { 17, 6 },
    { 18, 0 }, { 18, 7 },
    { 19, 0 }, { 19, 1 }, { 19, 2 }, { 19, 3 },
    { 20, 3 }, { 20, 4 },
    { 22, 2 },
    { 24, 5 }, { 24, 6 },
    { 25, 0 }, { 25, 1 }, { 25, 2 }, { 25, 4 }, { 25, 5 }, { 25, 6 },
    { 25, 7 },
    { 26, 0 }, { 26, 1 }, { 26, 2 }, { 26, 3 }, { 26, 4 }, { 26, 5 },
    { 26, 6 }, { 26, 7 },
    { 27, 0 }, { 27, 1 }, { 27, 2 }, { 27, 3 }, { 27, 6 }, { 27, 7 },
    { 28, 0 }, { 28, 1 }, { 28, 2 }, { 28, 3 },
};

static void bt_flush(void *opaque)
{
    BCM43xxBTChardev *s = opaque;
    Chardev *chr = CHARDEV(s);
    int n;

    while (s->out->len) {
        n = qemu_chr_be_can_write(chr);
        if (n <= 0) {
            return;     /* resumed from chr_accept_input */
        }
        n = MIN(n, s->out->len);
        qemu_chr_be_write(chr, s->out->data, n);
        g_byte_array_remove_range(s->out, 0, n);
    }
}

static void bt_send_event(BCM43xxBTChardev *s, uint8_t evt,
                          const void *params, size_t len)
{
    uint8_t hdr[3] = { H4_EVT, evt, len };

    assert(len < 256);
    g_byte_array_append(s->out, hdr, sizeof(hdr));
    g_byte_array_append(s->out, params, len);
    qemu_bh_schedule(s->flush_bh);
}

static void bt_cmd_complete(BCM43xxBTChardev *s, uint16_t op,
                            const void *ret, size_t len)
{
    uint8_t buf[256];

    buf[0] = 1;             /* Num_HCI_Command_Packets */
    stw_le_p(&buf[1], op);
    memcpy(&buf[3], ret, len);
    bt_send_event(s, EVT_CMD_COMPLETE, buf, len + 3);
}

static void bt_cmd_status(BCM43xxBTChardev *s, uint16_t op, uint8_t status)
{
    uint8_t buf[4];

    buf[0] = status;
    buf[1] = 1;
    stw_le_p(&buf[2], op);
    bt_send_event(s, EVT_CMD_STATUS, buf, sizeof(buf));
}

static void bt_le_meta(BCM43xxBTChardev *s, const void *data, size_t len)
{
    bt_send_event(s, EVT_LE_META, data, len);
}

/* EIR / AD structure helpers */
static size_t ad_put(uint8_t *p, uint8_t type, const void *data, size_t len)
{
    p[0] = len + 1;
    p[1] = type;
    memcpy(&p[2], data, len);
    return len + 2;
}

static void bt_inquiry_done(void *opaque)
{
    BCM43xxBTChardev *s = opaque;
    uint8_t status = 0;

    bt_send_event(s, EVT_INQUIRY_COMPLETE, &status, 1);
}

/* 16-bit UUID list AD/EIR structure */
static size_t ad_put_uuids(uint8_t *p, const BTPeerDesc *d)
{
    uint8_t u[6];
    int i;

    for (i = 0; i < d->nuuids; i++) {
        stw_le_p(&u[2 * i], d->uuids[i]);
    }
    return ad_put(p, 0x03, u, 2 * d->nuuids);
}

static void bt_report_inquiry_peer(BCM43xxBTChardev *s, const BTPeerDesc *d)
{
    uint8_t ev[255] = { 0 };
    uint8_t *p = ev;

    *p++ = 1;                                   /* num responses */
    memcpy(p, d->addr, 6); p += 6;
    *p++ = 0x01;                                /* page scan rep mode R1 */
    *p++ = 0x00;                                /* reserved */
    memcpy(p, d->cod, 3); p += 3;
    stw_le_p(p, 0x8000 | 0x1234); p += 2;       /* clock offset */
    *p++ = (uint8_t)-52;                        /* RSSI */
    if (s->inquiry_mode == 2) {
        size_t n = 0;

        n += ad_put(p + n, 0x09, d->name, strlen(d->name));
        n += ad_put_uuids(p + n, d);
        bt_send_event(s, EVT_EXT_INQUIRY_RESULT, ev, 15 + 240);
    } else {
        bt_send_event(s, EVT_INQUIRY_RESULT_RSSI, ev, p - ev);
    }
}

static void bt_le_adv_report(BCM43xxBTChardev *s, const BTPeerDesc *d,
                             uint8_t type, const uint8_t *ad, size_t adlen)
{
    uint8_t ev[64];
    uint8_t *p = ev;

    *p++ = LE_ADV_REPORT;
    *p++ = 1;                       /* num reports */
    *p++ = type;
    *p++ = 0x01;                    /* random address */
    memcpy(p, d->addr, 6); p += 6;
    *p++ = adlen;
    memcpy(p, ad, adlen); p += adlen;
    *p++ = (uint8_t)(-60 - (s->le_reports & 7));
    bt_le_meta(s, ev, p - ev);
}

static void bt_le_scan_tick(void *opaque)
{
    BCM43xxBTChardev *s = opaque;
    uint8_t flags = 0x06;   /* LE General Discoverable, BR/EDR not supported */
    int8_t txpower = 4;
    uint8_t ad[31], v[2];
    size_t adlen;
    int i;

    if (!s->le_scan_enable) {
        return;
    }
    for (i = 0; i < BT_NUM_PEERS; i++) {
        const BTPeerDesc *d = &bt_peers[i];

        if (!d->le || s->conns[i].up) {
            continue;               /* a connected peripheral stops */
        }
        adlen = ad_put(ad, 0x01, &flags, 1);
        adlen += ad_put(ad + adlen, 0x09, d->name, strlen(d->name));
        if (bt_virt_peer_appearance(s->peers[i])) {
            stw_le_p(v, bt_virt_peer_appearance(s->peers[i]));
            adlen += ad_put(ad + adlen, 0x19, v, 2);
        }
        bt_le_adv_report(s, d, 0x00, ad, adlen);        /* ADV_IND */
        if (s->le_scan_active) {
            /*
             * Active scanning: the scan request gets a response.  Linux
             * holds back a connectable report until it arrives.
             */
            adlen = ad_put_uuids(ad, d);
            adlen += ad_put(ad + adlen, 0x0a, &txpower, 1);
            bt_le_adv_report(s, d, 0x04, ad, adlen);    /* SCAN_RSP */
        }
    }
    s->le_reports++;

    timer_mod(s->le_scan_timer,
              qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 300);
}


/* ------------------------------------------------------------------ */
/* ACL links to the virtual peers                                     */

static BTConn *bt_conn_by_handle(BCM43xxBTChardev *s, uint16_t handle)
{
    int i = handle - CONN_HANDLE_BASE;

    if (i < 0 || i >= BT_NUM_PEERS || !s->conns[i].up) {
        return NULL;
    }
    return &s->conns[i];
}

/* Index of the BR/EDR or LE peer with this address, or -1 */
static int bt_peer_find(const uint8_t *addr, bool le)
{
    int i;

    for (i = 0; i < BT_NUM_PEERS; i++) {
        if (bt_peers[i].le == le && !memcmp(addr, bt_peers[i].addr, 6)) {
            return i;
        }
    }
    return -1;
}

static BTConn *bt_conn_by_bdaddr(BCM43xxBTChardev *s, const uint8_t *addr)
{
    int i = bt_peer_find(addr, false);

    return i >= 0 && s->conns[i].up ? &s->conns[i] : NULL;
}

static uint16_t bt_conn_handle(BTConn *c)
{
    return CONN_HANDLE_BASE + c->idx;
}

static void bt_num_completed(BCM43xxBTChardev *s, uint16_t handle)
{
    uint8_t ev[5] = { 1 };

    stw_le_p(&ev[1], handle);
    stw_le_p(&ev[3], 1);
    bt_send_event(s, EVT_NUM_COMP_PKTS, ev, sizeof(ev));
}

/* Peer -> host: one L2CAP frame, fragmented into ACL packets */
static void bt_peer_send(void *opaque, uint16_t cid, const uint8_t *data,
                         size_t len)
{
    BTConn *c = opaque;
    BCM43xxBTChardev *s = c->s;
    size_t mtu = bt_peers[c->idx].le ? ACL_MTU_LE : ACL_MTU_BREDR;
    g_autofree uint8_t *frame = g_malloc(len + 4);
    size_t off = 0, total = len + 4;
    uint16_t pb = 0x2000;       /* first automatically flushable */

    if (!c->up) {
        return;
    }
    stw_le_p(&frame[0], len);
    stw_le_p(&frame[2], cid);
    memcpy(&frame[4], data, len);
    while (off < total) {
        size_t n = MIN(total - off, mtu);
        uint8_t hdr[5] = { H4_ACL };

        stw_le_p(&hdr[1], bt_conn_handle(c) | pb);
        stw_le_p(&hdr[3], n);
        g_byte_array_append(s->out, hdr, sizeof(hdr));
        g_byte_array_append(s->out, frame + off, n);
        off += n;
        pb = 0x1000;            /* continuation */
    }
    trace_bcm43xx_bt_acl(bt_conn_handle(c), 0, total);
    qemu_bh_schedule(s->flush_bh);
}

/* ---- synchronous links (the hands-free unit's audio) ---- */

#define SCO_ROUTE_HCI               0x01

static uint16_t bt_sco_handle(BTConn *c)
{
    return SCO_HANDLE_BASE + c->idx;
}

static BTConn *bt_sco_by_handle(BCM43xxBTChardev *s, uint16_t handle)
{
    int i = handle - SCO_HANDLE_BASE;

    if (i < 0 || i >= BT_NUM_PEERS || !s->conns[i].sco_up) {
        return NULL;
    }
    return &s->conns[i];
}

static void bt_sco_down(BCM43xxBTChardev *s, BTConn *c, uint8_t reason,
                        bool notify)
{
    uint8_t ev[4] = { 0 };

    if (!c->sco_up) {
        return;
    }
    trace_bcm43xx_bt_sco(bt_sco_handle(c), 0, 0);
    c->sco_up = false;
    bt_virt_peer_sco_disconnected(s->peers[c->idx]);
    if (notify) {
        stw_le_p(&ev[1], bt_sco_handle(c));
        ev[3] = reason;
        bt_send_event(s, EVT_DISCONN_COMPLETE, ev, sizeof(ev));
    }
}

/* Setup Synchronous Connection on the ACL link @c */
static void bt_sco_setup(BCM43xxBTChardev *s, BTConn *c, uint16_t voice)
{
    bool transparent = (voice & 0x0003) == 0x0003;
    uint8_t ev[17] = { 0 };

    memcpy(&ev[3], bt_peers[c->idx].addr, 6);
    ev[9] = 0x02;                       /* eSCO */
    if (!bt_virt_peer_sco_connected(s->peers[c->idx], transparent)) {
        ev[0] = 0x1a;                   /* unsupported remote feature */
        bt_send_event(s, EVT_SYNC_CONN_COMPLETE, ev, sizeof(ev));
        return;
    }
    c->sco_up = true;
    trace_bcm43xx_bt_sco(bt_sco_handle(c), 1, transparent);
    stw_le_p(&ev[1], bt_sco_handle(c));
    if (transparent) {                  /* T2: 2-EV3, 7.5 ms */
        ev[10] = 12;
        ev[11] = 2;
        stw_le_p(&ev[12], 60);
        stw_le_p(&ev[14], 60);
        ev[16] = 0x03;                  /* transparent */
    } else {                            /* S3: 2-EV3, 3.75 ms */
        ev[10] = 6;
        ev[11] = 2;
        stw_le_p(&ev[12], 30);
        stw_le_p(&ev[14], 30);
        ev[16] = 0x02;                  /* CVSD */
    }
    bt_send_event(s, EVT_SYNC_CONN_COMPLETE, ev, sizeof(ev));
}

/* Peer -> host: SCO data, if SCO is routed over HCI */
static void bt_peer_sco_send(void *opaque, const uint8_t *data, size_t len)
{
    BTConn *c = opaque;
    BCM43xxBTChardev *s = c->s;
    uint8_t hdr[4] = { H4_SCO };

    if (!c->sco_up || s->sco_pcm[0] != SCO_ROUTE_HCI || len > 255) {
        return;
    }
    stw_le_p(&hdr[1], bt_sco_handle(c));
    hdr[3] = len;
    g_byte_array_append(s->out, hdr, sizeof(hdr));
    g_byte_array_append(s->out, data, len);
    qemu_bh_schedule(s->flush_bh);
}

/* Host -> peer SCO data (no flow control: nothing completes) */
static void bt_handle_sco(BCM43xxBTChardev *s, const uint8_t *pkt)
{
    BTConn *c = bt_sco_by_handle(s, lduw_le_p(pkt) & 0x0fff);

    if (c && s->sco_pcm[0] == SCO_ROUTE_HCI) {
        bt_virt_peer_sco_recv(s->peers[c->idx], pkt + 3, pkt[2]);
    }
}

static void bt_conn_down(BCM43xxBTChardev *s, BTConn *c, uint8_t reason,
                         bool notify)
{
    uint8_t ev[4] = { 0 };

    if (!c->up) {
        return;
    }
    bt_sco_down(s, c, reason, notify);
    trace_bcm43xx_bt_conn(bt_conn_handle(c), c->idx, 0, reason);
    c->up = false;
    c->encrypted = false;
    c->auth_pending = false;
    c->peer_auth = false;
    g_byte_array_set_size(c->rx, 0);
    bt_virt_peer_disconnected(s->peers[c->idx]);
    if (notify) {
        stw_le_p(&ev[1], bt_conn_handle(c));
        ev[3] = reason;
        bt_send_event(s, EVT_DISCONN_COMPLETE, ev, sizeof(ev));
    }
}

static void bt_peer_disconnect(void *opaque)
{
    BTConn *c = opaque;

    bt_conn_down(c->s, c, HCI_ERR_REMOTE_USER_TERM, true);
}

/* The host did not answer the peer's Connection Request */
static void bt_page_timeout(void *opaque)
{
    BTConn *c = opaque;

    if (c->paging) {
        c->paging = false;
        bt_virt_peer_disconnected(c->s->peers[c->idx]);
    }
}

/* Keyboard -> host: Connection Request (host accepts or rejects it) */
static bool bt_peer_page_host(void *opaque)
{
    BTConn *c = opaque;
    BCM43xxBTChardev *s = c->s;
    uint8_t ev[10];

    if (c->up || c->paging) {
        return true;
    }
    if (bt_peers[c->idx].le || !(s->scan_enable & 0x02)) {
        return false;                   /* page scan disabled */
    }
    c->paging = true;
    timer_mod(c->page_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 5000);
    memcpy(ev, bt_peers[c->idx].addr, 6);
    memcpy(&ev[6], bt_peers[c->idx].cod, 3);
    ev[9] = 0x01;                       /* ACL */
    bt_send_event(s, EVT_CONN_REQUEST, ev, sizeof(ev));
    return true;
}

static void bt_conn_up(BCM43xxBTChardev *s, BTConn *c,
                       const uint8_t *host_addr, uint8_t host_addr_type,
                       bool peer_initiated);

static void bt_ssp_done(BCM43xxBTChardev *s, BTConn *c, uint8_t status);
static void bt_ssp_check(BCM43xxBTChardev *s, BTConn *c);

/* The device's user answered during Secure Simple Pairing */
static void bt_peer_pair_reply(void *opaque, bool ok, uint32_t passkey)
{
    BTConn *c = opaque;

    if (!c->up || !c->auth_pending) {
        return;
    }
    if (!ok) {
        bt_ssp_done(c->s, c, HCI_ERR_AUTH_FAILURE);
        return;
    }
    c->peer_answered = true;
    c->peer_passkey = passkey;
    bt_ssp_check(c->s, c);
}

static void bt_bonds_save(BCM43xxBTChardev *s)
{
    g_autoptr(GString) out = g_string_new("");
    g_autoptr(GError) err = NULL;
    int i;

    for (i = 0; i < BT_NUM_PEERS; i++) {
        bt_virt_peer_bonds_save(s->peers[i], out);
    }
    if (s->bond_file &&
        !g_file_set_contents(s->bond_file, out->str, out->len, &err)) {
        warn_report("bcm43xx-bt: cannot save bonds: %s", err->message);
    }
}

static void bt_peer_bonds_changed(void *opaque)
{
    BTConn *c = opaque;

    bt_bonds_save(c->s);
}

static const BTVirtPeerOps bt_peer_ops = {
    .send = bt_peer_send,
    .disconnect = bt_peer_disconnect,
    .page_host = bt_peer_page_host,
    .pair_reply = bt_peer_pair_reply,
    .bonds_changed = bt_peer_bonds_changed,
    .sco_send = bt_peer_sco_send,
};

static void bt_conn_up(BCM43xxBTChardev *s, BTConn *c,
                       const uint8_t *host_addr, uint8_t host_addr_type,
                       bool peer_initiated)
{
    c->up = true;
    c->encrypted = false;
    c->auth_pending = false;
    g_byte_array_set_size(c->rx, 0);
    trace_bcm43xx_bt_conn(bt_conn_handle(c), c->idx, 1, 0);
    c->paging = false;
    timer_del(c->page_timer);
    bt_virt_peer_connected(s->peers[c->idx], host_addr, host_addr_type,
                           peer_initiated);
}

/* Host -> peer ACL data */
static void bt_handle_acl(BCM43xxBTChardev *s, const uint8_t *pkt)
{
    uint16_t hf = lduw_le_p(pkt), len = lduw_le_p(pkt + 2);
    uint16_t handle = hf & 0x0fff;
    uint8_t pb = (hf >> 12) & 3;
    BTConn *c = bt_conn_by_handle(s, handle);
    uint16_t l2len;

    trace_bcm43xx_bt_acl(handle, 1, len);
    if (!c) {
        return;
    }
    if (pb == 0x01) {
        if (!c->rx->len) {
            goto done;          /* continuation without start */
        }
    } else {
        g_byte_array_set_size(c->rx, 0);
    }
    g_byte_array_append(c->rx, pkt + 4, len);
    if (c->rx->len >= 4) {
        l2len = lduw_le_p(c->rx->data);
        if (c->rx->len >= l2len + 4) {
            g_autoptr(GByteArray) f = c->rx;

            /* the peer may answer (or even disconnect) synchronously */
            c->rx = g_byte_array_new();
            bt_virt_peer_recv(s->peers[c->idx], lduw_le_p(f->data + 2),
                              f->data + 4, l2len);
        }
    }
done:
    bt_num_completed(s, handle);
}

static void bt_conn_event(BCM43xxBTChardev *s, uint8_t evt, BTConn *c,
                          uint8_t status, const void *extra, size_t len)
{
    uint8_t ev[32];

    ev[0] = status;
    stw_le_p(&ev[1], bt_conn_handle(c));
    memcpy(&ev[3], extra, len);
    bt_send_event(s, evt, ev, len + 3);
}

static void bt_conn_bdaddr_event(BCM43xxBTChardev *s, BTConn *c, uint8_t evt,
                                 const void *extra, size_t len)
{
    uint8_t ev[32];

    memcpy(ev, bt_peers[c->idx].addr, 6);
    memcpy(&ev[6], extra, len);
    bt_send_event(s, evt, ev, len + 6);
}

/* Secure Simple Pairing finished (successfully or not) */
static void bt_ssp_done(BCM43xxBTChardev *s, BTConn *c, uint8_t status)
{
    uint8_t ev[23];

    ev[0] = status;
    memcpy(&ev[1], bt_peers[c->idx].addr, 6);
    bt_send_event(s, EVT_SIMPLE_PAIR_COMPLETE, ev, 7);
    bt_virt_peer_pair_show(s->peers[c->idx], BT_PAIR_UI_NONE, 0);
    if (!status) {
        memcpy(ev, bt_peers[c->idx].addr, 6);
        bt_virt_peer_new_link_key(s->peers[c->idx], s->bdaddr,
                                  c->ssp_key_type, &ev[6]);
        ev[22] = c->ssp_key_type;
        bt_send_event(s, EVT_LINK_KEY_NOTIFY, ev, 23);
    }
    c->auth_pending = false;
    bt_conn_event(s, EVT_AUTH_COMPLETE, c, status, NULL, 0);
}

/* Both users have answered: done */
static void bt_ssp_check(BCM43xxBTChardev *s, BTConn *c)
{
    if (c->host_answered && c->peer_answered) {
        bt_ssp_done(s, c, !c->ssp_passkey_entry ||
                    c->host_passkey == c->peer_passkey ? 0 :
                    HCI_ERR_AUTH_FAILURE);
    }
}

/*
 * The host's IO Capability Request Reply: answer with the device's and
 * pick the association model (Core Vol 3 Part C 5.2.2.6)
 */
static void bt_ssp_start(BCM43xxBTChardev *s, BTConn *c, uint8_t hcap,
                         uint8_t hauth)
{
    BTVirtPeer *vp = s->peers[c->idx];
    uint8_t pcap = bt_virt_peer_io_cap(vp);
    uint32_t passkey = g_random_int_range(0, 1000000);
    uint8_t capa[3], ev[4];

    if (pcap == BT_IOCAP_KEYBOARD_DISPLAY) {
        pcap = BT_IOCAP_DISPLAY_YESNO;  /* no such thing in BR/EDR */
    }
    capa[0] = pcap;
    capa[1] = 0x00;                     /* no OOB data */
    capa[2] = 0x04 | (pcap != BT_IOCAP_NONE);   /* general bonding, MITM */
    bt_conn_bdaddr_event(s, c, EVT_IO_CAPA_REPLY, capa, 3);

    c->host_answered = c->peer_answered = false;
    c->host_passkey = c->peer_passkey = 0;
    c->ssp_passkey_entry = false;
    c->ssp_key_type = 0x04;             /* unauthenticated P-192 */
    stl_le_p(ev, passkey);
    if (!((hauth | capa[2]) & 1) || hcap >= BT_IOCAP_NONE ||
        pcap == BT_IOCAP_NONE) {
        c->peer_answered = true;        /* Just Works */
        bt_conn_bdaddr_event(s, c, EVT_USER_CONFIRM_REQ, ev, 4);
    } else if (hcap == BT_IOCAP_KEYBOARD_ONLY ||
               pcap == BT_IOCAP_KEYBOARD_ONLY) {
        c->ssp_passkey_entry = true;
        c->ssp_key_type = 0x05;         /* authenticated P-192 */
        if (pcap == BT_IOCAP_KEYBOARD_ONLY) {
            bt_virt_peer_pair_show(vp, BT_PAIR_UI_ENTRY, 0);
        } else {
            bt_virt_peer_pair_show(vp, BT_PAIR_UI_DISPLAY, passkey);
            c->peer_answered = true;
            c->peer_passkey = passkey;
        }
        if (hcap == BT_IOCAP_KEYBOARD_ONLY) {
            bt_send_event(s, EVT_USER_PASSKEY_REQ, bt_peers[c->idx].addr, 6);
        } else {
            bt_conn_bdaddr_event(s, c, EVT_USER_PASSKEY_NOTIFY, ev, 4);
            c->host_answered = true;
            c->host_passkey = passkey;
        }
    } else {                            /* numeric comparison */
        if (pcap == BT_IOCAP_DISPLAY_YESNO) {
            bt_virt_peer_pair_show(vp, BT_PAIR_UI_CONFIRM, passkey);
            if (hcap == BT_IOCAP_DISPLAY_YESNO) {
                c->ssp_key_type = 0x05;
            }
        } else {
            bt_virt_peer_pair_show(vp, BT_PAIR_UI_DISPLAY, passkey);
            c->peer_answered = true;
        }
        bt_conn_bdaddr_event(s, c, EVT_USER_CONFIRM_REQ, ev, 4);
    }
}

static void bt_le_conn_complete(BCM43xxBTChardev *s, int idx,
                                const uint8_t *cp)
{
    BTConn *c = &s->conns[idx];
    uint8_t ev[19] = { LE_CONN_COMPLETE };
    uint8_t own_type = cp[12] & 1;

    s->le_create_pending = false;
    bt_conn_up(s, c, own_type ? s->random_addr : s->bdaddr, own_type, false);
    ev[1] = 0;
    stw_le_p(&ev[2], bt_conn_handle(c));
    ev[4] = 0x00;                       /* central */
    ev[5] = 0x01;                       /* random (static) */
    memcpy(&ev[6], bt_peers[idx].addr, 6);
    stw_le_p(&ev[12], MAX(lduw_le_p(cp + 13), 6));  /* interval */
    stw_le_p(&ev[14], lduw_le_p(cp + 17));          /* latency */
    stw_le_p(&ev[16], lduw_le_p(cp + 19));          /* timeout */
    ev[18] = 0x00;
    bt_le_meta(s, ev, sizeof(ev));
}

/* Link-related HCI commands; returns false if @op is not one of them */
static bool bt_handle_link_cmd(BCM43xxBTChardev *s, uint16_t op,
                               const uint8_t *p, uint8_t plen)
{
    uint8_t r[32] = { 0 };
    BTConn *c = NULL;
    uint16_t handle = plen >= 2 ? lduw_le_p(p) & 0x0fff : 0xffff;
    int idx;

    switch (op) {
    case 0x0405: /* Create Connection */
        idx = bt_peer_find(p, false);
        if (idx < 0) {
            bt_cmd_status(s, op, 0);
            r[0] = HCI_ERR_PAGE_TIMEOUT;
            memcpy(&r[3], p, 6);
            r[9] = 0x01;
            bt_send_event(s, EVT_CONN_COMPLETE, r, 11);
            return true;
        }
        c = &s->conns[idx];
        if (c->up) {
            bt_cmd_status(s, op, HCI_ERR_ACL_EXISTS);
            return true;
        }
        bt_cmd_status(s, op, 0);
        bt_conn_up(s, c, s->bdaddr, 0, false);
        r[0] = 0;
        stw_le_p(&r[1], bt_conn_handle(c));
        memcpy(&r[3], p, 6);
        r[9] = 0x01;                    /* ACL */
        r[10] = 0x00;                   /* not encrypted */
        bt_send_event(s, EVT_CONN_COMPLETE, r, 11);
        return true;

    case 0x0409: /* Accept Connection Request */
    case 0x040a: /* Reject Connection Request */
        idx = plen >= 7 ? bt_peer_find(p, false) : -1;
        c = idx >= 0 ? &s->conns[idx] : NULL;
        if (!c || !c->paging) {
            bt_cmd_status(s, op, HCI_ERR_UNKNOWN_CONN);
            return true;
        }
        bt_cmd_status(s, op, 0);
        if (op == 0x040a) {
            c->paging = false;
            timer_del(c->page_timer);
            r[0] = p[6] ?: HCI_ERR_CONN_FAIL_EST;
            memcpy(&r[3], p, 6);
            r[9] = 0x01;
            bt_send_event(s, EVT_CONN_COMPLETE, r, 11);
            bt_virt_peer_disconnected(s->peers[idx]);
            return true;
        }
        if (p[6] == 0x00) {             /* host becomes central */
            r[0] = 0;
            memcpy(&r[1], p, 6);
            r[7] = 0x00;
            bt_send_event(s, EVT_ROLE_CHANGE, r, 8);
        }
        r[0] = 0;
        stw_le_p(&r[1], bt_conn_handle(c));
        memcpy(&r[3], p, 6);
        r[9] = 0x01;
        r[10] = 0x00;
        bt_send_event(s, EVT_CONN_COMPLETE, r, 11);
        bt_conn_up(s, c, s->bdaddr, 0, true);
        /*
         * The keyboard authenticates and encrypts the link before it opens
         * its HIDP channels (Linux refuses them on an unencrypted SSP link)
         */
        c->auth_pending = true;
        c->peer_auth = true;
        bt_send_event(s, EVT_LINK_KEY_REQ, bt_peers[idx].addr, 6);
        return true;

    case 0x0406: /* Disconnect */
        c = bt_sco_by_handle(s, handle);
        if (c) {
            bt_cmd_status(s, op, 0);
            bt_sco_down(s, c, HCI_ERR_LOCAL_HOST_TERM, true);
            return true;
        }
        c = bt_conn_by_handle(s, handle);
        bt_cmd_status(s, op, c ? 0 : HCI_ERR_UNKNOWN_CONN);
        if (c) {
            bt_conn_down(s, c, HCI_ERR_LOCAL_HOST_TERM, true);
        }
        return true;

    case 0x0428: /* Setup Synchronous Connection */
        c = plen >= 17 ? bt_conn_by_handle(s, handle) : NULL;
        if (!c) {
            bt_cmd_status(s, op, HCI_ERR_UNKNOWN_CONN);
        } else if (c->sco_up) {
            bt_cmd_status(s, op, HCI_ERR_ACL_EXISTS);
        } else {
            bt_cmd_status(s, op, 0);
            bt_sco_setup(s, c, lduw_le_p(&p[12]));
        }
        return true;

    case 0x0411: /* Authentication Requested */
        c = bt_conn_by_handle(s, handle);
        if (!c || bt_peers[c->idx].le) {
            bt_cmd_status(s, op, HCI_ERR_UNKNOWN_CONN);
            return true;
        }
        bt_cmd_status(s, op, 0);
        c->auth_pending = true;
        bt_send_event(s, EVT_LINK_KEY_REQ, bt_peers[c->idx].addr, 6);
        return true;

    case 0x040b: /* Link Key Request Reply */
    case 0x040c: /* Link Key Request Negative Reply */
    case 0x042b: /* IO Capability Request Reply */
    case 0x042c: /* User Confirmation Request Reply */
    case 0x042d: /* User Confirmation Request Negative Reply */
    case 0x042e: /* User Passkey Request Reply */
    case 0x042f: /* User Passkey Request Negative Reply */
    case 0x0434: /* IO Capability Request Negative Reply */
    case 0x040d: /* PIN Code Request Reply */
    case 0x040e: /* PIN Code Request Negative Reply */
        c = plen >= 6 ? bt_conn_by_bdaddr(s, p) : NULL;
        memcpy(&r[1], p, 6);
        bt_cmd_complete(s, op, r, 7);
        if (!c || !c->auth_pending) {
            return true;
        }
        if (c->peer_auth) {
            /* our side's authentication: the host only answers */
            uint8_t key[16];
            bool known;

            known = bt_virt_peer_link_key(s->peers[c->idx], s->bdaddr, key);
            c->auth_pending = false;
            c->peer_auth = false;
            if (op != 0x040b || !known || memcmp(key, p + 6, 16)) {
                bt_conn_down(s, c, op == 0x040b ? HCI_ERR_AUTH_FAILURE :
                             HCI_ERR_KEY_MISSING, true);
                return true;
            }
            c->encrypted = true;
            r[0] = 1;
            bt_conn_event(s, EVT_ENCRYPT_CHANGE, c, 0, r, 1);
            bt_virt_peer_link_ready(s->peers[c->idx]);
        } else if (op == 0x040b) {
            uint8_t key[16];
            bool known;

            known = bt_virt_peer_link_key(s->peers[c->idx], s->bdaddr, key);
            c->auth_pending = false;
            bt_conn_event(s, EVT_AUTH_COMPLETE, c,
                          !known || memcmp(key, p + 6, 16) ?
                          HCI_ERR_KEY_MISSING : 0, NULL, 0);
        } else if (op == 0x040c) {
            bt_send_event(s, EVT_IO_CAPA_REQUEST, bt_peers[c->idx].addr, 6);
        } else if (op == 0x042b && plen >= 9) {
            bt_ssp_start(s, c, p[6], p[8]);
        } else if (op == 0x042c || (op == 0x042e && plen >= 10)) {
            c->host_answered = true;
            c->host_passkey = op == 0x042e ? ldl_le_p(p + 6) : 0;
            bt_ssp_check(s, c);
        } else {
            bt_ssp_done(s, c, HCI_ERR_AUTH_FAILURE);
        }
        return true;

    case 0x0413: /* Set Connection Encryption */
        c = bt_conn_by_handle(s, handle);
        if (!c || bt_peers[c->idx].le) {
            bt_cmd_status(s, op, HCI_ERR_UNKNOWN_CONN);
            return true;
        }
        bt_cmd_status(s, op, 0);
        c->encrypted = p[2];
        r[0] = c->encrypted;
        bt_conn_event(s, EVT_ENCRYPT_CHANGE, c, 0, r, 1);
        return true;

    case 0x040f: /* Change Connection Packet Type */
    case 0x041b: /* Read Remote Supported Features */
    case 0x041c: /* Read Remote Extended Features */
    case 0x041d: /* Read Remote Version Information */
    case 0x041f: /* Read Clock Offset */
    case 0x0803: /* Sniff Mode */
    case 0x0804: /* Exit Sniff Mode */
    case 0x2013: /* LE Connection Update */
    case 0x2016: /* LE Read Remote Features */
        c = bt_conn_by_handle(s, handle);
        if (!c) {
            bt_cmd_status(s, op, HCI_ERR_UNKNOWN_CONN);
            return true;
        }
        bt_cmd_status(s, op, 0);
        switch (op) {
        case 0x040f:
            bt_conn_event(s, EVT_PKT_TYPE_CHANGE, c, 0, p + 2, 2);
            break;
        case 0x041b:
            bt_conn_event(s, EVT_REMOTE_FEATURES, c, 0, bt_lmp_features, 8);
            break;
        case 0x041c:
            r[0] = p[2];
            r[1] = 1;
            if (p[2] == 0) {
                memcpy(&r[2], bt_lmp_features, 8);
            } else if (p[2] == 1) {
                r[2] = 0x01;            /* Secure Simple Pairing (host) */
            }
            bt_conn_event(s, EVT_REMOTE_EXT_FEATURES, c, 0, r, 10);
            break;
        case 0x041d:
            r[0] = 9;                   /* 5.0 */
            stw_le_p(&r[1], 0x05f1);    /* Linux Foundation */
            stw_le_p(&r[3], 0x0001);
            bt_conn_event(s, EVT_REMOTE_VERSION, c, 0, r, 5);
            break;
        case 0x041f:
            stw_le_p(&r[0], 0x1234);
            bt_conn_event(s, EVT_CLOCK_OFFSET, c, 0, r, 2);
            break;
        case 0x0803:
            r[0] = 0x02;                /* sniff */
            memcpy(&r[1], p + 2, 2);    /* max interval */
            bt_conn_event(s, EVT_MODE_CHANGE, c, 0, r, 3);
            break;
        case 0x0804:
            r[0] = 0x00;
            bt_conn_event(s, EVT_MODE_CHANGE, c, 0, r, 3);
            break;
        case 0x2013:
            r[0] = LE_CONN_UPDATE_COMPLETE;
            r[1] = 0;
            stw_le_p(&r[2], handle);
            stw_le_p(&r[4], MAX(lduw_le_p(p + 4), 6));
            memcpy(&r[6], p + 6, 4);
            bt_le_meta(s, r, 10);
            break;
        case 0x2016:
            r[0] = LE_REMOTE_FEATURES;
            r[1] = 0;
            stw_le_p(&r[2], handle);
            r[4] = 0x01;                /* LE encryption */
            bt_le_meta(s, r, 12);
            break;
        }
        return true;

    case 0x080b: /* Switch Role */
        bt_cmd_status(s, op, 0);
        r[0] = bt_conn_by_bdaddr(s, p) ? 0 : HCI_ERR_UNKNOWN_CONN;
        memcpy(&r[1], p, 6);
        r[7] = p[6];
        bt_send_event(s, EVT_ROLE_CHANGE, r, 8);
        return true;

    case 0x0809: /* Role Discovery */
    case 0x080c: /* Read Link Policy Settings */
    case 0x080d: /* Write Link Policy Settings */
    case 0x0c36: /* Read Link Supervision Timeout */
    case 0x0c37: /* Write Link Supervision Timeout */
    case 0x0c7b: /* Read Authenticated Payload Timeout */
    case 0x0c7c: /* Write Authenticated Payload Timeout */
    case 0x1403: /* Read Link Quality */
    case 0x1405: /* Read RSSI */
    case 0x1408: /* Read Encryption Key Size */
        c = bt_conn_by_handle(s, handle);
        r[0] = c ? 0 : HCI_ERR_UNKNOWN_CONN;
        stw_le_p(&r[1], handle);
        switch (op) {
        case 0x0809:
            r[3] = 0x00;                /* central */
            bt_cmd_complete(s, op, r, 4);
            break;
        case 0x080c:
            stw_le_p(&r[3], 0x0005);
            bt_cmd_complete(s, op, r, 5);
            break;
        case 0x0c36:
            stw_le_p(&r[3], 0x7d00);
            bt_cmd_complete(s, op, r, 5);
            break;
        case 0x0c7b:
            stw_le_p(&r[3], 3000);      /* 30 s, the default */
            bt_cmd_complete(s, op, r, 5);
            break;
        case 0x1403:
            r[3] = 0xff;
            bt_cmd_complete(s, op, r, 4);
            break;
        case 0x1405:
            r[3] = (uint8_t)-48;
            bt_cmd_complete(s, op, r, 4);
            break;
        case 0x1408:
            r[3] = 16;
            bt_cmd_complete(s, op, r, 4);
            break;
        default:
            bt_cmd_complete(s, op, r, 3);
            break;
        }
        return true;

    case 0x200d: /* LE Create Connection */
        idx = -1;
        if (plen >= 25 && (p[4] & 1)) {
            /* accept list: the first listed peer that is not connected */
            uint8_t list = s->le_accept_list ?: 1 << PEER_LE;

            for (idx = BT_NUM_PEERS - 1; idx >= 0; idx--) {
                if ((list >> idx & 1) && !s->conns[idx].up) {
                    break;
                }
            }
        } else if (plen >= 25 && (p[5] & 1)) {
            idx = bt_peer_find(p + 6, true);
            if (idx >= 0 && s->conns[idx].up) {
                bt_cmd_status(s, op, HCI_ERR_ACL_EXISTS);
                return true;
            }
        }
        bt_cmd_status(s, op, 0);
        s->le_create_pending = true;
        if (idx >= 0) {
            bt_le_conn_complete(s, idx, p);
        }
        /* otherwise never completes; the host cancels with 0x200e */
        return true;

    case 0x2010: /* LE Clear Filter Accept List */
    case 0x2011: /* LE Add Device To Filter Accept List */
    case 0x2012: /* LE Remove Device From Filter Accept List */
        idx = plen >= 7 && (p[0] & 1) ? bt_peer_find(p + 1, true) : -1;
        if (op == 0x2010) {
            s->le_accept_list = 0;
        } else if (idx >= 0 && op == 0x2011) {
            s->le_accept_list |= 1 << idx;
        } else if (idx >= 0) {
            s->le_accept_list &= ~(1 << idx);
        }
        bt_cmd_complete(s, op, r, 1);
        return true;

    case 0x200e: /* LE Create Connection Cancel */
        if (!s->le_create_pending) {
            r[0] = HCI_ERR_CMD_DISALLOWED;
            bt_cmd_complete(s, op, r, 1);
            return true;
        }
        s->le_create_pending = false;
        bt_cmd_complete(s, op, r, 1);
        r[0] = LE_CONN_COMPLETE;
        r[1] = HCI_ERR_UNKNOWN_CONN;    /* cancelled */
        bt_le_meta(s, r, 19);
        return true;

    case 0x2019: { /* LE Enable Encryption */
        bool ok, was;

        c = bt_conn_by_handle(s, handle);
        if (!c || !bt_peers[c->idx].le || plen < 28) {
            bt_cmd_status(s, op, HCI_ERR_UNKNOWN_CONN);
            return true;
        }
        bt_cmd_status(s, op, 0);
        ok = bt_virt_peer_le_check_key(s->peers[c->idx], p + 2,
                                       lduw_le_p(p + 10), p + 12);
        was = c->encrypted;
        if (ok && was) {
            bt_conn_event(s, EVT_KEY_REFRESH_COMPLETE, c, 0, NULL, 0);
        } else {
            r[0] = ok;
            bt_conn_event(s, EVT_ENCRYPT_CHANGE, c,
                          ok ? 0 : HCI_ERR_KEY_MISSING, r, 1);
        }
        if (ok) {
            c->encrypted = true;
            bt_virt_peer_le_encrypted(s->peers[c->idx]);
        }
        return true;
    }
    default:
        return false;
    }
}

static void bt_reset(BCM43xxBTChardev *s)
{
    int i;

    for (i = 0; i < BT_NUM_PEERS; i++) {
        bt_conn_down(s, &s->conns[i], HCI_ERR_LOCAL_HOST_TERM, false);
        if (s->conns[i].paging) {
            s->conns[i].paging = false;
            timer_del(s->conns[i].page_timer);
            bt_virt_peer_disconnected(s->peers[i]);
        }
    }
    s->le_create_pending = false;
    s->le_accept_list = 0;
    timer_del(s->inquiry_timer);
    timer_del(s->le_scan_timer);
    s->scan_enable = 0;
    s->inquiry_mode = 0;
    s->le_scan_enable = 0;
    s->le_scan_active = false;
}

static void bt_handle_cmd(BCM43xxBTChardev *s, const uint8_t *cmd)
{
    uint16_t op = lduw_le_p(cmd);
    uint8_t plen = cmd[2];
    const uint8_t *p = &cmd[3];
    uint8_t r[256] = { 0 };     /* r[0] is the status */
    size_t rlen = 1;
    int i;

    trace_bcm43xx_bt_cmd(op, plen);

    if (bt_handle_link_cmd(s, op, p, plen)) {
        return;
    }

    switch (op) {
    /* ---- Link control ---- */
    case 0x0401: /* Inquiry */
        bt_cmd_status(s, op, 0);
        for (i = 0; i < BT_NUM_PEERS; i++) {
            if (!bt_peers[i].le) {
                bt_report_inquiry_peer(s, &bt_peers[i]);
            }
        }
        /* Inquiry_Length is in 1.28 s units; finish early for comfort */
        timer_mod(s->inquiry_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) +
                  MIN(p[3], 4) * 1280);
        return;
    case 0x0402: /* Inquiry Cancel */
        timer_del(s->inquiry_timer);
        break;
    case 0x0419: /* Remote Name Request */
        bt_cmd_status(s, op, 0);
        memcpy(&r[1], p, 6);
        i = bt_peer_find(p, false);
        if (i >= 0) {
            pstrcpy((char *)&r[7], 248, bt_peers[i].name);
        } else {
            r[0] = HCI_ERR_PAGE_TIMEOUT;
        }
        bt_send_event(s, EVT_REMOTE_NAME_REQ_COMPLETE, r, 255);
        return;
    case 0x0408: /* Create Connection Cancel */
        r[0] = HCI_ERR_CMD_DISALLOWED;  /* connections complete at once */
        memcpy(&r[1], p, 6);
        rlen = 7;
        break;
    case 0x041a: /* Remote Name Request Cancel */
        memcpy(&r[1], p, 6);
        rlen = 7;
        break;

    /* ---- Link policy ---- */
    case 0x080e: /* Read Default Link Policy Settings */
        rlen = 3;
        break;

    /* ---- Controller & baseband ---- */
    case 0x0c03: /* Reset */
        bt_reset(s);
        break;
    case 0x0c0d: /* Read Stored Link Key */
        stw_le_p(&r[1], 8);
        rlen = 5;
        break;
    case 0x0c12: /* Delete Stored Link Key */
        rlen = 3;
        break;
    case 0x0c13: /* Write Local Name */
        memcpy(s->local_name, p, MIN(plen, sizeof(s->local_name)));
        s->local_name[sizeof(s->local_name) - 1] = 0;
        break;
    case 0x0c14: /* Read Local Name */
        memcpy(&r[1], s->local_name, 248);
        rlen = 249;
        break;
    case 0x0c15: /* Read Connection Accept Timeout */
    case 0x0c17: /* Read Page Timeout */
        stw_le_p(&r[1], 0x2000);
        rlen = 3;
        break;
    case 0x0c19: /* Read Scan Enable */
        r[1] = s->scan_enable;
        rlen = 2;
        break;
    case 0x0c1a: /* Write Scan Enable */
        s->scan_enable = p[0];
        break;
    case 0x0c1b: /* Read Page Scan Activity */
    case 0x0c1d: /* Read Inquiry Scan Activity */
        stw_le_p(&r[1], 0x0800);
        stw_le_p(&r[3], 0x0012);
        rlen = 5;
        break;
    case 0x0c1f: /* Read Authentication Enable */
    case 0x0c42: /* Read Inquiry Scan Type */
    case 0x0c46: /* Read Page Scan Type */
    case 0x0c55: /* Read Simple Pairing Mode */
    case 0x0c5a: /* Read Default Erroneous Data Reporting */
    case 0x0c51: /* Read Extended Inquiry Response (FEC) */
        rlen = 2;
        if (op == 0x0c51) {
            rlen = 242;
        }
        break;
    case 0x0c44: /* Read Inquiry Mode */
        r[1] = s->inquiry_mode;
        rlen = 2;
        break;
    case 0x0c45: /* Write Inquiry Mode */
        s->inquiry_mode = p[0];
        break;
    case 0x0c23: /* Read Class of Device */
        memcpy(&r[1], s->class_of_dev, 3);
        rlen = 4;
        break;
    case 0x0c24: /* Write Class of Device */
        memcpy(s->class_of_dev, p, 3);
        break;
    case 0x0c25: /* Read Voice Setting */
        stw_le_p(&r[1], 0x0060);
        rlen = 3;
        break;
    case 0x0c2d: /* Read Transmit Power Level */
        memcpy(&r[1], p, 2);
        r[3] = 4;
        rlen = 4;
        break;
    case 0x0c38: /* Read Number Of Supported IAC */
        r[1] = 1;
        rlen = 2;
        break;
    case 0x0c39: /* Read Current IAC LAP */
        r[1] = 1;
        r[2] = 0x33; r[3] = 0x8b; r[4] = 0x9e;     /* GIAC */
        rlen = 5;
        break;
    case 0x0c58: /* Read Inquiry Response Transmit Power Level */
        r[1] = 4;
        rlen = 2;
        break;
    case 0x0c57: /* Read Local OOB Data */
        qemu_guest_getrandom_nofail(&r[1], 32);
        rlen = 33;
        break;
    case 0x0c7d: /* Read Local OOB Extended Data */
        qemu_guest_getrandom_nofail(&r[1], 64);
        rlen = 65;
        break;
    case 0x0c6c: /* Read LE Host Support */
        rlen = 3;
        break;

    /* ---- Informational ---- */
    case 0x1001: /* Read Local Version Information */
        r[1] = 9;                                /* HCI 5.0 */
        stw_le_p(&r[2], s->patched ? 0x4000 | BCM4345C0_PATCH_REV :
                                     BCM4345C0_ROM_REV);
        r[4] = 9;                                /* LMP 5.0 */
        stw_le_p(&r[5], 0x000f);                 /* Broadcom */
        stw_le_p(&r[7], BCM4345C0_SUBVER);
        rlen = 9;
        break;
    case 0x1002: /* Read Local Supported Commands */
        for (i = 0; i < ARRAY_SIZE(bt_supported_cmds); i++) {
            r[1 + bt_supported_cmds[i][0]] |= 1 << bt_supported_cmds[i][1];
        }
        rlen = 65;
        break;
    case 0x1003: /* Read Local Supported Features */
        memcpy(&r[1], bt_lmp_features, 8);
        rlen = 9;
        break;
    case 0x1004: /* Read Local Extended Features */
        r[1] = p[0];
        r[2] = 1;                                /* max page */
        if (p[0] == 0) {
            memcpy(&r[3], bt_lmp_features, 8);
        }
        rlen = 11;
        break;
    case 0x1005: /* Read Buffer Size */
        stw_le_p(&r[1], 1021);                   /* ACL MTU */
        r[3] = 64;                               /* SCO MTU */
        stw_le_p(&r[4], 8);
        stw_le_p(&r[6], 1);
        rlen = 8;
        break;
    case 0x1009: /* Read BD_ADDR */
        memcpy(&r[1], s->bdaddr, 6);
        rlen = 7;
        break;
    case 0x100b: /* Read Local Supported Codecs */
        rlen = 3;
        break;

    /* ---- LE ---- */
    case 0x2002: /* LE Read Buffer Size */
        stw_le_p(&r[1], 251);
        r[3] = 8;
        rlen = 4;
        break;
    case 0x2003: /* LE Read Local Supported Features */
        memcpy(&r[1], bt_le_features, 8);
        rlen = 9;
        break;
    case 0x2007: /* LE Read Advertising Channel Tx Power */
        r[1] = 4;
        rlen = 2;
        break;
    case 0x200b: /* LE Set Scan Parameters */
        s->le_scan_active = p[0] & 1;
        break;
    case 0x200c: /* LE Set Scan Enable */
        s->le_scan_enable = p[0];
        s->le_scan_filter_dup = p[1];
        if (s->le_scan_enable) {
            timer_mod(s->le_scan_timer,
                      qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 200);
        } else {
            timer_del(s->le_scan_timer);
        }
        break;
    case 0x200f: /* LE Read Filter Accept List Size */
        r[1] = 32;
        rlen = 2;
        break;
    case 0x2017: /* LE Encrypt: key, plaintext (both LSB first) */
        if (plen >= 32) {
            AES_KEY key;
            uint8_t k[16], d[16];

            for (i = 0; i < 16; i++) {
                k[i] = p[15 - i];
                d[i] = p[31 - i];
            }
            AES_set_encrypt_key(k, 128, &key);
            AES_encrypt(d, d, &key);
            for (i = 0; i < 16; i++) {
                r[1 + i] = d[15 - i];
            }
        }
        rlen = 17;
        break;
    case 0x2018: /* LE Rand */
        qemu_guest_getrandom_nofail(&r[1], 8);
        rlen = 9;
        break;
    case 0x201c: /* LE Read Supported States */
        memcpy(&r[1], bt_le_states, 8);
        rlen = 9;
        break;

    /* ---- Broadcom vendor commands ---- */
    case 0xfc01: /* Write BD ADDR */
        memcpy(s->bdaddr, p, 6);
        break;
    case 0xfc18: /* Update UART Baud Rate */
    case 0xfc45: /* Write UART Clock Setting */
    case 0xfc27: /* Set Sleep Mode */
    case 0xfc1e: /* Write PCM Data Format Param */
    case 0xfc6d: /* Write I2S PCM Interface Param */
        break;
    case 0xfc1c: /* Write SCO PCM Int Param: routing, clock, frame... */
        if (plen >= 5) {
            memcpy(s->sco_pcm, p, 5);
        }
        break;
    case 0xfc1d: /* Read SCO PCM Int Param */
        memcpy(&r[1], s->sco_pcm, 5);
        rlen = 6;
        break;
    case 0xfc2e: /* Download Minidriver */
        s->patch_ram_running = true;
        break;
    case 0xfc4c: /* Write RAM (patch) */
        if (!s->patch_ram_running) {
            r[0] = 0x0c;
        }
        break;
    case 0xfc4e: /* Launch RAM */
        s->patch_ram_running = false;
        s->patched = true;
        pstrcpy(s->local_name, sizeof(s->local_name), BCM4345C0_PATCH_NAME);
        break;
    case 0xfc79: /* Read Verbose Config Version Info */
        r[1] = 107;                              /* chip id 4345C0 */
        stw_le_p(&r[2], 0x0002);                 /* target id */
        stw_le_p(&r[4], s->patched ? BCM4345C0_PATCH_REV : 0);
        rlen = 7;
        break;
    case 0xfc6e: /* Read Controller Features */
        r[1] = 0x2f;
        rlen = 9;
        break;
    case 0xfc5a: /* Read USB Product */
        stw_le_p(&r[1], 0x0a5c);
        stw_le_p(&r[3], 0x4345);
        rlen = 5;
        break;

    /* Settings that only need a status-only "success" */
    case 0x2005: /* LE Set Random Address */
        memcpy(s->random_addr, p, 6);
        break;
    case 0x080f: /* Write Default Link Policy Settings */
    case 0x0c01: /* Set Event Mask */
    case 0x0c05: /* Set Event Filter */
    case 0x0c16: /* Write Connection Accept Timeout */
    case 0x0c18: /* Write Page Timeout */
    case 0x0c1c: /* Write Page Scan Activity */
    case 0x0c1e: /* Write Inquiry Scan Activity */
    case 0x0c20: /* Write Authentication Enable */
    case 0x0c26: /* Write Voice Setting */
    case 0x0c2f: /* Write Synchronous Flow Control Enable */
    case 0x0c3a: /* Write Current IAC LAP */
    case 0x0c43: /* Write Inquiry Scan Type */
    case 0x0c47: /* Write Page Scan Type */
    case 0x0c52: /* Write Extended Inquiry Response */
    case 0x0c56: /* Write Simple Pairing Mode */
    case 0x0c5b: /* Write Default Erroneous Data Reporting */
    case 0x0c63: /* Set Event Mask Page 2 */
    case 0x0c6d: /* Write LE Host Support */
    case 0x0c7a: /* Write Secure Connections Host Support */
    case 0x2001: /* LE Set Event Mask */
    case 0x2006: /* LE Set Advertising Parameters */
    case 0x2008: /* LE Set Advertising Data */
    case 0x2009: /* LE Set Scan Response Data */
    case 0x200a: /* LE Set Advertising Enable */
    case 0x2014: /* LE Set Host Channel Classification */
        break;

    default:
        if (OGF(op) == 0x01) {
            /* other link control commands: there are no connections */
            bt_cmd_status(s, op, 0x02);
            return;
        }
        qemu_log_mask(LOG_UNIMP, "bcm43xx-bt: unhandled HCI command "
                      "0x%04x (ogf 0x%02x ocf 0x%03x) plen %u\n",
                      op, OGF(op), OCF(op), plen);
        break;
    }
    bt_cmd_complete(s, op, r, rlen);
}

/* Consume complete H4 packets from the input buffer */
static void bt_process_input(BCM43xxBTChardev *s)
{
    while (s->in->len) {
        uint8_t type = s->in->data[0];
        size_t need;

        switch (type) {
        case H4_CMD:
            if (s->in->len < 4) {
                return;
            }
            need = 4 + s->in->data[3];
            if (s->in->len < need) {
                return;
            }
            bt_handle_cmd(s, &s->in->data[1]);
            break;
        case H4_ACL:
            if (s->in->len < 5) {
                return;
            }
            need = 5 + lduw_le_p(&s->in->data[3]);
            if (s->in->len < need) {
                return;
            }
            bt_handle_acl(s, &s->in->data[1]);
            break;
        case H4_SCO:
            if (s->in->len < 4) {
                return;
            }
            need = 4 + s->in->data[3];
            if (s->in->len < need) {
                return;
            }
            bt_handle_sco(s, &s->in->data[1]);
            break;
        default:
            /*
             * Line noise, e.g. bytes sent while the host was switching baud
             * rates.  Resynchronise on the next byte.
             */
            qemu_log_mask(LOG_GUEST_ERROR,
                          "bcm43xx-bt: bad H4 packet type 0x%02x\n", type);
            need = 1;
            break;
        }
        g_byte_array_remove_range(s->in, 0, need);
    }
}

static int bt_chr_write(Chardev *chr, const uint8_t *buf, int len)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(chr);

    g_byte_array_append(s->in, buf, len);
    bt_process_input(s);
    return len;
}

static void bt_chr_accept_input(Chardev *chr)
{
    bt_flush(CHARDEV_BCM43XX_BT(chr));
}

static int bt_chr_ioctl(Chardev *chr, int cmd, void *arg)
{
    switch (cmd) {
    case CHR_IOCTL_SERIAL_SET_PARAMS:
    case CHR_IOCTL_SERIAL_SET_BREAK:
    case CHR_IOCTL_SERIAL_SET_TIOCM:
        return 0;
    case CHR_IOCTL_SERIAL_GET_TIOCM:
        *(int *)arg = CHR_TIOCM_CTS | CHR_TIOCM_DSR | CHR_TIOCM_CAR;
        return 0;
    default:
        return -ENOTSUP;
    }
}

static bool bt_chr_open(Chardev *chr, ChardevBackend *backend, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(chr);
    /*
     * The chip's unprogrammed address (43:45:C0:00:1F:AC): btbcm marks it
     * invalid, so Linux programs the DT local-bd-address with Write BD ADDR,
     * as on a real Pi.
     */
    static const uint8_t default_bdaddr[6] = {
        0xac, 0x1f, 0x00, 0xc0, 0x45, 0x43
    };

    /*
     * SCO over HCI, 512 kHz short frame PCM clock master: what bthelper
     * (pi-bluetooth) wrote on older Raspberry Pi OS
     */
    static const uint8_t default_sco_pcm[5] = { 0x01, 0x02, 0x00, 0x01, 0x01 };

    memcpy(s->bdaddr, default_bdaddr, 6);
    memcpy(s->sco_pcm, default_sco_pcm, 5);
    pstrcpy(s->local_name, sizeof(s->local_name), "BCM4345C0");
    return true;
}

static void bt_peers_init(BCM43xxBTChardev *s)
{
    int i;

    for (i = 0; i < BT_NUM_PEERS; i++) {
        s->conns[i].s = s;
        s->conns[i].idx = i;
        s->conns[i].rx = g_byte_array_new();
        s->conns[i].page_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL,
                                              bt_page_timeout, &s->conns[i]);
        s->peers[i] = bt_virt_peer_new(bt_peers[i].kind, bt_peers[i].addr,
                                       bt_peers[i].name, &bt_peer_ops,
                                       &s->conns[i]);
    }
}

static char *bt_prop_get_hid_type(Object *obj, Error **errp)
{
    return g_strdup("");
}

static void bt_prop_set_hid_type(Object *obj, const char *text, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);

    bt_virt_peer_hid_type(s->peers[PEER_KBD], text, errp);
}

static void bt_prop_set_spp_send(Object *obj, const char *text, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);

    bt_virt_peer_spp_send(s->peers[PEER_KBD], text, errp);
}

static bool bt_prop_get_hid_connected(Object *obj, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);

    return bt_virt_peer_hid_connected(s->peers[PEER_KBD]);
}

static void bt_prop_get_battery(Object *obj, Visitor *v, const char *name,
                                void *opaque, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);
    uint8_t level = bt_virt_peer_get_battery(s->peers[PEER_LE]);

    visit_type_uint8(v, name, &level, errp);
}

static void bt_prop_set_battery(Object *obj, Visitor *v, const char *name,
                                void *opaque, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);
    uint8_t level;

    if (!visit_type_uint8(v, name, &level, errp)) {
        return;
    }
    if (level > 100) {
        error_setg(errp, "battery-level must be 0..100");
        return;
    }
    bt_virt_peer_set_battery(s->peers[PEER_LE], level);
}

static char *bt_prop_get_a2dp_audiodev(Object *obj, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);

    BTA2dpSink *a = bt_virt_peer_a2dp(s->peers[PEER_SPK]);

    return g_strdup(bt_a2dp_get_audiodev(a));
}

static void bt_prop_set_a2dp_audiodev(Object *obj, const char *id,
                                      Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);

    bt_a2dp_set_audiodev(bt_virt_peer_a2dp(s->peers[PEER_SPK]), id, errp);
}

static char *bt_prop_get_a2dp_wav(Object *obj, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);

    return g_strdup(bt_a2dp_get_wav(bt_virt_peer_a2dp(s->peers[PEER_SPK])));
}

static void bt_prop_set_a2dp_wav(Object *obj, const char *path, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);

    bt_a2dp_set_wav(bt_virt_peer_a2dp(s->peers[PEER_SPK]), path);
}

static char *bt_prop_get_a2dp_codecs(Object *obj, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);

    return bt_a2dp_get_codecs(bt_virt_peer_a2dp(s->peers[PEER_SPK]));
}

static void bt_prop_set_a2dp_codecs(Object *obj, const char *v, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);

    bt_a2dp_set_codecs(bt_virt_peer_a2dp(s->peers[PEER_SPK]), v, errp);
}

static char *bt_prop_get_a2dp_raw(Object *obj, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);

    return g_strdup(bt_a2dp_get_raw(bt_virt_peer_a2dp(s->peers[PEER_SPK])));
}

static void bt_prop_set_a2dp_raw(Object *obj, const char *path, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);

    bt_a2dp_set_raw(bt_virt_peer_a2dp(s->peers[PEER_SPK]), path);
}

static char *bt_prop_get_mic(Object *obj, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);

    return g_strdup(bt_mic_get(bt_virt_peer_mic(s->peers[PEER_SPK])));
}

static void bt_prop_set_mic(Object *obj, const char *v, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);

    bt_mic_set(bt_virt_peer_mic(s->peers[PEER_SPK]), v, errp);
}

static char *bt_prop_get_hfp_wav(Object *obj, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);

    return g_strdup(bt_hfp_get_wav(bt_virt_peer_hfp(s->peers[PEER_SPK])));
}

static void bt_prop_set_hfp_wav(Object *obj, const char *path, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);

    bt_hfp_set_wav(bt_virt_peer_hfp(s->peers[PEER_SPK]), path);
}

static char *bt_prop_get_hfp_status(Object *obj, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);
    g_autofree char *st = bt_hfp_status(bt_virt_peer_hfp(s->peers[PEER_SPK]));

    return g_strdup_printf("%s; SCO routed to %s", st,
                           s->sco_pcm[0] == SCO_ROUTE_HCI ? "HCI" : "PCM");
}

static char *bt_prop_get_a2dp_status(Object *obj, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);

    return bt_a2dp_status(bt_virt_peer_a2dp(s->peers[PEER_SPK]));
}

static void bt_prop_get_appearance(Object *obj, Visitor *v, const char *name,
                                   void *opaque, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);
    uint16_t a = bt_virt_peer_appearance(s->peers[PEER_LE]);

    visit_type_uint16(v, name, &a, errp);
}

static void bt_prop_set_appearance(Object *obj, Visitor *v, const char *name,
                                   void *opaque, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);
    uint16_t a;

    if (visit_type_uint16(v, name, &a, errp)) {
        bt_virt_peer_set_appearance(s->peers[PEER_LE], a);
    }
}

static void bt_prop_get_a2dp_volume(Object *obj, Visitor *v, const char *name,
                                    void *opaque, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);
    uint8_t vol = bt_a2dp_get_volume(bt_virt_peer_a2dp(s->peers[PEER_SPK]));

    visit_type_uint8(v, name, &vol, errp);
}

static void bt_prop_set_a2dp_volume(Object *obj, Visitor *v, const char *name,
                                    void *opaque, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);
    uint8_t vol;

    if (!visit_type_uint8(v, name, &vol, errp)) {
        return;
    }
    if (vol > 127) {
        error_setg(errp, "a2dp-volume must be 0..127");
        return;
    }
    bt_a2dp_set_volume(bt_virt_peer_a2dp(s->peers[PEER_SPK]), vol);
}

/* "dx dy [buttons [wheel]]", separated by spaces or commas */
static void bt_prop_set_le_mouse(Object *obj, const char *str, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);
    int v[4] = { 0, 0, 0, 0 }, n = 0;
    const char *p = str;

    while (n < 4) {
        while (*p == ' ' || *p == ',') {
            p++;
        }
        if (!*p || qemu_strtoi(p, &p, 0, &v[n])) {
            break;
        }
        n++;
    }
    if (n < 2 || *p) {
        error_setg(errp, "le-mouse: expected \"dx dy [buttons [wheel]]\"");
        return;
    }
    bt_virt_peer_le_mouse(s->peers[PEER_HOG], v[0], v[1], v[2], v[3], errp);
}

static void bt_prop_set_le_type(Object *obj, const char *text, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);

    bt_virt_peer_hid_type(s->peers[PEER_HOG], text, errp);
}

static bool bt_prop_get_le_hid_connected(Object *obj, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);

    return bt_virt_peer_hid_connected(s->peers[PEER_HOG]);
}

/* Names for the io-cap property */
static const char *const bt_peer_names[BT_NUM_PEERS] = {
    [PEER_KBD] = "keyboard", [PEER_LE] = "beacon",
    [PEER_SPK] = "speaker", [PEER_HOG] = "mouse",
};

static const char *const bt_iocap_names[] = {
    [BT_IOCAP_DISPLAY_ONLY] = "display",
    [BT_IOCAP_DISPLAY_YESNO] = "display-yesno",
    [BT_IOCAP_KEYBOARD_ONLY] = "keyboard",
    [BT_IOCAP_NONE] = "none",
    [BT_IOCAP_KEYBOARD_DISPLAY] = "keyboard-display",
};

static char *bt_prop_get_io_cap(Object *obj, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);
    GString *out = g_string_new("");
    int i;

    for (i = 0; i < BT_NUM_PEERS; i++) {
        g_string_append_printf(out, "%s%s=%s", i ? "," : "", bt_peer_names[i],
                    bt_iocap_names[bt_virt_peer_io_cap(s->peers[i])]);
    }
    return g_string_free(out, false);
}

/* "CAP" for all devices or "DEVICE=CAP,..." */
static void bt_prop_set_io_cap(Object *obj, const char *str, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);
    g_auto(GStrv) items = g_strsplit(str, ",", -1);
    int caps[BT_NUM_PEERS], i, j, k;

    for (i = 0; i < BT_NUM_PEERS; i++) {
        caps[i] = bt_virt_peer_io_cap(s->peers[i]);
    }
    for (i = 0; items[i]; i++) {
        char *cap = strchr(items[i], '=');
        int peer = -1;

        if (cap) {
            *cap++ = 0;
            for (j = 0; j < BT_NUM_PEERS; j++) {
                if (!strcmp(items[i], bt_peer_names[j])) {
                    peer = j;
                }
            }
            if (peer < 0) {
                error_setg(errp, "io-cap: unknown device '%s'", items[i]);
                return;
            }
        } else {
            cap = items[i];
        }
        for (k = 0; k < ARRAY_SIZE(bt_iocap_names); k++) {
            if (!strcmp(cap, bt_iocap_names[k])) {
                break;
            }
        }
        if (k == ARRAY_SIZE(bt_iocap_names)) {
            error_setg(errp, "io-cap: '%s' is not none, display, "
                       "display-yesno, keyboard or keyboard-display", cap);
            return;
        }
        for (j = 0; j < BT_NUM_PEERS; j++) {
            if (peer < 0 || peer == j) {
                caps[j] = k;
            }
        }
    }
    for (i = 0; i < BT_NUM_PEERS; i++) {
        bt_virt_peer_set_io_cap(s->peers[i], caps[i]);
    }
}

/* The device whose user is asked something during pairing, or -1 */
static int bt_pair_peer(BCM43xxBTChardev *s, uint32_t *passkey)
{
    int i;

    for (i = 0; i < BT_NUM_PEERS; i++) {
        if (bt_virt_peer_pair_ui(s->peers[i], passkey) != BT_PAIR_UI_NONE) {
            return i;
        }
    }
    return -1;
}

static char *bt_prop_get_pair_state(Object *obj, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);
    static const char *const what[] = {
        [BT_PAIR_UI_CONFIRM] = "confirm passkey",
        [BT_PAIR_UI_ENTRY] = "enter passkey",
        [BT_PAIR_UI_DISPLAY] = "display passkey",
    };
    uint32_t passkey;
    int i = bt_pair_peer(s, &passkey);
    BTPairUI ui;

    if (i < 0) {
        return g_strdup("idle");
    }
    ui = bt_virt_peer_pair_ui(s->peers[i], &passkey);
    if (ui == BT_PAIR_UI_ENTRY) {
        return g_strdup_printf("%s: %s", bt_peer_names[i], what[ui]);
    }
    return g_strdup_printf("%s: %s %06u", bt_peer_names[i], what[ui], passkey);
}

static char *bt_prop_get_pair_passkey(Object *obj, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);
    uint32_t passkey;
    int i = bt_pair_peer(s, &passkey);

    if (i < 0 ||
        bt_virt_peer_pair_ui(s->peers[i], &passkey) == BT_PAIR_UI_ENTRY) {
        return g_strdup("");
    }
    return g_strdup_printf("%06u", passkey);
}

static void bt_prop_set_pair_confirm(Object *obj, const char *str,
                                     Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);
    bool yes = !strcmp(str, "yes");
    uint32_t passkey;
    int i = bt_pair_peer(s, &passkey);

    if (!yes && strcmp(str, "no")) {
        error_setg(errp, "pair-confirm: expected yes or no");
    } else if (i < 0) {
        error_setg(errp, "pair-confirm: no pairing is waiting for the user");
    } else if (yes && bt_virt_peer_pair_ui(s->peers[i], &passkey) !=
               BT_PAIR_UI_CONFIRM) {
        error_setg(errp, "pair-confirm: %s is not asking for a confirmation",
                   bt_peer_names[i]);
    } else {
        bt_virt_peer_pair_answer(s->peers[i], yes, 0);
    }
}

static void bt_prop_set_pair_entry(Object *obj, const char *str, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);
    uint32_t passkey;
    int i = bt_pair_peer(s, &passkey);
    unsigned v;

    if (qemu_strtoui(str, NULL, 10, &v) || v > 999999) {
        error_setg(errp, "pair-passkey-entry: expected 0..999999");
    } else if (i < 0 || bt_virt_peer_pair_ui(s->peers[i], &passkey) !=
               BT_PAIR_UI_ENTRY) {
        error_setg(errp, "pair-passkey-entry: no device asks for a passkey");
    } else {
        bt_virt_peer_pair_answer(s->peers[i], true, v);
    }
}

static bool bt_peer_is_le(int i)
{
    return bt_peers[i].le;
}

static void bt_hex(GString *out, const uint8_t *b, size_t len)
{
    size_t i;

    for (i = 0; i < len; i++) {
        g_string_append_printf(out, "%02x", b[i]);
    }
}

static bool bt_unhex(const char *str, uint8_t *b, size_t len)
{
    size_t i;

    if (strlen(str) != 2 * len) {
        return false;
    }
    for (i = 0; i < len; i++) {
        int hi = g_ascii_xdigit_value(str[2 * i]);
        int lo = g_ascii_xdigit_value(str[2 * i + 1]);

        if (hi < 0 || lo < 0) {
            return false;
        }
        b[i] = hi << 4 | lo;
    }
    return true;
}

/*
 * The LE devices' Secure Connections OOB data, one line each:
 * "NAME ADDRESS random CONFIRM RANDOM", the values in hex in the byte
 * order of the kernel's management interface (btmgmt add-remote-oob -t 2
 * -h CONFIRM -r RANDOM ADDRESS).
 */
static char *bt_prop_get_le_oob_data(Object *obj, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);
    GString *out = g_string_new("");
    uint8_t c[16], r[16];
    int i;

    for (i = 0; i < BT_NUM_PEERS; i++) {
        const uint8_t *a = bt_peers[i].addr;

        if (!bt_peer_is_le(i)) {
            continue;
        }
        bt_virt_peer_le_oob_local(s->peers[i], c, r);
        g_string_append_printf(out, "%s %02X:%02X:%02X:%02X:%02X:%02X random ",
                               bt_peer_names[i], a[5], a[4], a[3], a[2],
                               a[1], a[0]);
        bt_hex(out, c, 16);
        g_string_append_c(out, ' ');
        bt_hex(out, r, 16);
        g_string_append_c(out, '\n');
    }
    return g_string_free(out, false);
}

/* What le-oob-remote holds, "NAME CONFIRM RANDOM" per LE device */
static char *bt_prop_get_le_oob_remote(Object *obj, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);
    GString *out = g_string_new("");
    uint8_t c[16], r[16];
    int i;

    for (i = 0; i < BT_NUM_PEERS; i++) {
        if (bt_peer_is_le(i) &&
            bt_virt_peer_le_oob_remote(s->peers[i], c, r)) {
            g_string_append_printf(out, "%s ", bt_peer_names[i]);
            bt_hex(out, c, 16);
            g_string_append_c(out, ' ');
            bt_hex(out, r, 16);
            g_string_append_c(out, '\n');
        }
    }
    return g_string_free(out, false);
}

/*
 * Give the LE devices (or the one NAME) the host's Secure Connections OOB
 * data: "[NAME ]CONFIRM RANDOM" in the byte order of the management
 * interface (the LE SC Confirmation and Random Values of Read Local OOB
 * Extended Data), or "[NAME ]clear".
 */
static void bt_prop_set_le_oob_remote(Object *obj, const char *str,
                                      Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);
    g_auto(GStrv) w = g_strsplit_set(str, " \t", -1);
    char *v[3];
    uint8_t c[16], r[16];
    int i, n = 0, peer = -1;
    bool clear;

    for (i = 0; w[i]; i++) {
        if (*w[i]) {
            if (n == ARRAY_SIZE(v)) {
                n++;
                break;
            }
            v[n++] = w[i];
        }
    }
    if (n >= 1 && !bt_unhex(v[0], c, 16) && strcmp(v[0], "clear")) {
        for (i = 0; i < BT_NUM_PEERS; i++) {
            if (bt_peer_is_le(i) && !strcmp(v[0], bt_peer_names[i])) {
                peer = i;
            }
        }
        if (peer < 0) {
            error_setg(errp, "le-oob-remote: unknown LE device '%s'", v[0]);
            return;
        }
        memmove(v, v + 1, sizeof(v[0]) * --n);
    }
    clear = n == 1 && !strcmp(v[0], "clear");
    if (!clear && (n != 2 || !bt_unhex(v[0], c, 16) ||
                   !bt_unhex(v[1], r, 16))) {
        error_setg(errp, "le-oob-remote: expected [DEVICE] CONFIRM RANDOM "
                   "(32 hex digits each) or [DEVICE] clear");
        return;
    }
    for (i = 0; i < BT_NUM_PEERS; i++) {
        if (bt_peer_is_le(i) && (peer < 0 || peer == i)) {
            bt_virt_peer_set_le_oob_remote(s->peers[i], clear ? NULL : c,
                                           clear ? NULL : r);
        }
    }
}

static char *bt_prop_get_bond_file(Object *obj, Error **errp)
{
    return g_strdup(CHARDEV_BCM43XX_BT(obj)->bond_file);
}

/* Load the bonds from @path (if it exists) and save them there */
static void bt_prop_set_bond_file(Object *obj, const char *path, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);
    g_autofree char *text = NULL;
    g_auto(GStrv) lines = NULL;
    int i, j;

    g_free(s->bond_file);
    s->bond_file = *path ? g_strdup(path) : NULL;
    for (i = 0; i < BT_NUM_PEERS; i++) {
        bt_virt_peer_set_persistent(s->peers[i], s->bond_file != NULL);
        bt_virt_peer_bonds_clear(s->peers[i]);
    }
    if (!s->bond_file || !g_file_get_contents(path, &text, NULL, NULL)) {
        return;
    }
    lines = g_strsplit(text, "\n", -1);
    for (i = 0; lines[i]; i++) {
        if (!*g_strstrip(lines[i]) || lines[i][0] == '#') {
            continue;
        }
        for (j = 0; j < BT_NUM_PEERS; j++) {
            if (bt_virt_peer_bond_load(s->peers[j], lines[i])) {
                break;
            }
        }
        if (j == BT_NUM_PEERS) {
            warn_report("%s:%d: not a bond of a virtual Bluetooth device",
                        path, i + 1);
        }
    }
}

static char *bt_prop_get_bonds(Object *obj, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);
    GString *out = g_string_new("");
    int i;

    for (i = 0; i < BT_NUM_PEERS; i++) {
        bt_virt_peer_bonds_save(s->peers[i], out);
    }
    return g_string_free(out, false);
}

static void bt_prop_set_bonds(Object *obj, const char *str, Error **errp)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);
    int i;

    if (strcmp(str, "clear")) {
        error_setg(errp, "bonds: only \"clear\" can be written");
        return;
    }
    for (i = 0; i < BT_NUM_PEERS; i++) {
        bt_virt_peer_bonds_clear(s->peers[i]);
    }
    bt_bonds_save(s);
}

static void bt_chr_init(Object *obj)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);

    s->in = g_byte_array_new();
    s->out = g_byte_array_new();
    s->flush_bh = qemu_bh_new(bt_flush, s);
    s->inquiry_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, bt_inquiry_done, s);
    s->le_scan_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, bt_le_scan_tick, s);
    bt_peers_init(s);
}

static void bt_chr_finalize(Object *obj)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);
    int i;

    for (i = 0; i < BT_NUM_PEERS; i++) {
        bt_virt_peer_free(s->peers[i]);
        g_byte_array_free(s->conns[i].rx, true);
        timer_free(s->conns[i].page_timer);
    }
    timer_free(s->inquiry_timer);
    timer_free(s->le_scan_timer);
    qemu_bh_delete(s->flush_bh);
    g_free(s->bond_file);
    g_byte_array_free(s->in, true);
    g_byte_array_free(s->out, true);
}

static void bt_chr_class_init(ObjectClass *oc, const void *data)
{
    ChardevClass *cc = CHARDEV_CLASS(oc);

    cc->chr_open = bt_chr_open;
    cc->chr_write = bt_chr_write;
    cc->chr_accept_input = bt_chr_accept_input;
    cc->chr_ioctl = bt_chr_ioctl;

    object_class_property_add_str(oc, "hid-type", bt_prop_get_hid_type,
                                  bt_prop_set_hid_type);
    object_class_property_set_description(oc, "hid-type",
        "Type this text on the virtual Bluetooth keyboard (US layout; "
        "\\n Enter, \\t Tab, \\b Backspace, \\e Escape)");
    object_class_property_add_str(oc, "spp-send", bt_prop_get_hid_type,
                                  bt_prop_set_spp_send);
    object_class_property_set_description(oc, "spp-send",
        "Send this text from the virtual device's serial port (RFCOMM)");
    object_class_property_add_bool(oc, "hid-connected",
                                   bt_prop_get_hid_connected, NULL);
    object_class_property_add(oc, "battery-level", "uint8", &uint8_type_info,
                              bt_prop_get_battery, bt_prop_set_battery,
                              NULL, NULL);
    object_class_property_set_description(oc, "battery-level",
        "Battery Level of the virtual LE peripheral (0..100)");
    object_class_property_add(oc, "le-appearance", "uint16",
                              &uint16_type_info, bt_prop_get_appearance,
                              bt_prop_set_appearance, NULL, NULL);
    object_class_property_set_description(oc, "le-appearance",
        "GAP Appearance of the LE peripheral (default 0x0080, Generic "
        "Computer; e.g. 0x0540 Generic Sensor is not offered by desktop "
        "Bluetooth UIs)");
    object_class_property_add_str(oc, "a2dp-audiodev",
                                  bt_prop_get_a2dp_audiodev,
                                  bt_prop_set_a2dp_audiodev);
    object_class_property_set_description(oc, "a2dp-audiodev",
        "Audiodev the virtual Bluetooth speaker plays to");
    object_class_property_add_str(oc, "a2dp-wav", bt_prop_get_a2dp_wav,
                                  bt_prop_set_a2dp_wav);
    object_class_property_set_description(oc, "a2dp-wav",
        "WAV file the virtual speaker writes the decoded stream to");
    object_class_property_add(oc, "a2dp-volume", "uint8", &uint8_type_info,
                              bt_prop_get_a2dp_volume,
                              bt_prop_set_a2dp_volume, NULL, NULL);
    object_class_property_set_description(oc, "a2dp-volume",
        "AVRCP absolute volume of the virtual speaker (0..127)");
    object_class_property_add_str(oc, "a2dp-status", bt_prop_get_a2dp_status,
                                  NULL);
    object_class_property_add_str(oc, "a2dp-codecs", bt_prop_get_a2dp_codecs,
                                  bt_prop_set_a2dp_codecs);
    object_class_property_set_description(oc, "a2dp-codecs",
        "A2DP codecs the virtual speaker offers: comma list of sbc, aptx, "
        "aptx_hd, aptx_ll, faststream, ldac, opus_05, opus_g; \"default\" "
        "(all that are decoded: all but ldac) or \"all\"");
    object_class_property_add_str(oc, "a2dp-raw", bt_prop_get_a2dp_raw,
                                  bt_prop_set_a2dp_raw);
    object_class_property_set_description(oc, "a2dp-raw",
        "File the virtual speaker writes the received codec frames to");
    object_class_property_add_str(oc, "hfp-wav", bt_prop_get_hfp_wav,
                                  bt_prop_set_hfp_wav);
    object_class_property_set_description(oc, "hfp-wav",
        "WAV file the virtual headset's hands-free unit writes what it "
        "receives to (8 kHz CVSD or 16 kHz mSBC, mono)");
    object_class_property_add_str(oc, "hfp-status", bt_prop_get_hfp_status,
                                  NULL);
    object_class_property_add_str(oc, "mic", bt_prop_get_mic,
                                  bt_prop_set_mic);
    object_class_property_set_description(oc, "mic",
        "Microphone of the virtual headset (HFP, duplex A2DP codecs): "
        "tone[:FREQ[:DBFS]] (default 1000 Hz, -12 dBFS), wav:FILE or "
        "silence");
    object_class_property_add_str(oc, "le-mouse", bt_prop_get_hid_type,
                                  bt_prop_set_le_mouse);
    object_class_property_set_description(oc, "le-mouse",
        "Move/click the virtual LE mouse: \"dx dy [buttons [wheel]]\" "
        "(buttons: 1 left, 2 right, 4 middle)");
    object_class_property_add_str(oc, "le-type", bt_prop_get_hid_type,
                                  bt_prop_set_le_type);
    object_class_property_set_description(oc, "le-type",
        "Type this text on the virtual LE mouse's keyboard (like hid-type)");
    object_class_property_add_bool(oc, "le-hid-connected",
                                   bt_prop_get_le_hid_connected, NULL);
    object_class_property_add_str(oc, "io-cap", bt_prop_get_io_cap,
                                  bt_prop_set_io_cap);
    object_class_property_set_description(oc, "io-cap",
        "IO capability of the virtual devices for pairing: none, display, "
        "display-yesno, keyboard or keyboard-display, for all devices or "
        "as keyboard=CAP,beacon=CAP,speaker=CAP,mouse=CAP");
    object_class_property_add_str(oc, "pair-state", bt_prop_get_pair_state,
                                  NULL);
    object_class_property_add_str(oc, "pair-passkey",
                                  bt_prop_get_pair_passkey, NULL);
    object_class_property_set_description(oc, "pair-passkey",
        "The passkey a pairing device shows (empty if none)");
    object_class_property_add_str(oc, "pair-confirm", bt_prop_get_hid_type,
                                  bt_prop_set_pair_confirm);
    object_class_property_set_description(oc, "pair-confirm",
        "Answer the pairing device's passkey confirmation: yes or no");
    object_class_property_add_str(oc, "pair-passkey-entry",
                                  bt_prop_get_hid_type,
                                  bt_prop_set_pair_entry);
    object_class_property_set_description(oc, "pair-passkey-entry",
        "Type the passkey the host shows on the pairing device");
    object_class_property_add_str(oc, "le-oob-data", bt_prop_get_le_oob_data,
                                  NULL);
    object_class_property_set_description(oc, "le-oob-data",
        "LE Secure Connections OOB data of the virtual LE devices: "
        "NAME ADDRESS random CONFIRM RANDOM per line (hex as for btmgmt "
        "add-remote-oob -t 2 -h CONFIRM -r RANDOM ADDRESS)");
    object_class_property_add_str(oc, "le-oob-remote",
                                  bt_prop_get_le_oob_remote,
                                  bt_prop_set_le_oob_remote);
    object_class_property_set_description(oc, "le-oob-remote",
        "The host's LE Secure Connections OOB data for the virtual LE "
        "devices: [DEVICE] CONFIRM RANDOM (hex, management interface byte "
        "order), or [DEVICE] clear");
    object_class_property_add_str(oc, "bond-file", bt_prop_get_bond_file,
                                  bt_prop_set_bond_file);
    object_class_property_set_description(oc, "bond-file",
        "File the virtual devices keep their bonds in (then keys are random "
        "and unknown keys are refused)");
    object_class_property_add_str(oc, "bonds", bt_prop_get_bonds,
                                  bt_prop_set_bonds);
    object_class_property_set_description(oc, "bonds",
        "The virtual devices' bonds; write \"clear\" to forget them all");
}

static const TypeInfo bcm43xx_bt_type_info = {
    .name = TYPE_CHARDEV_BCM43XX_BT,
    .parent = TYPE_CHARDEV,
    .instance_size = sizeof(BCM43xxBTChardev),
    .instance_init = bt_chr_init,
    .instance_finalize = bt_chr_finalize,
    .class_init = bt_chr_class_init,
};

static void bcm43xx_bt_register_types(void)
{
    type_register_static(&bcm43xx_bt_type_info);
}

type_init(bcm43xx_bt_register_types)

Chardev *bcm43xx_bt_chardev_new(const char *id, Error **errp)
{
    return qemu_chardev_new(id, TYPE_CHARDEV_BCM43XX_BT, NULL, NULL, errp);
}
