/*
 * Virtual Bluetooth peer devices for the emulated BCM4345C0 controller
 *
 * BR/EDR HID keyboard:
 *   - L2CAP signalling (information, connect, configure, disconnect, echo)
 *   - SDP server (service search, attribute, search-attribute with
 *     continuation) with SDP server, HID and Device ID (PnP) records
 *   - HIDP control + interrupt channels, boot/report protocol, LED output
 *     reports, typing injected text as input reports
 * BR/EDR speaker:
 *   - SDP records for an A2DP sink and AVRCP target/controller; AVDTP and
 *     AVCTP channels are handed to bt_a2dp.c
 * LE peripheral and LE HID mouse/keyboard:
 *   - ATT/GATT server: GAP, GATT (Service Changed), Device Information and
 *     Battery Service (notifiable Battery Level); the HID device adds a
 *     HID Service (HID over GATT: report map, mouse and keyboard input
 *     reports, LED output report, protocol mode, HID information)
 *   - SMP responder: LE Secure Connections (P-256 ECDH, f4/f5/f6) or
 *     legacy pairing (c1/s1), Just Works; distribution of LTK/EDIV/Rand
 *     (legacy) and IRK/identity address; LE Secure Connections out of
 *     band pairing with OOB data read from and given to the device
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/bswap.h"
#include "qemu/guest-random.h"
#include "qemu/cutils.h"
#include "qapi/error.h"
#include "crypto/aes.h"
#include "bt_virt_peer.h"
#include "bt_crypto.h"
#include "bt_mic.h"
#include "bt_hfp.h"
#include "trace.h"

/* ---- L2CAP ---- */
#define L2CAP_CID_SIGNALING     0x0001
#define L2CAP_CID_ATT           0x0004
#define L2CAP_CID_LE_SIGNALING  0x0005
#define L2CAP_CID_SMP           0x0006
#define L2CAP_CID_DYN_START     0x0040

#define L2CAP_CMD_REJECT        0x01
#define L2CAP_CONN_REQ          0x02
#define L2CAP_CONN_RSP          0x03
#define L2CAP_CONF_REQ          0x04
#define L2CAP_CONF_RSP          0x05
#define L2CAP_DISCONN_REQ       0x06
#define L2CAP_DISCONN_RSP       0x07
#define L2CAP_ECHO_REQ          0x08
#define L2CAP_ECHO_RSP          0x09
#define L2CAP_INFO_REQ          0x0a
#define L2CAP_INFO_RSP          0x0b
#define L2CAP_CONN_PARAM_RSP    0x13
#define L2CAP_LE_CONN_REQ       0x14
#define L2CAP_LE_CONN_RSP       0x15

#define L2CAP_DEFAULT_MTU       672
/* AVDTP (media): what headphones take, for 3 LDAC 990 kbit/s frames */
#define L2CAP_AVDTP_MTU         1005

#define PSM_SDP                 0x0001
#define PSM_HID_CTRL            0x0011
#define PSM_HID_INTR            0x0013
#define PSM_RFCOMM              0x0003

#define SPP_CHANNEL             1
#define HFP_CHANNEL             1       /* the speaker has no serial port */
#define SPP_DLCI                (SPP_CHANNEL << 1)

#define MAX_CHANS               8

typedef struct L2CAPChan {
    bool used;
    bool open;
    uint16_t psm;
    uint16_t lcid;          /* device side CID */
    uint16_t rcid;          /* host side CID */
    uint16_t rmtu;          /* largest SDU the host accepts */
    bool conf_in_done;      /* we accepted the host's configuration */
    bool conf_out_done;     /* the host accepted ours */
} L2CAPChan;

/* ---- GATT ---- */
#define GATT_PERM_READ          0x01
#define GATT_PERM_WRITE         0x02
#define GATT_PERM_ENC           0x04    /* read/write need an encrypted link */

#define GATT_MAX_ATTRS          48
#define GATT_MAX_VAL            128

/* What the device remembers about a host it is bonded with */
typedef struct PeerBond {
    uint8_t host[6];            /* the host's (identity) address */
    bool le;
    uint8_t key[16];            /* BR/EDR link key or LE LTK */
    uint8_t key_type;           /* HCI link key type; LE: 1 MITM, 2 SC */
    uint16_t ediv;              /* LE legacy pairing: EDIV/Rand of the LTK */
    uint8_t rand[8];
    bool has_irk;
    uint8_t irk[16];            /* the host's IRK */
} PeerBond;

typedef struct GattAttr {
    uint16_t handle;
    uint16_t type;
    uint8_t perm;
    uint16_t len;
    uint8_t val[GATT_MAX_VAL];
} GattAttr;

#define ATT_SERVER_MTU          247

/* ---- SDP ---- */
#define SDP_MAX_RECORDS         6
#define SDP_MAX_ATTRS           24

typedef struct SdpAttr {
    uint16_t id;
    GByteArray *val;
} SdpAttr;

typedef struct SdpRecord {
    uint32_t handle;
    int nattrs;
    SdpAttr attrs[SDP_MAX_ATTRS];
} SdpRecord;

struct BTVirtPeer {
    BTVirtPeerKind kind;
    const BTVirtPeerOps *ops;
    void *opaque;
    uint8_t addr[6];
    char name[64];

    bool connected;
    uint8_t host_addr[6];
    uint8_t host_addr_type;
    uint8_t sig_ident;

    /* BR/EDR */
    L2CAPChan chans[MAX_CHANS];
    SdpRecord sdp[SDP_MAX_RECORDS];
    int nsdp;
    L2CAPChan *hid_ctrl;
    L2CAPChan *hid_intr;
    bool initiator;             /* we paged the host: we open HIDP */
    /* RFCOMM serial port (echo service) or hands-free unit */
    L2CAPChan *rfcomm;
    bool rfc_mux_open;
    bool rfc_dlc_open;
    bool rfc_cfc;               /* credit based flow control */
    uint16_t rfc_mtu;
    int rfc_tx_credits;
    GByteArray *rfc_txq;
    uint8_t hid_protocol;       /* 0 boot, 1 report */
    uint8_t hid_leds;
    GByteArray *hid_queue;      /* pending 8-byte keyboard reports */
    QEMUTimer *hid_timer;

    /* speaker */
    BTA2dpSink *a2dp;
    BTMic *mic;
    BTHfp *hfp;                 /* on RFCOMM channel 1, instead of SPP */

    /* LE */
    GattAttr gatt[GATT_MAX_ATTRS];
    int ngatt;
    uint16_t att_mtu;
    uint16_t battery_handle;
    uint16_t battery_ccc_handle;
    uint8_t battery;
    uint16_t appearance;
    GattAttr *appearance_attr;
    bool encrypted;
    /* HID over GATT: report value handles (their CCC follows) */
    uint16_t hog_mouse_handle;
    uint16_t hog_kbd_handle;
    uint16_t hog_leds_handle;
    /* SMP */
    bool smp_active;
    uint8_t preq[7];
    uint8_t pres[7];
    uint8_t mconfirm[16];
    uint8_t srand[16];
    uint8_t stk[16];
    bool stk_valid;
    bool keys_pending;          /* distribute keys once encrypted */
    /* LE Secure Connections */
    bool sc;
    uint8_t sc_priv[32];
    uint8_t sc_pub[64];
    uint8_t host_pub[64];
    uint8_t dhkey[32];
    uint8_t na[16];
    uint8_t nb[16];
    uint8_t sc_ltk[16];
    bool sc_ltk_valid;          /* the pairing produced sc_ltk */
    /* pairing method and the user's part in it */
    uint8_t method;
    bool auth;                  /* MITM protection */
    uint32_t passkey;
    bool passkey_known;
    bool user_ok;               /* numeric comparison confirmed */
    uint8_t tk[16];             /* legacy pairing */
    bool mconfirm_pending;      /* waiting for the passkey */
    int pk_round;               /* SC passkey entry: bit 0..19 */
    uint8_t cai[16];
    bool cai_pending;
    uint8_t ea[16];
    bool dhkey_pending;         /* waiting for the user's confirmation */
    uint8_t host_irk[16];
    /*
     * LE Secure Connections OOB data (Core Vol 3 Part H 2.3.5.6.4): ours,
     * whose key pair the pairings then use, and the host's
     */
    bool oob_local;
    uint8_t oob_r[16];
    uint8_t oob_c[16];
    bool oob_remote;
    uint8_t oob_remote_r[16];
    uint8_t oob_remote_c[16];
    bool oob_host_has_ours;     /* this pairing: the host's OOB flag */

    BTIOCap io_cap;
    BTPairUI ui;
    uint32_t ui_passkey;

    PeerBond bonds[8];
    int nbonds;
    bool persistent;            /* bonds are saved: random keys */
};

/* ------------------------------------------------------------------ */
/* Helpers                                                            */

static void peer_send(BTVirtPeer *p, uint16_t cid, const void *d, size_t len)
{
    trace_bt_virt_peer_tx(p->kind, cid, len);
    p->ops->send(p->opaque, cid, d, len);
}

static uint8_t next_ident(BTVirtPeer *p)
{
    if (++p->sig_ident == 0) {
        p->sig_ident = 1;
    }
    return p->sig_ident;
}

/*
 * e() of the Bluetooth security toolbox (AES-128).  Like Linux, keep all
 * values little-endian (as they are on the air) and swap around AES.
 */
static void bt_smp_e(const uint8_t k[16], uint8_t r[16])
{
    uint8_t kb[16], d[16];
    AES_KEY key;
    int i;

    for (i = 0; i < 16; i++) {
        kb[i] = k[15 - i];
        d[i] = r[15 - i];
    }
    AES_set_encrypt_key(kb, 128, &key);
    AES_encrypt(d, d, &key);
    for (i = 0; i < 16; i++) {
        r[i] = d[15 - i];
    }
}

/* c1 confirm value generation (Core Vol 3 Part H 2.2.3) */
static void bt_smp_c1(const uint8_t k[16], const uint8_t r[16],
                      const uint8_t preq[7], const uint8_t pres[7],
                      uint8_t iat, const uint8_t ia[6],
                      uint8_t rat, const uint8_t ra[6], uint8_t res[16])
{
    uint8_t p1[16], p2[16];
    int i;

    /* p1 = pres || preq || rat' || iat' */
    p1[0] = iat;
    p1[1] = rat;
    memcpy(p1 + 2, preq, 7);
    memcpy(p1 + 9, pres, 7);
    /* p2 = padding || ia || ra */
    memcpy(p2, ra, 6);
    memcpy(p2 + 6, ia, 6);
    memset(p2 + 12, 0, 4);

    for (i = 0; i < 16; i++) {
        res[i] = r[i] ^ p1[i];
    }
    bt_smp_e(k, res);
    for (i = 0; i < 16; i++) {
        res[i] ^= p2[i];
    }
    bt_smp_e(k, res);
}

/* s1 key generation function */
static void bt_smp_s1(const uint8_t k[16], const uint8_t r1[16],
                      const uint8_t r2[16], uint8_t out[16])
{
    memcpy(out, r2, 8);
    memcpy(out + 8, r1, 8);
    bt_smp_e(k, out);
}

/*
 * Keys the virtual devices "remember": derived from the device and host
 * addresses so that bonds survive a restart of QEMU.
 */
static void peer_derive_key(BTVirtPeer *p, const uint8_t host[6],
                            uint8_t salt, uint8_t out[16])
{
    static const uint8_t secret[16] = "QEMU-BT-virtpeer";

    memcpy(out, p->addr, 6);
    memcpy(out + 6, host, 6);
    out[12] = salt;
    out[13] = p->kind;
    out[14] = 0x5a;
    out[15] = 0xa5;
    bt_smp_e(secret, out);
}

/* The LTK/EDIV/Rand handed out in LE legacy pairing */
static void peer_ltk(BTVirtPeer *p, uint8_t ltk[16], uint16_t *ediv,
                     uint8_t rand[8])
{
    uint8_t t[16];

    if (p->persistent) {
        qemu_guest_getrandom_nofail(ltk, 16);
        qemu_guest_getrandom_nofail(t, 16);
    } else {
        peer_derive_key(p, p->host_addr, 0x02, ltk);
        peer_derive_key(p, p->host_addr, 0x03, t);
    }
    *ediv = lduw_le_p(t) ?: 1;
    memcpy(rand, t + 2, 8);
}

static bool peer_is_le(BTVirtPeer *p)
{
    return p->kind == BT_PEER_LE_PERIPHERAL || p->kind == BT_PEER_LE_HID;
}

/* A resolvable private address that @irk generated? */
static bool peer_rpa_match(const uint8_t irk[16], const uint8_t addr[6])
{
    uint8_t r[16] = { addr[3], addr[4], addr[5] };

    bt_smp_e(irk, r);
    return !memcmp(r, addr, 3);
}

static PeerBond *peer_bond_find(BTVirtPeer *p, const uint8_t host[6],
                                uint8_t host_type, bool le)
{
    int i;

    for (i = 0; i < p->nbonds; i++) {
        if (p->bonds[i].le == le && !memcmp(p->bonds[i].host, host, 6)) {
            return &p->bonds[i];
        }
    }
    if (le && host_type == 1 && (host[5] & 0xc0) == 0x40) {
        for (i = 0; i < p->nbonds; i++) {
            if (p->bonds[i].le && p->bonds[i].has_irk &&
                peer_rpa_match(p->bonds[i].irk, host)) {
                return &p->bonds[i];
            }
        }
    }
    return NULL;
}

static void peer_bond_del(BTVirtPeer *p, PeerBond *b)
{
    int i = b - p->bonds;

    memmove(b, b + 1, sizeof(*b) * (p->nbonds - i - 1));
    p->nbonds--;
}

/* A fresh bond with @host (replacing an older one) */
static PeerBond *peer_bond_new(BTVirtPeer *p, const uint8_t host[6], bool le)
{
    PeerBond *b = peer_bond_find(p, host, 0, le);

    if (b) {
        peer_bond_del(p, b);
    } else if (p->nbonds == ARRAY_SIZE(p->bonds)) {
        peer_bond_del(p, &p->bonds[0]);         /* forget the oldest */
    }
    b = &p->bonds[p->nbonds++];
    memset(b, 0, sizeof(*b));
    memcpy(b->host, host, 6);
    b->le = le;
    return b;
}

static void peer_bonds_changed(BTVirtPeer *p)
{
    if (p->ops->bonds_changed) {
        p->ops->bonds_changed(p->opaque);
    }
}

void bt_virt_peer_set_persistent(BTVirtPeer *p, bool persistent)
{
    p->persistent = persistent;
}

void bt_virt_peer_bonds_clear(BTVirtPeer *p)
{
    p->nbonds = 0;
}

static void hex_append(GString *out, const char *name, const uint8_t *d,
                       int len)
{
    int i;

    g_string_append_printf(out, " %s=", name);
    for (i = 0; i < len; i++) {
        g_string_append_printf(out, "%02x", d[i]);
    }
}

static void addr_append(GString *out, const char *name, const uint8_t *a)
{
    g_string_append_printf(out, " %s=%02X:%02X:%02X:%02X:%02X:%02X", name,
                           a[5], a[4], a[3], a[2], a[1], a[0]);
}

void bt_virt_peer_bonds_save(BTVirtPeer *p, GString *out)
{
    int i;

    for (i = 0; i < p->nbonds; i++) {
        PeerBond *b = &p->bonds[i];

        addr_append(out, "peer", p->addr);
        g_string_erase(out, out->len - 23, 1);  /* no space at the start */
        addr_append(out, "host", b->host);
        g_string_append_printf(out, " le=%d type=%u", b->le, b->key_type);
        hex_append(out, "key", b->key, 16);
        if (b->ediv) {
            g_string_append_printf(out, " ediv=%u", b->ediv);
            hex_append(out, "rand", b->rand, 8);
        }
        if (b->has_irk) {
            hex_append(out, "irk", b->irk, 16);
        }
        g_string_append_c(out, '\n');
    }
}

static bool parse_hex(const char *s, uint8_t *d, int len)
{
    int i;

    for (i = 0; i < len; i++) {
        if (!g_ascii_isxdigit(s[2 * i]) || !g_ascii_isxdigit(s[2 * i + 1])) {
            return false;
        }
        d[i] = g_ascii_xdigit_value(s[2 * i]) << 4 |
               g_ascii_xdigit_value(s[2 * i + 1]);
    }
    return !s[2 * len];
}

static bool parse_addr(const char *s, uint8_t a[6])
{
    unsigned v[6];
    int i;

    if (sscanf(s, "%2x:%2x:%2x:%2x:%2x:%2x", &v[5], &v[4], &v[3], &v[2],
               &v[1], &v[0]) != 6 || strlen(s) != 17) {
        return false;
    }
    for (i = 0; i < 6; i++) {
        a[i] = v[i];
    }
    return true;
}

/* A line from bt_virt_peer_bonds_save(); false if not ours or invalid */
bool bt_virt_peer_bond_load(BTVirtPeer *p, const char *line)
{
    g_auto(GStrv) tok = g_strsplit_set(line, " \t\r\n", -1);
    PeerBond b = { 0 };
    uint8_t addr[6];
    bool ok = false, have_key = false, have_host = false;
    unsigned v;
    int i;

    for (i = 0; tok[i]; i++) {
        char *t = tok[i], *val = strchr(t, '=');

        if (!*t) {
            continue;
        }
        if (!val) {
            return false;
        }
        *val++ = 0;
        if (!strcmp(t, "peer")) {
            ok = parse_addr(val, addr) && !memcmp(addr, p->addr, 6);
            if (!ok) {
                return false;
            }
        } else if (!strcmp(t, "host")) {
            have_host = parse_addr(val, b.host);
        } else if (!strcmp(t, "le")) {
            b.le = !strcmp(val, "1");
        } else if (!strcmp(t, "type") && sscanf(val, "%u", &v) == 1) {
            b.key_type = v;
        } else if (!strcmp(t, "key")) {
            have_key = parse_hex(val, b.key, 16);
        } else if (!strcmp(t, "ediv") && sscanf(val, "%u", &v) == 1) {
            b.ediv = v;
        } else if (!strcmp(t, "rand")) {
            parse_hex(val, b.rand, 8);
        } else if (!strcmp(t, "irk")) {
            b.has_irk = parse_hex(val, b.irk, 16);
        }
    }
    if (!ok || !have_key || !have_host) {
        return false;
    }
    *peer_bond_new(p, b.host, b.le) = b;
    return true;
}

bool bt_virt_peer_link_key(BTVirtPeer *p, const uint8_t host_addr[6],
                           uint8_t key[16])
{
    PeerBond *b = peer_bond_find(p, host_addr, 0, false);

    if (b) {
        memcpy(key, b->key, 16);
        return true;
    }
    if (p->persistent) {
        return false;
    }
    peer_derive_key(p, host_addr, 0x01, key);
    return true;
}

void bt_virt_peer_new_link_key(BTVirtPeer *p, const uint8_t host_addr[6],
                               uint8_t key_type, uint8_t key[16])
{
    PeerBond *b = peer_bond_new(p, host_addr, false);

    if (p->persistent) {
        qemu_guest_getrandom_nofail(key, 16);
    } else {
        peer_derive_key(p, host_addr, 0x01, key);
    }
    memcpy(b->key, key, 16);
    b->key_type = key_type;
    peer_bonds_changed(p);
}

uint16_t bt_virt_peer_appearance(BTVirtPeer *p)
{
    return p->appearance;
}

void bt_virt_peer_set_appearance(BTVirtPeer *p, uint16_t appearance)
{
    p->appearance = appearance;
    if (p->appearance_attr) {
        stw_le_p(p->appearance_attr->val, appearance);
    }
}

/* ---- pairing user interface ---- */

void bt_virt_peer_set_io_cap(BTVirtPeer *p, BTIOCap cap)
{
    p->io_cap = cap;
}

BTIOCap bt_virt_peer_io_cap(BTVirtPeer *p)
{
    return p->io_cap;
}

void bt_virt_peer_pair_show(BTVirtPeer *p, BTPairUI ui, uint32_t passkey)
{
    if (ui != p->ui || passkey != p->ui_passkey) {
        trace_bt_virt_peer_pair_ui(p->kind, ui, passkey);
    }
    p->ui = ui;
    p->ui_passkey = passkey;
}

BTPairUI bt_virt_peer_pair_ui(BTVirtPeer *p, uint32_t *passkey)
{
    *passkey = p->ui_passkey;
    return p->ui;
}

static void smp_user_answer(BTVirtPeer *p, BTPairUI ui, bool ok,
                            uint32_t passkey);

void bt_virt_peer_pair_answer(BTVirtPeer *p, bool ok, uint32_t passkey)
{
    BTPairUI ui = p->ui;

    if (ui == BT_PAIR_UI_NONE) {
        return;
    }
    if (ui != BT_PAIR_UI_DISPLAY || !ok) {
        bt_virt_peer_pair_show(p, BT_PAIR_UI_NONE, 0);
    }
    if (peer_is_le(p)) {
        smp_user_answer(p, ui, ok, passkey);
    } else if (p->ops->pair_reply) {
        p->ops->pair_reply(p->opaque, ok, passkey);
    }
}

/* ------------------------------------------------------------------ */
/* SDP data elements                                                  */

#define DE_UINT     1
#define DE_UUID     3
#define DE_TEXT     4
#define DE_BOOL     5
#define DE_SEQ      6
#define DE_ALT      7

typedef struct DEBuf {
    GByteArray *b;
    unsigned stack[8];
    int sp;
} DEBuf;

static void de_u8(DEBuf *d, uint8_t v)
{
    uint8_t x[2] = { DE_UINT << 3 | 0, v };
    g_byte_array_append(d->b, x, 2);
}

static void de_u16(DEBuf *d, uint16_t v)
{
    uint8_t x[3] = { DE_UINT << 3 | 1 };
    stw_be_p(&x[1], v);
    g_byte_array_append(d->b, x, 3);
}

static void de_u32(DEBuf *d, uint32_t v)
{
    uint8_t x[5] = { DE_UINT << 3 | 2 };
    stl_be_p(&x[1], v);
    g_byte_array_append(d->b, x, 5);
}

static void de_uuid16(DEBuf *d, uint16_t v)
{
    uint8_t x[3] = { DE_UUID << 3 | 1 };
    stw_be_p(&x[1], v);
    g_byte_array_append(d->b, x, 3);
}

static void de_bool(DEBuf *d, bool v)
{
    uint8_t x[2] = { DE_BOOL << 3 | 0, v };
    g_byte_array_append(d->b, x, 2);
}

static void de_bytes(DEBuf *d, const void *s, size_t len)
{
    uint8_t x[2] = { DE_TEXT << 3 | 5, len };
    assert(len < 256);
    g_byte_array_append(d->b, x, 2);
    g_byte_array_append(d->b, s, len);
}

static void de_str(DEBuf *d, const char *s)
{
    de_bytes(d, s, strlen(s));
}

static void de_seq(DEBuf *d)
{
    uint8_t x[3] = { DE_SEQ << 3 | 6 };
    assert(d->sp < ARRAY_SIZE(d->stack));
    d->stack[d->sp++] = d->b->len;
    g_byte_array_append(d->b, x, 3);
}

static void de_end(DEBuf *d)
{
    unsigned pos;

    assert(d->sp > 0);
    pos = d->stack[--d->sp];
    stw_be_p(&d->b->data[pos + 1], d->b->len - pos - 3);
}

/* Parse a data element header: returns header length or -1 */
static int de_hdr(const uint8_t *p, size_t avail, uint8_t *type,
                  uint32_t *dlen)
{
    static const uint8_t fixed[5] = { 1, 2, 4, 8, 16 };
    uint8_t t, sz;
    uint32_t l;
    int hl = 1;

    if (avail < 1) {
        return -1;
    }
    t = p[0] >> 3;
    sz = p[0] & 7;
    if (t == 0) {
        l = 0;
    } else if (sz < 5) {
        l = fixed[sz];
    } else if (sz == 5) {
        if (avail < 2) {
            return -1;
        }
        l = p[1];
        hl = 2;
    } else if (sz == 6) {
        if (avail < 3) {
            return -1;
        }
        l = lduw_be_p(p + 1);
        hl = 3;
    } else {
        if (avail < 5) {
            return -1;
        }
        l = ldl_be_p(p + 1);
        hl = 5;
    }
    if (l > avail - hl) {
        return -1;
    }
    *type = t;
    *dlen = l;
    return hl;
}

/* UUID data element body -> 32-bit short form (0 if not a SIG UUID) */
static uint32_t uuid_to_u32(const uint8_t *p, uint32_t len)
{
    static const uint8_t base[12] = {
        0x00, 0x00, 0x10, 0x00, 0x80, 0x00, 0x00, 0x80,
        0x5f, 0x9b, 0x34, 0xfb
    };

    switch (len) {
    case 2:
        return lduw_be_p(p);
    case 4:
        return ldl_be_p(p);
    case 16:
        return memcmp(p + 4, base, 12) ? 0 : ldl_be_p(p);
    default:
        return 0;
    }
}

static bool de_contains_uuid(const uint8_t *p, size_t len, uint32_t uuid)
{
    while (len) {
        uint8_t t;
        uint32_t l;
        int hl = de_hdr(p, len, &t, &l);

        if (hl < 0) {
            return false;
        }
        if (t == DE_UUID && uuid_to_u32(p + hl, l) == uuid) {
            return true;
        }
        if ((t == DE_SEQ || t == DE_ALT) &&
            de_contains_uuid(p + hl, l, uuid)) {
            return true;
        }
        p += hl + l;
        len -= hl + l;
    }
    return false;
}

static bool sdp_record_has_uuid(SdpRecord *r, uint32_t uuid)
{
    int i;

    for (i = 0; i < r->nattrs; i++) {
        if (de_contains_uuid(r->attrs[i].val->data, r->attrs[i].val->len,
                             uuid)) {
            return true;
        }
    }
    return false;
}

static void sdp_attr_begin(DEBuf *d)
{
    d->b = g_byte_array_new();
    d->sp = 0;
}

static void sdp_add_attr(SdpRecord *r, uint16_t id, DEBuf *d)
{
    assert(r->nattrs < SDP_MAX_ATTRS && d->sp == 0);
    r->attrs[r->nattrs].id = id;
    r->attrs[r->nattrs].val = d->b;
    r->nattrs++;
    d->b = NULL;
}

/*
 * Common attributes: handle, classes (one or two), protocol list (L2CAP
 * with @psm, then @proto2 with an optional version), browse group, profile
 */
static SdpRecord *sdp_record(BTVirtPeer *p, uint16_t svclass, uint16_t svclass2,
                             uint16_t psm, uint16_t proto2, uint16_t proto2_ver,
                             uint16_t profile, uint16_t profile_version)
{
    SdpRecord *r = &p->sdp[p->nsdp];
    DEBuf d;

    assert(p->nsdp < SDP_MAX_RECORDS);
    r->handle = p->nsdp ? 0x00010000 + p->nsdp - 1 : 0;
    p->nsdp++;

    sdp_attr_begin(&d);
    de_u32(&d, r->handle);
    sdp_add_attr(r, 0x0000, &d);

    sdp_attr_begin(&d);
    de_seq(&d);
    de_uuid16(&d, svclass);
    if (svclass2) {
        de_uuid16(&d, svclass2);
    }
    de_end(&d);
    sdp_add_attr(r, 0x0001, &d);

    sdp_attr_begin(&d);
    de_seq(&d);
    de_seq(&d);
    de_uuid16(&d, 0x0100);          /* L2CAP */
    de_u16(&d, psm);
    de_end(&d);
    de_seq(&d);
    de_uuid16(&d, proto2);
    if (proto2_ver) {
        de_u16(&d, proto2_ver);
    }
    de_end(&d);
    de_end(&d);
    sdp_add_attr(r, 0x0004, &d);

    sdp_attr_begin(&d);
    de_seq(&d);
    de_uuid16(&d, 0x1002);          /* PublicBrowseRoot */
    de_end(&d);
    sdp_add_attr(r, 0x0005, &d);

    if (profile_version) {
        sdp_attr_begin(&d);
        de_seq(&d);
        de_seq(&d);
        de_uuid16(&d, profile);
        de_u16(&d, profile_version);
        de_end(&d);
        de_end(&d);
        sdp_add_attr(r, 0x0009, &d);
    }
    return r;
}

static SdpRecord *sdp_new_record(BTVirtPeer *p, uint16_t svclass,
                                 uint16_t psm, uint16_t proto2,
                                 uint16_t profile_version)
{
    return sdp_record(p, svclass, 0, psm, proto2, 0, svclass,
                      profile_version);
}

static void sdp_add_u16(SdpRecord *r, uint16_t id, uint16_t v)
{
    DEBuf d;

    sdp_attr_begin(&d);
    de_u16(&d, v);
    sdp_add_attr(r, id, &d);
}

static void sdp_add_str(SdpRecord *r, uint16_t id, const char *v)
{
    DEBuf d;

    sdp_attr_begin(&d);
    de_str(&d, v);
    sdp_add_attr(r, id, &d);
}

/* A service on RFCOMM channel @channel */
static SdpRecord *sdp_rfcomm_record(BTVirtPeer *p, uint16_t svclass,
                                    uint16_t svclass2, uint8_t channel,
                                    uint16_t profile_version, const char *name)
{
    SdpRecord *r = &p->sdp[p->nsdp];
    DEBuf d;

    assert(p->nsdp < SDP_MAX_RECORDS);
    r->handle = 0x00010000 + p->nsdp - 1;
    p->nsdp++;
    sdp_attr_begin(&d);
    de_u32(&d, r->handle);
    sdp_add_attr(r, 0x0000, &d);
    sdp_attr_begin(&d);
    de_seq(&d);
    de_uuid16(&d, svclass);
    if (svclass2) {
        de_uuid16(&d, svclass2);
    }
    de_end(&d);
    sdp_add_attr(r, 0x0001, &d);
    sdp_attr_begin(&d);
    de_seq(&d);
    de_seq(&d);
    de_uuid16(&d, 0x0100);          /* L2CAP */
    de_end(&d);
    de_seq(&d);
    de_uuid16(&d, 0x0003);          /* RFCOMM */
    de_u8(&d, channel);
    de_end(&d);
    de_end(&d);
    sdp_add_attr(r, 0x0004, &d);
    sdp_attr_begin(&d);
    de_seq(&d);
    de_uuid16(&d, 0x1002);          /* PublicBrowseRoot */
    de_end(&d);
    sdp_add_attr(r, 0x0005, &d);
    sdp_attr_begin(&d);
    de_seq(&d);
    de_seq(&d);
    de_uuid16(&d, svclass);
    de_u16(&d, profile_version);
    de_end(&d);
    de_end(&d);
    sdp_add_attr(r, 0x0009, &d);
    sdp_add_str(r, 0x0100, name);
    return r;
}

/* The SDP server's own record (handle 0) */
static void sdp_build_server(BTVirtPeer *p)
{
    SdpRecord *r = sdp_new_record(p, 0x1000, PSM_SDP, 0x0001, 0);
    DEBuf d;

    sdp_attr_begin(&d);
    de_seq(&d);
    de_u16(&d, 0x0100);
    de_end(&d);
    sdp_add_attr(r, 0x0200, &d);
}

/* Device ID record (Linux Foundation vendor ID) */
static void sdp_build_device_id(BTVirtPeer *p, uint16_t product)
{
    SdpRecord *r = sdp_new_record(p, 0x1200, PSM_SDP, 0x0001, 0x0103);
    DEBuf d;

    sdp_add_u16(r, 0x0200, 0x0103);     /* SpecificationID */
    sdp_add_u16(r, 0x0201, 0x1d6b);     /* VendorID: Linux Foundation */
    sdp_add_u16(r, 0x0202, product);    /* ProductID */
    sdp_add_u16(r, 0x0203, 0x0100);     /* Version */
    sdp_attr_begin(&d);
    de_bool(&d, true);                  /* PrimaryRecord */
    sdp_add_attr(r, 0x0204, &d);
    sdp_add_u16(r, 0x0205, 0x0002);     /* VendorIDSource: USB IF */
}

/* Speaker: A2DP sink (AVDTP 1.3) and AVRCP 1.6 target and controller */
static void sdp_build_speaker(BTVirtPeer *p)
{
    SdpRecord *r;

    sdp_build_server(p);
    r = sdp_record(p, 0x110b, 0, PSM_AVDTP, 0x0019, 0x0103, 0x110d, 0x0103);
    sdp_add_u16(r, 0x0311, 0x0002);     /* SupportedFeatures: speaker */
    sdp_add_str(r, 0x0100, "Audio Sink");

    r = sdp_record(p, 0x110c, 0, PSM_AVCTP, 0x0017, 0x0104, 0x110e, 0x0106);
    sdp_add_u16(r, 0x0311, 0x0002);     /* category 2: amplifier */
    sdp_add_str(r, 0x0100, "AVRCP TG");

    r = sdp_record(p, 0x110e, 0x110f, PSM_AVCTP, 0x0017, 0x0104, 0x110e,
                   0x0106);
    sdp_add_u16(r, 0x0311, 0x0001);     /* category 1: player/recorder */
    sdp_add_str(r, 0x0100, "AVRCP CT");

    /* Hands-Free unit 1.7 (with Generic Audio) */
    r = sdp_rfcomm_record(p, 0x111e, 0x1203, HFP_CHANNEL, 0x0107,
                          "Hands-Free unit");
    /* SupportedFeatures: CLI presentation, remote volume, wide band */
    sdp_add_u16(r, 0x0311, 0x0034);

    sdp_build_device_id(p, 0x0248);
}

/* US keyboard with report ID 1: 8 modifier bits, 5 LEDs, 6 keys */
static const uint8_t hid_report_desc[] = {
    0x05, 0x01, 0x09, 0x06, 0xa1, 0x01, 0x85, 0x01,
    0x05, 0x07, 0x19, 0xe0, 0x29, 0xe7, 0x15, 0x00,
    0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
    0x95, 0x01, 0x75, 0x08, 0x81, 0x01,
    0x95, 0x05, 0x75, 0x01, 0x05, 0x08, 0x19, 0x01,
    0x29, 0x05, 0x91, 0x02, 0x95, 0x01, 0x75, 0x03, 0x91, 0x01,
    0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x25, 0x65,
    0x05, 0x07, 0x19, 0x00, 0x29, 0x65, 0x81, 0x00,
    0xc0
};

static void sdp_build_keyboard(BTVirtPeer *p)
{
    SdpRecord *r;
    DEBuf d;

    sdp_build_server(p);

    /* HID */
    r = sdp_new_record(p, 0x1124, PSM_HID_CTRL, 0x0011, 0x0101);
    sdp_attr_begin(&d);
    de_seq(&d);
    de_u16(&d, 0x656e);         /* "en" */
    de_u16(&d, 0x006a);         /* UTF-8 */
    de_u16(&d, 0x0100);
    de_end(&d);
    sdp_add_attr(r, 0x0006, &d);
    sdp_attr_begin(&d);
    de_seq(&d);
    de_seq(&d);
    de_seq(&d);
    de_uuid16(&d, 0x0100);
    de_u16(&d, PSM_HID_INTR);
    de_end(&d);
    de_seq(&d);
    de_uuid16(&d, 0x0011);
    de_end(&d);
    de_end(&d);
    de_end(&d);
    sdp_add_attr(r, 0x000d, &d);
    sdp_attr_begin(&d);
    de_str(&d, p->name);
    sdp_add_attr(r, 0x0100, &d);
    sdp_attr_begin(&d);
    de_str(&d, "Keyboard");
    sdp_add_attr(r, 0x0101, &d);
    sdp_attr_begin(&d);
    de_str(&d, "QEMU");
    sdp_add_attr(r, 0x0102, &d);
    sdp_attr_begin(&d);
    de_u16(&d, 0x0111);         /* HIDParserVersion */
    sdp_add_attr(r, 0x0201, &d);
    sdp_attr_begin(&d);
    de_u8(&d, 0x40);            /* HIDDeviceSubclass: keyboard */
    sdp_add_attr(r, 0x0202, &d);
    sdp_attr_begin(&d);
    de_u8(&d, 0x00);            /* HIDCountryCode */
    sdp_add_attr(r, 0x0203, &d);
    sdp_attr_begin(&d);
    de_bool(&d, true);          /* HIDVirtualCable */
    sdp_add_attr(r, 0x0204, &d);
    sdp_attr_begin(&d);
    de_bool(&d, true);          /* HIDReconnectInitiate */
    sdp_add_attr(r, 0x0205, &d);
    sdp_attr_begin(&d);
    de_seq(&d);
    de_seq(&d);
    de_u8(&d, 0x22);            /* Report descriptor */
    de_bytes(&d, hid_report_desc, sizeof(hid_report_desc));
    de_end(&d);
    de_end(&d);
    sdp_add_attr(r, 0x0206, &d);
    sdp_attr_begin(&d);
    de_seq(&d);
    de_seq(&d);
    de_u16(&d, 0x0409);
    de_u16(&d, 0x0100);
    de_end(&d);
    de_end(&d);
    sdp_add_attr(r, 0x0207, &d);
    sdp_attr_begin(&d);
    de_bool(&d, true);          /* HIDBatteryPower */
    sdp_add_attr(r, 0x0209, &d);
    sdp_attr_begin(&d);
    de_bool(&d, true);          /* HIDRemoteWake */
    sdp_add_attr(r, 0x020a, &d);
    sdp_attr_begin(&d);
    de_u16(&d, 0x0100);         /* HIDProfileVersion */
    sdp_add_attr(r, 0x020b, &d);
    sdp_attr_begin(&d);
    de_u16(&d, 0x0c80);         /* HIDSupervisionTimeout */
    sdp_add_attr(r, 0x020c, &d);
    sdp_attr_begin(&d);
    de_bool(&d, false);         /* HIDNormallyConnectable */
    sdp_add_attr(r, 0x020d, &d);
    sdp_attr_begin(&d);
    de_bool(&d, true);          /* HIDBootDevice */
    sdp_add_attr(r, 0x020e, &d);

    /* Serial Port (RFCOMM channel 1) */
    sdp_rfcomm_record(p, 0x1101, 0, SPP_CHANNEL, 0x0102, "QEMU Serial Port");

    sdp_build_device_id(p, 0x0246);
}

/* Parse a DES of UUIDs */
static int sdp_parse_uuids(const uint8_t *p, size_t len, uint32_t *uuids,
                           int max, size_t *used)
{
    uint8_t t;
    uint32_t l;
    int hl = de_hdr(p, len, &t, &l), n = 0;
    const uint8_t *q;
    size_t rem;

    if (hl < 0 || t != DE_SEQ) {
        return -1;
    }
    *used = hl + l;
    q = p + hl;
    rem = l;
    while (rem) {
        uint8_t et;
        uint32_t el;
        int ehl = de_hdr(q, rem, &et, &el);

        if (ehl < 0 || et != DE_UUID || n >= max) {
            return -1;
        }
        uuids[n++] = uuid_to_u32(q + ehl, el);
        q += ehl + el;
        rem -= ehl + el;
    }
    return n;
}

typedef struct SdpRange {
    uint16_t lo, hi;
} SdpRange;

static int sdp_parse_attr_ids(const uint8_t *p, size_t len, SdpRange *r,
                              int max, size_t *used)
{
    uint8_t t;
    uint32_t l;
    int hl = de_hdr(p, len, &t, &l), n = 0;
    const uint8_t *q;
    size_t rem;

    if (hl < 0 || t != DE_SEQ) {
        return -1;
    }
    *used = hl + l;
    q = p + hl;
    rem = l;
    while (rem) {
        uint8_t et;
        uint32_t el;
        int ehl = de_hdr(q, rem, &et, &el);

        if (ehl < 0 || et != DE_UINT || n >= max) {
            return -1;
        }
        if (el == 2) {
            r[n].lo = r[n].hi = lduw_be_p(q + ehl);
        } else if (el == 4) {
            r[n].lo = lduw_be_p(q + ehl);
            r[n].hi = lduw_be_p(q + ehl + 2);
        } else {
            return -1;
        }
        n++;
        q += ehl + el;
        rem -= ehl + el;
    }
    return n;
}

static bool sdp_record_matches(SdpRecord *r, const uint32_t *uuids, int n)
{
    int i;

    for (i = 0; i < n; i++) {
        if (!sdp_record_has_uuid(r, uuids[i])) {
            return false;
        }
    }
    return n > 0;
}

static void sdp_append_attr_list(SdpRecord *r, const SdpRange *rg, int nrg,
                                 DEBuf *d)
{
    int i, j;

    de_seq(d);
    for (i = 0; i < r->nattrs; i++) {
        for (j = 0; j < nrg; j++) {
            if (r->attrs[i].id >= rg[j].lo && r->attrs[i].id <= rg[j].hi) {
                de_u16(d, r->attrs[i].id);
                g_byte_array_append(d->b, r->attrs[i].val->data,
                                    r->attrs[i].val->len);
                break;
            }
        }
    }
    de_end(d);
}

static void sdp_send(BTVirtPeer *p, L2CAPChan *c, uint8_t pdu, uint16_t tid,
                     const uint8_t *params, size_t len)
{
    g_autofree uint8_t *buf = g_malloc(len + 5);

    buf[0] = pdu;
    stw_be_p(&buf[1], tid);
    stw_be_p(&buf[3], len);
    memcpy(&buf[5], params, len);
    peer_send(p, c->rcid, buf, len + 5);
}

static void sdp_error(BTVirtPeer *p, L2CAPChan *c, uint16_t tid, uint16_t err)
{
    uint8_t e[2];

    stw_be_p(e, err);
    sdp_send(p, c, 0x01, tid, e, 2);
}

/*
 * Send a slice of a (possibly long) attribute list response, using a
 * 2-byte offset as continuation state.
 */
static void sdp_send_partial(BTVirtPeer *p, L2CAPChan *c, uint8_t pdu,
                             uint16_t tid, GByteArray *full, uint16_t maxcnt,
                             const uint8_t *cont, size_t contlen)
{
    unsigned off = 0, n;
    g_autoptr(GByteArray) r = g_byte_array_new();
    uint8_t x[3];

    if (contlen && cont[0]) {
        if (cont[0] != 2 || contlen < 3) {
            sdp_error(p, c, tid, 0x0005);
            return;
        }
        off = lduw_be_p(cont + 1);
        if (off >= full->len) {
            sdp_error(p, c, tid, 0x0005);
            return;
        }
    }
    n = MIN(full->len - off, maxcnt);
    n = MIN(n, c->rmtu - 5 - 2 - 3);
    stw_be_p(x, n);
    g_byte_array_append(r, x, 2);
    g_byte_array_append(r, full->data + off, n);
    if (off + n < full->len) {
        x[0] = 2;
        stw_be_p(&x[1], off + n);
        g_byte_array_append(r, x, 3);
    } else {
        x[0] = 0;
        g_byte_array_append(r, x, 1);
    }
    sdp_send(p, c, pdu, tid, r->data, r->len);
}

static void sdp_recv(BTVirtPeer *p, L2CAPChan *c, const uint8_t *d,
                     size_t len)
{
    uint32_t uuids[12];
    SdpRange rg[16];
    uint16_t tid, plen, maxcnt;
    size_t used, used2;
    int nu, nr, i;
    uint8_t pdu;

    if (len < 5) {
        return;
    }
    pdu = d[0];
    tid = lduw_be_p(d + 1);
    plen = lduw_be_p(d + 3);
    d += 5;
    if (plen > len - 5) {
        sdp_error(p, c, tid, 0x0004);
        return;
    }
    len = plen;
    trace_bt_virt_peer_sdp(pdu, tid);

    switch (pdu) {
    case 0x02: { /* ServiceSearchRequest */
        g_autoptr(GByteArray) r = g_byte_array_new();
        uint8_t x[4];
        uint16_t cnt = 0;

        nu = sdp_parse_uuids(d, len, uuids, ARRAY_SIZE(uuids), &used);
        if (nu < 0 || len < used + 3) {
            sdp_error(p, c, tid, 0x0003);
            return;
        }
        maxcnt = lduw_be_p(d + used);
        g_byte_array_set_size(r, 4);
        for (i = 0; i < p->nsdp && cnt < maxcnt; i++) {
            if (sdp_record_matches(&p->sdp[i], uuids, nu)) {
                stl_be_p(x, p->sdp[i].handle);
                g_byte_array_append(r, x, 4);
                cnt++;
            }
        }
        stw_be_p(r->data, cnt);
        stw_be_p(r->data + 2, cnt);
        x[0] = 0;
        g_byte_array_append(r, x, 1);
        sdp_send(p, c, 0x03, tid, r->data, r->len);
        return;
    }
    case 0x04: { /* ServiceAttributeRequest */
        DEBuf b = { .b = g_byte_array_new() };
        SdpRecord *rec = NULL;
        uint32_t h;

        if (len < 6) {
            g_byte_array_free(b.b, true);
            sdp_error(p, c, tid, 0x0003);
            return;
        }
        h = ldl_be_p(d);
        maxcnt = lduw_be_p(d + 4);
        nr = sdp_parse_attr_ids(d + 6, len - 6, rg, ARRAY_SIZE(rg), &used);
        if (nr < 0 || len < 6 + used + 1) {
            g_byte_array_free(b.b, true);
            sdp_error(p, c, tid, 0x0003);
            return;
        }
        for (i = 0; i < p->nsdp; i++) {
            if (p->sdp[i].handle == h) {
                rec = &p->sdp[i];
            }
        }
        if (!rec) {
            g_byte_array_free(b.b, true);
            sdp_error(p, c, tid, 0x0002);
            return;
        }
        sdp_append_attr_list(rec, rg, nr, &b);
        sdp_send_partial(p, c, 0x05, tid, b.b, MAX(maxcnt, 7),
                         d + 6 + used, len - 6 - used);
        g_byte_array_free(b.b, true);
        return;
    }
    case 0x06: { /* ServiceSearchAttributeRequest */
        DEBuf b = { .b = g_byte_array_new() };

        nu = sdp_parse_uuids(d, len, uuids, ARRAY_SIZE(uuids), &used);
        if (nu < 0 || len < used + 2) {
            g_byte_array_free(b.b, true);
            sdp_error(p, c, tid, 0x0003);
            return;
        }
        maxcnt = lduw_be_p(d + used);
        nr = sdp_parse_attr_ids(d + used + 2, len - used - 2, rg,
                                ARRAY_SIZE(rg), &used2);
        if (nr < 0 || len < used + 2 + used2 + 1) {
            g_byte_array_free(b.b, true);
            sdp_error(p, c, tid, 0x0003);
            return;
        }
        de_seq(&b);
        for (i = 0; i < p->nsdp; i++) {
            if (sdp_record_matches(&p->sdp[i], uuids, nu)) {
                sdp_append_attr_list(&p->sdp[i], rg, nr, &b);
            }
        }
        de_end(&b);
        sdp_send_partial(p, c, 0x07, tid, b.b, MAX(maxcnt, 7),
                         d + used + 2 + used2, len - used - 2 - used2);
        g_byte_array_free(b.b, true);
        return;
    }
    default:
        sdp_error(p, c, tid, 0x0003);
        return;
    }
}

/* ------------------------------------------------------------------ */
/* HIDP keyboard                                                      */

#define HIDP_HANDSHAKE          0x00
#define HIDP_CONTROL            0x10
#define HIDP_GET_REPORT         0x40
#define HIDP_SET_REPORT         0x50
#define HIDP_GET_PROTOCOL       0x60
#define HIDP_SET_PROTOCOL       0x70
#define HIDP_DATA               0xa0

#define HIDP_HS_SUCCESS         0x00
#define HIDP_HS_INVALID_ID      0x02
#define HIDP_HS_UNSUPPORTED     0x03

#define HID_REPORT_INPUT        0x01
#define HID_REPORT_OUTPUT       0x02

#define HID_KEY_DELAY_MS        12

static bool gatt_notify(BTVirtPeer *p, uint16_t handle, const void *val,
                        size_t len);
static bool gatt_subscribed(BTVirtPeer *p, uint16_t handle);

static bool hid_ready(BTVirtPeer *p)
{
    if (p->kind == BT_PEER_LE_HID) {
        return p->connected && p->encrypted &&
               gatt_subscribed(p, p->hog_kbd_handle);
    }
    return p->hid_ctrl && p->hid_ctrl->open && p->hid_intr &&
           p->hid_intr->open;
}

static void hid_send_ctrl(BTVirtPeer *p, const uint8_t *d, size_t len)
{
    if (p->hid_ctrl && p->hid_ctrl->open) {
        peer_send(p, p->hid_ctrl->rcid, d, len);
    }
}

static void hid_handshake(BTVirtPeer *p, uint8_t code)
{
    uint8_t h = HIDP_HANDSHAKE | code;

    hid_send_ctrl(p, &h, 1);
}

static void hid_ctrl_recv(BTVirtPeer *p, const uint8_t *d, size_t len)
{
    uint8_t hdr, type, param, r[12];

    if (!len) {
        return;
    }
    hdr = d[0];
    type = hdr & 0xf0;
    param = hdr & 0x0f;
    trace_bt_virt_peer_hidp_ctrl(hdr);

    switch (type) {
    case HIDP_HANDSHAKE:
        break;
    case HIDP_CONTROL:
        if (param == 0x05) {            /* VIRTUAL_CABLE_UNPLUG */
            p->ops->disconnect(p->opaque);
        }
        break;
    case HIDP_GET_REPORT:
        if ((param & 3) == HID_REPORT_INPUT) {
            if (p->hid_protocol) {
                if (len >= 2 && d[1] != 1) {
                    hid_handshake(p, HIDP_HS_INVALID_ID);
                    break;
                }
                memset(r, 0, sizeof(r));
                r[0] = HIDP_DATA | HID_REPORT_INPUT;
                r[1] = 1;
                hid_send_ctrl(p, r, 10);
            } else {
                memset(r, 0, sizeof(r));
                r[0] = HIDP_DATA | HID_REPORT_INPUT;
                hid_send_ctrl(p, r, 9);
            }
        } else if ((param & 3) == HID_REPORT_OUTPUT) {
            r[0] = HIDP_DATA | HID_REPORT_OUTPUT;
            if (p->hid_protocol) {
                r[1] = 1;
                r[2] = p->hid_leds;
                hid_send_ctrl(p, r, 3);
            } else {
                r[1] = p->hid_leds;
                hid_send_ctrl(p, r, 2);
            }
        } else {
            hid_handshake(p, HIDP_HS_INVALID_ID);
        }
        break;
    case HIDP_SET_REPORT:
        if ((param & 3) == HID_REPORT_OUTPUT && len >= 2) {
            p->hid_leds = d[len - 1];
            trace_bt_virt_peer_hid_leds(p->hid_leds);
            hid_handshake(p, HIDP_HS_SUCCESS);
        } else {
            hid_handshake(p, HIDP_HS_INVALID_ID);
        }
        break;
    case HIDP_GET_PROTOCOL:
        r[0] = HIDP_DATA;
        r[1] = p->hid_protocol;
        hid_send_ctrl(p, r, 2);
        break;
    case HIDP_SET_PROTOCOL:
        p->hid_protocol = param & 1;
        hid_handshake(p, HIDP_HS_SUCCESS);
        break;
    default:
        hid_handshake(p, HIDP_HS_UNSUPPORTED);
        break;
    }
}

static void hid_intr_recv(BTVirtPeer *p, const uint8_t *d, size_t len)
{
    /* DATA | OUTPUT [report id] leds */
    if (len >= 2 && d[0] == (HIDP_DATA | HID_REPORT_OUTPUT)) {
        p->hid_leds = d[len - 1];
        trace_bt_virt_peer_hid_leds(p->hid_leds);
    }
}

static void hid_timer_cb(void *opaque)
{
    BTVirtPeer *p = opaque;
    uint8_t r[10];

    if (!hid_ready(p)) {
        return;
    }
    if (p->hid_queue->len < 8) {
        return;
    }
    r[0] = HIDP_DATA | HID_REPORT_INPUT;
    if (p->kind == BT_PEER_LE_HID) {
        gatt_notify(p, p->hog_kbd_handle, p->hid_queue->data, 8);
    } else if (p->hid_protocol) {
        r[1] = 1;
        memcpy(&r[2], p->hid_queue->data, 8);
        peer_send(p, p->hid_intr->rcid, r, 10);
    } else {
        memcpy(&r[1], p->hid_queue->data, 8);
        peer_send(p, p->hid_intr->rcid, r, 9);
    }
    g_byte_array_remove_range(p->hid_queue, 0, 8);
    if (p->hid_queue->len) {
        timer_mod(p->hid_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + HID_KEY_DELAY_MS);
    }
}

/* ASCII -> (modifier, usage) for a US layout */
static bool hid_ascii_to_usage(char ch, uint8_t *mod, uint8_t *key)
{
    static const char unshifted[] = "-=[]\\;'`,./";
    static const char shifted[] = "_+{}|:\"~<>?";
    static const uint8_t punct[] = {
        0x2d, 0x2e, 0x2f, 0x30, 0x31, 0x33, 0x34, 0x35, 0x36, 0x37, 0x38
    };
    static const char shnum[] = "!@#$%^&*()";
    const char *s;

    *mod = 0;
    if (ch >= 'a' && ch <= 'z') {
        *key = 0x04 + ch - 'a';
    } else if (ch >= 'A' && ch <= 'Z') {
        *mod = 0x02;
        *key = 0x04 + ch - 'A';
    } else if (ch >= '1' && ch <= '9') {
        *key = 0x1e + ch - '1';
    } else if (ch == '0') {
        *key = 0x27;
    } else if (ch == '\n' || ch == '\r') {
        *key = 0x28;
    } else if (ch == 0x1b) {
        *key = 0x29;
    } else if (ch == '\b') {
        *key = 0x2a;
    } else if (ch == '\t') {
        *key = 0x2b;
    } else if (ch == ' ') {
        *key = 0x2c;
    } else if (!ch) {
        return false;
    } else if (strchr(unshifted, ch)) {
        *key = punct[strchr(unshifted, ch) - unshifted];
    } else if (strchr(shifted, ch)) {
        *mod = 0x02;
        *key = punct[strchr(shifted, ch) - shifted];
    } else if (strchr(shnum, ch)) {
        s = strchr(shnum, ch);
        *mod = 0x02;
        *key = (s - shnum) == 9 ? 0x27 : 0x1e + (s - shnum);
    } else {
        return false;
    }
    return true;
}

bool bt_virt_peer_hid_connected(BTVirtPeer *p)
{
    return (p->kind == BT_PEER_HID_KEYBOARD || p->kind == BT_PEER_LE_HID) &&
           hid_ready(p);
}

bool bt_virt_peer_hid_type(BTVirtPeer *p, const char *text, Error **errp)
{
    uint8_t rep[8];
    bool was_idle;

    if (p->kind != BT_PEER_HID_KEYBOARD && p->kind != BT_PEER_LE_HID) {
        error_setg(errp, "not a keyboard");
        return false;
    }
    if (p->kind == BT_PEER_LE_HID && !hid_ready(p)) {
        error_setg(errp, "virtual LE keyboard is not connected (pair and "
                   "connect it in the guest first)");
        return false;
    }
    if (!p->connected && !p->ops->page_host(p->opaque)) {
        error_setg(errp, "virtual Bluetooth keyboard is not connected and "
                   "the host is not connectable (pair, trust and connect it "
                   "in the guest first)");
        return false;
    }
    if (p->hid_queue->len > 8 * 4096) {
        error_setg(errp, "virtual Bluetooth keyboard: too much pending text");
        return false;
    }
    was_idle = p->hid_queue->len == 0 || !hid_ready(p);
    for (; *text; text++) {
        char ch = *text;

        if (ch == '\\' && text[1]) {
            text++;
            switch (*text) {
            case 'n':
                ch = '\n';
                break;
            case 't':
                ch = '\t';
                break;
            case 'b':
                ch = '\b';
                break;
            case 'e':
                ch = 0x1b;
                break;
            default:
                ch = *text;
                break;
            }
        }
        memset(rep, 0, sizeof(rep));
        if (!hid_ascii_to_usage(ch, &rep[0], &rep[2])) {
            continue;
        }
        g_byte_array_append(p->hid_queue, rep, 8);     /* press */
        memset(rep, 0, sizeof(rep));
        g_byte_array_append(p->hid_queue, rep, 8);     /* release */
    }
    if (was_idle && p->hid_queue->len && hid_ready(p)) {
        timer_mod(p->hid_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + HID_KEY_DELAY_MS);
    }
    return true;
}

/* ------------------------------------------------------------------ */
/* RFCOMM: serial port (a loopback that echoes what the host sends),  */
/* or the hands-free unit's AT channel                                */

#define RFCOMM_SABM             0x2f
#define RFCOMM_UA               0x63
#define RFCOMM_DM               0x0f
#define RFCOMM_DISC             0x43
#define RFCOMM_UIH              0xef
#define RFCOMM_PF               0x10

#define RFCOMM_MCC_PN           0x20
#define RFCOMM_MCC_TEST         0x08
#define RFCOMM_MCC_FCON         0x28
#define RFCOMM_MCC_FCOFF        0x18
#define RFCOMM_MCC_MSC          0x38
#define RFCOMM_MCC_RPN          0x24
#define RFCOMM_MCC_RLS          0x14
#define RFCOMM_MCC_NSC          0x04

#define RFCOMM_RX_CREDITS       7

/* TS 07.10 FCS: reflected CRC-8 (x^8 + x^2 + x + 1), init 0xff */
static uint8_t rfcomm_fcs(const uint8_t *d, int len)
{
    uint8_t crc = 0xff;
    int i;

    while (len--) {
        crc ^= *d++;
        for (i = 0; i < 8; i++) {
            crc = crc & 1 ? (crc >> 1) ^ 0xe0 : crc >> 1;
        }
    }
    return 0xff - crc;
}

/*
 * Send one frame.  We are never the session initiator: commands and data
 * carry C/R = 0, responses (UA, DM) C/R = 1.  @credits >= 0 adds a credit
 * field (UIH with P/F set).
 */
static void rfcomm_send(BTVirtPeer *p, uint8_t dlci, uint8_t ctrl, bool cr,
                        int credits, const uint8_t *data, size_t len)
{
    g_autofree uint8_t *f = g_malloc(len + 6);
    size_t n = 0;

    if (!p->rfcomm || !p->rfcomm->open) {
        return;
    }
    f[n++] = (dlci << 2) | (cr << 1) | 1;
    f[n++] = ctrl | (credits >= 0 ? RFCOMM_PF : 0);
    if (len < 128) {
        f[n++] = (len << 1) | 1;
    } else {
        f[n++] = len << 1;
        f[n++] = len >> 7;
    }
    if (credits >= 0) {
        f[n++] = credits;
    }
    memcpy(f + n, data, len);
    n += len;
    f[n++] = rfcomm_fcs(f, ctrl == RFCOMM_UIH ? 2 : 3);
    peer_send(p, p->rfcomm->rcid, f, n);
}

static void rfcomm_mcc(BTVirtPeer *p, uint8_t type, bool cmd,
                       const uint8_t *val, size_t len)
{
    uint8_t m[16];

    m[0] = (type << 2) | (cmd << 1) | 1;
    m[1] = (len << 1) | 1;
    memcpy(&m[2], val, len);
    rfcomm_send(p, 0, RFCOMM_UIH, false, -1, m, len + 2);
}

/* Send queued data as far as the host's credits allow */
static void rfcomm_flush(BTVirtPeer *p)
{
    while (p->rfc_dlc_open && p->rfc_txq->len &&
           (!p->rfc_cfc || p->rfc_tx_credits > 0)) {
        size_t n = MIN(p->rfc_txq->len, p->rfc_mtu);

        rfcomm_send(p, SPP_DLCI, RFCOMM_UIH, false, -1, p->rfc_txq->data, n);
        g_byte_array_remove_range(p->rfc_txq, 0, n);
        p->rfc_tx_credits--;
    }
}

static void rfcomm_reset(BTVirtPeer *p)
{
    if (p->hfp && p->rfc_dlc_open) {
        bt_hfp_disconnected(p->hfp);
    }
    p->rfc_mux_open = p->rfc_dlc_open = p->rfc_cfc = false;
    p->rfc_mtu = 127;
    p->rfc_tx_credits = 0;
    g_byte_array_set_size(p->rfc_txq, 0);
}

static void rfcomm_mcc_recv(BTVirtPeer *p, const uint8_t *d, size_t len)
{
    uint8_t type, mlen, r[8];
    bool cmd;

    if (len < 2) {
        return;
    }
    type = d[0] >> 2;
    cmd = d[0] & 2;
    mlen = d[1] >> 1;
    d += 2;
    len -= 2;
    if (mlen > len) {
        return;
    }
    if (!cmd) {
        return;                         /* responses to our MSC etc. */
    }
    switch (type) {
    case RFCOMM_MCC_PN:
        if (mlen < 8) {
            return;
        }
        memcpy(r, d, 8);
        if (d[0] == SPP_DLCI) {
            p->rfc_cfc = (d[1] >> 4) == 0x0f;
            r[1] = p->rfc_cfc ? 0xe0 : 0x00;
            p->rfc_mtu = MIN(MAX(lduw_le_p(&d[4]), 23), 600);
            stw_le_p(&r[4], p->rfc_mtu);
            p->rfc_tx_credits = p->rfc_cfc ? d[7] & 7 : 0;
            r[7] = p->rfc_cfc ? RFCOMM_RX_CREDITS : 0;
        }
        rfcomm_mcc(p, RFCOMM_MCC_PN, false, r, 8);
        return;
    case RFCOMM_MCC_MSC:
    case RFCOMM_MCC_RPN:
    case RFCOMM_MCC_RLS:
    case RFCOMM_MCC_TEST:
    case RFCOMM_MCC_FCON:
    case RFCOMM_MCC_FCOFF:
        rfcomm_mcc(p, type, false, d, MIN(mlen, 8));
        return;
    default:
        r[0] = (type << 2) | 3;
        rfcomm_mcc(p, RFCOMM_MCC_NSC, false, r, 1);
        return;
    }
}

static void rfcomm_recv(BTVirtPeer *p, const uint8_t *d, size_t len)
{
    uint8_t dlci, ctrl, msc[2];
    size_t hl = 3, flen;
    int credits = 0;

    if (len < 4) {
        return;
    }
    dlci = d[0] >> 2;
    ctrl = d[1] & ~RFCOMM_PF;
    flen = d[2] >> 1;
    if (!(d[2] & 1)) {
        flen |= d[3] << 7;
        hl = 4;
    }
    if (ctrl == RFCOMM_UIH && (d[1] & RFCOMM_PF) && dlci) {
        credits = d[hl];
        hl++;
    }
    if (hl + flen + 1 > len) {
        return;
    }
    d += hl;

    switch (ctrl) {
    case RFCOMM_SABM:
        if (dlci == 0) {
            p->rfc_mux_open = true;
            rfcomm_send(p, 0, RFCOMM_UA | RFCOMM_PF, true, -1, NULL, 0);
        } else if (dlci == SPP_DLCI && p->rfc_mux_open) {
            p->rfc_dlc_open = true;
            rfcomm_send(p, dlci, RFCOMM_UA | RFCOMM_PF, true, -1, NULL, 0);
            msc[0] = (dlci << 2) | 3;   /* our modem status: RTC RTR DV */
            msc[1] = 0x8d;
            rfcomm_mcc(p, RFCOMM_MCC_MSC, true, msc, 2);
            if (p->hfp) {
                bt_hfp_connected(p->hfp);
            }
            rfcomm_flush(p);
        } else {
            rfcomm_send(p, dlci, RFCOMM_DM | RFCOMM_PF, true, -1, NULL, 0);
        }
        return;
    case RFCOMM_DISC:
        rfcomm_send(p, dlci, RFCOMM_UA | RFCOMM_PF, true, -1, NULL, 0);
        if (dlci == 0) {
            rfcomm_reset(p);
        } else if (dlci == SPP_DLCI) {
            if (p->hfp && p->rfc_dlc_open) {
                bt_hfp_disconnected(p->hfp);
            }
            p->rfc_dlc_open = false;
            g_byte_array_set_size(p->rfc_txq, 0);
        }
        return;
    case RFCOMM_UIH:
        if (dlci == 0) {
            rfcomm_mcc_recv(p, d, flen);
            return;
        }
        if (dlci != SPP_DLCI || !p->rfc_dlc_open) {
            return;
        }
        p->rfc_tx_credits += credits;
        if (flen) {
            if (p->hfp) {
                bt_hfp_at_recv(p->hfp, d, flen);
            } else {
                trace_bt_virt_peer_spp(flen);
                g_byte_array_append(p->rfc_txq, d, flen);   /* echo */
            }
            if (p->rfc_cfc) {
                /* the host used one of our credits: hand it back */
                rfcomm_send(p, SPP_DLCI, RFCOMM_UIH, false, 1, NULL, 0);
            }
        }
        rfcomm_flush(p);
        return;
    default:
        return;
    }
}

bool bt_virt_peer_spp_send(BTVirtPeer *p, const char *text, Error **errp)
{
    if (p->kind != BT_PEER_HID_KEYBOARD || !p->rfc_dlc_open) {
        error_setg(errp, "virtual Bluetooth serial port is not connected");
        return false;
    }
    g_byte_array_append(p->rfc_txq, (const uint8_t *)text, strlen(text));
    rfcomm_flush(p);
    return true;
}

/* ------------------------------------------------------------------ */
/* L2CAP (BR/EDR dynamic channels)                                    */

static L2CAPChan *chan_by_lcid(BTVirtPeer *p, uint16_t lcid)
{
    int i;

    for (i = 0; i < MAX_CHANS; i++) {
        if (p->chans[i].used && p->chans[i].lcid == lcid) {
            return &p->chans[i];
        }
    }
    return NULL;
}

static L2CAPChan *chan_alloc(BTVirtPeer *p, uint16_t psm, uint16_t rcid)
{
    L2CAPChan *c;
    int i;

    for (i = 0; i < MAX_CHANS; i++) {
        c = &p->chans[i];
        if (!c->used) {
            memset(c, 0, sizeof(*c));
            c->used = true;
            c->psm = psm;
            c->lcid = L2CAP_CID_DYN_START + i;
            c->rcid = rcid;
            c->rmtu = L2CAP_DEFAULT_MTU;
            return c;
        }
    }
    return NULL;
}

static void l2cap_sig_send(BTVirtPeer *p, uint16_t cid, uint8_t code,
                           uint8_t ident, const void *data, size_t len);

/* Device-initiated channel (HIDP after paging the host) */
static void chan_connect(BTVirtPeer *p, uint16_t psm)
{
    L2CAPChan *c = chan_alloc(p, psm, 0);
    uint8_t r[4];

    if (!c) {
        return;
    }
    stw_le_p(&r[0], psm);
    stw_le_p(&r[2], c->lcid);
    l2cap_sig_send(p, L2CAP_CID_SIGNALING, L2CAP_CONN_REQ, next_ident(p),
                   r, 4);
}

static void chan_send_conf_req(BTVirtPeer *p, L2CAPChan *c)
{
    uint8_t r[8];

    stw_le_p(&r[0], c->rcid);
    stw_le_p(&r[2], 0);
    r[4] = 0x01;                        /* MTU */
    r[5] = 2;
    stw_le_p(&r[6], c->psm == PSM_AVDTP ? L2CAP_AVDTP_MTU : L2CAP_DEFAULT_MTU);
    l2cap_sig_send(p, L2CAP_CID_SIGNALING, L2CAP_CONF_REQ, next_ident(p),
                   r, 8);
}

static void chan_opened(BTVirtPeer *p, L2CAPChan *c)
{
    c->open = true;
    trace_bt_virt_peer_chan(c->psm, c->lcid, c->rcid, 1);
    if (c->psm == PSM_HID_CTRL) {
        p->hid_ctrl = c;
        if (p->initiator && !p->hid_intr) {
            chan_connect(p, PSM_HID_INTR);
        }
    } else if (c->psm == PSM_HID_INTR) {
        p->hid_intr = c;
    } else if (c->psm == PSM_RFCOMM) {
        p->rfcomm = c;
        rfcomm_reset(p);
    } else if (c->psm == PSM_AVDTP || c->psm == PSM_AVCTP) {
        bt_a2dp_chan_opened(p->a2dp, c->psm, c->lcid, c->rcid, c->rmtu);
    }
    if (hid_ready(p) && p->hid_queue->len) {
        /* give the host a moment to create its input device */
        timer_mod(p->hid_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 500);
    }
}

static void chan_close(BTVirtPeer *p, L2CAPChan *c)
{
    trace_bt_virt_peer_chan(c->psm, c->lcid, c->rcid, 0);
    if (p->hid_ctrl == c) {
        p->hid_ctrl = NULL;
    }
    if (p->hid_intr == c) {
        p->hid_intr = NULL;
    }
    if (p->rfcomm == c) {
        p->rfcomm = NULL;
        rfcomm_reset(p);
    }
    if (p->a2dp && c->open && (c->psm == PSM_AVDTP || c->psm == PSM_AVCTP)) {
        bt_a2dp_chan_closed(p->a2dp, c->lcid);
    }
    memset(c, 0, sizeof(*c));
}

static void l2cap_sig_send(BTVirtPeer *p, uint16_t cid, uint8_t code,
                           uint8_t ident, const void *data, size_t len)
{
    uint8_t buf[80];

    len = MIN(len, sizeof(buf) - 4);
    buf[0] = code;
    buf[1] = ident;
    stw_le_p(&buf[2], len);
    memcpy(&buf[4], data, len);
    peer_send(p, cid, buf, len + 4);
}

/* Services the device accepts connections for */
static bool peer_psm_ok(BTVirtPeer *p, uint16_t psm)
{
    if (psm == PSM_SDP) {
        return true;
    }
    if (p->kind == BT_PEER_A2DP_SINK) {
        return psm == PSM_AVDTP || psm == PSM_AVCTP ||
               (psm == PSM_RFCOMM && !p->rfcomm);
    }
    return psm == PSM_HID_CTRL || psm == PSM_HID_INTR ||
           (psm == PSM_RFCOMM && !p->rfcomm);
}

static void l2cap_sig_cmd(BTVirtPeer *p, uint8_t code, uint8_t ident,
                          const uint8_t *d, size_t len)
{
    uint8_t r[16];
    L2CAPChan *c;

    switch (code) {
    case L2CAP_CONN_REQ: {
        uint16_t psm, scid, result = 0;

        if (len < 4) {
            goto reject;
        }
        psm = lduw_le_p(d);
        scid = lduw_le_p(d + 2);
        c = NULL;
        if (peer_psm_ok(p, psm)) {
            c = chan_alloc(p, psm, scid);
            if (!c) {
                result = 0x0004;        /* no resources */
            }
        } else {
            result = 0x0002;            /* PSM not supported */
        }
        stw_le_p(&r[0], c ? c->lcid : 0);
        stw_le_p(&r[2], scid);
        stw_le_p(&r[4], result);
        stw_le_p(&r[6], 0);
        l2cap_sig_send(p, L2CAP_CID_SIGNALING, L2CAP_CONN_RSP, ident, r, 8);
        if (c) {
            chan_send_conf_req(p, c);
        }
        return;
    }
    case L2CAP_CONN_RSP: {
        uint16_t result;

        if (len < 8) {
            return;
        }
        c = chan_by_lcid(p, lduw_le_p(d + 2));
        result = lduw_le_p(d + 4);
        if (!c || c->rcid || result == 0x0001) {
            return;                     /* unknown, or pending */
        }
        if (result) {
            bool ctrl = c->psm == PSM_HID_CTRL;

            chan_close(p, c);
            if (ctrl && p->initiator) {
                p->ops->disconnect(p->opaque);
            }
            return;
        }
        c->rcid = lduw_le_p(d);
        chan_send_conf_req(p, c);
        return;
    }
    case L2CAP_CONF_REQ: {
        size_t o;

        if (len < 4) {
            goto reject;
        }
        c = chan_by_lcid(p, lduw_le_p(d));
        if (!c) {
            stw_le_p(&r[0], 0x0002);    /* invalid CID */
            stw_le_p(&r[2], lduw_le_p(d));
            stw_le_p(&r[4], 0);
            l2cap_sig_send(p, L2CAP_CID_SIGNALING, L2CAP_CMD_REJECT, ident,
                           r, 6);
            return;
        }
        for (o = 4; o + 2 <= len && o + 2 + d[o + 1] <= len;
             o += 2 + d[o + 1]) {
            if ((d[o] & 0x7f) == 0x01 && d[o + 1] == 2) {
                c->rmtu = MAX(lduw_le_p(&d[o + 2]), 48);
            }
        }
        stw_le_p(&r[0], c->rcid);
        stw_le_p(&r[2], 0);
        stw_le_p(&r[4], 0);             /* success */
        l2cap_sig_send(p, L2CAP_CID_SIGNALING, L2CAP_CONF_RSP, ident, r, 6);
        c->conf_in_done = true;
        if (c->conf_out_done && !c->open) {
            chan_opened(p, c);
        }
        return;
    }
    case L2CAP_CONF_RSP:
        if (len < 6) {
            return;
        }
        c = chan_by_lcid(p, lduw_le_p(d));
        if (c) {
            c->conf_out_done = true;
            if (c->conf_in_done && !c->open) {
                chan_opened(p, c);
            }
        }
        return;
    case L2CAP_DISCONN_REQ:
        if (len < 4) {
            goto reject;
        }
        c = chan_by_lcid(p, lduw_le_p(d));
        memcpy(r, d, 4);
        l2cap_sig_send(p, L2CAP_CID_SIGNALING, L2CAP_DISCONN_RSP, ident,
                       r, 4);
        if (c) {
            chan_close(p, c);
        }
        return;
    case L2CAP_DISCONN_RSP:
    case L2CAP_CMD_REJECT:
    case L2CAP_ECHO_RSP:
    case L2CAP_INFO_RSP:
        return;
    case L2CAP_ECHO_REQ:
        l2cap_sig_send(p, L2CAP_CID_SIGNALING, L2CAP_ECHO_RSP, ident, d, len);
        return;
    case L2CAP_INFO_REQ: {
        uint16_t type;
        size_t rlen = 4;

        if (len < 2) {
            goto reject;
        }
        type = lduw_le_p(d);
        stw_le_p(&r[0], type);
        stw_le_p(&r[2], 0);
        if (type == 0x0001) {           /* connectionless MTU */
            stw_le_p(&r[4], L2CAP_DEFAULT_MTU);
            rlen = 6;
        } else if (type == 0x0002) {    /* extended features: basic only */
            stl_le_p(&r[4], 0);
            rlen = 8;
        } else {
            stw_le_p(&r[2], 1);         /* not supported */
        }
        l2cap_sig_send(p, L2CAP_CID_SIGNALING, L2CAP_INFO_RSP, ident, r, rlen);
        return;
    }
    default:
        break;
    }
reject:
    memset(r, 0, 2);                    /* command not understood */
    l2cap_sig_send(p, L2CAP_CID_SIGNALING, L2CAP_CMD_REJECT, ident, r, 2);
}

static void l2cap_sig_recv(BTVirtPeer *p, const uint8_t *d, size_t len)
{
    while (len >= 4) {
        uint8_t code = d[0], ident = d[1];
        uint16_t clen = lduw_le_p(d + 2);

        if (clen > len - 4) {
            return;
        }
        trace_bt_virt_peer_l2cap_sig(code, ident, clen);
        l2cap_sig_cmd(p, code, ident, d + 4, clen);
        d += 4 + clen;
        len -= 4 + clen;
    }
}

/* LE signalling: we never accept LE credit based channels */
static void l2cap_le_sig_recv(BTVirtPeer *p, const uint8_t *d, size_t len)
{
    uint8_t r[10];

    if (len < 4) {
        return;
    }
    trace_bt_virt_peer_l2cap_sig(d[0], d[1], lduw_le_p(d + 2));
    switch (d[0]) {
    case L2CAP_CMD_REJECT:
    case L2CAP_CONN_PARAM_RSP:
    case L2CAP_DISCONN_RSP:
        return;
    case L2CAP_LE_CONN_REQ:
        memset(r, 0, sizeof(r));
        stw_le_p(&r[8], 0x0002);        /* SPSM not supported */
        l2cap_sig_send(p, L2CAP_CID_LE_SIGNALING, L2CAP_LE_CONN_RSP, d[1],
                       r, 10);
        return;
    default:
        memset(r, 0, 2);
        l2cap_sig_send(p, L2CAP_CID_LE_SIGNALING, L2CAP_CMD_REJECT, d[1],
                       r, 2);
        return;
    }
}

/* ------------------------------------------------------------------ */
/* GATT server                                                        */

static GattAttr *gatt_add(BTVirtPeer *p, uint16_t type, uint8_t perm,
                          const void *val, size_t len)
{
    GattAttr *a = &p->gatt[p->ngatt];

    assert(p->ngatt < GATT_MAX_ATTRS && len <= GATT_MAX_VAL);
    a->handle = ++p->ngatt;
    a->type = type;
    a->perm = perm;
    a->len = len;
    memcpy(a->val, val, len);
    return a;
}

static void gatt_service(BTVirtPeer *p, uint16_t uuid)
{
    uint8_t v[2];

    stw_le_p(v, uuid);
    gatt_add(p, 0x2800, GATT_PERM_READ, v, 2);
}

/* Characteristic declaration + value; returns the value attribute */
static GattAttr *gatt_char(BTVirtPeer *p, uint16_t uuid, uint8_t props,
                           uint8_t perm, const void *val, size_t len)
{
    uint8_t decl[5];

    decl[0] = props;
    stw_le_p(&decl[1], p->ngatt + 2);
    stw_le_p(&decl[3], uuid);
    gatt_add(p, 0x2803, GATT_PERM_READ, decl, 5);
    return gatt_add(p, uuid, perm, val, len);
}

/* Mouse (report ID 1) and keyboard with LEDs (report ID 2) */
static const uint8_t hog_report_map[] = {
    0x05, 0x01, 0x09, 0x02, 0xa1, 0x01, 0x85, 0x01,
    0x09, 0x01, 0xa1, 0x00, 0x05, 0x09, 0x19, 0x01,
    0x29, 0x03, 0x15, 0x00, 0x25, 0x01, 0x95, 0x03,
    0x75, 0x01, 0x81, 0x02, 0x95, 0x01, 0x75, 0x05,
    0x81, 0x01, 0x05, 0x01, 0x09, 0x30, 0x09, 0x31,
    0x09, 0x38, 0x15, 0x81, 0x25, 0x7f, 0x75, 0x08,
    0x95, 0x03, 0x81, 0x06, 0xc0, 0xc0,
    0x05, 0x01, 0x09, 0x06, 0xa1, 0x01, 0x85, 0x02,
    0x05, 0x07, 0x19, 0xe0, 0x29, 0xe7, 0x15, 0x00,
    0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
    0x95, 0x01, 0x75, 0x08, 0x81, 0x01,
    0x95, 0x05, 0x75, 0x01, 0x05, 0x08, 0x19, 0x01,
    0x29, 0x05, 0x91, 0x02, 0x95, 0x01, 0x75, 0x03, 0x91, 0x01,
    0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x25, 0x65,
    0x05, 0x07, 0x19, 0x00, 0x29, 0x65, 0x81, 0x00,
    0xc0
};

/* Report characteristic, its CCC (if notifiable) and Report Reference */
static uint16_t gatt_hid_report(BTVirtPeer *p, uint8_t id, uint8_t type,
                                size_t len)
{
    static const uint8_t zero[8];
    uint8_t rw = GATT_PERM_READ | GATT_PERM_WRITE | GATT_PERM_ENC;
    uint8_t ref[2] = { id, type };
    uint16_t h;

    h = gatt_char(p, 0x2a4d, type == 1 ? 0x12 : 0x0e,
                  type == 1 ? GATT_PERM_READ | GATT_PERM_ENC : rw,
                  zero, len)->handle;
    if (type == 1) {
        gatt_add(p, 0x2902, rw, zero, 2);
    }
    gatt_add(p, 0x2908, GATT_PERM_READ | GATT_PERM_ENC, ref, 2);
    return h;
}

static void gatt_build(BTVirtPeer *p)
{
    static const uint8_t zero2[2];
    static const uint8_t svc_changed[4] = { 0x01, 0x00, 0xff, 0xff };
    bool hid = p->kind == BT_PEER_LE_HID;
    const char *model = hid ? "Virtual LE Mouse" : "Virtual LE Peripheral";
    uint8_t pnp[7] = { 0x02 };          /* USB IF vendor ID source */
    uint8_t v[4];

    gatt_service(p, 0x1800);            /* GAP */
    gatt_char(p, 0x2a00, 0x02, GATT_PERM_READ, p->name, strlen(p->name));
    stw_le_p(v, p->appearance);
    p->appearance_attr = gatt_char(p, 0x2a01, 0x02, GATT_PERM_READ, v, 2);

    gatt_service(p, 0x1801);            /* GATT */
    gatt_char(p, 0x2a05, 0x20, 0, svc_changed, 4);
    gatt_add(p, 0x2902, GATT_PERM_READ | GATT_PERM_WRITE, zero2, 2);

    gatt_service(p, 0x180a);            /* Device Information */
    gatt_char(p, 0x2a29, 0x02, GATT_PERM_READ, "QEMU", 4);
    gatt_char(p, 0x2a24, 0x02, GATT_PERM_READ, model, strlen(model));
    gatt_char(p, 0x2a25, 0x02, GATT_PERM_READ, "0002", 4);
    gatt_char(p, 0x2a26, 0x02, GATT_PERM_READ, "1.0", 3);
    stw_le_p(&pnp[1], 0x1d6b);
    stw_le_p(&pnp[3], hid ? 0x0249 : 0x0247);
    stw_le_p(&pnp[5], 0x0100);
    gatt_char(p, 0x2a50, 0x02, GATT_PERM_READ, pnp, 7);

    gatt_service(p, 0x180f);            /* Battery */
    p->battery_handle =
        gatt_char(p, 0x2a19, 0x12, GATT_PERM_READ, &p->battery, 1)->handle;
    p->battery_ccc_handle =
        gatt_add(p, 0x2902, GATT_PERM_READ | GATT_PERM_WRITE, zero2,
                 2)->handle;

    if (!hid) {
        return;
    }
    gatt_service(p, 0x1812);            /* HID */
    v[0] = 1;                           /* report protocol */
    gatt_char(p, 0x2a4e, 0x06, GATT_PERM_READ | GATT_PERM_WRITE |
              GATT_PERM_ENC, v, 1);
    gatt_char(p, 0x2a4b, 0x02, GATT_PERM_READ | GATT_PERM_ENC,
              hog_report_map, sizeof(hog_report_map));
    p->hog_mouse_handle = gatt_hid_report(p, 1, 1, 4);
    p->hog_kbd_handle = gatt_hid_report(p, 2, 1, 8);
    p->hog_leds_handle = gatt_hid_report(p, 2, 2, 1);
    stw_le_p(v, 0x0111);                /* HID Information: bcdHID */
    v[2] = 0;                           /* country */
    v[3] = 0x02;                        /* normally connectable */
    gatt_char(p, 0x2a4a, 0x02, GATT_PERM_READ | GATT_PERM_ENC, v, 4);
    v[0] = 0;
    gatt_char(p, 0x2a4c, 0x04, GATT_PERM_WRITE | GATT_PERM_ENC, v, 1);
}

static GattAttr *gatt_find(BTVirtPeer *p, uint16_t handle)
{
    return handle >= 1 && handle <= p->ngatt ? &p->gatt[handle - 1] : NULL;
}

/* Last handle of the service starting at index i */
static uint16_t gatt_group_end(BTVirtPeer *p, int i)
{
    for (i++; i < p->ngatt; i++) {
        if (p->gatt[i].type == 0x2800 || p->gatt[i].type == 0x2801) {
            return p->gatt[i].handle - 1;
        }
    }
    return 0xffff;
}

static void att_send(BTVirtPeer *p, const uint8_t *d, size_t len)
{
    peer_send(p, L2CAP_CID_ATT, d, len);
}

static void att_error(BTVirtPeer *p, uint8_t op, uint16_t handle, uint8_t err)
{
    uint8_t r[5] = { 0x01, op };

    stw_le_p(&r[2], handle);
    r[4] = err;
    att_send(p, r, 5);
}

static uint8_t att_check(BTVirtPeer *p, GattAttr *a, uint8_t need)
{
    if (!(a->perm & need)) {
        return need == GATT_PERM_READ ? 0x02 : 0x03;
    }
    if ((a->perm & GATT_PERM_ENC) && !p->encrypted) {
        return 0x05;                    /* insufficient authentication */
    }
    return 0;
}

static bool att_uuid16(const uint8_t *d, size_t len, uint16_t *uuid)
{
    static const uint8_t base[12] = {
        0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80, 0x00, 0x10, 0x00, 0x00
    };

    if (len == 2) {
        *uuid = lduw_le_p(d);
        return true;
    }
    if (len == 16 && !memcmp(d, base, 12) && !lduw_le_p(d + 14)) {
        *uuid = lduw_le_p(d + 12);
        return true;
    }
    return false;
}

static void att_recv(BTVirtPeer *p, const uint8_t *d, size_t len)
{
    uint8_t r[ATT_SERVER_MTU];
    uint16_t start, end, uuid, h;
    size_t n = 0, elen = 0;
    GattAttr *a;
    uint8_t op, err;
    int i;

    if (!len) {
        return;
    }
    op = d[0];
    trace_bt_virt_peer_att(op, len > 2 ? lduw_le_p(d + 1) : 0);

    switch (op) {
    case 0x02: /* Exchange MTU */
        if (len < 3) {
            goto invalid_pdu;
        }
        p->att_mtu = MIN(MAX(lduw_le_p(d + 1), 23), ATT_SERVER_MTU);
        r[0] = 0x03;
        stw_le_p(&r[1], ATT_SERVER_MTU);
        att_send(p, r, 3);
        return;

    case 0x04: /* Find Information */
        if (len < 5) {
            goto invalid_pdu;
        }
        start = lduw_le_p(d + 1);
        end = lduw_le_p(d + 3);
        if (!start || start > end) {
            att_error(p, op, start, 0x01);
            return;
        }
        r[0] = 0x05;
        r[1] = 0x01;                    /* 16-bit UUIDs */
        n = 2;
        for (i = start - 1; i < p->ngatt && p->gatt[i].handle <= end &&
             n + 4 <= p->att_mtu; i++) {
            stw_le_p(&r[n], p->gatt[i].handle);
            stw_le_p(&r[n + 2], p->gatt[i].type);
            n += 4;
        }
        if (n == 2) {
            att_error(p, op, start, 0x0a);
            return;
        }
        att_send(p, r, n);
        return;

    case 0x06: /* Find By Type Value */
        if (len < 7) {
            goto invalid_pdu;
        }
        start = lduw_le_p(d + 1);
        end = lduw_le_p(d + 3);
        uuid = lduw_le_p(d + 5);
        if (!start || start > end) {
            att_error(p, op, start, 0x01);
            return;
        }
        r[0] = 0x07;
        n = 1;
        for (i = start - 1; i < p->ngatt && p->gatt[i].handle <= end &&
             n + 4 <= p->att_mtu; i++) {
            a = &p->gatt[i];
            if (a->type == uuid && a->len == len - 7 &&
                !memcmp(a->val, d + 7, a->len)) {
                stw_le_p(&r[n], a->handle);
                stw_le_p(&r[n + 2], (uuid == 0x2800 || uuid == 0x2801) ?
                         gatt_group_end(p, i) : a->handle);
                n += 4;
            }
        }
        if (n == 1) {
            att_error(p, op, start, 0x0a);
            return;
        }
        att_send(p, r, n);
        return;

    case 0x08: /* Read By Type */
        if (len != 7 && len != 21) {
            goto invalid_pdu;
        }
        start = lduw_le_p(d + 1);
        end = lduw_le_p(d + 3);
        if (!start || start > end) {
            att_error(p, op, start, 0x01);
            return;
        }
        if (!att_uuid16(d + 5, len - 5, &uuid)) {
            att_error(p, op, start, 0x0a);
            return;
        }
        r[0] = 0x09;
        n = 2;
        for (i = start - 1; i < p->ngatt && p->gatt[i].handle <= end; i++) {
            size_t vlen;

            a = &p->gatt[i];
            if (a->type != uuid) {
                continue;
            }
            err = att_check(p, a, GATT_PERM_READ);
            if (err) {
                if (n == 2) {
                    att_error(p, op, a->handle, err);
                    return;
                }
                break;
            }
            vlen = MIN(a->len, MIN(p->att_mtu - 4, 253));
            if (!elen) {
                elen = vlen + 2;
            } else if (vlen + 2 != elen || n + elen > p->att_mtu) {
                break;
            }
            stw_le_p(&r[n], a->handle);
            memcpy(&r[n + 2], a->val, vlen);
            n += elen;
        }
        if (n == 2) {
            att_error(p, op, start, 0x0a);
            return;
        }
        r[1] = elen;
        att_send(p, r, n);
        return;

    case 0x0a: /* Read */
    case 0x0c: /* Read Blob */
        if (len < (op == 0x0a ? 3 : 5)) {
            goto invalid_pdu;
        }
        h = lduw_le_p(d + 1);
        a = gatt_find(p, h);
        if (!a) {
            att_error(p, op, h, 0x01);
            return;
        }
        err = att_check(p, a, GATT_PERM_READ);
        if (err) {
            att_error(p, op, h, err);
            return;
        }
        start = op == 0x0c ? lduw_le_p(d + 3) : 0;
        if (start > a->len) {
            att_error(p, op, h, 0x07);
            return;
        }
        r[0] = op + 1;
        n = MIN(a->len - start, p->att_mtu - 1);
        memcpy(&r[1], a->val + start, n);
        att_send(p, r, n + 1);
        return;

    case 0x0e: /* Read Multiple */
        r[0] = 0x0f;
        n = 1;
        for (i = 1; i + 2 <= len; i += 2) {
            h = lduw_le_p(d + i);
            a = gatt_find(p, h);
            if (!a) {
                att_error(p, op, h, 0x01);
                return;
            }
            err = att_check(p, a, GATT_PERM_READ);
            if (err) {
                att_error(p, op, h, err);
                return;
            }
            elen = MIN(a->len, p->att_mtu - n);
            memcpy(&r[n], a->val, elen);
            n += elen;
        }
        att_send(p, r, n);
        return;

    case 0x10: /* Read By Group Type */
        if (len != 7 && len != 21) {
            goto invalid_pdu;
        }
        start = lduw_le_p(d + 1);
        end = lduw_le_p(d + 3);
        if (!start || start > end) {
            att_error(p, op, start, 0x01);
            return;
        }
        if (!att_uuid16(d + 5, len - 5, &uuid) ||
            (uuid != 0x2800 && uuid != 0x2801)) {
            att_error(p, op, start, 0x10);  /* unsupported group type */
            return;
        }
        r[0] = 0x11;
        r[1] = 6;
        n = 2;
        for (i = start - 1; i < p->ngatt && p->gatt[i].handle <= end &&
             n + 6 <= p->att_mtu; i++) {
            a = &p->gatt[i];
            if (a->type != uuid) {
                continue;
            }
            stw_le_p(&r[n], a->handle);
            stw_le_p(&r[n + 2], gatt_group_end(p, i));
            memcpy(&r[n + 4], a->val, 2);
            n += 6;
        }
        if (n == 2) {
            att_error(p, op, start, 0x0a);
            return;
        }
        att_send(p, r, n);
        return;

    case 0x12: /* Write Request */
    case 0x52: /* Write Command */
        if (len < 3) {
            goto invalid_pdu;
        }
        h = lduw_le_p(d + 1);
        a = gatt_find(p, h);
        err = a ? att_check(p, a, GATT_PERM_WRITE) : 0x01;
        if (!err && (len - 3 > GATT_MAX_VAL ||
                     (a->type == 0x2902 && len - 3 != 2))) {
            err = 0x0d;
        }
        if (err) {
            if (op == 0x12) {
                att_error(p, op, h, err);
            }
            return;
        }
        a->len = len - 3;
        memcpy(a->val, d + 3, a->len);
        if (h == p->hog_leds_handle && a->len) {
            trace_bt_virt_peer_hid_leds(a->val[0]);
        }
        if (op == 0x12) {
            r[0] = 0x13;
            att_send(p, r, 1);
        }
        return;

    case 0x1e: /* Handle Value Confirmation */
        return;

    default:
        if (!(op & 0x40)) {
            att_error(p, op, 0, 0x06);  /* request not supported */
        }
        return;
    }

invalid_pdu:
    att_error(p, op, 0, 0x04);
}

/* The value attribute at @handle is followed by its CCC */
static bool gatt_subscribed(BTVirtPeer *p, uint16_t handle)
{
    GattAttr *ccc = gatt_find(p, handle + 1);

    return handle && ccc && ccc->type == 0x2902 && (ccc->val[0] & 1);
}

static bool gatt_notify(BTVirtPeer *p, uint16_t handle, const void *val,
                        size_t len)
{
    uint8_t r[3 + GATT_MAX_VAL] = { 0x1b };

    if (!p->connected || !gatt_subscribed(p, handle)) {
        return false;
    }
    stw_le_p(&r[1], handle);
    memcpy(&r[3], val, MIN(len, GATT_MAX_VAL));
    att_send(p, r, 3 + MIN(len, GATT_MAX_VAL));
    return true;
}

static void gatt_notify_battery(BTVirtPeer *p)
{
    gatt_notify(p, p->battery_handle, &p->battery, 1);
}

bool bt_virt_peer_le_mouse(BTVirtPeer *p, int dx, int dy, int buttons,
                           int wheel, Error **errp)
{
    int8_t r[4];

    if (p->kind != BT_PEER_LE_HID) {
        error_setg(errp, "not a mouse");
        return false;
    }
    if (!p->connected || !p->encrypted ||
        !gatt_subscribed(p, p->hog_mouse_handle)) {
        error_setg(errp, "virtual LE mouse is not connected (pair and "
                   "connect it in the guest first)");
        return false;
    }
    do {
        r[0] = buttons & 7;
        r[1] = MIN(MAX(dx, -127), 127);
        r[2] = MIN(MAX(dy, -127), 127);
        r[3] = MIN(MAX(wheel, -127), 127);
        gatt_notify(p, p->hog_mouse_handle, r, 4);
        dx -= r[1];
        dy -= r[2];
        wheel -= r[3];
    } while (dx || dy || wheel);
    return true;
}

void bt_virt_peer_set_battery(BTVirtPeer *p, uint8_t level)
{
    GattAttr *a;

    p->battery = MIN(level, 100);
    if (p->kind != BT_PEER_LE_PERIPHERAL && p->kind != BT_PEER_LE_HID) {
        return;
    }
    a = gatt_find(p, p->battery_handle);
    if (a) {
        a->val[0] = p->battery;
    }
    gatt_notify_battery(p);
}

uint8_t bt_virt_peer_get_battery(BTVirtPeer *p)
{
    return p->battery;
}

/* ------------------------------------------------------------------ */
/* SMP responder (Secure Connections or legacy pairing, Just Works)   */

#define SMP_PAIRING_REQ         0x01
#define SMP_PAIRING_RSP         0x02
#define SMP_PAIRING_CONFIRM     0x03
#define SMP_PAIRING_RANDOM      0x04
#define SMP_PAIRING_FAILED      0x05
#define SMP_ENCRYPT_INFO        0x06
#define SMP_CENTRAL_IDENT       0x07
#define SMP_IDENT_INFO          0x08
#define SMP_IDENT_ADDR_INFO     0x09
#define SMP_SIGN_INFO           0x0a
#define SMP_SECURITY_REQ        0x0b
#define SMP_PUBLIC_KEY          0x0c
#define SMP_DHKEY_CHECK         0x0d
#define SMP_KEYPRESS            0x0e

#define SMP_AUTH_BONDING        0x01
#define SMP_AUTH_MITM           0x04
#define SMP_AUTH_SC             0x08

#define SMP_DIST_ENC_KEY        0x01
#define SMP_DIST_ID_KEY         0x02
#define SMP_DIST_SIGN           0x04

#define SMP_ERR_PASSKEY_ENTRY   0x01
#define SMP_ERR_CONFIRM_FAILED  0x04
#define SMP_ERR_PAIRING_NOTSUPP 0x05
#define SMP_ERR_UNSPECIFIED     0x08
#define SMP_ERR_INVALID_PARAMS  0x0a
#define SMP_ERR_DHKEY_CHECK     0x0b
#define SMP_ERR_NUMERIC_COMP    0x0c

/* association models */
enum {
    SMP_JUST_WORKS,
    SMP_NUMERIC_COMP,
    SMP_OOB,                    /* SC: either side has the other's OOB data */
    SMP_PASSKEY_DISPLAY,        /* we show the passkey, the host's user types */
    SMP_PASSKEY_ENTRY,          /* the host shows it, our user types */
    SMP_PASSKEY_BOTH,           /* both users type the same passkey */
};

static void smp_send(BTVirtPeer *p, const uint8_t *d, size_t len)
{
    peer_send(p, L2CAP_CID_SMP, d, len);
}

static void smp_fail(BTVirtPeer *p, uint8_t reason)
{
    uint8_t r[2] = { SMP_PAIRING_FAILED, reason };

    smp_send(p, r, 2);
    p->smp_active = false;
    p->stk_valid = false;
    p->sc_ltk_valid = false;
    bt_virt_peer_pair_show(p, BT_PAIR_UI_NONE, 0);
}

/*
 * Association model (Core Vol 3 Part H 2.3.5.1) for the host's IO
 * capability @icap and ours as responder
 */
static uint8_t smp_method(uint8_t icap, uint8_t rcap, bool sc)
{
    bool ikbd = icap == BT_IOCAP_KEYBOARD_ONLY ||
                icap == BT_IOCAP_KEYBOARD_DISPLAY;

    if (icap >= BT_IOCAP_NONE && icap != BT_IOCAP_KEYBOARD_DISPLAY) {
        return SMP_JUST_WORKS;
    }
    switch (rcap) {
    case BT_IOCAP_DISPLAY_ONLY:
        return ikbd ? SMP_PASSKEY_DISPLAY : SMP_JUST_WORKS;
    case BT_IOCAP_DISPLAY_YESNO:
        if (icap == BT_IOCAP_KEYBOARD_ONLY) {
            return SMP_PASSKEY_DISPLAY;
        }
        if (icap == BT_IOCAP_DISPLAY_ONLY) {
            return SMP_JUST_WORKS;
        }
        return sc ? SMP_NUMERIC_COMP :
               ikbd ? SMP_PASSKEY_DISPLAY : SMP_JUST_WORKS;
    case BT_IOCAP_KEYBOARD_ONLY:
        return icap == BT_IOCAP_KEYBOARD_ONLY ? SMP_PASSKEY_BOTH :
               SMP_PASSKEY_ENTRY;
    case BT_IOCAP_KEYBOARD_DISPLAY:
        if (icap == BT_IOCAP_KEYBOARD_ONLY) {
            return SMP_PASSKEY_DISPLAY;
        }
        if (icap == BT_IOCAP_DISPLAY_ONLY) {
            return SMP_PASSKEY_ENTRY;
        }
        return sc ? SMP_NUMERIC_COMP : SMP_PASSKEY_ENTRY;
    default:
        return SMP_JUST_WORKS;
    }
}

static bool smp_passkey_method(BTVirtPeer *p)
{
    return p->method >= SMP_PASSKEY_DISPLAY;
}

static void smp_set_passkey(BTVirtPeer *p, uint32_t passkey)
{
    p->passkey = passkey;
    p->passkey_known = true;
    memset(p->tk, 0, 16);
    stl_le_p(p->tk, passkey);
}

/* A1/A2 of f5/f6: address and type */
static void smp_sc_addrs(BTVirtPeer *p, uint8_t a[7], uint8_t b[7])
{
    memcpy(a, p->host_addr, 6);
    a[6] = p->host_addr_type;
    memcpy(b, p->addr, 6);
    b[6] = 1;                           /* static random */
}

/* A new P-256 key pair for Secure Connections */
static void smp_sc_new_key(BTVirtPeer *p)
{
    do {
        qemu_guest_getrandom_nofail(p->sc_priv, 32);
        p->sc_priv[31] &= 0x7f;     /* < n */
    } while (!bt_p256_public_key(p->sc_priv, p->sc_pub));
}

/* SC passkey entry, round p->pk_round: our commitment Cbi */
static void smp_sc_pk_confirm(BTVirtPeer *p)
{
    uint8_t r[17];

    qemu_guest_getrandom_nofail(p->nb, 16);
    r[0] = SMP_PAIRING_CONFIRM;
    bt_smp_f4(p->sc_pub, p->host_pub, p->nb,
              0x80 | ((p->passkey >> p->pk_round) & 1), &r[1]);
    smp_send(p, r, 17);
}

/* SC: check the host's DHKey check value p->ea and answer with ours */
static void smp_sc_dhkey_check(BTVirtPeer *p)
{
    uint8_t r[17], a[7], b[7], mackey[16], ra[16] = { 0 }, rb[16] = { 0 };

    if (smp_passkey_method(p)) {
        stl_le_p(ra, p->passkey);
        stl_le_p(rb, p->passkey);
    } else if (p->method == SMP_OOB) {
        /* each side's r, if the other side has it, else 0 */
        if (p->oob_host_has_ours) {
            memcpy(rb, p->oob_r, 16);
        }
        if (p->pres[2]) {
            memcpy(ra, p->oob_remote_r, 16);
        }
    }
    smp_sc_addrs(p, a, b);
    bt_smp_f5(p->dhkey, p->na, p->nb, a, b, mackey, p->sc_ltk);
    /* Ea = f6(MacKey, Na, Nb, rb, IOcapA, A, B) */
    bt_smp_f6(mackey, p->na, p->nb, rb, p->preq + 1, a, b, &r[1]);
    if (memcmp(&r[1], p->ea, 16)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "bt-virt-peer: SMP DHKey check failed\n");
        smp_fail(p, SMP_ERR_DHKEY_CHECK);
        return;
    }
    r[0] = SMP_DHKEY_CHECK;
    /* Eb = f6(MacKey, Nb, Na, ra, IOcapB, B, A) */
    bt_smp_f6(mackey, p->nb, p->na, ra, p->pres + 1, b, a, &r[1]);
    smp_send(p, r, 17);
    p->sc_ltk_valid = true;
    bt_virt_peer_pair_show(p, BT_PAIR_UI_NONE, 0);
}

/* Secure Connections steps after the pairing feature exchange */
static void smp_sc_recv(BTVirtPeer *p, const uint8_t *d, size_t len)
{
    uint8_t r[65];

    switch (d[0]) {
    case SMP_PUBLIC_KEY:
        if (len != 65) {
            break;
        }
        memcpy(p->host_pub, d + 1, 64);
        if (p->method == SMP_OOB && p->pres[2]) {
            /* the host's key has to be the one its OOB data commits to */
            bt_smp_f4(p->host_pub, p->host_pub, p->oob_remote_r, 0, r);
            if (memcmp(r, p->oob_remote_c, 16)) {
                qemu_log_mask(LOG_GUEST_ERROR,
                              "bt-virt-peer: SMP OOB confirm mismatch\n");
                smp_fail(p, SMP_ERR_CONFIRM_FAILED);
                return;
            }
        }
        if (!p->oob_local) {
            /* else the key pair of our OOB data */
            smp_sc_new_key(p);
        }
        if (!bt_p256_dhkey(p->sc_priv, p->host_pub, p->dhkey)) {
            smp_fail(p, SMP_ERR_INVALID_PARAMS);
            return;
        }
        r[0] = SMP_PUBLIC_KEY;
        memcpy(&r[1], p->sc_pub, 64);
        smp_send(p, r, 65);
        if (p->method == SMP_OOB) {
            /* no commitment: Nb follows the host's Na */
            qemu_guest_getrandom_nofail(p->nb, 16);
        } else if (!smp_passkey_method(p)) {
            /* Just Works / Numeric Comparison: commit to our nonce now */
            qemu_guest_getrandom_nofail(p->nb, 16);
            r[0] = SMP_PAIRING_CONFIRM;
            bt_smp_f4(p->sc_pub, p->host_pub, p->nb, 0, &r[1]);
            smp_send(p, r, 17);
        }
        return;
    case SMP_PAIRING_CONFIRM:           /* passkey entry: the host's Cai */
        if (len != 17 || !smp_passkey_method(p) || p->pk_round >= 20) {
            break;
        }
        memcpy(p->cai, d + 1, 16);
        if (p->passkey_known) {
            smp_sc_pk_confirm(p);
        } else {
            p->cai_pending = true;
        }
        return;
    case SMP_PAIRING_RANDOM:
        if (len != 17) {
            break;
        }
        memcpy(p->na, d + 1, 16);
        if (smp_passkey_method(p)) {
            bt_smp_f4(p->host_pub, p->sc_pub, p->na,
                      0x80 | ((p->passkey >> p->pk_round) & 1), r);
            if (!p->passkey_known || memcmp(r, p->cai, 16)) {
                smp_fail(p, SMP_ERR_CONFIRM_FAILED);
                return;
            }
            p->pk_round++;
        }
        r[0] = SMP_PAIRING_RANDOM;
        memcpy(&r[1], p->nb, 16);
        smp_send(p, r, 17);
        if (p->method == SMP_NUMERIC_COMP) {
            bt_virt_peer_pair_show(p, BT_PAIR_UI_CONFIRM,
                                   bt_smp_g2(p->host_pub, p->sc_pub,
                                             p->na, p->nb));
        }
        return;
    case SMP_DHKEY_CHECK:
        if (len != 17) {
            break;
        }
        memcpy(p->ea, d + 1, 16);
        if (p->method == SMP_NUMERIC_COMP && !p->user_ok) {
            p->dhkey_pending = true;    /* until our user confirms */
            return;
        }
        smp_sc_dhkey_check(p);
        return;
    case SMP_KEYPRESS:
        return;
    }
    smp_fail(p, SMP_ERR_UNSPECIFIED);
}

static void smp_confirm_value(BTVirtPeer *p, const uint8_t rnd[16],
                              uint8_t out[16])
{
    bt_smp_c1(p->tk, rnd, p->preq, p->pres, p->host_addr_type, p->host_addr,
              1, p->addr, out);
}

/* Legacy pairing: our Sconfirm */
static void smp_legacy_confirm(BTVirtPeer *p)
{
    uint8_t r[17];

    qemu_guest_getrandom_nofail(p->srand, 16);
    r[0] = SMP_PAIRING_CONFIRM;
    smp_confirm_value(p, p->srand, &r[1]);
    smp_send(p, r, 17);
}

static void smp_user_answer(BTVirtPeer *p, BTPairUI ui, bool ok,
                            uint32_t passkey)
{
    if (!p->smp_active) {
        return;
    }
    if (!ok) {
        smp_fail(p, ui == BT_PAIR_UI_CONFIRM ? SMP_ERR_NUMERIC_COMP :
                                               SMP_ERR_PASSKEY_ENTRY);
        return;
    }
    if (ui == BT_PAIR_UI_CONFIRM) {
        p->user_ok = true;
        if (p->dhkey_pending) {
            p->dhkey_pending = false;
            smp_sc_dhkey_check(p);
        }
    } else if (ui == BT_PAIR_UI_ENTRY) {
        smp_set_passkey(p, passkey);
        if (p->cai_pending) {
            p->cai_pending = false;
            smp_sc_pk_confirm(p);
        } else if (p->mconfirm_pending) {
            p->mconfirm_pending = false;
            smp_legacy_confirm(p);
        }
    }
}

static void smp_pairing_req(BTVirtPeer *p, const uint8_t *d)
{
    memcpy(p->preq, d, 7);
    /* Secure Connections if the host can; LTKs aren't distributed */
    p->sc = d[3] & SMP_AUTH_SC;
    p->pres[0] = SMP_PAIRING_RSP;
    p->pres[1] = p->io_cap;
    /* OOB data: SC only, legacy OOB (a shared TK) is not supported */
    p->pres[2] = p->sc && p->oob_remote;
    p->oob_host_has_ours = p->sc && d[2] == 1;
    p->pres[3] = (d[3] & SMP_AUTH_BONDING) | (p->sc ? SMP_AUTH_SC : 0) |
                 (p->io_cap != BT_IOCAP_NONE ? SMP_AUTH_MITM : 0);
    p->pres[4] = 16;
    p->pres[5] = d[5] & (SMP_DIST_ENC_KEY | SMP_DIST_ID_KEY | SMP_DIST_SIGN);
    p->pres[6] = d[6] & (SMP_DIST_ENC_KEY | SMP_DIST_ID_KEY);
    if (p->sc) {
        p->pres[5] &= ~SMP_DIST_ENC_KEY;
        p->pres[6] &= ~SMP_DIST_ENC_KEY;
    }
    if (p->oob_host_has_ours || p->pres[2]) {
        /* SC: OOB if either side has the other's data */
        p->method = SMP_OOB;
    } else {
        p->method = (d[3] | p->pres[3]) & SMP_AUTH_MITM ?
                    smp_method(d[1], p->io_cap, p->sc) : SMP_JUST_WORKS;
    }
    p->auth = p->method != SMP_JUST_WORKS;
    p->smp_active = true;
    p->stk_valid = false;
    p->sc_ltk_valid = false;
    p->keys_pending = false;
    p->passkey_known = false;
    p->user_ok = false;
    p->mconfirm_pending = p->cai_pending = p->dhkey_pending = false;
    p->pk_round = 0;
    memset(p->tk, 0, 16);
    if (p->method == SMP_PASSKEY_DISPLAY) {
        smp_set_passkey(p, g_random_int_range(0, 1000000));
        bt_virt_peer_pair_show(p, BT_PAIR_UI_DISPLAY, p->passkey);
    } else if (smp_passkey_method(p)) {
        bt_virt_peer_pair_show(p, BT_PAIR_UI_ENTRY, 0);
    } else {
        bt_virt_peer_pair_show(p, BT_PAIR_UI_NONE, 0);
    }
    trace_bt_virt_peer_smp_pairing(p->sc, d[3], d[1], d[2], p->method);
    smp_send(p, p->pres, 7);
}

static void smp_recv(BTVirtPeer *p, const uint8_t *d, size_t len)
{
    uint8_t r[17];
    PeerBond *b;

    if (!len) {
        return;
    }
    trace_bt_virt_peer_smp(d[0], len);
    if (p->smp_active && p->sc && d[0] != SMP_PAIRING_REQ &&
        d[0] != SMP_PAIRING_FAILED && d[0] < SMP_ENCRYPT_INFO) {
        smp_sc_recv(p, d, len);
        return;
    }
    switch (d[0]) {
    case SMP_PAIRING_REQ:
        if (len != 7) {
            smp_fail(p, SMP_ERR_UNSPECIFIED);
            return;
        }
        smp_pairing_req(p, d);
        return;
    case SMP_PAIRING_CONFIRM:
        if (!p->smp_active || len != 17) {
            smp_fail(p, SMP_ERR_UNSPECIFIED);
            return;
        }
        memcpy(p->mconfirm, d + 1, 16);
        if (smp_passkey_method(p) && !p->passkey_known) {
            p->mconfirm_pending = true;         /* until the user types */
            return;
        }
        smp_legacy_confirm(p);
        return;
    case SMP_PAIRING_RANDOM:
        if (!p->smp_active || len != 17) {
            smp_fail(p, SMP_ERR_UNSPECIFIED);
            return;
        }
        smp_confirm_value(p, d + 1, r);
        if (memcmp(r, p->mconfirm, 16)) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "bt-virt-peer: SMP confirm value mismatch\n");
            smp_fail(p, SMP_ERR_CONFIRM_FAILED);
            return;
        }
        bt_smp_s1(p->tk, p->srand, d + 1, p->stk);
        p->stk_valid = true;
        r[0] = SMP_PAIRING_RANDOM;
        memcpy(&r[1], p->srand, 16);
        smp_send(p, r, 17);
        bt_virt_peer_pair_show(p, BT_PAIR_UI_NONE, 0);
        return;
    case SMP_PAIRING_FAILED:
        p->smp_active = false;
        p->stk_valid = false;
        p->sc_ltk_valid = false;
        bt_virt_peer_pair_show(p, BT_PAIR_UI_NONE, 0);
        return;
    case SMP_PUBLIC_KEY:
    case SMP_DHKEY_CHECK:
        if (p->smp_active && p->sc) {
            smp_sc_recv(p, d, len);
        } else {
            smp_fail(p, SMP_ERR_UNSPECIFIED);
        }
        return;
    case SMP_KEYPRESS:
        return;
    case SMP_IDENT_INFO:                /* the host's IRK ... */
        if (len == 17) {
            memcpy(p->host_irk, d + 1, 16);
        }
        return;
    case SMP_IDENT_ADDR_INFO:           /* ... and identity address */
        b = peer_bond_find(p, p->host_addr, p->host_addr_type, true);
        if (len == 8 && b) {
            PeerBond *old = peer_bond_find(p, d + 2, 0, true);

            if (old && old != b) {
                if (old < b) {
                    b--;
                }
                peer_bond_del(p, old);
            }
            memcpy(b->host, d + 2, 6);
            memcpy(b->irk, p->host_irk, 16);
            b->has_irk = true;
            peer_bonds_changed(p);
        }
        return;
    case SMP_ENCRYPT_INFO:
    case SMP_CENTRAL_IDENT:
    case SMP_SIGN_INFO:
        /* the host's LTK (we are never central) and CSRK: not needed */
        return;
    default:
        smp_fail(p, SMP_ERR_PAIRING_NOTSUPP);
        return;
    }
}

void bt_virt_peer_le_oob_local(BTVirtPeer *p, uint8_t confirm[16],
                               uint8_t rand[16])
{
    if (!p->oob_local) {
        smp_sc_new_key(p);
        qemu_guest_getrandom_nofail(p->oob_r, 16);
        /* Cb = f4(PKb, PKb, rb, 0) */
        bt_smp_f4(p->sc_pub, p->sc_pub, p->oob_r, 0, p->oob_c);
        p->oob_local = true;
    }
    memcpy(confirm, p->oob_c, 16);
    memcpy(rand, p->oob_r, 16);
}

void bt_virt_peer_set_le_oob_remote(BTVirtPeer *p, const uint8_t confirm[16],
                                    const uint8_t rand[16])
{
    p->oob_remote = confirm && rand;
    if (p->oob_remote) {
        memcpy(p->oob_remote_c, confirm, 16);
        memcpy(p->oob_remote_r, rand, 16);
    }
}

bool bt_virt_peer_le_oob_remote(BTVirtPeer *p, uint8_t confirm[16],
                                uint8_t rand[16])
{
    if (p->oob_remote) {
        memcpy(confirm, p->oob_remote_c, 16);
        memcpy(rand, p->oob_remote_r, 16);
    }
    return p->oob_remote;
}

bool bt_virt_peer_le_check_key(BTVirtPeer *p, const uint8_t rand[8],
                               uint16_t ediv, const uint8_t ltk[16])
{
    static const uint8_t zero8[8];
    bool zero = !ediv && !memcmp(rand, zero8, 8);
    uint8_t key[16], r[8];
    PeerBond *b;
    uint16_t e;

    if (zero && p->sc_ltk_valid) {      /* end of an SC pairing */
        if (memcmp(ltk, p->sc_ltk, 16)) {
            return false;
        }
        p->sc_ltk_valid = false;
        b = peer_bond_new(p, p->host_addr, true);
        memcpy(b->key, ltk, 16);
        b->key_type = 2 | p->auth;
        p->keys_pending = true;
        peer_bonds_changed(p);
        return true;
    }
    if (zero && p->stk_valid) {         /* legacy pairing in progress */
        if (memcmp(ltk, p->stk, 16)) {
            return false;
        }
        p->keys_pending = true;
        return true;
    }
    b = peer_bond_find(p, p->host_addr, p->host_addr_type, true);
    if (b) {
        return b->ediv == ediv && !memcmp(b->rand, rand, 8) &&
               !memcmp(b->key, ltk, 16);
    }
    if (p->persistent) {
        return false;                   /* not bonded with this host */
    }
    if (zero) {
        /* an SC key from before a QEMU restart */
        trace_bt_virt_peer_smp_adopt_ltk();
        b = peer_bond_new(p, p->host_addr, true);
        memcpy(b->key, ltk, 16);
        b->key_type = 2;
        return true;
    }
    peer_ltk(p, key, &e, r);
    return e == ediv && !memcmp(r, rand, 8) && !memcmp(key, ltk, 16);
}

void bt_virt_peer_le_encrypted(BTVirtPeer *p)
{
    uint8_t r[17];

    p->encrypted = true;
    if (!p->keys_pending) {
        return;
    }
    p->keys_pending = false;
    p->stk_valid = false;
    p->smp_active = false;

    if (p->pres[6] & SMP_DIST_ENC_KEY) {
        PeerBond *b = peer_bond_new(p, p->host_addr, true);

        peer_ltk(p, b->key, &b->ediv, b->rand);
        b->key_type = p->auth;
        peer_bonds_changed(p);
        r[0] = SMP_ENCRYPT_INFO;
        memcpy(&r[1], b->key, 16);
        smp_send(p, r, 17);
        r[0] = SMP_CENTRAL_IDENT;
        stw_le_p(&r[1], b->ediv);
        memcpy(&r[3], b->rand, 8);
        smp_send(p, r, 11);
    }
    if (p->pres[6] & SMP_DIST_ID_KEY) {
        r[0] = SMP_IDENT_INFO;
        peer_derive_key(p, p->host_addr, 0x04, &r[1]);
        smp_send(p, r, 17);
        r[0] = SMP_IDENT_ADDR_INFO;
        r[1] = 0x01;                    /* static random */
        memcpy(&r[2], p->addr, 6);
        smp_send(p, r, 8);
    }
}

/* ------------------------------------------------------------------ */
/* Link                                                               */

void bt_virt_peer_connected(BTVirtPeer *p, const uint8_t host_addr[6],
                            uint8_t host_addr_type, bool initiator)
{
    int i;

    p->connected = true;
    memcpy(p->host_addr, host_addr, 6);
    p->host_addr_type = host_addr_type;
    p->att_mtu = 23;
    p->encrypted = false;
    p->smp_active = false;
    p->stk_valid = false;
    p->keys_pending = false;
    p->hid_protocol = 1;
    for (i = 0; i < MAX_CHANS; i++) {
        memset(&p->chans[i], 0, sizeof(p->chans[i]));
    }
    p->hid_ctrl = p->hid_intr = NULL;
    p->initiator = initiator;
    if (p->a2dp) {
        bt_a2dp_disconnected(p->a2dp);
    }
    bt_virt_peer_sco_disconnected(p);
}

void bt_virt_peer_link_ready(BTVirtPeer *p)
{
    if (p->initiator && p->kind == BT_PEER_HID_KEYBOARD && !p->hid_ctrl) {
        chan_connect(p, PSM_HID_CTRL);
    }
}

void bt_virt_peer_disconnected(BTVirtPeer *p)
{
    int i;

    p->connected = false;
    for (i = 0; i < MAX_CHANS; i++) {
        if (p->chans[i].used) {
            chan_close(p, &p->chans[i]);
        }
    }
    g_byte_array_set_size(p->hid_queue, 0);
    timer_del(p->hid_timer);
    p->encrypted = false;
    p->smp_active = false;
    p->sc_ltk_valid = false;
    p->initiator = false;
    bt_virt_peer_pair_show(p, BT_PAIR_UI_NONE, 0);
    if (p->a2dp) {
        bt_a2dp_disconnected(p->a2dp);
    }
}

void bt_virt_peer_recv(BTVirtPeer *p, uint16_t cid, const uint8_t *d,
                       size_t len)
{
    L2CAPChan *c;

    trace_bt_virt_peer_rx(p->kind, cid, len);
    if (p->kind == BT_PEER_LE_PERIPHERAL || p->kind == BT_PEER_LE_HID) {
        switch (cid) {
        case L2CAP_CID_ATT:
            att_recv(p, d, len);
            break;
        case L2CAP_CID_LE_SIGNALING:
            l2cap_le_sig_recv(p, d, len);
            break;
        case L2CAP_CID_SMP:
            smp_recv(p, d, len);
            break;
        }
        return;
    }

    if (cid == L2CAP_CID_SIGNALING) {
        l2cap_sig_recv(p, d, len);
        return;
    }
    c = chan_by_lcid(p, cid);
    if (!c || !c->open) {
        return;
    }
    switch (c->psm) {
    case PSM_SDP:
        sdp_recv(p, c, d, len);
        break;
    case PSM_HID_CTRL:
        hid_ctrl_recv(p, d, len);
        break;
    case PSM_HID_INTR:
        hid_intr_recv(p, d, len);
        break;
    case PSM_RFCOMM:
        rfcomm_recv(p, d, len);
        break;
    case PSM_AVDTP:
    case PSM_AVCTP:
        bt_a2dp_recv(p->a2dp, c->lcid, d, len);
        break;
    }
}

static void a2dp_send(void *opaque, uint16_t rcid, const uint8_t *d,
                      size_t len)
{
    peer_send(opaque, rcid, d, len);
}

static void hfp_at_send(void *opaque, const uint8_t *d, size_t len)
{
    BTVirtPeer *p = opaque;

    g_byte_array_append(p->rfc_txq, d, len);
    rfcomm_flush(p);
}

static void hfp_sco_send(void *opaque, const uint8_t *d, size_t len)
{
    BTVirtPeer *p = opaque;

    if (p->ops->sco_send) {
        p->ops->sco_send(p->opaque, d, len);
    }
}

BTHfp *bt_virt_peer_hfp(BTVirtPeer *p)
{
    return p->hfp;
}

bool bt_virt_peer_sco_connected(BTVirtPeer *p, bool transparent)
{
    return p->hfp && bt_hfp_sco_connected(p->hfp, transparent);
}

void bt_virt_peer_sco_disconnected(BTVirtPeer *p)
{
    if (p->hfp) {
        bt_hfp_sco_disconnected(p->hfp);
    }
}

void bt_virt_peer_sco_recv(BTVirtPeer *p, const uint8_t *d, size_t len)
{
    if (p->hfp) {
        bt_hfp_sco_recv(p->hfp, d, len);
    }
}

BTA2dpSink *bt_virt_peer_a2dp(BTVirtPeer *p)
{
    return p->a2dp;
}

BTMic *bt_virt_peer_mic(BTVirtPeer *p)
{
    return p->mic;
}

BTVirtPeer *bt_virt_peer_new(BTVirtPeerKind kind, const uint8_t addr[6],
                             const char *name, const BTVirtPeerOps *ops,
                             void *opaque)
{
    BTVirtPeer *p = g_new0(BTVirtPeer, 1);

    p->kind = kind;
    p->ops = ops;
    p->opaque = opaque;
    memcpy(p->addr, addr, 6);
    pstrcpy(p->name, sizeof(p->name), name);
    p->hid_queue = g_byte_array_new();
    p->rfc_txq = g_byte_array_new();
    p->hid_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, hid_timer_cb, p);
    p->battery = 87;
    p->io_cap = BT_IOCAP_NONE;
    /* HID Mouse; the other peripheral: Generic Computer, see the header */
    p->appearance = kind == BT_PEER_LE_HID ? 0x03c2 : 0x0080;
    p->att_mtu = 23;
    switch (kind) {
    case BT_PEER_HID_KEYBOARD:
        sdp_build_keyboard(p);
        break;
    case BT_PEER_A2DP_SINK:
        sdp_build_speaker(p);
        p->mic = bt_mic_new();
        p->a2dp = bt_a2dp_sink_new(a2dp_send, p, p->mic);
        p->hfp = bt_hfp_new(hfp_at_send, hfp_sco_send, p, p->mic);
        break;
    default:
        gatt_build(p);
        break;
    }
    return p;
}

void bt_virt_peer_free(BTVirtPeer *p)
{
    int i, j;

    if (!p) {
        return;
    }
    for (i = 0; i < p->nsdp; i++) {
        for (j = 0; j < p->sdp[i].nattrs; j++) {
            g_byte_array_free(p->sdp[i].attrs[j].val, true);
        }
    }
    if (p->a2dp) {
        bt_a2dp_sink_free(p->a2dp);
    }
    if (p->hfp) {
        bt_hfp_free(p->hfp);
    }
    bt_mic_free(p->mic);
    timer_free(p->hid_timer);
    g_byte_array_free(p->hid_queue, true);
    g_byte_array_free(p->rfc_txq, true);
    g_free(p);
}
