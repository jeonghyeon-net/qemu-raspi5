/*
 * CYW43455 Wi-Fi: emulated dongle firmware
 *
 * The real chip runs a full 802.11 MAC/MLME in firmware and talks to the
 * host driver (brcmfmac) with the BCDC protocol over SDPCM: ioctls ("dcmds")
 * and iovars on the control channel, asynchronous events on the event
 * channel, and 802.3 frames on the data channel.  Instead of executing the
 * downloaded ARM firmware, this file implements that protocol directly
 * against a small set of virtual access points.  One of them is bridged to
 * a QEMU network backend, so associating with it gives the guest real
 * connectivity (e.g. DHCP and NAT with -netdev user).
 *
 * Security: WPA2-PSK networks are handled with the firmware supplicant
 * ("sup_wpa", 4-way handshake offload): the host hands the PMK to the
 * firmware, which checks it against the passphrase configured for the
 * virtual AP and reports the handshake result with a PSK_SUP event.
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/bswap.h"
#include "qemu/cutils.h"
#include "qapi/error.h"
#include "crypto/aes.h"
#include "qemu/guest-random.h"
#include "net/net.h"
#include "net/eth.h"
#include "bcm43455_wlan.h"
#include "trace.h"

/* dcmd / ioctl numbers (WLC_*) */
#define WLC_GET_VERSION             1
#define WLC_UP                      2
#define WLC_DOWN                    3
#define WLC_SET_PROMISC             10
#define WLC_GET_RATE                12
#define WLC_GET_INFRA               19
#define WLC_SET_INFRA               20
#define WLC_GET_AUTH                21
#define WLC_SET_AUTH                22
#define WLC_GET_BSSID               23
#define WLC_GET_SSID                25
#define WLC_SET_SSID                26
#define WLC_GET_CHANNEL             29
#define WLC_SET_CHANNEL             30
#define WLC_GET_RADIO               37
#define WLC_SET_RADIO               38
#define WLC_GET_PHYTYPE             39
#define WLC_SET_KEY                 45
#define WLC_GET_REGULATORY          46
#define WLC_SET_PASSIVE_SCAN        49
#define WLC_SCAN                    50
#define WLC_DISASSOC                52
#define WLC_GET_BCNPRD              75
#define WLC_GET_DTIMPRD             77
#define WLC_SET_COUNTRY             84
#define WLC_GET_PM                  85
#define WLC_SET_PM                  86
#define WLC_GET_REVINFO             98
#define WLC_GET_AP                  117
#define WLC_GET_RSSI                127
#define WLC_GET_WSEC                133
#define WLC_SET_WSEC                134
#define WLC_GET_PHY_NOISE           135
#define WLC_GET_BSS_INFO            136
#define WLC_GET_PKTCNTS             137
#define WLC_GET_BANDLIST            140
#define WLC_GET_ASSOCLIST           159
#define WLC_GET_PHYLIST             180
#define WLC_GET_VALID_CHANNELS      217
#define WLC_GET_KEY_PRIMARY         235
#define WLC_GET_VAR                 262
#define WLC_SET_VAR                 263
#define WLC_SET_WSEC_PMK            268

/* firmware error codes */
#define BCME_OK                     0
#define BCME_ERROR                  (-1)
#define BCME_BADARG                 (-2)
#define BCME_NOTASSOCIATED          (-17)
#define BCME_BUFTOOSHORT            (-14)
#define BCME_UNSUPPORTED            (-23)

/* BCDC */
#define BCDC_DCMD_ERROR             0x01
#define BCDC_DCMD_SET               0x02
#define BCDC_DCMD_HDRLEN            16
#define BCDC_HEADER_LEN             4
#define BCDC_PROTO_VER              2
#define BCDC_DCMD_MAXLEN            8192

/* events */
#define E_SET_SSID                  0
#define E_AUTH                      3
#define E_DEAUTH                    5
#define E_ASSOC                     7
#define E_DISASSOC                  11
#define E_LINK                      16
#define E_PSK_SUP                   46
#define E_ESCAN_RESULT              69
#define E_STATUS_SUCCESS            0
#define E_STATUS_FAIL               1
#define E_STATUS_NO_NETWORKS        3
#define E_STATUS_PARTIAL            8
#define E_STATUS_FWSUP_COMPLETED    6
#define E_STATUS_FWSUP_FAIL         1
#define EVENT_MSG_LINK              0x01
#define ETH_P_LINK_CTL              0x886c
#define ETH_P_EAPOL                 0x888e
#define BRCM_EVENT_MSG_LEN          48

#define BSS_INFO_VERSION            109
#define BSS_INFO_FIXED_LEN          128
#define ESCAN_RESULT_FIXED_LEN      12

#define CHSPEC_2G_20(ch)            (0x1000 | (ch))
#define WSEC_PASSPHRASE             1

/* What the firmware Raspberry Pi OS ships (cypress 7.45.265) reports */
#define FW_VERSION_STR \
    "wl0: Aug 29 2023 01:47:08 version 7.45.265 (28bca26 CY) " \
    "FWID 01-b677b91b"
#define FW_CLMVER_STR \
    "API: 12.2\nData: QEMU.EMU.0\nCompiler: qemu\nClmImport: 1.0\n" \
    "Creation: 2026-12-19\n"
#define FW_CAP_STR \
    "ap sta wme 802.11d 802.11h ampdu ampdu_tx ampdu_rx amsdurx"

#define FW_MAX_RXQ                  64

static const char *const ap_neighbors[] = { "QEMU-Neighbor" };

/* ---------------------------------------------------------------------- */
/* Helpers                                                                 */

static void fw_send_event(BCM43455WlanState *s, uint32_t type,
                          uint32_t status, uint32_t reason, uint16_t flags,
                          const uint8_t *addr, const void *data,
                          size_t datalen)
{
    BCMFwState *fw = &s->fw;
    uint8_t bdc[BCDC_HEADER_LEN] = { BCDC_PROTO_VER << 4, 0, 0, 0 };
    size_t len = ETH_HLEN + 10 + BRCM_EVENT_MSG_LEN + datalen;
    g_autofree uint8_t *p = g_malloc0(len);
    uint8_t *h = p, *m;

    if (!(fw->event_mask[type / 8] & (1u << (type % 8))) &&
        type != E_ESCAN_RESULT) {
        /* host did not subscribe to this event */
        return;
    }
    trace_bcm43455_event(type, status, reason);

    memcpy(h, fw->mac, 6);
    memcpy(h + 6, fw->mac, 6);
    stw_be_p(h + 12, ETH_P_LINK_CTL);
    h += ETH_HLEN;
    stw_be_p(h, 0x8001);                /* BCMILCP_SUBTYPE_VENDOR_LONG */
    stw_be_p(h + 2, 10 + BRCM_EVENT_MSG_LEN + datalen - 4);
    h[4] = 0;
    h[5] = 0x00;                        /* Broadcom OUI */
    h[6] = 0x10;
    h[7] = 0x18;
    stw_be_p(h + 8, 1);                 /* BCMILCP_BCM_SUBTYPE_EVENT */
    m = h + 10;
    stw_be_p(m, 2);                     /* version */
    stw_be_p(m + 2, flags);
    stl_be_p(m + 4, type);
    stl_be_p(m + 8, status);
    stl_be_p(m + 12, reason);
    stl_be_p(m + 16, 0);                /* auth type */
    stl_be_p(m + 20, datalen);
    if (addr) {
        memcpy(m + 24, addr, 6);
    }
    pstrcpy((char *)m + 30, 16, "wlan0");
    m[46] = 0;                          /* ifidx */
    m[47] = 0;                          /* bsscfgidx */
    if (datalen) {
        memcpy(m + BRCM_EVENT_MSG_LEN, data, datalen);
    }
    bcm43455_bus_send(s, SDPCM_EVENT_CHANNEL, bdc, sizeof(bdc), p, len);
}

/* RSN element body of the WPA2-PSK virtual APs */
static const uint8_t rsn[] = {
    0x01, 0x00,                         /* version 1 */
    0x00, 0x0f, 0xac, 0x04,             /* group cipher: CCMP */
    0x01, 0x00, 0x00, 0x0f, 0xac, 0x04, /* pairwise: CCMP */
    0x01, 0x00, 0x00, 0x0f, 0xac, 0x02, /* AKM: PSK */
    0x00, 0x00,                         /* capabilities */
};

static size_t fw_build_ies(const BCMVirtualAP *ap, uint8_t *ie)
{
    static const uint8_t rates[] = {
        0x82, 0x84, 0x8b, 0x96, 0x0c, 0x12, 0x18, 0x24
    };
    static const uint8_t ext_rates[] = { 0x30, 0x48, 0x60, 0x6c };
    size_t n = 0, l = strlen(ap->ssid);

    ie[n++] = 0;                        /* SSID */
    ie[n++] = l;
    memcpy(ie + n, ap->ssid, l);
    n += l;
    ie[n++] = 1;                        /* supported rates */
    ie[n++] = sizeof(rates);
    memcpy(ie + n, rates, sizeof(rates));
    n += sizeof(rates);
    ie[n++] = 3;                        /* DS parameter set */
    ie[n++] = 1;
    ie[n++] = ap->channel;
    ie[n++] = 50;                       /* extended supported rates */
    ie[n++] = sizeof(ext_rates);
    memcpy(ie + n, ext_rates, sizeof(ext_rates));
    n += sizeof(ext_rates);
    if (ap->secure) {
        ie[n++] = 48;                   /* RSN */
        ie[n++] = sizeof(rsn);
        memcpy(ie + n, rsn, sizeof(rsn));
        n += sizeof(rsn);
    }
    return n;
}

/* Build a wl_bss_info (version 109) record; returns its length */
static size_t fw_build_bss_info(const BCMVirtualAP *ap, uint8_t *b)
{
    static const uint8_t rates[] = {
        0x82, 0x84, 0x8b, 0x96, 0x0c, 0x12, 0x18, 0x24,
        0x30, 0x48, 0x60, 0x6c
    };
    size_t ielen;
    size_t len;

    memset(b, 0, BSS_INFO_FIXED_LEN);
    ielen = fw_build_ies(ap, b + BSS_INFO_FIXED_LEN);
    len = BSS_INFO_FIXED_LEN + ielen;
    stl_le_p(b + 0, BSS_INFO_VERSION);
    stl_le_p(b + 4, len);
    memcpy(b + 8, ap->bssid, 6);
    stw_le_p(b + 14, 100);                      /* beacon period */
    stw_le_p(b + 16, 0x0001 | 0x0400 |          /* ESS, short slot */
             (ap->secure ? 0x0010 : 0));        /* privacy */
    b[18] = strlen(ap->ssid);
    memcpy(b + 19, ap->ssid, b[18]);
    stl_le_p(b + 52, sizeof(rates));
    memcpy(b + 56, rates, sizeof(rates));
    stw_le_p(b + 72, CHSPEC_2G_20(ap->channel));
    b[76] = 1;                                  /* DTIM period */
    stw_le_p(b + 78, (uint16_t)(int16_t)ap->rssi);
    b[80] = (uint8_t)-92;                       /* noise */
    b[88] = ap->channel;                        /* control channel */
    stw_le_p(b + 116, BSS_INFO_FIXED_LEN);      /* ie_offset */
    stl_le_p(b + 120, ielen);
    stw_le_p(b + 124, ap->rssi + 92);           /* SNR */
    return len;
}

static int fw_find_ap(BCMFwState *fw, const uint8_t *ssid, size_t ssid_len,
                      const uint8_t *bssid)
{
    static const uint8_t zero[6], bcast[6] = {
        0xff, 0xff, 0xff, 0xff, 0xff, 0xff
    };
    int i;

    for (i = 0; i < fw->num_aps; i++) {
        BCMVirtualAP *ap = &fw->aps[i];

        if (ssid_len && (ssid_len != strlen(ap->ssid) ||
                         memcmp(ssid, ap->ssid, ssid_len))) {
            continue;
        }
        if (bssid && memcmp(bssid, zero, 6) && memcmp(bssid, bcast, 6) &&
            memcmp(bssid, ap->bssid, 6)) {
            continue;
        }
        if (!ssid_len && (!bssid || !memcmp(bssid, zero, 6) ||
                          !memcmp(bssid, bcast, 6))) {
            continue;
        }
        return i;
    }
    return -1;
}

/* ---------------------------------------------------------------------- */
/* Scan                                                                    */

static void fw_escan_timer(void *opaque)
{
    BCM43455WlanState *s = opaque;
    BCMFwState *fw = &s->fw;
    uint8_t buf[ESCAN_RESULT_FIXED_LEN + 1024];
    size_t bl;

    if (fw->escan_next < fw->num_aps) {
        bl = fw_build_bss_info(&fw->aps[fw->escan_next],
                               buf + ESCAN_RESULT_FIXED_LEN);
        stl_le_p(buf, ESCAN_RESULT_FIXED_LEN + bl);
        stl_le_p(buf + 4, BSS_INFO_VERSION);
        stw_le_p(buf + 8, fw->escan_sync_id);
        stw_le_p(buf + 10, 1);
        fw_send_event(s, E_ESCAN_RESULT, E_STATUS_PARTIAL, 0, 0, NULL,
                      buf, ESCAN_RESULT_FIXED_LEN + bl);
        fw->escan_next++;
        timer_mod(fw->escan_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 20);
        return;
    }
    /* scan complete */
    memset(buf, 0, ESCAN_RESULT_FIXED_LEN);
    stl_le_p(buf, ESCAN_RESULT_FIXED_LEN);
    stl_le_p(buf + 4, BSS_INFO_VERSION);
    stw_le_p(buf + 8, fw->escan_sync_id);
    fw_send_event(s, E_ESCAN_RESULT, E_STATUS_SUCCESS, 0, 0, NULL,
                  buf, ESCAN_RESULT_FIXED_LEN);
    fw->escan_next = -1;
}

static int fw_escan(BCM43455WlanState *s, const uint8_t *p, size_t len)
{
    BCMFwState *fw = &s->fw;
    uint16_t action;

    if (len < 8) {
        return BCME_BADARG;
    }
    action = lduw_le_p(p + 4);
    fw->escan_sync_id = lduw_le_p(p + 6);
    if (action == 3) {                  /* WL_ESCAN_ACTION_ABORT */
        timer_del(fw->escan_timer);
        fw->escan_next = -1;
        return BCME_OK;
    }
    if (!fw->up) {
        return BCME_NOTASSOCIATED;
    }
    fw->escan_next = 0;
    timer_mod(fw->escan_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 150);
    return BCME_OK;
}


/* ---------------------------------------------------------------------- */
/* WPA2-PSK authenticator (4-way handshake with the host's supplicant)     */

#define E_DEAUTH_IND                6
#define WLAN_REASON_4WAY_TIMEOUT    15

#define KI_VER_AES_HMAC_SHA1        0x0002
#define KI_PAIRWISE                 0x0008
#define KI_INSTALL                  0x0040
#define KI_ACK                      0x0080
#define KI_MIC                      0x0100
#define KI_SECURE                   0x0200
#define KI_ENC_KEY_DATA             0x1000

/* offsets in an EAPOL-Key frame, from the start of the EAPOL header */
#define EK_KEY_INFO                 5
#define EK_REPLAY                   9
#define EK_NONCE                    17
#define EK_MIC                      81
#define EK_DATA_LEN                 97
#define EK_DATA                     99

enum { EAPOL_IDLE, EAPOL_WAIT_M2, EAPOL_WAIT_M4, EAPOL_DONE };

static void fw_hmac_sha1(const uint8_t *key, size_t klen,
                         const struct iovec *iov, int iovcnt,
                         uint8_t out[20])
{
    GHmac *h = g_hmac_new(G_CHECKSUM_SHA1, key, klen);
    gsize dl = 20;
    int i;

    for (i = 0; i < iovcnt; i++) {
        g_hmac_update(h, iov[i].iov_base, iov[i].iov_len);
    }
    g_hmac_get_digest(h, out, &dl);
    g_hmac_unref(h);
}

/* PMK = PBKDF2-HMAC-SHA1(passphrase, ssid, 4096, 32) */
static void fw_wpa_pmk(const char *pass, const char *ssid, uint8_t pmk[32])
{
    size_t plen = strlen(pass);
    uint32_t blk;

    for (blk = 1; blk <= 2; blk++) {
        uint8_t u[20], t[20], be[4];
        struct iovec iov[2] = {
            { (void *)ssid, strlen(ssid) }, { be, 4 }
        };
        int it, k;

        stl_be_p(be, blk);
        fw_hmac_sha1((const uint8_t *)pass, plen, iov, 2, u);
        memcpy(t, u, 20);
        for (it = 1; it < 4096; it++) {
            struct iovec v = { u, 20 };

            fw_hmac_sha1((const uint8_t *)pass, plen, &v, 1, u);
            for (k = 0; k < 20; k++) {
                t[k] ^= u[k];
            }
        }
        memcpy(pmk + (blk - 1) * 20, t, blk == 1 ? 20 : 12);
    }
}

/* PTK = PRF-384(PMK, "Pairwise key expansion", Min(AA,SPA) || ...) */
static void fw_wpa_ptk(const uint8_t pmk[32], const uint8_t *aa,
                       const uint8_t *spa, const uint8_t *anonce,
                       const uint8_t *snonce, uint8_t ptk[48])
{
    static const char label[] = "Pairwise key expansion";
    uint8_t data[76], out[60];
    bool a_lo = memcmp(aa, spa, 6) < 0;
    bool an_lo = memcmp(anonce, snonce, 32) < 0;
    uint8_t i;

    memcpy(data, a_lo ? aa : spa, 6);
    memcpy(data + 6, a_lo ? spa : aa, 6);
    memcpy(data + 12, an_lo ? anonce : snonce, 32);
    memcpy(data + 44, an_lo ? snonce : anonce, 32);
    for (i = 0; i < 3; i++) {
        struct iovec iov[3] = {
            { (void *)label, sizeof(label) },   /* includes the 0 octet */
            { data, sizeof(data) },
            { &i, 1 },
        };
        fw_hmac_sha1(pmk, 32, iov, 3, out + 20 * i);
    }
    memcpy(ptk, out, 48);
}

static void fw_eapol_mic(const uint8_t *kck, uint8_t *e, size_t len,
                         uint8_t mic[16])
{
    uint8_t save[16], d[20];
    struct iovec iov = { e, len };

    memcpy(save, e + EK_MIC, 16);
    memset(e + EK_MIC, 0, 16);
    fw_hmac_sha1(kck, 16, &iov, 1, d);
    memcpy(e + EK_MIC, save, 16);
    memcpy(mic, d, 16);
}

/* RFC 3394 AES key wrap; out must hold len + 8 bytes */
static void fw_aes_wrap(const uint8_t *kek, const uint8_t *in, size_t len,
                        uint8_t *out)
{
    AES_KEY key;
    size_t n = len / 8, i;
    uint8_t a[8], b[16];
    int j;

    AES_set_encrypt_key(kek, 128, &key);
    memset(a, 0xa6, 8);
    memcpy(out + 8, in, len);
    for (j = 0; j <= 5; j++) {
        for (i = 1; i <= n; i++) {
            uint64_t t = n * j + i;
            int k;

            memcpy(b, a, 8);
            memcpy(b + 8, out + 8 * i, 8);
            AES_encrypt(b, b, &key);
            memcpy(a, b, 8);
            for (k = 0; k < 8; k++) {
                a[7 - k] ^= t >> (8 * k);
            }
            memcpy(out + 8 * i, b + 8, 8);
        }
    }
    memcpy(out, a, 8);
}

static void fw_eapol_send(BCM43455WlanState *s, uint16_t key_info,
                          const uint8_t *kd, size_t kdlen)
{
    BCMFwState *fw = &s->fw;
    const BCMVirtualAP *ap = &fw->aps[fw->assoc_ap];
    uint8_t bdc[BCDC_HEADER_LEN] = { BCDC_PROTO_VER << 4, 0, 0, 0 };
    size_t len = ETH_HLEN + EK_DATA + kdlen;
    g_autofree uint8_t *f = g_malloc0(len);
    uint8_t *e = f + ETH_HLEN;

    memcpy(f, fw->sta, 6);
    memcpy(f + 6, ap->bssid, 6);
    stw_be_p(f + 12, ETH_P_EAPOL);
    e[0] = 2;                           /* 802.1X-2004 */
    e[1] = 3;                           /* EAPOL-Key */
    stw_be_p(e + 2, EK_DATA - 4 + kdlen);
    e[4] = 2;                           /* RSN key descriptor */
    stw_be_p(e + EK_KEY_INFO, key_info);
    stw_be_p(e + 7, 16);                /* CCMP key length */
    stq_be_p(e + EK_REPLAY, fw->replay);
    memcpy(e + EK_NONCE, fw->anonce, 32);
    stw_be_p(e + EK_DATA_LEN, kdlen);
    memcpy(e + EK_DATA, kd, kdlen);
    if (key_info & KI_MIC) {
        fw_eapol_mic(fw->ptk, e, EK_DATA + kdlen, e + EK_MIC);
    }
    trace_bcm43455_eapol("tx", key_info);
    bcm43455_bus_send(s, SDPCM_DATA_CHANNEL, bdc, sizeof(bdc), f, len);
}

static void fw_eapol_msg1(BCM43455WlanState *s)
{
    BCMFwState *fw = &s->fw;

    fw->replay++;
    fw_eapol_send(s, KI_VER_AES_HMAC_SHA1 | KI_PAIRWISE | KI_ACK, NULL, 0);
}

static void fw_eapol_msg3(BCM43455WlanState *s)
{
    BCMFwState *fw = &s->fw;
    uint8_t kd[64], wrapped[72];
    size_t n = 0;

    kd[n++] = 48;                       /* RSN element, as in the beacon */
    kd[n++] = sizeof(rsn);
    memcpy(kd + n, rsn, sizeof(rsn));
    n += sizeof(rsn);
    kd[n++] = 0xdd;                     /* GTK KDE */
    kd[n++] = 6 + sizeof(fw->gtk);
    kd[n++] = 0x00;
    kd[n++] = 0x0f;
    kd[n++] = 0xac;
    kd[n++] = 0x01;
    kd[n++] = 0x01;                     /* key id 1 */
    kd[n++] = 0x00;
    memcpy(kd + n, fw->gtk, sizeof(fw->gtk));
    n += sizeof(fw->gtk);
    if (n % 8) {                        /* padding */
        kd[n++] = 0xdd;
        while (n % 8) {
            kd[n++] = 0;
        }
    }
    fw_aes_wrap(fw->ptk + 16, kd, n, wrapped);
    fw->replay++;
    fw_eapol_send(s, KI_VER_AES_HMAC_SHA1 | KI_PAIRWISE | KI_INSTALL |
                  KI_ACK | KI_MIC | KI_SECURE | KI_ENC_KEY_DATA,
                  wrapped, n + 8);
}

static void fw_deauth(BCM43455WlanState *s, uint16_t reason)
{
    BCMFwState *fw = &s->fw;
    BCMVirtualAP *ap;

    if (fw->assoc_ap < 0) {
        return;
    }
    ap = &fw->aps[fw->assoc_ap];
    fw->assoc_ap = -1;
    fw->port_open = false;
    fw->eapol_stage = EAPOL_IDLE;
    timer_del(fw->eapol_timer);
    fw_send_event(s, E_DEAUTH_IND, E_STATUS_SUCCESS, reason, 0, ap->bssid,
                  NULL, 0);
    fw_send_event(s, E_LINK, E_STATUS_SUCCESS, reason, 0, ap->bssid,
                  NULL, 0);
}

static void fw_eapol_timer(void *opaque)
{
    BCM43455WlanState *s = opaque;
    BCMFwState *fw = &s->fw;

    if (fw->assoc_ap < 0) {
        return;
    }
    if (fw->eapol_tries++ >= 3) {
        /* the supplicant never answered correctly (wrong passphrase) */
        fw_deauth(s, WLAN_REASON_4WAY_TIMEOUT);
        return;
    }
    switch (fw->eapol_stage) {
    case EAPOL_WAIT_M2:
        fw_eapol_msg1(s);
        break;
    case EAPOL_WAIT_M4:
        fw_eapol_msg3(s);
        break;
    default:
        return;
    }
    timer_mod(fw->eapol_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 1000);
}

static void fw_eapol_start(BCM43455WlanState *s)
{
    BCMFwState *fw = &s->fw;

    qemu_guest_getrandom_nofail(fw->anonce, sizeof(fw->anonce));
    qemu_guest_getrandom_nofail(fw->gtk, sizeof(fw->gtk));
    memcpy(fw->sta, fw->mac, 6);
    fw->eapol_stage = EAPOL_WAIT_M2;
    fw->eapol_tries = 0;
    timer_mod(fw->eapol_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 50);
}

/* EAPOL frame sent by the host to the AP */
static void fw_eapol_rx(BCM43455WlanState *s, const uint8_t *f, size_t len)
{
    BCMFwState *fw = &s->fw;
    const BCMVirtualAP *ap = &fw->aps[fw->assoc_ap];
    g_autofree uint8_t *e = NULL;
    uint16_t ki;
    size_t elen;
    uint8_t mic[16];

    if (len < ETH_HLEN + EK_DATA || !ap->secure || fw->sup_wpa) {
        return;
    }
    elen = len - ETH_HLEN;
    e = g_memdup2(f + ETH_HLEN, elen);
    if (e[1] != 3 || e[4] != 2) {
        return;                         /* not an RSN EAPOL-Key frame */
    }
    elen = MIN(elen, 4 + lduw_be_p(e + 2));
    ki = lduw_be_p(e + EK_KEY_INFO);
    trace_bcm43455_eapol("rx", ki);
    if (!(ki & KI_MIC) || (ki & KI_ACK) ||
        ldq_be_p(e + EK_REPLAY) != fw->replay) {
        return;
    }

    if (fw->eapol_stage == EAPOL_WAIT_M2 && !(ki & KI_SECURE)) {
        uint8_t pmk[32];

        memcpy(fw->sta, f + 6, 6);
        fw_wpa_pmk(ap->uplink ? s->passphrase : "", ap->ssid, pmk);
        fw_wpa_ptk(pmk, ap->bssid, fw->sta, fw->anonce, e + EK_NONCE,
                   fw->ptk);
        fw_eapol_mic(fw->ptk, e, elen, mic);
        if (memcmp(mic, e + EK_MIC, 16)) {
            return;     /* wrong PSK: ignore, msg 1 will time out */
        }
        fw->eapol_stage = EAPOL_WAIT_M4;
        fw->eapol_tries = 0;
        fw_eapol_msg3(s);
        timer_mod(fw->eapol_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 1000);
    } else if (fw->eapol_stage == EAPOL_WAIT_M4 && (ki & KI_SECURE)) {
        fw_eapol_mic(fw->ptk, e, elen, mic);
        if (memcmp(mic, e + EK_MIC, 16)) {
            return;
        }
        fw->eapol_stage = EAPOL_DONE;
        timer_del(fw->eapol_timer);
        fw->port_open = true;
    }
}

/* ---------------------------------------------------------------------- */
/* Association                                                             */

enum {
    JOIN_IDLE,
    JOIN_ASSOC,         /* send AUTH/ASSOC/LINK/SET_SSID */
    JOIN_SUP,           /* send PSK_SUP */
};

static bool fw_check_pmk(BCMFwState *fw, const BCMVirtualAP *ap,
                         const char *passphrase)
{
    uint8_t pmk[32];

    if (!fw->pmk_set) {
        return false;
    }
    if (fw->pmk_len == 32) {
        fw_wpa_pmk(passphrase, ap->ssid, pmk);
        return !memcmp(pmk, fw->pmk, 32);
    }
    /* passphrase handed down as text */
    return fw->pmk_len == strlen(passphrase) &&
           !memcmp(fw->pmk, passphrase, fw->pmk_len);
}

static void fw_join_timer(void *opaque)
{
    BCM43455WlanState *s = opaque;
    BCMFwState *fw = &s->fw;
    BCMVirtualAP *ap;

    if (fw->pending_ap < 0) {
        static const uint8_t zero[6];

        fw->join_stage = JOIN_IDLE;
        fw_send_event(s, E_SET_SSID, E_STATUS_NO_NETWORKS, 0, 0, zero,
                      NULL, 0);
        return;
    }
    ap = &fw->aps[fw->pending_ap];

    switch (fw->join_stage) {
    case JOIN_ASSOC:
        fw_send_event(s, E_AUTH, E_STATUS_SUCCESS, 0, 0, ap->bssid, NULL, 0);
        fw_send_event(s, E_ASSOC, E_STATUS_SUCCESS, 0, 0, ap->bssid,
                      NULL, 0);
        fw->assoc_ap = fw->pending_ap;
        fw->assoc_time_ms = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
        fw->tx_pkts = fw->rx_pkts = 0;
        fw->tx_bytes = fw->rx_bytes = 0;
        fw_send_event(s, E_LINK, E_STATUS_SUCCESS, 0, EVENT_MSG_LINK,
                      ap->bssid, NULL, 0);
        fw_send_event(s, E_SET_SSID, E_STATUS_SUCCESS, 0, 0, ap->bssid,
                      NULL, 0);
        if (ap->secure && fw->sup_wpa) {
            fw->join_stage = JOIN_SUP;
            timer_mod(fw->join_timer,
                      qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 50);
            return;
        }
        if (ap->secure) {
            fw_eapol_start(s);  /* the host runs the supplicant */
        } else {
            fw->port_open = true;
        }
        break;
    case JOIN_SUP:
        if (fw_check_pmk(fw, ap, ap->uplink ? s->passphrase : "")) {
            fw_send_event(s, E_PSK_SUP, E_STATUS_FWSUP_COMPLETED, 0, 0,
                          ap->bssid, NULL, 0);
            fw->port_open = true;
        } else {
            /* wrong key: 4-way handshake times out, AP deauthenticates */
            fw_send_event(s, E_PSK_SUP, E_STATUS_FWSUP_FAIL, 15, 0,
                          ap->bssid, NULL, 0);
            fw->assoc_ap = -1;
            fw_send_event(s, E_DEAUTH, E_STATUS_SUCCESS, 15, 0, ap->bssid,
                          NULL, 0);
            fw_send_event(s, E_LINK, E_STATUS_SUCCESS, 15, 0, ap->bssid,
                          NULL, 0);
        }
        break;
    }
    fw->join_stage = JOIN_IDLE;
}

static int fw_join(BCM43455WlanState *s, const uint8_t *p, size_t len,
                   bool ext)
{
    BCMFwState *fw = &s->fw;
    const uint8_t *bssid = NULL;
    uint32_t ssid_len;

    if (len < 36) {
        return BCME_BADARG;
    }
    ssid_len = MIN(ldl_le_p(p), 32);
    if (ext && len >= 62) {
        bssid = p + 56;     /* ext_join_params.assoc_le.bssid */
    } else if (!ext && len >= 42) {
        bssid = p + 36;     /* join_params.params_le.bssid */
    }
    trace_bcm43455_join(ssid_len, (const char *)p + 4);
    fw->assoc_ap = -1;
    fw->port_open = false;
    fw->eapol_stage = EAPOL_IDLE;
    timer_del(fw->eapol_timer);
    fw->pending_ap = fw_find_ap(fw, p + 4, ssid_len, bssid);
    fw->join_stage = JOIN_ASSOC;
    timer_mod(fw->join_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 100);
    return BCME_OK;
}

static void fw_disassoc(BCM43455WlanState *s, bool event)
{
    BCMFwState *fw = &s->fw;

    timer_del(fw->join_timer);
    timer_del(fw->eapol_timer);
    fw->join_stage = JOIN_IDLE;
    fw->eapol_stage = EAPOL_IDLE;
    fw->port_open = false;
    if (fw->assoc_ap >= 0) {
        BCMVirtualAP *ap = &fw->aps[fw->assoc_ap];

        fw->assoc_ap = -1;
        if (event) {
            fw_send_event(s, E_DISASSOC, E_STATUS_SUCCESS, 0, 0, ap->bssid,
                          NULL, 0);
            fw_send_event(s, E_LINK, E_STATUS_SUCCESS, 0, 0, ap->bssid,
                          NULL, 0);
        }
    }
}

/* ---------------------------------------------------------------------- */
/* iovars                                                                  */

static int fw_int_result(uint8_t *out, size_t outlen, uint32_t v)
{
    if (outlen < 4) {
        return BCME_BUFTOOSHORT;
    }
    stl_le_p(out, v);
    return BCME_OK;
}

static int fw_str_result(uint8_t *out, size_t outlen, const char *str)
{
    size_t l = strlen(str) + 1;

    if (outlen < l) {
        return BCME_BUFTOOSHORT;
    }
    memcpy(out, str, l);
    return BCME_OK;
}

/* integer iovars that are simply stored and read back */
static const char *const fw_plain_iovars[] = {
    "mpc", "arp_ol", "arpoe", "ndoe", "allmulti", "roam_off", "bcn_timeout",
    "assoc_listen", "apsta", "txbf", "frameburst", "ampdu_ba_wsize",
    "ampdu_mpdu", "ack_ratio", "ack_ratio_depth", "sgi_tx", "sgi_rx",
    "wme", "wme_apsd", "toe_ol", "mfp", "bus:txglom", "bus:txglomalign",
    "PM", "mimo_bw_cap", "obss_coex", "roam_trigger", "roam_delta",
    "scan_assoc_time", "scan_unassoc_time", "scan_passive_time",
    "scan_home_time", "chanspec_sel", "nmode_protection", "lpc",
    "pm2_sleep_ret", "bcn_li_dtim", "bcn_li_bcn", "assoc_retry_max",
    "wpa_auth", "auth", "eap_restrict", "wsec_restrict", "fbt",
    "fbt_cap", "pfn", "dtim_assoc",
    "ampdu_hostreorder", "tdls_enable", "mpc_mode",
};

#define FW_MAX_PLAIN    ARRAY_SIZE(fw_plain_iovars)
QEMU_BUILD_BUG_ON(FW_MAX_PLAIN > BCM_FW_MAX_PLAIN);

static int fw_plain_index(const char *name)
{
    size_t i;

    for (i = 0; i < FW_MAX_PLAIN; i++) {
        if (!strcmp(name, fw_plain_iovars[i])) {
            return i;
        }
    }
    return -1;
}

static int fw_get_var(BCM43455WlanState *s, const char *name,
                      const uint8_t *params, size_t plen, uint8_t *out,
                      size_t outlen)
{
    BCMFwState *fw = &s->fw;
    int idx;

    if (!strcmp(name, "cur_etheraddr")) {
        if (outlen < 6) {
            return BCME_BUFTOOSHORT;
        }
        memcpy(out, fw->mac, 6);
        return BCME_OK;
    }
    if (!strcmp(name, "ver")) {
        return fw_str_result(out, outlen, FW_VERSION_STR "\n");
    }
    if (!strcmp(name, "clmver")) {
        return fw_str_result(out, outlen, FW_CLMVER_STR);
    }
    if (!strcmp(name, "cap")) {
        return fw_str_result(out, outlen, FW_CAP_STR);
    }
    if (!strcmp(name, "clmload_status") || !strcmp(name, "txcapload_status")) {
        return fw_int_result(out, outlen, 0);
    }
    if (!strcmp(name, "event_msgs")) {
        size_t n = MIN(outlen, sizeof(fw->event_mask));

        memcpy(out, fw->event_mask, n);
        return BCME_OK;
    }
    if (!strcmp(name, "event_msgs_ext")) {
        size_t n = sizeof(fw->event_mask);

        if (outlen < 4 + n) {
            return BCME_BUFTOOSHORT;
        }
        out[0] = 1;
        out[1] = 0;
        out[2] = n;
        out[3] = n;
        memcpy(out + 4, fw->event_mask, n);
        return BCME_OK;
    }
    if (!strcmp(name, "country")) {
        if (outlen < 12) {
            return BCME_BUFTOOSHORT;
        }
        memset(out, 0, 12);
        memcpy(out, fw->country, 4);
        stl_le_p(out + 4, 0);
        memcpy(out + 8, fw->country, 4);
        return BCME_OK;
    }
    if (!strcmp(name, "chanspecs")) {
        /* the query may carry a chanspec selecting the bandwidth */
        bool bw40 = plen >= 2 && (lduw_le_p(params) & 0x3800) == 0x1800;
        uint32_t n = 0, c;

        if (outlen < 4 + 4 * 18) {
            return BCME_BUFTOOSHORT;
        }
        for (c = 1; c <= 13; c++) {
            if (!bw40) {
                stl_le_p(out + 4 + 4 * n++, CHSPEC_2G_20(c));
                continue;
            }
            if (c <= 9) {           /* 40 MHz, control on lower 20 */
                stl_le_p(out + 4 + 4 * n++, 0x1800 | (c + 2));
            }
            if (c >= 5) {           /* 40 MHz, control on upper 20 */
                stl_le_p(out + 4 + 4 * n++, 0x1900 | (c - 2));
            }
        }
        stl_le_p(out, n);
        return BCME_OK;
    }
    if (!strcmp(name, "chanspec")) {
        int ch = fw->assoc_ap >= 0 ? fw->aps[fw->assoc_ap].channel : 1;

        return fw_int_result(out, outlen, CHSPEC_2G_20(ch));
    }
    if (!strcmp(name, "nmode")) {
        return fw_int_result(out, outlen, 1);
    }
    if (!strcmp(name, "vhtmode")) {
        return fw_int_result(out, outlen, 0);
    }
    if (!strcmp(name, "bw_cap")) {
        uint32_t band = plen >= 4 ? ldl_le_p(params) : 2;

        /* 20 MHz on 2.4 GHz; no 5 GHz radio */
        return fw_int_result(out, outlen, band == 2 ? 1 : 0);
    }
    if (!strcmp(name, "rxchain") || !strcmp(name, "txchain") ||
        !strcmp(name, "txstreams")) {
        return fw_int_result(out, outlen, 1);
    }
    if (!strcmp(name, "sta_info")) {
        /* struct brcmf_sta_info_le, version 4 (200 bytes) */
        const BCMVirtualAP *ap;
        int8_t rssi;
        int i;

        if (fw->assoc_ap < 0 || plen < 6) {
            return BCME_NOTASSOCIATED;
        }
        ap = &fw->aps[fw->assoc_ap];
        if (memcmp(params, ap->bssid, 6)) {
            return BCME_BADARG;
        }
        if (outlen < 200) {
            return BCME_BUFTOOSHORT;
        }
        rssi = ap->rssi;
        memset(out, 0, 200);
        stw_le_p(out, 4);                           /* ver */
        stw_le_p(out + 2, 200);                     /* len */
        stw_le_p(out + 4, 0x0401);                  /* ESS, short slot */
        stl_le_p(out + 8, 0x02 | 0x08 | 0x10 |      /* WME AUTHE ASSOC */
                 (fw->port_open ? 0x20 : 0) |       /* AUTHO */
                 0x4000);                           /* SCBSTATS */
        memcpy(out + 16, ap->bssid, 6);
        stl_le_p(out + 44, (qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) -
                            fw->assoc_time_ms) / 1000);
        stl_le_p(out + 52, fw->tx_pkts);
        stl_le_p(out + 60, fw->rx_pkts);
        stl_le_p(out + 68, 65000);                  /* tx rate, kbit/s */
        stl_le_p(out + 72, 65000);                  /* rx rate */
        stl_le_p(out + 84, fw->tx_pkts);
        stl_le_p(out + 88, fw->rx_pkts);
        stq_le_p(out + 96, fw->tx_bytes);
        stq_le_p(out + 104, fw->rx_bytes);
        for (i = 0; i < 1; i++) {
            out[144 + i] = rssi;                    /* average */
            out[148 + i] = (uint8_t)-92;            /* noise floor */
            out[168 + i] = rssi;                    /* last packet */
        }
        return BCME_OK;
    }
    if (!strcmp(name, "qtxpower")) {
        return fw_int_result(out, outlen, 20 * 4);  /* 20 dBm */
    }
    if (!strcmp(name, "per_chan_info")) {
        return fw_int_result(out, outlen, 0);   /* no radar, active scan */
    }
    if (!strcmp(name, "sup_wpa")) {
        return fw_int_result(out, outlen, fw->sup_wpa);
    }
    if (!strcmp(name, "wsec")) {
        return fw_int_result(out, outlen, fw->wsec);
    }
    if (!strcmp(name, "assoc_info")) {
        if (outlen < 8) {
            return BCME_BUFTOOSHORT;
        }
        memset(out, 0, 8);
        return BCME_OK;
    }
    if (!strcmp(name, "wme_ac_sta")) {
        memset(out, 0, outlen);
        return BCME_OK;
    }
    idx = fw_plain_index(name);
    if (idx >= 0) {
        return fw_int_result(out, outlen, fw->plain[idx]);
    }
    qemu_log_mask(LOG_UNIMP, "bcm43455: unhandled GET iovar '%s'\n", name);
    return BCME_UNSUPPORTED;
}

static int fw_set_var(BCM43455WlanState *s, const char *name,
                      const uint8_t *p, size_t plen)
{
    BCMFwState *fw = &s->fw;
    uint32_t v = plen >= 4 ? ldl_le_p(p) : 0;
    int idx;

    if (!strcmp(name, "cur_etheraddr")) {
        if (plen < 6) {
            return BCME_BADARG;
        }
        memcpy(fw->mac, p, 6);
        return BCME_OK;
    }
    if (!strcmp(name, "event_msgs")) {
        memcpy(fw->event_mask, p, MIN(plen, sizeof(fw->event_mask)));
        return BCME_OK;
    }
    if (!strcmp(name, "event_msgs_ext")) {
        /* struct eventmsgs_ext: ver, command, len, maxgetsize, mask[] */
        size_t n;

        if (plen < 4 || p[0] != 1) {
            return BCME_BADARG;
        }
        n = MIN(MIN(p[2], plen - 4), sizeof(fw->event_mask));
        switch (p[1]) {
        case 3:     /* set mask */
            memset(fw->event_mask, 0, sizeof(fw->event_mask));
            memcpy(fw->event_mask, p + 4, n);
            break;
        case 1:     /* set bits */
            for (size_t i = 0; i < n; i++) {
                fw->event_mask[i] |= p[4 + i];
            }
            break;
        case 2:     /* reset bits */
            for (size_t i = 0; i < n; i++) {
                fw->event_mask[i] &= ~p[4 + i];
            }
            break;
        default:
            return BCME_BADARG;
        }
        return BCME_OK;
    }
    if (!strcmp(name, "clmload") || !strcmp(name, "txcapload") ||
        !strcmp(name, "join_pref") || !strcmp(name, "mcast_list") ||
        !strcmp(name, "wpaie") || !strcmp(name, "vndr_ie") ||
        !strcmp(name, "arp_hostip_clear") || !strcmp(name, "arp_hostip") ||
        !strcmp(name, "nd_hostip_clear") || !strcmp(name, "nd_hostip") ||
        !strcmp(name, "wsec_key") || !strcmp(name, "pmkid_info") ||
        !strcmp(name, "bw_cap") || !strcmp(name, "country")) {
        /* keys: the virtual link is not encrypted, nothing to install */
        if (!strcmp(name, "country") && plen >= 4) {
            memcpy(fw->country, p, 4);
            fw->country[3] = 0;
        }
        return BCME_OK;
    }
    if (!strcmp(name, "escan")) {
        return fw_escan(s, p, plen);
    }
    if (!strcmp(name, "join")) {
        return fw_join(s, p, plen, true);
    }
    if (!strcmp(name, "sup_wpa")) {
        fw->sup_wpa = v;
        return BCME_OK;
    }
    if (!strcmp(name, "wsec")) {
        fw->wsec = v;
        return BCME_OK;
    }
    if (!strcmp(name, "bus:rxglom")) {
        return BCME_UNSUPPORTED;    /* no glomming: one frame per CMD53 */
    }
    idx = fw_plain_index(name);
    if (idx >= 0) {
        fw->plain[idx] = v;
        return BCME_OK;
    }
    qemu_log_mask(LOG_UNIMP, "bcm43455: unhandled SET iovar '%s'\n", name);
    return BCME_UNSUPPORTED;
}

/* ---------------------------------------------------------------------- */
/* dcmds                                                                   */

static int fw_dcmd(BCM43455WlanState *s, uint32_t cmd, bool set,
                   uint8_t *buf, size_t inlen, size_t outlen)
{
    BCMFwState *fw = &s->fw;
    uint32_t v = inlen >= 4 ? ldl_le_p(buf) : 0;

    if (cmd == WLC_GET_VAR || cmd == WLC_SET_VAR) {
        size_t nlen = strnlen((char *)buf, inlen);
        g_autofree char *name = g_strndup((char *)buf, nlen);
        const uint8_t *params = buf + MIN(nlen + 1, inlen);
        size_t plen = inlen - MIN(nlen + 1, inlen);
        const char *n = name;
        g_autofree uint8_t *pcopy = NULL;

        if (g_str_has_prefix(n, "bsscfg:")) {
            n += 7;
            if (plen < 4) {
                return BCME_BADARG;
            }
            if (ldl_le_p(params) != 0) {
                return BCME_UNSUPPORTED;    /* only the primary bsscfg */
            }
            params += 4;
            plen -= 4;
        }
        trace_bcm43455_iovar(set, n);
        if (set) {
            return fw_set_var(s, n, params, plen);
        }
        /* results overwrite the request buffer */
        pcopy = g_memdup2(params, plen);
        return fw_get_var(s, n, pcopy, plen, buf, outlen);
    }

    trace_bcm43455_dcmd(cmd, set, inlen);
    switch (cmd) {
    case WLC_GET_VERSION:
        return fw_int_result(buf, outlen, 2);   /* d11ac io type */
    case WLC_UP:
        fw->up = true;
        return BCME_OK;
    case WLC_DOWN:
        fw->up = false;
        timer_del(fw->escan_timer);
        fw_disassoc(s, false);
        return BCME_OK;
    case WLC_GET_REVINFO: {
        static const uint32_t ri[17] = {
            0x14e4,     /* vendorid */
            0x43ab,     /* deviceid */
            0x9,        /* radiorev */
            6,          /* chiprev */
            54,         /* corerev */
            0x6e4,      /* boardid */
            0x14e4,     /* boardvendor */
            0x1101,     /* boardrev */
            0x072d1090, /* driverrev 7.45.16.144 */
            0x3c1,      /* ucoderev */
            0,          /* bus: SDIO */
            0x4345,     /* chipnum */
            11,         /* phytype: AC */
            0x13,       /* phyrev */
            0,          /* anarev */
            2,          /* chippkg */
            0,          /* nvramrev */
        };
        size_t i;

        if (outlen < sizeof(ri)) {
            return BCME_BUFTOOSHORT;
        }
        for (i = 0; i < ARRAY_SIZE(ri); i++) {
            stl_le_p(buf + 4 * i, ri[i]);
        }
        return BCME_OK;
    }
    case WLC_GET_BANDLIST:
        if (outlen < 8) {
            return BCME_BUFTOOSHORT;
        }
        stl_le_p(buf, 1);
        stl_le_p(buf + 4, 2);           /* WLC_BAND_2G */
        return BCME_OK;
    case WLC_GET_PHYLIST:
        return fw_str_result(buf, outlen, "v");
    case WLC_GET_PHYTYPE:
        return fw_int_result(buf, outlen, 11);
    case WLC_SET_INFRA:
        fw->infra = v;
        return BCME_OK;
    case WLC_GET_INFRA:
        return fw_int_result(buf, outlen, fw->infra);
    case WLC_SET_AUTH:
        fw->auth = v;
        return BCME_OK;
    case WLC_GET_AUTH:
        return fw_int_result(buf, outlen, fw->auth);
    case WLC_SET_WSEC:
        fw->wsec = v;
        return BCME_OK;
    case WLC_GET_WSEC:
        return fw_int_result(buf, outlen, fw->wsec);
    case WLC_SET_PM:
        fw->pm = v;
        return BCME_OK;
    case WLC_GET_PM:
        return fw_int_result(buf, outlen, fw->pm);
    case WLC_GET_AP:
        return fw_int_result(buf, outlen, 0);
    case WLC_GET_RADIO:
        return fw_int_result(buf, outlen, 0);
    case WLC_SET_SSID:
        return fw_join(s, buf, inlen, false);
    case WLC_DISASSOC:
        fw_disassoc(s, true);
        return BCME_OK;
    case WLC_SET_WSEC_PMK: {
        uint16_t kl;

        if (inlen < 4) {
            return BCME_BADARG;
        }
        kl = MIN(lduw_le_p(buf), MIN(sizeof(fw->pmk), inlen - 4));
        memcpy(fw->pmk, buf + 4, kl);
        fw->pmk_len = kl;
        fw->pmk_set = true;
        return BCME_OK;
    }
    case WLC_GET_BSSID:
        if (fw->assoc_ap < 0) {
            return BCME_NOTASSOCIATED;
        }
        if (outlen < 6) {
            return BCME_BUFTOOSHORT;
        }
        memcpy(buf, fw->aps[fw->assoc_ap].bssid, 6);
        return BCME_OK;
    case WLC_GET_SSID:
        if (outlen < 36) {
            return BCME_BUFTOOSHORT;
        }
        memset(buf, 0, 36);
        if (fw->assoc_ap >= 0) {
            const char *ssid = fw->aps[fw->assoc_ap].ssid;

            stl_le_p(buf, strlen(ssid));
            memcpy(buf + 4, ssid, strlen(ssid));
        }
        return BCME_OK;
    case WLC_GET_CHANNEL: {
        int ch = fw->assoc_ap >= 0 ? fw->aps[fw->assoc_ap].channel : 1;

        if (outlen < 12) {
            return BCME_BUFTOOSHORT;
        }
        stl_le_p(buf, ch);
        stl_le_p(buf + 4, ch);
        stl_le_p(buf + 8, 0);
        return BCME_OK;
    }
    case WLC_GET_BSS_INFO: {
        uint8_t tmp[1024];
        size_t l;

        if (fw->assoc_ap < 0) {
            return BCME_NOTASSOCIATED;
        }
        l = fw_build_bss_info(&fw->aps[fw->assoc_ap], tmp);
        if (outlen < 4 + l) {
            return BCME_BUFTOOSHORT;
        }
        stl_le_p(buf, outlen);
        memcpy(buf + 4, tmp, l);
        return BCME_OK;
    }
    case WLC_GET_RSSI:
        if (fw->assoc_ap < 0) {
            return BCME_NOTASSOCIATED;
        }
        return fw_int_result(buf, outlen,
                             (uint32_t)(int32_t)fw->aps[fw->assoc_ap].rssi);
    case WLC_GET_PHY_NOISE:
        return fw_int_result(buf, outlen, (uint32_t)-92);
    case WLC_GET_RATE:
        return fw_int_result(buf, outlen, 130);     /* 65 Mbit/s, MCS7 */
    case WLC_GET_PKTCNTS:
        memset(buf, 0, outlen);
        return BCME_OK;
    case WLC_GET_BCNPRD:
        return fw_int_result(buf, outlen, 100);
    case WLC_GET_DTIMPRD:
        return fw_int_result(buf, outlen, 1);
    case WLC_GET_VALID_CHANNELS: {
        uint32_t i;

        if (outlen < 4 + 4 * 13) {
            return BCME_BUFTOOSHORT;
        }
        stl_le_p(buf, 13);
        for (i = 0; i < 13; i++) {
            stl_le_p(buf + 4 + 4 * i, i + 1);
        }
        return BCME_OK;
    }
    case WLC_GET_ASSOCLIST:
        if (outlen < 10) {
            return BCME_BUFTOOSHORT;
        }
        stl_le_p(buf, fw->assoc_ap >= 0);
        if (fw->assoc_ap >= 0) {
            memcpy(buf + 4, fw->aps[fw->assoc_ap].bssid, 6);
        }
        return BCME_OK;
    case WLC_GET_REGULATORY:
        return fw_int_result(buf, outlen, 0);
    case WLC_GET_KEY_PRIMARY:
        return fw_int_result(buf, outlen, 0);
    case WLC_SET_PROMISC:
    case WLC_SET_CHANNEL:
    case WLC_SET_RADIO:
    case WLC_SET_KEY:
    case WLC_SET_PASSIVE_SCAN:
    case WLC_SET_COUNTRY:
    case 32: case 34:           /* SRL, LRL */
    case 55: case 57:           /* roam trigger / delta */
    case 76: case 78:           /* beacon / DTIM period */
    case 185: case 187: case 258:   /* scan channel times */
    case 121:                   /* SCB authorize */
    case 205:                   /* assoc prefer */
    case 219:                   /* fakefrag */
    case 236:                   /* key primary */
        return BCME_OK;
    case WLC_SCAN:
        return BCME_UNSUPPORTED;
    default:
        qemu_log_mask(LOG_UNIMP, "bcm43455: unhandled %s dcmd %u (len %zu)\n",
                      set ? "SET" : "GET", cmd, inlen);
        return BCME_UNSUPPORTED;
    }
}

void bcm43455_fw_rx_ctrl(BCM43455WlanState *s, const uint8_t *msg,
                         size_t len)
{
    uint32_t cmd, dlen, flags;
    size_t inlen, outlen;
    g_autofree uint8_t *buf = NULL;
    uint8_t hdr[BCDC_DCMD_HDRLEN];
    bool set;
    int status;

    if (len < BCDC_DCMD_HDRLEN) {
        return;
    }
    cmd = ldl_le_p(msg);
    dlen = ldl_le_p(msg + 4);
    flags = ldl_le_p(msg + 8);
    set = flags & BCDC_DCMD_SET;
    inlen = MIN(len - BCDC_DCMD_HDRLEN, dlen);
    outlen = MIN(dlen, BCDC_DCMD_MAXLEN);

    buf = g_malloc0(MAX(outlen, inlen) + 1);
    memcpy(buf, msg + BCDC_DCMD_HDRLEN, inlen);
    status = fw_dcmd(s, cmd, set, buf, inlen, outlen);

    stl_le_p(hdr, cmd);
    stl_le_p(hdr + 4, dlen);
    if (status != BCME_OK) {
        flags |= BCDC_DCMD_ERROR;
    }
    stl_le_p(hdr + 8, flags);
    stl_le_p(hdr + 12, (uint32_t)status);
    bcm43455_bus_send(s, SDPCM_CONTROL_CHANNEL, hdr, sizeof(hdr), buf,
                      set ? 0 : outlen);
}

/* ---------------------------------------------------------------------- */
/* Data path                                                               */

static BCMVirtualAP *fw_uplink_ap(BCM43455WlanState *s)
{
    BCMFwState *fw = &s->fw;

    if (!fw->up || fw->assoc_ap < 0 || !fw->port_open) {
        return NULL;
    }
    return fw->aps[fw->assoc_ap].uplink ? &fw->aps[fw->assoc_ap] : NULL;
}

void bcm43455_fw_rx_data(BCM43455WlanState *s, const uint8_t *pkt,
                         size_t len)
{
    size_t off;

    if (len < BCDC_HEADER_LEN) {
        return;
    }
    off = BCDC_HEADER_LEN + pkt[3] * 4;
    if (off + ETH_HLEN > len) {
        return;
    }
    if (lduw_be_p(pkt + off + 12) == ETH_P_EAPOL) {
        if (s->fw.up && s->fw.assoc_ap >= 0) {
            fw_eapol_rx(s, pkt + off, len - off);
        }
        return;
    }
    if (!fw_uplink_ap(s)) {
        return;     /* not associated with the bridged AP: frame is lost */
    }
    s->fw.tx_pkts++;
    s->fw.tx_bytes += len - off;
    qemu_send_packet(qemu_get_queue(s->nic), pkt + off, len - off);
}

bool bcm43455_fw_can_receive(BCM43455WlanState *s)
{
    return g_queue_get_length(&s->rxq) < FW_MAX_RXQ;
}

ssize_t bcm43455_fw_net_receive(BCM43455WlanState *s, const uint8_t *buf,
                                size_t size)
{
    uint8_t bdc[BCDC_HEADER_LEN] = { BCDC_PROTO_VER << 4, 0, 0, 0 };

    if (!s->f2_enabled || !fw_uplink_ap(s) || size < ETH_HLEN) {
        return size;
    }
    s->fw.rx_pkts++;
    s->fw.rx_bytes += size;
    bcm43455_bus_send(s, SDPCM_DATA_CHANNEL, bdc, sizeof(bdc), buf, size);
    return size;
}

/* ---------------------------------------------------------------------- */

static void fw_setup_aps(BCM43455WlanState *s)
{
    BCMFwState *fw = &s->fw;
    BCMVirtualAP *ap;
    size_t i;

    fw->num_aps = 0;
    ap = &fw->aps[fw->num_aps++];
    pstrcpy(ap->ssid, sizeof(ap->ssid), s->ssid ?: "QEMU-WiFi");
    memcpy(ap->bssid, (uint8_t[]){ 0x52, 0x54, 0x00, 0xa0, 0x00, 0x01 }, 6);
    ap->channel = s->ap_channel >= 1 && s->ap_channel <= 13 ?
                  s->ap_channel : 6;
    ap->rssi = -42;
    ap->secure = s->passphrase && *s->passphrase;
    ap->uplink = true;

    for (i = 0; i < ARRAY_SIZE(ap_neighbors) && fw->num_aps < BCM_MAX_APS;
         i++) {
        ap = &fw->aps[fw->num_aps++];
        pstrcpy(ap->ssid, sizeof(ap->ssid), ap_neighbors[i]);
        memcpy(ap->bssid,
               (uint8_t[]){ 0x52, 0x54, 0x00, 0xa0, 0x00, 0x02 + i }, 6);
        ap->channel = 11;
        ap->rssi = -78;
        ap->secure = true;
        ap->uplink = false;
    }
}

void bcm43455_fw_reset(BCM43455WlanState *s)
{
    BCMFwState *fw = &s->fw;

    timer_del(fw->escan_timer);
    timer_del(fw->join_timer);
    timer_del(fw->eapol_timer);
    fw->eapol_stage = EAPOL_IDLE;
    fw->port_open = false;
    fw->replay = 0;
    fw->up = false;
    memcpy(fw->mac, s->conf.macaddr.a, 6);
    memset(fw->event_mask, 0, sizeof(fw->event_mask));
    pstrcpy(fw->country, sizeof(fw->country), "XZ");
    fw->wsec = fw->wpa_auth = fw->auth = 0;
    fw->infra = 1;
    fw->sup_wpa = 0;
    fw->pm = 0;
    fw->pmk_set = false;
    fw->pmk_len = 0;
    fw->escan_next = -1;
    fw->assoc_ap = -1;
    fw->pending_ap = -1;
    fw->join_stage = JOIN_IDLE;
    memset(fw->plain, 0, sizeof(fw->plain));
}

void bcm43455_fw_boot(BCM43455WlanState *s)
{
    bcm43455_fw_reset(s);
}

void bcm43455_fw_init(BCM43455WlanState *s)
{
    BCMFwState *fw = &s->fw;

    fw->escan_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, fw_escan_timer, s);
    fw->join_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, fw_join_timer, s);
    fw->eapol_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, fw_eapol_timer, s);
    fw_setup_aps(s);
    bcm43455_fw_reset(s);
}
