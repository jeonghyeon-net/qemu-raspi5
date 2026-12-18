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
 *   - discovery: an HCI Inquiry reports one emulated BR/EDR peer and LE
 *     scanning reports one emulated advertiser, both with a name, so that
 *     "bluetoothctl scan on" finds something.
 *
 * Not emulated: connections (Create Connection / LE Create Connection are
 * answered with "Page Timeout"/"Connection Failed to be Established").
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
#include "qemu/bswap.h"
#include "chardev/char.h"
#include "chardev/char-serial.h"
#include "hw/char/bcm43xx_bt.h"
#include "trace.h"

#define H4_CMD      0x01
#define H4_ACL      0x02
#define H4_SCO      0x03
#define H4_EVT      0x04

#define EVT_INQUIRY_COMPLETE        0x01
#define EVT_CONN_COMPLETE           0x03
#define EVT_REMOTE_NAME_REQ_COMPLETE 0x07
#define EVT_CMD_COMPLETE            0x0e
#define EVT_CMD_STATUS              0x0f
#define EVT_HARDWARE_ERROR          0x10
#define EVT_INQUIRY_RESULT_RSSI     0x22
#define EVT_EXT_INQUIRY_RESULT      0x2f
#define EVT_LE_META                 0x3e
#define EVT_VENDOR                  0xff

#define LE_ADV_REPORT               0x02
#define LE_CONN_COMPLETE            0x01

#define HCI_ERR_UNKNOWN_CMD         0x01
#define HCI_ERR_PAGE_TIMEOUT        0x04
#define HCI_ERR_CONN_FAIL_EST       0x3e

#define OGF(op)     ((op) >> 10)
#define OCF(op)     ((op) & 0x3ff)

/* Broadcom LMP sub-versions (see btbcm.c) */
#define BCM4345C0_SUBVER            0x6119
#define BCM4345C0_ROM_REV           0x0000
#define BCM4345C0_PATCH_REV         0x0382  /* "build 0898" */

#define PEER_NAME_BREDR             "QEMU Virtual Headset"
#define PEER_NAME_LE                "QEMU Virtual Beacon"

struct BCM43xxBTChardev {
    Chardev parent;

    GByteArray *in;     /* bytes written by the guest (H4 from host) */
    GByteArray *out;    /* bytes waiting to be delivered to the guest */
    QEMUBH *flush_bh;
    QEMUTimer *inquiry_timer;
    QEMUTimer *le_scan_timer;

    uint8_t bdaddr[6];
    uint8_t peer_bdaddr[6];
    uint8_t peer_le_addr[6];
    char local_name[248];
    uint8_t class_of_dev[3];
    uint8_t scan_enable;
    uint8_t inquiry_mode;
    uint8_t le_scan_enable;
    uint8_t le_scan_filter_dup;
    bool patch_ram_running;     /* between Download Minidriver and Launch */
    bool patched;
    unsigned le_reports;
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
    { 17, 0 }, { 17, 1 }, { 17, 5 }, { 17, 6 },
    { 18, 0 }, { 18, 7 },
    { 19, 0 }, { 19, 1 }, { 19, 2 }, { 19, 3 },
    { 20, 3 },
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

static void bt_report_inquiry_peer(BCM43xxBTChardev *s)
{
    /* Class: Audio/Video, Wearable Headset, Rendering+Audio services */
    static const uint8_t cod[3] = { 0x04, 0x04, 0x24 };
    uint8_t ev[255] = { 0 };
    uint8_t *p = ev;

    if (s->inquiry_mode == 2) {
        size_t n = 0;
        uint8_t *eir = &ev[15];

        *p++ = 1;                               /* num responses */
        memcpy(p, s->peer_bdaddr, 6); p += 6;
        *p++ = 0x01;                            /* page scan rep mode R1 */
        *p++ = 0x00;                            /* reserved */
        memcpy(p, cod, 3); p += 3;
        stw_le_p(p, 0x8000 | 0x1234); p += 2;   /* clock offset */
        *p++ = (uint8_t)-52;                    /* RSSI */
        n += ad_put(eir + n, 0x09, PEER_NAME_BREDR, strlen(PEER_NAME_BREDR));
        bt_send_event(s, EVT_EXT_INQUIRY_RESULT, ev, 15 + 240);
    } else {
        *p++ = 1;
        memcpy(p, s->peer_bdaddr, 6); p += 6;
        *p++ = 0x01;
        *p++ = 0x00;
        memcpy(p, cod, 3); p += 3;
        stw_le_p(p, 0x8000 | 0x1234); p += 2;
        *p++ = (uint8_t)-52;
        bt_send_event(s, EVT_INQUIRY_RESULT_RSSI, ev, p - ev);
    }
}

static void bt_le_scan_tick(void *opaque)
{
    BCM43xxBTChardev *s = opaque;
    uint8_t ev[64];
    uint8_t ad[31];
    size_t adlen = 0;
    uint8_t flags = 0x06;   /* LE General Discoverable, BR/EDR not supported */
    uint8_t *p = ev;

    if (!s->le_scan_enable) {
        return;
    }
    adlen += ad_put(ad + adlen, 0x01, &flags, 1);
    adlen += ad_put(ad + adlen, 0x09, PEER_NAME_LE, strlen(PEER_NAME_LE));

    *p++ = LE_ADV_REPORT;
    *p++ = 1;                       /* num reports */
    *p++ = 0x00;                    /* ADV_IND */
    *p++ = 0x01;                    /* random address */
    memcpy(p, s->peer_le_addr, 6); p += 6;
    *p++ = adlen;
    memcpy(p, ad, adlen); p += adlen;
    *p++ = (uint8_t)(-60 - (s->le_reports++ & 7));
    bt_le_meta(s, ev, p - ev);

    timer_mod(s->le_scan_timer,
              qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 300);
}

static void bt_reset(BCM43xxBTChardev *s)
{
    timer_del(s->inquiry_timer);
    timer_del(s->le_scan_timer);
    s->scan_enable = 0;
    s->inquiry_mode = 0;
    s->le_scan_enable = 0;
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

    switch (op) {
    /* ---- Link control ---- */
    case 0x0401: /* Inquiry */
        bt_cmd_status(s, op, 0);
        bt_report_inquiry_peer(s);
        /* Inquiry_Length is in 1.28 s units; finish early for comfort */
        timer_mod(s->inquiry_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) +
                  MIN(p[3], 4) * 1280);
        return;
    case 0x0402: /* Inquiry Cancel */
        timer_del(s->inquiry_timer);
        break;
    case 0x0405: /* Create Connection */
        bt_cmd_status(s, op, 0);
        r[0] = HCI_ERR_PAGE_TIMEOUT;
        memcpy(&r[3], p, 6);
        r[9] = 0x01;
        bt_send_event(s, EVT_CONN_COMPLETE, r, 11);
        return;
    case 0x0406: /* Disconnect */
    case 0x0411: /* Authentication Requested */
    case 0x0413: /* Set Connection Encryption */
    case 0x041b: /* Read Remote Supported Features */
    case 0x041c: /* Read Remote Extended Features */
    case 0x041d: /* Read Remote Version Information */
    case 0x041f: /* Read Clock Offset */
        bt_cmd_status(s, op, 0x02);  /* Unknown Connection Identifier */
        return;
    case 0x0419: /* Remote Name Request */
        bt_cmd_status(s, op, 0);
        memcpy(&r[1], p, 6);
        if (!memcmp(p, s->peer_bdaddr, 6)) {
            pstrcpy((char *)&r[7], 248, PEER_NAME_BREDR);
        } else {
            r[0] = HCI_ERR_PAGE_TIMEOUT;
        }
        bt_send_event(s, EVT_REMOTE_NAME_REQ_COMPLETE, r, 255);
        return;
    case 0x0408: /* Create Connection Cancel */
    case 0x041a: /* Remote Name Request Cancel */
    case 0x040b: /* Link Key Request Reply */
    case 0x040c: /* Link Key Request Negative Reply */
    case 0x040d: /* PIN Code Request Reply */
    case 0x040e: /* PIN Code Request Negative Reply */
    case 0x042b: /* IO Capability Request Reply */
    case 0x042c: /* User Confirmation Request Reply */
    case 0x042d: /* User Confirmation Request Negative Reply */
    case 0x042e: /* User Passkey Request Reply */
    case 0x042f: /* User Passkey Request Negative Reply */
    case 0x0434: /* IO Capability Request Negative Reply */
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

    /* ---- Status ---- */
    case 0x1405: /* Read RSSI */
        memcpy(&r[1], p, 2);
        rlen = 4;
        r[0] = 0x02;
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
    case 0x200d: /* LE Create Connection */
        bt_cmd_status(s, op, 0);
        return;     /* never completes; host cancels with 0x200e */
    case 0x200e: /* LE Create Connection Cancel */
        bt_cmd_complete(s, op, r, 1);
        r[0] = LE_CONN_COMPLETE;
        r[1] = 0x02;    /* Unknown Connection Identifier -> cancelled */
        bt_le_meta(s, r, 19);
        return;
    case 0x200f: /* LE Read Filter Accept List Size */
        r[1] = 32;
        rlen = 2;
        break;
    case 0x2017: /* LE Encrypt */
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
    case 0x2016: /* LE Read Remote Features */
    case 0x2019: /* LE Enable Encryption */
        bt_cmd_status(s, op, 0x02);
        return;

    /* ---- Broadcom vendor commands ---- */
    case 0xfc01: /* Write BD ADDR */
        memcpy(s->bdaddr, p, 6);
        break;
    case 0xfc18: /* Update UART Baud Rate */
    case 0xfc45: /* Write UART Clock Setting */
    case 0xfc27: /* Set Sleep Mode */
    case 0xfc1c: /* Write PCM Int Params */
    case 0xfc6d: /* Write SCO PCM Int Param */
    case 0xfc1e: /* Write PCM Data Format */
        break;
    case 0xfc1d: /* Read PCM Int Params */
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
        break;
    case 0xfc79: /* Read Verbose Config Version Info */
        r[1] = 101;                              /* chip id 4345 */
        stw_le_p(&r[2], 0x0002);                 /* target id */
        stw_le_p(&r[4], s->patched ? BCM4345C0_PATCH_REV : 0);
        rlen = 7;
        break;
    case 0xfc6e: /* Read Controller Features */
        r[1] = 0x07;
        rlen = 9;
        break;
    case 0xfc5a: /* Read USB Product */
        stw_le_p(&r[1], 0x0a5c);
        stw_le_p(&r[3], 0x4345);
        rlen = 5;
        break;

    /* Settings that only need a status-only "success" */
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
    case 0x2005: /* LE Set Random Address */
    case 0x2006: /* LE Set Advertising Parameters */
    case 0x2008: /* LE Set Advertising Data */
    case 0x2009: /* LE Set Scan Response Data */
    case 0x200a: /* LE Set Advertising Enable */
    case 0x2010: /* LE Clear Filter Accept List */
    case 0x2011: /* LE Add Device To Filter Accept List */
    case 0x2012: /* LE Remove Device From Filter Accept List */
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
            /* no connections: drop */
            break;
        case H4_SCO:
            if (s->in->len < 4) {
                return;
            }
            need = 4 + s->in->data[3];
            if (s->in->len < need) {
                return;
            }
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
     * The chip's unprogrammed address (43:45:C5:00:1F:AC): btbcm marks it
     * invalid, so Linux programs the DT local-bd-address with Write BD ADDR,
     * as on a real Pi.
     */
    static const uint8_t default_bdaddr[6] = {
        0xac, 0x1f, 0x00, 0xc5, 0x45, 0x43
    };
    static const uint8_t peer[6] = {
        0x01, 0xee, 0xff, 0x54, 0x00, 0x52      /* 52:00:54:FF:EE:01 */
    };
    static const uint8_t peer_le[6] = {
        0x02, 0xee, 0xff, 0x54, 0x00, 0xd2      /* D2:00:54:FF:EE:02 */
    };

    memcpy(s->bdaddr, default_bdaddr, 6);
    memcpy(s->peer_bdaddr, peer, 6);
    memcpy(s->peer_le_addr, peer_le, 6);
    pstrcpy(s->local_name, sizeof(s->local_name), "BCM4345C0");
    return true;
}

static void bt_chr_init(Object *obj)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);

    s->in = g_byte_array_new();
    s->out = g_byte_array_new();
    s->flush_bh = qemu_bh_new(bt_flush, s);
    s->inquiry_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, bt_inquiry_done, s);
    s->le_scan_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, bt_le_scan_tick, s);
}

static void bt_chr_finalize(Object *obj)
{
    BCM43xxBTChardev *s = CHARDEV_BCM43XX_BT(obj);

    timer_free(s->inquiry_timer);
    timer_free(s->le_scan_timer);
    qemu_bh_delete(s->flush_bh);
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
