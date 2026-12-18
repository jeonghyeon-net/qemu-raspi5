/*
 * Infineon/Cypress CYW43455 (BCM4345/6) Wi-Fi: internal interfaces between
 * the SDIO/backplane model (bcm43455_wlan.c) and the emulated dongle
 * firmware (bcm43455_fw.c).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_NET_BCM43455_WLAN_H
#define HW_NET_BCM43455_WLAN_H

#include "hw/core/qdev.h"
#include "net/net.h"
#include "qemu/queue.h"
#include "qemu/timer.h"

#define TYPE_BCM43455_WLAN "bcm43455-wlan"
OBJECT_DECLARE_SIMPLE_TYPE(BCM43455WlanState, BCM43455_WLAN)

/* SDPCM channels */
#define SDPCM_CONTROL_CHANNEL   0
#define SDPCM_EVENT_CHANNEL     1
#define SDPCM_DATA_CHANNEL      2

#define BCM_MAX_APS             4
#define BCM_FW_MAX_PLAIN        64
#define BCM_RXQ_LOW_WATER       16  /* resume network rx below this */

/* A virtual access point visible to the emulated radio */
typedef struct BCMVirtualAP {
    char ssid[33];
    uint8_t bssid[6];
    uint8_t channel;
    int8_t rssi;
    bool secure;            /* WPA2-PSK (CCMP) if true, open otherwise */
    bool uplink;            /* connected to the -netdev backend */
} BCMVirtualAP;

/* Emulated firmware state (bcm43455_fw.c) */
typedef struct BCMFwState {
    bool up;
    uint8_t mac[6];
    uint8_t event_mask[32];
    char country[4];
    uint32_t wsec;
    uint32_t wpa_auth;
    uint32_t auth;
    uint32_t infra;
    uint32_t sup_wpa;
    uint32_t pm;
    uint32_t roam_off;
    uint32_t mpc;
    uint32_t plain[BCM_FW_MAX_PLAIN];   /* simple integer iovars */
    bool pmk_set;
    uint8_t pmk[64];
    uint32_t pmk_len;

    /* scan */
    uint16_t escan_sync_id;
    QEMUTimer *escan_timer;
    int escan_next;

    /* association */
    int assoc_ap;           /* index in aps[], -1 if not associated */
    int pending_ap;
    QEMUTimer *join_timer;
    int join_stage;

    /* WPA2-PSK authenticator of the virtual AP (host supplicant case) */
    QEMUTimer *eapol_timer;
    int eapol_stage;
    int eapol_tries;
    bool port_open;
    uint64_t replay;
    uint8_t sta[6];
    uint8_t anonce[32];
    uint8_t ptk[48];            /* KCK | KEK | TK */
    uint8_t gtk[16];

    /* station statistics */
    int64_t assoc_time_ms;
    uint32_t tx_pkts, rx_pkts;
    uint64_t tx_bytes, rx_bytes;

    BCMVirtualAP aps[BCM_MAX_APS];
    int num_aps;
} BCMFwState;

struct BCM43455WlanState {
    DeviceState parent_obj;

    /* properties */
    DeviceState *sdio;
    NICConf conf;
    char *ssid;
    char *passphrase;
    uint32_t ap_channel;

    NICState *nic;

    /* SDIO function 1 registers */
    uint8_t cardcap;
    uint8_t cardctrl;
    uint8_t sepint;
    uint8_t clkcsr;
    uint8_t sleepcsr;
    uint8_t devctl;
    uint8_t watermark;
    uint8_t mesbusyctrl;
    uint8_t wakeupctrl;
    uint8_t pullup;
    uint32_t sbaddr;
    bool f2_enabled;

    /* backplane cores */
    uint32_t wrap_ioctl[4];
    uint32_t wrap_resetctl[4];
    uint32_t cc_pmucontrol;
    uint32_t cc_chipctl_addr;
    uint32_t cc_chipctl[8];
    uint32_t cc_watchdog;
    uint32_t cr4_bankidx;
    uint32_t sd_corecontrol;
    uint32_t sd_intstatus;
    uint32_t sd_hostintmask;
    uint32_t sd_intmask;
    uint32_t sd_tosbmailbox;
    uint32_t sd_tosbmailboxdata;
    uint32_t sd_tohostmailboxdata;

    uint8_t *ram;
    bool fw_running;

    /* F2 frame FIFOs */
    GQueue rxq;                 /* dongle -> host SDPCM frames */
    uint32_t rx_off;            /* read offset in the head frame */
    uint8_t rx_seq;
    GByteArray *txbuf;          /* host -> dongle frame being received */
    uint8_t tx_seq_expect;      /* next host sequence number */

    BCMFwState fw;
};

/* bus layer services for the firmware */
void bcm43455_bus_send(BCM43455WlanState *s, int chan, const void *hdr,
                       size_t hdrlen, const void *data, size_t len);

/* firmware entry points */
void bcm43455_fw_init(BCM43455WlanState *s);
void bcm43455_fw_reset(BCM43455WlanState *s);
void bcm43455_fw_boot(BCM43455WlanState *s);
void bcm43455_fw_rx_ctrl(BCM43455WlanState *s, const uint8_t *msg,
                         size_t len);
void bcm43455_fw_rx_data(BCM43455WlanState *s, const uint8_t *pkt,
                         size_t len);
bool bcm43455_fw_can_receive(BCM43455WlanState *s);
ssize_t bcm43455_fw_net_receive(BCM43455WlanState *s, const uint8_t *buf,
                                size_t size);

#endif /* HW_NET_BCM43455_WLAN_H */
