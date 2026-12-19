/*
 * BCM2712 (Raspberry Pi 5) HDMI transmitters
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * No public datasheet: the registers and their behaviour are those Linux
 * drivers/gpu/drm/vc4/vc4_hdmi*.c (the "brcm,bcm2712-hdmi0/1" variants)
 * relies on.  Each transmitter is register files for its "hdmi" core,
 * "dvp", "phy", "rm", "packet", "metadata", "csc" and "cec" windows, with:
 *  - HOTPLUG.CONNECTED following the "connected" property; a change pulses
 *    the hpd-connected or hpd-removed interrupt (aon_intr);
 *  - RAM_PACKET_STATUS reporting the infoframes RAM_PACKET_CONFIG enables;
 *  - FIFO_CTL.RECENTER_DONE and SCHEDULER_CONTROL.HDMI_ACTIVE answering
 *    at once;
 *  - the CEC controller, with a virtual TV on the bus (see below);
 *  - the pixel (TMDS character) rate recovered from the PHY PLL set-up
 *    (RM_OFFSET and PLL_VCOCLK_DIV) so the pixel valve can pace vblanks;
 *  - an EDID responder on the port's DDC bus: a 1920x1080@60 HDMI monitor
 *    (or "xres" x "yres") with the usual lower modes, LPCM 2.0 audio, and
 *    CEC physical address 1.0.0.0 / 2.0.0.0;
 *  - audio: the MAI FIFO (in the shared "hd" block) raises DREQ to the
 *    40-bit DMA while it has room and drains at the sample rate into the
 *    "audiodev" backend (16 bits per sample, MAI_CTL's channel count), or
 *    into nothing, in virtual time, without one.
 *
 * TYPE_BCM2712_HDMI_HD is the "hd" block both ports share (DVP_CTL, the
 * MAI audio FIFOs, VID_CTL, frame counters) and the DVP clock/reset
 * controller ("brcm,brcm2711-dvp").
 */

#include "qemu/osdep.h"
#include "qemu/ctype.h"
#include "qemu/cutils.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "hw/display/bcm2712_hdmi.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/i2c/i2c.h"
#include "hw/core/qdev-properties-system.h"
#include "migration/vmstate.h"
#include "trace.h"

static const uint32_t bcm2712_hdmi_mr_size[BCM2712_HDMI_NUM_MR] = {
    [BCM2712_HDMI_MR_CORE] = 0x300,
    [BCM2712_HDMI_MR_DVP] = 0x200,
    [BCM2712_HDMI_MR_PHY] = 0x300,
    [BCM2712_HDMI_MR_RM] = 0x80,
    [BCM2712_HDMI_MR_PACKET] = 0x200,
    [BCM2712_HDMI_MR_METADATA] = 0x800,
    [BCM2712_HDMI_MR_CSC] = 0x80,
    [BCM2712_HDMI_MR_CEC] = 0x100,
};

static const char *const bcm2712_hdmi_mr_name[BCM2712_HDMI_NUM_MR] = {
    "hdmi", "dvp", "phy", "rm", "packet", "metadata", "csc", "cec",
};

/* "hdmi" core */
#define CORE_FIFO_CTL               0x07c
#define  FIFO_CTL_RECENTER_DONE     BIT(14)
#define CORE_RAM_PACKET_CONFIG      0x0c4
#define  RAM_PACKET_ENABLE          BIT(16)
#define CORE_RAM_PACKET_STATUS      0x0cc
#define CORE_SCHEDULER_CONTROL      0x0e8
#define  SCHED_HDMI_ACTIVE          BIT(1)
#define  SCHED_MODE_HDMI            BIT(0)
#define CORE_HOTPLUG                0x1c8
#define  HOTPLUG_CONNECTED          BIT(0)

/* "phy" and "rm" */
#define PHY_PLL_VCOCLK_DIV          0x02c
#define  VCOCLK_DIV_VCODIV_MASK     0x3ff
#define RM_OFFSET                   0x018
#define  RM_OFFSET_OFFSET_MASK      0x7fffffff
#define HDMI_REFCLK_HZ              54000000ULL

/* "hd" (shared) */
#define HD_DVP_CTL                  0x000
#define HD_MAI_BASE(p)              (0x010 + (p) * 0x20)
#define  HD_MAI_CTL                 0x00
#define  HD_MAI_THR                 0x04
#define  HD_MAI_FMT                 0x08
#define  HD_MAI_DATA                0x0c
#define  HD_MAI_SMP                 0x10
#define HD_VID_CTL(p)               (0x044 + (p) * 4)
#define HD_FRAME_COUNT(p)           (0x060 + (p) * 4)
#define HD_SIZE                     0x100

#define MAI_CTL_DLATE               BIT(15)
#define MAI_CTL_BUSY                BIT(14)
#define MAI_CTL_FULL                BIT(11)
#define MAI_CTL_EMPTY               BIT(10)
#define MAI_CTL_FLUSH               BIT(9)
#define MAI_CTL_ENABLE              BIT(3)
#define MAI_CTL_ERRORE              BIT(2)
#define MAI_CTL_ERRORF              BIT(1)
#define MAI_CTL_RESET               BIT(0)
#define MAI_CTL_W1C                 (MAI_CTL_DLATE | MAI_CTL_ERRORE | \
                                     MAI_CTL_ERRORF)
#define MAI_CTL_STATUS              (MAI_CTL_BUSY | MAI_CTL_FULL | \
                                     MAI_CTL_EMPTY)

#define VID_CTL_ENABLE              BIT(31)

/* ---------------------------------------------------------------------- */
/* EDID */

typedef struct HDMITiming {
    uint16_t h, hfp, hsync, hbp;
    uint16_t v, vfp, vsync, vbp;
    uint32_t khz;
    bool hpos, vpos;
    uint8_t vic;                /* CTA-861 VIC, 0 if none */
} HDMITiming;

/* CTA-861 timings of the modes the monitor offers */
static const HDMITiming hdmi_cta_modes[] = {
    { 1920, 88, 44, 148, 1080, 4, 5, 36, 148500, true, true, 16 },
    { 1280, 110, 40, 220, 720, 5, 5, 20, 74250, true, true, 4 },
    { 1920, 528, 44, 148, 1080, 4, 5, 36, 148500, true, true, 31 },
    { 1280, 440, 40, 220, 720, 5, 5, 20, 74250, true, true, 19 },
    { 720, 16, 62, 60, 480, 9, 6, 30, 27000, false, false, 3 },
    { 720, 12, 64, 68, 576, 5, 5, 39, 27000, false, false, 18 },
    { 640, 16, 96, 48, 480, 10, 2, 33, 25175, false, false, 1 },
};

/* VESA CVT reduced blanking (v1) timings for an arbitrary size at 60 Hz */
static HDMITiming hdmi_cvt_rb(uint16_t w, uint16_t h)
{
    HDMITiming t = { .h = w & ~7, .v = h, .hfp = 48, .hsync = 32,
                     .hbp = 80, .vfp = 3, .hpos = true, .vpos = false };
    unsigned vsync = 10, vblank, htotal;
    double line_us;

    if (h * 4 == w * 3) {
        vsync = 4;
    } else if (h * 16 == w * 9) {
        vsync = 5;
    } else if (h * 16 == w * 10) {
        vsync = 6;
    } else if (h * 5 == w * 4 || h * 15 == w * 9) {
        vsync = 7;
    }
    /* At least 460 us of vertical blanking */
    line_us = (1000000.0 / 60 - 460) / h;
    vblank = 460 / line_us + 1;
    vblank = MAX(vblank, t.vfp + vsync + 6);
    t.vsync = vsync;
    t.vbp = vblank - t.vfp - vsync;
    htotal = t.h + 160;
    t.khz = (uint32_t)((uint64_t)htotal * (h + vblank) * 60 / 1000);
    t.khz -= t.khz % 250;
    return t;
}

static void hdmi_edid_dtd(uint8_t *d, const HDMITiming *t,
                          uint16_t wmm, uint16_t hmm)
{
    unsigned hbl = t->hfp + t->hsync + t->hbp;
    unsigned vbl = t->vfp + t->vsync + t->vbp;

    d[0] = (t->khz / 10) & 0xff;
    d[1] = (t->khz / 10) >> 8;
    d[2] = t->h & 0xff;
    d[3] = hbl & 0xff;
    d[4] = ((t->h >> 8) << 4) | (hbl >> 8);
    d[5] = t->v & 0xff;
    d[6] = vbl & 0xff;
    d[7] = ((t->v >> 8) << 4) | (vbl >> 8);
    d[8] = t->hfp & 0xff;
    d[9] = t->hsync & 0xff;
    d[10] = ((t->vfp & 0xf) << 4) | (t->vsync & 0xf);
    d[11] = ((t->hfp >> 8) << 6) | ((t->hsync >> 8) << 4) |
            ((t->vfp >> 4) << 2) | (t->vsync >> 4);
    d[12] = wmm & 0xff;
    d[13] = hmm & 0xff;
    d[14] = ((wmm >> 8) << 4) | (hmm >> 8);
    d[15] = 0;
    d[16] = 0;
    d[17] = 0x18 | (t->vpos ? 0x04 : 0) | (t->hpos ? 0x02 : 0);
}

static void hdmi_edid_text(uint8_t *d, uint8_t tag, const char *text)
{
    size_t n = strlen(text);

    memset(d, 0, 18);
    d[3] = tag;
    memset(d + 5, ' ', 13);
    memcpy(d + 5, text, MIN(n, 13));
    if (n < 13) {
        d[5 + n] = '\n';
    }
}

static void hdmi_edid_checksum(uint8_t *b)
{
    uint8_t sum = 0;

    for (int i = 0; i < 127; i++) {
        sum += b[i];
    }
    b[127] = -sum;
}

static void bcm2712_hdmi_build_edid(BCM2712HDMIState *s)
{
    static const struct {
        uint16_t w, h;
        uint8_t b0, b1;
    } std[] = {
        { 1680, 1050, 0xb3, 0x00 }, { 1600, 900, 0xa9, 0xc0 },
        { 1440, 900, 0x95, 0x00 }, { 1280, 1024, 0x81, 0x80 },
        { 1280, 800, 0x81, 0x00 }, { 1280, 720, 0x81, 0xc0 },
        { 1920, 1200, 0xd1, 0x00 }, { 2560, 1440, 0xff, 0xc0 },
    };
    uint8_t *e = s->edid, *c = s->edid + 128, *p;
    uint16_t w = s->xres ?: 1920, h = s->yres ?: 1080;
    uint16_t wmm = w * 254 / 960, hmm = h * 254 / 960;    /* 96 dpi */
    HDMITiming pref;
    int i, n;

    memset(s->edid, 0, sizeof(s->edid));

    pref = hdmi_cvt_rb(w, h);
    for (i = 0; i < ARRAY_SIZE(hdmi_cta_modes); i++) {
        if (hdmi_cta_modes[i].h == w && hdmi_cta_modes[i].v == h) {
            pref = hdmi_cta_modes[i];
            break;
        }
    }

    /* Base block */
    memcpy(e, "\x00\xff\xff\xff\xff\xff\xff\x00", 8);
    e[8] = 0x46;                        /* "QEM" */
    e[9] = 0xad;
    e[10] = 0x34 + s->port;             /* product code */
    e[11] = 0x12;
    e[12] = 1 + s->port;                /* serial number */
    e[16] = 1;                          /* week */
    e[17] = 2026 - 1990;                /* year */
    e[18] = 1;                          /* EDID 1.3 */
    e[19] = 3;
    e[20] = 0x80;                       /* digital input */
    e[21] = (wmm + 5) / 10;
    e[22] = (hmm + 5) / 10;
    e[23] = 120;                        /* gamma 2.2 */
    e[24] = 0x0a;                       /* RGB, preferred timing in DTD1 */
    /* sRGB chromaticity */
    memcpy(e + 25, "\xee\x91\xa3\x54\x4c\x99\x26\x0f\x50\x54", 10);
    e[35] = 0x21;                       /* 640x480@60, 800x600@60 */
    e[36] = 0x08;                       /* 1024x768@60 */
    for (i = 0; i < 8; i++) {
        e[38 + 2 * i] = 0x01;
        e[39 + 2 * i] = 0x01;
    }
    for (i = 0, n = 0; i < ARRAY_SIZE(std) && n < 8; i++) {
        if (std[i].w <= w && std[i].h <= h &&
            !(std[i].w == w && std[i].h == h)) {
            e[38 + 2 * n] = std[i].b0;
            e[39 + 2 * n] = std[i].b1;
            n++;
        }
    }
    hdmi_edid_dtd(e + 54, &pref, wmm, hmm);
    /* Range limits: 24-75 Hz, 15-135 kHz, 600 MHz */
    memset(e + 72, 0, 18);
    e[75] = 0xfd;
    e[77] = 24;
    e[78] = 75;
    e[79] = 15;
    e[80] = 135;
    e[81] = 60;
    e[82] = 0x00;
    e[83] = 0x0a;
    memset(e + 84, ' ', 6);
    hdmi_edid_text(e + 90, 0xfc, s->port ? "QEMU HDMI-B" : "QEMU HDMI-A");
    hdmi_edid_text(e + 108, 0xff, s->port ? "RPI5EMU-1" : "RPI5EMU-0");
    e[126] = 1;                         /* one extension */
    hdmi_edid_checksum(e);

    /* CTA-861 extension */
    c[0] = 0x02;
    c[1] = 0x03;
    c[3] = 0x40 | 1;                    /* basic audio, 1 native DTD */
    p = c + 4;
    /* Video data block */
    {
        uint8_t *hdr = p++;

        for (i = 0; i < ARRAY_SIZE(hdmi_cta_modes); i++) {
            const HDMITiming *t = &hdmi_cta_modes[i];

            if (t->h <= w && t->v <= h) {
                *p++ = t->vic | (t->vic == pref.vic ? 0x80 : 0);
            }
        }
        *hdr = (2 << 5) | (p - hdr - 1);
    }
    /* Audio data block: LPCM, 2 channels, 32/44.1/48 kHz, 16/20/24 bit */
    *p++ = (1 << 5) | 3;
    *p++ = (1 << 3) | 1;
    *p++ = 0x07;
    *p++ = 0x07;
    /* Speaker allocation: FL/FR */
    *p++ = (4 << 5) | 3;
    *p++ = 0x01;
    *p++ = 0x00;
    *p++ = 0x00;
    /* HDMI vendor-specific block: physical address 1.0.0.0 / 2.0.0.0 */
    *p++ = (3 << 5) | 6;
    *p++ = 0x03;
    *p++ = 0x0c;
    *p++ = 0x00;
    *p++ = (1 + s->port) << 4;
    *p++ = 0x00;
    *p++ = 0x00;
    c[2] = p - c;
    /* The preferred mode again, as the native DTD */
    hdmi_edid_dtd(p, &pref, wmm, hmm);
    hdmi_edid_checksum(c);
}

/* DDC responder: an EDID EEPROM at 0x50 (and the E-DDC segment pointer) */
#define TYPE_BCM2712_HDMI_DDC "bcm2712-hdmi-ddc"
OBJECT_DECLARE_SIMPLE_TYPE(BCM2712HDMIDDCState, BCM2712_HDMI_DDC)

struct BCM2712HDMIDDCState {
    I2CSlave parent_obj;
    BCM2712HDMIState *hdmi;
    bool first;
    uint8_t ptr;
};

static int bcm2712_hdmi_ddc_event(I2CSlave *i2c, enum i2c_event event)
{
    BCM2712HDMIDDCState *d = BCM2712_HDMI_DDC(i2c);

    if (!d->hdmi->connected) {
        return -1;              /* nothing answers on an empty port */
    }
    if (event == I2C_START_SEND) {
        d->first = true;
    }
    return 0;
}

static uint8_t bcm2712_hdmi_ddc_rx(I2CSlave *i2c)
{
    BCM2712HDMIDDCState *d = BCM2712_HDMI_DDC(i2c);

    return d->hdmi->edid[d->ptr++];
}

static int bcm2712_hdmi_ddc_tx(I2CSlave *i2c, uint8_t data)
{
    BCM2712HDMIDDCState *d = BCM2712_HDMI_DDC(i2c);

    if (d->first) {
        d->ptr = data;
        d->first = false;
    }
    return 0;
}

static void bcm2712_hdmi_ddc_class_init(ObjectClass *oc, const void *data)
{
    I2CSlaveClass *k = I2C_SLAVE_CLASS(oc);

    k->event = bcm2712_hdmi_ddc_event;
    k->recv = bcm2712_hdmi_ddc_rx;
    k->send = bcm2712_hdmi_ddc_tx;
    DEVICE_CLASS(oc)->user_creatable = false;
}

void bcm2712_hdmi_attach_ddc(BCM2712HDMIState *s, I2CBus *bus)
{
    I2CSlave *slave = i2c_slave_new(TYPE_BCM2712_HDMI_DDC, 0x50);

    BCM2712_HDMI_DDC(slave)->hdmi = s;
    object_property_add_child(OBJECT(s), "ddc", OBJECT(slave));
    i2c_slave_realize_and_unref(slave, bus, &error_abort);
}

/* ---------------------------------------------------------------------- */
/* Transmitter */

static void bcm2712_hdmi_audio_update(BCM2712HDMIState *s);
static void bcm2712_hdmi_drain(void *opaque);

uint64_t bcm2712_hdmi_pixel_rate(BCM2712HDMIState *s)
{
    uint64_t offset = s->regs[BCM2712_HDMI_MR_RM][RM_OFFSET / 4] &
                      RM_OFFSET_OFFSET_MASK;
    uint32_t div = s->regs[BCM2712_HDMI_MR_PHY][PHY_PLL_VCOCLK_DIV / 4] &
                   VCOCLK_DIV_VCODIV_MASK;
    uint64_t vco;

    if (!offset || !div) {
        return 0;
    }
    /* RM_OFFSET is the VCO frequency in 9.22 units of half the 54 MHz ref */
    vco = offset * HDMI_REFCLK_HZ >> 21;
    return vco / (div * 10);
}

bool bcm2712_hdmi_connected(BCM2712HDMIState *s)
{
    return s->connected;
}

bool bcm2712_hdmi_video_enabled(BCM2712HDMIState *s)
{
    return s->connected && (s->vid_ctl & VID_CTL_ENABLE);
}

static void bcm2712_hdmi_pulse(BCM2712HDMIState *s, int n)
{
    qemu_irq_pulse(s->irq[n]);
}

/* ---------------------------------------------------------------------- */
/* CEC: the controller and a virtual TV on the bus */

/*
 * One message at a time goes over the CEC line: the controller's
 * transmission (TX_DATA, CNTRL_1 MESSAGE_LENGTH and START_XMIT_BEGIN)
 * or one of the TV's.  Each takes as long as on the wire (a 4.5 ms start
 * bit and 24 ms per byte), then the cec-tx interrupt reports whether a
 * follower acknowledged it (TX_STATUS_GOOD; broadcasts always are), or
 * a message for the controller's logical address (CNTRL_1 ADDR) or a
 * broadcast lands in RX_DATA with the cec-rx interrupt, and the receiver
 * stays off until CLEAR_RECEIVE_OFF.  CNTRL_5's TX/RX_SW_RESET hold the
 * controller off the bus.
 *
 * The TV (logical address 0, physical address 0.0.0.0, while a monitor
 * is plugged in and "cec-tv" is on) acknowledges what is sent to it and
 * answers as a CEC 2.0 TV would: physical address, OSD name, CEC
 * version, vendor id, power status, features, menu language, current
 * latency, and <Feature Abort> for what it does not support.  It turns
 * on with <Image View On>/<Text View On> and off with <Standby>
 * (broadcasting its new power status), follows <Active Source>, and
 * goes back to its own tuner on <Inactive Source>.  "cec-key" makes it
 * send a remote control key press (<User Control Pressed>, then <User
 * Control Released>) to the device on this port; "cec-send" sends any
 * message (hex bytes, header included).
 */
#define CEC_CNTRL_1                 0x010
#define  CEC_TX_EOM                 BIT(31)
#define  CEC_TX_STATUS_GOOD         BIT(30)
#define  CEC_RX_EOM                 BIT(29)
#define  CEC_RX_STATUS_GOOD         BIT(28)
#define  CEC_REC_WRD_CNT_SHIFT      24
#define  CEC_REC_WRD_CNT_MASK       (0xfu << CEC_REC_WRD_CNT_SHIFT)
#define  CEC_CLEAR_RECEIVE_OFF      BIT(21)
#define  CEC_START_XMIT_BEGIN       BIT(20)
#define  CEC_MESSAGE_LENGTH_SHIFT   16
#define  CEC_ADDR_SHIFT             12
#define CEC_CNTRL_5                 0x020
#define  CEC_TX_SW_RESET            BIT(27)
#define  CEC_RX_SW_RESET            BIT(26)
#define  CEC_RX_CEC_INT             BIT(23)
#define CEC_TX_DATA_1               0x028
#define CEC_RX_DATA_1               0x038

#define CEC_START_NS                (4500 * SCALE_US)
#define CEC_BYTE_NS                 (24 * SCALE_MS)
#define CEC_TV_DELAY_NS             (20 * SCALE_MS)     /* to reply */
#define CEC_KEY_HOLD_NS             (200 * SCALE_MS)

#define CEC_LA_TV                   0
#define CEC_LA_BROADCAST            15

/* opcodes the TV deals with */
#define CEC_FEATURE_ABORT           0x00
#define CEC_IMAGE_VIEW_ON           0x04
#define CEC_TEXT_VIEW_ON            0x0d
#define CEC_SET_MENU_LANGUAGE       0x32
#define CEC_STANDBY                 0x36
#define CEC_USER_CONTROL_PRESSED    0x44
#define CEC_USER_CONTROL_RELEASED   0x45
#define CEC_GIVE_OSD_NAME           0x46
#define CEC_SET_SYSTEM_AUDIO_MODE   0x72
#define CEC_SYSTEM_AUDIO_MODE_STATUS 0x7e
#define CEC_SET_OSD_NAME            0x47
#define CEC_ROUTING_CHANGE          0x80
#define CEC_ROUTING_INFORMATION     0x81
#define CEC_ACTIVE_SOURCE           0x82
#define CEC_GIVE_PHYSICAL_ADDR      0x83
#define CEC_REPORT_PHYSICAL_ADDR    0x84
#define CEC_REQUEST_ACTIVE_SOURCE   0x85
#define CEC_SET_STREAM_PATH         0x86
#define CEC_DEVICE_VENDOR_ID        0x87
#define CEC_GIVE_DEVICE_VENDOR_ID   0x8c
#define CEC_MENU_STATUS             0x8e
#define CEC_GIVE_DEVICE_POWER_STATUS 0x8f
#define CEC_REPORT_POWER_STATUS     0x90
#define CEC_GET_MENU_LANGUAGE       0x91
#define CEC_INACTIVE_SOURCE         0x9d
#define CEC_CEC_VERSION             0x9e
#define CEC_GET_CEC_VERSION         0x9f
#define CEC_REPORT_FEATURES         0xa6
#define CEC_GIVE_FEATURES           0xa5
#define CEC_REQUEST_CURRENT_LATENCY 0xa7
#define CEC_REPORT_CURRENT_LATENCY  0xa8
#define CEC_ABORT                   0xff

#define CEC_ABORT_UNRECOGNIZED      0
#define CEC_ABORT_REFUSED           4

#define CEC_VERSION_2_0             0x06
#define CEC_TV_OSD_NAME             "QEMU TV"

static bool bcm2712_hdmi_cec_tv_present(BCM2712HDMIState *s)
{
    return s->cec_tv && s->connected;
}

static bool bcm2712_hdmi_cec_enabled(BCM2712HDMIState *s)
{
    return !(s->regs[BCM2712_HDMI_MR_CEC][CEC_CNTRL_5 / 4] &
             (CEC_TX_SW_RESET | CEC_RX_SW_RESET));
}

static unsigned bcm2712_hdmi_cec_la(BCM2712HDMIState *s)
{
    return extract32(s->regs[BCM2712_HDMI_MR_CEC][CEC_CNTRL_1 / 4],
                     CEC_ADDR_SHIFT, 4);
}

static void bcm2712_hdmi_cec_schedule(BCM2712HDMIState *s);

/* The TV queues a message (header from the TV to @dest) */
static void bcm2712_hdmi_cec_tv_send(BCM2712HDMIState *s, unsigned dest,
                                     const uint8_t *data, unsigned len)
{
    BCM2712HDMICECMsg *m;

    if (s->cec_queue_len == BCM2712_HDMI_CEC_QUEUE || len > 15) {
        return;
    }
    m = &s->cec_queue[(s->cec_queue_head + s->cec_queue_len++) %
                      BCM2712_HDMI_CEC_QUEUE];
    m->len = len + 1;
    m->msg[0] = CEC_LA_TV << 4 | dest;
    memcpy(&m->msg[1], data, len);
    bcm2712_hdmi_cec_schedule(s);
}

/* CEC 2.0: a power state change is broadcast */
static void bcm2712_hdmi_cec_tv_power(BCM2712HDMIState *s, bool on)
{
    uint8_t m[] = { CEC_REPORT_POWER_STATUS, on ? 0 : 1 };

    if (s->cec_tv_on != on) {
        s->cec_tv_on = on;
        bcm2712_hdmi_cec_tv_send(s, CEC_LA_BROADCAST, m, sizeof(m));
    }
}

static void bcm2712_hdmi_cec_tv_report_pa(BCM2712HDMIState *s)
{
    /* physical address 0.0.0.0, primary device type TV */
    static const uint8_t m[] = { CEC_REPORT_PHYSICAL_ADDR, 0x00, 0x00, 0 };

    bcm2712_hdmi_cec_tv_send(s, CEC_LA_BROADCAST, m, sizeof(m));
}

/* The TV takes a message the controller sent */
static void bcm2712_hdmi_cec_tv_receive(BCM2712HDMIState *s,
                                        const uint8_t *msg, unsigned len)
{
    unsigned from = msg[0] >> 4, to = msg[0] & 0xf;
    bool directed = to == CEC_LA_TV;
    uint8_t op, r[16];

    if (len < 2 || from == CEC_LA_BROADCAST) {
        return;                 /* a poll, or from no one */
    }
    op = msg[1];
    switch (op) {
    case CEC_GIVE_PHYSICAL_ADDR:
        if (directed) {
            bcm2712_hdmi_cec_tv_report_pa(s);
        }
        return;
    case CEC_GIVE_OSD_NAME:
        if (directed) {
            r[0] = CEC_SET_OSD_NAME;
            memcpy(&r[1], CEC_TV_OSD_NAME, strlen(CEC_TV_OSD_NAME));
            bcm2712_hdmi_cec_tv_send(s, from, r,
                                     1 + strlen(CEC_TV_OSD_NAME));
        }
        return;
    case CEC_GET_CEC_VERSION:
        if (directed) {
            r[0] = CEC_CEC_VERSION;
            r[1] = CEC_VERSION_2_0;
            bcm2712_hdmi_cec_tv_send(s, from, r, 2);
        }
        return;
    case CEC_GIVE_DEVICE_POWER_STATUS:
        if (directed) {
            r[0] = CEC_REPORT_POWER_STATUS;
            r[1] = s->cec_tv_on ? 0 : 1;        /* on / standby */
            bcm2712_hdmi_cec_tv_send(s, from, r, 2);
        }
        return;
    case CEC_GIVE_DEVICE_VENDOR_ID:
        if (directed) {
            /* no IEEE OUI of its own: the "unknown vendor" id */
            r[0] = CEC_DEVICE_VENDOR_ID;
            r[1] = r[2] = r[3] = 0;
            bcm2712_hdmi_cec_tv_send(s, CEC_LA_BROADCAST, r, 4);
        }
        return;
    case CEC_GIVE_FEATURES:
        if (directed) {
            /* CEC 2.0, a TV, no RC profile or device features */
            r[0] = CEC_REPORT_FEATURES;
            r[1] = CEC_VERSION_2_0;
            r[2] = 0x80;
            r[3] = 0x00;
            r[4] = 0x00;
            bcm2712_hdmi_cec_tv_send(s, CEC_LA_BROADCAST, r, 5);
        }
        return;
    case CEC_GET_MENU_LANGUAGE:
        if (directed) {
            r[0] = CEC_SET_MENU_LANGUAGE;
            memcpy(&r[1], "eng", 3);
            bcm2712_hdmi_cec_tv_send(s, CEC_LA_BROADCAST, r, 4);
        }
        return;
    case CEC_IMAGE_VIEW_ON:
    case CEC_TEXT_VIEW_ON:
        if (directed) {
            bcm2712_hdmi_cec_tv_power(s, true);
        }
        return;
    case CEC_STANDBY:
        bcm2712_hdmi_cec_tv_power(s, false);
        return;
    case CEC_REQUEST_CURRENT_LATENCY:
        if (len >= 4 && !directed && !msg[2] && !msg[3]) {
            /* 0.0.0.0, 20 ms of video latency, audio not delayed */
            r[0] = CEC_REPORT_CURRENT_LATENCY;
            r[1] = r[2] = 0;
            r[3] = 20 / 2 + 1;
            r[4] = 1;
            bcm2712_hdmi_cec_tv_send(s, CEC_LA_BROADCAST, r, 5);
        }
        return;
    case CEC_ACTIVE_SOURCE:
        if (len >= 4 && !directed) {
            s->cec_active_source = msg[2] << 8 | msg[3];
        }
        return;
    case CEC_INACTIVE_SOURCE:
        if (len >= 4 && directed &&
            (s->cec_active_source == (msg[2] << 8 | msg[3]) ||
             s->cec_active_source == 0xffff)) {
            /* back to the TV's own tuner, which it announces */
            r[0] = CEC_ACTIVE_SOURCE;
            r[1] = r[2] = 0;
            s->cec_active_source = 0;
            bcm2712_hdmi_cec_tv_send(s, CEC_LA_BROADCAST, r, 3);
        }
        return;
    case CEC_REPORT_PHYSICAL_ADDR:
    case CEC_REQUEST_ACTIVE_SOURCE:     /* the TV is no source */
    case CEC_FEATURE_ABORT:
    case CEC_SET_OSD_NAME:
    case CEC_CEC_VERSION:
    case CEC_REPORT_POWER_STATUS:
    case CEC_DEVICE_VENDOR_ID:
    case CEC_REPORT_FEATURES:
    case CEC_SET_MENU_LANGUAGE:
    case CEC_MENU_STATUS:
    case CEC_ROUTING_CHANGE:
    case CEC_ROUTING_INFORMATION:
    case CEC_SET_STREAM_PATH:
    case CEC_USER_CONTROL_PRESSED:
    case CEC_USER_CONTROL_RELEASED:
    case CEC_SET_SYSTEM_AUDIO_MODE:     /* an audio system's, noted */
    case CEC_SYSTEM_AUDIO_MODE_STATUS:
        return;
    }
    if (directed) {
        r[0] = CEC_FEATURE_ABORT;
        r[1] = op;
        r[2] = op == CEC_ABORT ? CEC_ABORT_REFUSED : CEC_ABORT_UNRECOGNIZED;
        bcm2712_hdmi_cec_tv_send(s, from, r, 3);
    }
}

/* The message on the line has been sent: who saw it */
static void bcm2712_hdmi_cec_done(BCM2712HDMIState *s)
{
    uint32_t *r = s->regs[BCM2712_HDMI_MR_CEC];
    BCM2712HDMICECMsg *m = &s->cec_line;
    unsigned to = m->msg[0] & 0xf;

    if (s->cec_line_from_tv) {
        bool ours = bcm2712_hdmi_cec_enabled(s) &&
                    (to == CEC_LA_BROADCAST || to == bcm2712_hdmi_cec_la(s));

        trace_bcm2712_hdmi_cec_rx(s->port, m->len, m->msg[0],
                                  m->len > 1 ? m->msg[1] : 0, ours);
        if (!ours) {
            return;             /* nobody acknowledged */
        }
        for (int i = 0; i < 4; i++) {
            r[CEC_RX_DATA_1 / 4 + i] = ldl_le_p(&m->msg[i * 4]);
        }
        r[CEC_CNTRL_1 / 4] = (r[CEC_CNTRL_1 / 4] & ~CEC_REC_WRD_CNT_MASK) |
                             (m->len - 1) << CEC_REC_WRD_CNT_SHIFT |
                             CEC_RX_EOM | CEC_RX_STATUS_GOOD;
        r[CEC_CNTRL_5 / 4] |= CEC_RX_CEC_INT;
        s->cec_rx_off = true;
        bcm2712_hdmi_pulse(s, BCM2712_HDMI_IRQ_CEC_RX);
    } else {
        bool tv = bcm2712_hdmi_cec_tv_present(s);
        bool acked = to == CEC_LA_BROADCAST || (tv && to == CEC_LA_TV);

        trace_bcm2712_hdmi_cec_tx(s->port, m->len, m->msg[0],
                                  m->len > 1 ? m->msg[1] : 0, acked);
        r[CEC_CNTRL_1 / 4] = (r[CEC_CNTRL_1 / 4] & ~CEC_TX_STATUS_GOOD) |
                             CEC_TX_EOM | (acked ? CEC_TX_STATUS_GOOD : 0);
        r[CEC_CNTRL_5 / 4] &= ~CEC_RX_CEC_INT;
        bcm2712_hdmi_pulse(s, BCM2712_HDMI_IRQ_CEC_TX);
        if (tv) {
            bcm2712_hdmi_cec_tv_receive(s, m->msg, m->len);
        }
    }
}

/*
 * The line is free: start the controller's message if it has one, else
 * the TV's next one when the controller can take it.
 */
static void bcm2712_hdmi_cec_start(BCM2712HDMIState *s, int64_t now)
{
    uint32_t *r = s->regs[BCM2712_HDMI_MR_CEC];
    int64_t delay = 0;

    if (s->cec_tx_pending) {
        s->cec_tx_pending = false;
        s->cec_line_from_tv = false;
        s->cec_line.len = extract32(r[CEC_CNTRL_1 / 4],
                                    CEC_MESSAGE_LENGTH_SHIFT, 4) + 1;
        for (int i = 0; i < 4; i++) {
            stl_le_p(&s->cec_line.msg[i * 4], r[CEC_TX_DATA_1 / 4 + i]);
        }
    } else if (s->cec_queue_len && !s->cec_rx_off) {
        s->cec_line = s->cec_queue[s->cec_queue_head];
        s->cec_queue_head = (s->cec_queue_head + 1) % BCM2712_HDMI_CEC_QUEUE;
        s->cec_queue_len--;
        s->cec_line_from_tv = true;
        delay = CEC_TV_DELAY_NS;
    } else {
        return;
    }
    s->cec_busy = true;
    timer_mod(s->cec_timer, now + delay + CEC_START_NS +
                            s->cec_line.len * CEC_BYTE_NS);
}

static void bcm2712_hdmi_cec_schedule(BCM2712HDMIState *s)
{
    if (!s->cec_busy) {
        bcm2712_hdmi_cec_start(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    }
}

static void bcm2712_hdmi_cec_timer(void *opaque)
{
    BCM2712HDMIState *s = opaque;

    s->cec_busy = false;
    bcm2712_hdmi_cec_done(s);
    bcm2712_hdmi_cec_schedule(s);
}

static void bcm2712_hdmi_cec_key_release(void *opaque)
{
    BCM2712HDMIState *s = opaque;
    uint8_t m = CEC_USER_CONTROL_RELEASED;

    bcm2712_hdmi_cec_tv_send(s, s->cec_key_dest, &m, 1);
}

#define CEC_CNTRL_1_STATUS          (CEC_TX_EOM | CEC_TX_STATUS_GOOD | \
                                     CEC_RX_EOM | CEC_RX_STATUS_GOOD | \
                                     CEC_REC_WRD_CNT_MASK)

static void bcm2712_hdmi_cec_write(BCM2712HDMIState *s, hwaddr addr,
                                   uint32_t v, uint32_t old)
{
    uint32_t *r = s->regs[BCM2712_HDMI_MR_CEC];

    switch (addr) {
    case CEC_CNTRL_1:
        r[addr / 4] = (v & ~CEC_CNTRL_1_STATUS) | (old & CEC_CNTRL_1_STATUS);
        if ((v & CEC_START_XMIT_BEGIN) && !(old & CEC_START_XMIT_BEGIN) &&
            bcm2712_hdmi_cec_enabled(s)) {
            r[addr / 4] &= ~(CEC_TX_EOM | CEC_TX_STATUS_GOOD);
            s->cec_tx_pending = true;
            bcm2712_hdmi_cec_schedule(s);
        }
        if ((v & CEC_CLEAR_RECEIVE_OFF) && s->cec_rx_off) {
            r[addr / 4] &= ~(CEC_RX_EOM | CEC_RX_STATUS_GOOD);
            s->cec_rx_off = false;
            bcm2712_hdmi_cec_schedule(s);
        }
        break;
    case CEC_CNTRL_5:
        if (v & (CEC_TX_SW_RESET | CEC_RX_SW_RESET)) {
            if (s->cec_busy && !s->cec_line_from_tv) {
                timer_del(s->cec_timer);
                s->cec_busy = false;
            }
            s->cec_tx_pending = false;
            s->cec_rx_off = false;
        } else if (old & (CEC_TX_SW_RESET | CEC_RX_SW_RESET)) {
            bcm2712_hdmi_cec_schedule(s);
        }
        break;
    }
}

/* remote control keys "cec-key" knows by name (CEC UI command codes) */
static const struct {
    const char *name;
    uint8_t code;
} cec_keys[] = {
    { "select", 0x00 }, { "up", 0x01 }, { "down", 0x02 }, { "left", 0x03 },
    { "right", 0x04 }, { "root-menu", 0x09 }, { "setup-menu", 0x0a },
    { "contents-menu", 0x0b }, { "back", 0x0d }, { "exit", 0x0d },
    { "0", 0x20 }, { "1", 0x21 }, { "2", 0x22 }, { "3", 0x23 },
    { "4", 0x24 }, { "5", 0x25 }, { "6", 0x26 }, { "7", 0x27 },
    { "8", 0x28 }, { "9", 0x29 }, { "enter", 0x2b }, { "channel-up", 0x30 },
    { "channel-down", 0x31 }, { "info", 0x35 }, { "epg", 0x53 },
    { "power", 0x40 }, { "volume-up", 0x41 }, { "volume-down", 0x42 },
    { "mute", 0x43 }, { "play", 0x44 }, { "stop", 0x45 }, { "pause", 0x46 },
    { "record", 0x47 }, { "rewind", 0x48 }, { "fast-forward", 0x49 },
    { "forward", 0x4b }, { "backward", 0x4c }, { "power-toggle", 0x6b },
    { "power-off", 0x6c }, { "power-on", 0x6d }, { "blue", 0x71 },
    { "red", 0x72 }, { "green", 0x73 }, { "yellow", 0x74 },
};

static void bcm2712_hdmi_set_cec_key(Object *obj, const char *value,
                                     Error **errp)
{
    BCM2712HDMIState *s = BCM2712_HDMI(obj);
    uint8_t m[2] = { CEC_USER_CONTROL_PRESSED };
    unsigned la = bcm2712_hdmi_cec_la(s);
    uint64_t code;
    int i;

    for (i = 0; i < ARRAY_SIZE(cec_keys); i++) {
        if (!strcmp(value, cec_keys[i].name)) {
            break;
        }
    }
    if (i < ARRAY_SIZE(cec_keys)) {
        m[1] = cec_keys[i].code;
    } else if (!qemu_strtou64(value, NULL, 0, &code) && code < 0x80) {
        m[1] = code;
    } else {
        error_setg(errp, "unknown key '%s': a UI command code (0x00-0x7f) "
                   "or select, up, down, left, right, back, exit, enter, "
                   "0-9, play, pause, stop, red, green, ...", value);
        return;
    }
    if (!bcm2712_hdmi_cec_tv_present(s)) {
        error_setg(errp, "no TV on the CEC bus of this port");
        return;
    }
    if (la == CEC_LA_BROADCAST) {
        error_setg(errp, "the Raspberry Pi has no CEC logical address");
        return;
    }
    s->cec_key_dest = la;
    bcm2712_hdmi_cec_tv_send(s, la, m, 2);
    timer_mod(s->cec_key_timer,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + CEC_KEY_HOLD_NS);
}

static void bcm2712_hdmi_set_cec_send(Object *obj, const char *value,
                                      Error **errp)
{
    BCM2712HDMIState *s = BCM2712_HDMI(obj);
    uint8_t m[16];
    unsigned len = 0;

    for (const char *p = value; *p; ) {
        unsigned hi, lo;

        if (*p == ':' || *p == ' ') {
            p++;
            continue;
        }
        if (len == sizeof(m) || !qemu_isxdigit(p[0]) ||
            !qemu_isxdigit(p[1])) {
            error_setg(errp, "a CEC message is 1 to 16 hex bytes, header "
                       "first (e.g. 0f:36 for <Standby> to all)");
            return;
        }
        hi = g_ascii_xdigit_value(p[0]);
        lo = g_ascii_xdigit_value(p[1]);
        m[len++] = hi << 4 | lo;
        p += 2;
    }
    if (!len || (m[0] >> 4) != CEC_LA_TV) {
        error_setg(errp, "a CEC message from the TV: 1 to 16 hex bytes, "
                   "the header 0x0N (N: destination)");
        return;
    }
    if (!bcm2712_hdmi_cec_tv_present(s)) {
        error_setg(errp, "no TV on the CEC bus of this port");
        return;
    }
    bcm2712_hdmi_cec_tv_send(s, m[0] & 0xf, &m[1], len - 1);
}

static char *bcm2712_hdmi_get_cec_tv_power(Object *obj, Error **errp)
{
    BCM2712HDMIState *s = BCM2712_HDMI(obj);

    return g_strdup(!bcm2712_hdmi_cec_tv_present(s) ? "absent" :
                    s->cec_tv_on ? "on" : "standby");
}

static char *bcm2712_hdmi_get_cec_active_source(Object *obj, Error **errp)
{
    BCM2712HDMIState *s = BCM2712_HDMI(obj);
    uint16_t pa = s->cec_active_source;

    return g_strdup_printf("%x.%x.%x.%x", pa >> 12, (pa >> 8) & 0xf,
                           (pa >> 4) & 0xf, pa & 0xf);
}

static void bcm2712_hdmi_cec_reset(BCM2712HDMIState *s)
{
    timer_del(s->cec_timer);
    timer_del(s->cec_key_timer);
    s->cec_busy = false;
    s->cec_tx_pending = false;
    s->cec_rx_off = false;
    s->cec_queue_head = 0;
    s->cec_queue_len = 0;
    s->cec_tv_on = true;
    s->cec_active_source = 0xffff;
    /* Out of reset the controller sits off the bus with no address */
    s->regs[BCM2712_HDMI_MR_CEC][CEC_CNTRL_1 / 4] =
        CEC_LA_BROADCAST << CEC_ADDR_SHIFT;
    s->regs[BCM2712_HDMI_MR_CEC][CEC_CNTRL_5 / 4] =
        CEC_TX_SW_RESET | CEC_RX_SW_RESET;
}

static uint64_t bcm2712_hdmi_read(void *opaque, hwaddr addr, unsigned size,
                                  int mr)
{
    BCM2712HDMIState *s = opaque;
    uint32_t *r = s->regs[mr];
    uint32_t v = r[addr / 4];

    if (mr == BCM2712_HDMI_MR_CORE) {
        switch (addr) {
        case CORE_HOTPLUG:
            v = s->connected ? HOTPLUG_CONNECTED : 0;
            break;
        case CORE_RAM_PACKET_STATUS:
            v = (r[CORE_RAM_PACKET_CONFIG / 4] & RAM_PACKET_ENABLE) ?
                (r[CORE_RAM_PACKET_CONFIG / 4] & 0xffff) : 0;
            break;
        case CORE_FIFO_CTL:
            v |= FIFO_CTL_RECENTER_DONE;
            break;
        case CORE_SCHEDULER_CONTROL:
            v = (v & ~SCHED_HDMI_ACTIVE) |
                ((v & SCHED_MODE_HDMI) ? SCHED_HDMI_ACTIVE : 0);
            break;
        }
    }
    return v;
}

static void bcm2712_hdmi_write(void *opaque, hwaddr addr, uint64_t value,
                               unsigned size, int mr)
{
    BCM2712HDMIState *s = opaque;
    uint32_t *r = s->regs[mr];
    uint32_t old = r[addr / 4];

    if (mr == BCM2712_HDMI_MR_CORE &&
        (addr == CORE_HOTPLUG || addr == CORE_RAM_PACKET_STATUS)) {
        return;
    }
    r[addr / 4] = value;

    if (mr == BCM2712_HDMI_MR_CEC) {
        bcm2712_hdmi_cec_write(s, addr, value, old);
    }
}

#define HDMI_MR_OPS(n, i)                                                   \
static uint64_t bcm2712_hdmi_read_##n(void *o, hwaddr a, unsigned sz)       \
{                                                                           \
    return bcm2712_hdmi_read(o, a, sz, i);                                  \
}                                                                           \
static void bcm2712_hdmi_write_##n(void *o, hwaddr a, uint64_t v,           \
                                   unsigned sz)                             \
{                                                                           \
    bcm2712_hdmi_write(o, a, v, sz, i);                                     \
}

HDMI_MR_OPS(core, BCM2712_HDMI_MR_CORE)
HDMI_MR_OPS(dvp, BCM2712_HDMI_MR_DVP)
HDMI_MR_OPS(phy, BCM2712_HDMI_MR_PHY)
HDMI_MR_OPS(rm, BCM2712_HDMI_MR_RM)
HDMI_MR_OPS(packet, BCM2712_HDMI_MR_PACKET)
HDMI_MR_OPS(metadata, BCM2712_HDMI_MR_METADATA)
HDMI_MR_OPS(csc, BCM2712_HDMI_MR_CSC)
HDMI_MR_OPS(cec, BCM2712_HDMI_MR_CEC)

#define HDMI_OPS(n) {                                                       \
    .read = bcm2712_hdmi_read_##n,                                          \
    .write = bcm2712_hdmi_write_##n,                                        \
    .endianness = DEVICE_LITTLE_ENDIAN,                                     \
    .valid.min_access_size = 4,                                             \
    .valid.max_access_size = 4,                                             \
}

static const MemoryRegionOps bcm2712_hdmi_ops[BCM2712_HDMI_NUM_MR] = {
    HDMI_OPS(core), HDMI_OPS(dvp), HDMI_OPS(phy), HDMI_OPS(rm),
    HDMI_OPS(packet), HDMI_OPS(metadata), HDMI_OPS(csc), HDMI_OPS(cec),
};

static void bcm2712_hdmi_set_connected(Object *obj, bool value, Error **errp)
{
    BCM2712HDMIState *s = BCM2712_HDMI(obj);
    bool changed = s->connected != value;

    s->connected = value;
    if (changed && DEVICE(obj)->realized) {
        bcm2712_hdmi_pulse(s, value ? BCM2712_HDMI_IRQ_HPD_CONNECTED :
                                      BCM2712_HDMI_IRQ_HPD_REMOVED);
    }
}

static bool bcm2712_hdmi_get_connected(Object *obj, Error **errp)
{
    return BCM2712_HDMI(obj)->connected;
}

static void bcm2712_hdmi_reset(DeviceState *dev)
{
    BCM2712HDMIState *s = BCM2712_HDMI(dev);

    for (int i = 0; i < BCM2712_HDMI_NUM_MR; i++) {
        memset(s->regs[i], 0, bcm2712_hdmi_mr_size[i]);
    }
    bcm2712_hdmi_cec_reset(s);
    s->mai_ctl = MAI_CTL_EMPTY;
    s->mai_thr = 0;
    s->mai_fmt = 0;
    s->mai_smp = 0;
    s->vid_ctl = 0;
    fifo32_reset(&s->mai_fifo);
    qemu_set_irq(s->dreq, 0);
    timer_del(s->drain_timer);
    if (s->voice && s->voice_on) {
        audio_be_set_active_out(s->audio_be, s->voice, false);
    }
    s->voice_on = false;
}

static void bcm2712_hdmi_init(Object *obj)
{
    BCM2712HDMIState *s = BCM2712_HDMI(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    for (int i = 0; i < BCM2712_HDMI_NUM_MR; i++) {
        g_autofree char *name = g_strdup_printf("bcm2712-hdmi-%s",
                                                bcm2712_hdmi_mr_name[i]);

        s->regs[i] = g_malloc0(bcm2712_hdmi_mr_size[i]);
        memory_region_init_io(&s->mr[i], obj, &bcm2712_hdmi_ops[i], s, name,
                              bcm2712_hdmi_mr_size[i]);
        sysbus_init_mmio(sbd, &s->mr[i]);
    }
    qdev_init_gpio_out_named(DEVICE(obj), s->irq, "irq",
                             BCM2712_HDMI_NUM_IRQ);
    qdev_init_gpio_out_named(DEVICE(obj), &s->dreq, "dreq", 1);
    fifo32_create(&s->mai_fifo, BCM2712_HDMI_MAI_FIFO);
    s->connected = true;
    object_property_add_bool(obj, "connected", bcm2712_hdmi_get_connected,
                             bcm2712_hdmi_set_connected);
    object_property_set_description(obj, "connected",
        "A monitor is plugged in (hot-plug at run time with qom-set)");
    object_property_add_str(obj, "cec-key", NULL, bcm2712_hdmi_set_cec_key);
    object_property_set_description(obj, "cec-key",
        "Press a key on the TV's remote control: the TV sends <User Control "
        "Pressed> (then <Released>) over CEC; a UI command code or a name "
        "(select, up, down, left, right, back, enter, 0-9, play, pause...)");
    object_property_add_str(obj, "cec-send", NULL,
                            bcm2712_hdmi_set_cec_send);
    object_property_set_description(obj, "cec-send",
        "Make the TV send a CEC message: hex bytes, header first (0N: to "
        "logical address N), e.g. 0f:36 for <Standby> to all");
    object_property_add_str(obj, "cec-tv-power",
                            bcm2712_hdmi_get_cec_tv_power, NULL);
    object_property_set_description(obj, "cec-tv-power",
        "The TV's power state as CEC set it: on, standby or absent");
    object_property_add_str(obj, "cec-active-source",
                            bcm2712_hdmi_get_cec_active_source, NULL);
    object_property_set_description(obj, "cec-active-source",
        "The physical address of the active source the TV shows "
        "(f.f.f.f: none)");
}

static void bcm2712_hdmi_finalize(Object *obj)
{
    BCM2712HDMIState *s = BCM2712_HDMI(obj);

    for (int i = 0; i < BCM2712_HDMI_NUM_MR; i++) {
        g_free(s->regs[i]);
    }
    fifo32_destroy(&s->mai_fifo);
}

static void bcm2712_hdmi_realize(DeviceState *dev, Error **errp)
{
    BCM2712HDMIState *s = BCM2712_HDMI(dev);

    bcm2712_hdmi_build_edid(s);
    s->drain_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, bcm2712_hdmi_drain, s);
    s->cec_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, bcm2712_hdmi_cec_timer, s);
    s->cec_key_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                    bcm2712_hdmi_cec_key_release, s);
}

static int bcm2712_hdmi_post_load(void *opaque, int version_id)
{
    BCM2712HDMIState *s = opaque;

    bcm2712_hdmi_build_edid(s);
    bcm2712_hdmi_audio_update(s);
    return 0;
}

static const VMStateDescription vmstate_bcm2712_hdmi_cec_msg = {
    .name = "bcm2712-hdmi-cec-msg",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(msg, BCM2712HDMICECMsg, 16),
        VMSTATE_UINT8(len, BCM2712HDMICECMsg),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_bcm2712_hdmi_cec = {
    .name = "bcm2712-hdmi/cec",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT(cec_line, BCM2712HDMIState, 1,
                       vmstate_bcm2712_hdmi_cec_msg, BCM2712HDMICECMsg),
        VMSTATE_STRUCT_ARRAY(cec_queue, BCM2712HDMIState,
                             BCM2712_HDMI_CEC_QUEUE, 1,
                             vmstate_bcm2712_hdmi_cec_msg, BCM2712HDMICECMsg),
        VMSTATE_UINT8(cec_queue_head, BCM2712HDMIState),
        VMSTATE_UINT8(cec_queue_len, BCM2712HDMIState),
        VMSTATE_BOOL(cec_busy, BCM2712HDMIState),
        VMSTATE_BOOL(cec_line_from_tv, BCM2712HDMIState),
        VMSTATE_BOOL(cec_tx_pending, BCM2712HDMIState),
        VMSTATE_BOOL(cec_rx_off, BCM2712HDMIState),
        VMSTATE_BOOL(cec_tv_on, BCM2712HDMIState),
        VMSTATE_UINT16(cec_active_source, BCM2712HDMIState),
        VMSTATE_UINT8(cec_key_dest, BCM2712HDMIState),
        VMSTATE_TIMER_PTR(cec_timer, BCM2712HDMIState),
        VMSTATE_TIMER_PTR(cec_key_timer, BCM2712HDMIState),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_bcm2712_hdmi = {
    .name = TYPE_BCM2712_HDMI,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = bcm2712_hdmi_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(connected, BCM2712HDMIState),
        VMSTATE_UINT32(mai_ctl, BCM2712HDMIState),
        VMSTATE_UINT32(mai_thr, BCM2712HDMIState),
        VMSTATE_UINT32(mai_fmt, BCM2712HDMIState),
        VMSTATE_UINT32(mai_smp, BCM2712HDMIState),
        VMSTATE_UINT32(vid_ctl, BCM2712HDMIState),
        VMSTATE_FIFO32(mai_fifo, BCM2712HDMIState),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &vmstate_bcm2712_hdmi_cec,
        NULL
    }
};

static const Property bcm2712_hdmi_props[] = {
    DEFINE_PROP_UINT32("port", BCM2712HDMIState, port, 0),
    DEFINE_PROP_UINT32("xres", BCM2712HDMIState, xres, 1920),
    DEFINE_PROP_UINT32("yres", BCM2712HDMIState, yres, 1080),
    DEFINE_PROP_BOOL("cec-tv", BCM2712HDMIState, cec_tv, true),
    DEFINE_AUDIO_PROPERTIES(BCM2712HDMIState, audio_be),
};

static void bcm2712_hdmi_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = bcm2712_hdmi_realize;
    device_class_set_legacy_reset(dc, bcm2712_hdmi_reset);
    device_class_set_props(dc, bcm2712_hdmi_props);
    dc->vmsd = &vmstate_bcm2712_hdmi;
    dc->desc = "BCM2712 HDMI transmitter";
}

/* ---------------------------------------------------------------------- */
/* MAI (audio) FIFO */

/*
 * The MAI takes IEC 60958 subframes (ALSA's IEC958_SUBFRAME_LE): the
 * 24-bit sample sits in bits 27:4.  The FIFO drains at the sample rate
 * into the audio backend, or into nothing when there is none; as it
 * empties it raises DREQ and the DMA refills it on the spot.
 */
#define MAI_CTL_CHNUM(v)            extract32(v, 4, 4)
#define MAI_FMT_SAMPLE_RATE(v)      extract32(v, 8, 8)
#define MAI_DRAIN_PERIOD_NS         (10 * SCALE_MS)
#define MAI_MAX_FRAMES              4096

static const uint32_t mai_rates[16] = {
    0, 8000, 11025, 12000, 16000, 22050, 24000, 32000, 44100, 48000,
    64000, 88200, 96000, 128000, 176400, 192000,
};

static void bcm2712_hdmi_mai_update(BCM2712HDMIState *s)
{
    s->mai_ctl &= ~MAI_CTL_STATUS;
    if (fifo32_is_empty(&s->mai_fifo)) {
        s->mai_ctl |= MAI_CTL_EMPTY;
    }
    if (fifo32_is_full(&s->mai_fifo)) {
        s->mai_ctl |= MAI_CTL_FULL;
    }
    qemu_set_irq(s->dreq, (s->mai_ctl & MAI_CTL_ENABLE) &&
                          !fifo32_is_full(&s->mai_fifo));
}

static uint32_t bcm2712_hdmi_mai_channels(BCM2712HDMIState *s)
{
    return MAI_CTL_CHNUM(s->mai_ctl) ?: 2;
}

/*
 * Take up to @frames frames out of the FIFO (refilled by the DMA as it
 * goes) into @pcm as signed 16-bit; returns the frames taken.
 */
static uint32_t bcm2712_hdmi_mai_pull(BCM2712HDMIState *s, int16_t *pcm,
                                      uint32_t frames)
{
    uint32_t ch = bcm2712_hdmi_mai_channels(s);
    uint32_t done = 0;

    while (done < frames) {
        if (fifo32_num_used(&s->mai_fifo) < ch) {
            /* Let the DMA top the FIFO up, then see whether it did */
            bcm2712_hdmi_mai_update(s);
            if (fifo32_num_used(&s->mai_fifo) < ch) {
                break;
            }
        }
        for (uint32_t c = 0; c < ch; c++) {
            uint32_t sub = fifo32_pop(&s->mai_fifo);

            if (pcm) {
                pcm[done * ch + c] = (int16_t)(sub >> 12);
            }
        }
        done++;
    }
    bcm2712_hdmi_mai_update(s);
    return done;
}

static void bcm2712_hdmi_audio_out(void *opaque, int avail)
{
    BCM2712HDMIState *s = opaque;
    uint32_t ch = bcm2712_hdmi_mai_channels(s);
    uint32_t frames = MIN(avail / (2 * ch), MAI_MAX_FRAMES);
    g_autofree int16_t *pcm = g_new(int16_t, frames * ch);
    uint32_t got;

    if (!s->voice_on || !frames) {
        return;
    }
    got = bcm2712_hdmi_mai_pull(s, pcm, frames);
    if (got) {
        audio_be_write(s->audio_be, s->voice, pcm, got * ch * 2);
    }
}

static void bcm2712_hdmi_drain(void *opaque)
{
    BCM2712HDMIState *s = opaque;
    uint32_t rate = mai_rates[MAI_FMT_SAMPLE_RATE(s->mai_fmt)];
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint64_t frames;

    if (!(s->mai_ctl & MAI_CTL_ENABLE) || !rate || s->voice) {
        return;
    }
    frames = (uint64_t)(now - s->drain_last) * rate / NANOSECONDS_PER_SECOND;
    if (frames) {
        bcm2712_hdmi_mai_pull(s, NULL, MIN(frames, MAI_MAX_FRAMES));
        s->drain_last += frames * NANOSECONDS_PER_SECOND / rate;
    }
    if (now - s->drain_last > 10 * MAI_DRAIN_PERIOD_NS) {
        s->drain_last = now;
    }
    timer_mod(s->drain_timer, now + MAI_DRAIN_PERIOD_NS);
}

/* Follow MAI_CTL/MAI_FMT: open, start and stop the audio voice */
static void bcm2712_hdmi_audio_update(BCM2712HDMIState *s)
{
    uint32_t rate = mai_rates[MAI_FMT_SAMPLE_RATE(s->mai_fmt)];
    uint32_t ch = bcm2712_hdmi_mai_channels(s);
    bool on = (s->mai_ctl & MAI_CTL_ENABLE) && rate;

    /*
     * Only an explicitly given audiodev is used: a default host backend
     * could block the main loop (CoreAudio does when it cannot start) or
     * play out of the host's speakers unasked.
     */
    if (on && s->audio_be && (!s->voice || s->voice_rate != rate ||
                              s->voice_channels != ch)) {
        struct audsettings as = {
            .freq = rate,
            .nchannels = ch,
            .fmt = AUDIO_FORMAT_S16,
            .big_endian = HOST_BIG_ENDIAN,
        };
        g_autofree char *name = g_strdup_printf("vc4-hdmi-%u", s->port);

        s->voice = audio_be_open_out(s->audio_be, s->voice, name, s,
                                     bcm2712_hdmi_audio_out, &as);
        s->voice_rate = rate;
        s->voice_channels = ch;
        s->voice_on = false;
    }
    if (s->voice && on != s->voice_on) {
        s->voice_on = on;
        audio_be_set_active_out(s->audio_be, s->voice, on);
    }
    if (on && !s->voice && !timer_pending(s->drain_timer)) {
        s->drain_last = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        timer_mod(s->drain_timer, s->drain_last + MAI_DRAIN_PERIOD_NS);
    }
}

static void bcm2712_hdmi_mai_write(BCM2712HDMIState *s, hwaddr reg,
                                   uint32_t value)
{
    switch (reg) {
    case HD_MAI_CTL:
        if (value & (MAI_CTL_RESET | MAI_CTL_FLUSH)) {
            fifo32_reset(&s->mai_fifo);
        }
        s->mai_ctl = (s->mai_ctl & MAI_CTL_W1C & ~value) |
                     (value & ~(MAI_CTL_W1C | MAI_CTL_STATUS |
                                MAI_CTL_RESET | MAI_CTL_FLUSH));
        bcm2712_hdmi_audio_update(s);
        break;
    case HD_MAI_THR:
        s->mai_thr = value;
        break;
    case HD_MAI_FMT:
        s->mai_fmt = value;
        bcm2712_hdmi_audio_update(s);
        break;
    case HD_MAI_DATA:
        if (fifo32_is_full(&s->mai_fifo)) {
            s->mai_ctl |= MAI_CTL_ERRORF;
        } else {
            fifo32_push(&s->mai_fifo, value);
        }
        break;
    case HD_MAI_SMP:
        s->mai_smp = value;
        break;
    }
    bcm2712_hdmi_mai_update(s);
}

static uint32_t bcm2712_hdmi_mai_read(BCM2712HDMIState *s, hwaddr reg)
{
    switch (reg) {
    case HD_MAI_CTL:
        return s->mai_ctl;
    case HD_MAI_THR:
        return s->mai_thr;
    case HD_MAI_FMT:
        return s->mai_fmt;
    case HD_MAI_SMP:
        return s->mai_smp;
    }
    return 0;
}

/* ---------------------------------------------------------------------- */
/* The shared "hd" block and the DVP clock/reset controller */

static uint64_t bcm2712_hdmi_hd_read(void *opaque, hwaddr addr,
                                     unsigned size)
{
    BCM2712HDMIHDState *s = opaque;

    for (int p = 0; p < 2; p++) {
        if (addr >= HD_MAI_BASE(p) && addr <= HD_MAI_BASE(p) + HD_MAI_SMP) {
            return bcm2712_hdmi_mai_read(s->hdmi[p], addr - HD_MAI_BASE(p));
        }
        if (addr == HD_VID_CTL(p)) {
            return s->hdmi[p]->vid_ctl;
        }
        if (addr == HD_FRAME_COUNT(p)) {
            return 0;
        }
    }
    if (addr == HD_DVP_CTL) {
        return s->dvp_ctl;
    }
    qemu_log_mask(LOG_UNIMP, "%s: unknown register 0x%" HWADDR_PRIx "\n",
                  __func__, addr);
    return 0;
}

static void bcm2712_hdmi_hd_write(void *opaque, hwaddr addr, uint64_t value,
                                  unsigned size)
{
    BCM2712HDMIHDState *s = opaque;

    for (int p = 0; p < 2; p++) {
        if (addr >= HD_MAI_BASE(p) && addr <= HD_MAI_BASE(p) + HD_MAI_SMP) {
            bcm2712_hdmi_mai_write(s->hdmi[p], addr - HD_MAI_BASE(p), value);
            return;
        }
        if (addr == HD_VID_CTL(p)) {
            s->hdmi[p]->vid_ctl = value;
            return;
        }
    }
    if (addr == HD_DVP_CTL) {
        s->dvp_ctl = value;
        return;
    }
    qemu_log_mask(LOG_UNIMP, "%s: unknown register 0x%" HWADDR_PRIx "\n",
                  __func__, addr);
}

static const MemoryRegionOps bcm2712_hdmi_hd_ops = {
    .read = bcm2712_hdmi_hd_read,
    .write = bcm2712_hdmi_hd_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static uint64_t bcm2712_hdmi_dvp_read(void *opaque, hwaddr addr,
                                      unsigned size)
{
    return BCM2712_HDMI_HD(opaque)->dvp_regs[addr / 4];
}

static void bcm2712_hdmi_dvp_write(void *opaque, hwaddr addr, uint64_t value,
                                   unsigned size)
{
    BCM2712_HDMI_HD(opaque)->dvp_regs[addr / 4] = value;
}

static const MemoryRegionOps bcm2712_hdmi_dvp_ops = {
    .read = bcm2712_hdmi_dvp_read,
    .write = bcm2712_hdmi_dvp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void bcm2712_hdmi_hd_init(Object *obj)
{
    BCM2712HDMIHDState *s = BCM2712_HDMI_HD(obj);

    memory_region_init_io(&s->hd, obj, &bcm2712_hdmi_hd_ops, s,
                          "bcm2712-hdmi-hd", HD_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->hd);
    memory_region_init_io(&s->dvp, obj, &bcm2712_hdmi_dvp_ops, s,
                          "bcm2712-dvp", sizeof(s->dvp_regs));
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->dvp);
    object_property_add_link(obj, "hdmi0", TYPE_BCM2712_HDMI,
                             (Object **)&s->hdmi[0],
                             qdev_prop_allow_set_link_before_realize, 0);
    object_property_add_link(obj, "hdmi1", TYPE_BCM2712_HDMI,
                             (Object **)&s->hdmi[1],
                             qdev_prop_allow_set_link_before_realize, 0);
}

static void bcm2712_hdmi_hd_realize(DeviceState *dev, Error **errp)
{
    BCM2712HDMIHDState *s = BCM2712_HDMI_HD(dev);

    if (!s->hdmi[0] || !s->hdmi[1]) {
        error_setg(errp, "bcm2712-hdmi-hd: links hdmi0 and hdmi1 are needed");
    }
}

static void bcm2712_hdmi_hd_reset(DeviceState *dev)
{
    BCM2712HDMIHDState *s = BCM2712_HDMI_HD(dev);

    s->dvp_ctl = 0;
    memset(s->dvp_regs, 0, sizeof(s->dvp_regs));
}

static const VMStateDescription vmstate_bcm2712_hdmi_hd = {
    .name = TYPE_BCM2712_HDMI_HD,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(dvp_ctl, BCM2712HDMIHDState),
        VMSTATE_UINT32_ARRAY(dvp_regs, BCM2712HDMIHDState, 4),
        VMSTATE_END_OF_LIST()
    }
};

static void bcm2712_hdmi_hd_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = bcm2712_hdmi_hd_realize;
    device_class_set_legacy_reset(dc, bcm2712_hdmi_hd_reset);
    dc->vmsd = &vmstate_bcm2712_hdmi_hd;
    dc->desc = "BCM2712 HDMI shared HD block and DVP";
}

static const TypeInfo bcm2712_hdmi_types[] = {
    {
        .name = TYPE_BCM2712_HDMI,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(BCM2712HDMIState),
        .instance_init = bcm2712_hdmi_init,
        .instance_finalize = bcm2712_hdmi_finalize,
        .class_init = bcm2712_hdmi_class_init,
    }, {
        .name = TYPE_BCM2712_HDMI_HD,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(BCM2712HDMIHDState),
        .instance_init = bcm2712_hdmi_hd_init,
        .class_init = bcm2712_hdmi_hd_class_init,
    },
    {
        .name = TYPE_BCM2712_HDMI_DDC,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(BCM2712HDMIDDCState),
        .class_init = bcm2712_hdmi_ddc_class_init,
    },
};

DEFINE_TYPES(bcm2712_hdmi_types)
