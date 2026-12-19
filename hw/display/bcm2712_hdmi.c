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
 *  - CEC transmissions completing at once, unacknowledged (no CEC device
 *    on the bus), with the cec-tx interrupt;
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
#include "qemu/log.h"
#include "qapi/error.h"
#include "hw/display/bcm2712_hdmi.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/i2c/i2c.h"
#include "hw/core/qdev-properties-system.h"
#include "migration/vmstate.h"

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

/* "cec" */
#define CEC_CNTRL_1                 0x010
#define  CEC_TX_STATUS_GOOD         BIT(30)
#define  CEC_START_XMIT_BEGIN       BIT(20)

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

    if (mr == BCM2712_HDMI_MR_CEC && addr == CEC_CNTRL_1 &&
        (value & CEC_START_XMIT_BEGIN) && !(old & CEC_START_XMIT_BEGIN)) {
        /* Nobody acknowledges on the CEC line */
        r[addr / 4] &= ~CEC_TX_STATUS_GOOD;
        bcm2712_hdmi_pulse(s, BCM2712_HDMI_IRQ_CEC_TX);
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
}

static int bcm2712_hdmi_post_load(void *opaque, int version_id)
{
    BCM2712HDMIState *s = opaque;

    bcm2712_hdmi_build_edid(s);
    bcm2712_hdmi_audio_update(s);
    return 0;
}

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
    }
};

static const Property bcm2712_hdmi_props[] = {
    DEFINE_PROP_UINT32("port", BCM2712HDMIState, port, 0),
    DEFINE_PROP_UINT32("xres", BCM2712HDMIState, xres, 1920),
    DEFINE_PROP_UINT32("yres", BCM2712HDMIState, yres, 1080),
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
