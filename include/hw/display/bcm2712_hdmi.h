/*
 * BCM2712 (Raspberry Pi 5) HDMI transmitters
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_DISPLAY_BCM2712_HDMI_H
#define HW_DISPLAY_BCM2712_HDMI_H

#include "hw/core/sysbus.h"
#include "hw/i2c/i2c.h"
#include "qemu/fifo32.h"
#include "qemu/audio.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_BCM2712_HDMI "bcm2712-hdmi"
OBJECT_DECLARE_SIMPLE_TYPE(BCM2712HDMIState, BCM2712_HDMI)

#define TYPE_BCM2712_HDMI_HD "bcm2712-hdmi-hd"
OBJECT_DECLARE_SIMPLE_TYPE(BCM2712HDMIHDState, BCM2712_HDMI_HD)

/* MMIO regions of one transmitter, in the order of the DT's reg-names */
enum {
    BCM2712_HDMI_MR_CORE,       /* "hdmi" */
    BCM2712_HDMI_MR_DVP,        /* "dvp" */
    BCM2712_HDMI_MR_PHY,        /* "phy" */
    BCM2712_HDMI_MR_RM,         /* "rm" */
    BCM2712_HDMI_MR_PACKET,     /* "packet" */
    BCM2712_HDMI_MR_METADATA,   /* "metadata" */
    BCM2712_HDMI_MR_CSC,        /* "csc" */
    BCM2712_HDMI_MR_CEC,        /* "cec" */
    BCM2712_HDMI_NUM_MR,
};

/* Interrupt outputs, in the order of the DT's interrupt-names */
enum {
    BCM2712_HDMI_IRQ_CEC_TX,
    BCM2712_HDMI_IRQ_CEC_RX,
    BCM2712_HDMI_IRQ_CEC_LOW,
    BCM2712_HDMI_IRQ_HPD_CONNECTED,
    BCM2712_HDMI_IRQ_HPD_REMOVED,
    BCM2712_HDMI_NUM_IRQ,
};

#define BCM2712_HDMI_EDID_SIZE  256
#define BCM2712_HDMI_CEC_QUEUE  8

typedef struct BCM2712HDMICECMsg {
    uint8_t msg[16];
    uint8_t len;
} BCM2712HDMICECMsg;
#define BCM2712_HDMI_MAI_FIFO   64      /* words */

struct BCM2712HDMIState {
    /*< private >*/
    SysBusDevice parent_obj;

    /*< public >*/
    MemoryRegion mr[BCM2712_HDMI_NUM_MR];
    uint32_t *regs[BCM2712_HDMI_NUM_MR];
    qemu_irq irq[BCM2712_HDMI_NUM_IRQ];
    qemu_irq dreq;              /* MAI FIFO wants data (to the DMA) */

    uint8_t edid[BCM2712_HDMI_EDID_SIZE];

    /* MAI (audio) side, programmed through the shared "hd" block */
    uint32_t mai_ctl;
    uint32_t mai_thr;
    uint32_t mai_fmt;
    uint32_t mai_smp;
    uint32_t vid_ctl;
    Fifo32 mai_fifo;
    AudioBackend *audio_be;
    SWVoiceOut *voice;
    uint32_t voice_rate;
    uint32_t voice_channels;
    bool voice_on;
    QEMUTimer *drain_timer;     /* paces the MAI without an audio backend */
    int64_t drain_last;

    /* CEC: the line, and the virtual TV's messages waiting for it */
    QEMUTimer *cec_timer;       /* the message on the line is through */
    QEMUTimer *cec_key_timer;   /* the TV's remote key is let go */
    BCM2712HDMICECMsg cec_line;
    BCM2712HDMICECMsg cec_queue[BCM2712_HDMI_CEC_QUEUE];
    uint8_t cec_queue_head;
    uint8_t cec_queue_len;
    bool cec_busy;
    bool cec_line_from_tv;
    bool cec_tx_pending;        /* START_XMIT_BEGIN while the line was busy */
    bool cec_rx_off;            /* received, until CLEAR_RECEIVE_OFF */
    bool cec_tv_on;
    uint16_t cec_active_source;
    uint8_t cec_key_dest;

    /* properties */
    uint32_t port;
    bool connected;
    uint32_t xres;
    uint32_t yres;
    bool cec_tv;
};

struct BCM2712HDMIHDState {
    /*< private >*/
    SysBusDevice parent_obj;

    /*< public >*/
    MemoryRegion hd;            /* 0x7c720000, shared by both ports */
    MemoryRegion dvp;           /* 0x7c700000: DVP clock gates and resets */
    uint32_t dvp_ctl;
    uint32_t dvp_regs[4];
    BCM2712HDMIState *hdmi[2];
};

/* Attach the EDID responder (I2C 0x50, segment pointer 0x30) */
void bcm2712_hdmi_attach_ddc(BCM2712HDMIState *s, I2CBus *bus);

/* The TMDS character rate the PHY was set up for, 0 if not */
uint64_t bcm2712_hdmi_pixel_rate(BCM2712HDMIState *s);

/* Whether a monitor is attached and the transmitter sends video */
bool bcm2712_hdmi_connected(BCM2712HDMIState *s);
bool bcm2712_hdmi_video_enabled(BCM2712HDMIState *s);

#endif /* HW_DISPLAY_BCM2712_HDMI_H */
