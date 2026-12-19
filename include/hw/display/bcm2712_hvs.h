/*
 * BCM2712 (Raspberry Pi 5) display pipeline: HVS, pixel valves, MOP/MOPLET
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_DISPLAY_BCM2712_HVS_H
#define HW_DISPLAY_BCM2712_HVS_H

#include "hw/core/sysbus.h"
#include "hw/display/bcm2712_hdmi.h"
#include "hw/display/bcm2835_fb.h"
#include "qemu/timer.h"
#include "ui/console.h"
#include "qom/object.h"

#define TYPE_BCM2712_HVS "bcm2712-hvs"
OBJECT_DECLARE_SIMPLE_TYPE(BCM2712HVSState, BCM2712_HVS)

#define BCM2712_HVS_SIZE        0x1a000
#define BCM2712_HVS_CHANNELS    3
#define BCM2712_HVS_OUTPUTS     2       /* pixel valves / HDMI ports */
#define BCM2712_HVS_PV_SIZE     0x100
#define BCM2712_HVS_TXP_SIZE    0x100
#define BCM2712_HVS_NUM_TXP     2       /* MOP, MOPLET */

/* sysbus MMIO regions */
enum {
    BCM2712_HVS_MMIO_HVS,
    BCM2712_HVS_MMIO_PV0,
    BCM2712_HVS_MMIO_PV1,
    BCM2712_HVS_MMIO_MOP,
    BCM2712_HVS_MMIO_MOPLET,
};

/* sysbus IRQs */
enum {
    BCM2712_HVS_IRQ_PV0,
    BCM2712_HVS_IRQ_PV1,
    BCM2712_HVS_IRQ_EOF0,
    BCM2712_HVS_IRQ_EOF1,
    BCM2712_HVS_IRQ_EOF2,
    BCM2712_HVS_IRQ_MOP,
    BCM2712_HVS_IRQ_MOPLET,
    BCM2712_HVS_NUM_IRQ,
};

typedef struct BCM2712HVSChannel {
    uint8_t frcnt;
    uint16_t lact;              /* display list the channel scans */
    int64_t frame_start;        /* ns, QEMU_CLOCK_VIRTUAL */
    int64_t line_ns;
    uint32_t vtotal;
} BCM2712HVSChannel;

typedef struct BCM2712HVSOutput {
    struct BCM2712HVSState *hvs;
    int index;
    QemuConsole *con;
    bool own_console;           /* created here (else the fb's, borrowed) */
    bool active;                /* showed the HVS output last update */
    uint32_t regs[BCM2712_HVS_PV_SIZE / 4];     /* pixel valve */
    QEMUTimer *timer;
    int64_t period_ns;
    int64_t next_ns;            /* next start of vblank */
} BCM2712HVSOutput;

struct BCM2712HVSState {
    /*< private >*/
    SysBusDevice parent_obj;

    /*< public >*/
    MemoryRegion hvs_mr;
    MemoryRegion pv_mr[BCM2712_HVS_OUTPUTS];
    MemoryRegion txp_mr[BCM2712_HVS_NUM_TXP];
    qemu_irq irq[BCM2712_HVS_NUM_IRQ];

    uint32_t *regs;             /* the whole HVS window, dlist memory too */
    BCM2712HVSChannel chan[BCM2712_HVS_CHANNELS];
    BCM2712HVSOutput out[BCM2712_HVS_OUTPUTS];
    uint32_t txp_regs[BCM2712_HVS_NUM_TXP][BCM2712_HVS_TXP_SIZE / 4];
    bool fb_taken;              /* HDMI0 shows the HVS, not the fw fb */

    uint32_t *line;             /* composition scratch */
    uint8_t *src;               /* source line scratch */
    size_t src_size;
    AddressSpace dma_as;

    /* properties */
    uint32_t stepping;          /* 0xc1 or 0xd0 */
    BCM2712HDMIState *hdmi[BCM2712_HVS_OUTPUTS];
    BCM2835FBState *fb;
    MemoryRegion *dma_mr;       /* the HVS's view: behind iommu4 */
};

/* The video timing a pixel valve sends, for the firmware's reports */
typedef struct BCM2712HVSMode {
    uint32_t hactive, vactive;
    uint32_t htotal, vtotal;
    uint64_t pixel_rate;        /* Hz */
} BCM2712HVSMode;

/* Whether output @n (pixel valve / HDMI port) runs, and its timing */
bool bcm2712_hvs_output_mode(BCM2712HVSState *s, int n, BCM2712HVSMode *m);

#endif /* HW_DISPLAY_BCM2712_HVS_H */
