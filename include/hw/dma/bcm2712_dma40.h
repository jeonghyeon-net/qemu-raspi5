/*
 * BCM2712 40-bit DMA channels ("DMA4", channels 6-11)
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_DMA_BCM2712_DMA40_H
#define HW_DMA_BCM2712_DMA40_H

#include "hw/core/sysbus.h"
#include "qemu/main-loop.h"
#include "qom/object.h"

#define TYPE_BCM2712_DMA40 "bcm2712-dma40"
OBJECT_DECLARE_SIMPLE_TYPE(BCM2712DMA40State, BCM2712_DMA40)

#define BCM2712_DMA40_NCHANS    6
#define BCM2712_DMA40_CHAN_SIZE 0x100
#define BCM2712_DMA40_NDREQ     32

typedef struct BCM2712DMA40Chan {
    uint32_t cs;
    uint32_t cb;                /* current control block, >> 5 */
    uint32_t debug;
    uint32_t ti;
    uint32_t src;
    uint32_t srci;
    uint32_t dest;
    uint32_t desti;
    uint32_t len;
    uint32_t next_cb;
    bool loaded;                /* the CB's fields are in ti..next_cb */
} BCM2712DMA40Chan;

struct BCM2712DMA40State {
    /*< private >*/
    SysBusDevice parent_obj;

    /*< public >*/
    MemoryRegion iomem;
    BCM2712DMA40Chan chan[BCM2712_DMA40_NCHANS];
    qemu_irq irq[BCM2712_DMA40_NCHANS];
    uint32_t dreq;              /* levels of the DREQ inputs */
    bool running;
    QEMUBH *bh;
};

#endif /* HW_DMA_BCM2712_DMA40_H */
