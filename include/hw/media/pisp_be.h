/*
 * Raspberry Pi PiSP Back End (BCM2712 ISP, "raspberrypi,pispbe")
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MEDIA_PISP_BE_H
#define HW_MEDIA_PISP_BE_H

#include "hw/core/sysbus.h"
#include "hw/media/pisp.h"
#include "qom/object.h"

#define TYPE_PISP_BE "pisp-be"
OBJECT_DECLARE_SIMPLE_TYPE(PispBeState, PISP_BE)

#define PISP_BE_MMIO_SIZE       0x4000
#define PISP_BE_NUM_ADDRS       13
#define PISP_BE_CFG_SIZE        sizeof(PispBeConfig)

typedef struct PispBeJob {
    uint8_t cfg[PISP_BE_CFG_SIZE];  /* registers 0x40.. (addresses first) */
    uint64_t tiles;
    uint32_t num_tiles;
} PispBeJob;

struct PispBeState {
    /*< private >*/
    SysBusDevice parent_obj;

    /*< public >*/
    MemoryRegion iomem;
    MemoryRegion *dma_mr;
    AddressSpace dma_as;
    qemu_irq irq;
    QEMUTimer *timer;

    uint32_t control;
    uint32_t tile_addr[2];
    uint32_t axi;
    uint32_t int_en;
    uint32_t int_status;
    uint8_t done;
    uint8_t started;
    uint8_t cfg[PISP_BE_CFG_SIZE];

    PispBeJob running;
    PispBeJob queued;
    bool running_valid;
    bool queued_valid;

    /* properties */
    uint32_t version;
    uint32_t job_ns;            /* minimum time a job takes */
};

#endif /* HW_MEDIA_PISP_BE_H */
