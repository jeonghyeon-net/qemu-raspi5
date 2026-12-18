/*
 * BCM2712 HEVC decoder ("raspberrypi,hevc-dec", "brcm,bcm2712-hevc-dec")
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_BCM2712_HEVC_H
#define HW_MISC_BCM2712_HEVC_H

#include "hw/core/sysbus.h"
#include "qemu/thread.h"
#include "qom/object.h"

#define TYPE_BCM2712_HEVC "bcm2712-hevc"
OBJECT_DECLARE_SIMPLE_TYPE(BCM2712HevcState, BCM2712_HEVC)

#define BCM2712_HEVC_REG_SIZE   0x10000
#define BCM2712_HEVC_INTC_SIZE  0x1000
#define BCM2712_HEVC_MAX_JOBS   8

typedef struct BCM2712HevcJob BCM2712HevcJob;

struct BCM2712HevcState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    MemoryRegion intc;
    qemu_irq irq;

    uint32_t regs[BCM2712_HEVC_REG_SIZE / 4];
    uint32_t ictrl;

    /* Phase 1 results waiting for phase 2, by PU buffer address */
    BCM2712HevcJob *jobs[BCM2712_HEVC_MAX_JOBS];

    /* Phase 2 runs on a worker thread */
    QemuThread thread;
    QemuMutex lock;
    QemuCond cond;
    BCM2712HevcJob *p2_job;     /* queued for the worker */
    bool p2_busy;
    bool quit;
    QEMUBH *p2_done_bh;
    void *dec;                  /* HevcdCtx */

    /* DMA through iommu2 (bcm2712_glue_iommu_dma_mr()) */
    MemoryRegion *dma_mr;
    AddressSpace dma_as;

    char *dump_path;
    FILE *dump;
};

#endif
