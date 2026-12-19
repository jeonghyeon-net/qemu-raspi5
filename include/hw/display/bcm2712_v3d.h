/*
 * Broadcom V3D 7.1 GPU (BCM2712, Raspberry Pi 5)
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_DISPLAY_BCM2712_V3D_H
#define HW_DISPLAY_BCM2712_V3D_H

#include "hw/core/sysbus.h"
#include "qemu/thread.h"
#include "qom/object.h"

#define TYPE_BCM2712_V3D "bcm2712-v3d"
OBJECT_DECLARE_SIMPLE_TYPE(BCM2712V3DState, BCM2712_V3D)

#define BCM2712_V3D_HUB_SIZE    0x4000
#define BCM2712_V3D_CORE_SIZE   0x6000
#define BCM2712_V3D_SMS_SIZE    0x700

typedef struct V3DJob V3DJob;
typedef struct V3DBinCache V3DBinCache;
typedef struct V3DPool V3DPool;
typedef struct BCM2712V3DState BCM2712V3DState;

/* One per hardware unit (binner, renderer, CSD, TFU): they run concurrently */
#define BCM2712_V3D_UNITS 4

typedef struct V3DUnit {
    BCM2712V3DState *s;
    QemuThread thread;
    bool busy;                  /* executing a job */
    V3DJob *queue_head, *queue_tail;
} V3DUnit;

struct BCM2712V3DState {
    SysBusDevice parent_obj;

    MemoryRegion hub_mr;
    MemoryRegion core_mr;
    MemoryRegion sms_mr;
    qemu_irq hub_irq;
    qemu_irq core_irq;
    MemoryRegion *dma_mr;       /* "dma-mr" link: the bus view (iommu4) */
    AddressSpace dma_as_iommu;
    AddressSpace *dma_as;

    /* Everything below is protected by lock */
    QemuMutex lock;
    QemuCond cond;
    QEMUBH *irq_bh;
    bool quit;
    uint32_t generation;        /* bumped by reset: stale jobs are dropped */
    V3DUnit unit[BCM2712_V3D_UNITS];

    uint32_t hub[BCM2712_V3D_HUB_SIZE / 4];
    uint32_t core[BCM2712_V3D_CORE_SIZE / 4];
    uint32_t sms_ree, sms_tee;
    uint32_t hub_int_sts, hub_int_msk;
    uint32_t core_int_sts, core_int_msk;
    uint32_t mmu_vio_addr, mmu_vio_id;
    int64_t pctr_start_ns;

    /* Bin -> render hand-over, protected by bins_lock */
    QemuMutex bins_lock;
    V3DBinCache *bins;

    V3DPool *tile_pool;         /* host threads rendering tiles */
    struct V3DTile **worker_tile;   /* tile buffer of each, or NULL */
    uint32_t mem_epoch;         /* bumped when memory contents may change */

    /* properties */
    uint32_t rev;
    uint32_t compat_rev;
    bool exec;                  /* execute jobs (false: complete them empty) */
    uint32_t debug;
    uint32_t render_threads;    /* threads rendering tiles, 0: automatic */
};

#endif
