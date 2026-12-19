/*
 * BCM2835 Power Management emulation
 *
 * Copyright (C) 2017 Marcin Chojnacki <marcinch7@gmail.com>
 * Copyright (C) 2021 Nolan Leake <nolan@sigbus.net>
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

#ifndef BCM2835_POWERMGT_H
#define BCM2835_POWERMGT_H

#include "hw/core/sysbus.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_BCM2835_POWERMGT "bcm2835-powermgt"
OBJECT_DECLARE_SIMPLE_TYPE(BCM2835PowerMgtState, BCM2835_POWERMGT)

struct BCM2835PowerMgtState {
    SysBusDevice busdev;
    MemoryRegion iomem;

    uint32_t rstc;
    uint32_t rsts;
    uint32_t wdog;
    QEMUTimer *wdog_timer;
    bool powered_on;    /* not the first (power-on) reset any more */
    /* properties */
    uint32_t reset_status;  /* RSTS at the first reset, 0: power-on */
    bool keep_por;          /* HADPOR survives one watchdog reset (2712) */
    /* power domain control words (PM_IMAGE, PM_GRAFX, PM_GRAFX_2712...) */
    uint32_t pd[0x400 / 4];
};

/* PM_RSTS as a watchdog (full) reset now would leave it */
uint32_t bcm2835_powermgt_rsts_after_reset(BCM2835PowerMgtState *s);

#endif
