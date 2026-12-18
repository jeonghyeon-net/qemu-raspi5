/*
 * Broadcom V3D 7.1 GPU: executors not implemented yet
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "v3d_int.h"

void v3d_exec_init(BCM2712V3DState *s)
{
}

void v3d_exec_tfu(BCM2712V3DState *s, V3DJob *job)
{
    qemu_log_mask(LOG_UNIMP, "v3d: TFU job not executed\n");
}
