/*
 * Broadcom V3D 7.1 GPU: TMU texture lookups
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "v3d_qpu.h"

void v3d_tmu_texture(V3DQPU *q, uint32_t waddr, uint16_t lanes,
                     const uint32_t *s_coord)
{
    uint32_t p0 = q->tmu.ncfg > 0 ? q->tmu.cfg[0] : 0;
    unsigned words = ctpop32(p0 & 0xf);

    for (unsigned i = 0; i < words; i++) {
        memset(v3d_tmu_push(q), 0, sizeof(uint32_t) * V3D_LANES);
    }
}
