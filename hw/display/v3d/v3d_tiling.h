/*
 * Broadcom V3D 7.1 GPU: image memory layouts
 *
 * Copyright (c) 2026 raspi5b QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_DISPLAY_V3D_TILING_H
#define HW_DISPLAY_V3D_TILING_H

#include "mesa/v3d_packet_helpers.h"
#include "mesa/v3d_packet_v71_pack.h"

/* V3D_MEMORY_FORMAT_* */
enum {
    V3D_LAYOUT_RASTER = 0,
    V3D_LAYOUT_LINEARTILE = 1,
    V3D_LAYOUT_UBLINEAR_1 = 2,
    V3D_LAYOUT_UBLINEAR_2 = 3,
    V3D_LAYOUT_UIF_NO_XOR = 4,
    V3D_LAYOUT_UIF_XOR = 5,
};

uint32_t v3d_utile_w(uint32_t cpp);
uint32_t v3d_utile_h(uint32_t cpp);
/*
 * Byte offset of pixel (x, y): stride is used by raster images, mb_h (the
 * padded height in UIF blocks) by UIF images.
 */
uint32_t v3d_tiled_offset(uint32_t layout, uint32_t cpp, uint32_t x,
                          uint32_t y, uint32_t stride, uint32_t mb_h);

#endif
