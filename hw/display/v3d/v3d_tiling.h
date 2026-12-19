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

static inline uint32_t v3d_utile_w(uint32_t cpp)
{
    switch (cpp) {
    case 1:
    case 2:
        return 8;
    case 4:
    case 8:
        return 4;
    default:
        return 2;
    }
}

static inline uint32_t v3d_utile_h(uint32_t cpp)
{
    switch (cpp) {
    case 1:
        return 8;
    case 2:
    case 4:
        return 4;
    default:
        return 2;
    }
}

static inline uint32_t v3d_utile_off(uint32_t cpp, uint32_t x, uint32_t y)
{
    return x * cpp + y * v3d_utile_w(cpp) * cpp;
}

/*
 * Byte offset of pixel (x, y): stride is used by raster images, mb_h (the
 * padded height in UIF blocks) by UIF images.
 */
uint32_t v3d_tiled_offset(uint32_t layout, uint32_t cpp, uint32_t x,
                          uint32_t y, uint32_t stride, uint32_t mb_h);

static inline uint32_t
v3d_tiled_offset_cpp(uint32_t layout, uint32_t cpp, uint32_t x, uint32_t y,
                     uint32_t stride, uint32_t mb_h)
{
    uint32_t uw = v3d_utile_w(cpp), uh = v3d_utile_h(cpp);

    switch (layout) {
    case V3D_LAYOUT_RASTER:
        return y * stride + x * cpp;
    case V3D_LAYOUT_LINEARTILE:
        return 64 * (x / uw + y / uh) + v3d_utile_off(cpp, x % uw, y % uh);
    case V3D_LAYOUT_UBLINEAR_1:
    case V3D_LAYOUT_UBLINEAR_2: {
        uint32_t n = layout == V3D_LAYOUT_UBLINEAR_1 ? 1 : 2;
        uint32_t ub_x = x / (uw * 2), ub_y = y / (uh * 2);
        return 256 * (ub_y * n + ub_x) + ((x & uw) ? 64 : 0) +
               ((y & uh) ? 128 : 0) + v3d_utile_off(cpp, x % uw, y % uh);
    }
    case V3D_LAYOUT_UIF_NO_XOR:
    case V3D_LAYOUT_UIF_XOR:
    default: {
        uint32_t mbw = uw * 2, mbh = uh * 2;
        uint32_t mb_x = x / mbw, mb_y = y / mbh;
        uint32_t px = x % mbw, py = y % mbh;
        if (layout == V3D_LAYOUT_UIF_XOR && ((mb_x / 4) & 1)) {
            mb_y ^= 0x10;
        }
        uint32_t mb_id = (mb_x / 4) * ((mb_h - 1) * 4) + mb_x + mb_y * 4;
        return mb_id * 256 + (py >= uh ? 128 : 0) + (px >= uw ? 64 : 0) +
               v3d_utile_off(cpp, px % uw, py % uh);
    }
    }
}

/* v3d_tiled_offset() for 4 bytes per pixel */
static inline uint32_t v3d_tiled_offset4(uint32_t layout, uint32_t x,
                                         uint32_t y, uint32_t stride,
                                         uint32_t mb_h)
{
    return v3d_tiled_offset_cpp(layout, 4, x, y, stride, mb_h);
}

#endif
