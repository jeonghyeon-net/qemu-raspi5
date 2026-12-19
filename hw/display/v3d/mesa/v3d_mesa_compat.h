/*
 * Minimal stand-ins for the Mesa headers that the imported QPU
 * instruction pack/unpack code includes.
 * SPDX-License-Identifier: MIT
 */
#ifndef V3D_MESA_COMPAT_H
#define V3D_MESA_COMPAT_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <strings.h>
#include <assert.h>

#ifdef _WIN32
#define ffs(x) __builtin_ffs(x)
#define ffsll(x) __builtin_ffsll(x)
#endif

#ifndef ARRAY_SIZE
#define ARRAY_SIZE(x) (sizeof(x) / sizeof((x)[0]))
#endif
#define ATTRIBUTE_CONST __attribute__((const))
#define UNREACHABLE(msg) __builtin_unreachable()
#ifndef STATIC_ASSERT
#define STATIC_ASSERT(c) _Static_assert(c, #c)
#endif
#ifndef UNUSED
#define UNUSED __attribute__((unused))
#endif
#ifndef MAYBE_UNUSED
#define MAYBE_UNUSED __attribute__((unused))
#endif

#ifndef ASSERTED
#define ASSERTED __attribute__((unused))
#endif
#define BITFIELD64_BIT(b) (1ull << (b))
#define BITFIELD64_MASK(b) ((b) == 64 ? ~0ull : BITFIELD64_BIT(b) - 1)
#define BITFIELD64_RANGE(b, count) \
    (BITFIELD64_MASK((b) + (count)) & ~BITFIELD64_MASK(b))

struct v3d_device_info {
    uint8_t ver;
    uint8_t rev;
    uint8_t compat_rev;
    bool has_accumulators;
};

#endif
