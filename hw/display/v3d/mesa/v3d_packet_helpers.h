/*
 * Unpack helpers for the generated V3D packet header (after Mesa's
 * src/broadcom/cle/v3d_packet_helpers.h, Copyright (C) 2016 Intel
 * Corporation, Copyright (C) 2017 Broadcom).
 * SPDX-License-Identifier: MIT
 */
#ifndef V3D_PACKET_HELPERS_H
#define V3D_PACKET_HELPERS_H

typedef uint32_t __gen_address_type;

static inline uint64_t
__gen_unpack_uint(const uint8_t *cl, uint32_t start, uint32_t end)
{
    uint64_t val = 0;
    const int width = end - start + 1;
    const uint64_t mask = width >= 64 ? ~0ull : (1ull << width) - 1;

    for (uint32_t byte = start / 8; byte <= end / 8; byte++) {
        val |= (uint64_t)cl[byte] << ((byte - start / 8) * 8);
    }
    return (val >> (start % 8)) & mask;
}

static inline int64_t
__gen_unpack_sint(const uint8_t *cl, uint32_t start, uint32_t end)
{
    int size = end - start + 1;
    int64_t val = __gen_unpack_uint(cl, start, end);

    return (int64_t)((uint64_t)val << (64 - size)) >> (64 - size);
}

static inline float
__gen_unpack_sfixed(const uint8_t *cl, uint32_t start, uint32_t end,
                    uint32_t fractional_size)
{
    int32_t bits = __gen_unpack_sint(cl, start, end);
    return (float)bits / (1 << fractional_size);
}

static inline float
__gen_unpack_ufixed(const uint8_t *cl, uint32_t start, uint32_t end,
                    uint32_t fractional_size)
{
    uint32_t bits = __gen_unpack_uint(cl, start, end);
    return (float)bits / (1 << fractional_size);
}

static inline float
__gen_unpack_float(const uint8_t *cl, uint32_t start, uint32_t end)
{
    uint32_t bits = __gen_unpack_uint(cl, start, end);
    float f;

    memcpy(&f, &bits, 4);
    return f;
}

static inline float
__gen_unpack_f187(const uint8_t *cl, uint32_t start, uint32_t end)
{
    uint32_t bits = __gen_unpack_uint(cl, start, end) << 16;
    float f;

    memcpy(&f, &bits, 4);
    return f;
}

#define __gen_unpack_address(cl, s, e) \
    ((uint32_t)(__gen_unpack_uint(cl, s, e) << (31 - ((e) - (s)))))

#endif
