/*
 * Bluetooth security toolbox for the virtual peers: AES-CMAC, P-256 ECDH
 * and the LE Secure Connections functions (Core Vol 3 Part H 2.2).
 *
 * The P-256 code is a small, straightforward (not constant time)
 * implementation: 32-bit limbs, NIST fast reduction, Jacobian coordinates.
 * It only ever handles the keys of emulated devices.
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "crypto/aes.h"
#include "bt_crypto.h"

/* ---- AES-CMAC ---- */

static void cmac_shift(uint8_t out[16], const uint8_t in[16])
{
    uint8_t msb = in[0] & 0x80;
    int i;

    for (i = 0; i < 15; i++) {
        out[i] = (in[i] << 1) | (in[i + 1] >> 7);
    }
    out[15] = (in[15] << 1) ^ (msb ? 0x87 : 0);
}

static void aes_cmac(const uint8_t key[16], const uint8_t *m, size_t len,
                     uint8_t mac[16])
{
    uint8_t k1[16], k2[16], x[16] = { 0 }, last[16];
    size_t n = len ? DIV_ROUND_UP(len, 16) : 1, i, j;
    AES_KEY k;

    AES_set_encrypt_key(key, 128, &k);
    AES_encrypt(x, last, &k);
    cmac_shift(k1, last);
    cmac_shift(k2, k1);

    for (i = 0; i < n - 1; i++) {
        for (j = 0; j < 16; j++) {
            x[j] ^= m[i * 16 + j];
        }
        AES_encrypt(x, x, &k);
    }
    len -= i * 16;
    for (j = 0; j < 16; j++) {
        if (len == 16) {
            last[j] = m[i * 16 + j] ^ k1[j];
        } else {
            last[j] = (j < len ? m[i * 16 + j] : j == len ? 0x80 : 0) ^ k2[j];
        }
        x[j] ^= last[j];
    }
    AES_encrypt(x, mac, &k);
}

static void swap_buf(const uint8_t *src, uint8_t *dst, size_t len)
{
    size_t i;

    for (i = 0; i < len; i++) {
        dst[len - 1 - i] = src[i];
    }
}

void bt_aes_cmac_le(const uint8_t key[16], const uint8_t *msg, size_t len,
                    uint8_t res[16])
{
    g_autofree uint8_t *m = g_malloc(len + 1);
    uint8_t k[16], r[16];

    swap_buf(key, k, 16);
    swap_buf(msg, m, len);
    aes_cmac(k, m, len, r);
    swap_buf(r, res, 16);
}

/* ---- P-256 field arithmetic (8 little-endian 32-bit limbs) ---- */

typedef uint32_t Fe[8];

typedef struct Jac {
    Fe x, y, z;
    bool inf;
} Jac;

static const Fe fe_p = {
    0xffffffff, 0xffffffff, 0xffffffff, 0x00000000,
    0x00000000, 0x00000000, 0x00000001, 0xffffffff
};
static const Fe fe_b = {
    0x27d2604b, 0x3bce3c3e, 0xcc53b0f6, 0x651d06b0,
    0x769886bc, 0xb3ebbd55, 0xaa3a93e7, 0x5ac635d8
};
static const Fe fe_gx = {
    0xd898c296, 0xf4a13945, 0x2deb33a0, 0x77037d81,
    0x63a440f2, 0xf8bce6e5, 0xe12c4247, 0x6b17d1f2
};
static const Fe fe_gy = {
    0x37bf51f5, 0xcbb64068, 0x6b315ece, 0x2bce3357,
    0x7c0f9e16, 0x8ee7eb4a, 0xfe1a7f9b, 0x4fe342e2
};

static int fe_cmp(const Fe a, const Fe b)
{
    int i;

    for (i = 7; i >= 0; i--) {
        if (a[i] != b[i]) {
            return a[i] > b[i] ? 1 : -1;
        }
    }
    return 0;
}

static bool fe_is_zero(const Fe a)
{
    static const Fe zero;

    return !fe_cmp(a, zero);
}

/* r = a + b (+ or - p as needed); sign = 1 adds, -1 subtracts */
static uint32_t fe_addsub_raw(Fe r, const Fe a, const Fe b, int sign)
{
    int64_t c = 0;
    int i;

    for (i = 0; i < 8; i++) {
        c += (int64_t)a[i] + sign * (int64_t)b[i];
        r[i] = c;
        c >>= 32;
    }
    return c;
}

static void fe_add(Fe r, const Fe a, const Fe b)
{
    if (fe_addsub_raw(r, a, b, 1) || fe_cmp(r, fe_p) >= 0) {
        fe_addsub_raw(r, r, fe_p, -1);
    }
}

static void fe_sub(Fe r, const Fe a, const Fe b)
{
    if (fe_addsub_raw(r, a, b, -1)) {
        fe_addsub_raw(r, r, fe_p, 1);
    }
}

/* NIST P-256 fast reduction of a 512-bit product */
static void fe_reduce(Fe r, const uint32_t *c)
{
    int64_t t[8], carry;
    int i;

    t[0] = (int64_t)c[0] + c[8] + c[9] - c[11] - c[12] - c[13] - c[14];
    t[1] = (int64_t)c[1] + c[9] + c[10] - c[12] - c[13] - c[14] - c[15];
    t[2] = (int64_t)c[2] + c[10] + c[11] - c[13] - c[14] - c[15];
    t[3] = (int64_t)c[3] + 2 * (int64_t)c[11] + 2 * (int64_t)c[12] + c[13]
           - c[15] - c[8] - c[9];
    t[4] = (int64_t)c[4] + 2 * (int64_t)c[12] + 2 * (int64_t)c[13] + c[14]
           - c[9] - c[10];
    t[5] = (int64_t)c[5] + 2 * (int64_t)c[13] + 2 * (int64_t)c[14] + c[15]
           - c[10] - c[11];
    t[6] = (int64_t)c[6] + 3 * (int64_t)c[14] + 2 * (int64_t)c[15] + c[13]
           - c[8] - c[9];
    t[7] = (int64_t)c[7] + 3 * (int64_t)c[15] + c[8]
           - c[10] - c[11] - c[12] - c[13];
    for (;;) {
        carry = 0;
        for (i = 0; i < 8; i++) {
            t[i] += carry;
            carry = t[i] >> 32;
            t[i] &= 0xffffffff;
        }
        if (!carry) {
            break;
        }
        /* 2^256 = 2^224 - 2^192 - 2^96 + 1 (mod p) */
        t[0] += carry;
        t[3] -= carry;
        t[6] -= carry;
        t[7] += carry;
    }
    for (i = 0; i < 8; i++) {
        r[i] = t[i];
    }
    while (fe_cmp(r, fe_p) >= 0) {
        fe_addsub_raw(r, r, fe_p, -1);
    }
}

static void fe_mul(Fe r, const Fe a, const Fe b)
{
    uint32_t c[16] = { 0 };
    int i, j;

    for (i = 0; i < 8; i++) {
        uint64_t carry = 0;

        for (j = 0; j < 8; j++) {
            carry += (uint64_t)a[i] * b[j] + c[i + j];
            c[i + j] = carry;
            carry >>= 32;
        }
        c[i + 8] = carry;
    }
    fe_reduce(r, c);
}

/* r = a^(p - 2) = 1/a */
static void fe_inv(Fe r, const Fe a)
{
    Fe e, x;
    int i;

    memcpy(e, fe_p, sizeof(e));
    e[0] -= 2;
    memset(x, 0, sizeof(x));
    x[0] = 1;
    for (i = 255; i >= 0; i--) {
        fe_mul(x, x, x);
        if (e[i / 32] >> (i % 32) & 1) {
            fe_mul(x, x, a);
        }
    }
    memcpy(r, x, sizeof(x));
}

static void fe_from_le(Fe r, const uint8_t *b)
{
    int i;

    for (i = 0; i < 8; i++) {
        r[i] = ldl_le_p(b + 4 * i);
    }
}

static void fe_to_le(uint8_t *b, const Fe a)
{
    int i;

    for (i = 0; i < 8; i++) {
        stl_le_p(b + 4 * i, a[i]);
    }
}

/* ---- P-256 points ---- */

/* dbl-2001-b (a = -3) */
static void jac_double(Jac *p)
{
    Fe delta, gamma, beta, alpha, t1, t2;

    if (p->inf || fe_is_zero(p->y)) {
        p->inf = true;
        return;
    }
    fe_mul(delta, p->z, p->z);
    fe_mul(gamma, p->y, p->y);
    fe_mul(beta, p->x, gamma);
    fe_sub(t1, p->x, delta);
    fe_add(t2, p->x, delta);
    fe_mul(alpha, t1, t2);
    fe_add(t1, alpha, alpha);
    fe_add(alpha, alpha, t1);
    /* Z3 = (Y1 + Z1)^2 - gamma - delta */
    fe_add(t1, p->y, p->z);
    fe_mul(t1, t1, t1);
    fe_sub(t1, t1, gamma);
    fe_sub(p->z, t1, delta);
    /* X3 = alpha^2 - 8 beta */
    fe_add(beta, beta, beta);
    fe_add(beta, beta, beta);           /* 4 beta */
    fe_mul(t1, alpha, alpha);
    fe_sub(t1, t1, beta);
    fe_sub(p->x, t1, beta);
    /* Y3 = alpha (4 beta - X3) - 8 gamma^2 */
    fe_sub(t1, beta, p->x);
    fe_mul(t1, alpha, t1);
    fe_mul(gamma, gamma, gamma);
    fe_add(gamma, gamma, gamma);
    fe_add(gamma, gamma, gamma);
    fe_add(gamma, gamma, gamma);
    fe_sub(p->y, t1, gamma);
}

/* p += (x2, y2), madd-2007-bl */
static void jac_add_affine(Jac *p, const Fe x2, const Fe y2)
{
    Fe z1z1, u2, s2, h, hh, i, j, r, v, t;

    if (p->inf) {
        memcpy(p->x, x2, sizeof(Fe));
        memcpy(p->y, y2, sizeof(Fe));
        memset(p->z, 0, sizeof(Fe));
        p->z[0] = 1;
        p->inf = false;
        return;
    }
    fe_mul(z1z1, p->z, p->z);
    fe_mul(u2, x2, z1z1);
    fe_mul(s2, y2, p->z);
    fe_mul(s2, s2, z1z1);
    fe_sub(h, u2, p->x);
    fe_sub(r, s2, p->y);
    if (fe_is_zero(h)) {
        if (fe_is_zero(r)) {
            jac_double(p);
        } else {
            p->inf = true;
        }
        return;
    }
    fe_add(r, r, r);
    fe_mul(hh, h, h);
    fe_add(i, hh, hh);
    fe_add(i, i, i);
    fe_mul(j, h, i);
    fe_mul(v, p->x, i);
    /* X3 = r^2 - J - 2V */
    fe_mul(t, r, r);
    fe_sub(t, t, j);
    fe_sub(t, t, v);
    fe_sub(t, t, v);
    /* Y3 = r (V - X3) - 2 Y1 J */
    fe_sub(v, v, t);
    fe_mul(v, r, v);
    fe_mul(j, p->y, j);
    fe_add(j, j, j);
    fe_sub(p->y, v, j);
    memcpy(p->x, t, sizeof(Fe));
    /* Z3 = (Z1 + H)^2 - Z1Z1 - HH */
    fe_add(t, p->z, h);
    fe_mul(t, t, t);
    fe_sub(t, t, z1z1);
    fe_sub(p->z, t, hh);
}

static bool p256_on_curve(const Fe x, const Fe y)
{
    Fe l, r, t;

    if (fe_cmp(x, fe_p) >= 0 || fe_cmp(y, fe_p) >= 0) {
        return false;
    }
    fe_mul(l, y, y);
    fe_mul(r, x, x);
    fe_mul(r, r, x);
    fe_add(t, x, x);
    fe_add(t, t, x);
    fe_sub(r, r, t);
    fe_add(r, r, fe_b);
    return !fe_cmp(l, r);
}

/* (rx, ry) = k * (x, y) */
static bool p256_mul(const uint8_t k[32], const Fe x, const Fe y, Fe rx, Fe ry)
{
    Jac p = { .inf = true };
    Fe zi, zi2;
    int i;

    for (i = 255; i >= 0; i--) {
        jac_double(&p);
        if (k[i / 8] >> (i % 8) & 1) {
            jac_add_affine(&p, x, y);
        }
    }
    if (p.inf) {
        return false;
    }
    fe_inv(zi, p.z);
    fe_mul(zi2, zi, zi);
    fe_mul(rx, p.x, zi2);
    fe_mul(zi2, zi2, zi);
    fe_mul(ry, p.y, zi2);
    return true;
}

bool bt_p256_public_key(const uint8_t priv[32], uint8_t pub[64])
{
    Fe x, y;

    if (!p256_mul(priv, fe_gx, fe_gy, x, y)) {
        return false;
    }
    fe_to_le(pub, x);
    fe_to_le(pub + 32, y);
    return true;
}

bool bt_p256_dhkey(const uint8_t priv[32], const uint8_t peer[64],
                   uint8_t dhkey[32])
{
    Fe px, py, x, y;

    fe_from_le(px, peer);
    fe_from_le(py, peer + 32);
    if (!p256_on_curve(px, py) || !p256_mul(priv, px, py, x, y)) {
        return false;
    }
    fe_to_le(dhkey, x);
    return true;
}

/* ---- LE Secure Connections functions ---- */

void bt_smp_f4(const uint8_t u[32], const uint8_t v[32], const uint8_t x[16],
               uint8_t z, uint8_t res[16])
{
    uint8_t m[65];

    m[0] = z;
    memcpy(m + 1, v, 32);
    memcpy(m + 33, u, 32);
    bt_aes_cmac_le(x, m, sizeof(m), res);
}

void bt_smp_f5(const uint8_t w[32], const uint8_t n1[16], const uint8_t n2[16],
               const uint8_t a1[7], const uint8_t a2[7], uint8_t mackey[16],
               uint8_t ltk[16])
{
    static const uint8_t salt[16] = {
        0xbe, 0x83, 0x60, 0x5a, 0xdb, 0x0b, 0x37, 0x60,
        0x38, 0xa5, 0xf5, 0xaa, 0x91, 0x83, 0x88, 0x6c
    };
    static const uint8_t btle[4] = { 0x65, 0x6c, 0x74, 0x62 };
    uint8_t m[53], t[16];

    bt_aes_cmac_le(salt, w, 32, t);
    m[0] = 0x00;                        /* Length = 256 */
    m[1] = 0x01;
    memcpy(m + 2, a2, 7);
    memcpy(m + 9, a1, 7);
    memcpy(m + 16, n2, 16);
    memcpy(m + 32, n1, 16);
    memcpy(m + 48, btle, 4);
    m[52] = 0;                          /* Counter */
    bt_aes_cmac_le(t, m, sizeof(m), mackey);
    m[52] = 1;
    bt_aes_cmac_le(t, m, sizeof(m), ltk);
}

void bt_smp_f6(const uint8_t w[16], const uint8_t n1[16], const uint8_t n2[16],
               const uint8_t r[16], const uint8_t io_cap[3],
               const uint8_t a1[7], const uint8_t a2[7], uint8_t res[16])
{
    uint8_t m[65];

    memcpy(m, a2, 7);
    memcpy(m + 7, a1, 7);
    memcpy(m + 14, io_cap, 3);
    memcpy(m + 17, r, 16);
    memcpy(m + 33, n2, 16);
    memcpy(m + 49, n1, 16);
    bt_aes_cmac_le(w, m, sizeof(m), res);
}

uint32_t bt_smp_g2(const uint8_t u[32], const uint8_t v[32],
                   const uint8_t x[16], const uint8_t y[16])
{
    uint8_t m[80], t[16];

    memcpy(m, y, 16);
    memcpy(m + 16, v, 32);
    memcpy(m + 48, u, 32);
    bt_aes_cmac_le(x, m, sizeof(m), t);
    return (uint32_t)ldl_le_p(t) % 1000000;
}
