/*
 * Bluetooth security toolbox for the virtual peers: AES-CMAC, P-256 ECDH
 * and the LE Secure Connections functions f4, f5, f6 and g2.
 *
 * All multi-byte values are little-endian, as on the air (like Linux).
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_CHAR_BT_CRYPTO_H
#define HW_CHAR_BT_CRYPTO_H

/* AES-CMAC (RFC 4493) with key, message and result byte-swapped */
void bt_aes_cmac_le(const uint8_t key[16], const uint8_t *msg, size_t len,
                    uint8_t res[16]);

/* P-256: public key (X || Y) for @priv; false if @priv is not usable */
bool bt_p256_public_key(const uint8_t priv[32], uint8_t pub[64]);
/* Shared secret (X of priv * peer); false if @peer is not on the curve */
bool bt_p256_dhkey(const uint8_t priv[32], const uint8_t peer[64],
                   uint8_t dhkey[32]);

void bt_smp_f4(const uint8_t u[32], const uint8_t v[32], const uint8_t x[16],
               uint8_t z, uint8_t res[16]);
void bt_smp_f5(const uint8_t w[32], const uint8_t n1[16], const uint8_t n2[16],
               const uint8_t a1[7], const uint8_t a2[7], uint8_t mackey[16],
               uint8_t ltk[16]);
void bt_smp_f6(const uint8_t w[16], const uint8_t n1[16], const uint8_t n2[16],
               const uint8_t r[16], const uint8_t io_cap[3],
               const uint8_t a1[7], const uint8_t a2[7], uint8_t res[16]);
uint32_t bt_smp_g2(const uint8_t u[32], const uint8_t v[32],
                   const uint8_t x[16], const uint8_t y[16]);

#endif
