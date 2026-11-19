/*
 * Copyright (c) 2026 Ayush Singh <ayush@beagleboard.org>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stddef.h>
#include <stdint.h>

/*
 * AES-128 on the crypto block, shared by all contexts the controller runs in.
 * An operation runs with interrupts locked from hal_aes_begin() to
 * hal_aes_end(), with the key loaded once. Buffers are in SRAM and word
 * aligned, lengths are multiples of 16 bytes. Data is in FIPS-197 byte order.
 */
void hal_aes_begin(const uint8_t *key_be);
void hal_aes_ecb(const uint8_t *in, uint8_t *out, size_t len);
void hal_aes_cbc(const uint8_t *in, uint8_t *out, size_t len);
void hal_aes_end(void);
