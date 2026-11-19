/*
 * Copyright (c) 2026 Ayush Singh <ayush@beagleboard.org>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdbool.h>
#include <string.h>

#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include "hal/ccm.h"
#include "hal/cc13xx_cc26xx/aes.h"
#include "hal/cc13xx_cc26xx/ccm.h"

#include "hal/debug.h"

#define CCM_BLOCK_SIZE 16U
#define CCM_MIC_SIZE   4U
#define CCM_NONCE_SIZE 13U

/* NESN, SN and MD are not authenticated */
#define CCM_HDR_MASK 0xE3U

/* B0 flags: Adata, M' = (4 - 2) / 2, L' = 2 - 1; Ai flags: L' */
#define CCM_B0_FLAGS 0x49U
#define CCM_A_FLAGS  0x01U

/* Largest payload: 251 octets */
#define CCM_PAYLOAD_BLOCKS DIV_ROUND_UP(251U, CCM_BLOCK_SIZE)

/* Work buffers, used with interrupts locked */
static struct {
	/* B0, B1 and the payload blocks for the CBC-MAC */
	uint8_t mac_in[(2U + CCM_PAYLOAD_BLOCKS) * CCM_BLOCK_SIZE] __aligned(4);
	uint8_t mac_out[(2U + CCM_PAYLOAD_BLOCKS) * CCM_BLOCK_SIZE] __aligned(4);
	/* A0 to An for the key stream */
	uint8_t ctr_in[(1U + CCM_PAYLOAD_BLOCKS) * CCM_BLOCK_SIZE] __aligned(4);
	uint8_t ctr_out[(1U + CCM_PAYLOAD_BLOCKS) * CCM_BLOCK_SIZE] __aligned(4);
} work;

static void nonce_get(const struct ccm *ccm, uint64_t counter, uint8_t *nonce)
{
	/* 39 bit packet counter, the direction bit, and the IV, LSO first */
	sys_put_le32((uint32_t)counter, &nonce[0]);
	nonce[4] = ((uint8_t)(counter >> 32) & 0x7FU) | (ccm->direction << 7);
	memcpy(&nonce[5], ccm->iv, sizeof(ccm->iv));
}

/* Counter blocks A0 to An, encrypted to the key stream S0 to Sn */
static size_t ctr_blocks_set(const uint8_t *nonce, size_t blocks)
{
	for (size_t i = 0U; i <= blocks; i++) {
		uint8_t *a = &work.ctr_in[i * CCM_BLOCK_SIZE];

		a[0] = CCM_A_FLAGS;
		memcpy(&a[1], nonce, CCM_NONCE_SIZE);
		sys_put_be16(i, &a[14]);
	}

	return (1U + blocks) * CCM_BLOCK_SIZE;
}

/* B0, B1 with the header, and the plaintext for the CBC-MAC */
static size_t mac_blocks_set(const uint8_t *nonce, uint8_t hdr, const uint8_t *plain,
			     uint8_t len, size_t blocks)
{
	size_t mac_len = (2U + blocks) * CCM_BLOCK_SIZE;

	memset(work.mac_in, 0, mac_len);
	work.mac_in[0] = CCM_B0_FLAGS;
	memcpy(&work.mac_in[1], nonce, CCM_NONCE_SIZE);
	sys_put_be16(len, &work.mac_in[14]);
	sys_put_be16(1U, &work.mac_in[16]);
	work.mac_in[18] = hdr & CCM_HDR_MASK;
	memcpy(&work.mac_in[2U * CCM_BLOCK_SIZE], plain, len);

	return mac_len;
}

/* MIC from the last CBC-MAC block and S0 */
static void mic_get(size_t mac_len, uint8_t *mic)
{
	for (size_t i = 0U; i < CCM_MIC_SIZE; i++) {
		mic[i] = work.mac_out[mac_len - CCM_BLOCK_SIZE + i] ^ work.ctr_out[i];
	}
}

static void ctr_xor(const uint8_t *in, uint8_t *out, uint8_t len)
{
	for (size_t i = 0U; i < len; i++) {
		out[i] = in[i] ^ work.ctr_out[CCM_BLOCK_SIZE + i];
	}
}

void hal_ccm_encrypt(const struct ccm *ccm, uint64_t counter, uint8_t hdr,
		     const uint8_t *in, uint8_t *out, uint8_t len)
{
	size_t blocks = DIV_ROUND_UP(len, CCM_BLOCK_SIZE);
	uint8_t nonce[CCM_NONCE_SIZE];
	size_t mac_len;
	size_t ctr_len;

	LL_ASSERT(blocks <= CCM_PAYLOAD_BLOCKS);

	nonce_get(ccm, counter, nonce);
	ctr_len = ctr_blocks_set(nonce, blocks);
	mac_len = mac_blocks_set(nonce, hdr, in, len, blocks);

	hal_aes_begin(ccm->key);
	hal_aes_ecb(work.ctr_in, work.ctr_out, ctr_len);
	hal_aes_cbc(work.mac_in, work.mac_out, mac_len);
	hal_aes_end();

	ctr_xor(in, out, len);
	mic_get(mac_len, &out[len]);
}

bool hal_ccm_decrypt(const struct ccm *ccm, uint64_t counter, uint8_t hdr,
		     const uint8_t *in, uint8_t *out, uint8_t len)
{
	size_t blocks = DIV_ROUND_UP(len, CCM_BLOCK_SIZE);
	uint8_t nonce[CCM_NONCE_SIZE];
	uint8_t mic[CCM_MIC_SIZE];
	size_t mac_len;
	size_t ctr_len;

	LL_ASSERT(blocks <= CCM_PAYLOAD_BLOCKS);

	nonce_get(ccm, counter, nonce);
	ctr_len = ctr_blocks_set(nonce, blocks);

	hal_aes_begin(ccm->key);
	hal_aes_ecb(work.ctr_in, work.ctr_out, ctr_len);

	/* The tag is over the plaintext */
	ctr_xor(in, out, len);
	mac_len = mac_blocks_set(nonce, hdr, out, len, blocks);
	hal_aes_cbc(work.mac_in, work.mac_out, mac_len);
	hal_aes_end();

	mic_get(mac_len, mic);

	return memcmp(mic, &in[len], sizeof(mic)) == 0;
}
