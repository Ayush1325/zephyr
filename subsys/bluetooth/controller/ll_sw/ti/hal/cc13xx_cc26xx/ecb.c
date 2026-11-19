/*
 * Copyright (c) 2016-2017 Nordic Semiconductor ASA
 * Copyright (c) 2016 Vinayak Kariappa Chettimada
 * Copyright (c) 2026 Ayush Singh <ayush@beagleboard.org>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>

#include <zephyr/irq.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/printk.h>

#include <soc.h>
#include <driverlib/aes.h>
#include <driverlib/interrupt.h>
#include <ti/drivers/Power.h>
#include <ti/drivers/power/PowerCC26X2.h>

#include "hal/ecb.h"

#include "hal/debug.h"

/* Key store areas used by the controller, by TI convention for plaintext keys */
#define ECB_KEY_AREA AES_KEY_AREA_6

static void crypto_power_get(void)
{
	static bool powered;

	if (!powered) {
		Power_setDependency(PowerCC26XX_PERIPH_CRYPTO);
		powered = true;
	}
}

/* Single block AES-128 encryption, FIPS-197 byte order. The AES block is
 * shared by all contexts the controller runs in, so the operation runs with
 * interrupts locked; a block takes a few microseconds.
 */
static void aes_ecb_be(uint8_t const *const key_be, uint8_t const *const in_be,
		       uint8_t *const out_be)
{
	uint8_t key[16] __aligned(4);
	uint8_t in[16] __aligned(4);
	uint8_t out[16] __aligned(4);
	unsigned int irq_key;
	uint32_t status;

	memcpy(key, key_be, sizeof(key));
	memcpy(in, in_be, sizeof(in));

	irq_key = irq_lock();

	crypto_power_get();

	status = AESWriteToKeyStore(key, sizeof(key), ECB_KEY_AREA);
	LL_ASSERT(status == AES_SUCCESS);

	/* Poll for the result: AESWriteToKeyStore() enables the crypto IRQ in
	 * the NVIC.
	 */
	IntDisable(INT_CRYPTO_RESULT_AVAIL_IRQ);
	AESIntDisable(AES_DMA_IN_DONE);
	AESSelectAlgorithm(AES_ALGSEL_AES);

	status = AESReadFromKeyStore(ECB_KEY_AREA);
	LL_ASSERT(status == AES_SUCCESS);

	AESSetCtrl(CRYPTO_AESCTL_DIR);
	AESSetDataLength(sizeof(in));
	AESSetAuthLength(0U);

	AESStartDMAOperation(in, sizeof(in), out, sizeof(out));
	status = AESWaitForIRQFlags(AES_RESULT_RDY | AES_DMA_BUS_ERR);
	LL_ASSERT((status & AES_DMA_BUS_ERR) == 0U);

	AESIntClear(AES_RESULT_RDY | AES_DMA_BUS_ERR);
	AESInvalidateKey(ECB_KEY_AREA);
	AESSelectAlgorithm(0x00);
	IntPendClear(INT_CRYPTO_RESULT_AVAIL_IRQ);

	irq_unlock(irq_key);

	memcpy(out_be, out, sizeof(out));
}

void ecb_encrypt_be(uint8_t const *const key_be, uint8_t const *const clear_text_be,
		    uint8_t *const cipher_text_be)
{
	aes_ecb_be(key_be, clear_text_be, cipher_text_be);
}

void ecb_encrypt(uint8_t const *const key_le, uint8_t const *const clear_text_le,
		 uint8_t *const cipher_text_le, uint8_t *const cipher_text_be)
{
	uint8_t key[16];
	uint8_t clear[16];
	uint8_t cipher[16];

	/* The security function e of the cryptographic toolbox uses the
	 * FIPS-197 byte order (MSO first), reverse the LSO first inputs.
	 */
	sys_memcpy_swap(key, key_le, sizeof(key));
	sys_memcpy_swap(clear, clear_text_le, sizeof(clear));

	aes_ecb_be(key, clear, cipher);

	if (cipher_text_le != NULL) {
		sys_memcpy_swap(cipher_text_le, cipher, sizeof(cipher));
	}

	if (cipher_text_be != NULL) {
		memcpy(cipher_text_be, cipher, sizeof(cipher));
	}
}

void ecb_encrypt_nonblocking(struct ecb *e)
{
	if (e->in_key_le != NULL) {
		sys_memcpy_swap(e->in_key_be, e->in_key_le, sizeof(e->in_key_be));
	}

	if (e->in_clear_text_le != NULL) {
		sys_memcpy_swap(e->in_clear_text_be, e->in_clear_text_le,
				sizeof(e->in_clear_text_be));
	}

	aes_ecb_be(e->in_key_be, e->in_clear_text_be, e->out_cipher_text_be);

	e->fp_ecb(0U, e->out_cipher_text_be, e->context);
}

int ecb_ut(void)
{
	/* LTK, SKD and SK from the Core specification sample data, LSO first */
	static const uint8_t ltk_le[16] = {
		0xbf, 0x01, 0xfb, 0x9d, 0x4e, 0xf3, 0xbc, 0x36,
		0xd8, 0x74, 0xf5, 0x39, 0x41, 0x38, 0x68, 0x4c
	};
	static const uint8_t skd_le[16] = {
		0x13, 0x02, 0xF1, 0xE0, 0xDF, 0xCE, 0xBD, 0xAC,
		0x79, 0x68, 0x57, 0x46, 0x35, 0x24, 0x13, 0x02
	};
	static const uint8_t sk_ref_le[16] = {
		0x66, 0xC6, 0xC2, 0x27, 0x8E, 0x3B, 0x8E, 0x05,
		0x3E, 0x7E, 0xA3, 0x26, 0x52, 0x1B, 0xAD, 0x99
	};
	uint8_t sk_le[16];

	ecb_encrypt(ltk_le, skd_le, sk_le, NULL);

	if (memcmp(sk_ref_le, sk_le, sizeof(sk_le)) != 0) {
		printk("Failed session key unit test\n");
		return -1;
	}

	return 0;
}
