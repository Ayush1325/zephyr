/*
 * Copyright (c) 2026 Ayush Singh <ayush@beagleboard.org>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdbool.h>
#include <string.h>

#include <zephyr/irq.h>
#include <zephyr/sys/util.h>

#include <soc.h>
#include <driverlib/aes.h>
#include <driverlib/interrupt.h>
#include <ti/drivers/Power.h>
#include <ti/drivers/power/PowerCC26X2.h>

#include "hal/cc13xx_cc26xx/aes.h"

#include "hal/debug.h"

/* Key store area used for plaintext keys, by TI convention */
#define AES_KEY_AREA AES_KEY_AREA_6

static unsigned int irq_key;

static void crypto_power_get(void)
{
	static bool powered;

	if (!powered) {
		Power_setDependency(PowerCC26XX_PERIPH_CRYPTO);
		powered = true;
	}
}

void hal_aes_begin(const uint8_t *key_be)
{
	uint8_t key[16] __aligned(4);
	uint32_t status;

	memcpy(key, key_be, sizeof(key));

	irq_key = irq_lock();

	crypto_power_get();

	status = AESWriteToKeyStore(key, sizeof(key), AES_KEY_AREA);
	LL_ASSERT(status == AES_SUCCESS);

	/* Poll for the result: AESWriteToKeyStore() enables the crypto IRQ in
	 * the NVIC.
	 */
	IntDisable(INT_CRYPTO_RESULT_AVAIL_IRQ);
	AESIntDisable(AES_DMA_IN_DONE);
	AESSelectAlgorithm(AES_ALGSEL_AES);

	status = AESReadFromKeyStore(AES_KEY_AREA);
	LL_ASSERT(status == AES_SUCCESS);
}

static void aes_run(uint32_t ctrl, const uint8_t *in, uint8_t *out, size_t len)
{
	uint32_t status;

	LL_ASSERT((len % 16U) == 0U);

	AESSetCtrl(ctrl);
	AESSetDataLength(len);
	AESSetAuthLength(0U);

	AESStartDMAOperation(in, len, out, len);
	status = AESWaitForIRQFlags(AES_RESULT_RDY | AES_DMA_BUS_ERR);
	LL_ASSERT((status & AES_DMA_BUS_ERR) == 0U);

	AESIntClear(AES_RESULT_RDY | AES_DMA_BUS_ERR);
}

void hal_aes_ecb(const uint8_t *in, uint8_t *out, size_t len)
{
	aes_run(CRYPTO_AESCTL_DIR, in, out, len);
}

void hal_aes_cbc(const uint8_t *in, uint8_t *out, size_t len)
{
	static const uint32_t iv_zero[4];

	AESSetInitializationVector(iv_zero);
	aes_run(CRYPTO_AESCTL_CBC | CRYPTO_AESCTL_DIR, in, out, len);
}

void hal_aes_end(void)
{
	AESInvalidateKey(AES_KEY_AREA);
	AESSelectAlgorithm(0x00);
	IntPendClear(INT_CRYPTO_RESULT_AVAIL_IRQ);

	irq_unlock(irq_key);
}
