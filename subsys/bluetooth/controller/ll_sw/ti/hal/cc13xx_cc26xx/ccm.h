/*
 * Copyright (c) 2026 Ayush Singh <ayush@beagleboard.org>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdbool.h>
#include <stdint.h>

struct ccm;

/* Data channel PDU encryption (Core Vol 6, Part E): AES-CCM with the session
 * key, IV and direction of ccm, the given packet counter, and the PDU header
 * byte as additional authenticated data. The 4 byte MIC follows the payload.
 */
void hal_ccm_encrypt(const struct ccm *ccm, uint64_t counter, uint8_t hdr,
		     const uint8_t *in, uint8_t *out, uint8_t len);

/* Decrypt len bytes of payload followed by the MIC, returns true if the MIC
 * is valid.
 */
bool hal_ccm_decrypt(const struct ccm *ccm, uint64_t counter, uint8_t hdr,
		     const uint8_t *in, uint8_t *out, uint8_t len);
