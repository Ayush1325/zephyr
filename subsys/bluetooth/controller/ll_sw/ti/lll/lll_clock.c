/*
 * Copyright (c) 2018-2020 Nordic Semiconductor ASA
 * Copyright (c) 2026 Ayush Singh <ayush@beagleboard.org>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/types.h>
#include <soc.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>

#include "hal/debug.h"

static uint16_t const sca_ppm_lut[] = {500, 250, 150, 100, 75, 50, 30, 20};

/* Sleep clock accuracy of the 32.768 kHz crystal oscillator, 76 to 100 ppm */
#define SCA_LOCAL 3U

int lll_clock_wait(void)
{
	return 0;
}

uint8_t lll_clock_sca_local_get(void)
{
	return SCA_LOCAL;
}

uint32_t lll_clock_ppm_local_get(void)
{
	return sca_ppm_lut[SCA_LOCAL];
}

uint32_t lll_clock_ppm_get(uint8_t sca)
{
	return sca_ppm_lut[sca];
}
