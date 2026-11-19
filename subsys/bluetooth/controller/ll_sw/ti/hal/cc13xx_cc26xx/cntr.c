/*
 * Copyright (c) 2026 Ayush Singh <ayush@beagleboard.org>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Ticker counter on the 32.768 kHz AON_RTC, which runs freely from boot (it
 * also drives the system timer on channel 0). The counter is bits 46:16 of
 * the 64-bit RTC value, in 32.768 kHz units. The ticker compare uses RTC
 * channel 1, routed to the AON programmable event 0 interrupt and to an MCU
 * wake-up event so that it wakes the SoC from standby.
 */

#include <stdint.h>

#include <soc.h>
#include <driverlib/aon_event.h>
#include <driverlib/aon_rtc.h>

#include "hal/cntr.h"

#include "hal/debug.h"

static uint8_t refcount;

void cntr_init(void)
{
	AONRTCChannelDisable(HAL_CNTR_RTC_CH);
	AONRTCEventClear(HAL_CNTR_RTC_CH);

	AONEventMcuSet(AON_EVENT_MCU_EVENT0, AON_EVENT_RTC_CH1);
	AONEventMcuWakeUpSet(AON_EVENT_MCU_WU1, AON_EVENT_RTC_CH1);
}

uint32_t cntr_start(void)
{
	if (refcount++ != 0U) {
		return 1;
	}

	AONRTCChannelEnable(HAL_CNTR_RTC_CH);

	return 0;
}

uint32_t cntr_stop(void)
{
	LL_ASSERT(refcount != 0U);

	if (--refcount != 0U) {
		return 1;
	}

	AONRTCChannelDisable(HAL_CNTR_RTC_CH);

	return 0;
}

uint32_t cntr_cnt_get(void)
{
	/* The compare format counts in 2^-16 s units and steps by 2 */
	return AONRTCCurrentCompareValueGet() >> 1;
}

void cntr_cmp_set(uint8_t cmp, uint32_t value)
{
	ARG_UNUSED(cmp);

	AONRTCCompareValueSet(HAL_CNTR_RTC_CH, value << 1);
}
