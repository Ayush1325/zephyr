/*
 * Copyright (c) 2026 Ayush Singh <ayush@beagleboard.org>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <inc/hw_ints.h>

/* AON_RTC channel used for the ticker compare */
#define HAL_CNTR_RTC_CH AON_RTC_CH1

/* IRQ line of the AON programmable event fed by the ticker compare */
#define HAL_CNTR_IRQ (INT_AON_PROG0 - 16)
