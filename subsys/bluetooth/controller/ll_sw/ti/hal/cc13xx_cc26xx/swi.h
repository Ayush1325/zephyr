/*
 * Copyright (c) 2026 Ayush Singh <ayush@beagleboard.org>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Software interrupts for the controller. These IRQ lines have no hardware
 * source in this configuration and are only pended by software:
 * - LLL: the programmable MCU event interrupt.
 * - ULL worker and job: the ticker compare interrupt (AON programmable event
 *   0), so that the ticker worker and ULL share one ISR, as all controller
 *   IRQs have the same priority.
 */

#include <zephyr/irq.h>

#include "hal/cntr.h"

static inline void hal_swi_init(void)
{
	/* No platform-specific initialization required. */
}

#if defined(CONFIG_BT_LL_SW_SPLIT)
#define HAL_SWI_RADIO_IRQ  (INT_PROG0 - 16)
#define HAL_SWI_WORKER_IRQ HAL_CNTR_IRQ

#if !defined(CONFIG_BT_CTLR_LOW_LAT) && \
	(CONFIG_BT_CTLR_ULL_HIGH_PRIO == CONFIG_BT_CTLR_ULL_LOW_PRIO)
#define HAL_SWI_JOB_IRQ HAL_SWI_WORKER_IRQ
#else
#error "Separate ULL low priority IRQ not supported"
#endif

static inline void hal_swi_lll_pend(void)
{
	NVIC_SetPendingIRQ(HAL_SWI_RADIO_IRQ);
}

#else
#error "CTRL architecture not defined"
#endif

static inline void hal_swi_worker_pend(void)
{
	NVIC_SetPendingIRQ(HAL_SWI_WORKER_IRQ);
}

static inline void hal_swi_job_pend(void)
{
	NVIC_SetPendingIRQ(HAL_SWI_JOB_IRQ);
}
