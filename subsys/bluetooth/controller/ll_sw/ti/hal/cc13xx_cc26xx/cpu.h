/*
 * Copyright (c) 2026 Ayush Singh <ayush@beagleboard.org>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

static inline void cpu_sleep(void)
{
	__WFE();
	__SEV();
	__WFE();
}

static inline void cpu_dmb(void)
{
	__DMB();
}
