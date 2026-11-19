/*
 * Copyright (c) 2018-2020 Nordic Semiconductor ASA
 * Copyright (c) 2026 Ayush Singh <ayush@beagleboard.org>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdbool.h>

#include <zephyr/toolchain.h>
#include <zephyr/types.h>
#include <zephyr/sys/util.h>

#include "hal/ccm.h"
#include "hal/radio.h"
#include "hal/ticker.h"

#include "util/util.h"
#include "util/memq.h"

#include "pdu_vendor.h"
#include "pdu.h"

#include "lll.h"
#include "lll_vendor.h"
#include "lll_df_types.h"
#include "lll_conn.h"
#include "lll_peripheral.h"
#include "lll_chan.h"

#include "lll_internal.h"
#include "lll_tim_internal.h"
#include "lll_conn_ti.h"

#include "hal/debug.h"

/* Margin between the end of a connection event and the preparation of the
 * next event of the same connection.
 */
#define EVENT_END_MARGIN_US 500U

static int init_reset(void);
static int prepare_cb(struct lll_prepare_param *p);

int lll_periph_init(void)
{
	int err;

	err = init_reset();
	if (err) {
		return err;
	}

	return 0;
}

int lll_periph_reset(void)
{
	int err;

	err = init_reset();
	if (err) {
		return err;
	}

	return 0;
}

void lll_periph_prepare(void *param)
{
	struct lll_prepare_param *p;
	struct lll_conn *lll;
	int err;

	err = lll_clk_on();
	LL_ASSERT(!err || err == -EINPROGRESS);

	p = param;

	lll = p->param;

	/* Invoke common pipeline handling of prepare */
	err = lll_prepare(lll_is_abort_cb, lll_conn_abort_cb, prepare_cb, 0, p);
	LL_ASSERT(!err || err == -EINPROGRESS);
}

static int init_reset(void)
{
	return 0;
}

static int prepare_cb(struct lll_prepare_param *p)
{
	uint32_t ticks_at_event;
	uint32_t ticks_at_start;
	uint16_t event_counter;
	uint32_t remainder_us;
	uint8_t data_chan_use;
	struct lll_conn *lll;
	struct ull_hdr *ull;
	uint32_t hcto;
	uint32_t end_us;

	DEBUG_RADIO_START_S(1);

	lll = p->param;

	/* Check if stopped (on disconnection between prepare and preempt) */
	if (unlikely(lll->handle == 0xFFFF)) {
		lll_conn_early_abort(lll);

		return 0;
	}

	/* Reset connection event global variables */
	lll_conn_prepare_reset();

	/* Calculate the current event latency */
	lll->lazy_prepare = p->lazy;
	lll->latency_event = lll->latency_prepare + lll->lazy_prepare;

	/* Calculate the current event counter value */
	event_counter = lll->event_counter + lll->latency_event;

	/* Update event counter to next value */
	lll->event_counter = (event_counter + 1);

	/* Reset accumulated latencies */
	lll->latency_prepare = 0;

	if (lll->data_chan_sel) {
#if defined(CONFIG_BT_CTLR_CHAN_SEL_2)
		data_chan_use = lll_chan_sel_2(event_counter, lll->data_chan_id,
					       &lll->data_chan_map[0],
					       lll->data_chan_count);
#else /* !CONFIG_BT_CTLR_CHAN_SEL_2 */
		data_chan_use = 0;
		LL_ASSERT(0);
#endif /* !CONFIG_BT_CTLR_CHAN_SEL_2 */
	} else {
		data_chan_use = lll_chan_sel_1(&lll->data_chan_use,
					       lll->data_chan_hop,
					       lll->latency_event,
					       &lll->data_chan_map[0],
					       lll->data_chan_count);
	}

	/* Accumulate window widening */
	lll->periph.window_widening_prepare_us += lll->periph.window_widening_periodic_us *
						  lll->lazy_prepare;
	if (lll->periph.window_widening_prepare_us > lll->periph.window_widening_max_us) {
		lll->periph.window_widening_prepare_us = lll->periph.window_widening_max_us;
	}

	/* Current window widening */
	lll->periph.window_widening_event_us += lll->periph.window_widening_prepare_us;
	if (lll->periph.window_widening_event_us > lll->periph.window_widening_max_us) {
		lll->periph.window_widening_event_us = lll->periph.window_widening_max_us;
	}

	/* Pre-increment window widening */
	lll->periph.window_widening_prepare_us = lll->periph.window_widening_periodic_us;

	/* current window size */
	lll->periph.window_size_event_us +=
		lll->periph.window_size_prepare_us;
	lll->periph.window_size_prepare_us = 0;

#if defined(CONFIG_BT_CTLR_PHY)
	/* back up rx PHY for use in drift compensation */
	lll->periph.phy_rx_event = lll->phy_rx;
#endif /* CONFIG_BT_CTLR_PHY */

	ticks_at_event = p->ticks_at_expire;
	ull = HDR_LLL2ULL(lll);
	ticks_at_event += lll_event_offset_get(ull);

	ticks_at_start = ticks_at_event;
	ticks_at_start += HAL_TICKER_US_TO_TICKS(EVENT_OVERHEAD_START_US);

	remainder_us = radio_tmr_start(ticks_at_start, p->remainder);

	/* Receive window: the access address of the first packet is expected
	 * within the jitter, ticker resolution and window widening on either
	 * side of the anchor point, or within the transmit window for the first
	 * event of a connection.
	 */
	hcto = remainder_us +
	       ((EVENT_JITTER_US + EVENT_TICKER_RES_MARGIN_US +
		 lll->periph.window_widening_event_us) << 1) +
	       lll->periph.window_size_event_us;
#if defined(CONFIG_BT_CTLR_PHY)
	hcto += lll_radio_rx_ready_delay_get(lll->phy_rx, PHY_FLAGS_S8);
	hcto += addr_us_get(lll->phy_rx);
#else /* !CONFIG_BT_CTLR_PHY */
	hcto += lll_radio_rx_ready_delay_get(0, 0);
	hcto += addr_us_get(0);
#endif /* !CONFIG_BT_CTLR_PHY */
	hcto += RADIO_RX_CHAIN_DELAY_US;

	end_us = remainder_us + (lll->interval * CONN_INT_UNIT_US) - EVENT_OVERHEAD_XTAL_US -
		 EVENT_OVERHEAD_START_US - EVENT_END_MARGIN_US;

	lll_conn_event_post(lll, data_chan_use, radio_tmr_rat_get(remainder_us),
			    remainder_us + lll_radio_rx_ready_delay_get(0, 0),
			    radio_tmr_rat_get(hcto), radio_tmr_rat_get(end_us));

	{
		uint32_t ret;

		ret = lll_prepare_done(lll);
		LL_ASSERT(!ret);
	}

	DEBUG_RADIO_START_S(1);

	return 0;
}
