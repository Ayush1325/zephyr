/*
 * Copyright (c) 2026 Ayush Singh <ayush@beagleboard.org>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* Post the RF core command of a connection event on a data channel.
 * start_rat: start of the command; the central transmits first.
 * rx_ready_us: peripheral receiver ready time in event timer microseconds,
 *              reference for the anchor point drift.
 * timeout_rat: peripheral end of the receive window for the first packet.
 * end_rat: time after which the event ends as soon as allowed.
 */
/* End a connection event that is not started, from the prepare callback */
void lll_conn_early_abort(struct lll_conn *lll);

void lll_conn_event_post(struct lll_conn *lll, uint8_t chan, uint32_t start_rat,
			 uint32_t rx_ready_us, uint32_t timeout_rat, uint32_t end_rat);
