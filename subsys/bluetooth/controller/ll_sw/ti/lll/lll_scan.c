/*
 * Copyright (c) 2018-2019 Nordic Semiconductor ASA
 * Copyright 2019 NXP
 * Copyright (c) 2026 Ayush Singh <ayush@beagleboard.org>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <limits.h>
#include <string.h>

#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/sys/byteorder.h>

#include "hal/ccm.h"
#include "hal/radio.h"
#include "hal/ticker.h"

#include "util/util.h"
#include "util/memq.h"
#include "util/mayfly.h"

#include "ticker/ticker.h"

#include "pdu_vendor.h"
#include "pdu.h"

#include "lll.h"
#include "lll_vendor.h"
#include "lll_clock.h"
#include "lll_scan.h"
#include "lll_df_types.h"
#include "lll_conn.h"
#include "lll_chan.h"
#include "lll_filter.h"

#include "lll_internal.h"
#include "lll_tim_internal.h"
#include "lll_prof_internal.h"

#include "hal/debug.h"

#include <driverlib/rf_ble_cmd.h>
#include <driverlib/rf_ble_mailbox.h>
#include <driverlib/rf_mailbox.h>

static int init_reset(void);
static int prepare_cb(struct lll_prepare_param *prepare_param);
static int is_abort_cb(void *next, void *curr, lll_prepare_cb_t *resume_cb);
static void abort_cb(struct lll_prepare_param *prepare_param, void *param);
static void ticker_stop_cb(uint32_t ticks_at_expire, uint32_t ticks_drift,
			   uint32_t remainder, uint16_t lazy, uint8_t force,
			   void *param);
static void ticker_op_start_cb(uint32_t status, void *param);
static void event_post(struct lll_scan *lll, bool now);
static void radio_cb(void *param, bool is_done, enum radio_status status);
static void rx_process(struct lll_scan *lll);
static int scan_report(struct lll_scan *lll, struct radio_rx_pkt *pkt);
#if defined(CONFIG_BT_CENTRAL)
static int connect_report(struct lll_scan *lll);
#endif /* CONFIG_BT_CENTRAL */

/* Received advertising PDUs, legacy */
#define RX_PDU_SIZE_MAX (PDU_AC_LL_HEADER_SIZE + PDU_AC_LEG_PAYLOAD_SIZE_MAX)
#define RX_ENTRY_SIZE   RADIO_RX_ENTRY_SIZE(RX_PDU_SIZE_MAX)
#define RX_ENTRY_COUNT  8U

/* LLData of the CONNECT_IND */
#define CONNECT_IND_LLDATA_SIZE (sizeof(struct pdu_adv_connect_ind) - (BDADDR_SIZE * 2U))

/* Radio command of the current scan event; one event runs at a time */
static struct {
	union {
		rfc_CMD_BLE5_SCANNER_t scan;
#if defined(CONFIG_BT_CENTRAL)
		rfc_CMD_BLE5_INITIATOR_t init;
#endif /* CONFIG_BT_CENTRAL */
	} cmd;
	union {
		rfc_ble5ScannerPar_t scan;
#if defined(CONFIG_BT_CENTRAL)
		rfc_ble5InitiatorPar_t init;
#endif /* CONFIG_BT_CENTRAL */
	} par;
	rfc_ble5ScanInitOutput_t out;
	struct radio_rxq rxq;
	uint8_t rx_buf[RX_ENTRY_SIZE * RX_ENTRY_COUNT] __aligned(4);
#if defined(CONFIG_BT_CENTRAL)
	uint8_t lldata[CONNECT_IND_LLDATA_SIZE] __aligned(4);
	/* Last received connectable advertising PDU, the CONNECT_IND target */
	struct {
		uint8_t addr[BDADDR_SIZE];
		uint8_t tx_addr:1;
		uint8_t chan_sel:1;
		uint8_t valid:1;
	} adv;
#endif /* CONFIG_BT_CENTRAL */
	uint16_t random_state;
	bool is_chan_switch;
} scan_ev;

int lll_scan_init(void)
{
	int err;

	err = init_reset();
	if (err) {
		return err;
	}

	return 0;
}

int lll_scan_reset(void)
{
	int err;

	err = init_reset();
	if (err) {
		return err;
	}

	return 0;
}

void lll_scan_prepare(void *param)
{
	struct lll_prepare_param *p = param;
	int err;

	err = lll_clk_on();
	LL_ASSERT(!err || err == -EINPROGRESS);

	err = lll_prepare(is_abort_cb, abort_cb, prepare_cb, 0, p);
	LL_ASSERT(!err || err == -EINPROGRESS);
}

static int init_reset(void)
{
	/* Seed of the backoff procedure random numbers, must not be 0. Called
	 * in LLL context on reset.
	 */
	(void)lll_rand_isr_get(&scan_ev.random_state, sizeof(scan_ev.random_state));
	if (scan_ev.random_state == 0U) {
		scan_ev.random_state = 1U;
	}

	return 0;
}

static int prepare_cb(struct lll_prepare_param *prepare_param)
{
	struct lll_scan *lll = prepare_param->param;
	uint32_t ticks_at_event, ticks_at_start;
	uint32_t remainder_us;
	struct ull_hdr *ull;

	DEBUG_RADIO_START_O(1);

#if defined(CONFIG_BT_CENTRAL)
	/* Check if stopped (on connection establishment race between LLL and
	 * ULL.
	 */
	if (unlikely(lll->conn && lll->conn->central.initiated)) {
		lll_done(NULL);

		DEBUG_RADIO_START_O(0);
		return 0;
	}
#endif /* CONFIG_BT_CENTRAL */

	ticks_at_event = prepare_param->ticks_at_expire;
	ull = HDR_LLL2ULL(lll);
	ticks_at_event += lll_event_offset_get(ull);

	ticks_at_start = ticks_at_event;
	ticks_at_start += HAL_TICKER_US_TO_TICKS(EVENT_OVERHEAD_START_US);

	remainder_us = radio_tmr_start(ticks_at_start, prepare_param->remainder);

	scan_ev.cmd.scan.startTime = radio_tmr_rat_get(remainder_us);
	event_post(lll, false);

	{
		uint32_t ret;

		if (lll->ticks_window) {
			/* start window close timeout */
			ret = ticker_start(TICKER_INSTANCE_ID_CTLR,
					   TICKER_USER_ID_LLL,
					   TICKER_ID_SCAN_STOP,
					   ticks_at_event, lll->ticks_window,
					   TICKER_NULL_PERIOD,
					   TICKER_NULL_REMAINDER,
					   TICKER_NULL_LAZY, TICKER_NULL_SLOT,
					   ticker_stop_cb, lll,
					   ticker_op_start_cb,
					   (void *)__LINE__);
			LL_ASSERT((ret == TICKER_STATUS_SUCCESS) ||
				  (ret == TICKER_STATUS_BUSY));
		}

		ret = lll_prepare_done(lll);
		LL_ASSERT(!ret);
	}

	DEBUG_RADIO_START_O(1);

	return 0;
}

static int resume_prepare_cb(struct lll_prepare_param *p)
{
	struct ull_hdr *ull = HDR_LLL2ULL(p->param);

	p->ticks_at_expire = ticker_ticks_now_get() - lll_event_offset_get(ull);
	p->remainder = 0;
	p->lazy = 0;

	return prepare_cb(p);
}

static int is_abort_cb(void *next, void *curr, lll_prepare_cb_t *resume_cb)
{
	struct lll_scan *lll = curr;

	/* TODO: check prio */
	if (next != curr) {
		/* wrap back after the pre-empter */
		*resume_cb = resume_prepare_cb;

		return -EAGAIN;
	}

	/* Continuous scanning: move to the next channel, the RF command is
	 * restarted when the abort is done.
	 */
	if (++lll->chan == 3U) {
		lll->chan = 0U;
	}

	scan_ev.is_chan_switch = true;
	radio_cmd_abort();

	return 0;
}

static void abort_cb(struct lll_prepare_param *prepare_param, void *param)
{
	/* NOTE: This is not a prepare being cancelled */
	if (!prepare_param) {
		/* Perform event abort here.
		 * After event has been cleanly aborted, clean up resources
		 * and dispatch event done.
		 */
		scan_ev.is_chan_switch = false;
		radio_cmd_abort();
		return;
	}

	/* NOTE: Else clean the top half preparations of the aborted event
	 * currently in preparation pipeline.
	 */
	lll_done(param);
}

static void ticker_stop_cb(uint32_t ticks_at_expire, uint32_t ticks_drift,
			   uint32_t remainder, uint16_t lazy, uint8_t force,
			   void *param)
{
	ARG_UNUSED(ticks_at_expire);
	ARG_UNUSED(ticks_drift);
	ARG_UNUSED(remainder);
	ARG_UNUSED(lazy);
	ARG_UNUSED(force);
	ARG_UNUSED(param);

	/* End of the scan window */
	scan_ev.is_chan_switch = false;
	radio_cmd_abort();
}

static void ticker_op_start_cb(uint32_t status, void *param)
{
	ARG_UNUSED(param);

	LL_ASSERT(status == TICKER_STATUS_SUCCESS);
}

#define RX_CONFIG_SET(par) \
	do { \
		(par)->rxConfig.bAutoFlushIgnored = 1U; \
		(par)->rxConfig.bAutoFlushCrcErr = 1U; \
		(par)->rxConfig.bAutoFlushEmpty = 1U; \
		(par)->rxConfig.bIncludeLenByte = 1U; \
		(par)->rxConfig.bAppendRssi = 1U; \
		(par)->rxConfig.bAppendStatus = 1U; \
		(par)->rxConfig.bAppendTimestamp = 1U; \
	} while (false)

#if defined(CONFIG_BT_CENTRAL)
static void initiator_setup(struct lll_scan *lll, uint32_t start_time)
{
	rfc_CMD_BLE5_INITIATOR_t *cmd = &scan_ev.cmd.init;
	rfc_ble5InitiatorPar_t *par = &scan_ev.par.init;
	struct lll_conn *lll_conn = lll->conn;
	uint8_t *d = scan_ev.lldata;

	/* LLData: AA, CRCInit, WinSize, WinOffset, Interval, Latency,
	 * Timeout, ChM, Hop and SCA. The RF core inserts WinOffset so that the
	 * first connection event is at connectTime plus a number of intervals.
	 */
	memcpy(&d[0], lll_conn->access_addr, 4);
	memcpy(&d[4], lll_conn->crc_init, 3);
	d[7] = 1U;
	sys_put_le16(0U, &d[8]);
	sys_put_le16(lll_conn->interval, &d[10]);
	sys_put_le16(lll_conn->latency, &d[12]);
	sys_put_le16(lll->conn_timeout, &d[14]);
	memcpy(&d[16], lll_conn->data_chan_map, PDU_CHANNEL_MAP_SIZE);
	d[21] = (lll_conn->data_chan_hop & 0x1F) | (lll_clock_sca_local_get() << 5);

	memset(par, 0, sizeof(*par));
	par->pRxQ = &scan_ev.rxq.q;
	RX_CONFIG_SET(par);
	par->initConfig.bUseWhiteList = (IS_ENABLED(CONFIG_BT_CTLR_FILTER_ACCEPT_LIST) &&
					 ((lll->filter_policy & SCAN_FP_FILTER) != 0U)) ? 1U : 0U;
	par->initConfig.bDynamicWinOffset = 1U;
	par->initConfig.deviceAddrType = lll->init_addr_type;
	par->initConfig.peerAddrType = lll->adv_addr_type;
	par->initConfig.bStrictLenFilter = 1U;
	par->initConfig.chSel = IS_ENABLED(CONFIG_BT_CTLR_CHAN_SEL_2) ? 1U : 0U;
	par->randomState = scan_ev.random_state;
	par->backoffCount = 1U;
	par->connectReqLen = CONNECT_IND_LLDATA_SIZE;
	par->pConnectReqData = d;
	par->pDeviceAddress = (void *)lll->init_addr;

	if (IS_ENABLED(CONFIG_BT_CTLR_FILTER_ACCEPT_LIST) && par->initConfig.bUseWhiteList) {
		par->pWhiteList = radio_filter_build(ull_filter_lll_get(true), LLL_FILTER_SIZE);
	} else {
		par->pWhiteList = (void *)lll->adv_addr;
	}

	/* Any phase of the first connection event is accepted */
	par->connectTime = start_time + radio_us_to_rat(CONN_INT_UNIT_US);
	par->timeoutTrigger.triggerType = TRIG_NEVER;
	par->endTrigger.triggerType = TRIG_NEVER;

	cmd->commandNo = CMD_BLE5_INITIATOR;
	cmd->pParams = par;
	cmd->pOutput = &scan_ev.out;
}
#endif /* CONFIG_BT_CENTRAL */

static void scanner_setup(struct lll_scan *lll)
{
	rfc_CMD_BLE5_SCANNER_t *cmd = &scan_ev.cmd.scan;
	rfc_ble5ScannerPar_t *par = &scan_ev.par.scan;

	memset(par, 0, sizeof(*par));
	par->pRxQ = &scan_ev.rxq.q;
	RX_CONFIG_SET(par);
	par->scanConfig.scanFilterPolicy =
		(IS_ENABLED(CONFIG_BT_CTLR_FILTER_ACCEPT_LIST) &&
		 ((lll->filter_policy & SCAN_FP_FILTER) != 0U)) ? 1U : 0U;
	par->scanConfig.bActiveScan = lll->type;
	par->scanConfig.deviceAddrType = lll->init_addr_type;
	par->scanConfig.bStrictLenFilter = 1U;
	par->randomState = scan_ev.random_state;
	par->backoffCount = 1U;
	par->pDeviceAddress = (void *)lll->init_addr;

	if (IS_ENABLED(CONFIG_BT_CTLR_FILTER_ACCEPT_LIST) && par->scanConfig.scanFilterPolicy) {
		par->pWhiteList = radio_filter_build(ull_filter_lll_get(true), LLL_FILTER_SIZE);
	}

	par->timeoutTrigger.triggerType = TRIG_NEVER;
	par->endTrigger.triggerType = TRIG_NEVER;

	cmd->commandNo = CMD_BLE5_SCANNER;
	cmd->pParams = par;
	cmd->pOutput = &scan_ev.out;
}

/* Build and post the radio command of a scan event on the current channel.
 * The RF core sends SCAN_REQ for active scanning with the backoff procedure,
 * and the CONNECT_IND when initiating. The command runs until the window
 * ends or the event is aborted.
 */
static void event_post(struct lll_scan *lll, bool now)
{
	uint32_t start_time = scan_ev.cmd.scan.startTime;
	rfc_CMD_BLE5_SCANNER_t *cmd = &scan_ev.cmd.scan;
	int err;

	radio_rxq_init(&scan_ev.rxq, scan_ev.rx_buf, RX_ENTRY_SIZE, RX_ENTRY_COUNT);
	memset(&scan_ev.out, 0, sizeof(scan_ev.out));
	memset(&scan_ev.cmd, 0, sizeof(scan_ev.cmd));
#if defined(CONFIG_BT_CENTRAL)
	scan_ev.adv.valid = 0U;
#endif /* CONFIG_BT_CENTRAL */

#if defined(CONFIG_BT_CENTRAL)
	if (lll->conn) {
		initiator_setup(lll, now ? radio_rat_now() : start_time);
	} else {
		scanner_setup(lll);
	}
#else /* !CONFIG_BT_CENTRAL */
	scanner_setup(lll);
#endif /* !CONFIG_BT_CENTRAL */

	/* The scanner and initiator commands have the same header */
	cmd->startTime = start_time;
	cmd->startTrigger.triggerType = now ? TRIG_NOW : TRIG_ABSTIME;
	cmd->condition.rule = COND_NEVER;
	cmd->channel = 37U + lll->chan;
	cmd->phyMode.mainMode = 0U;

	scan_ev.is_chan_switch = false;

	err = radio_cmd_post(cmd, radio_cb, lll);
	LL_ASSERT(!err);
}

static void radio_cb(void *param, bool is_done, enum radio_status status)
{
	struct lll_scan *lll = param;
	struct node_rx_pdu *node_rx;

	rx_process(lll);

	if (!is_done) {
		return;
	}

	/* Keep the backoff procedure state across scan events */
	scan_ev.random_state = scan_ev.par.scan.randomState;

#if defined(CONFIG_BT_CENTRAL)
	if (lll->conn && !lll->conn->central.initiated && (status == RADIO_STATUS_DONE) &&
	    ((scan_ev.cmd.init.status == BLE_DONE_CONNECT) ||
	     (scan_ev.cmd.init.status == BLE_DONE_CONNECT_CHSEL0))) {
		(void)connect_report(lll);
	}

	if (lll->conn && lll->conn->central.initiated) {
		goto done;
	}
#endif /* CONFIG_BT_CENTRAL */

	if ((status == RADIO_STATUS_ABORTED) && scan_ev.is_chan_switch) {
		event_post(lll, true);
		return;
	}

#if defined(CONFIG_BT_CENTRAL)
done:
#endif /* CONFIG_BT_CENTRAL */

	/* Scanner stop can expire while here in this ISR.
	 * Deferred attempt to stop can fail as it would have
	 * expired, hence ignore failure.
	 */
	(void)ticker_stop(TICKER_INSTANCE_ID_CTLR, TICKER_USER_ID_LLL,
			  TICKER_ID_SCAN_STOP, NULL, NULL);

	if (++lll->chan == 3U) {
		lll->chan = 0U;
	}

#if defined(CONFIG_BT_CTLR_SCAN_INDICATION)
	node_rx = ull_pdu_rx_alloc_peek(3);
	if (node_rx) {
		ull_pdu_rx_alloc();

		/* TODO: add other info by defining a payload struct */
		node_rx->hdr.type = NODE_RX_TYPE_SCAN_INDICATION;

		ull_rx_put_sched(node_rx->hdr.link, node_rx);
	}
#else /* !CONFIG_BT_CTLR_SCAN_INDICATION */
	ARG_UNUSED(node_rx);
#endif /* !CONFIG_BT_CTLR_SCAN_INDICATION */

	DEBUG_RADIO_CLOSE_O(0);

	lll_done(NULL);
}

static void rx_process(struct lll_scan *lll)
{
	struct radio_rx_pkt pkt;

	while (radio_rxq_peek(&scan_ev.rxq, &pkt)) {
		struct pdu_adv *pdu = (void *)pkt.pdu;

		if (pkt.crc_err || pkt.ignored ||
		    (pkt.len < PDU_AC_LL_HEADER_SIZE) ||
		    (pkt.len != (PDU_AC_LL_HEADER_SIZE + pdu->len))) {
			radio_rxq_release(&scan_ev.rxq, true);
			continue;
		}

#if defined(CONFIG_BT_CENTRAL)
		if (lll->conn) {
			/* When the command ends on a connection, the
			 * CONNECT_IND was sent to the last received connectable
			 * advertising PDU.
			 */
			if ((pdu->type == PDU_ADV_TYPE_ADV_IND) ||
			    (pdu->type == PDU_ADV_TYPE_DIRECT_IND)) {
				memcpy(scan_ev.adv.addr, pkt.pdu + PDU_AC_LL_HEADER_SIZE,
				       BDADDR_SIZE);
				scan_ev.adv.tx_addr = pdu->tx_addr;
				scan_ev.adv.chan_sel = pdu->chan_sel;
				scan_ev.adv.valid = 1U;
			}

			radio_rxq_release(&scan_ev.rxq, true);
			continue;
		}
#endif /* CONFIG_BT_CENTRAL */

		if (scan_report(lll, &pkt) != 0) {
			/* No buffer: keep the entry until the next callback,
			 * the RF core drops packets when the queue is full.
			 */
			break;
		}

		radio_rxq_release(&scan_ev.rxq, true);
	}
}

static int scan_report(struct lll_scan *lll, struct radio_rx_pkt *pkt)
{
	struct node_rx_pdu *node_rx;

	ARG_UNUSED(lll);

	node_rx = ull_pdu_rx_alloc_peek(3);
	if (!node_rx) {
		return -ENOBUFS;
	}
	ull_pdu_rx_alloc();

	/* Prepare the report (adv or scan resp) */
	node_rx->hdr.handle = 0xffff;
	node_rx->hdr.type = NODE_RX_TYPE_REPORT;

	memcpy(node_rx->pdu, pkt->pdu, pkt->len);

	node_rx->rx_ftr.rssi = (-pkt->rssi) & 0x7f;
#if defined(CONFIG_BT_CTLR_PRIVACY)
	node_rx->rx_ftr.rl_idx = FILTER_IDX_NONE;
#endif /* CONFIG_BT_CTLR_PRIVACY */
#if defined(CONFIG_BT_CTLR_EXT_SCAN_FP)
	node_rx->rx_ftr.direct = 0U;
#endif /* CONFIG_BT_CTLR_EXT_SCAN_FP */

	ull_rx_put_sched(node_rx->hdr.link, node_rx);

	return 0;
}

#if defined(CONFIG_BT_CENTRAL)
static int connect_report(struct lll_scan *lll)
{
	struct node_rx_ftr *ftr;
	struct node_rx_pdu *rx;
	struct pdu_adv *ci;
	uint8_t *payload;

	LL_ASSERT(scan_ev.adv.valid);

	if (IS_ENABLED(CONFIG_BT_CTLR_CHAN_SEL_2)) {
		rx = ull_pdu_rx_alloc_peek(4);
	} else {
		rx = ull_pdu_rx_alloc_peek(3);
	}

	if (!rx) {
		/* The RF core already sent the CONNECT_IND, the peer times out
		 * the connection.
		 */
		LL_ASSERT(0);
		return -ENOBUFS;
	}

	/* Stop further LLL radio events */
	lll->conn->central.initiated = 1;

	rx = ull_pdu_rx_alloc();

	rx->hdr.type = NODE_RX_TYPE_CONNECTION;
	rx->hdr.handle = 0xffff;

	/* The CONNECT_IND as sent, with the ChSel bit of the advertising PDU */
	ci = (void *)rx->pdu;
	ci->type = PDU_ADV_TYPE_CONNECT_IND;
	ci->chan_sel = scan_ev.adv.chan_sel;
	ci->tx_addr = lll->init_addr_type;
	ci->rx_addr = scan_ev.adv.tx_addr;
	ci->len = sizeof(struct pdu_adv_connect_ind);

	/* InitA, AdvA, LLData */
	payload = (uint8_t *)ci + offsetof(struct pdu_adv, payload);
	memcpy(&payload[0], lll->init_addr, BDADDR_SIZE);
	memcpy(&payload[BDADDR_SIZE], scan_ev.adv.addr, BDADDR_SIZE);
	memcpy(&payload[BDADDR_SIZE * 2U], scan_ev.lldata, CONNECT_IND_LLDATA_SIZE);

	ftr = &(rx->rx_ftr);
	ftr->param = lll;
	ftr->ticks_anchor = radio_tmr_start_get();
	/* First connection event, set by the RF core */
	ftr->radio_end_us = radio_tmr_us_get(scan_ev.par.init.connectTime);

#if defined(CONFIG_BT_CTLR_PRIVACY)
	ftr->rl_idx = FILTER_IDX_NONE;
#endif /* CONFIG_BT_CTLR_PRIVACY */

	if (IS_ENABLED(CONFIG_BT_CTLR_CHAN_SEL_2)) {
		ftr->extra = ull_pdu_rx_alloc();
	}

	ull_rx_put_sched(rx->hdr.link, rx);

	return 0;
}
#endif /* CONFIG_BT_CENTRAL */
