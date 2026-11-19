/*
 * Copyright (c) 2018-2021 Nordic Semiconductor ASA
 * Copyright (c) 2026 Ayush Singh <ayush@beagleboard.org>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <limits.h>

#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/sys/byteorder.h>
#include <soc.h>

#include "hal/cpu.h"
#include "hal/ccm.h"
#include "hal/radio.h"
#include "hal/ticker.h"

#include "util/util.h"
#include "util/mem.h"
#include "util/memq.h"
#include "util/mfifo.h"

#include "ticker/ticker.h"

#include "pdu_vendor.h"
#include "pdu.h"

#include "lll.h"
#include "lll_vendor.h"
#include "lll_adv_types.h"
#include "lll_adv.h"
#include "lll_adv_pdu.h"
#include "lll_df_types.h"
#include "lll_conn.h"
#include "lll_chan.h"
#include "lll_filter.h"

#include "lll_internal.h"
#include "lll_tim_internal.h"
#include "lll_adv_internal.h"
#include "lll_prof_internal.h"

#include "hal/debug.h"

#include <driverlib/rf_ble_cmd.h>
#include <driverlib/rf_ble_mailbox.h>
#include <driverlib/rf_mailbox.h>

static int init_reset(void);
static int prepare_cb(struct lll_prepare_param *prepare_param);
static int is_abort_cb(void *next, void *curr, lll_prepare_cb_t *resume_cb);
static void abort_cb(struct lll_prepare_param *prepare_param, void *param);
static void radio_cb(void *param, bool is_done, enum radio_status status);
static void event_post(struct lll_adv *lll, bool now);
static void rx_process(struct lll_adv *lll);
#if defined(CONFIG_BT_PERIPHERAL)
static bool connect_ind_check(struct lll_adv *lll, struct pdu_adv *adv, struct pdu_adv *ci);
static int connect_ind_report(struct lll_adv *lll, struct pdu_adv *ci, struct radio_rx_pkt *pkt);
#endif /* CONFIG_BT_PERIPHERAL */
#if defined(CONFIG_BT_CTLR_SCAN_REQ_NOTIFY)
static int scan_req_report(struct pdu_adv *sr, struct radio_rx_pkt *pkt);
#endif /* CONFIG_BT_CTLR_SCAN_REQ_NOTIFY */

/* Up to one radio command per advertising channel */
#define ADV_CHAN_COUNT 3U

/* Received SCAN_REQ and CONNECT_IND PDUs */
#define RX_PDU_SIZE_MAX (PDU_AC_LL_HEADER_SIZE + sizeof(struct pdu_adv_connect_ind) + \
			 BDADDR_SIZE * 2U)
#define RX_ENTRY_SIZE   RADIO_RX_ENTRY_SIZE(RX_PDU_SIZE_MAX)
#define RX_ENTRY_COUNT  4U

/* CONNECT_IND duration on air on the LE 1M PHY: preamble, access address,
 * header, payload and CRC.
 */
#define CONNECT_IND_US ((1U + 4U + PDU_AC_LL_HEADER_SIZE + \
			 sizeof(struct pdu_adv_connect_ind) + BDADDR_SIZE * 2U + 3U) * 8U)

/* Radio commands of the current advertising event; one event runs at a time */
static struct {
	rfc_CMD_BLE5_ADV_t cmd[ADV_CHAN_COUNT];
	rfc_bleAdvPar_t par;
	rfc_bleAdvOutput_t out;
	struct radio_rxq rxq;
	uint8_t rx_buf[RX_ENTRY_SIZE * RX_ENTRY_COUNT] __aligned(4);
	bool is_aborted;
} adv_ev;
#if defined(CONFIG_BT_CTLR_ADV_EXT)
#define PAYLOAD_BASED_FRAG_COUNT \
	DIV_ROUND_UP(CONFIG_BT_CTLR_ADV_DATA_LEN_MAX, \
			 PDU_AC_PAYLOAD_SIZE_MAX)
#define BT_CTLR_ADV_AUX_SET  CONFIG_BT_CTLR_ADV_AUX_SET
#if defined(CONFIG_BT_CTLR_ADV_PERIODIC)
#define BT_CTLR_ADV_SYNC_SET CONFIG_BT_CTLR_ADV_SYNC_SET
#else /* !CONFIG_BT_CTLR_ADV_PERIODIC */
#define BT_CTLR_ADV_SYNC_SET 0
#endif /* !CONFIG_BT_CTLR_ADV_PERIODIC */
#else
#define PAYLOAD_FRAG_COUNT   1
#define BT_CTLR_ADV_AUX_SET  0
#define BT_CTLR_ADV_SYNC_SET 0
#endif

#define PDU_MEM_SIZE       MROUND(PDU_AC_LL_HEADER_SIZE + \
				  PDU_AC_PAYLOAD_SIZE_MAX)
#define PDU_MEM_COUNT_MIN  (BT_CTLR_ADV_SET + \
			    (BT_CTLR_ADV_SET * PAYLOAD_FRAG_COUNT) + \
			    (BT_CTLR_ADV_AUX_SET * PAYLOAD_FRAG_COUNT) + \
			    (BT_CTLR_ADV_SYNC_SET * PAYLOAD_FRAG_COUNT))
#define PDU_MEM_FIFO_COUNT ((BT_CTLR_ADV_SET * PAYLOAD_FRAG_COUNT * 2) + \
			    (CONFIG_BT_CTLR_ADV_DATA_BUF_MAX * \
			     PAYLOAD_FRAG_COUNT))
#define PDU_MEM_COUNT      (PDU_MEM_COUNT_MIN + PDU_MEM_FIFO_COUNT)
#define PDU_POOL_SIZE      (PDU_MEM_SIZE * PDU_MEM_COUNT)

/* Free AD data PDU buffer pool */
static struct {
	void *free;
	uint8_t pool[PDU_POOL_SIZE];
} mem_pdu;

/* FIFO to return stale AD data PDU buffers from LLL to thread context */
static MFIFO_DEFINE(pdu_free, sizeof(void *), PDU_MEM_FIFO_COUNT);

/* Semaphore to wakeup thread waiting for free AD data PDU buffers */
static struct k_sem sem_pdu_free;

int lll_adv_init(void)
{
	int err;

	err = init_reset();
	if (err) {
		return err;
	}

	return 0;
}

int lll_adv_reset(void)
{
	int err;

	err = init_reset();
	if (err) {
		return err;
	}

	return 0;
}

int lll_adv_data_init(struct lll_adv_pdu *pdu)
{
	struct pdu_adv *p;

	p = mem_acquire(&mem_pdu.free);
	if (!p) {
		return -ENOMEM;
	}

	p->len = 0U;
	pdu->pdu[0] = (void *)p;

	return 0;
}

int lll_adv_data_reset(struct lll_adv_pdu *pdu)
{
	/* NOTE: this function is used on HCI reset to mem-zero the structure
	 *       members that otherwise was zero-ed by the architecture
	 *       startup code that zero-ed the .bss section.
	 *       pdu[0] element in the array is not initialized as subsequent
	 *       call to lll_adv_data_init will allocate a PDU buffer and
	 *       assign that.
	 */

	pdu->first = 0U;
	pdu->last = 0U;
	pdu->pdu[1] = NULL;

	return 0;
}

int lll_adv_data_release(struct lll_adv_pdu *pdu)
{
	uint8_t last;
	void *p;

	last = pdu->last;
	p = pdu->pdu[last];
	pdu->pdu[last] = NULL;
	mem_release(p, &mem_pdu.free);

	last++;
	if (last == DOUBLE_BUFFER_SIZE) {
		last = 0U;
	}
	p = pdu->pdu[last];
	if (p) {
		pdu->pdu[last] = NULL;
		mem_release(p, &mem_pdu.free);
	}

	return 0;
}

struct pdu_adv *lll_adv_pdu_alloc(struct lll_adv_pdu *pdu, uint8_t *idx)
{
	uint8_t first, last;
	struct pdu_adv *p;
	int err;

	first = pdu->first;
	last = pdu->last;
	if (first == last) {
		last++;
		if (last == DOUBLE_BUFFER_SIZE) {
			last = 0U;
		}
	} else {
		uint8_t first_latest;

		pdu->last = first;
		/* NOTE: Ensure that data is synchronized so that an ISR
		 *        vectored, after pdu->last has been updated, does
		 *        access the latest value.
		 */
		cpu_dmb();
		first_latest = pdu->first;
		if (first_latest != first) {
			last++;
			if (last == DOUBLE_BUFFER_SIZE) {
				last = 0U;
			}
		}
	}

	*idx = last;

	p = (void *)pdu->pdu[last];
	if (p) {
		return p;
	}

	p = MFIFO_DEQUEUE_PEEK(pdu_free);
	if (p) {
		err = k_sem_take(&sem_pdu_free, K_NO_WAIT);
		LL_ASSERT(!err);

		MFIFO_DEQUEUE(pdu_free);
		pdu->pdu[last] = (void *)p;

		return p;
	}

	p = mem_acquire(&mem_pdu.free);
	if (p) {
		pdu->pdu[last] = (void *)p;

		return p;
	}

	err = k_sem_take(&sem_pdu_free, K_FOREVER);
	LL_ASSERT(!err);

	p = MFIFO_DEQUEUE(pdu_free);
	LL_ASSERT(p);

	pdu->pdu[last] = (void *)p;

	return p;
}

struct pdu_adv *lll_adv_pdu_latest_get(struct lll_adv_pdu *pdu,
				       uint8_t *is_modified)
{
	uint8_t first;

	first = pdu->first;
	if (first != pdu->last) {
		uint8_t free_idx;
		uint8_t pdu_idx;
		void *p;

		if (!MFIFO_ENQUEUE_IDX_GET(pdu_free, &free_idx)) {
			return NULL;
		}

		pdu_idx = first;

		first += 1U;
		if (first == DOUBLE_BUFFER_SIZE) {
			first = 0U;
		}
		pdu->first = first;
		*is_modified = 1U;

		p = pdu->pdu[pdu_idx];
		pdu->pdu[pdu_idx] = NULL;

		MFIFO_BY_IDX_ENQUEUE(pdu_free, free_idx, p);
		k_sem_give(&sem_pdu_free);
	}

	return (void *)pdu->pdu[first];
}

void lll_adv_prepare(void *param)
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
	/* Initialize AC PDU pool */
	mem_init(mem_pdu.pool, PDU_MEM_SIZE,
		 (sizeof(mem_pdu.pool) / PDU_MEM_SIZE), &mem_pdu.free);

	/* Initialize AC PDU free buffer return queue */
	MFIFO_INIT(pdu_free);

	/* Initialize semaphore for ticker API blocking wait */
	k_sem_init(&sem_pdu_free, 0, PDU_MEM_FIFO_COUNT);

	return 0;
}

static int prepare_cb(struct lll_prepare_param *prepare_param)
{
	struct lll_adv *lll = prepare_param->param;
	uint32_t ticks_at_event, ticks_at_start;
	uint32_t remainder_us;
	struct ull_hdr *ull;

	DEBUG_RADIO_START_A(1);

#if defined(CONFIG_BT_PERIPHERAL)
	/* Check if stopped (on connection establishment race between LLL and
	 * ULL.
	 */
	if (unlikely(lll->conn && lll->conn->periph.initiated)) {
		lll_done(NULL);

		DEBUG_RADIO_START_A(0);
		return 0;
	}
#endif /* CONFIG_BT_PERIPHERAL */

	ticks_at_event = prepare_param->ticks_at_expire;
	ull = HDR_LLL2ULL(lll);
	ticks_at_event += lll_event_offset_get(ull);

	ticks_at_start = ticks_at_event;
	ticks_at_start += HAL_TICKER_US_TO_TICKS(EVENT_OVERHEAD_START_US);

	remainder_us = radio_tmr_start(ticks_at_start, prepare_param->remainder);

	adv_ev.cmd[0].startTime = radio_tmr_rat_get(remainder_us);
	event_post(lll, false);

	{
		uint32_t ret;

		ret = lll_prepare_done(lll);
		LL_ASSERT(!ret);
	}

	DEBUG_RADIO_START_A(1);

	return 0;
}

#if defined(CONFIG_BT_PERIPHERAL)
static int resume_prepare_cb(struct lll_prepare_param *p)
{
	struct ull_hdr *ull = HDR_LLL2ULL(p->param);

	p->ticks_at_expire = ticker_ticks_now_get() - lll_event_offset_get(ull);
	p->remainder = 0;
	p->lazy = 0;

	return prepare_cb(p);
}
#endif /* CONFIG_BT_PERIPHERAL */

static int is_abort_cb(void *next, void *curr, lll_prepare_cb_t *resume_cb)
{
#if defined(CONFIG_BT_PERIPHERAL)
	struct lll_adv *lll = curr;
	struct pdu_adv *pdu;
#endif /* CONFIG_BT_PERIPHERAL */

	/* TODO: prio check */
	if (next != curr) {
		if (0) {
#if defined(CONFIG_BT_PERIPHERAL)
		} else if (lll->is_hdcd) {
			/* wrap back after the pre-empter */
			*resume_cb = resume_prepare_cb;

			return -EAGAIN;
#endif /* CONFIG_BT_PERIPHERAL */
		} else {
			return -ECANCELED;
		}
	}

#if defined(CONFIG_BT_PERIPHERAL)
	pdu = lll_adv_data_curr_get(lll);
	if (pdu->type == PDU_ADV_TYPE_DIRECT_IND) {
		return 0;
	}
#endif /* CONFIG_BT_PERIPHERAL */

	return -ECANCELED;
}

static void abort_cb(struct lll_prepare_param *prepare_param, void *param)
{
	/* NOTE: This is not a prepare being cancelled */
	if (!prepare_param) {
		/* Perform event abort here.
		 * After event has been cleanly aborted, clean up resources
		 * and dispatch event done.
		 */
		adv_ev.is_aborted = true;
		radio_cmd_abort();
		return;
	}

	/* NOTE: Else clean the top half preparations of the aborted event
	 * currently in preparation pipeline.
	 */
	lll_done(param);
}

static uint8_t *pdu_payload_get(struct pdu_adv *pdu)
{
	return (uint8_t *)pdu + offsetof(struct pdu_adv, payload);
}

static uint16_t cmd_no_get(uint8_t pdu_type)
{
	switch (pdu_type) {
	case PDU_ADV_TYPE_ADV_IND:
		return CMD_BLE5_ADV;
	case PDU_ADV_TYPE_DIRECT_IND:
		return CMD_BLE5_ADV_DIR;
	case PDU_ADV_TYPE_SCAN_IND:
		return CMD_BLE5_ADV_SCAN;
	case PDU_ADV_TYPE_NONCONN_IND:
	default:
		return CMD_BLE5_ADV_NC;
	}
}

/* Build and post the radio commands of an advertising event, one per
 * channel in the channel map. The RF core sends the advertising PDU, answers
 * SCAN_REQ with SCAN_RSP and ends the chain when it accepts a CONNECT_IND.
 */
static void event_post(struct lll_adv *lll, bool now)
{
	rfc_bleAdvPar_t *par = &adv_ev.par;
	struct pdu_adv *scan_pdu;
	struct pdu_adv *pdu;
	uint8_t upd = 0U;
	uint8_t chan_map;
	uint8_t n = 0U;
	int err;

	pdu = lll_adv_data_latest_get(lll, &upd);
	LL_ASSERT(pdu);
	scan_pdu = lll_adv_scan_rsp_latest_get(lll, &upd);
	LL_ASSERT(scan_pdu);

	radio_rxq_init(&adv_ev.rxq, adv_ev.rx_buf, RX_ENTRY_SIZE, RX_ENTRY_COUNT);

	memset(par, 0, sizeof(*par));
	par->pRxQ = &adv_ev.rxq.q;
	par->rxConfig.bAutoFlushIgnored = 1U;
	par->rxConfig.bAutoFlushCrcErr = 1U;
	par->rxConfig.bAutoFlushEmpty = 1U;
	par->rxConfig.bIncludeLenByte = 1U;
	par->rxConfig.bAppendRssi = 1U;
	par->rxConfig.bAppendStatus = 1U;
	par->rxConfig.bAppendTimestamp = 1U;
	par->advConfig.deviceAddrType = pdu->tx_addr;
	par->advConfig.bStrictLenFilter = 1U;
	par->advConfig.chSel = pdu->chan_sel;

	if (pdu->type == PDU_ADV_TYPE_DIRECT_IND) {
		par->advConfig.peerAddrType = pdu->rx_addr;
		/* The PDU buffer is word aligned, the addresses half-word
		 * aligned: AdvA, then TargetA.
		 */
		par->pDeviceAddress = (void *)pdu_payload_get(pdu);
		par->pWhiteList = (void *)(pdu_payload_get(pdu) + BDADDR_SIZE);
	} else {
		par->advLen = pdu->len - BDADDR_SIZE;
		par->pAdvData = pdu_payload_get(pdu) + BDADDR_SIZE;
		par->pDeviceAddress = (void *)pdu_payload_get(pdu);

		if (IS_ENABLED(CONFIG_BT_CTLR_FILTER_ACCEPT_LIST) &&
		    (lll->filter_policy != 0U)) {
			struct lll_filter *fal = ull_filter_lll_get(true);

			par->advConfig.advFilterPolicy = lll->filter_policy;
			par->pWhiteList = radio_filter_build(fal, LLL_FILTER_SIZE);
		}
	}

	par->scanRspLen = scan_pdu->len - BDADDR_SIZE;
	par->pScanRspData = pdu_payload_get(scan_pdu) + BDADDR_SIZE;
	par->endTrigger.triggerType = TRIG_NEVER;

	memset(&adv_ev.out, 0, sizeof(adv_ev.out));

	chan_map = lll->chan_map;
	while (chan_map != 0U) {
		rfc_CMD_BLE5_ADV_t *cmd = &adv_ev.cmd[n];
		uint32_t start_time = cmd->startTime;
		uint8_t chan = find_lsb_set(chan_map);

		chan_map &= (chan_map - 1U);

		memset(cmd, 0, sizeof(*cmd));
		cmd->commandNo = cmd_no_get(pdu->type);
		cmd->channel = 36U + chan;
		cmd->phyMode.mainMode = 0U;
		cmd->pParams = par;
		cmd->pOutput = &adv_ev.out;
		cmd->condition.rule = COND_STOP_ON_FALSE;

		if (n == 0U) {
			cmd->startTime = start_time;
			cmd->startTrigger.triggerType = now ? TRIG_NOW : TRIG_ABSTIME;
		} else {
			cmd->startTrigger.triggerType = TRIG_NOW;
			adv_ev.cmd[n - 1U].pNextOp = (rfc_radioOp_t *)cmd;
		}

		n++;
	}

	LL_ASSERT(n != 0U);
	adv_ev.cmd[n - 1U].condition.rule = COND_NEVER;

	adv_ev.is_aborted = false;

	err = radio_cmd_post(&adv_ev.cmd[0], radio_cb, lll);
	LL_ASSERT(!err);
}

static void radio_cb(void *param, bool is_done, enum radio_status status)
{
	struct lll_adv *lll = param;

	rx_process(lll);

	if (!is_done) {
		return;
	}

	DEBUG_RADIO_CLOSE_A(0);

#if defined(CONFIG_BT_PERIPHERAL)
	/* High duty cycle directed advertising continues until aborted, a
	 * connection is established, or the ULL stops it.
	 */
	if ((status == RADIO_STATUS_DONE) && !adv_ev.is_aborted && lll->is_hdcd &&
	    !(lll->conn && lll->conn->periph.initiated)) {
		event_post(lll, true);
		return;
	}
#endif /* CONFIG_BT_PERIPHERAL */

#if defined(CONFIG_BT_CTLR_ADV_INDICATION)
	if (status == RADIO_STATUS_DONE) {
		struct node_rx_pdu *node_rx;

		node_rx = ull_pdu_rx_alloc_peek(3);
		if (node_rx) {
			ull_pdu_rx_alloc();

			/* TODO: add other info by defining a payload struct */
			node_rx->hdr.type = NODE_RX_TYPE_ADV_INDICATION;

			ull_rx_put_sched(node_rx->hdr.link, node_rx);
		}
	}
#else /* !CONFIG_BT_CTLR_ADV_INDICATION */
	ARG_UNUSED(status);
#endif /* !CONFIG_BT_CTLR_ADV_INDICATION */

	lll_done(NULL);
}

static void rx_process(struct lll_adv *lll)
{
	struct radio_rx_pkt pkt;

	while (radio_rxq_peek(&adv_ev.rxq, &pkt)) {
		struct pdu_adv *pdu_rx = (void *)pkt.pdu;

		ARG_UNUSED(pdu_rx);

		if (pkt.crc_err || pkt.ignored) {
			radio_rxq_release(&adv_ev.rxq, true);
			continue;
		}

		if (0) {
#if defined(CONFIG_BT_PERIPHERAL)
		} else if ((pdu_rx->type == PDU_ADV_TYPE_CONNECT_IND) &&
			   (pdu_rx->len == sizeof(struct pdu_adv_connect_ind)) &&
			   lll->conn && !lll->conn->periph.initiated &&
			   connect_ind_check(lll, lll_adv_data_curr_get(lll), pdu_rx)) {
			if (connect_ind_report(lll, pdu_rx, &pkt) != 0) {
				/* No buffer, the RF core already accepted the
				 * CONNECT_IND; the peer times out the connection.
				 */
				LL_ASSERT(0);
			}
#endif /* CONFIG_BT_PERIPHERAL */
#if defined(CONFIG_BT_CTLR_SCAN_REQ_NOTIFY)
		} else if ((pdu_rx->type == PDU_ADV_TYPE_SCAN_REQ) &&
			   (pdu_rx->len == sizeof(struct pdu_adv_scan_req)) &&
			   lll->scan_req_notify) {
			(void)scan_req_report(pdu_rx, &pkt);
#endif /* CONFIG_BT_CTLR_SCAN_REQ_NOTIFY */
		}

		radio_rxq_release(&adv_ev.rxq, true);
	}
}

#if defined(CONFIG_BT_PERIPHERAL)
static bool connect_ind_check(struct lll_adv *lll, struct pdu_adv *adv, struct pdu_adv *ci)
{
	ARG_UNUSED(lll);

	/* The RF core applied the filter policy and checked AdvA, and TargetA
	 * for directed advertising.
	 */
	return adv->tx_addr == ci->rx_addr;
}

static int connect_ind_report(struct lll_adv *lll, struct pdu_adv *ci, struct radio_rx_pkt *pkt)
{
	struct node_rx_ftr *ftr;
	struct node_rx_pdu *rx;

	if (IS_ENABLED(CONFIG_BT_CTLR_CHAN_SEL_2)) {
		rx = ull_pdu_rx_alloc_peek(4);
	} else {
		rx = ull_pdu_rx_alloc_peek(3);
	}

	if (!rx) {
		return -ENOBUFS;
	}

#if defined(CONFIG_BT_CTLR_CONN_RSSI)
	lll->conn->rssi_latest = -pkt->rssi;
#endif /* CONFIG_BT_CTLR_CONN_RSSI */

	/* Stop further LLL radio events */
	lll->conn->periph.initiated = 1;

	rx = ull_pdu_rx_alloc();

	rx->hdr.type = NODE_RX_TYPE_CONNECTION;
	rx->hdr.handle = 0xffff;

	memcpy(rx->pdu, ci, (offsetof(struct pdu_adv, connect_ind) +
			     sizeof(struct pdu_adv_connect_ind)));

	ftr = &(rx->rx_ftr);
	ftr->param = lll;
	ftr->ticks_anchor = radio_tmr_start_get();
	ftr->radio_end_us = radio_tmr_us_get(pkt->timestamp) + RADIO_RX_TS_TO_START_US +
			    CONNECT_IND_US;

#if defined(CONFIG_BT_CTLR_PRIVACY)
	ftr->rl_idx = FILTER_IDX_NONE;
#endif /* CONFIG_BT_CTLR_PRIVACY */

	if (IS_ENABLED(CONFIG_BT_CTLR_CHAN_SEL_2)) {
		ftr->extra = ull_pdu_rx_alloc();
	}

	ull_rx_put_sched(rx->hdr.link, rx);

	return 0;
}
#endif /* CONFIG_BT_PERIPHERAL */

#if defined(CONFIG_BT_CTLR_SCAN_REQ_NOTIFY)
static int scan_req_report(struct pdu_adv *sr, struct radio_rx_pkt *pkt)
{
	struct node_rx_pdu *node_rx;
	struct pdu_adv *pdu_adv;
	uint8_t pdu_len;

	node_rx = ull_pdu_rx_alloc_peek(3);
	if (!node_rx) {
		return -ENOBUFS;
	}
	ull_pdu_rx_alloc();

	/* Prepare the report (scan req) */
	node_rx->hdr.type = NODE_RX_TYPE_SCAN_REQ;
	node_rx->hdr.handle = 0xffff;

	pdu_adv = (void *)node_rx->pdu;
	pdu_len = offsetof(struct pdu_adv, payload) + sr->len;
	memcpy(pdu_adv, sr, pdu_len);

	node_rx->rx_ftr.rssi = (-pkt->rssi) & 0x7f;

	ull_rx_put_sched(node_rx->hdr.link, node_rx);

	return 0;
}
#endif /* CONFIG_BT_CTLR_SCAN_REQ_NOTIFY */
