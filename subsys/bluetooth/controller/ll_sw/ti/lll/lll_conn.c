/*
 * Copyright (c) 2018-2019 Nordic Semiconductor ASA
 * Copyright (c) 2026 Ayush Singh <ayush@beagleboard.org>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include <zephyr/toolchain.h>
#include <soc.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include "hal/cpu.h"
#include "hal/ccm.h"
#include "hal/radio.h"

#include "util/util.h"
#include "util/mem.h"
#include "util/memq.h"
#include "util/mfifo.h"

#include "pdu_vendor.h"
#include "pdu.h"

#include "ll_feat.h"

#include "lll.h"
#include "lll_df_types.h"
#include "lll_conn.h"

#include "lll_internal.h"
#include "lll_tim_internal.h"
#include "lll_prof_internal.h"
#include "lll_conn_ti.h"

#include "hal/cc13xx_cc26xx/ccm.h"

#include "hal/debug.h"

#include <driverlib/rf_ble_cmd.h>
#include <driverlib/rf_ble_mailbox.h>
#include <driverlib/rf_data_entry.h>
#include <driverlib/rf_mailbox.h>

#define PDU_RX_OCTETS_MAX LL_LENGTH_OCTETS_RX_MAX
#define PDU_TX_OCTETS_MAX LL_LENGTH_OCTETS_TX_MAX

#if defined(CONFIG_BT_CTLR_LE_ENC)
#define MIC_SIZE PDU_MIC_SIZE
#else /* !CONFIG_BT_CTLR_LE_ENC */
#define MIC_SIZE 0U
#endif /* !CONFIG_BT_CTLR_LE_ENC */

/* Received data channel PDUs, header, payload and MIC */
#define RX_ENTRY_SIZE  RADIO_RX_ENTRY_SIZE(PDU_DC_LL_HEADER_SIZE + PDU_RX_OCTETS_MAX + MIC_SIZE)
#define RX_ENTRY_COUNT 4U

/* Transmitted data channel PDUs: the LLID byte, the payload and the MIC */
#define TX_ENTRY_SIZE  ROUND_UP(offsetof(rfc_dataEntryGeneral_t, data) + 1U + \
				PDU_TX_OCTETS_MAX + MIC_SIZE, 4U)
#define TX_ENTRY_COUNT 4U

/* Initial sequence number status of a connection: lastRxSn, lastTxSn and
 * bFirstPkt set.
 */
#define SEQ_STAT_INIT (BIT(0) | BIT(1) | BIT(3))

static int init_reset(void);
static void radio_cb(void *param, bool is_done, enum radio_status status);
static void rx_process(struct lll_conn *lll);
static void tx_build(struct lll_conn *lll);
static void tx_ack(struct lll_conn *lll);

/* RF core state kept across connection events, by connection handle */
static struct {
	uint8_t access_addr[4];
	uint8_t seq_stat;
} conn_ctx[CONFIG_BT_MAX_CONN];

/* Radio command of the current connection event; one event runs at a time */
static struct {
	union {
		rfc_CMD_BLE5_MASTER_t master;
		rfc_CMD_BLE5_SLAVE_t slave;
	} cmd;
	union {
		rfc_ble5MasterPar_t master;
		rfc_ble5SlavePar_t slave;
	} par;
	rfc_bleMasterSlaveOutput_t out;
	struct radio_rxq rxq;
	uint8_t rx_buf[RX_ENTRY_SIZE * RX_ENTRY_COUNT] __aligned(4);
	dataQueue_t txq;
	uint8_t tx_buf[TX_ENTRY_SIZE * TX_ENTRY_COUNT] __aligned(4);
	struct {
		memq_link_t *link;
		uint16_t offset_end;
		bool is_last;
		bool is_enc;
	} tx_map[TX_ENTRY_COUNT];
	uint8_t tx_count;
	uint8_t tx_acked;
	uint32_t rx_ready_us;
	bool is_periph;
	bool is_aborted;
#if defined(CONFIG_BT_CTLR_LE_ENC)
	uint8_t mic_state;
#endif /* CONFIG_BT_CTLR_LE_ENC */
} conn_ev;

int lll_conn_init(void)
{
	int err;

	err = init_reset();
	if (err) {
		return err;
	}

	return 0;
}

int lll_conn_reset(void)
{
	int err;

	err = init_reset();
	if (err) {
		return err;
	}

	return 0;
}

void lll_conn_prepare_reset(void)
{
}

void lll_conn_flush(uint16_t handle, struct lll_conn *lll)
{
	/* Nothing to be flushed */
}

static void done_extra_aborted(void)
{
	struct event_done_extra *e;

	/* Extra done event, to check supervision timeout */
	e = ull_event_done_extra_get();
	LL_ASSERT(e);

	e->type = EVENT_DONE_EXTRA_TYPE_CONN;
	e->trx_cnt = 0U;
	e->crc_valid = 0U;
	e->is_aborted = 1U;
#if defined(CONFIG_BT_CTLR_LE_ENC)
	e->mic_state = LLL_CONN_MIC_NONE;
#endif /* CONFIG_BT_CTLR_LE_ENC */
}

void lll_conn_abort_cb(struct lll_prepare_param *prepare_param, void *param)
{
	struct lll_conn *lll;

	/* NOTE: This is not a prepare being cancelled */
	if (!prepare_param) {
		/* Perform event abort here.
		 * After event has been cleanly aborted, clean up resources
		 * and dispatch event done.
		 */
		conn_ev.is_aborted = true;
		radio_cmd_abort();
		return;
	}

	/* NOTE: Else clean the top half preparations of the aborted event
	 * currently in preparation pipeline.
	 */

	/* Accumulate the latency as event is aborted while being in pipeline */
	lll = prepare_param->param;
	lll->lazy_prepare = prepare_param->lazy;
	lll->latency_prepare += (lll->lazy_prepare + 1U);

#if defined(CONFIG_BT_PERIPHERAL)
	if (lll->role == BT_HCI_ROLE_PERIPHERAL) {
		/* Accumulate window widening */
		lll->periph.window_widening_prepare_us += lll->periph.window_widening_periodic_us *
							  (prepare_param->lazy + 1);
		if (lll->periph.window_widening_prepare_us > lll->periph.window_widening_max_us) {
			lll->periph.window_widening_prepare_us = lll->periph.window_widening_max_us;
		}
	}
#endif /* CONFIG_BT_PERIPHERAL */

	done_extra_aborted();

	lll_done(param);
}

void lll_conn_early_abort(struct lll_conn *lll)
{
	ARG_UNUSED(lll);

	lll_done(NULL);
}

static int init_reset(void)
{
	memset(conn_ctx, 0, sizeof(conn_ctx));

	return 0;
}

static uint8_t rx_entries_get(void)
{
	uint8_t n = 0U;

	/* Keep two RX nodes for the empty packet and internal control
	 * enqueue, the RF core NACKs packets that do not fit.
	 */
	while ((n < RX_ENTRY_COUNT) && (ull_pdu_rx_alloc_peek(3U + n) != NULL)) {
		n++;
	}

	return n;
}

/* Largest received PDU payload, including the MIC when encrypted */
static uint8_t rx_octets_max_get(struct lll_conn *lll)
{
#if defined(CONFIG_BT_CTLR_LE_ENC)
	if (lll->enc_rx) {
		return PDU_RX_OCTETS_MAX + PDU_MIC_SIZE;
	}
#else /* !CONFIG_BT_CTLR_LE_ENC */
	ARG_UNUSED(lll);
#endif /* !CONFIG_BT_CTLR_LE_ENC */

	return PDU_RX_OCTETS_MAX;
}

static uint8_t phy_mode_get(uint8_t phy)
{
	switch (phy) {
	case PHY_2M:
		return 1U;
	case PHY_CODED:
		return 2U;
	case PHY_1M:
	default:
		return 0U;
	}
}

void lll_conn_event_post(struct lll_conn *lll, uint8_t chan, uint32_t start_rat,
			 uint32_t rx_ready_us, uint32_t timeout_rat, uint32_t end_rat)
{
	rfc_ble5MasterPar_t *par = &conn_ev.par.master;
	rfc_CMD_BLE5_MASTER_t *cmd = &conn_ev.cmd.master;
	uint8_t n;
	int err;

	LL_ASSERT(lll->handle < CONFIG_BT_MAX_CONN);

	/* New connection on this handle: initial sequence number status */
	if (memcmp(conn_ctx[lll->handle].access_addr, lll->access_addr,
		   sizeof(lll->access_addr)) != 0) {
		memcpy(conn_ctx[lll->handle].access_addr, lll->access_addr,
		       sizeof(lll->access_addr));
		conn_ctx[lll->handle].seq_stat = SEQ_STAT_INIT;
	}

	conn_ev.is_periph = (lll->role != 0U);
	conn_ev.rx_ready_us = rx_ready_us;
	conn_ev.is_aborted = false;
#if defined(CONFIG_BT_CTLR_LE_ENC)
	conn_ev.mic_state = LLL_CONN_MIC_NONE;
#endif /* CONFIG_BT_CTLR_LE_ENC */

	n = rx_entries_get();
	radio_rxq_init(&conn_ev.rxq, conn_ev.rx_buf, RX_ENTRY_SIZE, n);
	tx_build(lll);

	memset(&conn_ev.out, 0, sizeof(conn_ev.out));
	memset(&conn_ev.cmd, 0, sizeof(conn_ev.cmd));
	memset(&conn_ev.par, 0, sizeof(conn_ev.par));

	/* The master and slave parameters have the same layout up to the
	 * timeout trigger of the slave.
	 */
	par->pRxQ = &conn_ev.rxq.q;
	par->pTxQ = &conn_ev.txq;
	par->rxConfig.bAutoFlushIgnored = 1U;
	par->rxConfig.bAutoFlushCrcErr = 1U;
	par->rxConfig.bAutoFlushEmpty = 1U;
	par->rxConfig.bIncludeLenByte = 1U;
	par->rxConfig.bAppendRssi = 1U;
	par->rxConfig.bAppendStatus = 1U;
	par->rxConfig.bAppendTimestamp = 1U;
	memcpy(&par->seqStat, &conn_ctx[lll->handle].seq_stat, sizeof(par->seqStat));
	par->accessAddress = sys_get_le32(lll->access_addr);
	par->crcInit0 = lll->crc_init[0];
	par->crcInit1 = lll->crc_init[1];
	par->crcInit2 = lll->crc_init[2];

	if (conn_ev.is_periph) {
		rfc_ble5SlavePar_t *spar = &conn_ev.par.slave;

		spar->timeoutTrigger.triggerType = TRIG_ABSTIME;
		spar->timeoutTime = timeout_rat;
		spar->maxRxPktLen = rx_octets_max_get(lll);
		spar->endTrigger.triggerType = TRIG_ABSTIME;
		spar->endTime = end_rat;

		cmd->commandNo = CMD_BLE5_SLAVE;
	} else {
		par->endTrigger.triggerType = TRIG_ABSTIME;
		par->endTime = end_rat;
		par->maxRxPktLen = rx_octets_max_get(lll);

		cmd->commandNo = CMD_BLE5_MASTER;
	}

	/* The master and slave commands have the same layout */
	cmd->startTime = start_rat;
	cmd->startTrigger.triggerType = TRIG_ABSTIME;
	cmd->condition.rule = COND_NEVER;
	cmd->channel = chan;
#if defined(CONFIG_BT_CTLR_PHY)
	cmd->phyMode.mainMode = phy_mode_get(lll->phy_tx);
#else /* !CONFIG_BT_CTLR_PHY */
	cmd->phyMode.mainMode = phy_mode_get(PHY_1M);
#endif /* !CONFIG_BT_CTLR_PHY */
	cmd->pParams = (void *)par;
	cmd->pOutput = &conn_ev.out;

	err = radio_cmd_post(cmd, radio_cb, lll);
	LL_ASSERT(!err);
}

/* Copy a TX payload after the LLID byte in data, encrypted with the given
 * packet counter if encryption is on. Returns true if encrypted.
 */
static bool tx_payload_set(struct lll_conn *lll, uint64_t counter, uint8_t *data,
			   const uint8_t *payload, uint16_t len)
{
#if defined(CONFIG_BT_CTLR_LE_ENC)
	if (lll->enc_tx && (len != 0U)) {
		hal_ccm_encrypt(&lll->ccm_tx, counter, data[0], payload, &data[1], len);

		return true;
	}
#else /* !CONFIG_BT_CTLR_LE_ENC */
	ARG_UNUSED(lll);
	ARG_UNUSED(counter);
#endif /* !CONFIG_BT_CTLR_LE_ENC */

	memcpy(&data[1], payload, len);

	return false;
}

/* Fill the TX queue from the connection's TX node queue, fragmenting PDUs
 * longer than the maximum TX octets. The first entry is the fragment that
 * was sent but not acknowledged in the last event, if any: the TX queue
 * starts the same way as at the end of the last event.
 */
static void tx_build(struct lll_conn *lll)
{
	uint16_t max_tx_octets = ull_conn_lll_max_tx_octets_get(lll);
	uint8_t n_max = TX_ENTRY_COUNT;
	uint8_t *prev = NULL;
	memq_link_t *link;
	uint64_t counter;
	uint16_t offset;
	uint8_t n = 0U;

	conn_ev.txq.pCurrEntry = NULL;
	conn_ev.txq.pLastEntry = NULL;

	offset = lll->packet_tx_head_offset;
	link = lll->memq_tx.head;

#if defined(CONFIG_BT_CTLR_LE_ENC)
	counter = lll->ccm_tx.counter;
#else /* !CONFIG_BT_CTLR_LE_ENC */
	counter = 0U;
#endif /* !CONFIG_BT_CTLR_LE_ENC */

	/* An LL control PDU is sent in an event of its own: the encryption
	 * state can change with it, and the TX entries are prepared before the
	 * event.
	 */
	if ((link != lll->memq_tx.tail) &&
	    (((struct pdu_data *)((struct node_tx *)link->mem)->pdu)->ll_id ==
	     PDU_DATA_LLID_CTRL)) {
		n_max = 1U;
	}

	while ((link != lll->memq_tx.tail) && (n < n_max)) {
		struct node_tx *tx = link->mem;
		struct pdu_data *p = (void *)tx->pdu;
		uint16_t pdu_len = p->len;

		if ((link == lll->memq_tx.head) && lll->packet_tx_head_len) {
			pdu_len = lll->packet_tx_head_len;
		}

		do {
			rfc_dataEntryGeneral_t *e = (void *)&conn_ev.tx_buf[n * TX_ENTRY_SIZE];
			uint8_t *data = (uint8_t *)e + offsetof(rfc_dataEntryGeneral_t, data);
			uint16_t len = MIN(pdu_len - offset, max_tx_octets);

			e->pNextEntry = NULL;
			e->status = DATA_ENTRY_PENDING;
			e->config.type = DATA_ENTRY_TYPE_GEN;
			e->config.lenSz = 0U;
			e->config.irqIntv = 0U;
			e->length = 1U + len;

			data[0] = (offset != 0U) ? PDU_DATA_LLID_DATA_CONTINUE : p->ll_id;
			conn_ev.tx_map[n].is_enc =
				tx_payload_set(lll, counter, data,
					       (uint8_t *)p + offsetof(struct pdu_data, lldata) +
					       offset, len);
			if (conn_ev.tx_map[n].is_enc) {
				e->length += MIC_SIZE;
				counter++;
			}

			offset += len;
			conn_ev.tx_map[n].link = link;
			conn_ev.tx_map[n].offset_end = offset;
			conn_ev.tx_map[n].is_last = (offset >= pdu_len);

			if (prev != NULL) {
				((rfc_dataEntryGeneral_t *)prev)->pNextEntry = (uint8_t *)e;
			} else {
				conn_ev.txq.pCurrEntry = (uint8_t *)e;
			}
			conn_ev.txq.pLastEntry = (uint8_t *)e;
			prev = (uint8_t *)e;
			n++;
		} while ((offset < pdu_len) && (n < n_max));

		offset = 0U;
		link = link->next;
	}

	conn_ev.tx_count = n;
	conn_ev.tx_acked = 0U;
}

/* Release acknowledged TX nodes to the ULL. The RF core finishes TX entries
 * in order as they are acknowledged.
 */
static void tx_ack(struct lll_conn *lll)
{
	for (; conn_ev.tx_acked < conn_ev.tx_count; conn_ev.tx_acked++) {
		uint8_t i = conn_ev.tx_acked;
		rfc_dataEntryGeneral_t *e = (void *)&conn_ev.tx_buf[i * TX_ENTRY_SIZE];
		memq_link_t *link;
		struct node_tx *tx;

		if (e->status != DATA_ENTRY_FINISHED) {
			break;
		}

		link = conn_ev.tx_map[i].link;
		LL_ASSERT(link == lll->memq_tx.head);

#if defined(CONFIG_BT_CTLR_LE_ENC)
		if (conn_ev.tx_map[i].is_enc) {
			lll->ccm_tx.counter++;
		}
#endif /* CONFIG_BT_CTLR_LE_ENC */

		if (!conn_ev.tx_map[i].is_last) {
			struct pdu_data *p = (void *)((struct node_tx *)link->mem)->pdu;

			if (!lll->packet_tx_head_len) {
				lll->packet_tx_head_len = p->len;
			}
			lll->packet_tx_head_offset = conn_ev.tx_map[i].offset_end;
			continue;
		}

		lll->packet_tx_head_len = 0U;
		lll->packet_tx_head_offset = 0U;

		memq_dequeue(lll->memq_tx.tail, &lll->memq_tx.head, (void **)&tx);
		LL_ASSERT(tx == link->mem);

		/* TX node UPSTREAM, i.e. Tx node ack path */
		link->next = tx->next; /* Indicates ctrl or data pool. */
		tx->next = link;

		LL_ASSERT(lll->handle != 0xFFFF);
		ull_conn_lll_ack_enqueue(lll->handle, tx);
	}
}

#if defined(CONFIG_BT_CTLR_LE_ENC)
static inline bool ctrl_pdu_len_check(uint8_t len)
{
	return len <= (offsetof(struct pdu_data, llctrl) + sizeof(struct pdu_data_llctrl));
}

/* Decrypt a received PDU into pdu, returns false if it is dropped */
static bool rx_decrypt(struct lll_conn *lll, struct radio_rx_pkt *pkt, struct pdu_data *pdu)
{
	uint8_t len = pkt->pdu[1];
	bool mic_valid;

	if (len < PDU_MIC_SIZE) {
		conn_ev.mic_state = LLL_CONN_MIC_FAIL;

		return false;
	}

	mic_valid = hal_ccm_decrypt(&lll->ccm_rx, lll->ccm_rx.counter, pkt->pdu[0],
				    &pkt->pdu[PDU_DC_LL_HEADER_SIZE],
				    (uint8_t *)pdu + PDU_DC_LL_HEADER_SIZE,
				    len - PDU_MIC_SIZE);

	if (!mic_valid && (lll->ccm_rx.counter == 0U) &&
	    ((pkt->pdu[0] & 0x03U) == PDU_DATA_LLID_CTRL) && ctrl_pdu_len_check(len)) {
		/* An LL control PDU received in the middle of the LL
		 * encryption procedure with MIC failure could be unencrypted.
		 */
		memcpy(pdu, pkt->pdu, PDU_DC_LL_HEADER_SIZE + len);

		return true;
	}

	if (!mic_valid) {
		conn_ev.mic_state = LLL_CONN_MIC_FAIL;

		return false;
	}

	memcpy(pdu, pkt->pdu, PDU_DC_LL_HEADER_SIZE);
	pdu->len = len - PDU_MIC_SIZE;

	lll->ccm_rx.counter++;
	conn_ev.mic_state = LLL_CONN_MIC_PASS;

	return true;
}
#endif /* CONFIG_BT_CTLR_LE_ENC */

/* Copy a received PDU into pdu, decrypted if encryption is on. Returns false
 * if the PDU is dropped.
 */
static bool rx_payload_get(struct lll_conn *lll, struct radio_rx_pkt *pkt, struct pdu_data *pdu)
{
#if defined(CONFIG_BT_CTLR_LE_ENC)
	if (lll->enc_rx) {
		/* After a MIC failure the connection is terminated, drop what
		 * follows.
		 */
		if (conn_ev.mic_state == LLL_CONN_MIC_FAIL) {
			return false;
		}

		return rx_decrypt(lll, pkt, pdu);
	}
#else /* !CONFIG_BT_CTLR_LE_ENC */
	ARG_UNUSED(lll);
#endif /* !CONFIG_BT_CTLR_LE_ENC */

	LL_ASSERT(pkt->len <= (PDU_DC_LL_HEADER_SIZE + PDU_RX_OCTETS_MAX));
	memcpy(pdu, pkt->pdu, pkt->len);

	return true;
}

static void rx_process(struct lll_conn *lll)
{
	struct radio_rx_pkt pkt;
	bool is_ull_rx = false;

	while (radio_rxq_peek(&conn_ev.rxq, &pkt)) {
		struct node_rx_pdu *node_rx;

		/* The RF core removed packets with CRC error, empty and
		 * repeated packets, and there is a node for each RX entry.
		 */
		node_rx = ull_pdu_rx_alloc_peek(3);
		LL_ASSERT(node_rx);

		if (!rx_payload_get(lll, &pkt, (void *)node_rx->pdu)) {
			radio_rxq_release(&conn_ev.rxq, false);
			continue;
		}

		ull_pdu_rx_alloc();

		node_rx->hdr.type = NODE_RX_TYPE_DC_PDU;
		node_rx->hdr.handle = lll->handle;

		ull_rx_put(node_rx->hdr.link, node_rx);
		is_ull_rx = true;

		radio_rxq_release(&conn_ev.rxq, false);
	}

	if (is_ull_rx) {
		ull_rx_sched();
	}
}

static void radio_cb(void *param, bool is_done, enum radio_status status)
{
	rfc_bleMasterSlaveOutput_t *out = &conn_ev.out;
	struct lll_conn *lll = param;
	struct event_done_extra *e;
	uint16_t trx_cnt;

	ARG_UNUSED(status);

	/* Acknowledgments of transmitted PDUs come before the PDUs received
	 * with them, as the received PDUs may respond to them.
	 */
	tx_ack(lll);
	rx_process(lll);

	if (!is_done) {
		return;
	}

	memcpy(&conn_ctx[lll->handle].seq_stat, &conn_ev.par.master.seqStat,
	       sizeof(conn_ctx[lll->handle].seq_stat));

	trx_cnt = out->nRxOk + out->nRxNok + out->nRxIgnored + out->nRxEmpty + out->nRxBufFull;

#if defined(CONFIG_BT_PERIPHERAL)
	/* First ack (and redundantly any other ack) enable use of peripheral
	 * latency.
	 */
	if (conn_ev.is_periph && (out->nTxAck != 0U)) {
		lll->periph.latency_enabled = 1;
	}
#endif /* CONFIG_BT_PERIPHERAL */

#if defined(CONFIG_BT_CTLR_CONN_RSSI)
	if (trx_cnt != 0U) {
		lll->rssi_latest = (-out->lastRssi) & 0x7F;
	}
#endif /* CONFIG_BT_CTLR_CONN_RSSI */

	e = ull_event_done_extra_get();
	LL_ASSERT(e);

	e->type = EVENT_DONE_EXTRA_TYPE_CONN;
	e->trx_cnt = trx_cnt;
	e->crc_valid = (out->nRxOk + out->nRxIgnored + out->nRxEmpty + out->nRxBufFull) != 0U;
	/* An aborted peripheral event that did not transmit does not count
	 * for the supervision timeout reset.
	 */
	e->is_aborted = conn_ev.is_aborted && conn_ev.is_periph && (out->nTx == 0U);

#if defined(CONFIG_BT_CTLR_LE_ENC)
	e->mic_state = conn_ev.mic_state;
#endif /* CONFIG_BT_CTLR_LE_ENC */

#if defined(CONFIG_BT_PERIPHERAL)
	if (conn_ev.is_periph && out->pktStatus.bTimeStampValid) {
		uint32_t preamble_to_addr_us;

#if defined(CONFIG_BT_CTLR_PHY)
		preamble_to_addr_us = addr_us_get(lll->periph.phy_rx_event);
#else /* !CONFIG_BT_CTLR_PHY */
		preamble_to_addr_us = addr_us_get(0);
#endif /* !CONFIG_BT_CTLR_PHY */

		/* The timestamp is the start of the packet */
		e->drift.start_to_address_actual_us =
			radio_tmr_us_get(out->timeStamp) + RADIO_RX_TS_TO_START_US +
			preamble_to_addr_us - conn_ev.rx_ready_us;
		e->drift.window_widening_event_us = lll->periph.window_widening_event_us;
		e->drift.preamble_to_addr_us = preamble_to_addr_us;

		/* Reset window widening, as anchor point sync-ed */
		lll->periph.window_widening_event_us = 0;
		lll->periph.window_size_event_us = 0;
	}
#endif /* CONFIG_BT_PERIPHERAL */

	lll_done(NULL);
}
