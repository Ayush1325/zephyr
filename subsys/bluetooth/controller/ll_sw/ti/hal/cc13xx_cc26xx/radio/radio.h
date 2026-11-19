/*
 * Copyright (c) 2026 Ayush Singh <ayush@beagleboard.org>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Radio HAL on the CC13x2/CC26x2 RF core.
 *
 * The RF core runs complete BLE radio events (advertising, scanning,
 * initiating and connection events, including the T_IFS turnaround and the
 * acknowledgment scheme) from one radio operation command. The LLL posts
 * one command (or a chain) per radio event through the TI RF driver and
 * gets a callback in LLL context when it ends.
 *
 * Times on the RF core are in radio timer (RAT) ticks, 4 MHz. The RF driver
 * keeps the RAT synchronized to the 32.768 kHz RTC that drives the ticker.
 */

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/sys/util.h>

#include <driverlib/rf_mailbox.h>

/* Default TX power in dBm */
#define RADIO_TXP_DEFAULT 0

/* RAT ticks per microsecond */
#define RADIO_RAT_TICKS_PER_US 4U

/* Radio event end reasons */
enum radio_status {
	/* Command ended on its own: done, timeout, or connection request */
	RADIO_STATUS_DONE,
	/* Command aborted by radio_cmd_abort() */
	RADIO_STATUS_ABORTED,
	/* Command not executed, for example because its start time passed */
	RADIO_STATUS_ERROR,
};

/* Called in LLL context when the posted command (chain) ends, and with
 * is_done false when an RX entry was finished while it is running.
 */
typedef void (*radio_cb_t)(void *param, bool is_done, enum radio_status status);

int radio_setup(void);
void radio_reset(void);
void radio_isr(void);

/* Post a radio operation command (chain) starting at its startTime. A single
 * command can be outstanding.
 */
int radio_cmd_post(void *cmd, radio_cb_t cb, void *param);
void radio_cmd_abort(void);
bool radio_is_idle(void);

/* RAT time of a ticker tick plus an offset in microseconds */
uint32_t radio_rat_get(uint32_t ticks, uint32_t offset_us);

/* Current RAT time */
uint32_t radio_rat_now(void);

/* Event timer, the time reference of a radio event: started at a ticker tick,
 * times within the event are in microseconds since that tick. Returns the
 * offset in microseconds of the event start from the (adjusted) tick, the
 * remainder is in picoseconds as given by the ticker.
 */
uint32_t radio_tmr_start(uint32_t ticks_start, uint32_t remainder);
uint32_t radio_tmr_start_get(void);
uint32_t radio_tmr_rat_get(uint32_t us);
uint32_t radio_tmr_us_get(uint32_t rat);

/* Receive queue of general data entries in a ring. Received packets are
 * stored with their header and length byte, followed by RSSI, status and
 * timestamp.
 */
struct radio_rxq {
	dataQueue_t q;
	uint8_t *buf;
	uint16_t entry_size;
	uint8_t count;
	uint8_t idx;
	uint8_t consumed;
};

struct radio_rx_pkt {
	uint8_t *pdu;
	uint8_t len;
	int8_t rssi;
	uint8_t channel;
	bool crc_err;
	bool ignored;
	uint32_t timestamp;
};

/* Bytes stored after the PDU: RSSI, status and timestamp */
#define RADIO_RX_APPENDED_SIZE (1U + 2U + 4U)

/* Size of a receive queue entry for PDUs of up to pdu_max bytes, header
 * included.
 */
#define RADIO_RX_ENTRY_SIZE(pdu_max) \
	ROUND_UP(8U + 1U + (pdu_max) + RADIO_RX_APPENDED_SIZE, 4U)

void radio_rxq_init(struct radio_rxq *rxq, uint8_t *buf, uint16_t entry_size, uint8_t count);
bool radio_rxq_peek(struct radio_rxq *rxq, struct radio_rx_pkt *pkt);
/* Release the peeked entry. With rearm false the entry is not given back to
 * the RF core until the queue is initialized again.
 */
void radio_rxq_release(struct radio_rxq *rxq, bool rearm);

/* Fill an RF core white list from a filter of count entries, returns the
 * list or NULL if no entry is enabled.
 */
struct lll_filter;
void *radio_filter_build(struct lll_filter const *filter, uint8_t count);

/* Raw TX power value for the PA, for the txPower field of the setup command */
uint16_t radio_tx_power_raw_get(int8_t dbm);
int8_t radio_tx_power_min_get(void);
int8_t radio_tx_power_max_get(void);
int8_t radio_tx_power_floor(int8_t dbm);

/* RAT ticks to microseconds and back */
static inline uint32_t radio_rat_to_us(uint32_t rat)
{
	return rat / RADIO_RAT_TICKS_PER_US;
}

static inline uint32_t radio_us_to_rat(uint32_t us)
{
	return us * RADIO_RAT_TICKS_PER_US;
}

/* Time from the start of a radio command to the start of the packet on air,
 * and to the receiver listening. The RF core programs the synthesizer at the
 * start of each command; the receiver was measured to listen 142 to 166 us
 * after the start.
 */
#define RADIO_TX_READY_DELAY_US 100U
#define RADIO_RX_READY_DELAY_US 200U

/* Time from the end of the access address to the RF core detecting sync,
 * which the receive timeout trigger is compared against.
 */
#define RADIO_RX_CHAIN_DELAY_US 100U

/* Offset from the RX timestamp the RF core appends to a received packet to
 * the start of the packet (preamble) on air.
 */
#define RADIO_RX_TS_TO_START_US 0
