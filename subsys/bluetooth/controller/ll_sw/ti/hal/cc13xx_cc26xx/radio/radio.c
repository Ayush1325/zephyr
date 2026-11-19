/*
 * Copyright (c) 2026 Ayush Singh <ayush@beagleboard.org>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <limits.h>
#include <stdbool.h>
#include <stdint.h>

#include <string.h>

#include <zephyr/irq.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include <soc.h>
#include <inc/hw_aon_rtc.h>
#include <inc/hw_memmap.h>
#include <inc/hw_types.h>
#include <driverlib/rf_ble_cmd.h>
#include <driverlib/rf_common_cmd.h>
#include <driverlib/rf_data_entry.h>
#include <driverlib/rf_mailbox.h>
#include <rf_patches/rf_patch_cpe_multi_protocol.h>
#include <ti/drivers/rf/RF.h>

#include "hal/cntr.h"
#include "hal/swi.h"
#include "hal/ticker.h"
#include "hal/radio.h"

#include "hal/debug.h"

#include <zephyr/bluetooth/addr.h>

#include "lll/pdu_vendor.h"
#include "pdu.h"

#include "lll_filter.h"

/* RAT ticks per RTC tick, 4 MHz / 32.768 kHz, as a 17.15 fixed point value */
#define RAT_PER_TICK_SHIFT 15U
#define RAT_PER_TICK_MUL   4000000ULL

/* Time reserved for the setup command run before a command on a different
 * PHY.
 */
#define RADIO_RESETUP_US 300U

/* Events that end a command (chain) */
#define CMD_END_EVENTS (RF_EventLastCmdDone | RF_EventCmdCancelled | RF_EventCmdAborted | \
			RF_EventCmdStopped | RF_EventCmdPreempted | RF_EventError)

/* TX power table, default PA (+5 dBm max), from the SysConfig data for the
 * 2.4 GHz band of the CC1352P7.
 */
static RF_TxPowerTable_Entry tx_power_table[] = {
	{-20, RF_TxPowerTable_DEFAULT_PA_ENTRY(6, 3, 0, 2)},
	{-18, RF_TxPowerTable_DEFAULT_PA_ENTRY(8, 3, 0, 3)},
	{-15, RF_TxPowerTable_DEFAULT_PA_ENTRY(10, 3, 0, 3)},
	{-12, RF_TxPowerTable_DEFAULT_PA_ENTRY(12, 3, 0, 5)},
	{-10, RF_TxPowerTable_DEFAULT_PA_ENTRY(15, 3, 0, 5)},
	{-9, RF_TxPowerTable_DEFAULT_PA_ENTRY(16, 3, 0, 5)},
	{-6, RF_TxPowerTable_DEFAULT_PA_ENTRY(20, 3, 0, 8)},
	{-5, RF_TxPowerTable_DEFAULT_PA_ENTRY(22, 3, 0, 9)},
	{-3, RF_TxPowerTable_DEFAULT_PA_ENTRY(19, 2, 0, 12)},
	{0, RF_TxPowerTable_DEFAULT_PA_ENTRY(19, 1, 0, 20)},
	{1, RF_TxPowerTable_DEFAULT_PA_ENTRY(22, 1, 0, 20)},
	{2, RF_TxPowerTable_DEFAULT_PA_ENTRY(25, 1, 0, 25)},
	{3, RF_TxPowerTable_DEFAULT_PA_ENTRY(29, 1, 0, 28)},
	{4, RF_TxPowerTable_DEFAULT_PA_ENTRY(35, 1, 0, 39)},
	{5, RF_TxPowerTable_DEFAULT_PA_ENTRY(23, 0, 0, 57)},
	RF_TxPowerTable_TERMINATION_ENTRY,
};

/* Register overrides for CMD_BLE5_RADIO_SETUP_PA, from the SysConfig data
 * for the Bluetooth 5 PHYs of the CC1352P7.
 */
static uint32_t overrides_common[] = {
	/* Pilot tone length 35 us for the high output power PA */
	HW_REG_OVERRIDE(0x6024, 0x5B20),
	/* Compensate for the 35 us pilot tone length */
	0x01640263,
	/* IPEAK = 3 and DCDC dither off for TX */
	0x00F388D3,
	/* No CTE */
	HW_REG_OVERRIDE(0x5328, 0x0000),
	/* Synth: mid code calibration time 5 us */
	0x00058683,
	HW32_ARRAY_OVERRIDE(0x4004, 1),
	0x38183C30,
	/* Synth start code */
	HW_REG_OVERRIDE(0x4064, 0x3C),
	/* DTX gain -5 % and threshold for 1 Mbps */
	0x00E787E3,
	0x00950803,
	/* DTX gain -2.5 % and threshold for 2 Mbps */
	0x00F487F3,
	0x012A0823,
	/* Enhanced TX shape */
	0x000D8C73,
	/* Synth fine code calibration interval */
	HW32_ARRAY_OVERRIDE(0x4020, 1),
	0x41005F00,
	0xC0040141,
	0x0007DD44,
	END_OVERRIDE,
};

static uint32_t overrides_1mbps[] = {
	/* Pilot tone length for the high output power PA, and compensation */
	HW_REG_OVERRIDE(0x5320, 0x0690),
	0x018F02A3,
	END_OVERRIDE,
};

static uint32_t overrides_2mbps[] = {
	/* Pilot tone length for the high output power PA, and compensation */
	HW_REG_OVERRIDE(0x5320, 0x0690),
	0x012D02A3,
	/* Low gain AGC delay for 2 Mbps */
	HW_REG_OVERRIDE(0x60A4, 0x7D00),
	END_OVERRIDE,
};

static uint32_t overrides_coded[] = {
	/* Pilot tone length for the high output power PA, and compensation */
	HW_REG_OVERRIDE(0x5320, 0x0690),
	0x07E502A3,
	/* AGC magnitude target 0x1B */
	HW_REG_OVERRIDE(0x609C, 0x001B),
	END_OVERRIDE,
};

/* The RF core keeps pointers to these, so they are not on the stack */
static RF_Mode rf_mode = {
	.rfMode = RF_MODE_AUTO,
	.cpePatchFxn = &rf_patch_cpe_multi_protocol,
};

static rfc_CMD_BLE5_RADIO_SETUP_PA_t cmd_setup = {
	.commandNo = CMD_BLE5_RADIO_SETUP,
	.startTrigger.triggerType = TRIG_NOW,
	.condition.rule = COND_NEVER,
	.defaultPhy.mainMode = 0U,
	.loDivider = 0U,
	.config.frontEndMode = 0U,
	.config.biasMode = 0U,
	.config.analogCfgMode = 0x00U,
	.pRegOverrideCommon = overrides_common,
	.pRegOverride1Mbps = overrides_1mbps,
	.pRegOverride2Mbps = overrides_2mbps,
	.pRegOverrideCoded = overrides_coded,
};

static rfc_CMD_FS_t cmd_fs = {
	.commandNo = CMD_FS,
	.startTrigger.triggerType = TRIG_NOW,
	.condition.rule = COND_NEVER,
	.frequency = 2402U,
	.synthConf.bTxMode = 0U,
};

static RF_Object rf_object;
static RF_Handle rf_handle;

static struct {
	uint32_t ticks;
	uint32_t rat;
} tmr;

static rfc_bleWhiteListEntry_t white_list[LLL_FILTER_SIZE];

static struct {
	radio_cb_t cb;
	void *param;
	RF_CmdHandle ch;
	volatile RF_EventMask events;
	volatile bool busy;
	uint8_t phy;
} radio;

/* Setup command run again before a command on a different PHY */
static rfc_CMD_BLE5_RADIO_SETUP_PA_t cmd_resetup;

static void rf_cb(RF_Handle h, RF_CmdHandle ch, RF_EventMask e)
{
	ARG_UNUSED(h);
	ARG_UNUSED(ch);

	/* RF driver callbacks run in its software interrupt, below the LLL
	 * priority. Defer to the LLL context.
	 */
	radio.events |= e;
	hal_swi_lll_pend();
}

static void rf_err_cb(RF_Handle h, RF_CmdHandle ch, RF_EventMask e)
{
	ARG_UNUSED(h);
	ARG_UNUSED(ch);
	ARG_UNUSED(e);

	LL_ASSERT(0);
}

int radio_setup(void)
{
	RF_Params params;
	RF_EventMask e;

	cmd_setup.txPower = radio_tx_power_raw_get(RADIO_TXP_DEFAULT);

	RF_Params_init(&params);
	params.pErrCb = rf_err_cb;

	rf_handle = RF_open(&rf_object, &rf_mode, (RF_RadioSetup *)&cmd_setup, &params);
	if (rf_handle == NULL) {
		return -EIO;
	}

	/* The RF driver needs a first command to have a current client */
	e = RF_runCmd(rf_handle, (RF_Op *)&cmd_fs, RF_PriorityNormal, NULL, 0);
	if ((e & RF_EventLastCmdDone) == 0U) {
		return -EIO;
	}

	return 0;
}

void radio_reset(void)
{
	radio_cmd_abort();
}

void radio_isr(void)
{
	RF_EventMask e;
	unsigned int key;
	radio_cb_t cb;

	key = irq_lock();
	e = radio.events;
	radio.events = 0U;
	irq_unlock(key);

	if ((e == 0U) || (radio.cb == NULL)) {
		return;
	}

	if ((e & CMD_END_EVENTS) == 0U) {
		if ((e & RF_EventRxEntryDone) != 0U) {
			radio.cb(radio.param, false, RADIO_STATUS_DONE);
		}

		return;
	}

	cb = radio.cb;
	radio.cb = NULL;
	radio.busy = false;

	if ((e & (RF_EventCmdAborted | RF_EventCmdStopped | RF_EventCmdCancelled)) != 0U) {
		cb(radio.param, true, RADIO_STATUS_ABORTED);
	} else if ((e & (RF_EventCmdPreempted | RF_EventError)) != 0U) {
		cb(radio.param, true, RADIO_STATUS_ERROR);
	} else {
		cb(radio.param, true, RADIO_STATUS_DONE);
	}
}

int radio_cmd_post(void *cmd, radio_cb_t cb, void *param)
{
	rfc_radioOp_t *op = cmd;
	RF_ScheduleCmdParams sch;
	RF_CmdHandle ch;
	uint8_t phy;

	LL_ASSERT(!radio.busy);

	RF_ScheduleCmdParams_init(&sch);
	sch.startTime = op->startTime;
	sch.startType = RF_StartAbs;
	sch.allowDelay = RF_AllowDelayNone;

	/* The RF core applies the override list of a PHY when switching to it,
	 * but does not restore the registers changed by the list of the PHY it
	 * switches from. Run the setup command again before a command on a
	 * different PHY. All Bluetooth 5 commands have phyMode at the same
	 * offset.
	 */
	phy = ((rfc_CMD_BLE5_ADV_t *)op)->phyMode.mainMode;
	if (phy != radio.phy) {
		cmd_resetup = cmd_setup;
		cmd_resetup.status = IDLE;
		cmd_resetup.pNextOp = op;
		cmd_resetup.startTrigger.triggerType = op->startTrigger.triggerType;
		cmd_resetup.startTime = op->startTime - radio_us_to_rat(RADIO_RESETUP_US);
		cmd_resetup.condition.rule = COND_ALWAYS;
		sch.startTime = cmd_resetup.startTime;
		op = (rfc_radioOp_t *)&cmd_resetup;
		radio.phy = phy;
	}

	radio.cb = cb;
	radio.param = param;
	radio.busy = true;

	ch = RF_scheduleCmd(rf_handle, (RF_Op *)op, &sch, rf_cb,
			    RF_EventRxEntryDone | RF_EventLastCmdDone);
	if (ch < 0) {
		radio.cb = NULL;
		radio.busy = false;

		return -EIO;
	}

	radio.ch = ch;

	return 0;
}

void radio_cmd_abort(void)
{
	if (radio.busy) {
		(void)RF_cancelCmd(rf_handle, radio.ch, 0);
	}
}

bool radio_is_idle(void)
{
	return !radio.busy;
}

uint32_t radio_rat_now(void)
{
	return RF_getCurrentTime();
}

uint32_t radio_rat_get(uint32_t ticks, uint32_t offset_us)
{
	uint32_t ticks_ref;
	uint32_t rat_ref;
	unsigned int key;
	int32_t diff;
	RF_InfoVal info;

	/* Take the RAT time when the counter steps to the next tick, as seen
	 * by the CPU; this takes up to one RTC tick (30.5 us).
	 */
	key = irq_lock();
	ticks_ref = cntr_cnt_get();
	while (cntr_cnt_get() == ticks_ref) {
	}
	rat_ref = RF_getCurrentTime();
	ticks_ref = (ticks_ref + 1U) & HAL_TICKER_CNTR_MASK;
	(void)RF_getInfo(rf_handle, RF_GET_RADIO_STATE, &info);
	irq_unlock(key);

	/* With the radio off, the RF driver computes the RAT time from the RTC
	 * assuming the next RTC tick is about to happen.
	 */
	if (!info.bRadioState) {
		rat_ref -= (uint32_t)(RAT_PER_TICK_MUL >> RAT_PER_TICK_SHIFT);
	}

	/* Signed tick difference in the counter width */
	diff = (int32_t)(((ticks - ticks_ref) & HAL_TICKER_CNTR_MASK) <<
			 (31U - HAL_TICKER_CNTR_MSBIT)) >> (31U - HAL_TICKER_CNTR_MSBIT);

	return rat_ref + (uint32_t)(((int64_t)diff * (int64_t)RAT_PER_TICK_MUL) >>
				    RAT_PER_TICK_SHIFT) +
	       radio_us_to_rat(offset_us);
}

uint16_t radio_tx_power_raw_get(int8_t dbm)
{
	RF_TxPowerTable_Value value;

	value = RF_TxPowerTable_findValue(tx_power_table, dbm);
	LL_ASSERT(value.rawValue != RF_TxPowerTable_INVALID_VALUE);

	return (uint16_t)value.rawValue;
}

int8_t radio_tx_power_min_get(void)
{
	return tx_power_table[0].power;
}

int8_t radio_tx_power_max_get(void)
{
	return tx_power_table[ARRAY_SIZE(tx_power_table) - 2U].power;
}

int8_t radio_tx_power_floor(int8_t dbm)
{
	int8_t floor = tx_power_table[0].power;

	for (size_t i = 0U; i < (ARRAY_SIZE(tx_power_table) - 1U); i++) {
		if (tx_power_table[i].power > dbm) {
			break;
		}

		floor = tx_power_table[i].power;
	}

	return floor;
}

uint32_t radio_tmr_start(uint32_t ticks_start, uint32_t remainder)
{
	/* Convert jitter to positive offset remainder in microseconds */
	hal_ticker_remove_jitter(&ticks_start, &remainder);

	tmr.ticks = ticks_start;
	tmr.rat = radio_rat_get(ticks_start, 0U);

	return remainder;
}

uint32_t radio_tmr_start_get(void)
{
	return tmr.ticks;
}

uint32_t radio_tmr_rat_get(uint32_t us)
{
	return tmr.rat + radio_us_to_rat(us);
}

uint32_t radio_tmr_us_get(uint32_t rat)
{
	return radio_rat_to_us(rat - tmr.rat);
}

void radio_rxq_init(struct radio_rxq *rxq, uint8_t *buf, uint16_t entry_size, uint8_t count)
{
	rxq->buf = buf;
	rxq->entry_size = entry_size;
	rxq->count = count;
	rxq->idx = 0U;
	rxq->consumed = 0U;

	for (uint8_t i = 0U; i < count; i++) {
		rfc_dataEntryGeneral_t *e = (void *)&buf[i * entry_size];

		e->pNextEntry = &buf[((i + 1U) % count) * entry_size];
		e->status = DATA_ENTRY_PENDING;
		e->config.type = DATA_ENTRY_TYPE_GEN;
		e->config.lenSz = 1U;
		e->config.irqIntv = 0U;
		e->length = entry_size - offsetof(rfc_dataEntryGeneral_t, data);
	}

	rxq->q.pCurrEntry = (count != 0U) ? buf : NULL;
	rxq->q.pLastEntry = NULL;
}

bool radio_rxq_peek(struct radio_rxq *rxq, struct radio_rx_pkt *pkt)
{
	rfc_dataEntryGeneral_t *e = (void *)&rxq->buf[rxq->idx * rxq->entry_size];
	uint8_t status_size;
	uint8_t status;
	uint8_t *data;
	uint8_t len;

	if ((rxq->consumed == rxq->count) || (e->status != DATA_ENTRY_FINISHED)) {
		return false;
	}

	/* Element: length byte, header, length, payload, RSSI, status,
	 * timestamp. The status is one byte for the legacy advertiser
	 * commands and two bytes for the other Bluetooth 5 commands.
	 */
	data = (uint8_t *)e + offsetof(rfc_dataEntryGeneral_t, data);
	len = data[0];
	LL_ASSERT(len >= (2U + RADIO_RX_APPENDED_SIZE - 1U));

	pkt->pdu = &data[1];
	pkt->len = 2U + data[2];
	status_size = len - pkt->len - 1U - 4U;
	LL_ASSERT((status_size == 1U) || (status_size == 2U));

	/* Channel, ignore and CRC error bits are in the first status byte */
	pkt->rssi = (int8_t)data[1U + pkt->len];
	status = data[1U + pkt->len + 1U];
	pkt->channel = status & 0x3FU;
	pkt->ignored = (status & BIT(6)) != 0U;
	pkt->crc_err = (status & BIT(7)) != 0U;
	pkt->timestamp = sys_get_le32(&data[1U + pkt->len + 1U + status_size]);

	return true;
}

void radio_rxq_release(struct radio_rxq *rxq, bool rearm)
{
	rfc_dataEntryGeneral_t *e = (void *)&rxq->buf[rxq->idx * rxq->entry_size];

	if (rearm) {
		e->status = DATA_ENTRY_PENDING;
	} else {
		/* Entries are read once until the queue is initialized again */
		rxq->consumed++;
	}

	rxq->idx++;
	if (rxq->idx == rxq->count) {
		rxq->idx = 0U;
	}
}

void *radio_filter_build(struct lll_filter const *filter, uint8_t count)
{
	bool enabled = false;

	LL_ASSERT(count <= ARRAY_SIZE(white_list));

	for (uint8_t i = 0U; i < count; i++) {
		rfc_bleWhiteListEntry_t *e = &white_list[i];
		uint8_t const *addr = filter->bdaddr[i];

		e->size = count;
		e->conf.bEnable = (filter->enable_bitmask >> i) & 1U;
		e->conf.addrType = (filter->addr_type_bitmask >> i) & 1U;
		e->conf.bWlIgn = 0U;
		e->conf.bPrivIgn = 0U;
		e->address = sys_get_le16(&addr[0]);
		e->addressHi = sys_get_le32(&addr[2]);

		enabled = enabled || (e->conf.bEnable != 0U);
	}

	return enabled ? white_list : NULL;
}

