/*
 * SPDX-License-Identifier: MIT
 *
 * CH32V208 implementation of NimBLE's controller/ble_phy.h.
 *
 * The bring-up, calibration, channel, modem, mode switch, start and stop
 * sequences are adapted from ch32fun's iSLER.h, whose notice follows. The rest
 * is new and written against SPEC.md and the comments in NimBLE's headers.
 *
 * MIT License
 *
 * Copyright (c) 2023-2024 CNLohr <lohr85@gmail.com>, et. al.
 * Copyright (c) 2021 Nanjing Qinheng Microelectronics Co., Ltd.
 * Copyright (c) 2023-2024 E. Brombaugh
 * Copyright (c) 2023-2024 A. Mandera
 * Copyright (c) 2005-2020 Rich Felker, et al.
 * Copyright (c) 2013,2014 Michal Ludvig <michal@logix.cz>
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */
/*
 * AES-CCM has to fit between a packet and its reply. The option keeps the
 * compiler from turning copy loops into calls to memcpy() in flash.
 */
#pragma GCC optimize("O2", "no-tree-loop-distribute-patterns")

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "syscfg/syscfg.h"
#include "os/os.h"
#include "os/os_cputime.h"
#include "nimble/ble.h"
#include "controller/ble_phy.h"
#include "controller/ble_ll.h"
#include "controller/ble_ll_pdu.h"
#include "ble/xcvr.h"

#include "v208_radio.h"

#define v208_ccm_aes_start v208_aes_start
#define v208_ccm_aes_finish v208_aes_finish
#include "v208_ccm.h"

_Static_assert(XCVR_TX_SCHED_DELAY_USECS <= 255, "the controller keeps this in a uint8_t");
_Static_assert(MYNEWT_VAL(OS_CPUTIME_FREQ) == 1000000, "os_cputime must count microseconds");

#define CYC(us) ((int32_t)((us) * V208_CYCLES_PER_US))

/* Tunable constants. NOTES.md says what each one does and when to change it. */
volatile int32_t v208_tx_cmd_to_air_cyc = 2794;          /* 29.1 us, measured */
volatile int32_t v208_tx_settle_min_cyc = CYC(50);       /* guess; 100 us is known to work */
volatile int32_t v208_tx_time_left_min_cyc = CYC(2);
volatile int32_t v208_tx_timer_lead_cyc = CYC(8);
volatile int32_t v208_rx_cmd_to_listen_cyc = CYC(8);     /* measured */
volatile int32_t v208_rx_open_early_cyc = CYC(12);
volatile int32_t v208_rx_end_delay_1m_cyc = CYC(8);      /* estimate */
volatile int32_t v208_rx_end_delay_2m_cyc = CYC(4);      /* guess: half of 1M */
volatile int32_t v208_sync_to_end_1m_cyc = -1699;        /* -17.7 us, measured */
volatile int32_t v208_sync_to_end_2m_cyc = -850;         /* guess: half of 1M */
volatile int32_t v208_sync_slack_1m_cyc = 0;
volatile int32_t v208_sync_slack_2m_cyc = CYC(4);
volatile int32_t v208_sync_to_header_1m_cyc = CYC(13);   /* measured */
volatile int32_t v208_sync_to_header_2m_cyc = 0;         /* 0: do not use */
volatile int32_t v208_header_wait_max_cyc = CYC(30);
volatile int32_t v208_rx_timeout_margin_cyc = CYC(20);
volatile int32_t v208_watchdog_cyc = CYC(200);
volatile int32_t v208_tx_power_code = 0x12;              /* 6 bits, dBm unknown */
volatile int32_t v208_crcinit_swap = 0;

volatile struct v208_radio_stats v208_radio_stats = {
	.reply_time_left = INT32_MAX,
};

/* Cycles per tick of the 2 MHz link engine timers. */
#define TMR_CYC (V208_CYCLES_PER_US / 2u)
/* Far enough away never to arrive. Whether writing 0 raises an event is unknown. */
#define TMR_PARKED 0xffffffffu
/* A timer event this much early is a stale one, or rounding: wait again. */
#define TMR_EARLY_CYC CYC(1)

#define PDU_HDR_LEN 2u
#define PDU_CRC_LEN 3u
/*
 * On-air length is one byte, so a packet is at most 2 + 255 bytes. The footer
 * follows; iSLER.h reads the byte at length + 5. The rest is a margin.
 */
#define RXBUF_LEN 320u
#define TXBUF_LEN 264u
#define FOOTER_CRC_BAD 0x10u
/*
 * Put in the first word of the receive buffer to see the header arrive. A
 * header of 0xff has every reserved bit set, so no packet we want looks so.
 */
#define NO_HEADER 0xffffffffu

typedef uint32_t __attribute__((may_alias)) word_alias;

enum radio_on {
	ON_NONE = 0, /* no command running */
	ON_RX,
	ON_TX,
};

static uint32_t g_rxbuf[RXBUF_LEN / 4u] __attribute__((aligned(4)));
static uint32_t g_txbuf[TXBUF_LEN / 4u] __attribute__((aligned(4)));
static uint32_t g_ks[V208_CCM_KS_BLOCKS][4];

static struct {
	/* Asked for by the controller. */
	uint32_t access_addr;
	ble_phy_tx_end_func txend_cb;
	void *txend_arg;
	uint8_t chan;
	uint8_t tx_mode;
	uint8_t rx_mode;
	uint8_t enc;
	uint8_t enc_hdr_mask;
	struct v208_ccm ccm;

	/* What the driver is doing. */
	uint8_t state;       /* BLE_PHY_STATE_* */
	uint8_t on;          /* enum radio_on */
	uint8_t dev_mode;    /* DEVMODE_* */
	uint8_t start_armed; /* TMR1 is running towards start_at */
	uint8_t limit_armed; /* TMR0 is running towards limit_at */
	uint8_t tx_at_valid;
	uint8_t tx_trans;
	uint8_t tx_len;      /* on air, with the MIC */
	uint8_t window_valid;
	uint32_t epoch;      /* changes whenever the radio is disabled */
	uint32_t mode_since;
	uint32_t start_at;   /* when to write the command */
	uint32_t limit_at;
	uint32_t tx_at;      /* when to write the next transmit command */
	uint32_t tx_cmd_time;
	uint32_t rx_open_at;
	uint32_t window_end; /* give up if bit 6 has not come by then */

	/* The packet being received. */
	uint8_t rx_sync;     /* bit 6 was seen */
	uint8_t rx_begun;    /* the controller has been told */
	uint8_t rx_reply;    /* the controller may want to answer */
	uint8_t rx_crc_bad;
	uint8_t ks_blocks;   /* valid blocks in g_ks */
	uint32_t sync_time;  /* interrupt 63, corrected if we were late for it */
	uint32_t sync_seen;  /* interrupt 63, as we saw it */
	struct ble_mbuf_hdr rxhdr;
} g;

/* Pairs a tick of os_cputime with the cycle count at which it began. */
static struct {
	uint32_t us;
	uint32_t cyc;
} g_clk;

/* Time ---------------------------------------------------------------------- */

V208_INLINE int32_t cyc_diff(uint32_t a, uint32_t b)
{
	return (int32_t)(a - b);
}

V208_INLINE uint32_t clk_tick_cyc(uint32_t us)
{
	return g_clk.cyc + (us - g_clk.us) * V208_CYCLES_PER_US;
}

/*
 * Both counters run from the same crystal, so one pair holds for good, wraps
 * included, unless one of them stops or jumps. Check it on every use and take a
 * new pair if it is off; this waits for a tick, 1 us at most. Call with
 * interrupts off. Returns the current os_cputime.
 */
static V208_RAMFUNC uint32_t clk_check(void)
{
	uint32_t us = os_cputime_get32();
	uint32_t cyc = v208_port_cycles();
	int32_t phase = cyc_diff(cyc, clk_tick_cyc(us));
	uint32_t from = us;

	if (phase >= -CYC(1) && phase < CYC(3)) {
		return us;
	}
	v208_radio_stats.clock_resyncs++;
	do {
		us = os_cputime_get32();
	} while (us == from && cyc_diff(v208_port_cycles(), cyc) < CYC(5));
	g_clk.us = us;
	g_clk.cyc = v208_port_cycles();
	return us;
}

static V208_RAMFUNC uint32_t cyc_from_cputime(uint32_t us)
{
	(void)clk_check();
	return clk_tick_cyc(us);
}

static V208_RAMFUNC uint32_t cputime_from_cyc(uint32_t cyc)
{
	uint32_t now = clk_check();
	/* To the nearest microsecond; division truncates, so keep it positive. */
	int32_t d = cyc_diff(cyc, clk_tick_cyc(now)) + CYC(1) / 2;

	if (d >= 0) {
		return now + (uint32_t)d / V208_CYCLES_PER_US;
	}
	return now - ((uint32_t)-d + V208_CYCLES_PER_US - 1u) / V208_CYCLES_PER_US;
}

/* On air, per PHY ------------------------------------------------------------ */

V208_INLINE bool is_2m(uint8_t mode)
{
	return mode == BLE_PHY_MODE_2M;
}

V208_INLINE uint32_t bytes_cyc(uint8_t mode, uint32_t bytes)
{
	return bytes * (is_2m(mode) ? 4u : 8u) * V208_CYCLES_PER_US;
}

/* Preamble and access address. */
V208_INLINE uint32_t syncword_len(uint8_t mode)
{
	return is_2m(mode) ? BLE_LL_PDU_PREAMBLE_2M_LEN + BLE_LL_PDU_AA_LEN
			   : BLE_LL_PDU_PREAMBLE_1M_LEN + BLE_LL_PDU_AA_LEN;
}

V208_INLINE uint32_t packet_cyc(uint8_t mode, uint32_t len)
{
	return bytes_cyc(mode, syncword_len(mode) + PDU_HDR_LEN + len + PDU_CRC_LEN);
}

V208_INLINE int32_t rx_end_delay(uint8_t mode)
{
	return is_2m(mode) ? v208_rx_end_delay_2m_cyc : v208_rx_end_delay_1m_cyc;
}

/* From interrupt 63 to "received", for this length on air. */
V208_INLINE uint32_t sync_to_end(uint8_t mode, uint32_t len)
{
	return bytes_cyc(mode, len + PDU_HDR_LEN + PDU_CRC_LEN) +
	       (uint32_t)(is_2m(mode) ? v208_sync_to_end_2m_cyc : v208_sync_to_end_1m_cyc);
}

/* From the first preamble bit on air to interrupt 63. */
V208_INLINE uint32_t preamble_to_sync(uint8_t mode)
{
	return packet_cyc(mode, 0) + (uint32_t)rx_end_delay(mode) - sync_to_end(mode, 0);
}

/* Radio, adapted from iSLER.h ------------------------------------------------ */

/* iSLERSetMode */
V208_INLINE void set_dev_mode(uint32_t mode)
{
	if (mode) {
		reg_wr(BB_CTRL_CFG, (reg_rd(BB_CTRL_CFG) & 0xfffffe7fu) | 0x100u);
		reg_set(RF_RF2, 0x330000u);
	} else {
		reg_wr(BB_CTRL_CFG, (reg_rd(BB_CTRL_CFG) & 0xfffffe7fu) | 0x80u);
		reg_wr(RF_RF2, reg_rd(RF_RF2) & 0xffcdffffu);
	}
	reg_wr(LL_CTRL_MOD, mode);
	g.dev_mode = (uint8_t)mode;
}

/* iSLERStop */
static V208_RAMFUNC void radio_stop(void)
{
	set_dev_mode(DEVMODE_OFF);
	if (reg_rd(LL_CMD) & (LL_CMD_RX | LL_CMD_TX)) {
		reg_clr(LL_CTRL_MOD, 0x7u);
		reg_set(LL_CMD, LL_CMD_STOP);
	}
	g.on = ON_NONE;
}

/* The modem half of iSLERLinkConfig, uncoded PHYs only. */
static V208_RAMFUNC void set_modem(uint8_t mode)
{
	reg_wr(BB_CTRL_CFG, (reg_rd(BB_CTRL_CFG) & 0xffff0fffu) | (is_2m(mode) ? 0u : 0x1000u));
	reg_wr(BB_BB4, 0x3222d0u);
	reg_wr(BB_BB5, 0x8101901u);
	reg_wr(BB_BB6, 0x31624u);
	reg_wr(BB_BB8, 0x90083u);
	reg_wr(BB_BB9, 0x1006310u);
	reg_wr(BB_BB10, 0x28beu);
}

/* The first half of iSLERLinkTX / iSLERLinkRX: everything but the command. */
static V208_RAMFUNC void radio_prepare(uint32_t dev_mode, uint8_t phy_mode)
{
	radio_stop();
	set_modem(phy_mode);
	set_dev_mode(dev_mode);
	g.mode_since = v208_port_cycles();
}

static V208_RAMFUNC void set_power(void)
{
	reg_wr(BB_CTRL_TX, (reg_rd(BB_CTRL_TX) & 0x81ffffffu) |
				   ((uint32_t)v208_tx_power_code & 0x3fu) << 25);
}

/* iSLERDevInit */
static void dev_init(void)
{
	reg_wr(LL_INT_EN, LL_INT_EN_ALL);
	reg_wr(LL_RXBUF, (uint32_t)(uintptr_t)g_rxbuf);
	reg_wr(LL_STATUS, 0xffffffffu);
	reg_wr(RF_RF10, 0x480u);
	reg_set(BB_CTRL_CFG, 0x800000u);
	reg_set(BB_CTRL_CFG, 0x10000000u);
	reg_wr(BB_BB13, 0x1d0u);
	reg_wr(BB_CTRL_TX, 0x80010ec8u);
	set_power();
	reg_wr(BB_BB8, 0x90083u);
}

/* iSLERTXCTune, with its channel_map[] already applied. */
static uint32_t tune_tx_channel(uint32_t rf_channel)
{
	uint32_t co, ga;

	reg_clr(RF_RF1, 0x1u);
	/* 0xbf is 2401 MHz. */
	reg_wr(RF_TXTUNE_CTRL,
	       (reg_rd(RF_TXTUNE_CTRL) & 0xfffe00ffu) | (0xbf00u + (rf_channel << 8)));
	reg_set(RF_RF1, 0x1u);

	reg_wr(LL_TMR0, 8000u);
	while ((reg_rd(RF_TXCTUNE_CO_CTRL) & (3u << 25)) != (3u << 25)) {
		if (reg_rd(LL_TMR0) == 0u) {
			v208_radio_stats.tune_timeouts++;
			break;
		}
	}
	co = reg_rd(RF_TXCTUNE_CO_CTRL) & 0x3fu;
	ga = (reg_rd(RF_TXCTUNE_GA_CTRL) >> 10) & 0x7fu;
	return ga << 24 | co;
}

/* iSLERTXTune. The arithmetic is unsigned there too, and was measured so. */
static void tune_tx(void)
{
	uint8_t co[40] __attribute__((aligned(4)));
	uint8_t ga[12] __attribute__((aligned(4)));
	uint32_t t2401, t2440, t2480, d_low, d_high, i;
	uint8_t step;

	reg_clr(RF_RF1, 0x100u);
	reg_clr(RF_RF10, 0x1000u);
	reg_clr(RF_RF11, 0x10u);
	reg_set(RF_RF2, 0x20000u);
	reg_set(RF_RF1, 0x10u);

	t2401 = tune_tx_channel(0u);  /* channel 37 */
	t2480 = tune_tx_channel(39u); /* channel 39 */
	t2440 = tune_tx_channel(20u); /* channel 18 */

	d_low = (t2401 & 0x3fu) - (t2440 & 0x3fu);
	d_high = (t2440 & 0x3fu) - (t2480 & 0x3fu);
	for (i = 0; i < 20u; i++) {
		step = (uint8_t)(d_low * (20u - i) / 20u);
		co[i] = (uint8_t)(step | step << 4);
		step = (uint8_t)(d_high * i / 20u);
		co[20u + i] = (uint8_t)(step | step << 4);
	}
	for (i = 0; i < 10u; i++) {
		reg_wr(RF_TXCTUNE_CO(i), v208_ccm_bytes32(&co[4u * i]));
	}

	d_low = (t2401 >> 24) - (t2440 >> 24);
	d_high = (t2440 >> 24) - (t2480 >> 24);
	ga[0] = 0;
	ga[11] = 0;
	for (i = 1; i < 6u; i++) {
		step = (uint8_t)(d_low * (6u - i) / 6u);
		ga[i] = (uint8_t)(step | step << 4);
	}
	for (i = 6; i < 11u; i++) {
		step = (uint8_t)(d_high * (i - 6u) / 6u);
		ga[i] = (uint8_t)(step | step << 4);
	}
	for (i = 0; i < 3u; i++) {
		reg_wr(RF_TXCTUNE_GA(i), v208_ccm_bytes32(&ga[4u * i]));
	}

	reg_clr(RF_RF1, 0x10u);
	reg_clr(RF_RF1, 0x1u);
	reg_set(RF_RF10, 0x1000u);
	reg_set(RF_RF11, 0x10u);
	reg_wr(RF_TXTUNE_CTRL, (reg_rd(RF_TXTUNE_CTRL) & 0xffffffc0u) | (t2440 & 0x3fu));
	reg_wr(RF_TXTUNE_CTRL, (reg_rd(RF_TXTUNE_CTRL) & 0x80ffffffu) | (t2440 & 0x7f000000u));
	reg_set(RF_RF1, 0x100u);
}

/* iSLERRXTune */
static void tune_rx(void)
{
	uint32_t filter;

	reg_clr(RF_RF20, 0x10000u);
	reg_set(RF_RF2, 0x200000u);
	reg_set(RF_RF3, 0x10u);
	reg_set(RF_RF1, 0x1000u);

	reg_wr(LL_TMR0, 100u);
	while (reg_rd(RF_RXTUNE) & 0x100u) {
		if (reg_rd(LL_TMR0) == 0u) {
			v208_radio_stats.tune_timeouts++;
			break;
		}
	}
	filter = reg_rd(RF_RXTUNE) & 0x1fu;
	reg_set(RF_RF20, 0x10000u);
	reg_wr(RF_RF20, (reg_rd(RF_RF20) & 0xffffffe0u) | filter);
	reg_clr(RF_RF2, 0x200000u);

	reg_clr(RF_RF22, 0x10000u);
	reg_set(RF_RF2, 0x10000u);
	reg_set(RF_RF3, 0x100u);
	reg_wr(RF_RF1, (reg_rd(RF_RF1) & 0xfffeffffu) | 0x100000u);
}

/* Timers and status ---------------------------------------------------------- */

V208_INLINE void clear_status(void)
{
	reg_wr(BB_STATUS, BB_ST_W1C);
	reg_wr(LL_STATUS, 0xffffffffu);
	reg_fence();
}

/*
 * Load a timer to run out in about this many cycles, then drop an event left by
 * whatever it was doing before. Four ticks at least, so that the new event
 * cannot be the one dropped.
 */
V208_INLINE void timer_run(uint32_t reg, uint32_t status_bit, int32_t cycles)
{
	uint32_t ticks = cycles > 0 ? (uint32_t)cycles / TMR_CYC : 0u;

	reg_wr(reg, ticks < 4u ? 4u : ticks);
	reg_wr(LL_STATUS, status_bit);
}

/* TMR0: how long the running command may take. */
static V208_RAMFUNC void limit_arm(uint32_t at)
{
	g.limit_at = at;
	g.limit_armed = 1;
	timer_run(LL_TMR0, LL_ST_TMR0, cyc_diff(at, v208_port_cycles()) + (int32_t)TMR_CYC);
}

V208_INLINE void limit_cancel(void)
{
	g.limit_armed = 0;
	reg_wr(LL_TMR0, TMR_PARKED);
	reg_wr(LL_STATUS, LL_ST_TMR0);
}

/* The second half of iSLERLinkTX / iSLERLinkRX: the command itself. */
static V208_RAMFUNC void start_now(void)
{
	uint32_t at = g.start_at;
	uint32_t now;
	int32_t late;

	g.start_armed = 0;
	reg_wr(LL_TMR1, TMR_PARKED);

	if (g.state == BLE_PHY_STATE_TX) {
		reg_set(BB_CTRL_CFG, 0x800000u);
		reg_clr(BB_CTRL_TX, 0x3u);
		clear_status();
		g.on = ON_TX;
		while (cyc_diff(at, v208_port_cycles()) > 0) {
		}
		reg_wr(LL_CMD, LL_CMD_TX);
		now = v208_port_cycles();
		g.tx_cmd_time = now;

		late = cyc_diff(now, at);
		if (late > CYC(1)) {
			v208_radio_stats.tx_fired_late++;
		}
		if (late > v208_radio_stats.tx_worst_late) {
			v208_radio_stats.tx_worst_late = late;
		}
		limit_arm(now + (uint32_t)v208_tx_cmd_to_air_cyc +
			  packet_cyc(g.tx_mode, g.tx_len) + (uint32_t)v208_watchdog_cyc);
		return;
	}

	g_rxbuf[0] = NO_HEADER;
	g.rx_sync = 0;
	g.rx_begun = 0;
	g.rx_reply = 0;
	g.rx_crc_bad = 0;
	clear_status();
	g.on = ON_RX;
	reg_wr(LL_CMD, LL_CMD_RX);
	if (g.window_valid) {
		limit_arm(g.window_end);
	}
}

/* TMR1: when to start. A transmission is woken early and then waits exactly. */
static V208_RAMFUNC void start_arm(uint32_t at)
{
	int32_t left;

	g.start_at = at;
	g.start_armed = 1;
	left = cyc_diff(at, v208_port_cycles());
	if (g.state == BLE_PHY_STATE_TX) {
		left -= v208_tx_timer_lead_cyc;
	}
	if (left < (int32_t)(4u * TMR_CYC)) {
		start_now();
	} else {
		timer_run(LL_TMR1, LL_ST_TMR1, left);
	}
}

/* Receiving ------------------------------------------------------------------ */

/* Tell the controller a packet has begun. Nonzero if the radio is off after it. */
static V208_RAMFUNC int rx_begin(void)
{
	uint8_t *pdu = (uint8_t *)g_rxbuf;
	uint32_t epoch = g.epoch;
	int rc;

	g.rx_begun = 1;
	g.rxhdr.rxinfo.flags = ble_ll_state_get();
	g.rxhdr.rxinfo.channel = g.chan;
	g.rxhdr.rxinfo.handle = 0;
	g.rxhdr.rxinfo.rssi = 0;
	/* For the uncoded PHYs the mode has the same value as the PHY. */
	g.rxhdr.rxinfo.phy = (int8_t)g.rx_mode;
	g.rxhdr.rxinfo.phy_mode = g.rx_mode;
#if MYNEWT_VAL(BLE_LL_CFG_FEAT_LL_PRIVACY)
	g.rxhdr.rxinfo.rpa_index = -1;
#endif
	g.rxhdr.beg_cputime = cputime_from_cyc(g.sync_time - preamble_to_sync(g.rx_mode));
	g.rxhdr.rem_usecs = 0;

	rc = ble_ll_rx_start(pdu, g.chan, &g.rxhdr);
	if (epoch != g.epoch) {
		return -1;
	}
	if (rc < 0) {
		ble_phy_disable();
		return -1;
	}
	g.rx_reply = rc > 0;
	return 0;
}

/* Bit 6: our access address was heard. The header is not in RAM yet. */
static V208_RAMFUNC void rx_synced(uint32_t now)
{
	const uint8_t *pdu = (const uint8_t *)g_rxbuf;
	volatile uint32_t *first = g_rxbuf;
	int32_t delay;
	uint32_t t, len;
	bool ended;

	g.rx_sync = 1;
	g.sync_time = now;
	g.sync_seen = now;
	/* No longer a question of whether anybody answers. */
	g.limit_armed = 0;

	for (;;) {
		/* In this order, so that a word written before the end is seen. */
		ended = (reg_rd(LL_STATUS) & LL_ST_RX_DONE) != 0u;
		reg_fence();
		t = v208_port_cycles();
		if (*first != NO_HEADER) {
			break;
		}
		if (ended || cyc_diff(t, now) > v208_header_wait_max_cyc) {
			/* rx_ended() will deal with it. */
			limit_arm(now + sync_to_end(g.rx_mode, 255u) +
				  (uint32_t)v208_watchdog_cyc);
			return;
		}
	}

	/*
	 * If something kept this interrupt waiting, the arrival of the header
	 * still tells when it should have come.
	 */
	delay = is_2m(g.rx_mode) ? v208_sync_to_header_2m_cyc : v208_sync_to_header_1m_cyc;
	if (delay > 0 && cyc_diff(now, t - (uint32_t)delay) > 0) {
		g.sync_time = t - (uint32_t)delay;
	}
	v208_radio_stats.rx_sync_to_header[is_2m(g.rx_mode)] = cyc_diff(t, now);

	len = pdu[1];
	limit_arm(g.sync_time + sync_to_end(g.rx_mode, len) + (uint32_t)v208_watchdog_cyc);
	if (rx_begin()) {
		return;
	}

	/* The payload is still on its way; use the time for its keystream. */
	if (g.enc && len > V208_CCM_MIC_LEN) {
		len -= V208_CCM_MIC_LEN;
		if (!v208_ccm_keystream(&g.ccm, g_ks, len)) {
			g.ks_blocks = (uint8_t)(1u + (len + 15u) / 16u);
		}
	}
}

/* Decrypt in place and take the MIC off the length. Nonzero on a wrong MIC. */
static V208_RAMFUNC int rx_decrypt(uint8_t *pdu)
{
	uint32_t len = pdu[1];
	uint32_t i;
	int err = 0;

	/* 1 to 4 bytes cannot be: empty packets are not encrypted. */
	len = len > V208_CCM_MIC_LEN ? len - V208_CCM_MIC_LEN : 0u;
	if (len) {
		if (g.ks_blocks < 1u + (len + 15u) / 16u) {
			err = v208_ccm_keystream(&g.ccm, g_ks, len);
		}
		err |= v208_ccm_decrypt(&g.ccm, g_ks, pdu[0] & g.enc_hdr_mask,
					pdu + PDU_HDR_LEN, len);
	}
	pdu[1] = (uint8_t)len;
	if (len && !err) {
		return 0;
	}
	/*
	 * The controller looks at the opcode before it looks at the MIC flag. Do
	 * not let it act on noise; 0xff is not an opcode.
	 */
	pdu[PDU_HDR_LEN] = 0xff;
	for (i = 1; i < len; i++) {
		pdu[PDU_HDR_LEN + i] = 0xff;
	}
	return -1;
}

/* A packet is complete, or was given up on (stuck). */
static V208_RAMFUNC void rx_ended(uint32_t now, bool stuck)
{
	uint8_t *pdu = (uint8_t *)g_rxbuf;
	uint32_t bb = reg_rd(BB_STATUS) & BB_ST_W1C;
	uint32_t epoch, len, end;
	bool bad, footer_bad;
	int rc;

	reg_wr(BB_STATUS, bb);
	limit_cancel();
	reg_fence();

	bad = g.rx_crc_bad || (bb & BB_ST_CRC_BAD);
	if (*(volatile uint32_t *)g_rxbuf == NO_HEADER) {
		v208_radio_stats.rx_no_header++;
		g_rxbuf[0] = 0x000000ffu; /* reserved type, no payload */
		bad = true;
	} else if (!stuck) {
		footer_bad = (pdu[pdu[1] + 5u] & FOOTER_CRC_BAD) != 0u;
		if (footer_bad != bad) {
			v208_radio_stats.rx_crc_disagree++;
			bad = true;
		}
	}
	bad = bad || stuck;
	len = pdu[1];

	/*
	 * When did it leave the air? Count from interrupt 63, unless this
	 * interrupt came earlier than that allows. Being kept waiting makes either
	 * of them late, never early.
	 */
	end = now;
	if (g.rx_sync) {
		if (!bad) {
			v208_radio_stats.rx_sync_to_end[is_2m(g.rx_mode)] =
				cyc_diff(now, g.sync_seen) -
				(int32_t)bytes_cyc(g.rx_mode, len + PDU_HDR_LEN + PDU_CRC_LEN);
		}
		end = g.sync_time + sync_to_end(g.rx_mode, len) +
		      (uint32_t)(is_2m(g.rx_mode) ? v208_sync_slack_2m_cyc
						  : v208_sync_slack_1m_cyc);
		if (cyc_diff(end, now) > 0) {
			end = now;
		}
	} else {
		if (!(bb & BB_ST_SYNC)) {
			v208_radio_stats.rx_no_sync++;
		}
		g.sync_time = now - sync_to_end(g.rx_mode, len);
	}
	end -= (uint32_t)rx_end_delay(g.rx_mode);

	/* As in iSLER.h's interrupt handler, which reads the RSSI after the stop. */
	reg_set(BB_CTRL_TX, 0x1u);
	radio_stop();
	rc = (int8_t)(reg_rd(BB_RSSI) >> 15);

	if (!g.rx_begun && rx_begin()) {
		return;
	}
	g.rxhdr.rxinfo.rssi = (int8_t)rc;
	g.rx_sync = 0;

	/* Settle in transmit mode while the packet is looked at. */
	if (g.rx_reply) {
		radio_prepare(DEVMODE_TX, g.tx_mode);
	}
	g.tx_at = end + (uint32_t)CYC(BLE_LL_IFS) - (uint32_t)v208_tx_cmd_to_air_cyc;
	g.tx_at_valid = 1;

	if (bad) {
		if (!stuck) {
			v208_radio_stats.rx_crc_errors++;
		}
	} else {
		v208_radio_stats.rx_ok++;
		g.rxhdr.rxinfo.flags |= BLE_MBUF_HDR_F_CRC_OK;
		if (g.enc && len && rx_decrypt(pdu)) {
			v208_radio_stats.rx_mic_errors++;
			g.rxhdr.rxinfo.flags |= BLE_MBUF_HDR_F_MIC_FAILURE;
		}
	}
	g.ks_blocks = 0;

	epoch = g.epoch;
	rc = ble_ll_rx_end(pdu, &g.rxhdr);
	if (epoch != g.epoch) {
		return; /* disabled in there */
	}
	g.tx_at_valid = 0;
	if (rc < 0 || !(g.start_armed || g.on != ON_NONE)) {
		ble_phy_disable();
	}
}

/* Transmitting --------------------------------------------------------------- */

/* The last bit is out, or was given up on. */
static V208_RAMFUNC void tx_ended(void)
{
	uint32_t end = g.tx_cmd_time + (uint32_t)v208_tx_cmd_to_air_cyc +
		       packet_cyc(g.tx_mode, g.tx_len);
	uint32_t reply = end + (uint32_t)CYC(BLE_LL_IFS);
	uint32_t epoch = g.epoch;
	bool to_rx = g.tx_trans == BLE_PHY_TRANSITION_TX_RX;

	limit_cancel();
	if (to_rx) {
		g.state = BLE_PHY_STATE_RX;
		radio_prepare(DEVMODE_RX, g.rx_mode);
		g.window_end = reply + (uint32_t)CYC(2) + preamble_to_sync(g.rx_mode) +
			       (uint32_t)v208_rx_timeout_margin_cyc;
		g.window_valid = 1;
	} else {
		g.state = BLE_PHY_STATE_IDLE;
		radio_stop();
	}

	if (g.txend_cb) {
		g.txend_cb(g.txend_arg);
	}
	if (!to_rx || epoch != g.epoch) {
		return;
	}
	start_arm(reply - (uint32_t)CYC(2) - (uint32_t)v208_rx_cmd_to_listen_cyc -
		  (uint32_t)v208_rx_open_early_cyc);
}

/* Interrupts ----------------------------------------------------------------- */

V208_RAMFUNC void v208_radio_bb_isr(void)
{
	uint32_t now = v208_port_cycles();
	uint32_t s = reg_rd(BB_STATUS) & BB_ST_W1C;

	reg_wr(BB_STATUS, s);
	reg_fence();

	if (!s) {
		v208_radio_stats.spurious_irqs++;
		return;
	}
	if (g.on != ON_RX) {
		v208_radio_stats.unexpected_bb++;
		return;
	}
	/* It has just been cleared, so remember it for rx_ended(). */
	if (s & BB_ST_CRC_BAD) {
		g.rx_crc_bad = 1;
	}
	if ((s & BB_ST_SYNC) && !g.rx_sync) {
		rx_synced(now);
	} else {
		v208_radio_stats.unexpected_bb++;
	}
}

/* TMR0 ran out. The receiver does not care, and a packet may be on its way. */
static V208_RAMFUNC void limit_reached(uint32_t now)
{
	uint32_t bb;

	if (cyc_diff(g.limit_at, now) > TMR_EARLY_CYC) {
		limit_arm(g.limit_at);
		return;
	}
	g.limit_armed = 0;

	/* Finished after all: that interrupt is pending now. */
	if (reg_rd(LL_STATUS) & (LL_ST_RX_DONE | LL_ST_TX_DONE)) {
		return;
	}
	if (g.on == ON_TX) {
		v208_radio_stats.tx_timeouts++;
		tx_ended();
		return;
	}
	if (g.on != ON_RX) {
		return;
	}
	if (g.rx_sync) {
		v208_radio_stats.rx_stuck++;
		rx_ended(now, true);
		return;
	}
	bb = reg_rd(BB_STATUS) & BB_ST_SYNC;
	if (bb) {
		reg_wr(BB_STATUS, bb);
		rx_synced(now);
		return;
	}
	v208_radio_stats.rx_timeouts++;
	ble_phy_disable();
	ble_ll_wfr_timer_exp(NULL);
}

V208_RAMFUNC void v208_radio_lle_isr(void)
{
	uint32_t now = v208_port_cycles();
	uint32_t s = reg_rd(LL_STATUS);

	reg_wr(LL_STATUS, s);
	reg_fence();

	/*
	 * One event is handled per interrupt. A command, a start timer and a time
	 * limit are never all wanted at once: what is left over in s belongs to
	 * something the handled event has just ended.
	 */
	if (g.on == ON_RX && (s & LL_ST_RX_DONE)) {
		rx_ended(now, false);
	} else if (g.on == ON_TX && (s & LL_ST_TX_DONE)) {
		v208_radio_stats.tx_ok++;
		tx_ended();
	} else if (g.start_armed && (s & LL_ST_TMR1)) {
		if (cyc_diff(g.start_at, now) > v208_tx_timer_lead_cyc + TMR_EARLY_CYC) {
			start_arm(g.start_at);
		} else {
			start_now();
		}
	} else if (g.limit_armed && (s & LL_ST_TMR0)) {
		limit_reached(now);
	} else if (s) {
		v208_radio_stats.unexpected_lle++;
	} else {
		v208_radio_stats.spurious_irqs++;
	}
}

/* ble_phy.h ------------------------------------------------------------------ */

int ble_phy_init(void)
{
	v208_port_radio_irq_disable();
	v208_port_radio_clock_enable();

	memset(&g, 0, sizeof(g));
	g.tx_mode = BLE_PHY_MODE_1M;
	g.rx_mode = BLE_PHY_MODE_1M;
	g.enc_hdr_mask = BLE_LL_PDU_HEADERMASK_DATA;

	/* iSLERInit; also runs again on every HCI reset. */
	dev_init();
	set_dev_mode(DEVMODE_TUNE);
	tune_tx();
	tune_rx();

	ble_phy_disable();
	v208_port_radio_irq_enable();
	return 0;
}

V208_RAMFUNC void ble_phy_disable(void)
{
	os_sr_t sr;

	OS_ENTER_CRITICAL(sr);
	g.epoch++;
	g.state = BLE_PHY_STATE_IDLE;
	g.start_armed = 0;
	g.limit_armed = 0;
	g.window_valid = 0;
	g.tx_at_valid = 0;
	g.rx_sync = 0;
	g.rx_begun = 0;
	g.ks_blocks = 0;
	radio_stop();
	reg_wr(LL_TMR0, TMR_PARKED);
	reg_wr(LL_TMR1, TMR_PARKED);
	clear_status();
	OS_EXIT_CRITICAL(sr);
}

/* The radio half of iSLERLinkConfig, and iSLERSetChannel. */
V208_RAMFUNC int ble_phy_setchan(uint8_t chan, uint32_t access_addr, uint32_t crcinit)
{
	if (chan >= BLE_PHY_NUM_CHANS) {
		return BLE_PHY_ERR_INV_PARAM;
	}
	if (g.state != BLE_PHY_STATE_IDLE) {
		ble_phy_disable();
	}
	if (v208_crcinit_swap) {
		crcinit = (crcinit & 0xffu) << 16 | (crcinit & 0xff00u) | (crcinit >> 16 & 0xffu);
	}
	g.chan = chan;
	g.access_addr = access_addr;

	reg_clr(RF_RF11, 0x2u);
	reg_wr(BB_CTRL_CFG, (reg_rd(BB_CTRL_CFG) & 0xffffff80u) | chan);
	reg_wr(BB_ACCESS_ADDR, access_addr);
	reg_wr(BB_CRCINIT, crcinit & 0xffffffu);
	reg_clr(LL_LL1, LL_LL1_AUTO);
	return 0;
}

V208_RAMFUNC void ble_phy_mode_set(uint8_t tx_phy_mode, uint8_t rx_phy_mode)
{
	/* Takes effect at the next mode switch. */
	g.tx_mode = tx_phy_mode;
	g.rx_mode = rx_phy_mode;
}

/* cputime: the first preamble bit is on air. */
V208_RAMFUNC int ble_phy_tx_set_start_time(uint32_t cputime, uint8_t rem_usecs)
{
	uint32_t at;
	os_sr_t sr;
	int rc = 0;

	OS_ENTER_CRITICAL(sr);
	if (g.state != BLE_PHY_STATE_IDLE) {
		ble_phy_disable();
	}
	at = cyc_from_cputime(cputime) + rem_usecs * V208_CYCLES_PER_US -
	     (uint32_t)v208_tx_cmd_to_air_cyc;
	if (cyc_diff(at, v208_port_cycles()) <
	    v208_tx_settle_min_cyc + v208_tx_time_left_min_cyc) {
		v208_radio_stats.tx_late++;
		ble_phy_disable();
		rc = BLE_PHY_ERR_TX_LATE;
	} else {
		/* Settles while ble_phy_tx() builds the packet. */
		radio_prepare(DEVMODE_TX, g.tx_mode);
		g.tx_at = at;
		g.tx_at_valid = 1;
	}
	OS_EXIT_CRITICAL(sr);
	return rc;
}

/* cputime: the receiver is listening. */
V208_RAMFUNC int ble_phy_rx_set_start_time(uint32_t cputime, uint8_t rem_usecs)
{
	uint32_t at;
	os_sr_t sr;
	int rc = 0;

	OS_ENTER_CRITICAL(sr);
	if (g.state != BLE_PHY_STATE_IDLE) {
		ble_phy_disable();
	}
	at = cyc_from_cputime(cputime) + rem_usecs * V208_CYCLES_PER_US;
	if (cyc_diff(at, v208_port_cycles()) < v208_rx_cmd_to_listen_cyc) {
		v208_radio_stats.rx_late++;
		ble_phy_disable();
		rc = BLE_PHY_ERR_RX_LATE;
	} else {
		g.state = BLE_PHY_STATE_RX;
		g.window_valid = 0;
		g.rx_open_at = at;
		radio_prepare(DEVMODE_RX, g.rx_mode);
		start_arm(at - (uint32_t)v208_rx_cmd_to_listen_cyc -
			  (uint32_t)v208_rx_open_early_cyc);
	}
	OS_EXIT_CRITICAL(sr);
	return rc;
}

/*
 * wfr_usecs is how long after the start time a packet may begin. The window
 * after our own transmissions is set in tx_ended() without being asked for.
 */
V208_RAMFUNC void ble_phy_wfr_enable(int txrx, uint8_t tx_phy_mode, uint32_t wfr_usecs)
{
	os_sr_t sr;

	(void)tx_phy_mode;
	if (txrx != BLE_PHY_WFR_ENABLE_RX) {
		return;
	}
	OS_ENTER_CRITICAL(sr);
	if (g.state == BLE_PHY_STATE_RX) {
		g.window_end = g.rx_open_at + wfr_usecs * V208_CYCLES_PER_US +
			       preamble_to_sync(g.rx_mode) + (uint32_t)v208_rx_timeout_margin_cyc;
		g.window_valid = 1;
		if (g.on == ON_RX && !g.rx_sync) {
			limit_arm(g.window_end);
		}
	}
	OS_EXIT_CRITICAL(sr);
}

V208_RAMFUNC void ble_phy_restart_rx(void)
{
	os_sr_t sr;

	OS_ENTER_CRITICAL(sr);
	ble_phy_disable();
	g.state = BLE_PHY_STATE_RX;
	radio_prepare(DEVMODE_RX, g.rx_mode);
	start_arm(v208_port_cycles());
	OS_EXIT_CRITICAL(sr);
}

/*
 * Sends at the time set by ble_phy_tx_set_start_time() or, from within
 * ble_ll_rx_end(), 150 us after the received packet.
 */
V208_RAMFUNC int ble_phy_tx(ble_phy_tx_pducb_t pducb, void *pducb_arg, uint8_t end_trans)
{
	uint8_t *pdu = (uint8_t *)g_txbuf;
	bool reply = g.state == BLE_PHY_STATE_RX;
	uint8_t hdr = 0;
	uint32_t len;
	int32_t left;

	if (!g.tx_at_valid || g.start_armed || g.on != ON_NONE) {
		ble_phy_disable();
		return BLE_PHY_ERR_RADIO_STATE;
	}
	if (end_trans != BLE_PHY_TRANSITION_NONE && end_trans != BLE_PHY_TRANSITION_TX_RX) {
		ble_phy_disable();
		return BLE_PHY_ERR_INV_PARAM;
	}
	if (g.dev_mode != DEVMODE_TX) {
		radio_prepare(DEVMODE_TX, g.tx_mode);
	}

	len = pducb(pdu + PDU_HDR_LEN, pducb_arg, &hdr);
	if (g.enc && len) {
		if (len > V208_CCM_MAX_LEN ||
		    v208_ccm_encrypt(&g.ccm, hdr & g.enc_hdr_mask, pdu + PDU_HDR_LEN, len)) {
			ble_phy_disable();
			return BLE_PHY_ERR_INV_PARAM;
		}
		len += V208_CCM_MIC_LEN;
	}
	pdu[0] = hdr;
	pdu[1] = (uint8_t)len;
	reg_wr(LL_TXBUF, (uint32_t)(uintptr_t)g_txbuf);

	left = cyc_diff(g.tx_at, v208_port_cycles());
	if (reply && left < v208_radio_stats.reply_time_left) {
		v208_radio_stats.reply_time_left = left;
	}
	if (left < v208_tx_time_left_min_cyc ||
	    cyc_diff(g.tx_at, g.mode_since) < v208_tx_settle_min_cyc) {
		v208_radio_stats.tx_late++;
		ble_phy_disable();
		return BLE_PHY_ERR_TX_LATE;
	}

	g.tx_at_valid = 0;
	g.tx_len = (uint8_t)len;
	g.tx_trans = end_trans;
	g.state = BLE_PHY_STATE_TX;
	start_arm(g.tx_at);
	return 0;
}

V208_RAMFUNC void ble_phy_set_txend_cb(ble_phy_tx_end_func txend_cb, void *arg)
{
	g.txend_cb = txend_cb;
	g.txend_arg = arg;
}

/* The buffers from ble_ll_rxpdu_alloc() are word aligned, and whole words long. */
V208_RAMFUNC void ble_phy_rxpdu_copy(uint8_t *dptr, struct os_mbuf *rxpdu)
{
	const word_alias *src = (const void *)dptr;
	uint32_t left = OS_MBUF_PKTLEN(rxpdu);
	struct ble_mbuf_hdr *hdr = BLE_MBUF_HDR_PTR(rxpdu);
	const word_alias *hdr_src = (const void *)&g.rxhdr;
	word_alias *hdr_dst = (void *)hdr;
	struct os_mbuf *om = rxpdu;
	uint32_t room, n, i;
	word_alias *dst;

	while (left && om) {
		room = (om->om_omp->omp_databuf_len & ~3u) -
		       (uint32_t)(om->om_data - om->om_databuf);
		n = left < room ? left : room;
		dst = (void *)om->om_data;
		for (i = 0; i < n; i += 4u) {
			*dst++ = *src++;
		}
		om->om_len = (uint16_t)n;
		left -= n;
		om = SLIST_NEXT(om, om_next);
	}

	/*
	 * With what the controller has added to it since ble_ll_rx_start(). Word
	 * by word, because assigning it makes the compiler call memcpy() in flash.
	 */
	_Static_assert(sizeof(*hdr) % 4u == 0u, "copied as words");
	for (i = 0; i < sizeof(*hdr) / 4u; i++) {
		hdr_dst[i] = hdr_src[i];
	}
}

/* The dBm value of a power code is unknown, so there is one level, called 0. */
int ble_phy_tx_power_round(int dbm)
{
	(void)dbm;
	return 0;
}

V208_RAMFUNC int ble_phy_tx_power_set(int dbm)
{
	(void)dbm;
	set_power();
	return 0;
}

V208_RAMFUNC void ble_phy_encrypt_enable(const uint8_t *key)
{
	v208_ccm_set_key(&g.ccm, key);
	g.ks_blocks = 0;
	g.enc = 1;
}

V208_RAMFUNC void ble_phy_encrypt_header_mask_set(uint8_t mask)
{
	g.enc_hdr_mask = mask;
}

V208_RAMFUNC void ble_phy_encrypt_iv_set(const uint8_t *iv)
{
	v208_ccm_set_iv(&g.ccm, iv);
	g.ks_blocks = 0;
}

V208_RAMFUNC void ble_phy_encrypt_counter_set(uint64_t counter, uint8_t dir_bit)
{
	v208_ccm_set_counter(&g.ccm, counter, dir_bit);
	g.ks_blocks = 0;
}

V208_RAMFUNC void ble_phy_encrypt_disable(void)
{
	g.enc = 0;
	g.ks_blocks = 0;
}

V208_RAMFUNC int ble_phy_rx_started(void)
{
	return g.on == ON_RX && (g.rx_sync || (reg_rd(BB_STATUS) & BB_ST_SYNC));
}

V208_RAMFUNC uint8_t ble_phy_xcvr_state_get(void)
{
	return (uint8_t)reg_rd(LL_CMD);
}

V208_RAMFUNC uint32_t ble_phy_access_addr_get(void)
{
	return g.access_addr;
}

uint8_t ble_phy_max_data_pdu_pyld(void)
{
	return V208_CCM_MAX_LEN;
}

/* No hardware resolving list, see ble_hw.c. */
V208_RAMFUNC void ble_phy_resolv_list_enable(void)
{
}

V208_RAMFUNC void ble_phy_resolv_list_disable(void)
{
}

/* The crystal belongs to the system and is always on. */
void ble_phy_rfclk_enable(void)
{
}

void ble_phy_rfclk_disable(void)
{
}
