/*
 * SPDX-License-Identifier: MIT
 *
 * CH585 implementation of NimBLE's controller/ble_phy.h.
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
 * A reply has to be on air 150 us after the packet, and the radio needs 97 us
 * of that from the transmit command to the preamble. So the command is given at
 * its exact time with a dummy packet, the controller then decides, and only when
 * the reply is there is the radio pointed at it. See NOTES.md.
 *
 * The option keeps the compiler from turning loops into calls to memcpy() in
 * flash.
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

#include "ch585_radio.h"
#include "ch585_time.h"

#define ch585_ccm_aes_start ch585_aes_start
#define ch585_ccm_aes_finish ch585_aes_finish
#include "ch585_ccm.h"

_Static_assert(XCVR_TX_SCHED_DELAY_USECS <= 255, "the controller keeps this in a uint8_t");
_Static_assert(MYNEWT_VAL(OS_CPUTIME_FREQ) == 1000000, "os_cputime must count microseconds");

/* Tunable constants. NOTES.md says what each one does and when to change it. */
volatile int32_t ch585_tx_cmd_to_air_cyc = CYC(97);           /* measured */
volatile int32_t ch585_tx_late_max_cyc = CYC(1);
volatile int32_t ch585_tx_time_left_min_cyc = CYC(5);
volatile int32_t ch585_tx_timer_lead_cyc = CYC(50);
volatile int32_t ch585_tx_cmd_poll_cyc = CYC(8);
volatile int32_t ch585_tx_header_by_cyc = CYC(95);            /* 100 us measured to work */
volatile int32_t ch585_tx_data_ahead_cyc = CYC(40);           /* measured to be enough */
volatile int32_t ch585_rx_cmd_to_listen_cyc = CYC(81);        /* measured */
volatile int32_t ch585_rx_open_early_cyc = CYC(20);
volatile int32_t ch585_reply_open_early_cyc = CYC(40);
volatile int32_t ch585_rx_end_delay_1m_cyc = CYC_X10(56);     /* measured */
volatile int32_t ch585_rx_end_delay_2m_cyc = CYC(4);          /* guess */
volatile int32_t ch585_sync_to_end_1m_cyc = -CYC_X10(174);    /* measured */
volatile int32_t ch585_sync_to_end_2m_cyc = -CYC_X10(87);     /* guess: half of 1M */
volatile int32_t ch585_sync_slack_2m_cyc = CYC(4);
volatile int32_t ch585_sync_to_header_1m_cyc = CYC_X10(134);  /* measured */
volatile int32_t ch585_sync_to_header_2m_cyc = 0;             /* 0: do not use */
volatile int32_t ch585_sync_to_empty_1m_cyc = CYC_X10(222);   /* measured */
volatile int32_t ch585_sync_to_empty_2m_cyc = 0;              /* 0: do not use */
volatile int32_t ch585_header_wait_max_cyc = CYC(55);         /* past the end of 4 bytes */
volatile int32_t ch585_rx_timeout_margin_cyc = CYC(20);
volatile int32_t ch585_watchdog_cyc = CYC(200);
volatile int32_t ch585_tx_power_code = 0x12;                  /* 6 bits, dBm unknown */
volatile int32_t ch585_crcinit_swap = 0;

volatile struct ch585_radio_stats ch585_radio_stats = {
	.reply_cmd_left = INT32_MAX,
	.reply_header_left = INT32_MAX,
	.reply_data_left = INT32_MAX,
};

/* Far enough away never to arrive while anything is going on. */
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
/*
 * First word of the dummy packet: 255 bytes long, more than 2 ms on air. Should
 * the controller ever take so long that the radio starts on it, it is cut off
 * long before its CRC, so nobody can take it for a packet.
 */
#define DUMMY_HEADER 0x0000ff00u
/* So much of a reply's payload has to be final before the radio is shown it. */
#define COMMIT_LEN 16u

typedef uint32_t __attribute__((may_alias)) word_alias;

enum radio_on {
	ON_NONE = 0, /* no command running */
	ON_RX,
	ON_TX,
	ON_RAMP, /* transmitting, but with the dummy packet: nothing decided yet */
};

static uint32_t g_rxbuf[RXBUF_LEN / 4u] __attribute__((aligned(4)));
static uint32_t g_txbuf[TXBUF_LEN / 4u] __attribute__((aligned(4)));
static uint32_t g_dummy[TXBUF_LEN / 4u] __attribute__((aligned(4)));
/* What is to be encrypted. It never goes where the radio could send it. */
static uint32_t g_plain[TXBUF_LEN / 4u] __attribute__((aligned(4)));
static uint32_t g_ks[CH585_CCM_KS_BLOCKS][4];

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
	struct ch585_ccm ccm;

	/* What the driver is doing. */
	uint8_t state;       /* BLE_PHY_STATE_* */
	uint8_t on;          /* enum radio_on */
	uint8_t start_armed; /* TMR1 is running towards start_at */
	uint8_t limit_armed; /* TMR0 is running towards limit_at */
	uint8_t tx_at_valid; /* a transmission has been scheduled, not yet built */
	uint8_t tx_trans;
	uint8_t tx_len;      /* on air, with the MIC */
	uint8_t window_valid;
	uint32_t epoch;      /* changes whenever the radio is disabled */
	uint32_t start_at;   /* when to write the command */
	uint32_t limit_at;
	uint32_t tx_at;      /* when to write the next transmit command */
	uint32_t tx_cmd_time;
	uint32_t rx_open_at;
	uint32_t window_end; /* give up if bit 6 has not come by then */

	/* The reply being prepared. */
	uint8_t cmd_due;     /* the command has yet to be given, at tx_at */
	uint8_t cmd_missed;  /* it could not be given in time */
	uint8_t committed;   /* the radio has been pointed at the reply */
	uint32_t stored;     /* payload bytes of it that are final */

	/* The packet being received. */
	uint8_t rx_sync;     /* bit 6 was seen */
	uint8_t rx_begun;    /* the controller has been told */
	uint8_t rx_reply;    /* the controller may want to answer */
	uint8_t rx_crc_bad;
	uint8_t ks_blocks;   /* valid blocks in g_ks */
	uint32_t sync_time;  /* interrupt 20, corrected if we were late for it */
	uint32_t sync_seen;  /* interrupt 20, as we saw it */
	struct ble_mbuf_hdr rxhdr;
} g;

/* Registers kept over deep sleep. */
static struct {
	uint32_t bb[BB_WORDS];
	uint32_t rf[RF_WORDS];
	uint32_t ll[LL_WORDS];
	uint8_t valid;
} g_saved;

/* On air, per PHY ------------------------------------------------------------ */

CH585_INLINE bool is_2m(uint8_t mode)
{
	return mode == BLE_PHY_MODE_2M;
}

CH585_INLINE uint32_t bytes_cyc(uint8_t mode, uint32_t bytes)
{
	return bytes_us_cyc(is_2m(mode), bytes);
}

/* Preamble and access address. */
CH585_INLINE uint32_t syncword_len(uint8_t mode)
{
	return is_2m(mode) ? BLE_LL_PDU_PREAMBLE_2M_LEN + BLE_LL_PDU_AA_LEN
			   : BLE_LL_PDU_PREAMBLE_1M_LEN + BLE_LL_PDU_AA_LEN;
}

CH585_INLINE uint32_t packet_cyc(uint8_t mode, uint32_t len)
{
	return bytes_cyc(mode, syncword_len(mode) + PDU_HDR_LEN + len + PDU_CRC_LEN);
}

CH585_INLINE int32_t rx_end_delay(uint8_t mode)
{
	return is_2m(mode) ? ch585_rx_end_delay_2m_cyc : ch585_rx_end_delay_1m_cyc;
}

/* From interrupt 20 to "received", for this length on air. */
CH585_INLINE uint32_t sync_to_end(uint8_t mode, uint32_t len)
{
	return bytes_cyc(mode, len + PDU_HDR_LEN + PDU_CRC_LEN) +
	       (uint32_t)(is_2m(mode) ? ch585_sync_to_end_2m_cyc : ch585_sync_to_end_1m_cyc);
}

/* From the first preamble bit on air to interrupt 20. */
CH585_INLINE uint32_t preamble_to_sync(uint8_t mode)
{
	return packet_cyc(mode, 0) + (uint32_t)rx_end_delay(mode) - sync_to_end(mode, 0);
}

/* Radio, adapted from iSLER.h ------------------------------------------------ */

/* iSLERSetMode */
CH585_INLINE void set_dev_mode(uint32_t mode)
{
	if (mode) {
		reg_wr(BB_CTRL_CFG, (reg_rd(BB_CTRL_CFG) & 0xfffffcffu) | 0x280u);
		reg_set(RF_RF2, 0x330000u);
	} else {
		reg_wr(BB_CTRL_CFG, (reg_rd(BB_CTRL_CFG) & 0xfffffcffu) | 0x100u);
		reg_wr(RF_RF2, reg_rd(RF_RF2) & 0xffcdffffu);
	}
	reg_wr(LL_CTRL_MOD, mode | 0x30000u);
}

/* iSLERStop */
static CH585_RAMFUNC void radio_stop(void)
{
	set_dev_mode(DEVMODE_OFF);
	if (reg_rd(LL_CMD) & (LL_CMD_RX | LL_CMD_TX)) {
		reg_clr(LL_CTRL_MOD, 0x700u);
		reg_set(LL_CMD, LL_CMD_STOP);
	}
	if (g.on == ON_RAMP &&
	    cyc_diff(ch585_port_cycles(), g.tx_cmd_time) > ch585_tx_cmd_to_air_cyc) {
		ch585_radio_stats.tx_cut_on_air++;
	}
	g.on = ON_NONE;
}

/*
 * The modem part of iSLERLinkConfig, then the first half of iSLERLinkTX /
 * iSLERLinkRX: everything but the command. Switching the mode overwrites the
 * PHY bit, so that has to come last.
 */
static CH585_RAMFUNC void radio_prepare(uint32_t dev_mode, uint8_t phy_mode)
{
	bool two_m = is_2m(phy_mode);

	radio_stop();
	reg_wr(BB_BB6, (reg_rd(BB_BB6) & 0xfffffc00u) | (two_m ? 0x13au : 0x132u));
	reg_wr(BB_BB4, (reg_rd(BB_BB4) & 0x00ffffffu) | (two_m ? 0x78000000u : 0x7f000000u));
	set_dev_mode(dev_mode);
	reg_wr(BB_CTRL_CFG, (reg_rd(BB_CTRL_CFG) & ~BB_CFG_2M) | (two_m ? BB_CFG_2M : 0u));
}

/* From iSLERDevInit. */
static CH585_RAMFUNC void set_power(void)
{
	uint32_t code = (uint32_t)ch585_tx_power_code & 0x3fu;
	uint32_t rf23 = reg_rd(RF_RF23);

	reg_wr(BB_CTRL_TX, (reg_rd(BB_CTRL_TX) & 0x81ffffffu) | code << 25);
	if (code < 29u) {
		rf23 = (rf23 & 0xf8ffffffu) | 0x1000000u;
	} else if (code < 35u) {
		rf23 = (rf23 & 0xf8ffffffu) | 0x3000000u;
	} else if (code < 59u) {
		rf23 = (rf23 & 0xf8ffffffu) | 0x5000000u;
	} else {
		rf23 |= 0x7000000u;
	}
	reg_wr(RF_RF23, rf23);
}

/* iSLERDevInit */
static void dev_init(void)
{
	reg_wr(LL_LL21, 0u);
	reg_wr(LL_INT_EN, LL_INT_EN_ALL);
	reg_wr(LL_RXBUF, (uint32_t)(uintptr_t)g_rxbuf);
	reg_wr(LL_STATUS, 0xffffffffu);
	reg_wr(RF_RF10, 0x480u);
	reg_set(BB_CTRL_CFG, 0x800000u);
	reg_wr(BB_STATUS, BB_ST_CLEAR);
	reg_wr(BB_BB13, 0x50u);
	set_power();
	reg_wr(BB_BB15, 0x2020cu);
	reg_wr(BB_BB4, (reg_rd(BB_BB4) & 0xffffffc0u) | 0xeu);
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
			ch585_radio_stats.tune_timeouts++;
			break;
		}
	}
	co = reg_rd(RF_TXCTUNE_CO_CTRL) & 0x3fu;
	ga = (reg_rd(RF_TXCTUNE_GA_CTRL) >> 10) & 0x7fu;
	return ga << 24 | co;
}

/* iSLERTXTune. The arithmetic is unsigned there too. */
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
		reg_wr(RF_TXCTUNE_CO(i), ch585_ccm_bytes32(&co[4u * i]));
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
		reg_wr(RF_TXCTUNE_GA(i), ch585_ccm_bytes32(&ga[4u * i]));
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
			ch585_radio_stats.tune_timeouts++;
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

CH585_INLINE void clear_status(void)
{
	reg_wr(BB_STATUS, BB_ST_CLEAR);
	reg_wr(LL_STATUS, 0xffffffffu);
	reg_fence();
}

/* Keep the least value ever seen. */
CH585_INLINE void keep_least(volatile int32_t *least, int32_t val)
{
	if (val < *least) {
		*least = val;
	}
}

CH585_INLINE void keep_most(volatile int32_t *most, int32_t val)
{
	if (val > *most) {
		*most = val;
	}
}

/*
 * Load a timer to run out in about this many cycles, then drop an event left by
 * whatever it was doing before. Four ticks at least, so that the new event
 * cannot be the one dropped.
 */
CH585_INLINE void timer_run(uint32_t reg, uint32_t status_bit, int32_t cycles)
{
	uint32_t ticks = cycles > 0 ? cyc_ticks((uint32_t)cycles) : 0u;

	reg_wr(reg, ticks < 4u ? 4u : ticks);
	reg_wr(LL_STATUS, status_bit);
}

/* TMR0: how long the running command may take. */
static CH585_RAMFUNC void limit_arm(uint32_t at)
{
	g.limit_at = at;
	g.limit_armed = 1;
	timer_run(LL_TMR0, LL_ST_TMR0, cyc_diff(at, ch585_port_cycles()) + CYC(1));
}

CH585_INLINE void limit_cancel(void)
{
	g.limit_armed = 0;
	reg_wr(LL_TMR0, TMR_PARKED);
	reg_wr(LL_STATUS, LL_ST_TMR0);
}

/* Give up if "sent" has not come long after it should have. */
CH585_INLINE void limit_arm_tx(void)
{
	limit_arm(g.tx_cmd_time + (uint32_t)ch585_tx_cmd_to_air_cyc +
		  packet_cyc(g.tx_mode, g.tx_len) + (uint32_t)ch585_watchdog_cyc);
}

/*
 * The second half of iSLERLinkTX, after radio_prepare(). Waits for the exact
 * cycle. If that has passed already the command is not given, and the result is
 * nonzero.
 */
static CH585_RAMFUNC int tx_command(uint32_t at)
{
	int32_t late;

	reg_set(BB_CTRL_CFG, BB_CFG_START_TX);
	reg_clr(BB_CTRL_TX, 0x3u);
	clear_status();
	do {
		late = cyc_diff(ch585_port_cycles(), at);
	} while (late < 0);
	keep_most(&ch585_radio_stats.tx_worst_late, late);
	if (late > ch585_tx_late_max_cyc) {
		return -1;
	}
	reg_wr(LL_CMD, LL_CMD_TX);
	g.tx_cmd_time = ch585_port_cycles();
	return 0;
}

/* Nonzero if it was a transmission and is too late: nothing was started. */
static CH585_RAMFUNC int start_now(void)
{
	g.start_armed = 0;
	reg_wr(LL_TMR1, TMR_PARKED);

	if (g.state == BLE_PHY_STATE_TX) {
		radio_prepare(DEVMODE_TX, g.tx_mode);
		if (tx_command(g.start_at)) {
			return -1;
		}
		g.on = ON_TX;
		limit_arm_tx();
		return 0;
	}

	radio_prepare(DEVMODE_RX, g.rx_mode);
	g_rxbuf[0] = NO_HEADER;
	g.rx_sync = 0;
	g.rx_begun = 0;
	g.rx_reply = 0;
	g.rx_crc_bad = 0;
	clear_status();
	g.on = ON_RX;
	reg_wr(LL_CMD, LL_CMD_RX);
	keep_most(&ch585_radio_stats.rx_worst_late, cyc_diff(ch585_port_cycles(), g.start_at));
	if (g.window_valid) {
		limit_arm(g.window_end);
	}
	return 0;
}

/* How long before start_at the timer has to wake us. */
CH585_INLINE int32_t start_lead(void)
{
	return g.state == BLE_PHY_STATE_TX ? ch585_tx_timer_lead_cyc : 0;
}

/* TMR1: when to start. A transmission is woken early and then waits exactly. */
static CH585_RAMFUNC int start_arm(uint32_t at)
{
	int32_t left;

	g.start_at = at;
	g.start_armed = 1;
	left = cyc_diff(at, ch585_port_cycles()) - start_lead();
	if (left < CYC(2)) {
		return start_now();
	}
	timer_run(LL_TMR1, LL_ST_TMR1, left);
	return 0;
}

/* Replying ------------------------------------------------------------------- */

/* Start the radio's ramp-up at tx_at, with nothing to send yet. */
static CH585_RAMFUNC void reply_command(void)
{
	g.cmd_due = 0;
	reg_wr(LL_TXBUF, (uint32_t)(uintptr_t)g_dummy);
	if (tx_command(g.tx_at)) {
		g.cmd_missed = 1;
		radio_stop();
		return;
	}
	g.on = ON_RAMP;
}

/* Called between blocks while decrypting, so that the command is not missed. */
static CH585_RAMFUNC int reply_poll(uint32_t done)
{
	(void)done;
	if (g.cmd_due && cyc_diff(g.tx_at, ch585_port_cycles()) < ch585_tx_cmd_poll_cyc) {
		reply_command();
	}
	return 0;
}

static CH585_RAMFUNC int no_step(uint32_t done)
{
	(void)done;
	return 0;
}

/* Point the radio at the reply, if it has not begun to read the dummy. */
static CH585_RAMFUNC int reply_commit(void)
{
	int32_t left;

	reg_fence();
	left = ch585_tx_header_by_cyc - cyc_diff(ch585_port_cycles(), g.tx_cmd_time);
	keep_least(&ch585_radio_stats.reply_header_left, left);
	if (left < 0) {
		ch585_radio_stats.tx_header_late++;
		return -1;
	}
	reg_wr(LL_TXBUF, (uint32_t)(uintptr_t)g_txbuf);
	g.committed = 1;
	return 0;
}

/*
 * The first `done` bytes of the encrypted payload are final. Once the radio has
 * been shown the packet, each block has to be there some time before its first
 * byte is due on air, or the whole packet is called off.
 */
static CH585_RAMFUNC int tx_stored(uint32_t done)
{
	uint32_t due;
	int32_t left;

	if (g.on != ON_RAMP) {
		return 0; /* scheduled: all of it is ready before the command */
	}
	if (!g.committed) {
		if (done < COMMIT_LEN && done < g.tx_len) {
			return 0;
		}
		g.stored = done;
		return reply_commit();
	}
	reg_fence();
	due = g.tx_cmd_time + (uint32_t)ch585_tx_cmd_to_air_cyc +
	      bytes_cyc(g.tx_mode, syncword_len(g.tx_mode) + PDU_HDR_LEN + g.stored) -
	      (uint32_t)ch585_tx_data_ahead_cyc;
	left = cyc_diff(due, ch585_port_cycles());
	keep_least(&ch585_radio_stats.reply_data_left, left);
	if (left < 0) {
		ch585_radio_stats.tx_data_late++;
		return -1;
	}
	g.stored = done;
	return 0;
}

/* Receiving ------------------------------------------------------------------ */

/* Tell the controller a packet has begun. Nonzero if the radio is off after it. */
static CH585_RAMFUNC int rx_begin(void)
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

/* Bit 6 cannot have come later than this. */
CH585_INLINE void synced_by(uint32_t t)
{
	if (cyc_diff(g.sync_time, t) > 0) {
		g.sync_time = t;
	}
}

/* Bit 6: our access address was heard. The header is not in RAM yet. */
static CH585_RAMFUNC void rx_synced(uint32_t now)
{
	const uint8_t *pdu = (const uint8_t *)g_rxbuf;
	volatile uint32_t *first = g_rxbuf;
	bool two_m = is_2m(g.rx_mode);
	int32_t delay;
	uint32_t t, len, to_end;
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
		t = ch585_port_cycles();
		if (*first != NO_HEADER) {
			break;
		}
		if (ended || cyc_diff(t, now) > ch585_header_wait_max_cyc) {
			/* rx_ended() will deal with it. */
			limit_arm(now + sync_to_end(g.rx_mode, 255u) +
				  (uint32_t)ch585_watchdog_cyc);
			return;
		}
	}

	ch585_radio_stats.rx_sync_to_header[two_m] = cyc_diff(t, now);

	/*
	 * This interrupt is served some 7 us after bit 6, or later. The arrival of
	 * the header tells when bit 6 really came. An empty packet does not fill
	 * the first word, which then comes only at the end of the packet.
	 */
	len = pdu[1];
	if (len) {
		delay = two_m ? ch585_sync_to_header_2m_cyc : ch585_sync_to_header_1m_cyc;
	} else {
		delay = two_m ? ch585_sync_to_empty_2m_cyc : ch585_sync_to_empty_1m_cyc;
	}
	if (delay > 0) {
		synced_by(t - (uint32_t)delay);
	}
	/*
	 * When the first word comes with 1 to 4 bytes has not been measured, and it
	 * may be late too. These packets are rare and soon over: see them end.
	 */
	if (!two_m && len && len <= 4u) {
		to_end = sync_to_end(g.rx_mode, len);
		while (cyc_diff(t, now) < (int32_t)to_end) {
			ended = (reg_rd(LL_STATUS) & LL_ST_RX_DONE) != 0u;
			t = ch585_port_cycles();
			if (ended) {
				synced_by(t - to_end);
				break;
			}
		}
	}

	limit_arm(g.sync_time + sync_to_end(g.rx_mode, len) + (uint32_t)ch585_watchdog_cyc);
	if (rx_begin()) {
		return;
	}

	/* The payload is still on its way; use the time for its keystream. */
	if (g.enc && len > CH585_CCM_MIC_LEN) {
		len -= CH585_CCM_MIC_LEN;
		if (!ch585_ccm_keystream(&g.ccm, g_ks, len, no_step)) {
			g.ks_blocks = (uint8_t)(1u + (len + 15u) / 16u);
		}
	}
}

/* Decrypt in place and take the MIC off the length. Nonzero on a wrong MIC. */
static CH585_RAMFUNC int rx_decrypt(uint8_t *pdu)
{
	uint32_t len = pdu[1];
	int err = 0;

	/* 1 to 4 bytes cannot be: empty packets are not encrypted. */
	len = len > CH585_CCM_MIC_LEN ? len - CH585_CCM_MIC_LEN : 0u;
	if (len) {
		if (g.ks_blocks < 1u + (len + 15u) / 16u) {
			err = ch585_ccm_keystream(&g.ccm, g_ks, len, reply_poll);
		}
		err |= ch585_ccm_decrypt(&g.ccm, g_ks, pdu[0] & g.enc_hdr_mask,
					 pdu + PDU_HDR_LEN, len, reply_poll);
	}
	pdu[1] = (uint8_t)len;
	if (len && !err) {
		return 0;
	}
	/*
	 * The controller looks at the opcode before it looks at the MIC flag. Do
	 * not let it act on noise; 0xff is not an opcode. The rest is dropped.
	 */
	pdu[PDU_HDR_LEN] = 0xff;
	return -1;
}

/* A packet is complete, or was given up on (stuck). */
static CH585_RAMFUNC void rx_ended(uint32_t now, bool stuck)
{
	uint8_t *pdu = (uint8_t *)g_rxbuf;
	uint32_t bb = reg_rd(BB_STATUS);
	uint32_t epoch, len, end;
	bool bad, footer_bad;
	int rc;

	reg_wr(BB_STATUS, bb);
	limit_cancel();
	reg_fence();

	bad = g.rx_crc_bad || (bb & BB_ST_CRC_BAD);
	if (*(volatile uint32_t *)g_rxbuf == NO_HEADER) {
		ch585_radio_stats.rx_no_header++;
		g_rxbuf[0] = 0x000000ffu; /* reserved type, no payload */
		bad = true;
	} else if (!stuck) {
		footer_bad = (pdu[pdu[1] + 5u] & FOOTER_CRC_BAD) != 0u;
		if (footer_bad != bad) {
			ch585_radio_stats.rx_crc_disagree++;
			bad = true;
		}
	}
	bad = bad || stuck;
	len = pdu[1];

	/*
	 * When did it leave the air? Count from interrupt 20, unless this
	 * interrupt came earlier than that allows. Being kept waiting makes either
	 * of them late, never early.
	 */
	end = now;
	if (g.rx_sync) {
		if (!bad) {
			ch585_radio_stats.rx_sync_to_end[is_2m(g.rx_mode)] =
				cyc_diff(now, g.sync_seen) -
				(int32_t)bytes_cyc(g.rx_mode, len + PDU_HDR_LEN + PDU_CRC_LEN);
		}
		end = g.sync_time + sync_to_end(g.rx_mode, len) +
		      (uint32_t)(is_2m(g.rx_mode) ? ch585_sync_slack_2m_cyc : 0);
		if (cyc_diff(end, now) > 0) {
			end = now;
		}
	} else {
		if (!(bb & BB_ST_SYNC)) {
			ch585_radio_stats.rx_no_sync++;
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

	g.cmd_missed = 0;
	g.committed = 0;
	if (g.rx_reply) {
		radio_prepare(DEVMODE_TX, g.tx_mode);
		g.tx_at = end + (uint32_t)CYC(BLE_LL_IFS) - (uint32_t)ch585_tx_cmd_to_air_cyc;
		g.cmd_due = 1;
		keep_least(&ch585_radio_stats.reply_cmd_left,
			   cyc_diff(g.tx_at, ch585_port_cycles()));
		(void)reply_poll(0);
	}

	if (bad) {
		if (!stuck) {
			ch585_radio_stats.rx_crc_errors++;
		}
	} else {
		ch585_radio_stats.rx_ok++;
		g.rxhdr.rxinfo.flags |= BLE_MBUF_HDR_F_CRC_OK;
		if (g.enc && len && rx_decrypt(pdu)) {
			ch585_radio_stats.rx_mic_errors++;
			g.rxhdr.rxinfo.flags |= BLE_MBUF_HDR_F_MIC_FAILURE;
		}
	}
	g.ks_blocks = 0;

	/*
	 * How long the controller takes is not known, so the command has to go
	 * first. This waits 30 us or so; a timer interrupt could come too late.
	 */
	if (g.cmd_due) {
		reply_command();
	}

	epoch = g.epoch;
	rc = ble_ll_rx_end(pdu, &g.rxhdr);
	if (epoch != g.epoch) {
		return; /* disabled in there */
	}
	/* Nothing to send after all: call the ramp-up off. */
	if (rc < 0 || g.on != ON_TX) {
		ble_phy_disable();
	}
}

/* Transmitting --------------------------------------------------------------- */

/* The last bit is out, or was given up on. */
static CH585_RAMFUNC void tx_ended(void)
{
	uint32_t end = g.tx_cmd_time + (uint32_t)ch585_tx_cmd_to_air_cyc +
		       packet_cyc(g.tx_mode, g.tx_len);
	uint32_t reply = end + (uint32_t)CYC(BLE_LL_IFS);
	uint32_t epoch = g.epoch;
	bool to_rx = g.tx_trans == BLE_PHY_TRANSITION_TX_RX;

	limit_cancel();
	radio_stop();
	if (to_rx) {
		g.state = BLE_PHY_STATE_RX;
		g.window_end = reply + (uint32_t)CYC(2) + preamble_to_sync(g.rx_mode) +
			       (uint32_t)ch585_rx_timeout_margin_cyc;
		g.window_valid = 1;
	} else {
		g.state = BLE_PHY_STATE_IDLE;
	}

	if (g.txend_cb) {
		g.txend_cb(g.txend_arg);
	}
	if (!to_rx || epoch != g.epoch) {
		return;
	}
	(void)start_arm(reply - (uint32_t)CYC(2) - (uint32_t)ch585_rx_cmd_to_listen_cyc -
			(uint32_t)ch585_reply_open_early_cyc);
}

/*
 * A transmission the controller has been promised cannot start on time. To the
 * controller it looks like one that was lost on air.
 */
static CH585_RAMFUNC void tx_lost(void)
{
	uint32_t epoch = g.epoch;
	bool to_rx = g.tx_trans == BLE_PHY_TRANSITION_TX_RX;

	ch585_radio_stats.tx_timer_late++;
	radio_stop();
	g.state = BLE_PHY_STATE_IDLE;
	if (g.txend_cb) {
		g.txend_cb(g.txend_arg);
	}
	if (to_rx && epoch == g.epoch) {
		ble_phy_disable();
		ble_ll_wfr_timer_exp(NULL);
	}
}

/* Interrupts ----------------------------------------------------------------- */

CH585_RAMFUNC void ch585_radio_bb_isr(void)
{
	uint32_t now = ch585_port_cycles();
	uint32_t s = reg_rd(BB_STATUS);

	reg_wr(BB_STATUS, s);
	reg_fence();

	if (!(s & BB_ST_USED)) {
		ch585_radio_stats.spurious_irqs++;
		return;
	}
	if (g.on != ON_RX) {
		ch585_radio_stats.unexpected_bb++;
		return;
	}
	/* It has just been cleared, so remember it for rx_ended(). */
	if (s & BB_ST_CRC_BAD) {
		g.rx_crc_bad = 1;
	}
	if ((s & BB_ST_SYNC) && !g.rx_sync) {
		rx_synced(now);
	} else {
		ch585_radio_stats.unexpected_bb++;
	}
}

/* TMR0 ran out. The receiver does not care, and a packet may be on its way. */
static CH585_RAMFUNC void limit_reached(uint32_t now)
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
		ch585_radio_stats.tx_timeouts++;
		tx_ended();
		return;
	}
	if (g.on != ON_RX) {
		return;
	}
	if (g.rx_sync) {
		ch585_radio_stats.rx_stuck++;
		rx_ended(now, true);
		return;
	}
	bb = reg_rd(BB_STATUS) & BB_ST_SYNC;
	if (bb) {
		reg_wr(BB_STATUS, bb);
		rx_synced(now);
		return;
	}
	ch585_radio_stats.rx_timeouts++;
	ble_phy_disable();
	ble_ll_wfr_timer_exp(NULL);
}

CH585_RAMFUNC void ch585_radio_lle_isr(void)
{
	uint32_t now = ch585_port_cycles();
	uint32_t s = reg_rd(LL_STATUS);
	int late = 0;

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
		ch585_radio_stats.tx_ok++;
		tx_ended();
	} else if (g.start_armed && (s & LL_ST_TMR1)) {
		if (cyc_diff(g.start_at, now) > start_lead() + TMR_EARLY_CYC) {
			late = start_arm(g.start_at);
		} else {
			late = start_now();
		}
		if (late) {
			tx_lost();
		}
	} else if (g.limit_armed && (s & LL_ST_TMR0)) {
		limit_reached(now);
	} else if (s & LL_ST_USED) {
		ch585_radio_stats.unexpected_lle++;
	} else {
		ch585_radio_stats.spurious_irqs++;
	}
}

/* Deep sleep ----------------------------------------------------------------- */

/* Command, status and timers are not state to be brought back. */
CH585_INLINE bool ll_word_kept(uint32_t i)
{
	return i != 0u && i != 2u && !(i >= 24u && i <= 29u);
}

/* Everything, with the radio stopped. Calibration is in there. */
static void save_all(void)
{
	uint32_t i;

	for (i = 0; i < BB_WORDS; i++) {
		g_saved.bb[i] = reg_rd(BB_BASE + 4u * i);
	}
	for (i = 0; i < RF_WORDS; i++) {
		g_saved.rf[i] = reg_rd(RF_BASE + 4u * i);
	}
	for (i = 0; i < LL_WORDS; i++) {
		g_saved.ll[i] = reg_rd(LL_BASE + 4u * i);
	}
	g_saved.valid = 1;
}

CH585_INLINE void save_bb(uint32_t reg)
{
	g_saved.bb[(reg - BB_BASE) / 4u] = reg_rd(reg);
}

CH585_INLINE void save_rf(uint32_t reg)
{
	g_saved.rf[(reg - RF_BASE) / 4u] = reg_rd(reg);
}

CH585_INLINE void save_ll(uint32_t reg)
{
	g_saved.ll[(reg - LL_BASE) / 4u] = reg_rd(reg);
}

CH585_INLINE void restore_word(uint32_t reg, uint32_t val)
{
	if (reg_rd(reg) != val) {
		reg_wr(reg, val);
	}
}

CH585_RAMFUNC int ch585_radio_sleep(void)
{
	if (!g_saved.valid) {
		return 0; /* never set up, so nothing to lose */
	}
	if (g.state != BLE_PHY_STATE_IDLE || g.on != ON_NONE || g.start_armed || g.tx_at_valid ||
	    (reg_rd(LL_CMD) & (LL_CMD_RX | LL_CMD_TX))) {
		return -1;
	}
	/* What the driver has changed since ble_phy_init() saved the rest. */
	save_bb(BB_CTRL_CFG);
	save_bb(BB_CRCINIT);
	save_bb(BB_ACCESS_ADDR);
	save_bb(BB_BB4);
	save_bb(BB_BB6);
	save_bb(BB_CTRL_TX);
	save_rf(RF_RF2);
	save_rf(RF_RF11);
	save_rf(RF_RF23);
	save_ll(LL_LL1);
	save_ll(LL_CTRL_MOD);
	save_ll(LL_TXBUF);
	return 0;
}

CH585_RAMFUNC void ch585_radio_wake(void)
{
	uint32_t i;

	/* The cycle counter has started again; the next use takes a new pair. */
	g_clk.valid = false;
	if (!g_saved.valid) {
		return;
	}
	for (i = 0; i < BB_WORDS; i++) {
		restore_word(BB_BASE + 4u * i, g_saved.bb[i]);
	}
	for (i = 0; i < RF_WORDS; i++) {
		restore_word(RF_BASE + 4u * i, g_saved.rf[i]);
	}
	for (i = 0; i < LL_WORDS; i++) {
		if (ll_word_kept(i)) {
			restore_word(LL_BASE + 4u * i, g_saved.ll[i]);
		}
	}
	reg_wr(LL_TMR0, TMR_PARKED);
	reg_wr(LL_TMR1, TMR_PARKED);
	clear_status();
}

/* ble_phy.h ------------------------------------------------------------------ */

int ble_phy_init(void)
{
	ch585_port_radio_irq_disable();
	ch585_port_radio_clock_enable();

	memset(&g, 0, sizeof(g));
	g.tx_mode = BLE_PHY_MODE_1M;
	g.rx_mode = BLE_PHY_MODE_1M;
	g.enc_hdr_mask = BLE_LL_PDU_HEADERMASK_DATA;
	g_dummy[0] = DUMMY_HEADER;

	/* iSLERInit; also runs again on every HCI reset. */
	dev_init();
	set_dev_mode(DEVMODE_TUNE);
	tune_tx();
	tune_rx();

	ble_phy_disable();
	save_all();
	ch585_port_radio_irq_enable();
	return 0;
}

CH585_RAMFUNC void ble_phy_disable(void)
{
	os_sr_t sr;

	OS_ENTER_CRITICAL(sr);
	g.epoch++;
	g.state = BLE_PHY_STATE_IDLE;
	g.start_armed = 0;
	g.limit_armed = 0;
	g.window_valid = 0;
	g.tx_at_valid = 0;
	g.cmd_due = 0;
	g.cmd_missed = 0;
	g.committed = 0;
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
CH585_RAMFUNC int ble_phy_setchan(uint8_t chan, uint32_t access_addr, uint32_t crcinit)
{
	if (chan >= BLE_PHY_NUM_CHANS) {
		return BLE_PHY_ERR_INV_PARAM;
	}
	if (g.state != BLE_PHY_STATE_IDLE) {
		ble_phy_disable();
	}
	if (ch585_crcinit_swap) {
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

CH585_RAMFUNC void ble_phy_mode_set(uint8_t tx_phy_mode, uint8_t rx_phy_mode)
{
	/* Takes effect at the next mode switch. */
	g.tx_mode = tx_phy_mode;
	g.rx_mode = rx_phy_mode;
}

/* cputime: the first preamble bit is on air. */
CH585_RAMFUNC int ble_phy_tx_set_start_time(uint32_t cputime, uint8_t rem_usecs)
{
	uint32_t at;
	os_sr_t sr;
	int rc = 0;

	OS_ENTER_CRITICAL(sr);
	if (g.state != BLE_PHY_STATE_IDLE) {
		ble_phy_disable();
	}
	at = cyc_from_cputime(cputime) + us_cyc(rem_usecs) - (uint32_t)ch585_tx_cmd_to_air_cyc;
	if (cyc_diff(at, ch585_port_cycles()) < ch585_tx_time_left_min_cyc) {
		ch585_radio_stats.tx_late++;
		ble_phy_disable();
		rc = BLE_PHY_ERR_TX_LATE;
	} else {
		g.tx_at = at;
		g.tx_at_valid = 1;
	}
	OS_EXIT_CRITICAL(sr);
	return rc;
}

/* cputime: the receiver is listening. */
CH585_RAMFUNC int ble_phy_rx_set_start_time(uint32_t cputime, uint8_t rem_usecs)
{
	uint32_t at;
	os_sr_t sr;
	int rc = 0;

	OS_ENTER_CRITICAL(sr);
	if (g.state != BLE_PHY_STATE_IDLE) {
		ble_phy_disable();
	}
	at = cyc_from_cputime(cputime) + us_cyc(rem_usecs);
	if (cyc_diff(at, ch585_port_cycles()) < ch585_rx_cmd_to_listen_cyc) {
		ch585_radio_stats.rx_late++;
		ble_phy_disable();
		rc = BLE_PHY_ERR_RX_LATE;
	} else {
		g.state = BLE_PHY_STATE_RX;
		g.tx_at_valid = 0;
		g.window_valid = 0;
		g.rx_open_at = at;
		(void)start_arm(at - (uint32_t)ch585_rx_cmd_to_listen_cyc -
				(uint32_t)ch585_rx_open_early_cyc);
	}
	OS_EXIT_CRITICAL(sr);
	return rc;
}

/*
 * wfr_usecs is how long after the start time a packet may begin. The window
 * after our own transmissions is set in tx_ended() without being asked for.
 */
CH585_RAMFUNC void ble_phy_wfr_enable(int txrx, uint8_t tx_phy_mode, uint32_t wfr_usecs)
{
	os_sr_t sr;

	(void)tx_phy_mode;
	if (txrx != BLE_PHY_WFR_ENABLE_RX) {
		return;
	}
	OS_ENTER_CRITICAL(sr);
	if (g.state == BLE_PHY_STATE_RX) {
		g.window_end = g.rx_open_at + us_cyc(wfr_usecs) + preamble_to_sync(g.rx_mode) +
			       (uint32_t)ch585_rx_timeout_margin_cyc;
		g.window_valid = 1;
		if (g.on == ON_RX && !g.rx_sync) {
			limit_arm(g.window_end);
		}
	}
	OS_EXIT_CRITICAL(sr);
}

CH585_RAMFUNC void ble_phy_restart_rx(void)
{
	os_sr_t sr;

	OS_ENTER_CRITICAL(sr);
	ble_phy_disable();
	g.state = BLE_PHY_STATE_RX;
	(void)start_arm(ch585_port_cycles());
	OS_EXIT_CRITICAL(sr);
}

/*
 * Sends at the time set by ble_phy_tx_set_start_time() or, from within
 * ble_ll_rx_end(), 150 us after the received packet. In that case the radio is
 * ramping up already, with the dummy packet.
 */
CH585_RAMFUNC int ble_phy_tx(ble_phy_tx_pducb_t pducb, void *pducb_arg, uint8_t end_trans)
{
	uint8_t *pdu = (uint8_t *)g_txbuf;
	uint8_t *src = g.enc ? (uint8_t *)g_plain : pdu;
	bool reply = g.on == ON_RAMP && !g.committed;
	uint8_t hdr = 0;
	uint32_t len;
	int err = 0;

	if (g.cmd_missed) {
		ch585_radio_stats.tx_late++;
		ble_phy_disable();
		return BLE_PHY_ERR_TX_LATE;
	}
	if (!reply && (!g.tx_at_valid || g.start_armed || g.on != ON_NONE)) {
		ble_phy_disable();
		return BLE_PHY_ERR_RADIO_STATE;
	}
	if (end_trans != BLE_PHY_TRANSITION_NONE && end_trans != BLE_PHY_TRANSITION_TX_RX) {
		ble_phy_disable();
		return BLE_PHY_ERR_INV_PARAM;
	}

	len = pducb(src + PDU_HDR_LEN, pducb_arg, &hdr);
	if (len > (g.enc ? CH585_CCM_MAX_LEN : 255u)) {
		ble_phy_disable();
		return BLE_PHY_ERR_INV_PARAM;
	}
	pdu[0] = hdr;
	if (g.enc && len) {
		g.tx_len = (uint8_t)(len + CH585_CCM_MIC_LEN);
		pdu[1] = g.tx_len;
		/* A reply is committed in there, as soon as its first block is final. */
		err = ch585_ccm_encrypt(&g.ccm, hdr & g.enc_hdr_mask, src + PDU_HDR_LEN,
					pdu + PDU_HDR_LEN, len, tx_stored);
	} else {
		g.tx_len = (uint8_t)len;
		pdu[1] = g.tx_len;
		if (reply && reply_commit()) {
			err = CH585_CCM_STOPPED;
		}
	}
	if (err) {
		ble_phy_disable();
		return err == CH585_CCM_STOPPED ? BLE_PHY_ERR_TX_LATE : BLE_PHY_ERR_INV_PARAM;
	}

	g.tx_trans = end_trans;
	g.state = BLE_PHY_STATE_TX;
	if (reply) {
		g.on = ON_TX;
		limit_arm_tx();
		return 0;
	}

	g.tx_at_valid = 0;
	reg_fence();
	reg_wr(LL_TXBUF, (uint32_t)(uintptr_t)g_txbuf);
	if (cyc_diff(g.tx_at, ch585_port_cycles()) < ch585_tx_time_left_min_cyc ||
	    start_arm(g.tx_at)) {
		ch585_radio_stats.tx_late++;
		ble_phy_disable();
		return BLE_PHY_ERR_TX_LATE;
	}
	return 0;
}

CH585_RAMFUNC void ble_phy_set_txend_cb(ble_phy_tx_end_func txend_cb, void *arg)
{
	g.txend_cb = txend_cb;
	g.txend_arg = arg;
}

/* The buffers from ble_ll_rxpdu_alloc() are word aligned, and whole words long. */
CH585_RAMFUNC void ble_phy_rxpdu_copy(uint8_t *dptr, struct os_mbuf *rxpdu)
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

CH585_RAMFUNC int ble_phy_tx_power_set(int dbm)
{
	(void)dbm;
	set_power();
	return 0;
}

CH585_RAMFUNC void ble_phy_encrypt_enable(const uint8_t *key)
{
	ch585_ccm_set_key(&g.ccm, key);
	g.ks_blocks = 0;
	g.enc = 1;
}

CH585_RAMFUNC void ble_phy_encrypt_header_mask_set(uint8_t mask)
{
	g.enc_hdr_mask = mask;
}

CH585_RAMFUNC void ble_phy_encrypt_iv_set(const uint8_t *iv)
{
	ch585_ccm_set_iv(&g.ccm, iv);
	g.ks_blocks = 0;
}

CH585_RAMFUNC void ble_phy_encrypt_counter_set(uint64_t counter, uint8_t dir_bit)
{
	ch585_ccm_set_counter(&g.ccm, counter, dir_bit);
	g.ks_blocks = 0;
}

CH585_RAMFUNC void ble_phy_encrypt_disable(void)
{
	g.enc = 0;
	g.ks_blocks = 0;
}

CH585_RAMFUNC int ble_phy_rx_started(void)
{
	return g.on == ON_RX && (g.rx_sync || (reg_rd(BB_STATUS) & BB_ST_SYNC));
}

CH585_RAMFUNC uint8_t ble_phy_xcvr_state_get(void)
{
	return (uint8_t)reg_rd(LL_CMD);
}

CH585_RAMFUNC uint32_t ble_phy_access_addr_get(void)
{
	return g.access_addr;
}

uint8_t ble_phy_max_data_pdu_pyld(void)
{
	return CH585_CCM_MAX_LEN;
}

/* No hardware resolving list, see ble_hw.c. */
CH585_RAMFUNC void ble_phy_resolv_list_enable(void)
{
}

CH585_RAMFUNC void ble_phy_resolv_list_disable(void)
{
}

/* The crystal belongs to the system and is always on. */
void ble_phy_rfclk_enable(void)
{
}

void ble_phy_rfclk_disable(void)
{
}
