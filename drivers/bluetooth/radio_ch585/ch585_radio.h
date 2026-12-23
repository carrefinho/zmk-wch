/*
 * SPDX-License-Identifier: MIT
 *
 * CH585 radio driver: registers, tunable constants, counters and the AES
 * block. Private to the driver, except that the bench may read
 * ch585_radio_stats and patch the constants.
 *
 * Register names, addresses and bit values of the baseband, link engine and RF
 * front end are adapted from ch32fun's iSLER.h (its CH584_CH585 branches), whose notice follows.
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
#ifndef CH585_RADIO_H
#define CH585_RADIO_H

#include <stdbool.h>
#include <stdint.h>

#include "ch585_port.h"

#define CH585_INLINE static inline __attribute__((always_inline))

/* Registers ---------------------------------------------------------------- */

#define BB_BASE 0x4000c100u /* baseband */
#define LL_BASE 0x4000c200u /* link engine */
#define AES_BASE 0x4000c300u
#define RF_BASE 0x4000d000u /* RF front end */

/* How many words of each block SPEC.md found worth saving around deep sleep. */
#define BB_WORDS 25u
#define LL_WORDS 32u
#define RF_WORDS 53u

#define BB_CTRL_CFG (BB_BASE + 0x00u)
#define BB_CRCINIT (BB_BASE + 0x04u)
#define BB_ACCESS_ADDR (BB_BASE + 0x08u)
#define BB_BB4 (BB_BASE + 0x10u)
#define BB_BB6 (BB_BASE + 0x18u)
#define BB_CTRL_TX (BB_BASE + 0x2cu)
#define BB_RSSI (BB_BASE + 0x30u)
#define BB_BB13 (BB_BASE + 0x34u)
#define BB_STATUS (BB_BASE + 0x38u)
#define BB_BB15 (BB_BASE + 0x3cu)

#define LL_CMD (LL_BASE + 0x00u)
#define LL_LL1 (LL_BASE + 0x04u)
#define LL_STATUS (LL_BASE + 0x08u)
#define LL_INT_EN (LL_BASE + 0x0cu)
#define LL_CTRL_MOD (LL_BASE + 0x50u)
#define LL_LL21 (LL_BASE + 0x54u)
#define LL_TMR0 (LL_BASE + 0x64u)
#define LL_TMR1 (LL_BASE + 0x68u)
#define LL_TXBUF (LL_BASE + 0x78u)
#define LL_RXBUF (LL_BASE + 0x7cu)

#define RF_RF1 (RF_BASE + 0x04u)
#define RF_RF2 (RF_BASE + 0x08u)
#define RF_RF3 (RF_BASE + 0x0cu)
#define RF_RF10 (RF_BASE + 0x28u)
#define RF_RF11 (RF_BASE + 0x2cu)
#define RF_TXTUNE_CTRL (RF_BASE + 0x38u)
#define RF_RF20 (RF_BASE + 0x50u)
#define RF_RF22 (RF_BASE + 0x58u)
#define RF_RF23 (RF_BASE + 0x5cu)
#define RF_TXCTUNE_CO_CTRL (RF_BASE + 0x90u)
#define RF_TXCTUNE_GA_CTRL (RF_BASE + 0x94u)
#define RF_RXTUNE (RF_BASE + 0x9cu)
#define RF_TXCTUNE_CO(i) (RF_BASE + 0xa0u + 4u * (i)) /* 10 words */
#define RF_TXCTUNE_GA(i) (RF_BASE + 0xc8u + 4u * (i)) /* 3 words */

/* From SPEC.md and the V208 driver, not from iSLER.h. */
#define AES_CTRL (AES_BASE + 0x00u)
#define AES_STATUS (AES_BASE + 0x04u)
#define AES_DATA(i) (AES_BASE + 0x18u + 4u * (i))
#define AES_KEY(i) (AES_BASE + 0x28u + 4u * (i))

#define BB_CFG_START_TX 0x800000u
#define BB_CFG_2M 0x80u

#define LL_CMD_RX 0x01u
#define LL_CMD_TX 0x02u
#define LL_CMD_STOP 0x08u
#define LL_LL1_AUTO 0x01u

/* Bits 22 to 31 change on their own; test only these. */
#define LL_ST_RX_DONE (1u << 0)
#define LL_ST_TX_DONE (1u << 1)
#define LL_ST_TMR0 (1u << 17)
#define LL_ST_TMR1 (1u << 18)
#define LL_ST_USED (LL_ST_RX_DONE | LL_ST_TX_DONE | LL_ST_TMR0 | LL_ST_TMR1)
#define LL_INT_EN_ALL 0x1f000fu

/* Bits 8 to 31 come and go, also on noise; test only these. */
#define BB_ST_CRC_BAD (1u << 5)
#define BB_ST_SYNC (1u << 6)
#define BB_ST_USED (BB_ST_CRC_BAD | BB_ST_SYNC)
#define BB_ST_CLEAR 0x3ffu

#define DEVMODE_OFF 0x0000u
#define DEVMODE_TUNE 0x0558u
#define DEVMODE_TX 0x0258u
#define DEVMODE_RX 0x0158u

/* test/test_time.c brings its own, with made-up registers behind them. */
#ifndef CH585_REG_ACCESS
#define CH585_REG_ACCESS
CH585_INLINE uint32_t reg_rd(uint32_t addr)
{
	return *(volatile uint32_t *)addr;
}

CH585_INLINE void reg_wr(uint32_t addr, uint32_t val)
{
	*(volatile uint32_t *)addr = val;
}

/* Order RAM accesses against the radio's DMA and register accesses. */
CH585_INLINE void reg_fence(void)
{
	__asm__ volatile("fence iorw, iorw" ::: "memory");
}
#endif

CH585_INLINE void reg_clr(uint32_t addr, uint32_t bits)
{
	reg_wr(addr, reg_rd(addr) & ~bits);
}

CH585_INLINE void reg_set(uint32_t addr, uint32_t bits)
{
	reg_wr(addr, reg_rd(addr) | bits);
}

/* Tunable constants: CPU cycles, 62.4 to the microsecond. See NOTES.md. ------ */

extern volatile int32_t ch585_tx_cmd_to_air_cyc;
extern volatile int32_t ch585_tx_late_max_cyc;
extern volatile int32_t ch585_tx_time_left_min_cyc;
extern volatile int32_t ch585_tx_timer_lead_cyc;
extern volatile int32_t ch585_tx_cmd_poll_cyc;
extern volatile int32_t ch585_tx_header_by_cyc;
extern volatile int32_t ch585_tx_data_ahead_cyc;
extern volatile int32_t ch585_rx_cmd_to_listen_cyc;
extern volatile int32_t ch585_rx_open_early_cyc;
extern volatile int32_t ch585_reply_open_early_cyc;
extern volatile int32_t ch585_rx_end_delay_1m_cyc;
extern volatile int32_t ch585_rx_end_delay_2m_cyc;
extern volatile int32_t ch585_sync_to_end_1m_cyc;
extern volatile int32_t ch585_sync_to_end_2m_cyc;
extern volatile int32_t ch585_sync_slack_2m_cyc;
extern volatile int32_t ch585_sync_to_header_1m_cyc;
extern volatile int32_t ch585_sync_to_header_2m_cyc;
extern volatile int32_t ch585_sync_to_empty_1m_cyc;
extern volatile int32_t ch585_sync_to_empty_2m_cyc;
extern volatile int32_t ch585_header_wait_max_cyc;
extern volatile int32_t ch585_rx_timeout_margin_cyc;
extern volatile int32_t ch585_watchdog_cyc;
/* Not delays. */
extern volatile int32_t ch585_tx_power_code;
extern volatile int32_t ch585_crcinit_swap;

/* Counters ------------------------------------------------------------------ */

struct ch585_radio_stats {
	uint32_t tx_ok;             /* packets sent */
	uint32_t rx_ok;             /* packets received with a good CRC */
	uint32_t tx_late;           /* refused before the command: its time had passed */
	uint32_t rx_late;           /* receive refused: start time already past */
	uint32_t tx_timer_late;     /* accepted, then called off: timer interrupt too late */
	uint32_t tx_header_late;    /* reply called off: header not in place in time */
	uint32_t tx_data_late;      /* reply called off: encrypting fell behind the air */
	uint32_t tx_cut_on_air;     /* stopped after its preamble had begun */
	uint32_t tx_timeouts;       /* transmit command given, "sent" never came */
	uint32_t rx_timeouts;       /* no packet in the receive window */
	uint32_t rx_stuck;          /* packet began, "received" never came */
	uint32_t rx_no_sync;        /* "received" without bit 6 before it */
	uint32_t rx_no_header;      /* header never appeared in the buffer */
	uint32_t rx_crc_errors;
	uint32_t rx_crc_disagree;   /* status bit 5 and the footer differ */
	uint32_t rx_mic_errors;     /* also counts retransmissions we already had */
	uint32_t unexpected_bb;     /* interrupt 20 with a bit we did not expect */
	uint32_t unexpected_lle;    /* interrupt 21, same */
	uint32_t spurious_irqs;     /* either one with no status bit of ours set */
	uint32_t aes_timeouts;
	uint32_t tune_timeouts;     /* calibration steps that did not finish */
	uint32_t clock_resyncs;     /* os_cputime and cycle counter paired anew */
	/* Replies, least cycles left before the deadline; negative: missed. */
	int32_t reply_cmd_left;     /* ready to give the command, until it was due */
	int32_t reply_header_left;  /* header in place, until ch585_tx_header_by_cyc */
	int32_t reply_data_left;    /* a later block in place, until it was due */
	int32_t tx_worst_late;      /* most cycles past its time at the command */
	int32_t rx_worst_late;      /* same, receive command, against the early time */
	/* Last packet, [0] 1M, [1] 2M, in cycles from the handler of interrupt 20: */
	int32_t rx_sync_to_header[2]; /* until its first word was in RAM */
	int32_t rx_sync_to_end[2];    /* until that of 21, less (length + 5) bytes */
};

extern volatile struct ch585_radio_stats ch585_radio_stats;

/* AES block ----------------------------------------------------------------- */

CH585_INLINE void ch585_aes_start(const uint32_t key[4], const uint32_t in[4])
{
	reg_wr(AES_KEY(0), key[0]);
	reg_wr(AES_KEY(1), key[1]);
	reg_wr(AES_KEY(2), key[2]);
	reg_wr(AES_KEY(3), key[3]);
	reg_wr(AES_DATA(0), in[0]);
	reg_wr(AES_DATA(1), in[1]);
	reg_wr(AES_DATA(2), in[2]);
	reg_wr(AES_DATA(3), in[3]);
	reg_wr(AES_CTRL, 0x100u);
	reg_wr(AES_CTRL, 0u);
	reg_wr(AES_CTRL, 1u);
}

/* Returns nonzero if the block never finished. */
CH585_INLINE int ch585_aes_finish(uint32_t out[4])
{
	uint32_t tries = 0;
	int err = 0;

	while (!(reg_rd(AES_STATUS) & 2u)) {
		if (++tries > 500u) {
			ch585_radio_stats.aes_timeouts++;
			err = 1;
			break;
		}
	}
	out[0] = reg_rd(AES_DATA(0));
	out[1] = reg_rd(AES_DATA(1));
	out[2] = reg_rd(AES_DATA(2));
	out[3] = reg_rd(AES_DATA(3));
	/* SPEC.md does not say whether these bits clear by writing 1 or 0. */
	reg_wr(AES_STATUS, 3u);
	if (reg_rd(AES_STATUS) & 2u) {
		reg_wr(AES_STATUS, 0u);
	}
	return err;
}

#endif
