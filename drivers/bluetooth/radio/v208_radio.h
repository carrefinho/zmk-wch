/*
 * SPDX-License-Identifier: MIT
 *
 * CH32V208 radio driver: registers, tunable constants, counters and the AES
 * block. Private to the driver, except that the bench may read
 * v208_radio_stats and patch the constants.
 *
 * Register names, addresses and bit values of the baseband, link engine and RF
 * front end are adapted from ch32fun's iSLER.h, whose notice follows.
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
#ifndef V208_RADIO_H
#define V208_RADIO_H

#include <stdbool.h>
#include <stdint.h>

#include "v208_port.h"

#define V208_INLINE static inline __attribute__((always_inline))

/* Registers ---------------------------------------------------------------- */

#define BB_BASE 0x40024100u /* baseband */
#define LL_BASE 0x40024200u /* link engine */
#define AES_BASE 0x40024300u
#define RF_BASE 0x40025000u /* RF front end */

#define BB_CTRL_CFG (BB_BASE + 0x00u)
#define BB_CRCINIT (BB_BASE + 0x04u)
#define BB_ACCESS_ADDR (BB_BASE + 0x08u)
#define BB_BB4 (BB_BASE + 0x10u)
#define BB_BB5 (BB_BASE + 0x14u)
#define BB_BB6 (BB_BASE + 0x18u)
#define BB_BB8 (BB_BASE + 0x20u)
#define BB_BB9 (BB_BASE + 0x24u)
#define BB_BB10 (BB_BASE + 0x28u)
#define BB_CTRL_TX (BB_BASE + 0x2cu)
#define BB_RSSI (BB_BASE + 0x30u)
#define BB_BB13 (BB_BASE + 0x34u)
#define BB_STATUS (BB_BASE + 0x38u)

#define LL_CMD (LL_BASE + 0x00u)
#define LL_LL1 (LL_BASE + 0x04u)
#define LL_STATUS (LL_BASE + 0x08u)
#define LL_INT_EN (LL_BASE + 0x0cu)
#define LL_CTRL_MOD (LL_BASE + 0x50u)
#define LL_TMR0 (LL_BASE + 0x64u)
#define LL_TMR1 (LL_BASE + 0x68u)
#define LL_TXBUF (LL_BASE + 0x70u)
#define LL_RXBUF (LL_BASE + 0x74u)

#define RF_RF1 (RF_BASE + 0x04u)
#define RF_RF2 (RF_BASE + 0x08u)
#define RF_RF3 (RF_BASE + 0x0cu)
#define RF_RF10 (RF_BASE + 0x28u)
#define RF_RF11 (RF_BASE + 0x2cu)
#define RF_TXTUNE_CTRL (RF_BASE + 0x38u)
#define RF_RF20 (RF_BASE + 0x50u)
#define RF_RF22 (RF_BASE + 0x58u)
#define RF_TXCTUNE_CO_CTRL (RF_BASE + 0x90u)
#define RF_TXCTUNE_GA_CTRL (RF_BASE + 0x94u)
#define RF_RXTUNE (RF_BASE + 0x9cu)
#define RF_TXCTUNE_CO(i) (RF_BASE + 0xa0u + 4u * (i)) /* 10 words */
#define RF_TXCTUNE_GA(i) (RF_BASE + 0xc8u + 4u * (i)) /* 3 words */

/* From SPEC.md, not from iSLER.h. */
#define AES_CTRL (AES_BASE + 0x00u)
#define AES_STATUS (AES_BASE + 0x04u)
#define AES_DATA(i) (AES_BASE + 0x18u + 4u * (i))
#define AES_KEY(i) (AES_BASE + 0x28u + 4u * (i))

#define LL_CMD_RX 0x01u
#define LL_CMD_TX 0x02u
#define LL_CMD_STOP 0x08u
#define LL_LL1_AUTO 0x01u

#define LL_ST_RX_DONE (1u << 0)
#define LL_ST_TX_DONE (1u << 1)
#define LL_ST_TMR0 (1u << 13)
#define LL_ST_TMR1 (1u << 14)
#define LL_INT_EN_ALL 0xf00fu

#define BB_ST_CRC_BAD (1u << 5)
#define BB_ST_SYNC (1u << 6)
#define BB_ST_W1C 0xffu

#define DEVMODE_OFF 0x00u
#define DEVMODE_TUNE 0x5du
#define DEVMODE_TX 0x5au
#define DEVMODE_RX 0x59u

V208_INLINE uint32_t reg_rd(uint32_t addr)
{
	return *(volatile uint32_t *)addr;
}

V208_INLINE void reg_wr(uint32_t addr, uint32_t val)
{
	*(volatile uint32_t *)addr = val;
}

V208_INLINE void reg_clr(uint32_t addr, uint32_t bits)
{
	reg_wr(addr, reg_rd(addr) & ~bits);
}

V208_INLINE void reg_set(uint32_t addr, uint32_t bits)
{
	reg_wr(addr, reg_rd(addr) | bits);
}

/* Order RAM accesses against the radio's DMA and register accesses. */
V208_INLINE void reg_fence(void)
{
	__asm__ volatile("fence iorw, iorw" ::: "memory");
}

/* Tunable constants: CPU cycles, 96 to the microsecond. See NOTES.md. -------- */

extern volatile int32_t v208_tx_cmd_to_air_cyc;
extern volatile int32_t v208_tx_settle_min_cyc;
extern volatile int32_t v208_tx_time_left_min_cyc;
extern volatile int32_t v208_tx_timer_lead_cyc;
extern volatile int32_t v208_rx_cmd_to_listen_cyc;
extern volatile int32_t v208_rx_open_early_cyc;
extern volatile int32_t v208_rx_end_delay_1m_cyc;
extern volatile int32_t v208_rx_end_delay_2m_cyc;
extern volatile int32_t v208_sync_to_end_1m_cyc;
extern volatile int32_t v208_sync_to_end_2m_cyc;
extern volatile int32_t v208_sync_slack_1m_cyc;
extern volatile int32_t v208_sync_slack_2m_cyc;
extern volatile int32_t v208_sync_to_header_1m_cyc;
extern volatile int32_t v208_sync_to_header_2m_cyc;
extern volatile int32_t v208_header_wait_max_cyc;
extern volatile int32_t v208_rx_timeout_margin_cyc;
extern volatile int32_t v208_watchdog_cyc;
/* Not delays, but as uncertain. */
extern volatile int32_t v208_tx_power_code;
extern volatile int32_t v208_crcinit_swap;

/* Counters ------------------------------------------------------------------ */

struct v208_radio_stats {
	uint32_t tx_ok;             /* packets sent */
	uint32_t rx_ok;             /* packets received with a good CRC */
	uint32_t tx_late;           /* transmit refused: too late, or not settled */
	uint32_t rx_late;           /* receive refused: start time already past */
	uint32_t tx_fired_late;     /* command written over 1 us after its time */
	uint32_t tx_timeouts;       /* transmit command given, "sent" never came */
	uint32_t rx_timeouts;       /* no packet in the receive window */
	uint32_t rx_stuck;          /* packet began, "received" never came */
	uint32_t rx_no_sync;        /* "received" without bit 6 before it */
	uint32_t rx_no_header;      /* header never appeared in the buffer */
	uint32_t rx_crc_errors;
	uint32_t rx_crc_disagree;   /* status bit 5 and the footer differ */
	uint32_t rx_mic_errors;     /* also counts retransmissions we already had */
	uint32_t unexpected_bb;     /* interrupt 63 with a bit we did not expect */
	uint32_t unexpected_lle;    /* interrupt 64, same */
	uint32_t spurious_irqs;     /* either one with no status bit set */
	uint32_t aes_timeouts;
	uint32_t tune_timeouts;     /* calibration steps that did not finish */
	uint32_t clock_resyncs;     /* os_cputime moved against the cycle counter */
	int32_t reply_time_left;    /* least cycles left before a reply's command */
	int32_t tx_worst_late;      /* most cycles a command was written late */
	/* Last packet with a good CRC, [0] 1M, [1] 2M, in cycles from interrupt 63: */
	int32_t rx_sync_to_header[2]; /* until its first word was in RAM */
	int32_t rx_sync_to_end[2];    /* until "received", less (length + 5) bytes */
};

extern volatile struct v208_radio_stats v208_radio_stats;

/* AES block ----------------------------------------------------------------- */

V208_INLINE void v208_aes_start(const uint32_t key[4], const uint32_t in[4])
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
V208_INLINE int v208_aes_finish(uint32_t out[4])
{
	uint32_t tries = 0;
	int err = 0;

	while (!(reg_rd(AES_STATUS) & 2u)) {
		if (++tries > 500u) {
			v208_radio_stats.aes_timeouts++;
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
