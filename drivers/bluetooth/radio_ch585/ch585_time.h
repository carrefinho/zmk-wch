/*
 * SPDX-License-Identifier: MIT
 *
 * CH585 radio driver: time arithmetic. The CPU runs at 62.4 MHz, so 5 us are
 * exactly 312 cycles and 1 us is not a whole number. Private to ble_phy.c.
 */
#ifndef CH585_TIME_H
#define CH585_TIME_H

#include <stdbool.h>
#include <stdint.h>

#include "os/os_cputime.h"

#include "ch585_radio.h"

_Static_assert(CH585_CYCLES_PER_10US == 624u, "the numbers below are for 62.4 MHz");

/* Constants only: cycles in so many microseconds, or tenths of one, rounded. */
#define CYC(us) ((int32_t)(((us) * 624 + 5) / 10))
#define CYC_X10(us10) ((int32_t)(((us10) * 624 + 50) / 100))

CH585_INLINE int32_t cyc_diff(uint32_t a, uint32_t b)
{
	return (int32_t)(a - b);
}

/* To the nearest cycle, up to 6.8 s. */
CH585_INLINE uint32_t us_cyc(uint32_t us)
{
	return (us * 624u + 5u) / 10u;
}

/* Time on air: 8 us or 4 us a byte. Rounded once, not once a byte. */
CH585_INLINE uint32_t bytes_us_cyc(bool two_m, uint32_t bytes)
{
	return us_cyc(bytes * (two_m ? 4u : 8u));
}

/* Ticks of the 2 MHz link engine timers, 31.2 cycles each, rounded down. */
CH585_INLINE uint32_t cyc_ticks(uint32_t cycles)
{
	return cycles / 312u * 10u + cycles % 312u * 10u / 312u;
}

/* Pairs a tick of os_cputime with the cycle count at which it began. */
static struct {
	uint32_t us;
	uint32_t cyc;
	bool valid;
} g_clk;

/* Good for 35 minutes either side of the pair; clk_check() keeps it close. */
CH585_INLINE uint32_t clk_tick_cyc(uint32_t us)
{
	int32_t d = (int32_t)(us - g_clk.us);
	int32_t fives = d / 5;
	int32_t rest = d % 5;

	if (rest < 0) {
		rest += 5;
		fives--;
	}
	return g_clk.cyc + (uint32_t)fives * 312u + us_cyc((uint32_t)rest);
}

/*
 * Both counters run from the same crystal, so one pair holds until one of them
 * stops or jumps. Check it on every use and take a new pair if it is off; this
 * waits for a tick, 1 us at most. A good pair is moved up in steps of 5 us,
 * which are whole cycles, so nothing is ever rounded into it. Call with
 * interrupts off. Returns the current os_cputime.
 */
static CH585_RAMFUNC uint32_t clk_check(void)
{
	uint32_t us = os_cputime_get32();
	uint32_t cyc = ch585_port_cycles();
	uint32_t from = us;
	uint32_t fives;
	int32_t phase;

	if (g_clk.valid) {
		fives = (us - g_clk.us) / 5u;
		g_clk.us += fives * 5u;
		g_clk.cyc += fives * 312u;
		phase = cyc_diff(cyc, clk_tick_cyc(us));
		if (phase >= -CYC(1) && phase < CYC(3)) {
			return us;
		}
	}
	ch585_radio_stats.clock_resyncs++;
	do {
		us = os_cputime_get32();
	} while (us == from && cyc_diff(ch585_port_cycles(), cyc) < CYC(5));
	g_clk.us = us;
	g_clk.cyc = ch585_port_cycles();
	g_clk.valid = true;
	return us;
}

static CH585_RAMFUNC uint32_t cyc_from_cputime(uint32_t us)
{
	(void)clk_check();
	return clk_tick_cyc(us);
}

/* To the nearest microsecond, for times within 3 s of now. */
static CH585_RAMFUNC uint32_t cputime_from_cyc(uint32_t cyc)
{
	uint32_t now = clk_check();
	int32_t d = cyc_diff(cyc, clk_tick_cyc(now)) * 10 + 312;
	int32_t us = d / 624;

	if (d % 624 < 0) {
		us--; /* division truncates towards zero */
	}
	return now + (uint32_t)us;
}

#endif
