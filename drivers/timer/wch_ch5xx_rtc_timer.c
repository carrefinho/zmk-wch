/*
 * Copyright (c) 2026 carrefinho
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT wch_ch5xx_rtc

#include <zephyr/drivers/timer/system_timer.h>
#include <zephyr/init.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/spinlock.h>

#include <soc.h>

#define RTC_IRQ DT_INST_IRQN(0)
#define CYC_PER_TICK (sys_clock_hw_cycles_per_sec() / CONFIG_SYS_CLOCK_TICKS_PER_SEC)

/* The counter goes back to 0 after a day; days are counted in another register. */
#define CYC_PER_DAY (86400U * 32768U)
/* Look at the counter often enough never to miss a day. */
#define MAX_CYCLES  (CYC_PER_DAY / 4)
/* A compare value closer than this may be passed before it takes effect. */
#define MIN_CYCLES  2

static struct k_spinlock lock;
static uint32_t last_raw;
static uint64_t now;       /* cycles since boot, as of last_raw */
static uint64_t announced; /* the last announced tick boundary, in cycles */
static uint64_t alarm;     /* when the next interrupt is due, in cycles */

static uint32_t read_raw(void)
{
	uint32_t a, b = R32_RTC_CNT_32K;

	/* It runs from another clock, so read until it holds still. */
	do {
		a = b;
		b = R32_RTC_CNT_32K;
	} while (a != b);

	return a;
}

static uint64_t update_now(void)
{
	uint32_t raw = read_raw();

	now += raw >= last_raw ? raw - last_raw : raw + (CYC_PER_DAY - last_raw);
	last_raw = raw;

	return now;
}

static void set_alarm(uint64_t target)
{
	uint64_t t = update_now();
	uint64_t delta = target > t ? target - t : 0;
	uint64_t raw;

	delta = CLAMP(delta, MIN_CYCLES, MAX_CYCLES);
	alarm = t + delta;
	raw = last_raw + delta;
	if (raw >= CYC_PER_DAY) {
		raw -= CYC_PER_DAY;
	}
	CH5XX_SAFE_WRITE(R32_RTC_TRIG = (uint32_t)raw;);

	/* Too late for the hardware to have seen it: raise the interrupt ourselves. */
	if (update_now() - t >= delta) {
		PFIC->IPSR[RTC_IRQ / 32] = BIT(RTC_IRQ % 32);
	}
}

/* The interrupt then announces the time that has gone by, and the kernel sets its own alarm anew. */
void ch5xx_rtc_wake_within(uint32_t cycles)
{
	k_spinlock_key_t key = k_spin_lock(&lock);
	uint64_t target = update_now() + cycles;

	if (alarm > target) {
		set_alarm(target);
	}
	k_spin_unlock(&lock, key);
}

static void rtc_isr(const void *arg)
{
	k_spinlock_key_t key = k_spin_lock(&lock);
	uint32_t ticks;

	ARG_UNUSED(arg);

	R8_RTC_FLAG_CTRL = RB_RTC_TRIG_CLR;

	ticks = (uint32_t)((update_now() - announced) / CYC_PER_TICK);
	announced += (uint64_t)ticks * CYC_PER_TICK;

	if (!IS_ENABLED(CONFIG_TICKLESS_KERNEL)) {
		set_alarm(announced + CYC_PER_TICK);
	} else if (ticks == 0) {
		/* Early, or a stale interrupt. Do not lose the pending timeout. */
		set_alarm(announced + CYC_PER_TICK);
	}
	k_spin_unlock(&lock, key);

	sys_clock_announce(ticks);
}

void sys_clock_set_timeout(int32_t ticks, bool idle)
{
	k_spinlock_key_t key;
	uint64_t target;

	ARG_UNUSED(idle);

	if (!IS_ENABLED(CONFIG_TICKLESS_KERNEL)) {
		return;
	}

	ticks = ticks == K_TICKS_FOREVER ? MAX_CYCLES / CYC_PER_TICK
					 : CLAMP(ticks, 1, MAX_CYCLES / CYC_PER_TICK);

	key = k_spin_lock(&lock);
	/* From the tick we are in, rounded down to a boundary */
	target = announced + (update_now() - announced) / CYC_PER_TICK * CYC_PER_TICK;
	set_alarm(target + (uint64_t)ticks * CYC_PER_TICK);
	k_spin_unlock(&lock, key);
}

uint32_t sys_clock_elapsed(void)
{
	k_spinlock_key_t key;
	uint32_t ticks;

	if (!IS_ENABLED(CONFIG_TICKLESS_KERNEL)) {
		return 0;
	}

	key = k_spin_lock(&lock);
	ticks = (uint32_t)((update_now() - announced) / CYC_PER_TICK);
	k_spin_unlock(&lock, key);

	return ticks;
}

uint64_t sys_clock_cycle_get_64(void)
{
	k_spinlock_key_t key = k_spin_lock(&lock);
	uint64_t t = update_now();

	k_spin_unlock(&lock, key);

	return t;
}

uint32_t sys_clock_cycle_get_32(void)
{
	return (uint32_t)sys_clock_cycle_get_64();
}

#if DT_INST_PROP(0, wch_lse)

static void lse_settled(struct k_timer *timer)
{
	ARG_UNUSED(timer);

	CH5XX_SAFE_WRITE(R8_CK32K_CONFIG |= RB_CLK_OSC32K_XT;);
	/* The switch takes up to half a period. Then the drive can come down. */
	k_busy_wait(32);
	CH5XX_SAFE_WRITE(R8_CK32K_CONFIG &= ~RB_CLK_INT32K_PON;
			 R8_XT32K_TUNE = (R8_XT32K_TUNE & 0xfc) | 0x01;);
}

static K_TIMER_DEFINE(lse_timer, lse_settled, NULL);

static int lse_start(void)
{
	/* The datasheet says "several hundreds of ms". */
	k_timer_start(&lse_timer, K_MSEC(800), K_NO_WAIT);
	return 0;
}

SYS_INIT(lse_start, POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEVICE);

#endif

static int rtc_timer_init(void)
{
	/* After a reset the crystal may already be running and selected. */
	if ((R8_CK32K_CONFIG & RB_CLK_OSC32K_XT) == 0) {
		CH5XX_SAFE_WRITE(R8_CK32K_CONFIG |= RB_CLK_INT32K_PON;);
		if (DT_INST_PROP(0, wch_lse)) {
			CH5XX_SAFE_WRITE(R8_XT32K_TUNE |= 0x03;
					 R8_CK32K_CONFIG |= RB_CLK_XT32K_PON;);
		}
	}

	CH5XX_SAFE_WRITE(R8_RTC_MODE_CTRL |= RB_RTC_TRIG_EN;
			 R8_SLP_WAKE_CTRL |= RB_SLP_RTC_WAKE;);
	R8_RTC_FLAG_CTRL = RB_RTC_TRIG_CLR;
	last_raw = read_raw();

	IRQ_CONNECT(RTC_IRQ, 0, rtc_isr, NULL, 0);
	irq_enable(RTC_IRQ);
	set_alarm(CYC_PER_TICK);

	return 0;
}

SYS_INIT(rtc_timer_init, PRE_KERNEL_2, CONFIG_SYSTEM_CLOCK_INIT_PRIORITY);
