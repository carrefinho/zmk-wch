/*
 * Copyright (c) 2024 Michael Hope
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT wch_systick

#include <zephyr/device.h>
#include <zephyr/drivers/timer/system_timer.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

#include <hal_ch32fun.h>

#define STK_STCLK BIT(2)
#define STK_STIE  BIT(1)
#define STK_STE   BIT(0)

#define CYCLES_PER_SEC  sys_clock_hw_cycles_per_sec()
#define CYCLES_PER_TICK (CYCLES_PER_SEC / CONFIG_SYS_CLOCK_TICKS_PER_SEC)

#define SYSTICK ((SysTick_Type *)(DT_INST_REG_ADDR(0)))

/* Counter value at the last announced tick boundary. */
static uint64_t last_tick;

/*
 * The counter free-runs and the compare value moves ahead of it. Letting the
 * hardware reload it instead loses every tick but one while interrupts are
 * masked, and makes the cycle count step backwards until the ISR runs.
 */
static void ch32v00x_systick_irq(const void *unused)
{
	uint32_t ticks = 0;
	uint32_t n;

	ARG_UNUSED(unused);

	SYSTICK->SR = 0;

	/* Go round again if the new compare value is already in the past: the
	 * match would not fire until the counter wrapped.
	 */
	while ((n = (sys_clock_cycle_get_32() - (uint32_t)last_tick) / CYCLES_PER_TICK) != 0) {
		ticks += n;
		last_tick += (uint64_t)n * CYCLES_PER_TICK;
		SYSTICK->CMP = last_tick + CYCLES_PER_TICK;
	}

	if (ticks != 0) {
		sys_clock_announce(ticks);
	}
}

uint32_t sys_clock_cycle_get_32(void)
{
	return *(volatile uint32_t *)&SYSTICK->CNT;
}

uint32_t sys_clock_elapsed(void)
{
	return 0;
}

static int ch32v00x_systick_init(void)
{
	IRQ_CONNECT(DT_INST_IRQN(0), 0, ch32v00x_systick_irq, NULL, 0);

	SYSTICK->CTLR = 0;
	SYSTICK->SR = 0;
	SYSTICK->CNT = 0;
	SYSTICK->CMP = CYCLES_PER_TICK;
	SYSTICK->CTLR = STK_STCLK | STK_STIE | STK_STE;

	irq_enable(DT_INST_IRQN(0));

	return 0;
}

SYS_INIT(ch32v00x_systick_init, PRE_KERNEL_2, CONFIG_SYSTEM_CLOCK_INIT_PRIORITY);
