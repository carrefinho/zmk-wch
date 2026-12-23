/*
 * Copyright (c) 2026 carrefinho
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/pm/pm.h>

#include <soc.h>

/* Keep all 128 KB of RAM and the CPU. The radio's registers are lost. */
#define SLEEP_PLAN (RB_PWR_PLAN_EN | RB_PWR_CORE | RB_PWR_RAM2K | RB_PWR_RAMX)

static void uart_drain(void)
{
	/* UART0 to UART3. Deep sleep would cut off a byte on its way out. */
	for (mem_addr_t lsr = 0x40003005; lsr < 0x40004000; lsr += 0x400) {
		while ((sys_read8(lsr) & RB_LSR_TX_ALL_EMP) == 0) {
		}
	}
}

/* Entered with interrupts masked; a pending one ends wfi. */
void pm_state_set(enum pm_state state, uint8_t substate_id)
{
	ARG_UNUSED(substate_id);

	if (state != PM_STATE_SUSPEND_TO_IDLE) {
		return;
	}

	uart_drain();

	SYS_SAFE_ACCESS(
		R8_BAT_DET_CTRL = 0;
		R8_XT32M_TUNE = (R8_XT32M_TUNE & 0xfc) | 0x03;
	);
	PFIC->SCTLR |= CH5XX_SLEEPDEEP;
	SYS_SAFE_ACCESS(
		R8_SLP_POWER_CTRL |= RB_RAM_RET_LV;
		R16_POWER_PLAN = SLEEP_PLAN;
		R8_PLL_CONFIG |= BIT(5);
	);

	__asm__ volatile("wfi");

	SYS_SAFE_ACCESS(
		R16_POWER_PLAN &= ~RB_XT_PRE_EN;
		R8_PLL_CONFIG &= ~BIT(5);
		R8_XT32M_TUNE = (R8_XT32M_TUNE & 0xfc) | 0x01;
	);
	PFIC->SCTLR &= ~CH5XX_SLEEPDEEP;
	ch5xx_systick_start();
	ch5xx_dcdc_start();
}

void pm_state_exit_post_ops(enum pm_state state, uint8_t substate_id)
{
	ARG_UNUSED(state);
	ARG_UNUSED(substate_id);

	irq_unlock(MSTATUS_IEN);
}
