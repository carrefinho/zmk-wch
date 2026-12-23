/*
 * Copyright (c) 2026 carrefinho
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/pm/pm.h>
#include <zephyr/pm/policy.h>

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

bool __weak ch5xx_sleep_allowed(void)
{
	return true;
}

void __weak ch5xx_sleep_before(void)
{
}

void __weak ch5xx_sleep_after(void)
{
}

/*
 * In place of Zephyr's default policy. If the answer is no, the CPU goes on to
 * a plain wfi. Finding out only in pm_state_set() would keep interrupts off for
 * too long: the radio needs them within tens of microseconds.
 */
const struct pm_state_info *pm_policy_next_state(uint8_t cpu, int32_t ticks)
{
	const struct pm_state_info *state;

	if (!ch5xx_sleep_allowed() || pm_state_cpu_get_all(cpu, &state) == 0 ||
	    pm_policy_state_lock_is_active(state->state, state->substate_id)) {
		return NULL;
	}
	if (ticks != K_TICKS_FOREVER &&
	    ticks < k_us_to_ticks_ceil32(state->min_residency_us + state->exit_latency_us)) {
		return NULL;
	}

	return state;
}

/* Entered with interrupts masked; a pending one ends wfi. */
void pm_state_set(enum pm_state state, uint8_t substate_id)
{
	uint32_t start;
	bool slept;

	ARG_UNUSED(substate_id);

	if (state != PM_STATE_SUSPEND_TO_IDLE) {
		return;
	}

	uart_drain();
	ch5xx_sleep_before();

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

	/*
	 * An interrupt just before wfi means that the chip did not sleep. The plan
	 * must not stay armed then: the next wfi, a light one, would carry it out.
	 */
	SYS_SAFE_ACCESS(
		R16_POWER_PLAN &= ~(RB_PWR_PLAN_EN | RB_XT_PRE_EN);
		R8_PLL_CONFIG &= ~BIT(5);
		R8_XT32M_TUNE = (R8_XT32M_TUNE & 0xfc) | 0x01;
	);
	PFIC->SCTLR &= ~CH5XX_SLEEPDEEP;
	slept = SysTick->CTLR == 0;
	if (!slept) {
		/* The plan had also turned the converter off. */
		start = SysTick->CNT;
		ch5xx_dcdc_charge();
		while (SysTick->CNT - start < CH5XX_DCDC_CHARGE_US * 63) {
		}
		ch5xx_dcdc_start();
		return;
	}
	ch5xx_systick_start();
	start = SysTick->CNT;
	ch5xx_dcdc_charge();

	ch5xx_sleep_after();

	while (SysTick->CNT - start < CH5XX_DCDC_CHARGE_US * 63) {
	}
	ch5xx_dcdc_start();
}

void pm_state_exit_post_ops(enum pm_state state, uint8_t substate_id)
{
	ARG_UNUSED(state);
	ARG_UNUSED(substate_id);

	irq_unlock(MSTATUS_IEN);
}
