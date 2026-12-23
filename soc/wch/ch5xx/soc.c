/*
 * Copyright (c) 2026 carrefinho
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/arch/cpu.h>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/tracing/tracing.h>

#include <soc.h>

#define CPU_HZ DT_PROP(DT_NODELABEL(cpu0), clock_frequency)

/* 312 MHz PLL output, divided. 78 MHz also exists, but the RTC does not work there. */
#define PLL_HZ     312000000
#define PLL_DIV    (PLL_HZ / CPU_HZ)
#define CLK_SYS_HSE_PLL (0x300 | 0x40)

BUILD_ASSERT(PLL_HZ % CPU_HZ == 0 && PLL_DIV >= 5 && PLL_DIV < 10,
	     "clock-frequency must be 62.4, 52 or 39 MHz");

#define XROM_312M_SEL BIT(4) /* R8_SAFE_MODE_CTRL, missing from the vendor header */

/* The 32 kHz crystal's pins must stay without pulls. */
#define LSE_PINS (BIT(10) | BIT(11))

void ch5xx_systick_start(void)
{
	SysTick->CTLR = BIT(2) | BIT(0); /* HCLK, enable */
}

void arch_busy_wait(uint32_t us)
{
	while (us > 0) {
		uint32_t step = MIN(us, 1000000);
		uint32_t start = SysTick->CNT;

		while (SysTick->CNT - start < step * (CPU_HZ / 100000) / 10) {
		}
		us -= step;
	}
}

void ch5xx_dcdc_charge(void)
{
	CH5XX_SAFE_WRITE(R16_AUX_POWER_ADJ |= RB_DCDC_CHARGE; R16_POWER_PLAN |= RB_PWR_DCDC_PRE;);
}

void ch5xx_dcdc_start(void)
{
	CH5XX_SAFE_WRITE(R16_POWER_PLAN |= RB_PWR_DCDC_EN;);
}

void soc_early_init_hook(void)
{
	/*
	 * WCH's flash settings for this clock. The faster 624 MHz flash clock hangs
	 * the chip with them, so do not rely on the bootloader to have picked 312.
	 */
	R8_SAFE_MODE_CTRL |= XROM_312M_SEL;
	CH5XX_SAFE_WRITE(R8_FLASH_SCK &= ~BIT(4); R8_FLASH_CFG = 0x01;);
	CH5XX_SAFE_WRITE(R16_CLK_SYS_CFG = CLK_SYS_HSE_PLL | PLL_DIV;);

	/*
	 * Floating inputs pick up mains hum and draw hundreds of uA in sleep.
	 * Drivers reconfigure the pins they own.
	 */
	R32_PA_PU = 0xFFFF & ~LSE_PINS;
	R32_PB_PU = 0xFFFFFF;

	ch5xx_systick_start();
	ch5xx_dcdc_charge();
	arch_busy_wait(CH5XX_DCDC_CHARGE_US);
	ch5xx_dcdc_start();
}

/*
 * PFIC_SCTLR is set up (intc_wch_pfic.c) so that a pending interrupt ends wfi
 * even with interrupts masked.
 */
void arch_cpu_idle(void)
{
#if defined(CONFIG_TRACING)
	sys_trace_idle();
#endif
	__asm__ volatile("wfi");
#if defined(CONFIG_TRACING)
	sys_trace_idle_exit();
#endif
	irq_unlock(MSTATUS_IEN);
}

void arch_cpu_atomic_idle(unsigned int key)
{
#if defined(CONFIG_TRACING)
	sys_trace_idle();
#endif
	__asm__ volatile("wfi");
#if defined(CONFIG_TRACING)
	sys_trace_idle_exit();
#endif
	irq_unlock(key);
}
