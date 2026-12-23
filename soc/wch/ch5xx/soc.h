/*
 * Copyright (c) 2026 carrefinho
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef SOC_WCH_CH5XX_SOC_H
#define SOC_WCH_CH5XX_SOC_H

#include <zephyr/irq.h>
#include <hal_ch32fun.h>

/* PFIC_SCTLR */
#define CH5XX_SLEEPDEEP BIT(2)

/*
 * Clock, power and RTC setup registers only accept writes for a few cycles
 * after the key, so an interrupt in between would lose them.
 */
#define CH5XX_SAFE_WRITE(...)                                                                      \
	do {                                                                                       \
		unsigned int key_ = irq_lock();                                                    \
		SYS_SAFE_ACCESS(__VA_ARGS__);                                                      \
		irq_unlock(key_);                                                                  \
	} while (0)

/* Start the free-running CPU clock counter. Deep sleep clears it. */
void ch5xx_systick_start(void);

/*
 * Switch from the LDO to the DC/DC converter. Deep sleep switches back. The
 * second half is due CH5XX_DCDC_CHARGE_US after the first.
 */
#define CH5XX_DCDC_CHARGE_US 61
void ch5xx_dcdc_charge(void);
void ch5xx_dcdc_start(void);

/*
 * Overridden by whoever else has something to say about deep sleep. All run
 * with interrupts off.
 *
 * allowed() is asked every time the CPU goes idle, also in between two radio
 * packets, so it has to be quick when the answer is no. before() is the last
 * thing before deep sleep and may cut it short with ch5xx_rtc_wake_within().
 */
bool ch5xx_sleep_allowed(void);
void ch5xx_sleep_before(void);
void ch5xx_sleep_after(void);

/* Bring the RTC alarm forward to this many 32 kHz cycles from now, if it is later. */
void ch5xx_rtc_wake_within(uint32_t cycles);

#endif
