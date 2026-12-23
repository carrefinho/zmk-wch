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

/* Switch from the LDO to the DC/DC converter. Deep sleep switches back. */
void ch5xx_dcdc_start(void);

#endif
