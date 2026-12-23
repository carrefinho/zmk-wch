/*
 * Copyright (c) 2026 carrefinho
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>

#include <soc.h>

void sys_arch_reboot(int type)
{
	ARG_UNUSED(type);

	CH5XX_SAFE_WRITE(R8_RST_WDOG_CTRL |= RB_SOFTWARE_RESET;);

	while (1) {
	}
}
