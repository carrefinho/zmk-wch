/*
 * Copyright (c) 2026 carrefinho
 * SPDX-License-Identifier: MIT
 *
 * What Zephyr fills RAM with at boot. It would call memset and memcpy, but
 * fastmem.c puts those in RAM, where at that point there is nothing yet.
 */
#include <stddef.h>
#include <stdint.h>

void z_early_memset(void *dst, int c, size_t n)
{
	uint8_t *d = dst;

	while (n-- > 0) {
		*d++ = c;
	}
}

void z_early_memcpy(void *dst, const void *src, size_t n)
{
	uint8_t *d = dst;
	const uint8_t *s = src;

	while (n-- > 0) {
		*d++ = *s++;
	}
}
