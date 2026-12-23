/*
 * Copyright (c) 2026 carrefinho
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/toolchain.h>

GTEXT(__start)
GTEXT(__initialize)

SECTION_FUNC(vectors, ivt)
	.option norvc
	j	__start
	.rept	3
	.word	_isr_wrapper
	.endr
	.word	0xF3F9BDA9	/* marks a valid image, in place of vector 4 */
	.rept	CONFIG_VECTOR_TABLE_SIZE - 5
	.word	_isr_wrapper
	.endr

SECTION_FUNC(vectors, __start)
	/* INTSYSCR: no hardware stacking or nesting, whatever the bootloader left */
	csrw	0x804, zero
	/* CORECFGR: prefetch, plus the flash jump accelerator, which is off at reset */
	li	a0, 0x5
	csrw	0xbc0, a0
	li	a0, 3
	csrw	mtvec, a0
	j	__initialize
