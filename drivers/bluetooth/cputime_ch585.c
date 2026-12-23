/*
 * Copyright (c) 2026 carrefinho
 * SPDX-License-Identifier: MIT
 *
 * NimBLE's hal_timer for the CH585, at 1 MHz, on the CPU's SysTick. The chip's
 * other timers have only 26 bits.
 */
#include <errno.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <soc.h>

#include "os/os.h"
#include "os/queue.h"
#include "hal/hal_timer.h"

/* 62.4 MHz: 624 cycles are 10 us. */
#define CYCLES_PER_10US 624U
/* SysTick wraps after 68 s. Move the reference along long before that. */
#define MAX_CYCLES      (20U * 62400000U)
#define MAX_US          20000000U

#define STK_IE BIT(1)

static TAILQ_HEAD(, hal_timer) queue = TAILQ_HEAD_INITIALIZER(queue);

/* The time was ref_us when SysTick was at ref_cycles. */
static uint32_t ref_us;
static uint32_t ref_cycles;

/* Call these with interrupts locked. */
static uint32_t now_us(void)
{
	uint32_t d = SysTick->CNT - ref_cycles;

	if (d >= MAX_CYCLES) {
		/* A whole number of 10 us, so that nothing is lost to rounding. */
		uint32_t n = d / CYCLES_PER_10US;

		ref_us += n * 10;
		ref_cycles += n * CYCLES_PER_10US;
		d -= n * CYCLES_PER_10US;
	}
	return ref_us + d / CYCLES_PER_10US * 10 + d % CYCLES_PER_10US * 10 / CYCLES_PER_10US;
}

static void arm_first(void)
{
	struct hal_timer *t = TAILQ_FIRST(&queue);
	uint32_t now = now_us();
	uint32_t ahead = MAX_US;
	uint32_t us;
	uint32_t match;

	if (t != NULL && (int32_t)(t->expiry - now) < (int32_t)MAX_US) {
		ahead = (int32_t)(t->expiry - now) > 0 ? t->expiry - now : 0;
	}
	us = now + ahead - ref_us;
	/* Rounded up: the time must have come when the interrupt does. */
	match = ref_cycles + us / 10 * CYCLES_PER_10US + (us % 10 * CYCLES_PER_10US + 9) / 10;
	SysTick->CMP = match;
	SysTick->SR = 0;
	/* It only fires on equality. */
	if ((int32_t)(SysTick->CNT - match) >= 0) {
		PFIC->IPSR[SysTick_IRQn / 32] = BIT(SysTick_IRQn % 32);
	}
}

static void systick_isr(const void *unused)
{
	struct hal_timer *t;

	ARG_UNUSED(unused);
	SysTick->SR = 0;
	while ((t = TAILQ_FIRST(&queue)) != NULL && (int32_t)(now_us() - t->expiry) >= 0) {
		TAILQ_REMOVE(&queue, t, link);
		t->link.tqe_prev = NULL;
		t->cb_func(t->cb_arg);
	}
	arm_first();
}

int hal_timer_config(int timer_num, uint32_t freq_hz)
{
	unsigned int key;

	ARG_UNUSED(timer_num);
	if (freq_hz != 1000000) {
		return -EINVAL;
	}
	key = irq_lock();
	ref_cycles = SysTick->CNT;
	ref_us = 0;
	SysTick->CTLR |= STK_IE;
	IRQ_CONNECT(SysTick_IRQn, 0, systick_isr, NULL, 0);
	irq_enable(SysTick_IRQn);
	arm_first();
	irq_unlock(key);
	return 0;
}

uint32_t hal_timer_read(int timer_num)
{
	unsigned int key = irq_lock();
	uint32_t t = now_us();

	ARG_UNUSED(timer_num);
	irq_unlock(key);
	return t;
}

int hal_timer_set_cb(int timer_num, struct hal_timer *t, hal_timer_cb cb, void *arg)
{
	ARG_UNUSED(timer_num);
	t->cb_func = cb;
	t->cb_arg = arg;
	t->link.tqe_prev = NULL;
	return 0;
}

int hal_timer_start_at(struct hal_timer *t, uint32_t tick)
{
	struct hal_timer *e;
	unsigned int key;

	if (t->cb_func == NULL) {
		return -EINVAL;
	}
	key = irq_lock();
	if (t->link.tqe_prev != NULL) {
		TAILQ_REMOVE(&queue, t, link);
	}
	t->expiry = tick;
	TAILQ_FOREACH(e, &queue, link) {
		if ((int32_t)(tick - e->expiry) < 0) {
			TAILQ_INSERT_BEFORE(e, t, link);
			break;
		}
	}
	if (e == NULL) {
		TAILQ_INSERT_TAIL(&queue, t, link);
	}
	arm_first();
	irq_unlock(key);
	return 0;
}

int hal_timer_stop(struct hal_timer *t)
{
	unsigned int key = irq_lock();

	if (t->link.tqe_prev != NULL) {
		TAILQ_REMOVE(&queue, t, link);
		t->link.tqe_prev = NULL;
		arm_first();
	}
	irq_unlock(key);
	return 0;
}
