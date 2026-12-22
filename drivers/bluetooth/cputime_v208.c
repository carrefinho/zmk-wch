/*
 * Copyright (c) 2026 carrefinho
 * SPDX-License-Identifier: MIT
 *
 * NimBLE's hal_timer on TIM5, the one 32-bit timer of the CH32V208, at 1 MHz.
 */
#include <errno.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <hal_ch32fun.h>

#include "os/os.h"
#include "os/queue.h"
#include "hal/hal_timer.h"

/* The vendor header describes the 16-bit timers. */
#define TIM5_REG(off) (*(volatile uint32_t *)(TIM5_BASE + (off)))
#define T5_CTLR1      TIM5_REG(0x00)
#define T5_DMAINTENR  TIM5_REG(0x0c)
#define T5_INTFR      TIM5_REG(0x10)
#define T5_SWEVGR     TIM5_REG(0x14)
#define T5_CNT        TIM5_REG(0x24)
#define T5_PSC        TIM5_REG(0x28)
#define T5_ATRLR      TIM5_REG(0x2c)
#define T5_CH1CVR     TIM5_REG(0x34)
#define T5_CC1        BIT(1)

static TAILQ_HEAD(, hal_timer) queue = TAILQ_HEAD_INITIALIZER(queue);

/* Call with interrupts locked. */
static void arm_first(void)
{
	struct hal_timer *t = TAILQ_FIRST(&queue);

	if (t == NULL) {
		T5_DMAINTENR = 0;
		return;
	}
	T5_CH1CVR = t->expiry;
	T5_INTFR = ~T5_CC1;
	T5_DMAINTENR = T5_CC1;
	/*
	 * The match only fires on equality, so if that moment has gone raise the
	 * interrupt by hand. TIM5 ignores a software compare event (SWEVGR CC1G).
	 */
	if ((int32_t)(T5_CNT - t->expiry) >= 0) {
		NVIC_SetPendingIRQ(TIM5_IRQn);
	}
}

static void tim5_isr(const void *unused)
{
	struct hal_timer *t;

	ARG_UNUSED(unused);
	T5_INTFR = ~T5_CC1;
	while ((t = TAILQ_FIRST(&queue)) != NULL && (int32_t)(T5_CNT - t->expiry) >= 0) {
		TAILQ_REMOVE(&queue, t, link);
		t->link.tqe_prev = NULL;
		t->cb_func(t->cb_arg);
	}
	arm_first();
}

int hal_timer_config(int timer_num, uint32_t freq_hz)
{
	ARG_UNUSED(timer_num);
	if (freq_hz != 1000000) {
		return -EINVAL;
	}
	RCC->APB1PCENR |= RCC_APB1Periph_TIM5;
	T5_CTLR1 = 0;
	T5_PSC = sys_clock_hw_cycles_per_sec() / freq_hz - 1;
	T5_ATRLR = UINT32_MAX;
	T5_SWEVGR = BIT(0);
	T5_INTFR = 0;
	T5_CTLR1 = BIT(0);
	IRQ_CONNECT(TIM5_IRQn, 0, tim5_isr, NULL, 0);
	irq_enable(TIM5_IRQn);
	return 0;
}

uint32_t hal_timer_read(int timer_num)
{
	ARG_UNUSED(timer_num);
	return T5_CNT;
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
