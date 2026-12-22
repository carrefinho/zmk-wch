/*
 * Copyright (c) 2026 carrefinho
 * SPDX-License-Identifier: MIT
 */
#include "nimble/nimble_npl.h"

void ble_npl_eventq_init(struct ble_npl_eventq *evq)
{
	sys_dlist_init(&evq->list);
	k_sem_init(&evq->sem, 0, K_SEM_MAX_LIMIT);
}

void ble_npl_event_init(struct ble_npl_event *ev, ble_npl_event_fn *fn, void *arg)
{
	sys_dnode_init(&ev->node);
	ev->fn = fn;
	ev->arg = arg;
}

bool ble_npl_event_is_queued(struct ble_npl_event *ev)
{
	return sys_dnode_is_linked(&ev->node);
}

void *ble_npl_event_get_arg(struct ble_npl_event *ev)
{
	return ev->arg;
}

void ble_npl_event_set_arg(struct ble_npl_event *ev, void *arg)
{
	ev->arg = arg;
}

void ble_npl_event_run(struct ble_npl_event *ev)
{
	ev->fn(ev);
}

void ble_npl_eventq_put(struct ble_npl_eventq *evq, struct ble_npl_event *ev)
{
	unsigned int key = irq_lock();

	if (sys_dnode_is_linked(&ev->node)) {
		irq_unlock(key);
		return;
	}
	sys_dlist_append(&evq->list, &ev->node);
	irq_unlock(key);
	k_sem_give(&evq->sem);
}

void ble_npl_eventq_remove(struct ble_npl_eventq *evq, struct ble_npl_event *ev)
{
	unsigned int key = irq_lock();

	ARG_UNUSED(evq);
	/* The semaphore keeps its count: a reader that finds nothing waits again. */
	if (sys_dnode_is_linked(&ev->node)) {
		sys_dlist_remove(&ev->node);
	}
	irq_unlock(key);
}

struct ble_npl_event *ble_npl_eventq_get(struct ble_npl_eventq *evq, ble_npl_time_t tmo)
{
	k_timeout_t t = tmo == BLE_NPL_TIME_FOREVER ? K_FOREVER : K_TICKS(tmo);

	while (k_sem_take(&evq->sem, t) == 0) {
		unsigned int key = irq_lock();
		sys_dnode_t *n = sys_dlist_get(&evq->list);

		irq_unlock(key);
		if (n != NULL) {
			return CONTAINER_OF(n, struct ble_npl_event, node);
		}
	}
	return NULL;
}

static void callout_expired(struct k_timer *t)
{
	struct ble_npl_callout *co = CONTAINER_OF(t, struct ble_npl_callout, timer);

	if (co->evq != NULL) {
		ble_npl_eventq_put(co->evq, &co->ev);
	} else {
		co->ev.fn(&co->ev);
	}
}

void ble_npl_callout_init(struct ble_npl_callout *co, struct ble_npl_eventq *evq,
			  ble_npl_event_fn *ev_cb, void *ev_arg)
{
	/* NimBLE initialises again on HCI reset, perhaps while running. */
	if (co->timer.expiry_fn == callout_expired) {
		k_timer_stop(&co->timer);
	}
	k_timer_init(&co->timer, callout_expired, NULL);
	co->evq = evq;
	ble_npl_event_init(&co->ev, ev_cb, ev_arg);
}

ble_npl_error_t ble_npl_callout_reset(struct ble_npl_callout *co, ble_npl_time_t ticks)
{
	k_timer_start(&co->timer, K_TICKS(ticks), K_NO_WAIT);
	return BLE_NPL_OK;
}

void ble_npl_callout_stop(struct ble_npl_callout *co)
{
	k_timer_stop(&co->timer);
	if (co->evq != NULL) {
		ble_npl_eventq_remove(co->evq, &co->ev);
	}
}

bool ble_npl_callout_is_active(struct ble_npl_callout *co)
{
	return k_timer_remaining_ticks(&co->timer) != 0 || ble_npl_event_is_queued(&co->ev);
}

ble_npl_time_t ble_npl_time_get(void)
{
	return (ble_npl_time_t)k_uptime_ticks();
}

ble_npl_time_t ble_npl_time_ms_to_ticks32(uint32_t ms)
{
	return k_ms_to_ticks_ceil32(ms);
}

ble_npl_error_t ble_npl_time_ms_to_ticks(uint32_t ms, ble_npl_time_t *out_ticks)
{
	*out_ticks = k_ms_to_ticks_ceil32(ms);
	return BLE_NPL_OK;
}

uint32_t ble_npl_hw_enter_critical(void)
{
	return irq_lock();
}

void ble_npl_hw_exit_critical(uint32_t ctx)
{
	irq_unlock(ctx);
}

bool ble_npl_hw_is_in_critical(void)
{
	unsigned int key = irq_lock();

	irq_unlock(key);
	return !arch_irq_unlocked(key);
}
