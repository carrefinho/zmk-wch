/*
 * Copyright (c) 2026 carrefinho
 * SPDX-License-Identifier: MIT
 *
 * NimBLE's OS layer on Zephyr. Ticks are kernel ticks.
 */
#ifndef V208_NIMBLE_NPL_OS_H
#define V208_NIMBLE_NPL_OS_H

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/dlist.h>
#include "nimble/nimble_npl_atomic_builtin.h"

#define BLE_NPL_OS_ALIGNMENT  4
#define BLE_NPL_TIME_FOREVER  UINT32_MAX

typedef uint32_t ble_npl_time_t;
typedef int32_t ble_npl_stime_t;

struct ble_npl_event {
	sys_dnode_t node;
	ble_npl_event_fn *fn;
	void *arg;
};

struct ble_npl_eventq {
	sys_dlist_t list;
	struct k_sem sem;
};

struct ble_npl_callout {
	struct k_timer timer;
	struct ble_npl_eventq *evq;
	struct ble_npl_event ev;
};

struct ble_npl_mutex {
	struct k_mutex mutex;
};

struct ble_npl_sem {
	struct k_sem sem;
};

#endif
