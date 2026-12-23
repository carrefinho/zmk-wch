/*
 * Copyright (c) 2026 carrefinho
 * SPDX-License-Identifier: MIT
 *
 * The radio driver of the chip being built for, under common names.
 */
#ifndef NIMBLE_CHIP_H
#define NIMBLE_CHIP_H

#if defined(CONFIG_SOC_CH585)
#include "ch585_port.h"
#include "radio_ch585/ch585_radio.h"
#define CHIP(name) ch585_##name
#else
#include "v208_port.h"
#include "radio/v208_radio.h"
#define CHIP(name) v208_##name
#endif

#endif
