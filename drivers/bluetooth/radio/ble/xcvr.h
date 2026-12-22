/* SPDX-License-Identifier: MIT */
#ifndef V208_BLE_XCVR_H
#define V208_BLE_XCVR_H

/*
 * How long before a scheduled start the controller calls the driver, in
 * microseconds. It has to cover the scheduler and its interrupt, building and
 * encrypting the packet, settling in transmit mode and the 29 us between the
 * transmit command and the preamble.
 *
 * The controller keeps this in a uint8_t (g_ble_ll_sched_offset_ticks) and the
 * tick is 1 us, so it must not exceed 255.
 */
#define XCVR_TX_SCHED_DELAY_USECS (240)

#endif
