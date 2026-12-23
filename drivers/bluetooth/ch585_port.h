/*
 * SPDX-License-Identifier: MIT
 *
 * What the CH585 radio driver gets from the system it runs on, and what it
 * gives back.
 */
#ifndef CH585_PORT_H
#define CH585_PORT_H

#include <stddef.h>
#include <stdint.h>

/* Runs from RAM: flash is 4 to 5 times slower. */
#define CH585_RAMFUNC __attribute__((section(".ch585_ramfunc"), noinline))

/* CPU cycles in 10 microseconds: 62.4 MHz. */
#define CH585_CYCLES_PER_10US 624u

/* Free-running, wraps at 32 bits. Same crystal as os_cputime_get32(). Restarts from 0 in deep sleep. */
static inline uint32_t ch585_port_cycles(void)
{
	return *(volatile uint32_t *)0xE000F008u;
}

/* Turns on the clocks of the radio and AES blocks. Call before touching any of their registers. */
void ch585_port_radio_clock_enable(void);

/*
 * Enable or disable the two radio interrupts at the interrupt controller. The
 * port calls the handlers below for them, never nested: neither with each other
 * nor with the os_cputime timer callback. Zephyr can hold them off for tens of
 * microseconds.
 */
void ch585_port_radio_irq_enable(void);
void ch585_port_radio_irq_disable(void);

/* Fill buf with random bytes. Thread or interrupt context. */
void ch585_port_random(void *buf, size_t len);

/* 48-bit unique device id, least significant byte first. */
void ch585_port_unique_id(uint8_t id[6]);

/* Implemented by the driver. ------------------------------------------------ */

void ch585_radio_bb_isr(void);  /* interrupt 20 */
void ch585_radio_lle_isr(void); /* interrupt 21 */

/*
 * Around deep sleep, called with interrupts off. sleep() returns 0 if the radio
 * is idle and may lose power now, nonzero if the chip must stay awake. wake()
 * brings the radio back to the state it had, ready for the next scheduled start;
 * the clocks are on again and the cycle counter runs. Only called if sleep()
 * returned 0. Both should be quick.
 */
int ch585_radio_sleep(void);
void ch585_radio_wake(void);

#endif
