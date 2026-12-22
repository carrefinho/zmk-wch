/*
 * SPDX-License-Identifier: MIT
 *
 * What the CH32V208 radio driver gets from the system it runs on.
 */
#ifndef V208_PORT_H
#define V208_PORT_H

#include <stddef.h>
#include <stdint.h>

/* Runs from RAM: flash above 128 KB is several times slower. */
#define V208_RAMFUNC __attribute__((section(".v208_ramfunc"), noinline))

/* CPU cycles per microsecond. */
#define V208_CYCLES_PER_US 96u

/* Free-running, wraps at 32 bits. Same crystal as os_cputime_get32(). */
static inline uint32_t v208_port_cycles(void)
{
	return *(volatile uint32_t *)0xE000F008u;
}

/* Turns on the AHB clocks of the radio and AES blocks. Call before touching any of their registers. */
void v208_port_radio_clock_enable(void);

/*
 * Enable or disable the two radio interrupts at the interrupt controller. The
 * port calls the handlers below for them, at the highest priority and never
 * nested: neither with each other nor with the os_cputime timer callback.
 */
void v208_port_radio_irq_enable(void);
void v208_port_radio_irq_disable(void);

/* Fill buf with random bytes. Thread or interrupt context. */
void v208_port_random(void *buf, size_t len);

/* 48-bit unique device id, least significant byte first. */
void v208_port_unique_id(uint8_t id[6]);

/* Implemented by the driver. */
void v208_radio_bb_isr(void);  /* interrupt 63 */
void v208_radio_lle_isr(void); /* interrupt 64 */

#endif
