/*
 * SPDX-License-Identifier: MIT
 *
 * CH585 implementation of NimBLE's controller/ble_hw.h: AES block, random
 * numbers and addresses from the port, no hardware filter or resolving list.
 */
#include <stdint.h>

#include "syscfg/syscfg.h"
#include "os/os.h"
#include "nimble/ble.h"
#include "controller/ble_hw.h"

#include "ch585_radio.h"

/* AES ----------------------------------------------------------------------- */

CH585_INLINE void load_block(uint32_t w[4], const uint8_t *b)
{
	uint32_t i;

	for (i = 0; i < 4u; i++, b += 4) {
		w[i] = b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24;
	}
}

CH585_RAMFUNC int ble_hw_encrypt_block(struct ble_encryption_block *ecb)
{
	uint32_t key[4], block[4];
	os_sr_t sr;
	uint32_t i;
	int err;

	load_block(key, ecb->key);
	load_block(block, ecb->plain_text);

	/* The radio interrupts use the same block for AES-CCM. About 2 us. */
	OS_ENTER_CRITICAL(sr);
	ch585_aes_start(key, block);
	err = ch585_aes_finish(block);
	OS_EXIT_CRITICAL(sr);

	for (i = 0; i < 16u; i++) {
		ecb->cipher_text[i] = (uint8_t)(block[i >> 2] >> (8u * (i & 3u)));
	}
	return err ? -1 : 0;
}

/* Random numbers ------------------------------------------------------------ */

static ble_rng_isr_cb_t rng_cb;
static volatile uint8_t rng_running;

int ble_hw_rng_init(ble_rng_isr_cb_t cb, int bias)
{
	(void)bias;
	rng_cb = cb;
	return 0;
}

/*
 * The controller expects a generator that calls back with one byte at a time
 * until told to stop, which it does when its buffer is full. The port has bytes
 * ready at any time, so fill the buffer here and now.
 */
CH585_RAMFUNC int ble_hw_rng_start(void)
{
	uint8_t bytes[8];
	uint32_t i;

	if (!rng_cb) {
		return -1;
	}
	rng_running = 1;
	while (rng_running) {
		ch585_port_random(bytes, sizeof(bytes));
		for (i = 0; i < sizeof(bytes) && rng_running; i++) {
			rng_cb(bytes[i]);
		}
	}
	return 0;
}

CH585_RAMFUNC int ble_hw_rng_stop(void)
{
	rng_running = 0;
	return 0;
}

uint8_t ble_hw_rng_read(void)
{
	uint8_t byte;

	ch585_port_random(&byte, sizeof(byte));
	return byte;
}

/* Addresses ----------------------------------------------------------------- */

/* 0 if the chip has a usable id: not blank, not erased. */
static int unique_id(uint8_t id[6])
{
	uint8_t all_and = 0xff, all_or = 0;
	uint32_t i;

	ch585_port_unique_id(id);
	for (i = 0; i < 6u; i++) {
		all_and &= id[i];
		all_or |= id[i];
	}
	return (all_and == 0xff || all_or == 0) ? -1 : 0;
}

int ble_hw_get_public_addr(ble_addr_t *addr)
{
	if (unique_id(addr->val)) {
		return -1;
	}
	addr->type = BLE_ADDR_PUBLIC;
	return 0;
}

int ble_hw_get_static_addr(ble_addr_t *addr)
{
	if (unique_id(addr->val)) {
		return -1;
	}
	/* Static random addresses have the two top bits set. */
	addr->val[5] |= 0xc0;
	addr->type = BLE_ADDR_RANDOM;
	return 0;
}

/* No hardware filter list ---------------------------------------------------- */

uint8_t ble_hw_whitelist_size(void)
{
	return 0;
}

void ble_hw_whitelist_clear(void)
{
}

void ble_hw_whitelist_rmv(const uint8_t *addr, uint8_t addr_type)
{
	(void)addr;
	(void)addr_type;
}

int ble_hw_whitelist_add(const uint8_t *addr, uint8_t addr_type)
{
	(void)addr;
	(void)addr_type;
	return BLE_ERR_MEM_CAPACITY;
}

void ble_hw_whitelist_enable(void)
{
}

void ble_hw_whitelist_disable(void)
{
}

int ble_hw_whitelist_match(void)
{
	return 0;
}

/*
 * No hardware resolving list. With a size of 0 the controller refuses to add
 * entries, and the host has to resolve addresses itself.
 */

void ble_hw_resolv_list_clear(void)
{
}

int ble_hw_resolv_list_add(uint8_t *irk)
{
	(void)irk;
	return BLE_ERR_MEM_CAPACITY;
}

void ble_hw_resolv_list_rmv(int index)
{
	(void)index;
}

uint8_t ble_hw_resolv_list_size(void)
{
	return 0;
}

CH585_RAMFUNC int ble_hw_resolv_list_match(void)
{
	return -1;
}
