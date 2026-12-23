/*
 * Copyright (c) 2026 carrefinho
 * SPDX-License-Identifier: MIT
 *
 * On-chip flash of the CH585: a serial flash behind a small controller, which
 * the datasheet leaves out. The command sequences are adapted from ch32fun's
 * extralibs/ch5xx_flash.h, MIT, see include/ch32fun/LICENSE.
 *
 * Code cannot run from flash while a command is active. Everything between
 * open and close is in RAM and runs with interrupts off: about 17 ms to erase
 * a sector and 2 ms to program a page.
 */
#define DT_DRV_COMPAT wch_ch5xx_flash_controller

#include <errno.h>
#include <string.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/sys_io.h>

#include <soc.h>

#define FLASH_NODE  DT_INST(0, soc_nv_flash)
#define FLASH_SIZE  DT_REG_SIZE(FLASH_NODE)
#define SECTOR_SIZE DT_PROP(FLASH_NODE, erase_block_size)
#define WORD_SIZE   DT_PROP(FLASH_NODE, write_block_size)
#define PAGE_SIZE   256
/*
 * What the CPU reads from an erased word. Zephyr's storage layers need every
 * erased byte to read the same, so reads and writes swap this value with all
 * ones. A swap keeps every other value as it is, and loses none.
 */
#define ERASED_WORD 0xf3f9bda9U

#define CMD_PAGE_PROGRAM 0x02
#define CMD_READ_STATUS  0x05
#define CMD_WRITE_ENABLE 0x06
#define CMD_SECTOR_ERASE 0x20
#define CMD_RESET_MODE   0xff

#define STATUS_BUSY BIT(0)
/* Far above the datasheet's 30 ms for a sector erase. */
#define WAIT_POLLS  200000

static K_SEM_DEFINE(lock, 1, 1);

/* Zephyr has no __ramfunc for RISC-V. Initialised data is copied to RAM at boot. */
#define RAM_FUNC   __attribute__((noinline, section(".data.flash_wch_ch5xx")))
#define RAM_INLINE static ALWAYS_INLINE

RAM_INLINE void ready(void)
{
	while ((R8_FLASH_CTRL & BIT(7)) != 0) {
	}
}

RAM_INLINE void begin(uint8_t cmd)
{
	R8_FLASH_CTRL = 0;
	R8_FLASH_CTRL = 0x05;
	__asm__ volatile("nop\nnop");
	R8_FLASH_DATA = cmd;
}

RAM_INLINE void end(void)
{
	ready();
	R8_FLASH_CTRL = 0;
}

RAM_INLINE void put(uint8_t v)
{
	ready();
	R8_FLASH_DATA = v;
}

RAM_INLINE uint8_t get(void)
{
	ready();
	return R8_FLASH_DATA;
}

RAM_INLINE void open(uint8_t access)
{
	SYS_SAFE_ACCESS(R8_GLOB_ROM_CFG = access;);
	R8_FLASH_CTRL = 0x04;
	begin(CMD_RESET_MODE);
	ready();
	R8_FLASH_DATA = CMD_RESET_MODE;
	end();
}

RAM_INLINE void close(void)
{
	end();
	SYS_SAFE_ACCESS(R8_GLOB_ROM_CFG &= RB_ROM_CTRL_EN;);
}

RAM_INLINE void command_at(uint8_t cmd, uint32_t addr)
{
	begin(CMD_WRITE_ENABLE);
	end();
	begin(cmd);
	put(addr >> 16);
	put(addr >> 8);
	put(addr);
}

RAM_INLINE bool wait_done(void)
{
	end();
	for (int i = 0; i < WAIT_POLLS; i++) {
		uint8_t status;

		begin(CMD_READ_STATUS);
		(void)get();
		status = get();
		end();
		if ((status & STATUS_BUSY) == 0) {
			return true;
		}
	}
	return false;
}

static RAM_FUNC bool erase_sector(uint32_t addr)
{
	unsigned int key = irq_lock();
	bool ok;

	open(RB_ROM_CTRL_EN | RB_ROM_CODE_WE);
	command_at(CMD_SECTOR_ERASE, addr);
	ok = wait_done();
	close();
	irq_unlock(key);

	return ok;
}

/* Within one page. The data must be in RAM. */
static RAM_FUNC bool program(uint32_t addr, const uint32_t *data, size_t words)
{
	unsigned int key = irq_lock();
	bool ok;

	open(RB_ROM_CTRL_EN | RB_ROM_CODE_WE);
	command_at(CMD_PAGE_PROGRAM, addr);
	while (words-- > 0) {
		ready();
		R32_FLASH_DATA = *data++;
		for (int i = 0; i < 4; i++) {
			ready();
			R8_FLASH_CTRL = 0x15;
		}
	}
	ok = wait_done();
	close();
	irq_unlock(key);

	return ok;
}

static inline uint32_t swap_erased(uint32_t w)
{
	return w == ERASED_WORD ? UINT32_MAX : w == UINT32_MAX ? ERASED_WORD : w;
}

static bool in_range(off_t offset, size_t len)
{
	return offset >= 0 && offset <= FLASH_SIZE && len <= FLASH_SIZE - offset;
}

static int flash_ch5xx_read(const struct device *dev, off_t offset, void *data, size_t len)
{
	uint32_t addr = DT_REG_ADDR(FLASH_NODE) + offset;
	uint8_t *dst = data;

	ARG_UNUSED(dev);

	if (!in_range(offset, len)) {
		return -EINVAL;
	}
	while (len > 0) {
		uint32_t w = swap_erased(sys_read32(ROUND_DOWN(addr, 4)));
		size_t skip = addr % 4;
		size_t n = MIN(len, 4 - skip);

		memcpy(dst, (uint8_t *)&w + skip, n);
		addr += n;
		dst += n;
		len -= n;
	}

	return 0;
}

static int flash_ch5xx_write(const struct device *dev, off_t offset, const void *data, size_t len)
{
	static uint32_t page[PAGE_SIZE / 4];
	const uint8_t *src = data;
	int rc = 0;

	ARG_UNUSED(dev);

	if (!in_range(offset, len) || offset % WORD_SIZE != 0 || len % WORD_SIZE != 0) {
		return -EINVAL;
	}

	k_sem_take(&lock, K_FOREVER);
	while (len > 0 && rc == 0) {
		size_t n = MIN(len, PAGE_SIZE - offset % PAGE_SIZE);

		/* The source may be unaligned, or in flash. */
		memcpy(page, src, n);
		for (size_t i = 0; i < n / 4; i++) {
			page[i] = swap_erased(page[i]);
		}
		if (!program(offset, page, n / 4) ||
		    memcmp((const void *)(DT_REG_ADDR(FLASH_NODE) + offset), page, n) != 0) {
			rc = -EIO;
		}
		offset += n;
		src += n;
		len -= n;
	}
	k_sem_give(&lock);

	return rc;
}

static int flash_ch5xx_erase(const struct device *dev, off_t offset, size_t len)
{
	int rc = 0;

	ARG_UNUSED(dev);

	if (!in_range(offset, len) || offset % SECTOR_SIZE != 0 || len % SECTOR_SIZE != 0) {
		return -EINVAL;
	}

	k_sem_take(&lock, K_FOREVER);
	for (; len > 0 && rc == 0; offset += SECTOR_SIZE, len -= SECTOR_SIZE) {
		if (!erase_sector(offset)) {
			rc = -EIO;
		}
	}
	k_sem_give(&lock);

	return rc;
}

static const struct flash_parameters *flash_ch5xx_parameters(const struct device *dev)
{
	static const struct flash_parameters p = {
		.write_block_size = WORD_SIZE,
		.erase_value = 0xff,
	};

	ARG_UNUSED(dev);

	return &p;
}

#if defined(CONFIG_FLASH_PAGE_LAYOUT)
static void flash_ch5xx_layout(const struct device *dev, const struct flash_pages_layout **layout,
			       size_t *layout_size)
{
	static const struct flash_pages_layout l = {
		.pages_count = FLASH_SIZE / SECTOR_SIZE,
		.pages_size = SECTOR_SIZE,
	};

	ARG_UNUSED(dev);

	*layout = &l;
	*layout_size = 1;
}
#endif

static DEVICE_API(flash, flash_ch5xx_api) = {
	.read = flash_ch5xx_read,
	.write = flash_ch5xx_write,
	.erase = flash_ch5xx_erase,
	.get_parameters = flash_ch5xx_parameters,
#if defined(CONFIG_FLASH_PAGE_LAYOUT)
	.page_layout = flash_ch5xx_layout,
#endif
};

DEVICE_DT_INST_DEFINE(0, NULL, NULL, NULL, NULL, POST_KERNEL, CONFIG_FLASH_INIT_PRIORITY,
		      &flash_ch5xx_api);
