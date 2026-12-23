/*
 * Copyright (c) 2026 carrefinho
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT wch_ch5xx_gpio

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/gpio/gpio_utils.h>
#include <zephyr/irq.h>
#include <zephyr/sys/sys_io.h>

#include <soc.h>

/* I/O registers */
#define DIR    0x00
#define PIN    0x04
#define OUT    0x08
#define CLR    0x0C
#define PU     0x10
#define PD_DRV 0x14 /* pull-down for inputs, stronger drive for outputs */
#define SET    0x18

/* Interrupt registers, 16 bits each and interleaved between the ports */
#define INT_EN   0x00
#define INT_MODE 0x04 /* 1: edge, 0: level. Polarity comes from the pin's OUT bit. */
#define INT_IF   0x0C

struct gpio_ch5xx_config {
	struct gpio_driver_config common;
	mem_addr_t io;
	mem_addr_t irq;
	void (*irq_config)(void);
	bool int_on_22_23;
};

struct gpio_ch5xx_data {
	struct gpio_driver_data common;
	sys_slist_t callbacks;
	uint16_t both_edges;
	struct k_spinlock lock;
};

static void rmw32(mem_addr_t reg, uint32_t mask, bool set)
{
	sys_write32(set ? sys_read32(reg) | mask : sys_read32(reg) & ~mask, reg);
}

static void rmw16(mem_addr_t reg, uint16_t mask, bool set)
{
	sys_write16(set ? sys_read16(reg) | mask : sys_read16(reg) & ~mask, reg);
}

static int pin_to_line(const struct gpio_ch5xx_config *cfg, gpio_pin_t pin)
{
	if (cfg->int_on_22_23) {
		if (pin == 22 || pin == 23) {
			return pin - 14;
		}
		if (pin == 8 || pin == 9) {
			return -ENOTSUP;
		}
	}
	return pin < 16 ? pin : -ENOTSUP;
}

static uint32_t lines_to_pins(const struct gpio_ch5xx_config *cfg, uint32_t lines)
{
	if (cfg->int_on_22_23) {
		return (lines & ~0x300) | (lines & 0x300) << 14;
	}
	return lines;
}

static int gpio_ch5xx_configure(const struct device *dev, gpio_pin_t pin, gpio_flags_t flags)
{
	const struct gpio_ch5xx_config *cfg = dev->config;
	struct gpio_ch5xx_data *data = dev->data;
	uint32_t bit = BIT(pin);
	k_spinlock_key_t key;

	if ((flags & GPIO_SINGLE_ENDED) != 0) {
		return -ENOTSUP;
	}
	if ((flags & GPIO_OUTPUT) != 0 && (flags & (GPIO_PULL_UP | GPIO_PULL_DOWN)) != 0) {
		return -ENOTSUP;
	}

	key = k_spin_lock(&data->lock);
	if ((flags & GPIO_OUTPUT) != 0) {
		if ((flags & GPIO_OUTPUT_INIT_HIGH) != 0) {
			sys_write32(bit, cfg->io + SET);
		} else if ((flags & GPIO_OUTPUT_INIT_LOW) != 0) {
			sys_write32(bit, cfg->io + CLR);
		}
	}
	rmw32(cfg->io + PU, bit, (flags & GPIO_PULL_UP) != 0);
	rmw32(cfg->io + PD_DRV, bit, (flags & GPIO_PULL_DOWN) != 0);
	rmw32(cfg->io + DIR, bit, (flags & GPIO_OUTPUT) != 0);
	k_spin_unlock(&data->lock, key);

	return 0;
}

static int gpio_ch5xx_get_raw(const struct device *dev, uint32_t *value)
{
	const struct gpio_ch5xx_config *cfg = dev->config;

	*value = sys_read32(cfg->io + PIN);
	return 0;
}

static int gpio_ch5xx_set_bits_raw(const struct device *dev, uint32_t pins)
{
	const struct gpio_ch5xx_config *cfg = dev->config;

	sys_write32(pins, cfg->io + SET);
	return 0;
}

static int gpio_ch5xx_clear_bits_raw(const struct device *dev, uint32_t pins)
{
	const struct gpio_ch5xx_config *cfg = dev->config;

	sys_write32(pins, cfg->io + CLR);
	return 0;
}

static int gpio_ch5xx_set_masked_raw(const struct device *dev, uint32_t mask, uint32_t value)
{
	const struct gpio_ch5xx_config *cfg = dev->config;

	sys_write32(mask & value, cfg->io + SET);
	sys_write32(mask & ~value, cfg->io + CLR);
	return 0;
}

static int gpio_ch5xx_toggle_bits(const struct device *dev, uint32_t pins)
{
	const struct gpio_ch5xx_config *cfg = dev->config;
	struct gpio_ch5xx_data *data = dev->data;
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	uint32_t out = sys_read32(cfg->io + OUT);

	sys_write32(pins & ~out, cfg->io + SET);
	sys_write32(pins & out, cfg->io + CLR);
	k_spin_unlock(&data->lock, key);
	return 0;
}

static int gpio_ch5xx_interrupt_configure(const struct device *dev, gpio_pin_t pin,
					  enum gpio_int_mode mode, enum gpio_int_trig trig)
{
	const struct gpio_ch5xx_config *cfg = dev->config;
	struct gpio_ch5xx_data *data = dev->data;
	int line = pin_to_line(cfg, pin);
	bool high = trig == GPIO_INT_TRIG_HIGH;
	k_spinlock_key_t key;

	if (line < 0) {
		return line;
	}

	key = k_spin_lock(&data->lock);
	rmw16(cfg->irq + INT_EN, BIT(line), false);
	data->both_edges &= ~BIT(line);

	if (mode != GPIO_INT_MODE_DISABLED) {
		if (trig == GPIO_INT_TRIG_BOTH) {
			data->both_edges |= BIT(line);
			high = (sys_read32(cfg->io + PIN) & BIT(pin)) == 0;
		}
		sys_write32(BIT(pin), cfg->io + (high ? SET : CLR));
		rmw16(cfg->irq + INT_MODE, BIT(line), mode == GPIO_INT_MODE_EDGE);
		sys_write16(BIT(line), cfg->irq + INT_IF);
		rmw16(cfg->irq + INT_EN, BIT(line), true);
	}
	k_spin_unlock(&data->lock, key);

	return 0;
}

static int gpio_ch5xx_manage_callback(const struct device *dev, struct gpio_callback *cb, bool set)
{
	struct gpio_ch5xx_data *data = dev->data;

	return gpio_manage_callback(&data->callbacks, cb, set);
}

static void gpio_ch5xx_isr(const struct device *dev)
{
	const struct gpio_ch5xx_config *cfg = dev->config;
	struct gpio_ch5xx_data *data = dev->data;
	uint16_t lines = sys_read16(cfg->irq + INT_IF) & sys_read16(cfg->irq + INT_EN);
	uint32_t both = lines_to_pins(cfg, lines & data->both_edges);

	if (both != 0) {
		/* One edge at a time in hardware: wait for the opposite one next. */
		uint32_t level = sys_read32(cfg->io + PIN);

		sys_write32(both & ~level, cfg->io + SET);
		sys_write32(both & level, cfg->io + CLR);
	}
	sys_write16(lines, cfg->irq + INT_IF);

	gpio_fire_callbacks(&data->callbacks, dev, lines_to_pins(cfg, lines));
}

static DEVICE_API(gpio, gpio_ch5xx_api) = {
	.pin_configure = gpio_ch5xx_configure,
	.port_get_raw = gpio_ch5xx_get_raw,
	.port_set_masked_raw = gpio_ch5xx_set_masked_raw,
	.port_set_bits_raw = gpio_ch5xx_set_bits_raw,
	.port_clear_bits_raw = gpio_ch5xx_clear_bits_raw,
	.port_toggle_bits = gpio_ch5xx_toggle_bits,
	.pin_interrupt_configure = gpio_ch5xx_interrupt_configure,
	.manage_callback = gpio_ch5xx_manage_callback,
};

static int gpio_ch5xx_init(const struct device *dev)
{
	const struct gpio_ch5xx_config *cfg = dev->config;

	if (cfg->int_on_22_23) {
		R16_PIN_ALTERNATE |= RB_PIN_INTX;
	}
	CH5XX_SAFE_WRITE(R8_SLP_WAKE_CTRL |= RB_SLP_GPIO_WAKE;);
	cfg->irq_config();
	return 0;
}

#define GPIO_CH5XX_INIT(n)                                                                         \
	static void gpio_ch5xx_irq_config_##n(void)                                                \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(n), 0, gpio_ch5xx_isr, DEVICE_DT_INST_GET(n), 0);         \
		irq_enable(DT_INST_IRQN(n));                                                       \
	}                                                                                          \
	static const struct gpio_ch5xx_config gpio_ch5xx_config_##n = {                            \
		.common = {.port_pin_mask = GPIO_PORT_PIN_MASK_FROM_DT_INST(n)},                   \
		.io = DT_INST_REG_ADDR_BY_IDX(n, 0),                                               \
		.irq = DT_INST_REG_ADDR_BY_IDX(n, 1),                                              \
		.irq_config = gpio_ch5xx_irq_config_##n,                                           \
		.int_on_22_23 = DT_INST_PROP(n, wch_int_on_22_23),                                 \
	};                                                                                         \
	static struct gpio_ch5xx_data gpio_ch5xx_data_##n;                                         \
	DEVICE_DT_INST_DEFINE(n, gpio_ch5xx_init, NULL, &gpio_ch5xx_data_##n,                      \
			      &gpio_ch5xx_config_##n, PRE_KERNEL_1, CONFIG_GPIO_INIT_PRIORITY,     \
			      &gpio_ch5xx_api);

DT_INST_FOREACH_STATUS_OKAY(GPIO_CH5XX_INIT)
