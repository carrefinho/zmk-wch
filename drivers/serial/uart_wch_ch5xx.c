/*
 * Copyright (c) 2026 carrefinho
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT wch_ch5xx_uart

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/irq.h>
#include <zephyr/sys/sys_io.h>

#include <soc.h>

/* 16550-like, but with every register at its own address */
#define MCR 0x00
#define IER 0x01
#define FCR 0x02
#define LCR 0x03
#define IIR 0x04
#define LSR 0x05
#define RBR 0x08
#define THR 0x08
#define RFC 0x0A /* bytes in the receive FIFO */
#define TFC 0x0B /* bytes in the transmit FIFO */
#define DL  0x0C
#define DIV 0x0E

#define FIFO_SIZE 8
#define CPU_HZ    DT_PROP(DT_NODELABEL(cpu0), clock_frequency)

struct uart_ch5xx_config {
	mem_addr_t base;
	uint32_t speed;
	struct gpio_dt_spec tx;
	struct gpio_dt_spec rx;
	void (*irq_config)(void);
};

struct uart_ch5xx_data {
	uart_irq_callback_user_data_t cb;
	void *user_data;
};

static mem_addr_t base(const struct device *dev)
{
	return ((const struct uart_ch5xx_config *)dev->config)->base;
}

static int uart_ch5xx_poll_in(const struct device *dev, unsigned char *c)
{
	if (sys_read8(base(dev) + RFC) == 0) {
		return -1;
	}
	*c = sys_read8(base(dev) + RBR);
	return 0;
}

static void uart_ch5xx_poll_out(const struct device *dev, unsigned char c)
{
	while (sys_read8(base(dev) + TFC) >= FIFO_SIZE) {
	}
	sys_write8(c, base(dev) + THR);
}

static int uart_ch5xx_err_check(const struct device *dev)
{
	uint8_t lsr = sys_read8(base(dev) + LSR); /* reading clears the errors */

	return ((lsr & RB_LSR_OVER_ERR) ? UART_ERROR_OVERRUN : 0) |
	       ((lsr & RB_LSR_PAR_ERR) ? UART_ERROR_PARITY : 0) |
	       ((lsr & RB_LSR_FRAME_ERR) ? UART_ERROR_FRAMING : 0) |
	       ((lsr & RB_LSR_BREAK_ERR) ? UART_BREAK : 0);
}

#ifdef CONFIG_UART_INTERRUPT_DRIVEN

static void ier(const struct device *dev, uint8_t bits, bool on)
{
	unsigned int key = irq_lock();
	uint8_t v = sys_read8(base(dev) + IER);

	sys_write8(on ? v | bits : v & ~bits, base(dev) + IER);
	irq_unlock(key);
}

static int uart_ch5xx_fifo_fill(const struct device *dev, const uint8_t *data, int len)
{
	int n = 0;

	while (n < len && sys_read8(base(dev) + TFC) < FIFO_SIZE) {
		sys_write8(data[n++], base(dev) + THR);
	}
	return n;
}

static int uart_ch5xx_fifo_read(const struct device *dev, uint8_t *data, const int len)
{
	int n = 0;

	while (n < len && uart_ch5xx_poll_in(dev, &data[n]) == 0) {
		n++;
	}
	return n;
}

static void uart_ch5xx_irq_tx_enable(const struct device *dev)
{
	ier(dev, RB_IER_THR_EMPTY, true);
}

static void uart_ch5xx_irq_tx_disable(const struct device *dev)
{
	ier(dev, RB_IER_THR_EMPTY, false);
}

static int uart_ch5xx_irq_tx_ready(const struct device *dev)
{
	return (sys_read8(base(dev) + IER) & RB_IER_THR_EMPTY) != 0 &&
	       sys_read8(base(dev) + TFC) < FIFO_SIZE;
}

static int uart_ch5xx_irq_tx_complete(const struct device *dev)
{
	return (sys_read8(base(dev) + LSR) & RB_LSR_TX_ALL_EMP) != 0;
}

static void uart_ch5xx_irq_rx_enable(const struct device *dev)
{
	ier(dev, RB_IER_RECV_RDY, true);
}

static void uart_ch5xx_irq_rx_disable(const struct device *dev)
{
	ier(dev, RB_IER_RECV_RDY, false);
}

static int uart_ch5xx_irq_rx_ready(const struct device *dev)
{
	return (sys_read8(base(dev) + IER) & RB_IER_RECV_RDY) != 0 &&
	       sys_read8(base(dev) + RFC) != 0;
}

static void uart_ch5xx_irq_err_enable(const struct device *dev)
{
	ier(dev, RB_IER_LINE_STAT, true);
}

static void uart_ch5xx_irq_err_disable(const struct device *dev)
{
	ier(dev, RB_IER_LINE_STAT, false);
}

static int uart_ch5xx_irq_is_pending(const struct device *dev)
{
	return uart_ch5xx_irq_tx_ready(dev) || uart_ch5xx_irq_rx_ready(dev);
}

static int uart_ch5xx_irq_update(const struct device *dev)
{
	ARG_UNUSED(dev);
	return 1;
}

static void uart_ch5xx_irq_callback_set(const struct device *dev, uart_irq_callback_user_data_t cb,
					void *user_data)
{
	struct uart_ch5xx_data *data = dev->data;

	data->cb = cb;
	data->user_data = user_data;
}

static void uart_ch5xx_isr(const struct device *dev)
{
	struct uart_ch5xx_data *data = dev->data;

	(void)sys_read8(base(dev) + IIR); /* acknowledges an empty transmit FIFO */
	if (data->cb != NULL) {
		data->cb(dev, data->user_data);
	}
}

#endif /* CONFIG_UART_INTERRUPT_DRIVEN */

static DEVICE_API(uart, uart_ch5xx_api) = {
	.poll_in = uart_ch5xx_poll_in,
	.poll_out = uart_ch5xx_poll_out,
	.err_check = uart_ch5xx_err_check,
#ifdef CONFIG_UART_INTERRUPT_DRIVEN
	.fifo_fill = uart_ch5xx_fifo_fill,
	.fifo_read = uart_ch5xx_fifo_read,
	.irq_tx_enable = uart_ch5xx_irq_tx_enable,
	.irq_tx_disable = uart_ch5xx_irq_tx_disable,
	.irq_tx_ready = uart_ch5xx_irq_tx_ready,
	.irq_tx_complete = uart_ch5xx_irq_tx_complete,
	.irq_rx_enable = uart_ch5xx_irq_rx_enable,
	.irq_rx_disable = uart_ch5xx_irq_rx_disable,
	.irq_rx_ready = uart_ch5xx_irq_rx_ready,
	.irq_err_enable = uart_ch5xx_irq_err_enable,
	.irq_err_disable = uart_ch5xx_irq_err_disable,
	.irq_is_pending = uart_ch5xx_irq_is_pending,
	.irq_update = uart_ch5xx_irq_update,
	.irq_callback_set = uart_ch5xx_irq_callback_set,
#endif
};

static int uart_ch5xx_init(const struct device *dev)
{
	const struct uart_ch5xx_config *cfg = dev->config;
	int err;

	/* 16 clocks a bit, after a fixed doubling: divisor = clock / 8 / baud */
	sys_write8(1, cfg->base + DIV);
	sys_write16((CPU_HZ / 4 / cfg->speed + 1) / 2, cfg->base + DL);
	sys_write8(RB_FCR_FIFO_EN | RB_FCR_TX_FIFO_CLR | RB_FCR_RX_FIFO_CLR, cfg->base + FCR);
	sys_write8(RB_LCR_WORD_SZ, cfg->base + LCR);
	sys_write8(RB_IER_TXD_EN, cfg->base + IER);

	err = gpio_pin_configure_dt(&cfg->tx, GPIO_OUTPUT_HIGH);
	if (err == 0 && cfg->rx.port != NULL) {
		err = gpio_pin_configure_dt(&cfg->rx, GPIO_INPUT | GPIO_PULL_UP);
	}
	if (err != 0) {
		return err;
	}

#ifdef CONFIG_UART_INTERRUPT_DRIVEN
	cfg->irq_config();
	sys_write8(RB_MCR_INT_OE, cfg->base + MCR);
#endif
	return 0;
}

#define UART_CH5XX_INIT(n)                                                                         \
	IF_ENABLED(CONFIG_UART_INTERRUPT_DRIVEN, (                                                 \
		static void uart_ch5xx_irq_config_##n(void)                                        \
		{                                                                                  \
			IRQ_CONNECT(DT_INST_IRQN(n), 0, uart_ch5xx_isr, DEVICE_DT_INST_GET(n), 0); \
			irq_enable(DT_INST_IRQN(n));                                               \
		}                                                                                  \
	))                                                                                         \
	static const struct uart_ch5xx_config uart_ch5xx_config_##n = {                            \
		.base = DT_INST_REG_ADDR(n),                                                       \
		.speed = DT_INST_PROP(n, current_speed),                                           \
		.tx = GPIO_DT_SPEC_INST_GET(n, tx_gpios),                                          \
		.rx = GPIO_DT_SPEC_INST_GET_OR(n, rx_gpios, {0}),                                  \
		IF_ENABLED(CONFIG_UART_INTERRUPT_DRIVEN,                                           \
			   (.irq_config = uart_ch5xx_irq_config_##n,))                             \
	};                                                                                         \
	static struct uart_ch5xx_data uart_ch5xx_data_##n;                                         \
	DEVICE_DT_INST_DEFINE(n, uart_ch5xx_init, NULL, &uart_ch5xx_data_##n,                      \
			      &uart_ch5xx_config_##n, PRE_KERNEL_1, CONFIG_SERIAL_INIT_PRIORITY,   \
			      &uart_ch5xx_api);

DT_INST_FOREACH_STATUS_OKAY(UART_CH5XX_INIT)
