/*
 * Copyright (c) 2026 carrefinho
 * SPDX-License-Identifier: MIT
 *
 * Runs NimBLE's link layer behind Zephyr's Bluetooth host.
 */
#define DT_DRV_COMPAT wch_ch32v208_bt_hci

#include <string.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/drivers/bluetooth.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <hal_ch32fun.h>

#include "os/os.h"
#include "os/os_cputime.h"
#include "nimble/transport.h"
#include "controller/ble_ll.h"
#include "v208_port.h"

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(hci_nimble_v208, CONFIG_BT_HCI_DRIVER_LOG_LEVEL);

/* BLE baseband and link engine, plus the block that gates the AES registers. */
#define RADIO_AHB_CLOCKS 0x30040
#define UNIQUE_ID        ((const volatile uint32_t *)0x1FFFF7E8)

/* Declared in no NimBLE header. */
void ble_ll_init(void);
void ble_ll_task(void *arg);
void os_msys_init(void);

/* Radio driver settings, in CPU cycles; see radio/NOTES.md. */
extern volatile int32_t v208_tx_timer_lead_cyc;
extern volatile int32_t v208_rx_end_delay_1m_cyc;

static bt_hci_recv_t host_recv;
static const struct device *hci_dev;

static K_KERNEL_STACK_DEFINE(ll_stack, CONFIG_BT_V208_LL_STACK_SIZE);
static struct k_thread ll_thread;

void v208_port_radio_clock_enable(void)
{
	RCC->AHBPCENR |= RADIO_AHB_CLOCKS;
}

void v208_port_radio_irq_enable(void)
{
	irq_enable(BB_IRQn);
	irq_enable(LLE_IRQn);
}

void v208_port_radio_irq_disable(void)
{
	irq_disable(BB_IRQn);
	irq_disable(LLE_IRQn);
}

void v208_port_unique_id(uint8_t id[6])
{
	uint32_t w[2] = {UNIQUE_ID[0], UNIQUE_ID[1] ^ UNIQUE_ID[2]};

	memcpy(id, w, 6);
}

/*
 * NOT SECURE. The chip has no random generator, and this is only a counter
 * scrambled with the chip id and boot timing. Keys made from it can be
 * guessed. Replace it before relying on pairing.
 */
void v208_port_random(void *buf, size_t len)
{
	static uint32_t s;
	uint8_t *p = buf;

	while (len-- > 0) {
		uint32_t x;

		s += 0x9E3779B9u;
		x = s ^ UNIQUE_ID[0] ^ (UNIQUE_ID[1] << 7) ^ v208_port_cycles();
		x = (x ^ (x >> 16)) * 0x85EBCA6Bu;
		x = (x ^ (x >> 13)) * 0xC2B2AE35u;
		*p++ = (x ^ (x >> 16)) & 0xff;
	}
}

static void ll_entry(void *a, void *b, void *c)
{
	ble_ll_task(NULL);
}

int ble_transport_to_hs_evt_impl(void *data)
{
	const uint8_t *ev = data;
	bool discardable = ev[0] == BT_HCI_EVT_LE_META_EVENT &&
			   ev[2] == BT_HCI_EVT_LE_ADVERTISING_REPORT;
	struct net_buf *buf = bt_buf_get_evt(ev[0], discardable,
					     discardable ? K_NO_WAIT : K_FOREVER);

	if (buf != NULL) {
		net_buf_add_mem(buf, ev, 2 + ev[1]);
		host_recv(hci_dev, buf);
	}
	ble_transport_free(data);
	return 0;
}

int ble_transport_to_hs_acl_impl(struct os_mbuf *om)
{
	struct net_buf *buf = bt_buf_get_rx(BT_BUF_ACL_IN, K_FOREVER);
	uint16_t len = OS_MBUF_PKTLEN(om);

	if (len > net_buf_tailroom(buf)) {
		LOG_ERR("ACL packet too long for the host: %u", len);
		net_buf_unref(buf);
	} else {
		os_mbuf_copydata(om, 0, len, net_buf_add(buf, len));
		host_recv(hci_dev, buf);
	}
	os_mbuf_free_chain(om);
	return 0;
}

int ble_transport_to_hs_iso_impl(struct os_mbuf *om)
{
	os_mbuf_free_chain(om);
	return 0;
}

static int v208_hci_send(const struct device *dev, struct net_buf *buf)
{
	struct os_mbuf *om;
	void *cmd;
	int rc;

	ARG_UNUSED(dev);

	switch (bt_buf_get_type(buf)) {
	case BT_BUF_CMD:
		cmd = ble_transport_alloc_cmd();
		if (cmd == NULL) {
			return -ENOBUFS;
		}
		memcpy(cmd, buf->data, buf->len);
		rc = ble_transport_to_ll_cmd(cmd);
		break;
	case BT_BUF_ACL_OUT:
		om = ble_transport_alloc_acl_from_hs();
		if (om == NULL) {
			return -ENOBUFS;
		}
		if (os_mbuf_append(om, buf->data, buf->len) != 0) {
			os_mbuf_free_chain(om);
			return -ENOBUFS;
		}
		rc = ble_transport_to_ll_acl(om);
		break;
	default:
		return -EINVAL;
	}

	if (rc != 0) {
		return -EIO;
	}
	net_buf_unref(buf);
	return 0;
}

static void bb_isr(const void *unused)
{
	v208_radio_bb_isr();
}

static void lle_isr(const void *unused)
{
	v208_radio_lle_isr();
}

static int v208_hci_open(const struct device *dev, bt_hci_recv_t recv)
{
	static bool started;

	host_recv = recv;
	hci_dev = dev;
	/* The link layer can not be torn down; HCI Reset puts it back to its initial state. */
	if (started) {
		return 0;
	}
	started = true;

	IRQ_CONNECT(BB_IRQn, 0, bb_isr, NULL, 0);
	IRQ_CONNECT(LLE_IRQn, 0, lle_isr, NULL, 0);

	/*
	 * Wait out the time to a transmission inside the interrupt. Zephyr and the
	 * link layer keep interrupts off for tens of microseconds at times, and a
	 * timer interrupt that late misses the 150 +/- 2 us reply slot.
	 */
	v208_tx_timer_lead_cyc = 130 * V208_CYCLES_PER_US;
	/* Measured: with the driver's 8 us, replies were on air 2 us early. */
	v208_rx_end_delay_1m_cyc = 6 * V208_CYCLES_PER_US;

	if (os_cputime_init(MYNEWT_VAL(OS_CPUTIME_FREQ)) != 0) {
		return -EIO;
	}
	os_msys_init();
	ble_transport_init();
	ble_ll_init();
	k_thread_create(&ll_thread, ll_stack, K_KERNEL_STACK_SIZEOF(ll_stack), ll_entry, NULL, NULL,
			NULL, K_PRIO_COOP(CONFIG_BT_DRIVER_RX_HIGH_PRIO), 0, K_NO_WAIT);
	k_thread_name_set(&ll_thread, "nimble_ll");
	return 0;
}

static const struct bt_hci_driver_api v208_hci_api = {
	.open = v208_hci_open,
	.send = v208_hci_send,
};

DEVICE_DT_INST_DEFINE(0, NULL, NULL, NULL, NULL, POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEVICE,
		      &v208_hci_api);
