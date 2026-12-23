/*
 * Copyright (c) 2026 carrefinho
 * SPDX-License-Identifier: MIT
 *
 * Runs NimBLE's link layer behind Zephyr's Bluetooth host.
 */
#if defined(CONFIG_SOC_CH585)
#define DT_DRV_COMPAT wch_ch585_bt_hci
#else
#define DT_DRV_COMPAT wch_ch32v208_bt_hci
#endif

#include <string.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/drivers/bluetooth.h>
#include <zephyr/drivers/entropy.h>
#include <zephyr/init.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <hal_ch32fun.h>

#include "os/os.h"
#include "os/os_cputime.h"
#include "nimble/transport.h"
#include "controller/ble_ll.h"
#include "chip.h"

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(hci_nimble, CONFIG_BT_HCI_DRIVER_LOG_LEVEL);


/* Declared in no NimBLE header. */
void ble_ll_init(void);
void ble_ll_task(void *arg);
void os_msys_init(void);

static bt_hci_recv_t host_recv;
static const struct device *hci_dev;

static K_KERNEL_STACK_DEFINE(ll_stack, CONFIG_BT_WCH_NIMBLE_LL_STACK_SIZE);
static struct k_thread ll_thread;

#if defined(CONFIG_SOC_CH585)

void ch585_port_radio_clock_enable(void)
{
	/* On after reset */
}

/* In the chip's information flash, which the CPU can read like any other. */
#define UNIQUE_ID ((const volatile uint32_t *)0x7f018)

#else

/* BLE baseband and link engine, plus the block that gates the AES registers. */
#define RADIO_AHB_CLOCKS 0x30040
#define UNIQUE_ID        ((const volatile uint32_t *)0x1FFFF7E8)

void v208_port_radio_clock_enable(void)
{
	RCC->AHBPCENR |= RADIO_AHB_CLOCKS;
}

#endif

void CHIP(port_radio_irq_enable)(void)
{
	irq_enable(BB_IRQn);
	irq_enable(LLE_IRQn);
}

void CHIP(port_radio_irq_disable)(void)
{
	irq_disable(BB_IRQn);
	irq_disable(LLE_IRQn);
}

static uint32_t chip_id[2];

void CHIP(port_unique_id)(uint8_t id[6])
{
	memcpy(id, chip_id, 6);
}

/*
 * The link layer asks for random bytes with interrupts off, which is no time to
 * wait for the entropy source. Run AES-128 in counter mode from a seed taken
 * when the driver opens, and change the key after every request so that old
 * output can not be worked out from the state.
 */
static struct {
	uint32_t key[4];
	uint32_t ctr[4];
} drbg;

static void drbg_next(uint32_t out[4])
{
	drbg.ctr[0]++;
	if (drbg.ctr[0] == 0) {
		drbg.ctr[1]++;
	}
	CHIP(aes_start)(drbg.key, drbg.ctr);
	if (CHIP(aes_finish)(out) != 0) {
		k_panic();
	}
}

void CHIP(port_random)(void *buf, size_t len)
{
	unsigned int irq = irq_lock();
	uint32_t block[4];
	uint8_t *p = buf;

	while (len > 0) {
		size_t n = MIN(len, sizeof(block));

		drbg_next(block);
		memcpy(p, block, n);
		p += n;
		len -= n;
	}
	drbg_next(block);
	memcpy(drbg.key, block, sizeof(block));
	irq_unlock(irq);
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

static int nimble_hci_send(const struct device *dev, struct net_buf *buf)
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
	CHIP(radio_bb_isr)();
}

static void lle_isr(const void *unused)
{
	CHIP(radio_lle_isr)();
}

static int nimble_hci_open(const struct device *dev, bt_hci_recv_t recv)
{
	const struct device *entropy = DEVICE_DT_GET(DT_CHOSEN(zephyr_entropy));
	static bool started;

	host_recv = recv;
	hci_dev = dev;
	/* The link layer can not be torn down; HCI Reset puts it back to its initial state. */
	if (started) {
		return 0;
	}

	CHIP(port_radio_clock_enable)();
	if (!device_is_ready(entropy) ||
	    entropy_get_entropy(entropy, (uint8_t *)&drbg, sizeof(drbg)) != 0) {
		LOG_ERR("No random numbers: Bluetooth stays off");
		return -EIO;
	}
	started = true;

	IRQ_CONNECT(BB_IRQn, 0, bb_isr, NULL, 0);
	IRQ_CONNECT(LLE_IRQn, 0, lle_isr, NULL, 0);

#if !defined(CONFIG_SOC_CH585)
	/*
	 * Wait out the time to a transmission inside the interrupt. Zephyr and the
	 * link layer keep interrupts off for tens of microseconds at times, and a
	 * timer interrupt that late misses the 150 +/- 2 us reply slot.
	 */
	v208_tx_timer_lead_cyc = 130 * V208_CYCLES_PER_US;
	/* Measured: with the driver's 8 us, replies were on air 2 us early. */
	v208_rx_end_delay_1m_cyc = 6 * V208_CYCLES_PER_US;
#endif
	if (os_cputime_init(MYNEWT_VAL(OS_CPUTIME_FREQ)) != 0) {
		return -EIO;
	}
	os_msys_init();
	ble_transport_init();
	ble_ll_init();
	/*
	 * The driver offers the chip id as public address, but it is not one
	 * assigned by the IEEE. The setup hook makes a static address from it.
	 */
	memset(g_dev_addr, 0, BLE_DEV_ADDR_LEN);
	k_thread_create(&ll_thread, ll_stack, K_KERNEL_STACK_SIZEOF(ll_stack), ll_entry, NULL, NULL,
			NULL, K_PRIO_COOP(CONFIG_BT_DRIVER_RX_HIGH_PRIO), 0, K_NO_WAIT);
	k_thread_name_set(&ll_thread, "nimble_ll");
	return 0;
}

/* Early, because the id reads as blank once the flash driver has sped up reads. */
static int read_chip_id(void)
{
	chip_id[0] = UNIQUE_ID[0];
	chip_id[1] = UNIQUE_ID[1];
	return 0;
}
SYS_INIT(read_chip_id, PRE_KERNEL_1, 0);

/*
 * Give the host an address that stays the same over resets. With privacy on the
 * host makes and stores one itself, along with the key that goes with it.
 */
static int nimble_hci_setup(const struct device *dev, const struct bt_hci_setup_params *params)
{
	size_t count = 0;
	bt_addr_le_t addr;
	int id;

	ARG_UNUSED(dev);
	ARG_UNUSED(params);
	bt_id_get(NULL, &count);
	if (IS_ENABLED(CONFIG_BT_PRIVACY) || count > 0) {
		return 0;
	}
	addr.type = BT_ADDR_LE_RANDOM;
	memcpy(addr.a.val, chip_id, sizeof(addr.a.val));
	BT_ADDR_SET_STATIC(&addr.a);
	id = bt_id_create(&addr, NULL);
	return id < 0 ? id : 0;
}

static const struct bt_hci_driver_api nimble_hci_api = {
	.open = nimble_hci_open,
	.setup = nimble_hci_setup,
	.send = nimble_hci_send,
};

DEVICE_DT_INST_DEFINE(0, NULL, NULL, NULL, NULL, POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEVICE,
		      &nimble_hci_api);
