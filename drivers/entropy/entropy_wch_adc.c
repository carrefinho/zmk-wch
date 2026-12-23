/*
 * Copyright (c) 2026 carrefinho
 * SPDX-License-Identifier: MIT
 *
 * Random numbers for the CH32V208 and CH585, which have no generator: the noise
 * in the low bits of the ADC on the internal temperature sensor.
 *
 * Measured with estimators modelled on SP 800-90B, one board each. Bits of
 * min-entropy per sample at the least, over resets and in long runs with the
 * radio idle, receiving or transmitting:
 *   CH32V208: 1.1 over 867 resets, 1.4 in long runs
 *   CH585:    1.0 over 1015 resets, 1.9 in long runs
 * This counts on 0.5.
 *
 * Uses the ADC on its own: nothing else may use it while a request runs.
 */

#include <errno.h>
#include <string.h>
#include <zephyr/drivers/entropy.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <hal_ch32fun.h>

#define SAMPLE_BITS       4
/* Per 16 bytes of output: 512 samples x 0.5 bit = 256 bits in for 128 out. */
#define SAMPLES_PER_BLOCK 512
/* Health tests of SP 800-90B 4.4 for 0.5 bit per sample and one false alarm in 2^20. */
#define REPEAT_CUTOFF     41
#define PROPORTION_WINDOW 512
#define PROPORTION_CUTOFF 410

#if defined(CONFIG_SOC_CH585)
#define DT_DRV_COMPAT wch_ch585_adc_entropy
#define AES_BASE      0x4000c300
#else
#define DT_DRV_COMPAT wch_ch32v208_adc_entropy
#define AES_BASE      0x40024300
#endif

#define ADC_TIMEOUT_CYCLES (sys_clock_hw_cycles_per_sec() / 10000)

#define AES_REG(off)   (*(volatile uint32_t *)(AES_BASE + (off)))
#define AES_CTRL       AES_REG(0x00)
#define AES_STATUS     AES_REG(0x04)
#define AES_DATA(i)    AES_REG(0x18 + 4 * (i))
#define AES_KEY(i)     AES_REG(0x28 + 4 * (i))
#define AES_DONE       BIT(1)

static K_MUTEX_DEFINE(lock);

static struct {
	uint8_t last;
	uint16_t repeats;
	uint8_t first;
	uint16_t matches;
	uint16_t seen;
} health;

#if defined(CONFIG_SOC_CH585)

#define TEMP_SENSOR_CHANNEL 15
/* Of all settings, this input mode and gain gave the most noise. */
#define ADC_SETUP (RB_ADC_POWER_ON | RB_ADC_DIFF_EN | RB_ADC_PGA_GAIN | 0x40)

static void adc_on(void)
{
	R8_TEM_SENSOR = RB_TEM_SEN_PWR_ON;
	R8_ADC_CHANNEL = TEMP_SENSOR_CHANNEL;
	R8_ADC_CFG = ADC_SETUP;
	R8_ADC_CONVERT = 0;
	k_busy_wait(100);
}

/* It would draw current in sleep. */
static void adc_off(void)
{
	R8_ADC_CFG = 0;
	R8_TEM_SENSOR = 0;
}

static inline void adc_start(void)
{
	R8_ADC_CONVERT = RB_ADC_START;
}

static inline bool adc_done(void)
{
	return (R8_ADC_CONVERT & RB_ADC_START) == 0;
}

static inline uint32_t adc_value(void)
{
	return R16_ADC_DATA;
}

#else

#define TEMP_SENSOR_CHANNEL 16
#define AES_AHB_CLOCKS      0x30040

static void adc_on(void)
{
	static bool ready;

	if (ready) {
		return;
	}
	RCC->AHBPCENR |= AES_AHB_CLOCKS;
	RCC->CFGR0 = (RCC->CFGR0 & ~RCC_ADCPRE) | RCC_ADCPRE_DIV8;
	RCC->APB2PCENR |= RCC_APB2Periph_ADC1;
	ADC1->RSQR3 = TEMP_SENSOR_CHANNEL;
	/* Shortest sampling time: the noise is wanted here. */
	ADC1->SAMPTR1 = 0;
	ADC1->CTLR2 = ADC_ADON | ADC_TSVREFE | ADC_EXTSEL | ADC_EXTTRIG;
	k_busy_wait(20);
	ADC1->CTLR2 |= ADC_RSTCAL;
	k_busy_wait(20);
	ADC1->CTLR2 |= ADC_CAL;
	k_busy_wait(100);
	ready = true;
}

static void adc_off(void)
{
}

static inline void adc_start(void)
{
	ADC1->CTLR2 |= ADC_SWSTART;
}

static inline bool adc_done(void)
{
	return (ADC1->STATR & ADC_EOC) != 0;
}

static inline uint32_t adc_value(void)
{
	return ADC1->RDATAR;
}

#endif

static int sample(uint8_t *out)
{
	uint32_t start;
	uint8_t s;

	/* In this order: a radio interrupt in between must not eat the time limit. */
	adc_start();
	start = k_cycle_get_32();
	while (!adc_done()) {
		/* Look again: a radio interrupt can take longer than the limit. */
		if (k_cycle_get_32() - start > ADC_TIMEOUT_CYCLES && !adc_done()) {
			return -EIO;
		}
	}
	s = adc_value() & BIT_MASK(SAMPLE_BITS);

	health.repeats = (health.repeats != 0 && s == health.last) ? health.repeats + 1 : 1;
	health.last = s;
	if (health.seen == 0) {
		health.first = s;
		health.matches = 0;
	}
	health.matches += s == health.first;
	health.seen = (health.seen + 1) % PROPORTION_WINDOW;

	*out = s;
	return health.repeats >= REPEAT_CUTOFF || health.matches >= PROPORTION_CUTOFF ? -EIO : 0;
}

/* The radio interrupts use the same block, so keep them out. About 1 us. */
static int aes_block(const uint32_t key[4], uint32_t block[4])
{
	unsigned int irq = irq_lock();
	int tries = 1000;

	for (int i = 0; i < 4; i++) {
		AES_KEY(i) = key[i];
		AES_DATA(i) = block[i];
	}
	AES_CTRL = 0x100;
	AES_CTRL = 0;
	AES_CTRL = 1;
	while (!(AES_STATUS & AES_DONE) && --tries > 0) {
	}
	for (int i = 0; i < 4; i++) {
		block[i] = AES_DATA(i);
	}
	AES_STATUS = 3;
	if (AES_STATUS & AES_DONE) {
		AES_STATUS = 0;
	}
	irq_unlock(irq);
	return tries > 0 ? 0 : -EIO;
}

/* Condense samples into one block with AES-CBC-MAC; the key need not be secret. */
static int noise_block(uint32_t mac[4])
{
	static const uint32_t key[4] = {0x34363248, 0x20383032, 0x20434441, 0x7a6f6e65};
	int per_word = 32 / SAMPLE_BITS;
	uint8_t s;

	memset(mac, 0, 16);
	for (int n = 0; n < SAMPLES_PER_BLOCK; n += 4 * per_word) {
		for (int w = 0; w < 4; w++) {
			uint32_t v = 0;

			for (int i = 0; i < per_word; i++) {
				int rc = sample(&s);

				if (rc != 0) {
					return rc;
				}
				v = v << SAMPLE_BITS | s;
			}
			mac[w] ^= v;
		}
		if (aes_block(key, mac) != 0) {
			return -EIO;
		}
	}
	return 0;
}

static int entropy_adc_get(const struct device *dev, uint8_t *buf, uint16_t len)
{
	uint32_t block[4];
	int rc = 0;

	ARG_UNUSED(dev);
	k_mutex_lock(&lock, K_FOREVER);
	adc_on();
	while (len > 0 && rc == 0) {
		uint16_t n = MIN(len, sizeof(block));

		rc = noise_block(block);
		if (rc == 0) {
			memcpy(buf, block, n);
			buf += n;
			len -= n;
		}
	}
	adc_off();
	memset(block, 0, sizeof(block));
	k_mutex_unlock(&lock);
	return rc;
}

static int entropy_adc_init(const struct device *dev)
{
	uint8_t s;

	ARG_UNUSED(dev);
	adc_on();

	/* The first readings settle; also a first look at the health tests. */
	for (int i = 0; i < 2 * PROPORTION_WINDOW; i++) {
		if (sample(&s) != 0) {
			return -EIO;
		}
	}
	adc_off();
	return 0;
}

static DEVICE_API(entropy, entropy_adc_api) = {
	.get_entropy = entropy_adc_get,
};

/* Not earlier: the delays and timeouts need the system timer. */
DEVICE_DT_INST_DEFINE(0, entropy_adc_init, NULL, NULL, NULL, POST_KERNEL,
		      CONFIG_ENTROPY_INIT_PRIORITY, &entropy_adc_api);
