/*
 * PCA9685 ドライバ。Zephyr にも pwm-pca9685 ドライバはあるが、12ch を 1 回の
 * I2C 転送(オートインクリメント)でまとめて書きたいことと、"full off" ビットで
 * 確実に PWM を止めたいことから、レジスタを直接書いている。
 */
#include "pca9685.h"

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>

#define REG_MODE1 0x00
#define REG_MODE2 0x01
#define REG_LED0_ON_L 0x06
#define REG_ALL_LED_OFF_H 0xFD
#define REG_PRESCALE 0xFE

#define MODE1_AI BIT(5)    /* レジスタ番地のオートインクリメント */
#define MODE1_SLEEP BIT(4)
#define MODE2_OUTDRV BIT(2) /* トーテムポール出力 */
#define LED_FULL BIT(4)     /* LEDn_ON_H / LEDn_OFF_H の full on / full off */

/* prescale = round(osc / (4096 * f)) - 1。25MHz・50Hz で 121(実際は約 50.03Hz) */
#define PRESCALE \
	((uint8_t)(((PCA9685_OSC_HZ) + 2048UL * (PCA9685_PWM_HZ)) / \
		   (4096UL * (PCA9685_PWM_HZ)) - 1UL))

static const struct device *const i2c_dev = DEVICE_DT_GET(DT_NODELABEL(i2c1));
static const uint8_t channel_map[SERVO_COUNT] = PCA9685_CHANNEL_MAP;

static int write_reg(uint8_t reg, uint8_t val)
{
	return i2c_reg_write_byte(i2c_dev, PCA9685_I2C_ADDR, reg, val);
}

int pca9685_all_off(void)
{
	return write_reg(REG_ALL_LED_OFF_H, LED_FULL);
}

int pca9685_init(void)
{
	int ret;

	if (!device_is_ready(i2c_dev)) {
		return -ENODEV;
	}
	/* 設定を変える前にまず全 ch を止める(前回の出力が残っている可能性があるため) */
	ret = pca9685_all_off();
	if (ret < 0) {
		return ret;
	}
	/* PRESCALE は SLEEP 中にしか書けない */
	ret = write_reg(REG_MODE1, MODE1_SLEEP | MODE1_AI);
	if (ret < 0) {
		return ret;
	}
	ret = write_reg(REG_PRESCALE, PRESCALE);
	if (ret < 0) {
		return ret;
	}
	ret = write_reg(REG_MODE2, MODE2_OUTDRV);
	if (ret < 0) {
		return ret;
	}
	ret = write_reg(REG_MODE1, MODE1_AI);
	if (ret < 0) {
		return ret;
	}
	/* 発振器の安定待ち(データシート: 500us) */
	k_usleep(600);
	return 0;
}

/* パルス幅 [us] → 1 周期 4096 カウント中の OFF 位置 */
static uint16_t us_to_ticks(uint16_t us)
{
	uint64_t ticks = (uint64_t)us * PCA9685_OSC_HZ /
			 ((uint64_t)(PRESCALE + 1U) * 1000000ULL);

	return (uint16_t)MIN(ticks, 4095U);
}

int pca9685_write_servos(const uint16_t pulse_us[SERVO_COUNT])
{
	/* LED0..LED15 の ON_L, ON_H, OFF_L, OFF_H を 1 回で書く */
	uint8_t buf[1 + 16 * 4];

	buf[0] = REG_LED0_ON_L;
	/* 割り当てていない ch は full off */
	for (int ch = 0; ch < 16; ch++) {
		uint8_t *r = &buf[1 + ch * 4];

		r[0] = 0;
		r[1] = 0;
		r[2] = 0;
		r[3] = LED_FULL;
	}
	for (int i = 0; i < SERVO_COUNT; i++) {
		if (channel_map[i] >= 16) {
			continue; /* 設定ミス。範囲外の ch には書かない */
		}

		uint8_t *r = &buf[1 + channel_map[i] * 4];
		uint16_t us = pulse_us[i];

		if (us == 0) {
			continue; /* 0 = 停止(full off のまま) */
		}
		us = CLAMP(us, SERVO_PULSE_MIN_US, SERVO_PULSE_MAX_US);

		uint16_t off = us_to_ticks(us);

		r[2] = (uint8_t)(off & 0xFF);
		r[3] = (uint8_t)(off >> 8);
	}
	return i2c_write(i2c_dev, buf, sizeof(buf), PCA9685_I2C_ADDR);
}
