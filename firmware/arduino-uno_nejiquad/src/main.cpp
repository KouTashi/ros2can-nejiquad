/*
 * NejiQuad 用 Arduino Uno ファーム(暫定版)。
 *
 * XIAO STM32C5 版の代わりに、Uno を ros2can のホスト(USB シリアル直結、CAN なし)として使う。
 * 受けたフレームのスロット 0-11 を PCA9685(I2C、ch0-11)のサーボパルス幅 [us] として出す。
 * Uno には IMU が無いので、帰還は状態フラグだけ(姿勢は単位クォータニオン、他は 0)。
 *
 * 安全の決まりは STM32C5 版と同じ:
 * - 全スロット 0 = 安全(mode 0 = 全サーボ脱力)。
 * - CMD_TIMEOUT_MS 指令が途絶えたら全サーボの PWM を止め、ラッチする。
 *   PC が一度 mode 0 を送るまで、mode 1 が来ても動かさない(通信復帰で勝手に動き出さないため)。
 * - 起動直後もラッチ状態から始める。Uno はシリアルポートを開くたびにリセットされる
 *   (DTR による自動リセット)ので、ros2can がポートを開き直すとここから始まる。
 *
 * シリアルには ros2can のバイナリフレーム以外を出さないこと(Serial.print のデバッグ出力も不可)。
 */
#include <Arduino.h>
#include <Wire.h>
#include <string.h>

#include "config.h"
#include "frame.h"

/* ---- PCA9685 ---- */

#define REG_MODE1 0x00
#define REG_MODE2 0x01
#define REG_LED0_ON_L 0x06
#define REG_ALL_LED_OFF_H 0xFD
#define REG_PRESCALE 0xFE
#define MODE1_AI 0x20
#define MODE1_SLEEP 0x10
#define MODE2_OUTDRV 0x04
#define LED_FULL 0x10

/* prescale = round(osc / (4096 * f)) - 1。25MHz・50Hz で 121 */
static const uint8_t PRESCALE =
	(uint8_t)(((PCA9685_OSC_HZ) + 2048UL * (PCA9685_PWM_HZ)) / (4096UL * (PCA9685_PWM_HZ)) - 1UL);
static const uint8_t channel_map[SERVO_COUNT] = PCA9685_CHANNEL_MAP;

static bool pca_write_reg(uint8_t reg, uint8_t val)
{
	Wire.beginTransmission(PCA9685_I2C_ADDR);
	Wire.write(reg);
	Wire.write(val);
	return Wire.endTransmission() == 0;
}

static bool pca_init()
{
	/* 設定を変える前にまず全 ch を止める */
	if (!pca_write_reg(REG_ALL_LED_OFF_H, LED_FULL) ||
	    !pca_write_reg(REG_MODE1, MODE1_SLEEP | MODE1_AI) || /* PRESCALE は SLEEP 中のみ */
	    !pca_write_reg(REG_PRESCALE, PRESCALE) ||
	    !pca_write_reg(REG_MODE2, MODE2_OUTDRV) ||
	    !pca_write_reg(REG_MODE1, MODE1_AI)) {
		return false;
	}
	delayMicroseconds(600); /* 発振器の安定待ち(500us) */
	return true;
}

static uint16_t us_to_ticks(uint16_t us)
{
	uint32_t ticks = (uint32_t)((uint64_t)us * PCA9685_OSC_HZ /
				    ((uint64_t)(PRESCALE + 1U) * 1000000ULL));

	return ticks > 4095 ? 4095 : (uint16_t)ticks;
}

/*
 * 16ch ぶんのレジスタを書く。AVR の Wire は 1 回の送信が 32 バイトまでなので、
 * 4ch(16 バイト)ずつ 4 回に分ける。割り当てていない ch と 0 の ch は full off。
 */
static bool pca_write_servos(const uint16_t pulse_us[SERVO_COUNT])
{
	uint16_t off[16];
	bool full_off[16];

	for (uint8_t ch = 0; ch < 16; ch++) {
		off[ch] = 0;
		full_off[ch] = true;
	}
	for (uint8_t i = 0; i < SERVO_COUNT; i++) {
		uint8_t ch = channel_map[i];
		uint16_t us = pulse_us[i];

		if (ch >= 16 || us == 0) {
			continue;
		}
		us = constrain(us, SERVO_PULSE_MIN_US, SERVO_PULSE_MAX_US);
		off[ch] = us_to_ticks(us);
		full_off[ch] = false;
	}
	for (uint8_t block = 0; block < 4; block++) {
		Wire.beginTransmission(PCA9685_I2C_ADDR);
		Wire.write(REG_LED0_ON_L + block * 16);
		for (uint8_t k = 0; k < 4; k++) {
			uint8_t ch = block * 4 + k;

			Wire.write((uint8_t)0);
			Wire.write((uint8_t)0);
			Wire.write((uint8_t)(off[ch] & 0xFF));
			Wire.write(full_off[ch] ? (uint8_t)LED_FULL : (uint8_t)(off[ch] >> 8));
		}
		if (Wire.endTransmission() != 0) {
			return false;
		}
	}
	return true;
}

/* ---- 状態 ---- */

static struct frame_parser parser;
static uint16_t cmd_pulse_us[SERVO_COUNT];
static int16_t cmd_mode;
static uint32_t last_rx_ms;
static bool latched = true; /* 起動直後はラッチ(先頭コメント参照) */

static uint16_t last_written[SERVO_COUNT];
static bool pca_ok;
static uint32_t pca_last_write;
static uint32_t pca_last_try;
static uint32_t last_feedback;

static void apply_frame(const int16_t slots[FRAME_SLOT_COUNT])
{
	for (uint8_t i = 0; i < SERVO_COUNT; i++) {
		int16_t v = slots[TX_SLOT_SERVO_FIRST + i];

		cmd_pulse_us[i] = (v > 0) ? (uint16_t)v : 0; /* 負は不正。0(停止)扱い */
	}
	cmd_mode = slots[TX_SLOT_MODE];
	last_rx_ms = millis();
	if (cmd_mode == 0) {
		latched = false;
	}
}

static void send_feedback(bool enabled)
{
	int16_t slots[FRAME_SLOT_COUNT];
	uint8_t frame[FRAME_SIZE];
	uint16_t flags = FLAG_IMU_ERROR;

	memset(slots, 0, sizeof(slots));
	slots[RX_SLOT_QUAT_W] = 10000; /* IMU が無いので単位クォータニオン */
	if (enabled && pca_ok) {
		flags |= FLAG_ENABLED;
	}
	if (latched) {
		flags |= FLAG_TIMEOUT;
	}
	if (!pca_ok) {
		flags |= FLAG_PCA_ERROR;
	}
	slots[RX_SLOT_FLAGS] = (int16_t)flags;
	frame_encode(DEVICE_ID, slots, frame);
	Serial.write(frame, FRAME_SIZE);
}

void setup()
{
	Serial.begin(SERIAL_BAUD);
	Wire.begin();
	Wire.setClock(400000);
	/* I2C が固まっても止まり続けないように(AVR Wire のタイムアウト機能、単位 us) */
	Wire.setWireTimeout(3000, true);
	frame_parser_init(&parser);
	pca_ok = pca_init();
	pca_last_try = millis();
}

void loop()
{
	/* ---- 受信(Uno の受信バッファは 64 バイトしかないので毎周読む) ---- */
	while (Serial.available() > 0) {
		uint8_t id;
		int16_t slots[FRAME_SLOT_COUNT];

		if (frame_parser_feed(&parser, (uint8_t)Serial.read(), &id, slots) && id == DEVICE_ID) {
			apply_frame(slots);
		}
	}

	uint32_t now = millis();

	/* ---- 途絶判定: 止めてラッチ ---- */
	if (!latched && now - last_rx_ms > CMD_TIMEOUT_MS) {
		latched = true;
	}

	bool enabled = (cmd_mode == 1) && !latched;
	uint16_t out_us[SERVO_COUNT];

	if (enabled) {
		memcpy(out_us, cmd_pulse_us, sizeof(out_us));
	} else {
		memset(out_us, 0, sizeof(out_us));
	}

	/* ---- PCA9685 へ書く(変化時と定期) ---- */
	if (!pca_ok && now - pca_last_try >= PCA9685_RETRY_MS) {
		pca_ok = pca_init();
		pca_last_try = now;
		pca_last_write = now - PCA9685_REFRESH_MS; /* 初期化できたらすぐ書く */
	}
	if (pca_ok && (memcmp(out_us, last_written, sizeof(out_us)) != 0 ||
		       now - pca_last_write >= PCA9685_REFRESH_MS)) {
		if (pca_write_servos(out_us)) {
			memcpy(last_written, out_us, sizeof(out_us));
			pca_last_write = now;
		} else {
			pca_ok = false;
			pca_last_try = now;
		}
	}

	/* ---- 帰還(指令が無くても送り続ける) ---- */
	if (now - last_feedback >= FEEDBACK_PERIOD_MS) {
		last_feedback = now;
		send_feedback(enabled);
	}
}
