/* PCA9685(16ch PWM)をサーボ用 50Hz で使う最小ドライバ */
#ifndef NEJIQUAD_PCA9685_H_
#define NEJIQUAD_PCA9685_H_

#include <stdint.h>

#include "config.h"

/* 初期化: 全 ch を停止してから 50Hz に設定する。失敗したら負の値 */
int pca9685_init(void);

/*
 * サーボ 12 本ぶんのパルス幅 [us] を書き込む。0 は PWM 停止(full off)。
 * 範囲外は SERVO_PULSE_MIN_US..SERVO_PULSE_MAX_US に丸める。
 */
int pca9685_write_servos(const uint16_t pulse_us[SERVO_COUNT]);

/* 全 16ch を停止する */
int pca9685_all_off(void);

#endif /* NEJIQUAD_PCA9685_H_ */
