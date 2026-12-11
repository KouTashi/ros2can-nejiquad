/*
 * NejiQuad Arduino Uno ファーム(暫定版)の設定値。
 *
 * スロットの意味は XIAO STM32C5 版(firmware/xiao-stm32c5_nejiquad/src/config.h)と同じにしてあり、
 * PC 側は同じプロファイル nejiquad_stm32c5 と nejiquad_hardware がそのまま使える。
 * スロットを変えるときは STM32C5 版・ros2can/device_profiles.py の make_nejiquad_profile()・
 * nejiquad_ros2 の ros2can_slots.hpp もそろえること。
 */
#ifndef NEJIQUAD_UNO_CONFIG_H_
#define NEJIQUAD_UNO_CONFIG_H_

/* ros2can の DEVICE_ID。PC はこの値で serial_tx_50 / serial_rx_50 を割り当てる */
#define DEVICE_ID 50
/* ros2can は 115200 で開く(変えられない) */
#define SERIAL_BAUD 115200

/* ---- TX(PC → マイコン)スロット ---- */
#define TX_SLOT_SERVO_FIRST 0 /* 0..11: サーボパルス幅 [us]、0 = PWM 停止(脱力) */
#define SERVO_COUNT 12
#define TX_SLOT_MODE 12 /* 0 = 脱力(ラッチ解除)、1 = 有効 */

/* ---- RX(マイコン → PC)スロット ---- */
/* Uno には IMU も電圧監視も無い。姿勢は単位クォータニオン(w=10000)、他は 0 を返し、IMU 異常フラグを立てる */
#define RX_SLOT_QUAT_W 0
#define RX_SLOT_FLAGS 11

#define FLAG_ENABLED (1u << 0)   /* PWM 出力中(mode 1 かつラッチされていない) */
#define FLAG_TIMEOUT (1u << 1)   /* 起動直後か指令途絶で停止しラッチ中。mode 0 を受けるまで解除しない */
#define FLAG_IMU_ERROR (1u << 3) /* IMU が無い(Uno では常に立てる) */
#define FLAG_PCA_ERROR (1u << 4) /* PCA9685 との I2C 通信に失敗 */

/* ---- 安全(STM32C5 版と同じ) ---- */
/* 最後の正しいフレームからこの時間指令が来なければ全サーボの PWM を止め、ラッチする */
#define CMD_TIMEOUT_MS 500
#define SERVO_PULSE_MIN_US 500
#define SERVO_PULSE_MAX_US 2500

/* ---- PCA9685(Uno の A4 = SDA / A5 = SCL) ---- */
#define PCA9685_I2C_ADDR 0x40
#define PCA9685_PWM_HZ 50
/* 内蔵発振器の周波数 [Hz]。個体差が数%あるので、1500us がずれていればここで補正する */
#define PCA9685_OSC_HZ 25000000UL
/* PCA9685 の何 ch 目を TX スロット 0..11 に割り当てるか */
#define PCA9685_CHANNEL_MAP {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11}
#define PCA9685_REFRESH_MS 500
#define PCA9685_RETRY_MS 1000

/* ---- 帰還フレーム(指令が無くても送り続ける。ros2can はこれでデバイスを識別する) ---- */
#define FEEDBACK_PERIOD_MS 20 /* 50Hz */

#endif /* NEJIQUAD_UNO_CONFIG_H_ */
