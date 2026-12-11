/*
 * NejiQuad XIAO STM32C5 ファームの設定値。
 *
 * スロットの意味は PC 側 ros2can/device_profiles.py の make_nejiquad_profile() と
 * nejiquad_ros2 の nejiquad_hardware/ros2can_slots.hpp と二重定義になっている。
 * 片方を変えたら必ず両方を合わせること(コンパイルは通るのに実機でスロットがずれる)。
 */
#ifndef NEJIQUAD_CONFIG_H_
#define NEJIQUAD_CONFIG_H_

#include <zephyr/sys/util.h>

/* ros2can の DEVICE_ID。PC はこの値で serial_tx_50 / serial_rx_50 を割り当てる */
#define DEVICE_ID 50

/* ---- TX(PC → マイコン)スロット ---- */
#define TX_SLOT_SERVO_FIRST 0 /* 0..11: サーボパルス幅 [us]、0 = PWM 停止(脱力) */
#define SERVO_COUNT 12
#define TX_SLOT_MODE 12 /* 0 = 脱力(ラッチ解除)、1 = 有効 */

/* ---- RX(マイコン → PC)スロット ---- */
#define RX_SLOT_QUAT_W 0  /* 姿勢クォータニオン w,x,y,z x10000(IMU チップの座標系) */
#define RX_SLOT_GYRO_X 4  /* 角速度 x,y,z [mrad/s] */
#define RX_SLOT_ACCEL_X 7 /* 加速度 x,y,z [cm/s^2] */
#define RX_SLOT_VSERVO 10 /* サーボ電源電圧 [mV](電圧監視が無効なら 0) */
#define RX_SLOT_FLAGS 11

#define FLAG_ENABLED BIT(0)      /* PWM 出力中(mode 1 かつラッチされていない) */
#define FLAG_TIMEOUT BIT(1)      /* 指令途絶で停止しラッチ中。mode 0 を受けるまで解除しない */
#define FLAG_UNDERVOLTAGE BIT(2) /* サーボ電源が VSERVO_LOW_MV 未満 */
#define FLAG_IMU_ERROR BIT(3)    /* IMU が読めない */
#define FLAG_PCA_ERROR BIT(4)    /* PCA9685 との I2C 通信に失敗 */

/* ---- 安全 ---- */
/*
 * 最後の正しいフレームからこの時間指令が来なければ全サーボの PWM を止め、ラッチする。
 * Pi 側の ros2_control プラグインは 50Hz、ros2can の --nogui(direct_tx)は 20Hz で送るので、
 * 数フレーム落ちても止まらない長さにしてある。
 * PWM を止めるとサーボは脱力して機体は座り込む。動き続けるより安全側と判断した。
 */
#define CMD_TIMEOUT_MS 500

/* サーボへ出してよいパルス幅の範囲 [us]。DS3218(270°版)の仕様範囲。範囲外は丸める */
#define SERVO_PULSE_MIN_US 500
#define SERVO_PULSE_MAX_US 2500

/* ---- PCA9685 ---- */
#define PCA9685_I2C_ADDR 0x40
#define PCA9685_PWM_HZ 50
/*
 * PCA9685 内蔵発振器の周波数 [Hz]。公称 25MHz だが個体差が数%あり、そのままだと
 * パルス幅もずれる。オシロ等で 1500us が出ているか測り、ずれていればここで補正する。
 */
#define PCA9685_OSC_HZ 25000000UL
/* ボード上の PCA9685 の何 ch 目を TX スロット 0..11 に割り当てるか(基板の配線に合わせる) */
#define PCA9685_CHANNEL_MAP {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11}
/* 出力が変わらなくても書き直す周期 [ms](PCA9685 だけ電源が瞬断した場合の復帰用) */
#define PCA9685_REFRESH_MS 500
/* 通信失敗後に初期化をやり直す周期 [ms] */
#define PCA9685_RETRY_MS 1000

/* ---- IMU ---- */
#define IMU_RATE_HZ 208           /* LSM6DS3TR-C の ODR(実際の読み出し周期もこれ) */
#define MAHONY_KP 1.0f            /* 加速度による傾き補正の強さ */
#define MAHONY_KI 0.0f

/* ---- 帰還フレーム ---- */
/* ros2can は指令が無くても帰還が来ることでデバイスを識別するので、常に送り続ける */
#define FEEDBACK_PERIOD_MS 20 /* 50Hz */

/* ---- サーボ電源の電圧監視(A0 = PA0) ---- */
/*
 * 基板の分圧回路が決まるまでは無効(0)。無効のときは RX スロット 10 は 0 を返し、
 * 低電圧フラグも立てない(未接続ピンの値で誤検出しないため)。
 * 有効にするときは分圧比を基板に合わせる: 電源電圧 = ピン電圧 x NUM / DEN
 */
#define VSERVO_MONITOR_ENABLE 0
#define VSERVO_DIVIDER_NUM 3
#define VSERVO_DIVIDER_DEN 1
#define VSERVO_LOW_MV 5500

#endif /* NEJIQUAD_CONFIG_H_ */
