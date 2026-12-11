/* オンボード IMU(LSM6DS3TR-C)の読み出しと姿勢推定(Mahony フィルタ) */
#ifndef NEJIQUAD_IMU_H_
#define NEJIQUAD_IMU_H_

#include <stdbool.h>

struct imu_state {
	float q[4];     /* 姿勢 w, x, y, z(IMU チップの座標系、重力で傾きのみ補正) */
	float gyro[3];  /* [rad/s] */
	float accel[3]; /* [m/s^2] */
	bool ok;        /* 直近の読み出しが成功したか */
};

/* IMU を設定し、読み出しスレッドを起動する */
void imu_start(void);

/* 最新値のスナップショットを取る(スレッド間で整合した値を返す) */
void imu_get(struct imu_state *out);

#endif /* NEJIQUAD_IMU_H_ */
