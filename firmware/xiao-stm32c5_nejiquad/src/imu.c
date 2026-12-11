/*
 * IMU 読み出しスレッド。IMU_RATE_HZ で加速度・角速度を読み、Mahony フィルタで姿勢を出す。
 *
 * ヨー(鉛直軸まわり)は地磁気が無いので補正できず、ゆっくりドリフトする。
 * ロール/ピッチは重力で補正される。座標系は IMU チップの軸のままで、
 * 機体への取り付け向きは Pi 側(URDF の imu_link の向き)で合わせる。
 */
#include "imu.h"

#include <math.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>

#include "config.h"

#define IMU_THREAD_STACK 2048
#define IMU_THREAD_PRIO 5
/* 連続でこの回数読み出しに失敗したら設定からやり直す */
#define IMU_REINIT_AFTER_FAILS 50

static const struct device *const imu = DEVICE_DT_GET(DT_ALIAS(imu0));

static struct k_spinlock lock;
static struct imu_state shared = {.q = {1.0f, 0.0f, 0.0f, 0.0f}};

static float q[4] = {1.0f, 0.0f, 0.0f, 0.0f};
static float integral_fb[3];
static bool q_initialized;

static int configure(void)
{
	struct sensor_value odr = {.val1 = IMU_RATE_HZ, .val2 = 0};
	struct sensor_value accel_fs;
	struct sensor_value gyro_fs;
	int ret;

	if (!device_is_ready(imu)) {
		return -ENODEV;
	}
	/* 歩行の衝撃で飽和しにくい範囲: 加速度 ±4g、角速度 ±1000dps */
	sensor_g_to_ms2(4, &accel_fs);
	sensor_degrees_to_rad(1000, &gyro_fs);

	ret = sensor_attr_set(imu, SENSOR_CHAN_ACCEL_XYZ, SENSOR_ATTR_FULL_SCALE, &accel_fs);
	if (ret < 0) {
		return ret;
	}
	ret = sensor_attr_set(imu, SENSOR_CHAN_GYRO_XYZ, SENSOR_ATTR_FULL_SCALE, &gyro_fs);
	if (ret < 0) {
		return ret;
	}
	ret = sensor_attr_set(imu, SENSOR_CHAN_ACCEL_XYZ, SENSOR_ATTR_SAMPLING_FREQUENCY, &odr);
	if (ret < 0) {
		return ret;
	}
	return sensor_attr_set(imu, SENSOR_CHAN_GYRO_XYZ, SENSOR_ATTR_SAMPLING_FREQUENCY, &odr);
}

static void normalize_q(void)
{
	float n = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);

	if (n > 0.0f) {
		for (int i = 0; i < 4; i++) {
			q[i] /= n;
		}
	}
}

/* 起動直後は重力方向からロール/ピッチを直接求めて、収束待ちをなくす */
static void init_from_accel(const float a[3])
{
	float roll = atan2f(a[1], a[2]);
	float pitch = atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2]));
	float cr = cosf(roll * 0.5f), sr = sinf(roll * 0.5f);
	float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);

	q[0] = cr * cp;
	q[1] = sr * cp;
	q[2] = cr * sp;
	q[3] = -sr * sp;
	normalize_q();
}

/* Mahony フィルタ(加速度のみ)。g: [rad/s]、a: 任意単位、dt: [s] */
static void mahony_update(float g[3], const float a[3], float dt)
{
	float an = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);

	if (an > 0.0f) {
		float ax = a[0] / an, ay = a[1] / an, az = a[2] / an;
		/* 現在の姿勢から見た重力方向 */
		float vx = 2.0f * (q[1] * q[3] - q[0] * q[2]);
		float vy = 2.0f * (q[0] * q[1] + q[2] * q[3]);
		float vz = q[0] * q[0] - q[1] * q[1] - q[2] * q[2] + q[3] * q[3];
		/* 測定と推定の外積 = 補正すべき回転 */
		float ex = ay * vz - az * vy;
		float ey = az * vx - ax * vz;
		float ez = ax * vy - ay * vx;

		if (MAHONY_KI > 0.0f) {
			integral_fb[0] += MAHONY_KI * ex * dt;
			integral_fb[1] += MAHONY_KI * ey * dt;
			integral_fb[2] += MAHONY_KI * ez * dt;
		}
		g[0] += MAHONY_KP * ex + integral_fb[0];
		g[1] += MAHONY_KP * ey + integral_fb[1];
		g[2] += MAHONY_KP * ez + integral_fb[2];
	}

	float hx = 0.5f * dt * g[0], hy = 0.5f * dt * g[1], hz = 0.5f * dt * g[2];
	float qw = q[0], qx = q[1], qy = q[2], qz = q[3];

	q[0] += -qx * hx - qy * hy - qz * hz;
	q[1] += qw * hx + qy * hz - qz * hy;
	q[2] += qw * hy - qx * hz + qz * hx;
	q[3] += qw * hz + qx * hy - qy * hx;
	normalize_q();
}

static int read_sample(float g[3], float a[3])
{
	struct sensor_value av[3];
	struct sensor_value gv[3];
	int ret = sensor_sample_fetch(imu);

	if (ret < 0) {
		return ret;
	}
	ret = sensor_channel_get(imu, SENSOR_CHAN_ACCEL_XYZ, av);
	if (ret < 0) {
		return ret;
	}
	ret = sensor_channel_get(imu, SENSOR_CHAN_GYRO_XYZ, gv);
	if (ret < 0) {
		return ret;
	}
	for (int i = 0; i < 3; i++) {
		a[i] = (float)sensor_value_to_double(&av[i]);
		g[i] = (float)sensor_value_to_double(&gv[i]);
	}
	return 0;
}

static void imu_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	bool configured = false;
	int fails = 0;
	int64_t last = k_uptime_get();
	const k_timeout_t period = K_USEC(1000000 / IMU_RATE_HZ);

	while (true) {
		k_sleep(period);

		if (!configured) {
			configured = (configure() == 0);
			if (!configured) {
				k_spinlock_key_t key = k_spin_lock(&lock);

				shared.ok = false;
				k_spin_unlock(&lock, key);
				k_sleep(K_MSEC(500));
				continue;
			}
			last = k_uptime_get();
		}

		float g[3], a[3];
		int64_t now = k_uptime_get();
		float dt = (float)(now - last) * 0.001f;

		if (read_sample(g, a) < 0) {
			if (++fails >= IMU_REINIT_AFTER_FAILS) {
				configured = false;
				fails = 0;
			}
			/* 1 回の失敗ではエラーにしない(I2C の一時的な失敗で PC 側を騒がせない) */
			if (fails > 5 || !configured) {
				k_spinlock_key_t key = k_spin_lock(&lock);

				shared.ok = false;
				k_spin_unlock(&lock, key);
			}
			continue;
		}
		fails = 0;
		last = now;

		float g_raw[3] = {g[0], g[1], g[2]};

		if (!q_initialized) {
			init_from_accel(a);
			q_initialized = true;
		} else if (dt > 0.0f && dt < 0.1f) {
			mahony_update(g, a, dt);
		}

		k_spinlock_key_t key = k_spin_lock(&lock);

		memcpy(shared.q, q, sizeof(q));
		memcpy(shared.gyro, g_raw, sizeof(g_raw));
		memcpy(shared.accel, a, sizeof(shared.accel));
		shared.ok = true;
		k_spin_unlock(&lock, key);
	}
}

K_THREAD_STACK_DEFINE(imu_stack, IMU_THREAD_STACK);
static struct k_thread imu_thread_data;

void imu_start(void)
{
	k_thread_create(&imu_thread_data, imu_stack, K_THREAD_STACK_SIZEOF(imu_stack),
			imu_thread, NULL, NULL, NULL, IMU_THREAD_PRIO, 0, K_NO_WAIT);
}

void imu_get(struct imu_state *out)
{
	k_spinlock_key_t key = k_spin_lock(&lock);

	*out = shared;
	k_spin_unlock(&lock, key);
}
