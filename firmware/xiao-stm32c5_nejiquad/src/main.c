/*
 * NejiQuad 用 XIAO STM32C5 ファーム。
 *
 * PC(Raspberry Pi 5 の ros2can)と USB CDC で ros2can フレームをやり取りし、
 * 基板上の PCA9685 で DS3218 サーボ 12 本を動かす。オンボード IMU の姿勢・角速度・加速度、
 * サーボ電源電圧、状態フラグを帰還として送る。スロットの割り当ては config.h。
 *
 * 安全の決まり(ros2can の MODE_DAMIAO / MODE_ROBSTRIDE と同じ):
 * - 全スロット 0 = 安全(mode 0 = 全サーボ脱力)。
 * - CMD_TIMEOUT_MS 指令が途絶えたら全サーボの PWM を止め、ラッチする。
 *   通信が戻っても mode 1 のままでは動かさず、PC が一度 mode 0 を送るまで解除しない
 *   (途絶を「PC が 0 を送った」とは扱わない。扱うと通信復帰で勝手に動き出す)。
 * - 起動直後もラッチ状態から始める(マイコンだけ再起動したとき、PC が mode 1 を
 *   送り続けていても、その場でサーボが動き出さないようにするため)。
 *
 * USB CDC には ros2can のバイナリフレーム以外を出さない。コンソールは usart1(app.overlay)。
 */
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/ring_buffer.h>

#include "config.h"
#include "frame.h"
#include "imu.h"
#include "pca9685.h"
#include "vmon.h"

#define LOOP_PERIOD_MS 5
#define RX_RING_SIZE 512
#define TX_RING_SIZE 512

static const struct device *const cdc_dev = DEVICE_DT_GET_ONE(zephyr_cdc_acm_uart);

RING_BUF_DECLARE(rx_ring, RX_RING_SIZE);
RING_BUF_DECLARE(tx_ring, TX_RING_SIZE);

/* ---- USB CDC(割り込みで ring buffer と受け渡し) ---- */

static void cdc_isr(const struct device *dev, void *user_data)
{
	uint8_t buf[64];
	int len;

	ARG_UNUSED(user_data);

	while (uart_irq_update(dev) && uart_irq_is_pending(dev)) {
		if (uart_irq_rx_ready(dev)) {
			len = uart_fifo_read(dev, buf, sizeof(buf));
			if (len > 0) {
				/* 溢れた分は捨てる(パーサが次の 0xAA で同期し直す) */
				(void)ring_buf_put(&rx_ring, buf, (uint32_t)len);
			}
		}
		if (uart_irq_tx_ready(dev)) {
			uint8_t *data;
			uint32_t avail = ring_buf_get_claim(&tx_ring, &data, 64);

			if (avail == 0) {
				uart_irq_tx_disable(dev);
			} else {
				/* FIFO に入った分だけ取り出す(残りは次の割り込みで送る) */
				int sent = uart_fifo_fill(dev, data, (int)avail);

				(void)ring_buf_get_finish(&tx_ring, sent > 0 ? (uint32_t)sent : 0U);
			}
		}
	}
}

static void cdc_send_frame(const uint8_t frame[FRAME_SIZE])
{
	unsigned int key = irq_lock();

	/* 途中までしか入らないとフレームが壊れるので、丸ごと入るときだけ積む
	 * (PC がポートを開いていない間は溜まって溢れるが、それで問題ない) */
	if (ring_buf_space_get(&tx_ring) >= FRAME_SIZE) {
		(void)ring_buf_put(&tx_ring, frame, FRAME_SIZE);
	}
	irq_unlock(key);
	uart_irq_tx_enable(cdc_dev);
}

/* ---- 指令の状態 ---- */

struct command_state {
	uint16_t pulse_us[SERVO_COUNT]; /* 最後に受けたパルス幅 */
	int16_t mode;                   /* 最後に受けた mode */
	int64_t last_rx_ms;             /* 最後に正しいフレームを受けた時刻 */
	bool latched;                   /* 途絶で停止中(mode 0 を受けるまで解除しない) */
};

static void apply_frame(struct command_state *cmd, const int16_t slots[FRAME_SLOT_COUNT])
{
	for (int i = 0; i < SERVO_COUNT; i++) {
		int16_t v = slots[TX_SLOT_SERVO_FIRST + i];

		/* 負の値は不正。0(停止)と同じに扱う */
		cmd->pulse_us[i] = (v > 0) ? (uint16_t)v : 0;
	}
	cmd->mode = slots[TX_SLOT_MODE];
	cmd->last_rx_ms = k_uptime_get();
	if (cmd->mode == 0) {
		cmd->latched = false;
	}
}

static int16_t clamp16(float v)
{
	if (v > 32767.0f) {
		return 32767;
	}
	if (v < -32768.0f) {
		return -32768;
	}
	return (int16_t)(v >= 0.0f ? v + 0.5f : v - 0.5f);
}

static void build_feedback(int16_t slots[FRAME_SLOT_COUNT], uint16_t flags, int32_t vservo_mv)
{
	struct imu_state imu;

	imu_get(&imu);
	memset(slots, 0, sizeof(int16_t) * FRAME_SLOT_COUNT);
	for (int i = 0; i < 4; i++) {
		slots[RX_SLOT_QUAT_W + i] = clamp16(imu.q[i] * 10000.0f);
	}
	for (int i = 0; i < 3; i++) {
		slots[RX_SLOT_GYRO_X + i] = clamp16(imu.gyro[i] * 1000.0f);
		slots[RX_SLOT_ACCEL_X + i] = clamp16(imu.accel[i] * 100.0f);
	}
	slots[RX_SLOT_VSERVO] = clamp16((float)vservo_mv);
	slots[RX_SLOT_FLAGS] = (int16_t)flags;
}

int main(void)
{
	static struct frame_parser parser;
	static struct command_state cmd;
	uint16_t out_us[SERVO_COUNT] = {0};
	uint16_t last_written[SERVO_COUNT] = {0};
	bool pca_ok = false;
	int64_t pca_last_write = 0;
	int64_t pca_last_try = 0;
	int64_t last_feedback = 0;
	int32_t vservo_mv = 0;

	/* 起動直後はラッチ(上の説明を参照) */
	cmd.latched = true;
	frame_parser_init(&parser);

	pca_ok = (pca9685_init() == 0);
	pca_last_try = k_uptime_get();
	(void)vmon_init();
	imu_start();

	/* USB の起動は Seeed の UF2 ヘルパ(SYS_INIT)が済ませている */
	if (device_is_ready(cdc_dev)) {
		uart_irq_callback_set(cdc_dev, cdc_isr);
		uart_irq_rx_enable(cdc_dev);
	}

	while (true) {
		int64_t now = k_uptime_get();

		/* ---- 受信 ---- */
		uint8_t buf[64];
		uint32_t n;

		while ((n = ring_buf_get(&rx_ring, buf, sizeof(buf))) > 0) {
			for (uint32_t i = 0; i < n; i++) {
				uint8_t id;
				int16_t slots[FRAME_SLOT_COUNT];

				if (frame_parser_feed(&parser, buf[i], &id, slots) && id == DEVICE_ID) {
					apply_frame(&cmd, slots);
				}
			}
		}

		/* ---- 途絶判定: 止めてラッチ ---- */
		if (!cmd.latched && now - cmd.last_rx_ms > CMD_TIMEOUT_MS) {
			cmd.latched = true;
		}

		/* ---- 出力を決める ---- */
		bool enabled = (cmd.mode == 1) && !cmd.latched;

		if (enabled) {
			memcpy(out_us, cmd.pulse_us, sizeof(out_us));
		} else {
			memset(out_us, 0, sizeof(out_us));
		}

		/* ---- PCA9685 へ書く(変化時と定期) ---- */
		if (!pca_ok && now - pca_last_try >= PCA9685_RETRY_MS) {
			pca_ok = (pca9685_init() == 0);
			pca_last_try = now;
			pca_last_write = 0;
			memset(last_written, 0, sizeof(last_written));
		}
		if (pca_ok && (memcmp(out_us, last_written, sizeof(out_us)) != 0 ||
			       now - pca_last_write >= PCA9685_REFRESH_MS)) {
			if (pca9685_write_servos(out_us) == 0) {
				memcpy(last_written, out_us, sizeof(out_us));
				pca_last_write = now;
			} else {
				/* 次の周期で初期化からやり直す */
				pca_ok = false;
				pca_last_try = now;
			}
		}

		/* ---- 帰還(指令が無くても送り続ける) ---- */
		if (now - last_feedback >= FEEDBACK_PERIOD_MS) {
			struct imu_state imu;
			uint16_t flags = 0;
			int16_t slots[FRAME_SLOT_COUNT];
			uint8_t frame[FRAME_SIZE];

			last_feedback = now;
			vservo_mv = vmon_read_mv();
			imu_get(&imu);

			if (enabled && pca_ok) {
				flags |= FLAG_ENABLED;
			}
			if (cmd.latched) {
				flags |= FLAG_TIMEOUT;
			}
			if (VSERVO_MONITOR_ENABLE && vservo_mv < VSERVO_LOW_MV) {
				flags |= FLAG_UNDERVOLTAGE;
			}
			if (!imu.ok) {
				flags |= FLAG_IMU_ERROR;
			}
			if (!pca_ok) {
				flags |= FLAG_PCA_ERROR;
			}
			build_feedback(slots, flags, vservo_mv);
			frame_encode(DEVICE_ID, slots, frame);
			cdc_send_frame(frame);
		}

		k_msleep(LOOP_PERIOD_MS);
	}
	return 0;
}
