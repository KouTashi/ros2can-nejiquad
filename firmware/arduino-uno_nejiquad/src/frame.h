/* xiao-stm32c5_nejiquad/src/frame.h のコピー。変えるときは両方そろえる(test/test_nejiquad_firmware_frame.py で両方を検査) */
/*
 * ros2can のシリアルフレーム(PC 側 ros2can/frame_codec.py と同じ形式)。
 *
 *   [0xAA][DEVICE_ID][LENGTH=48][int16 x 24, ビッグエンディアン][XOR チェックサム]
 *   チェックサムは DEVICE_ID から DATA 末尾までの XOR。全 52 バイト固定。
 */
#ifndef NEJIQUAD_FRAME_H_
#define NEJIQUAD_FRAME_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define FRAME_START_BYTE 0xAA
#define FRAME_SLOT_COUNT 24
#define FRAME_PAYLOAD_LEN (FRAME_SLOT_COUNT * 2)
#define FRAME_SIZE (3 + FRAME_PAYLOAD_LEN + 1)

#ifdef __cplusplus
extern "C" {
#endif

struct frame_parser {
	uint8_t buf[FRAME_SIZE];
	size_t len;
	uint32_t checksum_errors;
};

void frame_parser_init(struct frame_parser *p);

/*
 * 1 バイト入れる。正しいフレームが揃ったら true を返し、id と slots に結果を入れる。
 * 同期が崩れたら先頭を 1 バイトずつ捨てて 0xAA を探し直す(PC 側パーサと同じ挙動)。
 */
bool frame_parser_feed(struct frame_parser *p, uint8_t byte, uint8_t *id,
		       int16_t slots[FRAME_SLOT_COUNT]);

void frame_encode(uint8_t id, const int16_t slots[FRAME_SLOT_COUNT],
		  uint8_t out[FRAME_SIZE]);

#ifdef __cplusplus
}
#endif

#endif /* NEJIQUAD_FRAME_H_ */
