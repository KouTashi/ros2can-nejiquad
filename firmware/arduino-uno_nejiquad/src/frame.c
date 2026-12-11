/* xiao-stm32c5_nejiquad/src/frame.c のコピー。変えるときは両方そろえる(test/test_nejiquad_firmware_frame.py で両方を検査) */
/* ros2can シリアルフレームのエンコード/デコード。形式は frame.h を参照 */
#include "frame.h"

#include <string.h>

void frame_parser_init(struct frame_parser *p)
{
	memset(p, 0, sizeof(*p));
}

/* buf の先頭 1 バイトを捨て、残りから次の 0xAA を探して詰める */
static void resync(struct frame_parser *p)
{
	size_t i;

	for (i = 1; i < p->len; i++) {
		if (p->buf[i] == FRAME_START_BYTE) {
			break;
		}
	}
	memmove(p->buf, &p->buf[i], p->len - i);
	p->len -= i;
}

bool frame_parser_feed(struct frame_parser *p, uint8_t byte, uint8_t *id,
		       int16_t slots[FRAME_SLOT_COUNT])
{
	if (p->len == 0 && byte != FRAME_START_BYTE) {
		return false;
	}
	p->buf[p->len++] = byte;

	/* LENGTH が 48 以外なら同期ずれとみなす(このファームは 24 スロット固定) */
	if (p->len >= 3 && p->buf[2] != FRAME_PAYLOAD_LEN) {
		resync(p);
		return false;
	}
	if (p->len < FRAME_SIZE) {
		return false;
	}

	uint8_t sum = 0;

	for (size_t i = 1; i < FRAME_SIZE - 1; i++) {
		sum ^= p->buf[i];
	}
	if (sum != p->buf[FRAME_SIZE - 1]) {
		p->checksum_errors++;
		resync(p);
		return false;
	}

	*id = p->buf[1];
	for (size_t i = 0; i < FRAME_SLOT_COUNT; i++) {
		slots[i] = (int16_t)(((uint16_t)p->buf[3 + 2 * i] << 8) |
				     p->buf[4 + 2 * i]);
	}
	p->len = 0;
	return true;
}

void frame_encode(uint8_t id, const int16_t slots[FRAME_SLOT_COUNT],
		  uint8_t out[FRAME_SIZE])
{
	uint8_t sum;

	out[0] = FRAME_START_BYTE;
	out[1] = id;
	out[2] = FRAME_PAYLOAD_LEN;
	for (size_t i = 0; i < FRAME_SLOT_COUNT; i++) {
		uint16_t v = (uint16_t)slots[i];

		out[3 + 2 * i] = (uint8_t)(v >> 8);
		out[4 + 2 * i] = (uint8_t)(v & 0xFF);
	}
	sum = 0;
	for (size_t i = 1; i < FRAME_SIZE - 1; i++) {
		sum ^= out[i];
	}
	out[FRAME_SIZE - 1] = sum;
}
