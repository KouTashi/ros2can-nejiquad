/*
 * frame.c を PC 上でテストするための小さなプログラム(test/test_nejiquad_firmware_frame.py が使う)。
 *   標準入力: バイト列(16進、空白区切り) → 受理したフレームを 1 行ずつ "ID v0 v1 ... v23" で出す。
 *   引数 encode ID v0..v23 → エンコード結果を 16 進で出す。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../src/frame.h"

int main(int argc, char **argv)
{
	if (argc >= 2 && strcmp(argv[1], "encode") == 0) {
		int16_t slots[FRAME_SLOT_COUNT] = {0};
		uint8_t out[FRAME_SIZE];
		uint8_t id = (uint8_t)atoi(argv[2]);

		for (int i = 0; i < FRAME_SLOT_COUNT && 3 + i < argc; i++) {
			slots[i] = (int16_t)atoi(argv[3 + i]);
		}
		frame_encode(id, slots, out);
		for (int i = 0; i < FRAME_SIZE; i++) {
			printf("%02x", out[i]);
		}
		printf("\n");
		return 0;
	}

	struct frame_parser p;
	unsigned int b;

	frame_parser_init(&p);
	while (scanf("%x", &b) == 1) {
		uint8_t id;
		int16_t slots[FRAME_SLOT_COUNT];

		if (frame_parser_feed(&p, (uint8_t)b, &id, slots)) {
			printf("%u", id);
			for (int i = 0; i < FRAME_SLOT_COUNT; i++) {
				printf(" %d", slots[i]);
			}
			printf("\n");
		}
	}
	return 0;
}
