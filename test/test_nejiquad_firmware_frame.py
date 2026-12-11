"""NejiQuad 用ファームのフレーム処理(firmware/xiao-stm32c5_nejiquad/src/frame.c)を
PC 側の ros2can/frame_codec.py と突き合わせるテスト。
Arduino Uno 版(firmware/arduino-uno_nejiquad/src/frame.[ch])はそのコピーなので、同一であることも確かめる。

プロトコルは PC 側とファーム側で独立実装なので(AGENTS.md)、ここで互換性を確かめる。
C コンパイラが無い環境ではスキップする。
"""

from __future__ import annotations

import random
import shutil
import subprocess
from pathlib import Path

import pytest

from ros2can.frame_codec import FrameParser, encode_frame

FW_DIR = Path(__file__).resolve().parent.parent / "firmware" / "xiao-stm32c5_nejiquad"
CC = shutil.which("cc") or shutil.which("gcc")

needs_cc = pytest.mark.skipif(CC is None, reason="C コンパイラが無い")


@pytest.fixture(scope="module")
def harness(tmp_path_factory) -> Path:
    exe = tmp_path_factory.mktemp("fw") / "frame_harness"
    subprocess.run(
        [CC, "-std=c11", "-Wall", "-Werror", "-o", str(exe),
         str(FW_DIR / "test" / "frame_harness.c"), str(FW_DIR / "src" / "frame.c")],
        check=True,
    )
    return exe


def test_uno_frame_copy_matches_stm32c5() -> None:
    uno = FW_DIR.parent / "arduino-uno_nejiquad" / "src"
    for name in ("frame.c", "frame.h"):
        # 先頭1行(コピーである旨のコメント)以外は同じであること
        copy = (uno / name).read_text(encoding="utf-8").split("\n", 1)[1]
        assert copy == (FW_DIR / "src" / name).read_text(encoding="utf-8"), name


def _parse(harness: Path, data: bytes) -> list[tuple[int, list[int]]]:
    out = subprocess.run(
        [str(harness)], input=" ".join(f"{b:02x}" for b in data),
        capture_output=True, text=True, check=True,
    ).stdout
    frames = []
    for line in out.splitlines():
        nums = [int(x) for x in line.split()]
        frames.append((nums[0], nums[1:]))
    return frames


@needs_cc
def test_firmware_encode_matches_pc(harness: Path) -> None:
    rng = random.Random(0)
    for _ in range(20):
        values = [rng.randint(-32768, 32767) for _ in range(24)]
        out = subprocess.run(
            [str(harness), "encode", "50", *map(str, values)],
            capture_output=True, text=True, check=True,
        ).stdout.strip()
        assert bytes.fromhex(out) == encode_frame(50, values)

        # ファームが作った帰還フレームを PC 側パーサが読めること
        p = FrameParser()
        p.feed(bytes.fromhex(out))
        assert p.pop_frame() == (50, values)


@needs_cc
def test_firmware_parses_pc_frames_with_noise(harness: Path) -> None:
    rng = random.Random(1)
    expected = []
    stream = bytearray()
    for i in range(30):
        values = [rng.randint(-32768, 32767) for _ in range(24)]
        frame = bytearray(encode_frame(50, values))
        if i % 5 == 1:
            frame[10] ^= 0x01  # 壊れたフレーム(チェックサム不一致)は捨てられる
        else:
            expected.append((50, values))
        # 0xAA を含むゴミを挟んでも同期し直せること
        stream += bytes(rng.choice([0xAA, 0x00, 0x30, 0xFF]) for _ in range(rng.randint(0, 6)))
        stream += frame
    got = _parse(harness, bytes(stream))
    assert got == expected


@needs_cc
def test_firmware_resyncs_inside_truncated_frame(harness: Path) -> None:
    good = encode_frame(50, list(range(24)))
    # 途中で切れたフレームの直後に正しいフレームが来ても拾えること
    got = _parse(harness, good[:20] + good)
    assert got == [(50, list(range(24)))]
