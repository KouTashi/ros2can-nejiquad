# arduino-uno_nejiquad(暫定版)

4足ロボット [NejiQuad](https://github.com/KouTashi/nejiquad_ros2) を、XIAO STM32C5 の基板ができるまで
Arduino Uno で動かすためのファームです(このフォーク専用)。
Uno を ros2can のホストとして USB シリアルで Pi 5 に直結し(CAN は使わない)、受けた指令を
PCA9685 で DS3218 サーボ 12 本に出します。

- PlatformIO + Arduino(`atmelavr` / `uno`)。GUI の「ファーム生成」の対象外です。設定は `src/config.h`。
- スロットは XIAO STM32C5 版(`../xiao-stm32c5_nejiquad/README.md` §3)と同じなので、PC 側は
  プロファイル `nejiquad_stm32c5` と `nejiquad_hardware` をそのまま使えます(デバイス ID 50)。
- **Uno には IMU が無い**ので、帰還の姿勢は単位クォータニオン(w = 10000)、角速度・加速度・電圧は 0 で、
  flags の bit3(IMU 異常)を常に立てます。

> ⚠ 実機ではまだ動かしていません(2026-12-11 時点。ビルドは GitHub Actions で確認)。

## 1. ビルドと書き込み

```bash
cd firmware/arduino-uno_nejiquad
pio run              # ビルド
pio run -t upload    # 書き込み
```

## 2. 配線

| 信号 | Uno のピン | 備考 |
|:---|:---|:---|
| Pi 5 | USB | 115200baud。ros2can のフレーム専用(`Serial.print` などの文字は出さない) |
| PCA9685 SDA / SCL | A4 / A5 | 400kHz。アドレス `0x40`。VCC は Uno の 5V、GND は共通 |
| PCA9685 V+ | サーボ用電源 | Uno の 5V からは取らない(サーボ 12 本の電流は流せない) |

PCA9685 の ch と TX スロットの対応は `PCA9685_CHANNEL_MAP`(既定は ch0..11 = スロット 0..11)。

## 3. 安全(STM32C5 版と同じ)

- 全スロット 0 が安全な既定値(mode 0 = 全サーボの PWM 停止)。
- 指令が `CMD_TIMEOUT_MS`(500ms)来なければ全サーボの PWM を止めて**ラッチ**し(flags bit1)、
  **PC が一度 mode 0 を送るまで** mode 1 が来ても動かしません。
- 起動直後もラッチ状態から始まります。

## 4. Uno ならではの注意

- **Uno はシリアルポートを開くたびにリセットされます**(DTR による自動リセット)。ros2can は起動時に
  ポートを探るために一度開き、閉じてから改めて開くので、そのたびに Uno が再起動してラッチ状態に戻ります。
  `nejiquad_hardware` は関節指令がそろうまで mode 0 を送るので通常はそのまま動きますが、
  先に mode 1 を送り始めていた場合はラッチされたままになります。そのときは警告
  (`MCU PWM is latched off`)が出るので、ハードウェアを deactivate → activate してください。
- リセットのあと 1〜2 秒はブートローダが動いていて応答しません。
- 115200baud は Uno(16MHz)だと約 2% ずれますが、Uno の USB 変換チップとの組み合わせでは問題なく通る想定です。
- AVR の Wire は 1 回の送信が 32 バイトまでなので、PCA9685 へは 4ch ずつ 4 回に分けて書きます。
- `src/frame.c` / `src/frame.h` は STM32C5 版のコピーです。変えるときは両方そろえてください
  (`test/test_nejiquad_firmware_frame.py` が同一かどうかを検査します)。
