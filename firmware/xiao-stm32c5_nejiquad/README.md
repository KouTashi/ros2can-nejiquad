# xiao-stm32c5_nejiquad

4足ロボット [NejiQuad](https://github.com/KouTashi/nejiquad_ros2) 用の XIAO STM32C5 ファームです(このフォーク専用)。
Raspberry Pi 5 上の ros2can と USB CDC で ros2can フレームをやり取りし、
基板上の PCA9685 で DS3218 サーボ 12 本を動かし、オンボード IMU の値を返します。

- PlatformIO + Zephyr(Seeed 公式プラットフォーム `platform-seeedboards`、`framework-zephyr@~3.40400.0`)
- GUI の「ファーム生成」の対象外です(生成機能は `xiao-esp32-s3_can2io` テンプレート専用)。設定は `src/config.h` を直接編集します。
- ros2can 側のプロファイルは `nejiquad_stm32c5`(`ros2can/device_profiles.py` の `make_nejiquad_profile()`)。

> ⚠ 実機ではまだ動かしていません(2026-12-11 時点。ビルドは GitHub Actions で確認)。
> PCA9685 の配線(I2C アドレス、ch の割り当て、OE ピン)、サーボ電源の電圧監視の分圧比は、
> 基板が決まったら `src/config.h` を合わせてください。

## 1. ビルドと書き込み

```bash
cd firmware/xiao-stm32c5_nejiquad
pio run              # ビルド
pio run -t upload    # 書き込み(UF2)
```

書き込みは UF2 です。動いているファームは、USB のシリアルポートを 1200bps で開くとブートローダ
(`XIAOC5BOOT` ドライブ)に入ります。入らないときは RESET をダブルタップします。

## 2. 配線

| 信号 | XIAO のピン | 備考 |
|:---|:---|:---|
| PC(Pi 5) | USB-C | USB CDC。ros2can のフレーム専用(文字は出さない) |
| PCA9685 SDA / SCL | D4(PB7) / D5(PB6) | i2c1、400kHz。アドレス `0x40`(`PCA9685_I2C_ADDR`) |
| サーボ電源の電圧監視 | A0(PA0) | 既定は無効(`VSERVO_MONITOR_ENABLE 0`) |
| デバッグ用コンソール | D6(TX) / D7(RX) | usart1、115200。Zephyr のログはこちらに出る |
| IMU(LSM6DS3TR-C) | 基板内蔵(i2c2) | 配線不要 |

PCA9685 の ch と TX スロットの対応は `PCA9685_CHANNEL_MAP`(既定は ch0..11 = スロット 0..11)。

## 3. スロット

PC 側プロファイル `nejiquad_stm32c5` と、nejiquad_ros2 の `nejiquad_hardware/ros2can_slots.hpp` と
`docs/ros2can_slots.md` に同じ表があります。**変えるときは全部合わせてください。**

TX(PC → マイコン、`serial_tx_50`)

| スロット | 内容 | 単位 |
|:---|:---|:---|
| 0-11 | サーボ FL/FR/RL/RR × hip_roll, hip_pitch, knee のパルス幅 | µs(0 = PWM 停止。0 以外は 500-2500 に丸める) |
| 12 | mode | 0 = 脱力(ラッチ解除)、1 = 有効 |

RX(マイコン → PC、`serial_rx_50`。50Hz で常に送る)

| スロット | 内容 | 単位 |
|:---|:---|:---|
| 0-3 | 姿勢クォータニオン w, x, y, z | ×10000 |
| 4-6 | 角速度 x, y, z | mrad/s |
| 7-9 | 加速度 x, y, z | cm/s² |
| 10 | サーボ電源電圧 | mV(監視が無効なら 0) |
| 11 | フラグ | bit0 出力中 / bit1 途絶でラッチ中 / bit2 低電圧 / bit3 IMU 異常 / bit4 PCA9685 異常 |

IMU の値は IMU チップの座標系のままです。機体への取り付け向きは Pi 側(URDF の `imu_link`)で合わせます。
姿勢は Mahony フィルタ(加速度で傾きを補正)なので、ヨーはゆっくりドリフトします。

## 4. 安全

ros2can の MODE_DAMIAO / MODE_ROBSTRIDE と同じ決まりにしています。

- 全スロット 0 が安全な既定値(mode 0 = 全サーボの PWM 停止)。
- 正しいフレームが `CMD_TIMEOUT_MS`(500ms)来なければ、全サーボの PWM を止めて**ラッチ**します(flags bit1)。
  通信が戻っても mode 1 のままでは動かず、**PC が一度 mode 0 を送るまで解除しません**。
  途絶を「PC が 0 を送った」とは扱いません(扱うと通信復帰で勝手に動き出すため)。
- **起動直後もラッチ状態**から始まります。マイコンだけが再起動したとき、PC が mode 1 を送り続けていても
  その場ではサーボが動き出しません。
- PWM を止めるとサーボは脱力し、機体は座り込みます。
- ros2can の `tx_watchdog_sec` や E-STOP が送る全 0 は mode 0 なので、ラッチも解除されます(その時点では脱力のまま)。
- 低電圧・IMU 異常はフラグで知らせるだけで、出力は止めません。PCA9685 と通信できないときは 1 秒ごとに初期化し直し、
  その間は出力中フラグを落とします。

## 5. ファイル

| ファイル | 内容 |
|:---|:---|
| `src/config.h` | スロット割り当て、タイムアウト、PCA9685・IMU・電圧監視の設定 |
| `src/main.c` | USB CDC 送受信、指令の適用、途絶時の停止とラッチ、帰還フレーム |
| `src/frame.c` | ros2can フレームのエンコード/デコード(PC 側 `ros2can/frame_codec.py` と互換。`test/test_nejiquad_firmware_frame.py` で突き合わせ) |
| `src/pca9685.c` | PCA9685 を 50Hz に設定し、12ch を 1 回の I2C 転送で書く |
| `src/imu.c` | LSM6DS3TR-C を 208Hz で読み、Mahony フィルタで姿勢を出すスレッド |
| `src/vmon.c` | サーボ電源の電圧監視(A0、移動平均) |
| `zephyr/app.overlay` | コンソールを usart1 へ移す、i2c1 を 400kHz、A0 の ADC |
