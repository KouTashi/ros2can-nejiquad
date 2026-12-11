---
title: ros2can-nejiquad 内部実装
---

使い方は [マニュアル](index.md)。ソースが一次情報なので、食い違いに気付いたらソースを信用してください。

## 1. 構成

| ファイル | 内容 |
|:---|:---|
| `ros2can/main.py` | エントリポイント。Qt のイベントループの上で QTimer から ROS とシリアルを回す。`--nogui` はターミナル表示 |
| `ros2can/frame_codec.py` | シリアルフレーム(52 バイト)のエンコード/デコード |
| `ros2can/serial_link.py` | 1 ポートの専有(flock + TIOCEXCL)と送受信。`probe_port()` で DEVICE_ID を調べる |
| `ros2can/hardware_manager.py` | ポートのスキャン(唯一の QThread)、再接続、受信タイムアウト |
| `ros2can/ros_backend.py` | デバイスごとの状態、トピック、送信経路、途絶監視、E-STOP、ジョイスティック |
| `ros2can/nejiquad_model.py` | 関節表・スロット・キャリブレーション・帰還の解釈・仮想マイコン(Qt/ROS 非依存) |
| `ros2can/joy_teleop.py` | joy → cmd_vel / body_pose(Qt/ROS 非依存) |
| `ros2can/main_window.py` | NejiQuad 専用画面 |
| `ros2can/tx_watchdog.py` | `serial_tx` の途絶監視 |
| `ros2can/settings_store.py` / `settings_dialog.py` | 設定の読み書き(`config/ros2can.yaml` → `~/.config/ros2can/settings.yaml` → ROS パラメータの順に上書き) |
| `firmware/xiao-stm32c5_nejiquad/` | 本番ファーム(PlatformIO + Zephyr) |
| `firmware/arduino-uno_nejiquad/` | 暫定ファーム(Arduino Uno) |

本家にあった CAN ノード分配、デバイスプロファイル、エンコーダの連続化・原点セット、CAN モニター、
ファーム生成・書き込み、ESP32/STM32 の CAN ファームは 2026-12-11 に削除した。

## 2. シリアルフレーム

```
0      0xAA
1      DEVICE_ID
2      LENGTH = 48
3..50  int16 × 24(ビッグエンディアン)
51     XOR(DEVICE_ID から DATA 末尾まで)
```

115200baud 固定。受信側は 0xAA を探し、LENGTH やチェックサムが合わなければ 1 バイト捨てて同期し直す。
ファームの `src/frame.c` も同じ動き(`test/test_nejiquad_firmware_frame.py` で PC 側と突き合わせている)。
ファームは指令が無くても帰還を送り続ける(ros2can はそれでポートと DEVICE_ID を見つける)。

## 3. ROS バックエンド

| モード | 意味 | Publish | Subscribe |
|:---|:---|:---|:---|
| `hardware` | USB のマイコン | `serial_rx_[ID]` | `serial_tx_[ID]` |
| `simulator` | 仮想マイコン(`SimulatedMcu`) | `serial_rx_[ID]` | `serial_tx_[ID]` |
| `topic_client` | 別の ros2can が出しているトピックに相乗り | `serial_tx_[ID]` | `serial_rx_[ID]` |

送信経路は 2 つ。

- `topic_passthrough`: `serial_tx_[ID]` を受けたら即マイコンへ書く(購読キューの深さ 1 で最新だけ)。
- `direct_tx`: GUI が組み立てた `tx_data` を 20Hz で送る。`--nogui` は常に ON。

GUI の「操作元」がこの 2 つを排他にしている(バックエンドには排他の制約は無い)。
E-STOP は両方を OFF にしてから全 0 を送る(passthrough を残すと外部ノードが書き戻すため)。

`spin_once()` は専用の executor で受信済みのコールバックを最大 64 個まとめて処理し、そのあとで
`tx_watchdog_sec` の途絶判定をする(以前は 1 回に 1 個で、指令が最大約 190ms 遅れた。`rclpy.spin_once` に戻さない)。

ジョイスティック: `joy`(sensor_msgs/Joy)を購読し、GUI の 50ms 周期で `service_joy()` が
`cmd_vel`(Twist)と `body_pose`(Pose: position.z = 高さの増減、orientation = 胴体の傾き)を出す。
LB / RB を押している間だけ出し、離したときと joy が 0.5 秒途絶えたときは 0 を 1 回出す。B は E-STOP。
上限はパラメータ `joy_max_*`(負は受け付けず既定値に戻す)。

## 4. GUI

- 50ms ごとに、操作元が「この画面」なら `tx_data` を組み立て直す(角度タブ: `pulses_from_angles()`、
  キャリブレーションタブ: パルス幅そのもの)。送るのは `direct_tx` の 20Hz 送信。
- 角度 ⇔ µs のタブを切り替えるときは今の位置を引き継ぐ(サーボが跳ばないように)。
- 数値の検証は 3 か所: ウィジェットの範囲、`validate_calibration()`(ファイルを読んだとき・編集したとき)、
  `JointCalibration.to_pulse()` / `build_tx()` の丸め。不正な編集は使わず直前の正しい値で動かす。
- 「有効にする」は、マイコンが停止中なら mode 0 を 1 回送ってから mode 1 にする。人が押したときだけなので、
  「通信が戻っただけでは動かない」決まりは崩れない。

## 5. 安全

| どこ | 何が起きると | どうなる |
|:---|:---|:---|
| ファーム | 指令が 500ms 来ない、または起動直後 | 全 PWM 停止(脱力)してラッチ。mode 0 を受けるまで mode 1 を無視 |
| ros2can | `serial_tx` が `tx_watchdog_sec` 来ない(既定無効) | 全 0 を送る |
| ros2can | E-STOP(画面・ジョイスティック B)、画面を閉じる | 送信経路を止めて全 0 |
| ジョイスティック | LB/RB を離す、joy が途絶える | cmd_vel / body_pose を 0 に |
