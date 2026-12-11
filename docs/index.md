---
title: ros2can-nejiquad マニュアル
---

4足ロボット [NejiQuad](https://github.com/KouTashi/nejiquad_ros2) 専用の ros2can です。
[RRST-NHK-Project/ros2can](https://github.com/RRST-NHK-Project/ros2can) をフォークし、
NejiQuad に関係ない機能(CAN ノード分配、各種モータ、プロファイル、ファーム生成など)を外して、
サーボ 12 本の操作とキャリブレーションの画面にしました(2026-12-11)。

内部の作りは [内部実装](internals.md) を参照してください。

## 1. 全体の構成

```
Raspberry Pi 5                                   マイコン(USB 直結)
┌──────────────────────────────┐   USB 115200   ┌──────────────────────────────┐
│ nejiquad_hardware(ros2_control)│                │ XIAO STM32C5 版 または        │
│   │ serial_tx_50 / serial_rx_50 │◄─ros2can────►│ Arduino Uno 暫定版            │
│ ros2can(このパッケージ)       │   フレーム      │  → PCA9685 → DS3218 × 12      │
│   GUI または --nogui            │                │  (STM32C5 版は IMU も)         │
└──────────────────────────────┘                └──────────────────────────────┘
```

- ros2can は USB シリアルのマイコンを自動で見つけ、`serial_tx_50`(指令)と `serial_rx_50`(帰還)の
  トピック(`std_msgs/Int16MultiArray`、24 スロット)として ROS 2 に出します。
- ファームは `firmware/xiao-stm32c5_nejiquad/`(本番)と `firmware/arduino-uno_nejiquad/`(基板ができるまでの暫定版)。

## 2. 起動

```bash
colcon build --symlink-install --packages-select ros2can && source install/setup.bash
ros2 launch ros2can ros2can.launch.py              # GUI
ros2 run ros2can ros2can --nogui                   # GUI なし(ブリッジのみ)
```

実機一式は nejiquad_ros2 の `ros2 launch nejiquad_bringup robot.launch.py`(GUI を使うなら `ros2can_gui:=true`)。

USB を挿しても見つからないときは、`/dev/ttyACM*`(STM32C5)や `/dev/ttyACM*` / `/dev/ttyUSB*`(Uno)が
あるか、ユーザーが `dialout` グループに入っているか(`sudo usermod -aG dialout $USER` のあと再ログイン)を確認します。

## 3. 画面

### 3.1 上段(状態と操作元)

- **接続状態**: USB のポート名、帰還の受信周期。DEVICE_ID 50 が無いときはその旨を表示します。
- **ランプ**: 出力中 / 停止中(脱力を送ると解除) / サーボ電源 低電圧 / IMU 異常・なし / PCA9685 異常。
- **姿勢**: IMU のロール・ピッチ・ヨー [deg] とサーボ電源電圧(Uno 版は IMU が無いので 0)。
- **操作元**: 「ROS(ros2_control 等)」か「この画面」のどちらか一方だけが送ります。
  同じ `serial_tx_50` に 2 つの送信元があると後から書いた方が勝ち、片方が効かなくなるためです。
  - ROS: `serial_tx_50` の指令をそのままマイコンへ送ります(画面のスライダーは送りません)。
  - この画面: ROS の指令は無視し、画面の値を 20Hz で送ります。**切り替えた直後は脱力**から始まります。
- **有効にする / 脱力**(操作元が「この画面」のときだけ): 有効にすると、今のスライダーの位置へサーボが動きます。
  マイコンが停止中(起動直後や途絶のあと)なら、押したときに脱力を 1 回送って解除してから有効にします。
- **E-STOP**: 全サーボを脱力させ、どこからも送らない状態にします。再開は操作元を選び直します。

### 3.2 関節(角度)タブ

関節ごとに角度 [deg] で動かします。0° は組み立てたときの中立姿勢です。
角度はキャリブレーション(3.3)でパルス幅 [µs] に直して送ります(ros2_control と同じ式)。

- 可動範囲は URDF と同じです(股ロール ±25°、股ピッチ 前脚 −60〜60° / 後脚 −75〜60°、膝 −60〜45°)。
- **可動域制限を無視する**: 確認のあと、関節の可動範囲とキャリブレーションの min/max を使わず、
  サーボの端(±135°、500〜2500µs)まで動かせます。部品がぶつかることがあります。保存されず、起動し直すと制限ありに戻ります。
- 「全関節 0°」、各行の「0°」で中立へ戻します。

### 3.3 キャリブレーション(µs)タブ

このタブを開いている間は、パルス幅 [µs] をそのまま送ります(制限ありなら min/max に丸める)。
ファイルは nejiquad_ros2 の `nejiquad_bringup/config/calibration.yaml` と同じ形式です。

| 列 | 意味 |
|:---|:---|
| ch | PCA9685 の出力 = TX スロット番号(0〜11、重複不可) |
| パルス幅 | 今送っている値 |
| ここを中立に | 今のパルス幅を neutral_us(角度 0°)にする |
| direction | +1 / −1。関節タブで + に動かしたとき逆に回るなら切り替える |
| us_per_rad | 1 rad あたりの µs(既定 424.4 = 2000µs/270°)。100〜1000 |
| min_us / max_us | 出してよい範囲(500〜2500、min < neutral < max) |

手順: 脚を中立にしたい位置までスライダーで動かす →「ここを中立に」→ 関節タブで向きを確認 → 保存。

- 不正な値(範囲外、min ≥ max、ch の重複など)は赤字で知らせ、**直前の正しい値のまま**動かします。
- 保存先は src 側の `calibration.yaml` にします(`colcon build --symlink-install` なら launch が渡す share のファイルも src を指します)。
  install/ 以下へ保存しようとすると確認が出ます。
- ros2_control(nejiquad_hardware)は起動時に読むので、保存した値を使うには ros2_control を起動し直します。
- 開いたファイルは次回の起動でも開きます。パラメータ `calibration_file` で指定することもできます。

### 3.4 ジョイスティック

`joy` トピック(`ros2 run joy joy_node`、nejiquad_bringup なら `joy:=true`)を受けて、
歩行指令 `cmd_vel`(geometry_msgs/Twist)と胴体姿勢 `body_pose`(geometry_msgs/Pose)を出します。
受けて動かすのは nejiquad_ros2 の歩行ノードなので、操作元は「ROS」のままにします。

| 操作 | 内容 |
|:---|:---|
| LB を押しながら 左スティック | 前後・左右に歩く(最大 0.15 / 0.08 m/s) |
| LB を押しながら 右スティック左右 | 旋回(最大 0.8 rad/s) |
| RB を押しながら 左スティック | 胴体のロール・ピッチ(最大 15°) |
| RB を押しながら 右スティック | 胴体のヨー(最大 15°)・高さ(最大 ±30mm) |
| B | E-STOP(「送る」のチェックに関係なく効く) |

LB / RB を離すと止まります(押している間だけ動く)。パッドの接続が 0.5 秒切れたときも止まります。
上限はパラメータ `joy_max_*` で変えられます。ボタンの番号は Xbox 互換(XInput)のパッドに合わせています。

### 3.5 Raw タブ

送っている TX と受けている RX の 24 スロットそのもの。

### 3.6 仮想デバイス(実機なし)

ツールバーの「仮想デバイス(実機なし)」で、マイコンが無くても画面を試せます。
ファームと同じ「起動直後は停止、脱力で解除、0.5 秒途絶で停止」の決まりで状態を返します。

## 4. スロット

| TX スロット | 内容 |
|:---|:---|
| 0〜11 | サーボのパルス幅 [µs](0 = PWM 停止 = 脱力) |
| 12 | mode(0 = 脱力・停止の解除、1 = 有効) |

| RX スロット | 内容 |
|:---|:---|
| 0〜3 | 姿勢クォータニオン w, x, y, z ×10000 |
| 4〜6 | 角速度 [mrad/s] |
| 7〜9 | 加速度 [cm/s²] |
| 10 | サーボ電源 [mV] |
| 11 | フラグ(bit0 出力中、bit1 停止中、bit2 低電圧、bit3 IMU 異常、bit4 PCA9685 異常) |

同じ表がファーム(`src/config.h`)、`ros2can/nejiquad_model.py`、nejiquad_ros2 の
`nejiquad_hardware/ros2can_slots.hpp` にあります。変えるときは全部そろえます。

## 5. 安全

- 全スロット 0 = 全サーボ脱力。
- マイコンは指令が 0.5 秒途絶えると脱力して止まり、**PC が一度 mode 0 を送るまで動きません**
  (起動直後も同じ)。通信が戻っただけでは動き出しません。
- `tx_watchdog_sec`(既定 0 = 無効、nejiquad_bringup では 0.2 秒)を設定すると、`serial_tx_50` が途絶えたときに
  ros2can が全 0 を送ります。
- GUI を閉じると E-STOP と同じく全 0 を送ります。
- ジョイスティックは LB / RB を押している間だけ動きます。B で E-STOP。

## 6. パラメータ

`config/ros2can.yaml`(GUI の「設定」で `~/.config/ros2can/settings.yaml` に上書きを保存できます)。

| 名前 | 既定 | 内容 |
|:---|:---|:---|
| `device_id` | 50 | 操作する NejiQuad の DEVICE_ID |
| `calibration_file` | "" | キャリブレーションファイル |
| `excluded_ports` | [] | スキャンしないポート(LD19 の USB 変換など) |
| `joy_max_linear` / `joy_max_lateral` / `joy_max_angular` / `joy_max_tilt_deg` / `joy_max_yaw_deg` / `joy_max_height` | 0.15 / 0.08 / 0.8 / 15 / 15 / 0.03 | ジョイスティックの上限 |
| `tx_watchdog_sec` | 0.0 | `serial_tx` 途絶で全 0 を送るまでの秒数(0 で無効) |
| `rx_timeout_sec` / `reconnect_interval_sec` / `scan_interval_ms` / `probe_timeout_sec` / `probe_settle_sec` | | ポートのスキャンと再接続 |
