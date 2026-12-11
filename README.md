# ros2can-nejiquad

4足ロボット [NejiQuad](https://github.com/KouTashi/nejiquad_ros2) 専用の ros2can です。
[RRST-NHK-Project/ros2can](https://github.com/RRST-NHK-Project/ros2can)(MIT)をフォークし、
NejiQuad に関係ない機能を外して、サーボ 12 本の操作とキャリブレーションの画面にしました。

- USB シリアルのマイコン(XIAO STM32C5 / Arduino Uno)を自動で見つけ、`serial_tx_50` / `serial_rx_50` として ROS 2 に出す
- GUI: 関節ごとの角度操作(可動域制限あり、無視もできる)、キャリブレーション(中立・向き・範囲を決めて保存)、
  状態・IMU の表示、E-STOP
- ジョイスティック: `joy` → 歩行指令 `cmd_vel`、胴体姿勢 `body_pose`
- ファーム: `firmware/xiao-stm32c5_nejiquad/`(PlatformIO + Zephyr)、`firmware/arduino-uno_nejiquad/`(暫定)

ROS パッケージ名は本家と同じ `ros2can` です。

📖 マニュアル: [docs/index.md](docs/index.md) / 内部実装: [docs/internals.md](docs/internals.md)

## 使い方

nejiquad_ros2 の `nejiquad.repos` で取り込まれます。単体なら:

```bash
cd ~/ros2_ws/src && git clone https://github.com/KouTashi/ros2can-nejiquad.git
cd ~/ros2_ws && rosdep install --from-paths src --ignore-src -y --skip-keys ament_python
colcon build --symlink-install --packages-select ros2can && source install/setup.bash
ros2 launch ros2can ros2can.launch.py      # GUI
ros2 run ros2can ros2can --nogui           # GUI なし
```

## テスト

```bash
python -m pytest test/
```

## ライセンス

MIT(本家の著作権表示は LICENSE に残しています)
