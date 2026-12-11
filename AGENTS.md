# AGENTS.md

AIコーディングエージェント向けの作業ガイド。人間向けの説明は README.md と docs/ を参照。

## プロジェクト概要

4足ロボット NejiQuad(DS3218 サーボ 12 本、Raspberry Pi 5)専用の ros2can。
RRST-NHK-Project/ros2can のフォークで、2026-12-11 に NejiQuad に関係ない機能(CAN ノード分配、
各種モータのモード、デバイスプロファイル、エンコーダ原点セット、CAN モニター、ファーム生成、
ESP32/STM32 の CAN ファーム、講習資料)を削除した。ROS パッケージ名は `ros2can` のまま。
ロボット側のパッケージ(ros2_control、歩行、URDF)は別リポジトリ KouTashi/nejiquad_ros2。

| パス | 内容 | 言語/ビルド |
|:---|:---|:---|
| `ros2can/` | GUI + ROS 2 ノード | Python, ament_python |
| `firmware/xiao-stm32c5_nejiquad/` | 本番ファーム(XIAO STM32C5 + PCA9685 + IMU) | C, PlatformIO + Zephyr |
| `firmware/arduino-uno_nejiquad/` | 暫定ファーム(Arduino Uno + PCA9685、IMU なし) | C++, PlatformIO + Arduino |
| `docs/` | マニュアル(`index.md`)、内部実装(`internals.md`) | Markdown |
| `test/` | pytest(Qt/ROS 非依存部分。rclpy/PyQt5 が要るものは無ければスキップ) | Python |

## コマンド

```bash
python -m pytest test/                         # どこでも実行可
colcon build --symlink-install --packages-select ros2can && source install/setup.bash
ros2 launch ros2can ros2can.launch.py
cd firmware/<ファーム> && pio run              # ファームのビルド
```

ファームのビルドは GitHub Actions(`.github/workflows/nejiquad-firmware.yml`)でも確認している。
実機・ROS で確認できなかったときは、未検証であることを明示する。

## 重要な設計上の前提(壊しやすいポイント)

- **スロットの意味は 4 か所で二重定義**: ファーム 2 つの `src/config.h`、`ros2can/nejiquad_model.py`、
  nejiquad_ros2 の `nejiquad_hardware/ros2can_slots.hpp`(と `docs/ros2can_slots.md`)。片方だけ直すと
  コンパイルは通るのに実機でずれる。
- **フレーム処理も独立実装**: PC `ros2can/frame_codec.py` ⇔ ファーム `src/frame.c`。Uno 版の `frame.c/h` は
  STM32C5 版のコピー。`test/test_nejiquad_firmware_frame.py` が互換性とコピーの同一性を検査する。
- **関節の可動範囲**は `nejiquad_model.py` の `_make_joints()` と nejiquad_ros2 の URDF(`properties.xacro`)で二重定義。
- **キャリブレーションの式とファイル形式**は nejiquad_ros2 の `nejiquad_hardware/calibration.cpp` と同じにする
  (`pulse = neutral_us + direction * us_per_rad * angle`、`[min_us, max_us]` に丸める)。
- **同じ serial_tx に複数の送信元を作らない**: GUI の「操作元」(ROS / この画面)で `topic_passthrough` と
  `direct_tx` を排他にしている。後から書いた方が勝つので、高頻度でゼロを送る送信元が別の送信元を無効化した事例がある。
- **ROS コールバックはまとめて処理する**: `RosBackend.spin_once()` は専用 executor で最大 64 個処理する。
  `rclpy.spin_once` に戻さない(1 回 1 個で、指令が最大約 190ms 遅れた。2026-09-12 実測)。
- `resources/git_version.txt` は `setup.py` がビルド毎に生成する(gitignore 済み)。手で編集・コミットしない。

## 安全

このコードは実機のサーボを動かす。スロット割り当て・パルス幅の範囲・キャリブレーション・
起動時の出力に関わる変更は、意図しない動作につながりうる点をユーザーに明示する。

- 全スロット 0 = 全サーボ脱力(安全な既定値)。
- ファームは指令が 500ms 途絶えるか起動直後に PWM を止めてラッチし、**PC が mode 0 を送るまで再始動しない**。
  途絶を「0 を受けた」と扱わない決まりを崩さない(崩すと通信復帰で勝手に動き出す)。
  GUI の「有効にする」が mode 0 を 1 回送るのは、人が押したときだけなので許している。
- **GUI の数値入力は実機へ直結する**(負のゲインで機構を壊した事例がある、2026-09-10)。キャリブレーション・
  ジョイスティック上限などは (1)ウィジェット (2)ファイル/パラメータの読み込み (3)指令を組み立てる箇所 の
  3 か所で検証する。QValidator にテキストを書き換えさせない(日本語 IME と競合して入力が重複した)。
- 「可動域制限を無視」は確認ダイアログを出し、保存しない(起動し直すと制限あり)。
- ジョイスティックは LB/RB を押している間だけ動かす(デッドマン)。B の E-STOP は常に効かせる。
- ファームのシリアルにはバイナリフレーム以外を出さない(文字ログを混ぜると PC 側の同期が崩れる)。

## コーディング規約

- コメント・docstring・ドキュメントは**日本語**。「なぜそうしたか」(過去の不具合・実測値・日付)をコメントに残す。
- Python: 型ヒントあり、`from __future__ import annotations`。Qt/ROS 非依存のロジックは別モジュールに分けてテストする
  (例: `nejiquad_model.py`、`joy_teleop.py` ⇔ `main_window.py`)。
- 挙動やプロトコルを変えたら `docs/index.md`・`docs/internals.md`・該当ファームの `README.md` も更新する。
- コミットメッセージは日本語の短い1行。
