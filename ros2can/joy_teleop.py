"""ジョイスティック(sensor_msgs/Joy)→ 歩行指令と胴体姿勢指令の変換(Qt/ROS 非依存。test/test_joy_teleop.py)。

GUI はこの結果を次のトピックへ出す(歩行ノード側=nejiquad_ros2 の nejiquad_gait が受ける):

- `cmd_vel`(geometry_msgs/Twist): linear.x 前後 [m/s]、linear.y 左右 [m/s]、angular.z 旋回 [rad/s]
- `body_pose`(geometry_msgs/Pose): position.z = 立ち高さの増減 [m]、
  orientation = 胴体のロール・ピッチ・ヨー(足を接地したまま傾ける)

割り当て(Linux の xpad / XInput 系パッド。Logicool F310 の X モード、Xbox 互換など):

| 操作 | 内容 |
|:---|:---|
| LB を押しながら 左スティック / 右スティック左右 | 歩く(前後・左右 / 旋回) |
| RB を押しながら 左スティック / 右スティック | 胴体の傾き(ロール・ピッチ / ヨー・高さ) |
| B | E-STOP(全サーボ脱力・送信停止) |

LB/RB を離すと 0(止まる・姿勢を戻す)を 1 回送る。押している間だけ動く(デッドマン)ので、
パッドを置いたり落としたりしても歩き続けない。joy が JOY_TIMEOUT_SEC 来なくなったときも同じ。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

JOY_TIMEOUT_SEC = 0.5


@dataclass
class JoyMapping:
    axis_lx: int = 0
    axis_ly: int = 1
    axis_rx: int = 3
    axis_ry: int = 4
    button_walk: int = 4    # LB(デッドマン兼 歩行)
    button_pose: int = 5    # RB(デッドマン兼 姿勢)
    button_estop: int = 1   # B
    deadzone: float = 0.08


@dataclass
class TeleopLimits:
    max_linear: float = 0.15      # [m/s]
    max_lateral: float = 0.08     # [m/s]
    max_angular: float = 0.8      # [rad/s]
    max_tilt_deg: float = 15.0    # ロール・ピッチ [deg]
    max_yaw_deg: float = 15.0     # [deg]
    max_height: float = 0.03      # 立ち高さの増減 [m]

    def validate(self) -> None:
        # GUI の数値入力は実機へ直結する(AGENTS.md)。負や非数は受け付けない
        for name in ("max_linear", "max_lateral", "max_angular", "max_tilt_deg",
                     "max_yaw_deg", "max_height"):
            v = getattr(self, name)
            if not (math.isfinite(v) and v >= 0.0):
                raise ValueError(f"{name} は 0 以上: {v}")


@dataclass
class TeleopCommand:
    linear_x: float = 0.0
    linear_y: float = 0.0
    angular_z: float = 0.0
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    yaw_deg: float = 0.0
    height: float = 0.0

    def is_zero(self) -> bool:
        return all(v == 0.0 for v in (self.linear_x, self.linear_y, self.angular_z,
                                      self.roll_deg, self.pitch_deg, self.yaw_deg, self.height))


@dataclass
class TeleopOutput:
    command: TeleopCommand
    publish: bool      # この周期で cmd_vel / body_pose を出すか
    estop: bool        # E-STOP ボタンが押された(押した瞬間だけ True)
    active: str        # "walk" / "pose" / ""(何も押していない)


def _axis(axes: Sequence[float], i: int, deadzone: float) -> float:
    if i >= len(axes):
        return 0.0
    v = float(axes[i])
    if not math.isfinite(v) or abs(v) < deadzone:
        return 0.0
    v = max(-1.0, min(1.0, v))
    # デッドゾーンの端から 0 になるように詰め直す(小さく倒したときに飛ばない)
    return math.copysign((abs(v) - deadzone) / (1.0 - deadzone), v)


def _button(buttons: Sequence[int], i: int) -> bool:
    return i < len(buttons) and bool(buttons[i])


@dataclass
class JoyTeleop:
    mapping: JoyMapping = field(default_factory=JoyMapping)
    limits: TeleopLimits = field(default_factory=TeleopLimits)
    _last_joy: Optional[Tuple[List[float], List[int]]] = None
    _last_time: Optional[float] = None
    _was_active: bool = False
    _estop_prev: bool = False

    def on_joy(self, axes: Sequence[float], buttons: Sequence[int], now: float) -> None:
        self._last_joy = (list(axes), list(buttons))
        self._last_time = now

    def connected(self, now: float) -> bool:
        return self._last_time is not None and now - self._last_time < JOY_TIMEOUT_SEC

    def update(self, now: float) -> TeleopOutput:
        """周期ごとに呼ぶ。動かしている間は毎回、止めた直後は 1 回だけ publish=True を返す。"""
        cmd = TeleopCommand()
        estop = False
        active = ""
        if self.connected(now) and self._last_joy is not None:
            axes, buttons = self._last_joy
            m, lim = self.mapping, self.limits
            pressed = _button(buttons, m.button_estop)
            estop = pressed and not self._estop_prev
            self._estop_prev = pressed
            lx, ly = _axis(axes, m.axis_lx, m.deadzone), _axis(axes, m.axis_ly, m.deadzone)
            rx, ry = _axis(axes, m.axis_rx, m.deadzone), _axis(axes, m.axis_ry, m.deadzone)
            if _button(buttons, m.button_walk):
                active = "walk"
                # Joy の軸は 左/上 が + なので、REP 103(x 前、y 左、z 上向き回転 = 左旋回)とそろう
                cmd.linear_x = ly * lim.max_linear
                cmd.linear_y = lx * lim.max_lateral
                cmd.angular_z = rx * lim.max_angular
            elif _button(buttons, m.button_pose):
                active = "pose"
                # 左スティックを倒した方へ胴体を傾ける(右へ倒す = 右に傾く = ロール +)
                cmd.roll_deg = -lx * lim.max_tilt_deg
                cmd.pitch_deg = ly * lim.max_tilt_deg  # 前へ倒す = 頭を下げる = ピッチ +(y 軸まわり)
                cmd.yaw_deg = rx * lim.max_yaw_deg
                cmd.height = ry * lim.max_height
        else:
            self._estop_prev = False

        publish = bool(active) or self._was_active
        self._was_active = bool(active)
        return TeleopOutput(cmd, publish, estop, active)


def rpy_deg_to_quat(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float, float]:
    """ロール・ピッチ・ヨー [deg] → クォータニオン (x, y, z, w)。"""
    r, p, y = (math.radians(v) * 0.5 for v in (roll, pitch, yaw))
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )
