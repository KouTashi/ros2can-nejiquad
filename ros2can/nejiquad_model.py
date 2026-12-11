"""NejiQuad の関節・スロット・キャリブレーション(Qt/ROS 非依存。test/test_nejiquad_model.py でテスト)。

スロット割り当てはファーム(firmware/xiao-stm32c5_nejiquad/src/config.h、
firmware/arduino-uno_nejiquad/src/config.h)と nejiquad_ros2 の
nejiquad_hardware/ros2can_slots.hpp に同じものがある。変えるときは全部そろえる。

キャリブレーションは nejiquad_ros2 の nejiquad_bringup/config/calibration.yaml と同じ形式で、
ros2_control の実機プラグイン(nejiquad_hardware)と同じ式で角度をパルス幅に直す:

    pulse_us = neutral_us + direction * us_per_rad * angle_rad   ([min_us, max_us] に丸める)
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import yaml

SLOT_COUNT = 24

# ---- TX(PC → マイコン) ----
TX_SERVO_FIRST = 0
SERVO_COUNT = 12
TX_MODE = 12
MODE_DISABLE = 0  # 全サーボ脱力。マイコンの停止ラッチもこれで解除される
MODE_ENABLE = 1

# ---- RX(マイコン → PC) ----
RX_QUAT_W = 0
RX_GYRO_X = 4
RX_ACCEL_X = 7
RX_VSERVO = 10
RX_FLAGS = 11

FLAG_ENABLED = 1 << 0
FLAG_LATCHED = 1 << 1
FLAG_UNDERVOLTAGE = 1 << 2
FLAG_IMU_ERROR = 1 << 3
FLAG_PCA_ERROR = 1 << 4

FLAG_LABELS: List[Tuple[int, str]] = [
    (FLAG_ENABLED, "出力中"),
    (FLAG_LATCHED, "停止中(脱力を送ると解除)"),
    (FLAG_UNDERVOLTAGE, "サーボ電源 低電圧"),
    (FLAG_IMU_ERROR, "IMU 異常/なし"),
    (FLAG_PCA_ERROR, "PCA9685 異常"),
]

# サーボに出してよいパルス幅の絶対範囲 [us](DS3218 の仕様範囲。ファームも同じ値で丸める)
PULSE_ABS_MIN_US = 500
PULSE_ABS_MAX_US = 2500

DEFAULT_DEVICE_ID = 50


@dataclass(frozen=True)
class JointInfo:
    name: str        # URDF の関節名
    label: str       # 画面に出す名前
    leg: str         # FL/FR/RL/RR
    lower_deg: float  # 可動範囲(URDF の limit と同じ。nejiquad_description/urdf/properties.xacro)
    upper_deg: float


_LEGS = [("fl", "FL", "左前"), ("fr", "FR", "右前"), ("rl", "RL", "左後"), ("rr", "RR", "右後")]


def _make_joints() -> List[JointInfo]:
    joints = []
    for prefix, leg, _jp in _LEGS:
        front = prefix.startswith("f")
        # 2026-12-09 の Fusion アセンブリの干渉確認から決めた範囲(URDF と同じ)
        pitch = (-60.0, 60.0) if front else (-75.0, 60.0)
        joints.append(JointInfo(f"{prefix}_hip_roll_joint", "股ロール", leg, -25.0, 25.0))
        joints.append(JointInfo(f"{prefix}_hip_pitch_joint", "股ピッチ", leg, *pitch))
        joints.append(JointInfo(f"{prefix}_knee_joint", "膝", leg, -60.0, 45.0))
    return joints


# 既定のチャンネル順(= キャリブレーションの channel 既定値)
JOINTS: List[JointInfo] = _make_joints()
JOINT_BY_NAME: Dict[str, JointInfo] = {j.name: j for j in JOINTS}
LEG_NAMES: Dict[str, str] = {leg: jp for _p, leg, jp in _LEGS}


# ---------------- キャリブレーション ----------------

@dataclass
class JointCalibration:
    channel: int
    neutral_us: float = 1500.0
    us_per_rad: float = 424.4  # 2000us / 270deg
    direction: int = 1
    min_us: float = 1000.0
    max_us: float = 2000.0

    def to_pulse(self, angle_rad: float, enforce_limits: bool = True) -> int:
        """角度 [rad] → パルス幅 [us]。範囲外は min/max と絶対範囲に丸める。

        enforce_limits=False(GUI の「可動域制限を無視」)では min_us/max_us を見ず、
        サーボの絶対範囲(500〜2500us)にだけ丸める。
        """
        if not math.isfinite(angle_rad):
            return 0
        pulse = self.neutral_us + self.direction * self.us_per_rad * angle_rad
        if enforce_limits:
            pulse = min(max(pulse, self.min_us), self.max_us)
        pulse = min(max(pulse, PULSE_ABS_MIN_US), PULSE_ABS_MAX_US)
        return int(round(pulse))

    def to_angle(self, pulse_us: float) -> float:
        """パルス幅 [us] → 角度 [rad](丸めない)。"""
        return (pulse_us - self.neutral_us) / (self.direction * self.us_per_rad)


class CalibrationError(ValueError):
    pass


def default_calibration() -> Dict[str, JointCalibration]:
    """calibration.yaml が無いときの既定値(右脚は向きを反転。nejiquad_ros2 の既定値と同じ)。"""
    out = {}
    for i, j in enumerate(JOINTS):
        roll = j.name.endswith("hip_roll_joint")
        out[j.name] = JointCalibration(
            channel=i,
            direction=-1 if j.leg in ("FR", "RR") else 1,
            min_us=1000.0 if roll else 900.0,
            max_us=2000.0 if roll else 2100.0,
        )
    return out


def validate_calibration(cal: Dict[str, JointCalibration]) -> None:
    """GUI・ファイルのどちらから来た値でも、実機に出す前にここを通す。"""
    missing = [j.name for j in JOINTS if j.name not in cal]
    if missing:
        raise CalibrationError(f"関節がありません: {', '.join(missing)}")
    channels = [cal[j.name].channel for j in JOINTS]
    if len(set(channels)) != len(channels):
        raise CalibrationError("channel が重複しています")
    for j in JOINTS:
        c = cal[j.name]
        if not 0 <= c.channel < SERVO_COUNT:
            raise CalibrationError(f"{j.name}: channel は 0〜11")
        if c.direction not in (1, -1):
            raise CalibrationError(f"{j.name}: direction は 1 か -1")
        if not (math.isfinite(c.us_per_rad) and c.us_per_rad > 0):
            # 負やゼロにすると向きが逆になったり割り算できなくなる(負のゲインで
            # 機構を壊した事例がある。AGENTS.md「GUIの数値入力は実機へ直結する」)
            raise CalibrationError(f"{j.name}: us_per_rad は正の値")
        for key in ("neutral_us", "min_us", "max_us"):
            v = getattr(c, key)
            if not (math.isfinite(v) and PULSE_ABS_MIN_US <= v <= PULSE_ABS_MAX_US):
                raise CalibrationError(
                    f"{j.name}: {key} は {PULSE_ABS_MIN_US}〜{PULSE_ABS_MAX_US}")
        if not c.min_us < c.max_us:
            raise CalibrationError(f"{j.name}: min_us < max_us にする")
        if not c.min_us <= c.neutral_us <= c.max_us:
            raise CalibrationError(f"{j.name}: neutral_us は min_us〜max_us の間")


def load_calibration(path: str) -> Dict[str, JointCalibration]:
    with open(path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    joints = data.get("joints")
    if not isinstance(joints, dict):
        raise CalibrationError("'joints' がありません")
    cal = default_calibration()
    for name, entry in joints.items():
        if name not in cal or not isinstance(entry, dict):
            continue
        c = cal[name]
        try:
            c.channel = int(entry.get("channel", c.channel))
            c.neutral_us = float(entry.get("neutral_us", c.neutral_us))
            c.us_per_rad = float(entry.get("us_per_rad", c.us_per_rad))
            c.direction = 1 if int(entry.get("direction", c.direction)) >= 0 else -1
            c.min_us = float(entry.get("min_us", c.min_us))
            c.max_us = float(entry.get("max_us", c.max_us))
        except (TypeError, ValueError) as e:
            raise CalibrationError(f"{name}: 数値が読めません ({e})") from e
    validate_calibration(cal)
    return cal


_HEADER = """\
# Joint angle [rad] -> servo pulse [us], sent to ros2can serial_tx_<id> slots 0..11
#   pulse = neutral_us + direction * us_per_rad * angle, clamped to [min_us, max_us]
# Zero angle = assembly neutral pose.
# channel = slot index in the ros2can frame (= PCA9685 output).
# Saved by the NejiQuad GUI (ros2can-nejiquad). Restart ros2_control to apply.
joints:
"""


def _fmt(v: float) -> str:
    return str(int(v)) if float(v).is_integer() else f"{v:g}"


def dump_calibration(cal: Dict[str, JointCalibration]) -> str:
    """calibration.yaml の文字列(nejiquad_ros2 の手書きの形式に合わせて 1 関節 1 行)。"""
    validate_calibration(cal)
    width = max(len(j.name) for j in JOINTS) + 1
    lines = [_HEADER]
    for j in JOINTS:
        c = cal[j.name]
        lines.append(
            f"  {(j.name + ':').ljust(width)} {{channel: {c.channel}, "
            f"neutral_us: {_fmt(c.neutral_us)}, us_per_rad: {_fmt(c.us_per_rad)}, "
            f"direction: {c.direction}, min_us: {_fmt(c.min_us)}, max_us: {_fmt(c.max_us)}}}\n")
    return "".join(lines)


def save_calibration(path: str, cal: Dict[str, JointCalibration]) -> None:
    text = dump_calibration(cal)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)


# ---------------- フレーム ----------------

def build_tx(pulses_by_channel: List[int], mode: int) -> List[int]:
    """チャンネル順のパルス幅 12 個と mode から TX 24 スロットを作る。"""
    if mode not in (MODE_DISABLE, MODE_ENABLE):
        raise ValueError(f"mode は 0 か 1: {mode}")
    tx = [0] * SLOT_COUNT
    for ch in range(SERVO_COUNT):
        p = int(pulses_by_channel[ch]) if ch < len(pulses_by_channel) else 0
        # 0 は PWM 停止。それ以外は絶対範囲に丸める(ファームも丸めるが、二重に守る)
        tx[TX_SERVO_FIRST + ch] = 0 if p <= 0 else min(max(p, PULSE_ABS_MIN_US), PULSE_ABS_MAX_US)
    tx[TX_MODE] = mode
    return tx


# 「可動域制限を無視」のときの角度スライダーの範囲 [deg](DS3218 270°版の端まで)
UNLIMITED_DEG = 135.0


def pulses_from_angles(angles_deg: Dict[str, float],
                       cal: Dict[str, JointCalibration],
                       enforce_limits: bool = True) -> List[int]:
    """関節角度 [deg] → チャンネル順のパルス幅。

    enforce_limits=True: 角度は関節の可動範囲(URDF と同じ)、パルスは min_us/max_us に丸める。
    False: 可動域制限を無視する(サーボの絶対範囲 500〜2500us にだけ丸める)。
    """
    pulses = [0] * SERVO_COUNT
    for j in JOINTS:
        deg = angles_deg.get(j.name, 0.0)
        if enforce_limits:
            deg = min(max(deg, j.lower_deg), j.upper_deg)
        else:
            deg = min(max(deg, -UNLIMITED_DEG), UNLIMITED_DEG)
        c = cal[j.name]
        pulses[c.channel] = c.to_pulse(math.radians(deg), enforce_limits)
    return pulses


@dataclass
class Feedback:
    quat: Tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)
    rpy_deg: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    gyro: Tuple[float, float, float] = (0.0, 0.0, 0.0)   # rad/s
    accel: Tuple[float, float, float] = (0.0, 0.0, 0.0)  # m/s^2
    vservo: float = 0.0                                  # V
    flags: int = 0


def quat_to_rpy_deg(w: float, x: float, y: float, z: float) -> Tuple[float, float, float]:
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    s = max(-1.0, min(1.0, 2 * (w * y - z * x)))
    pitch = math.asin(s)
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return (math.degrees(roll), math.degrees(pitch), math.degrees(yaw))


def parse_feedback(rx: List[int]) -> Feedback:
    rx = list(rx) + [0] * max(0, SLOT_COUNT - len(rx))
    q = tuple(rx[RX_QUAT_W + i] * 1e-4 for i in range(4))
    return Feedback(
        quat=q,  # type: ignore[arg-type]
        rpy_deg=quat_to_rpy_deg(*q),
        gyro=tuple(rx[RX_GYRO_X + i] * 1e-3 for i in range(3)),  # type: ignore[arg-type]
        accel=tuple(rx[RX_ACCEL_X + i] * 1e-2 for i in range(3)),  # type: ignore[arg-type]
        vservo=rx[RX_VSERVO] * 1e-3,
        flags=rx[RX_FLAGS] & 0xFFFF,
    )


# ---------------- 実機なしの動作確認用 ----------------

@dataclass
class SimulatedMcu:
    """ファームの停止とラッチの決まりをまねる仮想マイコン(デバッグ用)。

    起動直後はラッチ、mode 0 で解除、cmd_timeout_sec 指令が無いとラッチ。
    姿勢は水平(単位クォータニオン)、重力 9.81 m/s^2 を返す。
    """
    cmd_timeout_sec: float = 0.5
    latched: bool = True
    mode: int = 0
    last_cmd: Optional[float] = None
    tx: List[int] = field(default_factory=lambda: [0] * SLOT_COUNT)

    def command(self, tx: List[int], now: float) -> None:
        self.tx = list(tx)
        self.mode = tx[TX_MODE] if len(tx) > TX_MODE else 0
        self.last_cmd = now
        if self.mode == MODE_DISABLE:
            self.latched = False

    def feedback(self, now: float) -> List[int]:
        if not self.latched and (self.last_cmd is None or now - self.last_cmd > self.cmd_timeout_sec):
            self.latched = True
        flags = 0
        if self.mode == MODE_ENABLE and not self.latched:
            flags |= FLAG_ENABLED
        if self.latched:
            flags |= FLAG_LATCHED
        rx = [0] * SLOT_COUNT
        rx[RX_QUAT_W] = 10000
        rx[RX_ACCEL_X + 2] = 981
        rx[RX_VSERVO] = 6000
        rx[RX_FLAGS] = flags
        return rx
