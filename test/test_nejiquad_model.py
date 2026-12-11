"""nejiquad_model.py(関節・キャリブレーション・スロット)のテスト。"""

from __future__ import annotations

import math

import pytest

from ros2can import nejiquad_model as m


def test_joint_table_matches_slot_layout() -> None:
    assert len(m.JOINTS) == m.SERVO_COUNT == 12
    cal = m.default_calibration()
    assert sorted(c.channel for c in cal.values()) == list(range(12))
    # 右脚は向きを反転するのが既定(nejiquad_bringup の calibration.yaml と同じ)
    assert cal["fr_knee_joint"].direction == -1
    assert cal["fl_knee_joint"].direction == 1


def test_to_pulse_clamps_and_inverts() -> None:
    c = m.JointCalibration(channel=0, neutral_us=1500, us_per_rad=400, direction=-1,
                           min_us=1000, max_us=2000)
    assert c.to_pulse(0.0) == 1500
    assert c.to_pulse(0.5) == 1300
    assert c.to_pulse(10.0) == 1000
    assert c.to_pulse(float("nan")) == 0
    assert math.isclose(c.to_angle(1300), 0.5)


def test_pulses_from_angles_clamps_to_joint_limits() -> None:
    cal = m.default_calibration()
    pulses = m.pulses_from_angles({"fl_hip_roll_joint": 90.0}, cal)
    expected = cal["fl_hip_roll_joint"].to_pulse(math.radians(25.0))
    assert pulses[0] == expected
    assert pulses[1] == 1500


def test_build_tx() -> None:
    tx = m.build_tx([1500] * 11 + [3000], m.MODE_ENABLE)
    assert len(tx) == 24
    assert tx[11] == m.PULSE_ABS_MAX_US
    assert tx[12] == 1
    assert m.build_tx([0] * 12, m.MODE_DISABLE)[:13] == [0] * 13
    with pytest.raises(ValueError):
        m.build_tx([0] * 12, 2)


@pytest.mark.parametrize("field,value", [
    ("us_per_rad", -424.4),
    ("us_per_rad", 0.0),
    ("neutral_us", 3000.0),
    ("min_us", 2100.0),
    ("direction", 2),
    ("channel", 12),
])
def test_validate_rejects_bad_values(field: str, value) -> None:
    cal = m.default_calibration()
    setattr(cal["fl_knee_joint"], field, value)
    with pytest.raises(m.CalibrationError):
        m.validate_calibration(cal)


def test_validate_rejects_duplicate_channel() -> None:
    cal = m.default_calibration()
    cal["fl_knee_joint"].channel = 0
    with pytest.raises(m.CalibrationError):
        m.validate_calibration(cal)


def test_save_and_load_roundtrip(tmp_path) -> None:
    cal = m.default_calibration()
    cal["rr_knee_joint"].neutral_us = 1523
    cal["fl_hip_roll_joint"].us_per_rad = 410.5
    path = tmp_path / "calibration.yaml"
    m.save_calibration(str(path), cal)
    loaded = m.load_calibration(str(path))
    assert loaded == cal
    assert "rr_knee_joint:" in path.read_text(encoding="utf-8")


def test_load_nejiquad_ros2_format(tmp_path) -> None:
    # nejiquad_ros2 の calibration.yaml(手書き)と同じ形式が読めること
    path = tmp_path / "c.yaml"
    path.write_text(
        "# comment\njoints:\n"
        "  fl_hip_roll_joint:  {channel: 0,  neutral_us: 1510, us_per_rad: 424.4, "
        "direction: 1,  min_us: 1000, max_us: 2000}\n", encoding="utf-8")
    cal = m.load_calibration(str(path))
    assert cal["fl_hip_roll_joint"].neutral_us == 1510
    assert cal["fr_knee_joint"].direction == -1  # 書いていない関節は既定値


def test_parse_feedback() -> None:
    rx = [0] * 24
    rx[0] = 10000
    rx[4] = 1000
    rx[9] = 981
    rx[10] = 6200
    rx[11] = m.FLAG_ENABLED | m.FLAG_PCA_ERROR
    fb = m.parse_feedback(rx)
    assert fb.rpy_deg == (0.0, 0.0, 0.0)
    assert fb.gyro[0] == pytest.approx(1.0)
    assert fb.accel[2] == pytest.approx(9.81)
    assert fb.vservo == pytest.approx(6.2)
    assert fb.flags & m.FLAG_PCA_ERROR


def test_quat_to_rpy() -> None:
    a = math.radians(30)
    r, p, y = m.quat_to_rpy_deg(math.cos(a / 2), math.sin(a / 2), 0, 0)
    assert r == pytest.approx(30)
    assert p == pytest.approx(0, abs=1e-9)


def test_simulated_mcu_latches_like_firmware() -> None:
    mcu = m.SimulatedMcu()
    assert mcu.feedback(0.0)[m.RX_FLAGS] & m.FLAG_LATCHED  # 起動直後はラッチ
    mcu.command(m.build_tx([1500] * 12, m.MODE_ENABLE), 0.0)
    assert mcu.feedback(0.1)[m.RX_FLAGS] & m.FLAG_LATCHED  # mode 1 だけでは解除しない
    mcu.command(m.build_tx([0] * 12, m.MODE_DISABLE), 0.2)
    mcu.command(m.build_tx([1500] * 12, m.MODE_ENABLE), 0.3)
    assert mcu.feedback(0.4)[m.RX_FLAGS] == m.FLAG_ENABLED
    assert mcu.feedback(1.0)[m.RX_FLAGS] & m.FLAG_LATCHED  # 途絶でラッチ
    mcu.command(m.build_tx([1500] * 12, m.MODE_ENABLE), 1.1)
    assert mcu.feedback(1.2)[m.RX_FLAGS] & m.FLAG_LATCHED  # 通信が戻っても動かない


def test_ignore_limits() -> None:
    cal = m.default_calibration()
    limited = m.pulses_from_angles({"fl_knee_joint": 90.0}, cal)
    free = m.pulses_from_angles({"fl_knee_joint": 90.0}, cal, enforce_limits=False)
    assert limited[2] == cal["fl_knee_joint"].to_pulse(math.radians(45.0))  # 可動範囲に丸める
    assert free[2] == round(1500 + 424.4 * math.radians(90))
    # 制限を無視してもサーボの絶対範囲は超えない
    assert m.pulses_from_angles({"fl_knee_joint": 1000.0}, cal, False)[2] <= m.PULSE_ABS_MAX_US
