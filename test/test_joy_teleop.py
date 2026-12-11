"""joy_teleop.py のテスト。"""

from __future__ import annotations

import math

import pytest

from ros2can.joy_teleop import JoyTeleop, TeleopLimits, rpy_deg_to_quat

AX = [0.0] * 8
BT = [0] * 11


def joy(axes=None, buttons=None):
    a = list(AX)
    b = list(BT)
    for i, v in (axes or {}).items():
        a[i] = v
    for i in buttons or []:
        b[i] = 1
    return a, b


def test_no_deadman_no_motion() -> None:
    t = JoyTeleop()
    t.on_joy(*joy({1: 1.0}), now=0.0)
    out = t.update(0.0)
    assert not out.publish and out.command.is_zero()


def test_walk_with_lb_then_zero_once_on_release() -> None:
    t = JoyTeleop()
    t.on_joy(*joy({1: 1.0, 3: -1.0}, [4]), now=0.0)
    out = t.update(0.0)
    assert out.publish and out.active == "walk"
    assert out.command.linear_x == pytest.approx(0.15)
    assert out.command.angular_z == pytest.approx(-0.8)
    t.on_joy(*joy({1: 1.0}), now=0.1)
    out = t.update(0.1)
    assert out.publish and out.command.is_zero()  # 離した直後に 0 を 1 回
    assert not t.update(0.15).publish


def test_pose_with_rb() -> None:
    t = JoyTeleop()
    t.on_joy(*joy({0: -1.0, 4: 1.0}, [5]), now=0.0)
    c = t.update(0.0).command
    assert c.roll_deg == pytest.approx(15.0)  # 右へ倒す = 右に傾く = ロール +
    t.on_joy(*joy({1: 1.0}, [5]), now=0.1)
    assert t.update(0.1).command.pitch_deg == pytest.approx(15.0)  # 前へ倒す = 頭を下げる
    t.on_joy(*joy({0: -1.0, 4: 1.0}, [5]), now=0.2)
    c = t.update(0.2).command
    assert c.height == pytest.approx(0.03)
    assert c.linear_x == 0.0


def test_joy_timeout_stops() -> None:
    t = JoyTeleop()
    t.on_joy(*joy({1: 1.0}, [4]), now=0.0)
    assert t.update(0.0).publish
    out = t.update(1.0)  # joy が来なくなった
    assert out.publish and out.command.is_zero()
    assert not t.update(1.1).publish


def test_deadzone() -> None:
    t = JoyTeleop()
    t.on_joy(*joy({1: 0.05}, [4]), now=0.0)
    assert t.update(0.0).command.linear_x == 0.0


def test_estop_edge() -> None:
    t = JoyTeleop()
    t.on_joy(*joy(buttons=[1]), now=0.0)
    assert t.update(0.0).estop
    assert not t.update(0.05).estop  # 押しっぱなしでも 1 回だけ


def test_limits_validate() -> None:
    with pytest.raises(ValueError):
        TeleopLimits(max_linear=-0.1).validate()
    with pytest.raises(ValueError):
        TeleopLimits(max_height=float("nan")).validate()


def test_rpy_to_quat() -> None:
    x, y, z, w = rpy_deg_to_quat(0, 0, 90)
    assert z == pytest.approx(math.sqrt(0.5))
    assert w == pytest.approx(math.sqrt(0.5))
