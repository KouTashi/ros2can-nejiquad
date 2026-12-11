from __future__ import annotations

from ros2can.device_profiles import BUILTIN_PROFILES, SLOT_COUNT


def test_var_profile_matches_firmware_slot_layout():
    """BOARD_VARのスロット位置(ファームのpin_ctrl_task.cpp BOARD_VAR節)と一致すること。"""
    profile = BUILTIN_PROFILES["xiao_var_can_host"]
    assert profile.node_count == 4
    assert profile.slots_per_node == 5

    tx = {ch.index: ch.label for ch in profile.tx}
    rx = {ch.index: ch.label for ch in profile.rx}
    # 24スロットを重複・欠けなく使う
    assert sorted(ch.index for ch in profile.tx) == list(range(SLOT_COUNT))
    assert sorted(ch.index for ch in profile.rx) == list(range(SLOT_COUNT))

    for node in range(4):
        base = node * 5
        prefix = f"N{node + 1}"
        assert tx[base + 3] == f"{prefix} MD1"
        assert [rx[base + i] for i in range(5)] == [
            f"{prefix} {name}" for name in ("SW1", "SW2", "SW3", "ENC1", "ENC2")]


def test_nejiquad_profile_matches_slot_layout():
    """NejiQuadのスロット表(nejiquad_ros2 docs/ros2can_slots.md)と一致すること。"""
    profile = BUILTIN_PROFILES["nejiquad_stm32c5"]
    assert sorted(ch.index for ch in profile.tx) == list(range(SLOT_COUNT))
    assert sorted(ch.index for ch in profile.rx) == list(range(SLOT_COUNT))

    tx = {ch.index: ch for ch in profile.tx}
    rx = {ch.index: ch for ch in profile.rx}
    assert tx[0].label == "FL hip_roll"
    assert tx[11].label == "RR knee"
    assert all(tx[i].unit == "us" and tx[i].min == 0 and tx[i].max == 2500 for i in range(12))
    assert tx[12].label == "モード"
    assert dict(tx[12].options)[0] == "脱力"

    assert [rx[i].label for i in range(4)] == ["quat w", "quat x", "quat y", "quat z"]
    assert rx[4].label == "gyro x" and rx[7].label == "accel x"
    assert rx[10].label == "サーボ電源" and rx[11].label == "flags"
