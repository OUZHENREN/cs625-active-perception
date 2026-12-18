"""仿真力/力矩观测器的纯几何部分（2026-12-18）。

背景：仿真机械臂走**位置接口**，gz 的 joint effort 会在限额处被截断（实测腕 1/2
恰好 −100.00），不能用来判 Σ|τ|。于是改用「质量 + CoG + FK」自己算重力，
本测试锁住这套几何：力必须等于总重量，力矩必须是 Σ r×mg。
"""
from __future__ import annotations
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import sim_torque_observer_check as chk  # noqa: E402


def test_parse_links_reads_mass_and_cog(tmp_path):
    model = tmp_path / "m.urdf"
    model.write_text(
        '<robot name="t">'
        '<link name="ft_sensor"><inertial><origin rpy="0 0 0" xyz="0 0 -0.017"/>'
        '<mass value="0.36"/><inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/>'
        '</inertial></link>'
        '<link name="nolink"><visual/></link>'
        '</robot>', encoding="utf-8")
    links = chk.parse_links(model)
    assert links["ft_sensor"]["mass"] == 0.36
    assert links["ft_sensor"]["cog"] == [0.0, 0.0, -0.017]
    assert "nolink" not in links          # 没有质量的不算


def test_predicted_force_equals_total_weight():
    links = {"ft_sensor": {"mass": 1.0, "cog": [0, 0, 0]},
             "tool0": {"mass": 2.0, "cog": [0, 0, 0]}}
    poses = {"ft_sensor": ([0, 0, 0], [0, 0, 0, 1]),
             "tool0": ([0, 0, 0], [0, 0, 0, 1])}
    force, _ = chk.predicted_wrench(links, poses)
    assert abs(force[2] + 3.0 * chk.G) < 1e-6      # 竖直向下 = 负 z
    assert abs(force[0]) < 1e-9 and abs(force[1]) < 1e-9


def test_predicted_moment_is_r_cross_w():
    # 1 kg 在 ft_sensor 正前方 0.1 m（+x），重力沿 −z → r×F = (0, +0.981, 0) N·m
    links = {"ft_sensor": {"mass": 0.0, "cog": [0, 0, 0]},
             "tool0": {"mass": 1.0, "cog": [0, 0, 0]}}
    poses = {"ft_sensor": ([0, 0, 0], [0, 0, 0, 1]),
             "tool0": ([0.1, 0, 0], [0, 0, 0, 1])}
    _, moment = chk.predicted_wrench(links, poses)
    assert abs(moment[1] - 1.0 * chk.G * 0.1) < 1e-6
    assert abs(moment[0]) < 1e-9 and abs(moment[2]) < 1e-9


def test_unknown_frame_raises():
    with pytest.raises(KeyError):
        chk.predicted_wrench({}, {}, frame="ft_sensor")
