"""插入前姿态前验与纠正（2026-12-18 所有者要求：插入前必须前验姿态，以 −10° 为准）。

真机实测：指令 9.98°，实际只有 8.4°（16.26 kg / 270 mm 力臂下伺服下垂 1.6°）。
1.6° 在 220 mm 行程上放大成 ~6 mm 横向偏差，正好是槽口单边间隙 → 中途卡住。
本文件只验证纯几何（不含 ROS）。
"""
from __future__ import annotations
import math
import sys
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation as R

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import run_pick_and_place as rp  # noqa: E402

VERTICAL = R.from_euler("x", math.pi)          # 工具 z 轴朝世界 −Z


def test_vertical_tool_reads_zero_tilt():
    assert abs(rp.tilt_deg(VERTICAL.as_quat()) - 0.0) < 1e-6


def test_config_insert_pose_reads_ten_degrees():
    """配置里的插入姿态必须读成 ~10°（所有者：以 −10° 为准）。"""
    cfg = yaml.safe_load((ROOT / "config" / "tasks" / "common.yaml").read_text())
    assert abs(rp.tilt_deg(cfg["insert_q"]) - 10.0) < 0.1
    assert abs(rp.tilt_deg(cfg["straighten_q"]) - 0.32) < 0.2


def test_a_1p6_degree_sag_shows_up_as_8p4():
    desired = R.from_euler("y", math.radians(-10.0)) * VERTICAL
    sag = R.from_euler("y", math.radians(1.6))      # 世界系下垂 1.6°
    achieved = sag * desired
    assert abs(rp.tilt_deg(desired.as_quat()) - 10.0) < 1e-6
    assert abs(rp.tilt_deg(achieved.as_quat()) - 8.4) < 1e-6


def test_correction_compensates_the_sag():
    desired = R.from_euler("y", math.radians(-10.0)) * VERTICAL
    sag = R.from_euler("y", math.radians(1.6))
    achieved = sag * desired
    fixed = rp.corrected_quat(desired.as_quat(), achieved.as_quat())
    after = sag * R.from_quat(fixed)                # 同一份下垂再执行一次
    residual = (after * desired.inv()).magnitude() * 180.0 / math.pi
    assert residual < 1e-6, f"残差 {residual}° 应≈0"


def test_correction_is_noop_when_already_correct():
    desired = (R.from_euler("y", math.radians(-10.0)) * VERTICAL).as_quat()
    assert np.allclose(np.array(rp.corrected_quat(desired, desired)), np.array(desired), atol=1e-9)
