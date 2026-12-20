"""抓取位姿"单一权威"守卫（所有者 2026-12-19 定：定义唯一与改干净）。

背景：`config/tasks/common.yaml` 里 `grasp`/`grasp_q`（世界系）与 `grasp_in_workpiece_frame`
（工件系）描述的是同一个抓取。曾出现只改 `grasp_q`、没同步 `grasp_in_workpiece_frame`，
导致运行时（有测量文件时用后者）与 config 姿态差 120.3°、改了不生效。

本测试把两者锁死：`grasp`/`grasp_q` 必须能由 `workpiece_reference × grasp_in_workpiece_frame`
精确复现；改任一处不同步另一处就会 FAIL。同时锁住"从上方往下"（工具 +Z 朝下）。
"""

from __future__ import annotations

import pathlib

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

REPO = pathlib.Path(__file__).resolve().parents[1]
COMMON = REPO / "config" / "tasks" / "common.yaml"


def _cfg() -> dict:
    return yaml.safe_load(COMMON.read_text(encoding="utf-8"))


def test_grasp_position_matches_workpiece_frame():
    cfg = _cfg()
    wp = cfg["workpiece_reference"]
    rot = Rotation.from_quat(wp["quat"])
    derived = rot.apply(np.asarray(cfg["grasp_in_workpiece_frame"]["translation"], float)) \
        + np.asarray(wp["xyz"], float)
    assert np.allclose(derived, np.asarray(cfg["grasp"], float), atol=2e-4), (
        f"grasp={cfg['grasp']} != T_wp @ grasp_in_workpiece_frame.translation={derived}")


def test_grasp_orientation_matches_workpiece_frame():
    cfg = _cfg()
    wp = cfg["workpiece_reference"]
    rot_wp = Rotation.from_quat(wp["quat"])
    derived = rot_wp * Rotation.from_quat(cfg["grasp_in_workpiece_frame"]["quaternion"])
    angle = (derived.inv() * Rotation.from_quat(cfg["grasp_q"])).magnitude()
    assert angle < 5e-3, (  # <0.29°，容忍 6 位小数的分量级舍入
        f"grasp_q 与 T_wp @ grasp_in_workpiece_frame 相差 {np.degrees(angle):.3f}°；"
        "改一处必须同步另一处（禁止多套定义并存）")


def test_grasp_is_from_above_tool_z_points_down():
    """所有者口径：从上方往下进入 → 抓取时工具 +Z 应≈世界 −Z。"""
    cfg = _cfg()
    tool_z = Rotation.from_quat(cfg["grasp_q"]).as_matrix()[:, 2]
    assert tool_z[2] < -0.9, f"工具 +Z={np.round(tool_z,3)} 不是朝下，与'从上方往下'口径不符"
