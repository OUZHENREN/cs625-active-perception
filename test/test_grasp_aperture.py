"""夹爪张开量 ↔ 扶手跨距 的自洽性（2026-12-19）。

所有者口径：工作点 **52 mm** 指令张开量，硬件上限 **60 mm**。
已知锚点：两个扶手内跨 **244.00 mm**（顶住内壁）、实测臂跨 **246.57 mm**（工作点）。
本测试锁住三件事：
① 线性映射 span = 244.0 + 1.285*(指令−50)；
② URDF 的手指关节行程与它一致（q(52)=3.285 mm/侧、q_max=8.425 mm/侧）；
③ 配置里不再出现过期的 19 kg / 30 mm 行程。
"""
from __future__ import annotations
import math
import re
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
SCENE = ROOT / "src" / "cs625_bringup" / "config" / "cs625_task_scene.yaml"
GRIPPER = ROOT / "src" / "cs625_ap_description" / "urdf" / "cs625_parallel_gripper.xacro"
BASELINE_MM = 240.0          # q = 0 时的闭合外跨


def _grasp() -> dict:
    data = yaml.safe_load(SCENE.read_text(encoding="utf-8"))
    return data["cs625_task_scene"]["ros__parameters"]["grasp"]


def test_mapping_matches_the_two_anchors():
    g = _grasp()
    inner = g["handle_inner_span_m"] * 1000.0
    arm = g["measured_arm_span_m"] * 1000.0
    per = g["span_per_command_mm"]
    assert abs(inner - 244.0) < 0.01
    assert abs(arm - 246.57) < 0.01
    assert abs(per - (arm - inner) / (g["command_width_mm"] - 50.0)) < 1e-6
    span_at = {float(k): float(v) for k, v in g["span_at_command_mm"].items()}
    for command, span in span_at.items():
        assert abs(inner + per * (command - 50.0) - span) < 0.02, (command, span)


def test_joint_travel_matches_the_hardware_limit():
    g = _grasp()
    inner = g["handle_inner_span_m"] * 1000.0
    per = g["span_per_command_mm"]
    span_at_52 = inner + per * (g["command_width_mm"] - 50.0)
    span_at_limit = inner + per * (g["command_limit_mm"] - 50.0)
    q_52 = (span_at_52 - BASELINE_MM) / 2.0 / 1000.0
    q_max = (span_at_limit - BASELINE_MM) / 2.0 / 1000.0
    limits = [float(v) for v in re.findall(r'upper="([\d.]+)" effort="300"', GRIPPER.read_text(encoding="utf-8"))]
    assert limits, "gripper xacro 里找不到 prismatic 关节上限"
    assert all(abs(v - q_max) < 1e-6 for v in limits), (limits, q_max)
    assert abs(q_52 - 0.003285) < 1e-5, q_52


def test_no_stale_travel_or_mass_in_grasp_block():
    text = SCENE.read_text(encoding="utf-8")
    assert 'upper="0.03"' not in GRIPPER.read_text(encoding="utf-8")
    assert "19 kg module" not in text
