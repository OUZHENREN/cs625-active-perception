"""夹爪跨距口径（2026-12-19 所有者定案）。

**跨距一律以 240 mm 为准**（两指外端间距；单指网格沿 Y 120 mm，两指相对即 2×120）。
此前配置里的 `measured_arm_span_m = 0.24657`（SolidWorks 臂面间距）**已作废**，
不得再出现在任何计算里。夹爪驱动指令（EFG80 52/60 mm）与臂跨没有已知换算，
只作驱动坐标记录。
"""
from __future__ import annotations
import re
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
SCENE = ROOT / "src" / "cs625_bringup" / "config" / "cs625_task_scene.yaml"
GRIPPER = ROOT / "src" / "cs625_ap_description" / "urdf" / "cs625_parallel_gripper.xacro"


def _grasp() -> dict:
    data = yaml.safe_load(SCENE.read_text(encoding="utf-8"))
    return data["cs625_task_scene"]["ros__parameters"]["grasp"]


def test_contact_faces_give_244_inner_span():
    g = _grasp()
    left, right = g["contact_face_x_m"]
    # 工件扶手内跨 = 244 mm；夹爪闭合 240 mm ⇒ 进槽 4 mm 间隙（每侧 2 mm）。
    assert abs((right - left) * 1000.0 - 244.0) < 0.01
    ranges = g["handle_x_ranges_m"]
    assert abs((ranges[1][1] - ranges[0][0]) * 1000.0 - 296.0) < 0.01  # 外跨 = 244 + 2×26


def test_reference_span_is_240():
    g = _grasp()
    assert abs(g["arm_span_closed_m"] - 0.240) < 1e-9
    assert abs(g["arm_span_contact_m"] - 0.292) < 1e-9
    assert abs(g["arm_travel_per_side_m"] - 0.026) < 1e-9
    assert abs(g["handle_inner_span_m"] - 0.244) < 1e-9


def test_deprecated_arm_span_is_archived_not_used():
    """过期值可出现在**归档文档**里，但不得再作为当前配置的输入。"""
    text = SCENE.read_text(encoding="utf-8")
    assert "measured_arm_span_m" not in text
    assert "246.57" not in text          # 当前配置里不许出现，只许在 docs/archive 里
    archive = (ROOT / "docs/archive/2026-12-19-stale-grasp-spans.md").read_text(encoding="utf-8")
    assert "246.57" in archive and "244.00" in archive


def test_driver_command_is_not_converted_to_span():
    g = _grasp()
    assert "span_per_command_mm" not in g
    assert "span_at_command_mm" not in g
    assert g["command_width_mm"] == 52.0 and g["command_limit_mm"] == 60.0


def test_joint_travel_is_the_owner_supplied_30mm_model():
    limits = [float(v) for v in re.findall(r'upper="([\d.]+)" effort="300"', GRIPPER.read_text(encoding="utf-8"))]
    assert limits and all(abs(v - 0.03) < 1e-9 for v in limits), limits
