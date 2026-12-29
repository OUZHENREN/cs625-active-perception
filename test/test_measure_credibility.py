"""离线测试：可信组判定与"缺一轴"显式理由（2026-11-19）。

2026-11-18 精观测失败时，质量门只打印"可信组只有 0 组，其余 3 组退化"，
把"只有两个面、沿对象轴无观测约束"说成了泛泛的"退化"。
现在这类组有独立理由，且不再被当成可信位姿。
"""

from __future__ import annotations

import importlib.util
import pathlib

ROOT = pathlib.Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("measure_object", ROOT / "scripts" / "measure_object.py")
measure = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(measure)


def test_a_two_plane_group_is_not_credible():
    row = {"pose_valid": True, "symmetry_check": {"valid": True, "handle_score": 0.9},
           "unconstrained_axis_obj": 0}
    assert measure.row_is_credible(row, coarse_stage=False) is False
    reason = measure.row_degenerate_reason(row)
    assert "缺一轴" in reason and "0" in reason


def test_aggregate_template_pose_returns_3d_median_without_type_error():
    rows = [
        {"pose_base": {"translation": [1.250, 0.145, 0.440], "quaternion": [0.0, 0.0, 0.0, 1.0]}},
        {"pose_base": {"translation": [1.255, 0.146, 0.443], "quaternion": [0.0, 0.0, 0.01, 0.99995]}},
        {"pose_base": {"translation": [1.260, 0.147, 0.445], "quaternion": [0.0, 0.0, 0.02, 0.9998]}},
    ]
    agg = measure.aggregate_template_pose(rows)
    assert agg["translation"] == [1.255, 0.146, 0.443]
    assert len(agg["quaternion"]) == 4
    assert len(agg["per_group_translation"]) == 3


def test_a_three_plane_group_is_credible():
    row = {"pose_valid": True, "symmetry_check": {"valid": True, "handle_score": 0.88}}
    assert measure.row_is_credible(row, coarse_stage=False) is True


def test_low_handle_is_reported_as_symmetry_not_generic():
    row = {"pose_valid": True, "symmetry_check": {"valid": False, "handle_score": 0.18}}
    reason = measure.row_degenerate_reason(row)
    assert "对称性" in reason and "0.18" in reason


def test_coarse_stage_only_checks_fitness():
    row = {"pose_fitness": 0.97, "unconstrained_axis_obj": 0,
           "symmetry_check": {"valid": False}}
    assert measure.row_is_credible(row, coarse_stage=True) is True
    assert measure.row_is_credible({"pose_fitness": 0.5}, coarse_stage=True) is False


def test_workpiece_wooden_table_fence_rejects_slot_table_false_match():
    """2026-12-28 192034 regression: wrist workpiece coarse must reject matches on the metal slot table."""
    slot_table_fp = {
        "pose_fitness": 0.954,
        "pose_valid": True,
        "symmetry_check": {"valid": True, "handle_score": 0.85},
        "pose_base": {"centre_mm": [1047.8, 207.7, -15.2]},
    }
    assert measure.row_is_credible(slot_table_fp, coarse_stage=True, preset="workpiece") is False
    assert measure.row_is_credible(slot_table_fp, coarse_stage=False, preset="workpiece") is False
    assert "木桌" in measure.row_degenerate_reason(slot_table_fp, preset="workpiece")
    # Valid wooden-table workpiece passes
    good_wp = {
        "pose_fitness": 0.96,
        "pose_valid": True,
        "symmetry_check": {"valid": True, "handle_score": 0.85},
        "pose_base": {"centre_mm": [182.2, 792.9, 137.9]},
    }
    assert measure.row_is_credible(good_wp, coarse_stage=True, preset="workpiece") is True
    assert measure.row_is_credible(good_wp, coarse_stage=False, preset="workpiece") is True
    # Slot preset at Y=207.7 mm is NOT restricted by wooden-table fence
    assert measure.row_is_credible(slot_table_fp, coarse_stage=True, preset="slot") is True
