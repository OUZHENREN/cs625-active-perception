"""绝对力矩上限按负载工况分档（单一来源：config/tasks/common.yaml:safety_limits）。

空载 30 N·m（2026-12-29 所有者批准由 25 上调：远伸展 R=1.08–1.15 m 准静态向上回撤需 25.1–25.2）；
带件 45 N·m（2026-12-18 所有者批准；机器人自身保护 46）。
"""
from __future__ import annotations
import re
import sys
from pathlib import Path
import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "scripts"))
import execute_assembly_chunks as ex  # noqa: E402
import safety_limits as sl  # noqa: E402


def test_empty_profile_is_30():
    assert ex.effort_absolute_cap("empty") == 30.0


def test_workpiece_profile_is_45():
    assert ex.effort_absolute_cap("workpiece") == 45.0


def test_single_source_matches_common_yaml_and_cpp():
    """Python 执行器、safety_limits 与 C++17 admittance_math.hpp 必须与 common.yaml 一致。"""
    cm = yaml.safe_load((REPO / "config" / "tasks" / "common.yaml").read_text(encoding="utf-8"))
    sec = cm["safety_limits"]
    empty_yaml = float(sec["effort_cap_empty_nm"])
    loaded_yaml = float(sec["effort_cap_workpiece_nm"])
    assert (empty_yaml, loaded_yaml) == (30.0, 45.0)
    assert sl.load_effort_limits() == (empty_yaml, loaded_yaml)
    assert ex.effort_absolute_cap("empty") == empty_yaml
    assert ex.effort_absolute_cap("workpiece") == loaded_yaml
    hpp = (REPO / "src" / "cs625_motion_adapter" / "include" / "cs625_motion_adapter" / "admittance_math.hpp").read_text(encoding="utf-8")
    m_e = re.search(r"total_effort_empty_limit\s*=\s*([0-9.]+)", hpp)
    m_l = re.search(r"total_effort_loaded_limit\s*=\s*([0-9.]+)", hpp)
    assert m_e and float(m_e.group(1)) == empty_yaml
    assert m_l and float(m_l.group(1)) == loaded_yaml


def test_unknown_profile_falls_back_to_strict_empty():
    assert ex.effort_absolute_cap("") == 30.0
    assert ex.effort_absolute_cap("whatever") == 30.0


def test_profile_is_case_insensitive():
    assert ex.effort_absolute_cap("WorkPiece") == 45.0


def test_ceiling_still_takes_the_stricter_one():
    """相对阈值不能屏蔽绝对红线：两者同时开启取较严者。"""
    assert ex.compute_effort_ceiling(30.0, 0.0, 25.0) == 30.0
    assert ex.compute_effort_ceiling(30.0, 2.0, 25.0) == 27.0
    assert ex.compute_effort_ceiling(0.0, 0.0, 25.0) is None


def test_parse_args_resolves_none_to_a_number(monkeypatch):
    """回归防线（2026-12-15 事故）：--max-effort 默认 None 必须在解析阶段落成数值，
    否则执行循环里的 `if max_effort > 0` 会抛 TypeError，轨迹跑到第一段就崩停。

    2026-12-18：不给 --payload-profile 时改为**按控制器实际负载自动判定**，
    所以这里必须把判定固定住，否则测试结果取决于当时机器人挂着什么。"""
    monkeypatch.setattr(ex, "detect_payload_profile", lambda: "empty")
    a_empty = ex.parse_args(["/tmp/plan.json"])
    a_part = ex.parse_args(["/tmp/plan.json", "--payload-profile", "workpiece"])
    a_explicit = ex.parse_args(["/tmp/plan.json", "--max-effort", "12.0",
                                "--payload-profile", "workpiece"])
    assert a_empty.max_effort == 30.0
    assert a_part.max_effort == 45.0
    assert a_explicit.max_effort == 12.0
    assert all(isinstance(x.max_effort, float) for x in (a_empty, a_part, a_explicit))


def test_auto_detect_follows_the_controller_payload(monkeypatch):
    """带件时自动用 45 N·m，显式指定 empty 时使用 common.yaml 空载上限 30 N·m。"""
    monkeypatch.setattr(ex, "detect_payload_profile", lambda: "workpiece")
    assert ex.parse_args(["/tmp/plan.json"]).max_effort == 45.0
    # 显式指定时不被自动判定覆盖
    monkeypatch.setattr(ex, "detect_payload_profile", lambda: "workpiece")
    assert ex.parse_args(["/tmp/plan.json", "--payload-profile", "empty"]).max_effort == 30.0
