"""绝对力矩上限按负载工况分档（2026-12-15 所有者批准 C 方案）。

空载 25 N·m；带件 30 N·m —— 16.26 kg 工件吊在伸出工具上时静态 Σ|effort|≈25，
原 25 的上限会让"一动就触发"（J4 转动实测被拒）。
"""
from __future__ import annotations
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import execute_assembly_chunks as ex  # noqa: E402


def test_empty_profile_is_25():
    assert ex.effort_absolute_cap("empty") == 25.0


def test_workpiece_profile_is_30():
    assert ex.effort_absolute_cap("workpiece") == 30.0


def test_unknown_profile_falls_back_to_strict_empty():
    assert ex.effort_absolute_cap("") == 25.0
    assert ex.effort_absolute_cap("whatever") == 25.0


def test_profile_is_case_insensitive():
    assert ex.effort_absolute_cap("WorkPiece") == 30.0


def test_ceiling_still_takes_the_stricter_one():
    """相对阈值不能屏蔽绝对红线：两者同时开启取较严者。"""
    assert ex.compute_effort_ceiling(30.0, 0.0, 25.0) == 30.0
    assert ex.compute_effort_ceiling(30.0, 2.0, 25.0) == 27.0
    assert ex.compute_effort_ceiling(0.0, 0.0, 25.0) is None
