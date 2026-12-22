"""粗观测阈值从宽（所有者 2026-12-15 定）。

粗观测只给精观测提供先验，不该卡在细节上；精观测保持严格（间隙每侧仅 2 mm）。
"""
from __future__ import annotations
import pathlib
import re

SRC = (pathlib.Path(__file__).resolve().parents[1] / "scripts" / "measure_object.py").read_text(encoding="utf-8")


def test_coarse_accepts_a_single_group():
    assert "need_groups = 1 if (coarse_stage or early_stopped) else args.groups" in SRC
    assert "need_cluster = 1 if (coarse_stage or early_stopped) else 2" in SRC


def test_coarse_coverage_and_spread_are_relaxed():
    assert "min_coverage = 0.50 if coarse_stage" in SRC
    assert "max_translation = 40.0 if coarse_stage" in SRC
    assert "max_rotation = 40.0 if coarse_stage" in SRC


def test_fine_stage_thresholds_stay_strict():
    assert "MAX_TRANSLATION_MM" in SRC and "MAX_ROTATION_DEG" in SRC
    assert "MIN_COVERAGE_FLOOR" in SRC
    # 精观测不得继承粗观测的宽松值
    assert not re.search(r"min_coverage = 0\.50 if not coarse_stage", SRC)
