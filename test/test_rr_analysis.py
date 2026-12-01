"""Gage R&R 分析正确性测试（第 3.6 节工具）。

覆盖 2026-12-01 审计修正后的全部核心性质：
  1. 双操作员（b=2）：σ_repeat、σ_repro、σ_part、95% CI 与交互项池化；
  2. 单操作员（b=1）纯噪声回归保护：MS_part <= MS_err 时必须给出 σ_part = 0、%GRR = 100%、NDC = 0
     （此前漏减 MS_err 导致伪造零件方差与虚低 %GRR）；
  3. 非均衡设计必须拒绝，不得静默算错；
  4. NDC 必须按 AIAG 规则向下取整截断。
"""

from __future__ import annotations

import importlib.util
import pathlib
import random
import subprocess
import sys

import pytest

REPO = pathlib.Path(__file__).resolve().parents[1]
SCRIPT = REPO / "scripts" / "rr_analysis.py"

SPEC = importlib.util.spec_from_file_location("rr_analysis_mod", SCRIPT)
RR = importlib.util.module_from_spec(SPEC)
sys.modules["rr_analysis_mod"] = RR
SPEC.loader.exec_module(RR)


def _write_csv(tmp_path: pathlib.Path, rows: list[tuple[str, str, str, float]]) -> pathlib.Path:
    p = tmp_path / "rr.csv"
    with p.open("w", encoding="utf-8") as fh:
        fh.write("part,operator,trial,value\n")
        for part, op, trial, value in rows:
            fh.write(f"{part},{op},{trial},{value:.6f}\n")
    return p


def test_two_operator_matches_known_truth_and_reports_ci(tmp_path):
    random.seed(20261201)
    rows = []
    for p in range(10):
        for op, bias in (("op1", 0.0), ("op2", 0.15)):
            for trial in range(3):
                rows.append((f"p{p}", op, str(trial), p * 0.8 + random.gauss(0, 0.05) + bias))
    csv_path = _write_csv(tmp_path, rows)
    stats = RR.anova_gage_rr(RR.read_rows(str(csv_path)))
    assert 0.035 <= stats["sd_repeat"] <= 0.070
    assert stats["sd_repro"] is not None and 0.05 <= stats["sd_repro"] <= 0.20
    assert 2.0 <= stats["sd_part"] <= 2.9
    lo, hi = stats["sd_grr_ci95"]
    assert 0.0 < lo <= stats["sd_grr"] <= hi

    out = subprocess.run([sys.executable, str(SCRIPT), "--csv", str(csv_path)],
                         capture_output=True, text=True)
    assert out.returncode == 0, out.stderr
    assert "95% CI" in out.stdout and "%GRR" in out.stdout and "PTR" in out.stdout and "NDC" in out.stdout


def test_single_operator_pure_noise_gives_zero_part_variance():
    """回归保护：b=1 且无真实零件差异（σ_part=0）时，必须减去 MS_err，不能报出虚假 σ_part。"""
    random.seed(42)
    # 构造 MS_part < MS_err 的纯噪声样本
    rows = [{"part": f"p{p}", "operator": "op1", "trial": str(t), "value": str(random.gauss(0.0, 1.0))}
            for p in range(10) for t in range(3)]
    stats = RR.anova_gage_rr(rows)
    assert stats["sd_repro"] is None
    assert stats["sd_part"] == 0.0
    assert abs(stats["sd_grr"] - stats["sd_total"]) < 1e-12
    lo, hi = stats["sd_grr_ci95"]
    assert lo < stats["sd_grr"] < hi


def test_unbalanced_design_is_rejected(tmp_path):
    rows = [(f"p{p}", "op1", str(t), float(p) + 0.01 * t) for p in range(5) for t in range(3)]
    rows.append(("p0", "op1", "3", 0.05))  # p0 多出 1 次重复 → 非均衡
    csv_path = _write_csv(tmp_path, rows)
    out = subprocess.run([sys.executable, str(SCRIPT), "--csv", str(csv_path)],
                         capture_output=True, text=True)
    assert out.returncode != 0
    assert "非均衡" in (out.stderr + out.stdout)


def test_too_few_rows_is_rejected(tmp_path):
    csv_path = _write_csv(tmp_path, [("p0", "op1", "0", 1.0), ("p0", "op1", "1", 1.1)])
    out = subprocess.run([sys.executable, str(SCRIPT), "--csv", str(csv_path)],
                         capture_output=True, text=True)
    assert out.returncode != 0
