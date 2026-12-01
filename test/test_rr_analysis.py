"""Gage R&R 分析的正确性（第 3.6 节工具）。

背景：2026-12-01 首次实现时把组内平方和误乘了 n_rep，导致重复性高估 √n_rep 倍；
本测试用**已知真值**的合成数据钉死这个错误不再复现。
"""

from __future__ import annotations

import pathlib
import random
import subprocess
import sys

import pytest

REPO = pathlib.Path(__file__).resolve().parents[1]
SCRIPT = REPO / "scripts" / "rr_analysis.py"


def _run(rows: list[tuple[str, str, str, float]]) -> str:
    tmp = pathlib.Path("/tmp") / "rr_smoke.csv"
    with tmp.open("w", encoding="utf-8") as fh:
        fh.write("part,operator,trial,value\n")
        for part, op, trial, value in rows:
            fh.write(f"{part},{op},{trial},{value:.6f}\n")
    out = subprocess.run([sys.executable, str(SCRIPT), "--csv", str(tmp)],
                         capture_output=True, text=True)
    assert out.returncode == 0, out.stderr
    return out.stdout


def test_repeatability_matches_known_truth():
    """合成数据：组内 σ=0.05、两个 operator 之间偏移 0.02 → σ_repeat ≈ 0.05。"""
    random.seed(20261201)
    rows = []
    for p in range(10):
        for op, bias in (("op1", 0.0), ("op2", 0.02)):
            for trial in range(3):
                rows.append((f"p{p}", op, str(trial), p * 0.8 + random.gauss(0, 0.05) + bias))
    text = _run(rows)
    import re
    match = re.search(r"重复性\s+σ_repeat\s*=\s*([0-9.]+)", text)
    assert match, text
    sigma = float(match.group(1))
    assert 0.035 <= sigma <= 0.075, (
        f"σ_repeat 估出 {sigma:.4f}，真值 0.05。若明显偏大，说明组内平方和又乘了 n_rep"
    )


def test_percent_grr_and_ndc_reported():
    random.seed(7)
    rows = [(f"p{p}", "op1", str(t), p * 0.8 + random.gauss(0, 0.05))
            for p in range(10) for t in range(3)]
    text = _run(rows)
    assert "%GRR" in text and "NDC" in text and "PTR" in text
    assert "可接受" in text or "不可接受" in text


def test_too_few_rows_is_rejected():
    tmp = pathlib.Path("/tmp") / "rr_few.csv"
    tmp.write_text("part,operator,trial,value\np0,op1,0,1.0\np0,op1,1,1.1\n")
    out = subprocess.run([sys.executable, str(SCRIPT), "--csv", str(tmp)],
                         capture_output=True, text=True)
    assert out.returncode != 0
