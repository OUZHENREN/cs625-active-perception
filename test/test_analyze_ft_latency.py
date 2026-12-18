"""端到端延迟估计器（2026-12-18）。

存在理由：导纳阻尼必须按实测延迟定值，否则会振荡；而"延迟"只能从数据算。
这里锁住估计器本身：已知延迟必须被还原，退化输入不能返回假结论。
"""
from __future__ import annotations
import math
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import analyze_ft_latency as lat  # noqa: E402


def _series(delay_ms: float, n: int = 2000, hz: float = 500.0, noise: float = 0.01):
    random.seed(11)
    dt = 1.0 / hz
    t = [i * dt for i in range(n)]
    force = [math.sin(2 * math.pi * 3.0 * ti) for ti in t]
    steps = int(round(delay_ms / 1000.0 / dt))
    pos = [0.0] * steps + force[:n - steps]
    pos = [v + random.gauss(0.0, noise) for v in pos]
    return t, force, t, pos


def test_recovers_known_delay_within_two_ms():
    for truth in (0.0, 8.0, 18.0, 40.0):
        t, f, tp, p = _series(truth)
        got = lat.estimate_delay(t, f, tp, p, max_lag_ms=120.0, sample_hz=500.0)
        assert got["lag_ms"] is not None
        assert abs(got["lag_ms"] - truth) <= 2.0, (truth, got)
        assert got["corr"] > 0.9


def test_zero_delay_beats_shifted_when_no_delay():
    t, f, tp, p = _series(0.0)
    got = lat.estimate_delay(t, f, tp, p, max_lag_ms=60.0)
    assert got["lag_ms"] == 0.0
    assert got["corr"] >= got["corr_at_zero"] - 1e-9


def test_degenerate_input_returns_no_lag():
    got = lat.estimate_delay([0.0], [1.0], [0.0], [1.0])
    assert got["lag_ms"] is None and got["samples"] == 0


def test_constant_signal_reports_zero_correlation():
    t = [i * 0.002 for i in range(200)]
    got = lat.estimate_delay(t, [1.0] * 200, t, [1.0] * 200, max_lag_ms=50.0)
    assert abs(got["corr"]) < 1e-9          # 常量序列没有相关性可谈
