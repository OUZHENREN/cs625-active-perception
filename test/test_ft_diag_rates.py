"""力传感器坏帧/重同步变化率（2026-12-18）。

锁住两件事：
① 报的是**变化率**（每分钟），不是累计值——累计会随运行时间线性增长，
   "看起来变多"可能只是跑得久；
② 超过阈值才告警，且阈值对当前实测（3–6 次/分）留足余量。
"""
from __future__ import annotations
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import ft_sensor_node as ft  # noqa: E402


def test_rate_is_per_minute_not_cumulative():
    bad, resync, warn = ft.event_rates(16, 20, 4, 5, 286.0)
    assert abs(bad - 12 / 286 * 60) < 1e-6
    assert abs(resync - 15 / 286 * 60) < 1e-6
    assert warn is False


def test_warn_when_events_spike():
    bad, resync, warn = ft.event_rates(100, 100, 0, 0, 10.0)
    assert warn is True and bad > ft.BAD_EVENTS_WARN_PER_MIN


def test_zero_delta_is_no_warning():
    bad, resync, warn = ft.event_rates(5, 5, 5, 5, 2.0)
    assert bad == 0.0 and resync == 0.0 and warn is False


def test_span_guard_against_zero_division():
    bad, resync, warn = ft.event_rates(1, 1, 0, 0, 0.0)
    assert bad >= 0.0 and isinstance(warn, bool)
