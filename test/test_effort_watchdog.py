"""力矩看门狗（所有者 2026-12-01 定）。

背景：2026-12-01 取出工件时，机械臂被卡死的工件"翘起来"，Σ|effort| 从 ~10 升到 46，
机器人自身要到 46 才触发 ROBOT_EMERGENCY_STOP——中间这段没有任何保护。
现在执行器在等待循环里监控 Σ|effort|，连续 3 个采样超过 `--max-effort`（默认 25）
即取消轨迹并以退出码 15 报告。
"""

from __future__ import annotations

import pathlib
import re

REPO = pathlib.Path(__file__).resolve().parents[1]
SOURCE = (REPO / "scripts" / "execute_assembly_chunks.py").read_text(encoding="utf-8")


def test_max_effort_option_exists_with_safe_default():
    match = re.search(r'"--max-effort",\s*type=float,\s*default=([0-9.]+)', SOURCE)
    assert match, "--max-effort 参数缺失"
    default = float(match.group(1))
    assert 20.0 <= default <= 30.0, (
        f"默认阈值 {default} 不在 20–30 之间：太低会误停（正常换位 10–20），"
        "太高则失去保护意义（卡死 46 才被机器人自身拦下）"
    )


def test_watchdog_requires_consecutive_samples():
    assert "EFFORT_LIMIT" in SOURCE
    assert "len(efforts) >= 3" in SOURCE, "必须等够 3 个采样再判，避免单点噪声"
    assert "min(recent) > effort_ceiling" in SOURCE, "连续 3 个采样都要超限才停"


def test_watchdog_cancels_and_reports_distinct_exit_code():
    block = SOURCE[SOURCE.index("EFFORT_LIMIT") - 600:SOURCE.index("EFFORT_LIMIT") + 900]
    assert "cancel_goal_async()" in block, "超限必须先取消轨迹"
    assert "return 15" in block, "超限要用独立退出码 15，便于上层区分"
    assert "effort_limit" in block, "必须写 estop_marker 标记，便于事后溯源"
