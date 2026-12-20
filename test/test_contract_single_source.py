#!/usr/bin/env python3
"""锁死"单一权威/名实一致"的静态回归测试（2026-12-19 审计）。

目的：防止已修好的两处再次退回——
1. `/active_localization/state` 只允许 `sim_episode_coordinator` 一个发布者；
2. `run_pick_and_place` 里不再出现名实不符的旧名 `ensure_workpiece_collision`
   （已改为 `ensure_environment_collision`，它发的是桌面体素、非工件）。
"""

from __future__ import annotations

import pathlib
import re

ROOT = pathlib.Path(__file__).resolve().parents[1]
SRC = ROOT / "src"


def _py_files() -> list[pathlib.Path]:
    return [p for p in SRC.rglob("*.py") if "__pycache__" not in str(p)]


def test_only_coordinator_publishes_active_localization_state():
    """只允许 sim_episode_coordinator 用 create_publisher(ActiveLocalizationState, ...)。"""
    publishers = []
    for path in _py_files():
        text = path.read_text(encoding="utf-8")
        if re.search(r"create_publisher\(\s*ActiveLocalizationState", text):
            publishers.append(path.name)
    assert publishers == ["sim_episode_coordinator.py"], (
        "活动定位状态必须只由 sim_episode_coordinator 发布（唯一发布者），"
        f"实际: {publishers}"
    )


def test_workpiece_collision_misnomer_is_gone():
    """旧名 ensure_workpiece_collision 不得再出现；应改为 ensure_environment_collision。"""
    runner = ROOT / "scripts" / "run_pick_and_place.py"
    text = runner.read_text(encoding="utf-8")
    assert not re.search(r"def ensure_workpiece_collision\b|ensure_workpiece_collision\(", text), (
        "run_pick_and_place 里仍有名实不符的 ensure_workpiece_collision（它发桌面体素、非工件）"
    )
    assert "ensure_environment_collision" in text, (
        "应存在改名后的 ensure_environment_collision"
    )
