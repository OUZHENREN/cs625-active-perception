"""仿真摩擦系数口径（2026-12-19）。

夹持副是 **PTFE 手指 vs 铝/钢导轨**，文献静摩擦约 0.1。旧值 0.6（橡胶对橡胶）
会让"夹得住吗"的结论完全失真，而夹持摩擦余量正是这套工艺要复核的量。
本测试防止有人把摩擦改回 0.6。
"""
from __future__ import annotations
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MODULE = ROOT / "src" / "cs625_simulation" / "assets" / "cs625_task" / "shielding_module" / "model.sdf"
GRIPPER = ROOT / "scripts" / "sim_robot_description.py"


def test_workpiece_friction_is_ptfe_range():
    values = [float(v) for v in re.findall(r"<mu>([\d.]+)</mu>", MODULE.read_text(encoding="utf-8"))]
    assert values, "工件模型里没有摩擦定义"
    assert all(v <= 0.2 for v in values), values


def test_gripper_friction_constant_is_ptfe_range():
    text = GRIPPER.read_text(encoding="utf-8")
    assert 'GRIPPER_FRICTION = "0.10"' in text
    inline = [float(v) for v in re.findall(r"<mu>([\d.]+)</mu>", text)]
    assert inline and all(v <= 0.2 for v in inline), inline
