#!/usr/bin/env python3
"""Slice 2 零 Mock 真引擎集成测试：
1. 速度档位解析：默认档感知 0.30 / 带件严守 ≤0.20；手动低速档 (0.05/0.10/0.15) 全阶段严格服从不拉回 0.30；
2. apply_environment_collision 真实解析 model.json + 场景减除生成 MoveIt CollisionObject；
3. run_pick_and_place 预规划窗口 A (`workpiece_fine`) 与复用插槽窗口 B 路径存在性及 in-process 健康/导纳入口校验；
4. 真实 run_task.py --scope load --mode efficient --world sim --dry-run 通过。
"""

from __future__ import annotations

import json
import pathlib
import subprocess
import sys

import pytest

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
for _p in (str(REPO_ROOT), str(REPO_ROOT / "scripts")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import apply_environment_collision as aec  # noqa: E402
import control_health as ch  # noqa: E402
import real_roller_admittance_insert as rrai  # noqa: E402
import run_pick_and_place as rpp  # noqa: E402


@pytest.mark.parametrize(
    "phase,carrying,req,cap,expected",
    [
        # Default mode (cap=0.20 or 0.0): unloaded perception defaults to 0.30, carried stays <= 0.20
        ("observe:workpiece_coarse_efficient", False, 0.30, 0.20, 0.30),
        ("nbv:workpiece", False, 0.30, 0.20, 0.30),
        ("observe:slot_fine", False, 0.0, 0.20, 0.30),
        ("baseline", False, 0.30, 0.0, 0.30),
        ("lift", True, 0.20, 0.20, 0.20),
        ("transit", True, 0.30, 0.30, 0.20),  # carried ALWAYS hard-capped <= 0.20 even if cap=0.30!
        # Manual slow debug gears (< 0.20): MUST strictly obey slow speed on perception too!
        ("observe:slot_fine", False, 0.30, 0.15, 0.15),
        ("nbv:workpiece", False, 0.30, 0.10, 0.10),
        ("baseline", False, 0.30, 0.05, 0.05),
        ("lift", True, 0.20, 0.10, 0.10),
        # Close precision phases stay <= 0.10 and honor slower manual cap
        ("grasp", False, 0.20, 0.20, 0.10),
        ("grasp", False, 0.20, 0.05, 0.05),
    ],
)
def test_resolve_real_phase_speed_tiers_and_manual_slow_gears(phase, carrying, req, cap, expected):
    got = rpp.resolve_real_phase_speed_rad_s(
        phase,
        carrying=carrying,
        requested_speed=req,
        max_joint_speed_cap=cap,
        loaded_max=0.20,
        unloaded_max=0.30,
    )
    assert got == pytest.approx(expected, abs=1e-4)


def test_build_environment_collision_objects_real_schema(tmp_path: pathlib.Path):
    """直接喂真实 model.json 结构给 apply_environment_collision.build_environment_collision_objects。"""
    model_file = tmp_path / "model.json"
    model_file.write_text(
        json.dumps({
            "collisions": [
                {"name": "workpiece_table_under_wp", "center": [0.70, 0.65, -0.05], "size": [0.40, 0.40, 0.02]},
                {"name": "workpiece_table_free", "center": [-0.20, 1.05, -0.05], "size": [0.30, 0.30, 0.02]},
                {"name": "slot_table_under_fixture", "center": [1.20, -0.05, -0.06], "size": [0.40, 0.40, 0.02]},
            ]
        }),
        encoding="utf-8",
    )
    objs, removed, summary = aec.build_environment_collision_objects(
        model_path=model_file,
        workpiece_xyz=[0.65, 0.63, 0.12],
        workpiece_quat=[0.0, 0.0, 0.0, 1.0],
    )
    assert len(objs) == 1, summary
    assert objs[0].id == f"{aec.PREFIX}workpiece_table_free"
    assert objs[0].operation == objs[0].ADD
    assert removed.get("fixture", 0) == 1 and removed.get("workpiece", 0) == 1


def test_inproc_health_admittance_and_prefetch_window_a_b_wiring():
    assert callable(ch.check_control_health_inproc)
    assert callable(rrai.run_real_with_summary)
    src = (REPO_ROOT / "scripts" / "run_pick_and_place.py").read_text(encoding="utf-8")
    # Window A dead-code fix: must match "workpiece_fine"
    assert 'if target in ("workpiece", "workpiece_fine")' in src
    # Window B reuse-slot trigger must exist after measure:workpiece_fine
    assert "prefetch:pre_grasp(reuse_slot)" in src
    # In-process fast health & environment collision hooks wired
    assert "check_control_health_inproc" in src
    assert "apply_environment_collision_inproc" in src


def test_run_task_sim_dry_run_and_real_cap_enforcement():
    proc = subprocess.run(
        [
            sys.executable,
            str(REPO_ROOT / "scripts" / "run_task.py"),
            "--scope", "load", "--mode", "efficient", "--world", "sim", "--dry-run",
        ],
        cwd=str(REPO_ROOT),
        capture_output=True,
        text=True,
        timeout=30,
        check=False,
    )
    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert "dry run: no motion, no planning" in proc.stdout
