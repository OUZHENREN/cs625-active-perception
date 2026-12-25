#!/usr/bin/env python3
"""Regression tests for 2026-12-25 real-sim alignment, long-term shutdown poses, slot anti-graze, and HMI polish."""

from __future__ import annotations

import pathlib
import subprocess
import sys

import numpy as np
from starlette.testclient import TestClient

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
SCRIPTS_DIR = REPO_ROOT / "scripts"
for _p in (str(REPO_ROOT), str(SCRIPTS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import run_pick_and_place as rpp  # noqa: E402
import safety_limits as sl  # noqa: E402
from cs625_hmi.server import create_app  # noqa: E402
from cs625_hmi.sim_runtime import MuJoCoSimRuntime  # noqa: E402
from cs625_hmi.task_catalog import MAINTENANCE_ACTIONS  # noqa: E402
from pipeline.grasp_and_transit import build_slot_clearance_aabb_list  # noqa: E402
from sim_mujoco.cell_env import CS625MuJoCoCell  # noqa: E402
from sim_mujoco.run_full_pipeline_demo import run_full_thesis_pipeline  # noqa: E402


def test_real_no_3x3_recapture_and_speed_limits_from_common():
    assert rpp.MEASURE_ATTEMPTS == 1
    loaded_v, unloaded_v = sl.load_speed_limits()
    assert loaded_v == 0.20
    assert unloaded_v == 0.30


def test_long_term_and_standby_park_profiles_dry_run():
    for prof in ("long_term", "suspended", "standby", "j4_legacy"):
        r = subprocess.run(
            [sys.executable, str(SCRIPTS_DIR / "goto_park_pose.py"), "--profile", prof, "--dry-run"],
            cwd=str(REPO_ROOT),
            capture_output=True,
            text=True,
            timeout=30,
        )
        assert r.returncode == 0, f"profile={prof} failed: {r.stdout} {r.stderr}"
        assert "dry-run 完成" in r.stdout


def test_slot_clearance_aabb_protects_slot_body_below_pre_insert():
    pre = np.array([1.15, -0.04, 0.75], dtype=float)
    aabbs = build_slot_clearance_aabb_list(pre)
    assert len(aabbs) == 1 and len(aabbs[0]) == 6
    x0, y0, z0, x1, y1, z1 = aabbs[0]
    assert x0 < pre[0] < x1 and y0 < pre[1] < y1
    assert z0 == 0.0 and 0.45 <= z1 < pre[2]


def test_sim_aligned_standby_single_view_nbv_and_clean_delta_tau():
    rt = MuJoCoSimRuntime()
    cell = rt._ensure_cell()
    try:
        # 1. Default reset aligns with standby_dual_table from common.yaml
        q_init_deg = np.degrees(cell.get_arm_joints())
        assert np.allclose(q_init_deg, [40.0, -65.0, -145.0, 10.0, 92.0, 85.0], atol=0.1)

        # 2. Full load demo: 1-view early-stop NBV, returns to standby_dual_table, realistic sum|Delta tau|
        phase_max: dict[str, float] = {}

        def cb(c, info):
            rt._sync_telemetry_locked(c, info)
            ph = str(info.get("phase") or "")
            phase_max[ph] = max(phase_max.get(ph, 0.0), float(rt.sum_delta_tau_nm))

        res = run_full_thesis_pipeline(scope="load", existing_cell=cell, on_step=cb, save_report=False)
        assert res["passed"] is True
        assert res["nbv"]["views"] == 1
        assert "standby_dual_table" in phase_max
        # Transit & staging & return-to-standby MUST NOT spike to 200+ N·m from inertia or slot clipping!
        assert phase_max["transit"] < 12.0, f"transit spiked: {phase_max['transit']}"
        assert phase_max["staging"] < 12.0, f"staging spiked: {phase_max['staging']}"
        assert phase_max["standby_dual_table"] < 10.0, f"standby spiked: {phase_max['standby_dual_table']}"
        # Free motion is realistic non-zero floor (not stuck at 0.0), insertion stays below 45 Nm loaded cap
        assert phase_max["pre_grasp"] > 0.3
        assert phase_max["insert"] < 40.0
        assert phase_max["straighten"] < 40.0
    finally:
        rt.close()


def test_hmi_console_clear_and_parking_catalog_actions():
    assert "goto_standby_dual_table" in MAINTENANCE_ACTIONS
    assert "goto_park_pose" in MAINTENANCE_ACTIONS
    assert "goto_park_suspended" in MAINTENANCE_ACTIONS
    assert "goto_park_dry_run" in MAINTENANCE_ACTIONS

    app = create_app(source="sim")
    with TestClient(app) as client:
        st1 = client.get("/api/state").json()
        assert len(st1["events"]) >= 1
        r_clr = client.post("/api/console/clear")
        assert r_clr.status_code == 200 and r_clr.json()["ok"] is True
        st2 = client.get("/api/state").json()
        assert st2["events"] == [] and st2["console_tail"] == []
