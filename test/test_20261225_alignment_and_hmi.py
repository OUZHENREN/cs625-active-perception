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
    assert unloaded_v == 0.20
    assert sl.load_explicit_fast_unloaded_max_rad_s() == 0.30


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
    # Variable pad-block height override (e.g. 13.0 cm block on wooden table) works cleanly offline
    r_pad = subprocess.run(
        [sys.executable, str(SCRIPTS_DIR / "goto_park_pose.py"), "--profile", "long_term", "--pad-height-cm", "13.0", "--dry-run"],
        cwd=str(REPO_ROOT),
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert r_pad.returncode == 0 and "13.0 cm" in r_pad.stdout and "dry-run 完成" in r_pad.stdout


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
        assert np.allclose(q_init_deg, [35.0, -55.0, -115.0, -70.0, 115.0, 75.0], atol=0.1)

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


def test_standby_dual_table_fov_workspace_and_real_overhead_sync():
    import math
    import mujoco

    cell = CS625MuJoCoCell()
    try:
        # 1. Standby TCP inside MoveIt workspace_bounds (z <= 0.98 m)
        p, _ = cell.get_tcp_pose()
        assert -0.35 <= p[0] <= 1.35 and -0.02 <= p[1] <= 1.35 and 0.0 <= p[2] <= 0.95

        # 2. All 3 real tables in MuJoCo match calibrated xy & preserved top_z
        tables = cell.cfgs["real_cell"]["tables"]
        assert abs(tables["workpiece_table"]["top_z"] - (-0.10472)) < 1e-4
        assert abs(tables["slot_table"]["top_z"] - (-0.03981)) < 1e-4
        assert abs(tables["robot_base_table"]["top_z"] - 0.0) < 1e-4
        assert tables["workpiece_table"]["xy_min"][0] <= -0.90 and tables["workpiece_table"]["xy_max"][0] >= 1.48
        assert tables["slot_table"]["xy_min"][0] <= 0.50 and tables["slot_table"]["xy_max"][0] >= 1.70
        assert tables["robot_base_table"]["xy_min"][0] <= -0.35 and tables["robot_base_table"]["xy_max"][0] >= 0.33

        # 3. Wrist camera covers >= 75% of the REAL reachable right-3/4 2.42m wooden table
        intr = cell.cfgs["intrinsics"]
        fx, fy, cx, cy = float(intr["fx"]), float(intr["fy"]), float(intr["cx"]), float(intr["cy"])
        w, h = float(intr["width"]), float(intr["height"])
        cam_p, cam_R = cell.get_camera_optical_pose()
        grid = np.array([
            [x, y, 0.12]
            for x in np.linspace(-0.32, 1.30, 15)
            for y in np.linspace(0.45, 1.30, 10)
            if math.hypot(x, y) <= 1.32
        ])
        pc = (cam_R.T @ (grid - cam_p).T).T
        u = fx * pc[:, 0] / np.maximum(pc[:, 2], 1e-6) + cx
        v = fy * pc[:, 1] / np.maximum(pc[:, 2], 1e-6) + cy
        cov = float(np.mean((pc[:, 2] > 0.25) & (u >= 0) & (u <= w) & (v >= 0) & (v <= h)))
        assert cov >= 0.75, f"standby wrist coverage over real 3/4 table regressed: {cov*100:.1f}%"

        # 4. MuJoCo overhead_usb synced with real 16.48 deg tilted T_base_overhead
        cid = cell.model.camera("overhead_usb").id
        oh_pos = cell.data.cam_xpos[cid]
        assert np.allclose(oh_pos, [0.9757, 0.1106, 2.1734], atol=0.01)
        assert 57.0 <= float(cell.model.cam_fovy[cid]) <= 62.0

        # 5. All parking poses & standby clear ALL 3 enlarged real tables by >= 50 mm
        t_gids = [cell.model.geom(n).id for n in ("workpiece_table", "slot_table", "robot_base_table")]
        tool_gids = [
            i for i in range(cell.model.ngeom)
            if cell.model.geom_contype[i] != 0
            and any(k in (cell.model.geom(i).name or "") for k in ("tool0_", "finger_", "ft_sensor", "gripper"))
        ]
        for pname, qd in (
            ("standby", [35, -55, -115, -70, 115, 75]),
            ("long_term", [78, -116, -117, -37, 90, 78]),
            ("suspended", [35, -80, -135, -75, 90, 35]),
        ):
            cell.set_arm_joints_immediate(np.radians(qd))
            min_mm = min(
                float(mujoco.mj_geomDistance(cell.model, cell.data, tg, g, 1.0, None) * 1000.0)
                for tg in t_gids for g in tool_gids
            )
            assert min_mm >= 50.0, f"{pname} too close to enlarged real tables: {min_mm:.1f} mm"
            if pname == "long_term":
                # Must sit over open wooden workpiece_table (~155.7 mm gap for 15 cm white foam tray) & far from counterweight
                wp_gid = cell.model.geom("workpiece_table").id
                cw_gid = cell.model.geom("robot_base_counterweight").id
                wp_gap = min(float(mujoco.mj_geomDistance(cell.model, cell.data, wp_gid, g, 1.0, None) * 1000.0) for g in tool_gids)
                cw_gap = min(float(mujoco.mj_geomDistance(cell.model, cell.data, cw_gid, g, 2.0, None) * 1000.0) for g in tool_gids)
                assert 150.0 <= wp_gap <= 165.0, f"long_term wooden-table gap out of 15 cm foam-tray window: {wp_gap:.1f} mm"
                assert cw_gap >= 200.0, f"long_term too close to silver counterweight: {cw_gap:.1f} mm"
                tcp_lt, _ = cell.get_tcp_pose()
                assert tables["workpiece_table"]["xy_min"][1] + 0.35 <= tcp_lt[1] <= tables["workpiece_table"]["xy_max"][1] - 0.15

        # 6. Asymmetric J1 [-110, +150] synced across common.yaml, safety_limits.py, and C++17 admittance_math.hpp
        lim_l = sl.load_joint_limits_deg(profile="loaded")["shoulder_pan_joint"]
        lim_u = sl.load_joint_limits_deg(profile="unloaded_observe")["shoulder_pan_joint"]
        assert lim_l == (-110.0, 150.0) and lim_u == (-110.0, 150.0)
        hpp = (REPO_ROOT / "src" / "cs625_motion_adapter" / "include" / "cs625_motion_adapter" / "admittance_math.hpp").read_text(encoding="utf-8")
        assert "150.0 * kDegToRad" in hpp
    finally:
        cell.close()


def test_moveit_prefetcher_hit_fail_closed_guards_and_transit_corridor():
    import time
    from pipeline.grasp_and_transit import plan_and_execute_two_anchor_transit
    from pipeline.moveit_prefetch import (
        MoveItPrefetcher,
        build_joint_prefetch_plan,
        build_two_anchor_transit_prefetch_plan,
        make_target_signature,
    )

    class FakeBackend:
        def __init__(self, delay_s: float = 0.08, boom: bool = False):
            self.delay_s = delay_s
            self.boom = boom
            self.calls = 0

        def ik(self, xyz, quat, seed=None):
            if self.boom:
                raise RuntimeError("moveit_down")
            time.sleep(self.delay_s)
            self.calls += 1
            return {"xyz": list(xyz), "q": [0.1, -1.1, -1.9, -1.0, 1.9, 1.3]}

        def plan_joint(self, goal, speed, start_positions=None, attached_objects=None):
            return [{"q": list(start_positions), "t": 0.0}, {"q": goal["q"], "t": 1.0}]

        def plan_cartesian(self, xyz, quat, speed, start_positions=None, avoid_collisions=True, attached_objects=None):
            return [{"q": list(start_positions), "t": 0.0}, {"q": [v + 0.02 for v in start_positions], "t": 0.5}]

        def close(self):
            pass

    q0 = [0.26, -1.13, -1.92, -1.05, 1.92, 1.31]
    sig = make_target_signature({"xyz": [0.88, 0.08, 0.80]})

    # 1. Parallel hit saves wall time
    pf = MoveItPrefetcher(backend=FakeBackend(delay_s=0.12), enabled=True)
    try:
        assert pf.submit("slot_fine", q0, sig, lambda b: build_joint_prefetch_plan(b, [0.88, 0.08, 0.80], [0, 1, 0, 0], 0.25, q0))
        time.sleep(0.16)  # simulate camera measurement running concurrently
        res, msg = pf.consume("slot_fine", q0, sig)
        assert res is not None and msg.startswith("HIT(")
        assert pf.stats()["hits"] == 1 and pf.stats()["total_saved_s"] > 0.05

        # 2. Start-state drift > 0.015 rad -> fail-closed MISS_START_DRIFT
        pf.submit("drift_case", q0, sig, lambda b: build_joint_prefetch_plan(b, [0.88, 0.08, 0.80], [0, 1, 0, 0], 0.25, q0))
        q_drifted = [q0[0] + 0.05] + q0[1:]
        res_d, msg_d = pf.consume("drift_case", q_drifted, sig)
        assert res_d is None and "MISS_START_DRIFT" in msg_d

        # 3. Target signature mismatch -> fail-closed MISS_TARGET_CHANGED
        pf.submit("sig_case", q0, sig, lambda b: build_joint_prefetch_plan(b, [0.88, 0.08, 0.80], [0, 1, 0, 0], 0.25, q0))
        res_s, msg_s = pf.consume("sig_case", q0, make_target_signature({"xyz": [0.99, 0.0, 0.80]}))
        assert res_s is None and msg_s == "MISS_TARGET_CHANGED"

        # 4. Prefetched high-corridor transit uses Z>=0.60 lift -> Z>=0.90 via -> +80 mm above_pre_insert,
        #    blend_radii=[0.0, 0.08, 0.03], 0.10 drop cap, loaded accel 0.20, and contact_guard=False on lift-off
        plan = build_two_anchor_transit_prefetch_plan(
            FakeBackend(delay_s=0.0),
            here_tcp=np.array([0.85, 0.60, 0.22]),
            grasp_quat=(0.0, 1.0, 0.0, 0.0),
            pre_insert_xyz=np.array([1.05, -0.04, 0.74]),
            pre_insert_quat=(0.0, -1.0, 0.0, 0.0),
            fallback_transit_xyz=np.array([0.76, 0.48, 0.90]),
            start_q=q0,
        )
        assert plan is not None and len(plan["segs"]) == 4
        assert plan["blend_radii"] == [0.0, 0.08, 0.03]

        captured = {}

        class DummyNode:
            def count_publishers(self, _topic):
                return 0

            def arm_positions(self):
                return list(q0)

            def _try_cpp_smooth_execute(self, segs, **kwargs):
                captured["segs"] = segs
                captured.update(kwargs)
                return True, True, "ok_cpp"

        used, ok, det = plan_and_execute_two_anchor_transit(
            DummyNode(),
            here_tcp=np.array([0.85, 0.60, 0.22]),
            grasp_quat=(0.0, 1.0, 0.0, 0.0),
            pre_insert_xyz=np.array([1.05, -0.04, 0.74]),
            pre_insert_quat=(0.0, -1.0, 0.0, 0.0),
            fallback_transit_xyz=np.array([0.76, 0.48, 0.90]),
            start_q=q0,
            prefetched_plan=plan,
        )
        assert used and ok and "above80_prefetched" in det
        assert captured["segment_speed_caps"] == [0.12, 0.20, 0.20, 0.10]
        assert captured["junction_blend_radii"] == [0.0, 0.08, 0.03]
        assert captured["contact_guard"] is False
        assert captured["max_accel_rad_s2"] == 0.20
        assert len(captured["static_obstacles"]) == 1
    finally:
        pf.shutdown()

    # 5. Worker exception is contained fail-closed
    pf_err = MoveItPrefetcher(backend=FakeBackend(delay_s=0.0, boom=True), enabled=True)
    try:
        pf_err.submit("err_case", q0, sig, lambda b: build_joint_prefetch_plan(b, [0.88, 0.08, 0.80], [0, 1, 0, 0], 0.25, q0))
        res_e, msg_e = pf_err.consume("err_case", q0, sig)
        assert res_e is None and "MISS_WORKER_ERROR" in msg_e
    finally:
        pf_err.shutdown()

    # 6. _RosMoveItBackend enforces PickAndPlace branch jump (2.6) & layered joint limits
    from pipeline.moveit_prefetch import _RosMoveItBackend

    assert _RosMoveItBackend.MAX_IK_BRANCH_JUMP == 2.6
    be = _RosMoveItBackend()
    assert be._within_joint_limits([0.61, -0.96, -2.01, -1.22, 2.01, 1.31], safety_profile="unloaded_observe") is True
    # J5 = 140 deg allowed in unloaded_observe (<=150) but blocked in loaded (<=120)
    assert be._within_joint_limits([0.61, -0.96, -2.01, -1.22, np.radians(140.0), 1.31], safety_profile="unloaded_observe") is True
    assert be._within_joint_limits([0.61, -0.96, -2.01, -1.22, np.radians(140.0), 1.31], safety_profile="loaded") is False
    # J1 = +145 deg allowed by asymmetric right-3/4 table opening, J1 = -125 deg blocked
    assert be._within_joint_limits([np.radians(145.0), -1.5, -2.0, -1.0, 1.5, 1.0], safety_profile="loaded") is True
    assert be._within_joint_limits([np.radians(-125.0), -1.5, -2.0, -1.0, 1.5, 1.0], safety_profile="loaded") is False


def test_mujoco_full_cycle_load_then_unload_and_full_efficient_speeds():
    import yaml

    # 1. Full cycle (load -> unload) with dynamic obstacle passes end-to-end without motor-guard hangup
    res = run_full_thesis_pipeline(scope="full", controller_mode="B", inject_obstacle=True, save_report=False)
    assert res["passed"] is True, f"scope=full failed: {res}"
    assert res["unload"] is not None and res["unload"]["passed"] is True
    assert res["unload"]["place_xy_err_mm"] < 15.0
    assert res["unload"]["place_upright_deg"] < 1.5

    # 2. full_efficient.yaml speeds stay aligned with load_efficient.yaml + unload_efficient.yaml
    full_cfg = yaml.safe_load((REPO_ROOT / "config/tasks/full_efficient.yaml").read_text(encoding="utf-8"))
    load_cfg = yaml.safe_load((REPO_ROOT / "config/tasks/load_efficient.yaml").read_text(encoding="utf-8"))
    unload_cfg = yaml.safe_load((REPO_ROOT / "config/tasks/unload_efficient.yaml").read_text(encoding="utf-8"))
    assert full_cfg["velocity_scale"] == load_cfg["velocity_scale"] == 0.35
    assert full_cfg["assembly_velocity_scale"] == load_cfg["assembly_velocity_scale"] == 0.045
    assert full_cfg["phase_speeds"]["transit"]["velocity"] == load_cfg["phase_speeds"]["transit"]["velocity"]
    assert full_cfg["phase_speeds"]["d6b_transit"]["velocity"] == unload_cfg["phase_speeds"]["d6b_transit"]["velocity"]
    assert full_cfg["phase_speeds"]["d9c_baseline"]["velocity"] == unload_cfg["phase_speeds"]["d9c_baseline"]["velocity"]

