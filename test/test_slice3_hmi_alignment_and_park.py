#!/usr/bin/env python3
"""Slice 3 zero-mock regression tests: Sim-vs-Real alignment, 465mm 3D preview gate, 3-step HMI, 15cm park, wrist QoS."""

from __future__ import annotations

import inspect
import json
import math
import pathlib
import subprocess
import sys
import time

import mujoco
import numpy as np
from starlette.testclient import TestClient

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
SCRIPTS_DIR = REPO_ROOT / "scripts"
for _p in (str(REPO_ROOT), str(SCRIPTS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import safety_limits as sl  # noqa: E402
from cs625_hmi.ros_bridge import Ros2TelemetryBridge  # noqa: E402
from cs625_hmi.server import HMIController, create_app  # noqa: E402
from cs625_hmi.sim_runtime import MuJoCoSimRuntime  # noqa: E402
from sim_mujoco.cell_env import CS625MuJoCoCell  # noqa: E402
from sim_mujoco.ik_trajectory import compute_tool_arm_min_clearance_mm, solve_site_ik  # noqa: E402
from sim_mujoco.run_full_pipeline_demo import run_full_thesis_pipeline  # noqa: E402


def test_mujoco_counterweight_and_default_020_speed_alignment():
    # 1. Default sim speed aligns with real default 0.20 rad/s
    sig = inspect.signature(run_full_thesis_pipeline)
    assert sig.parameters["transit_speed_rad_s"].default == 0.20

    # 2. Silver counterweight solid box in MuJoCo matches common.yaml counterweight_aabb_m
    cw_aabb = sl.load_counterweight_aabb_m()
    cell = CS625MuJoCoCell()
    try:
        gid = mujoco.mj_name2id(cell.model, mujoco.mjtObj.mjOBJ_GEOM, "robot_base_counterweight")
        assert gid >= 0, "robot_base_counterweight missing from MuJoCo cell"
        assert int(cell.model.geom_contype[gid]) == 1
        assert int(cell.model.geom_conaffinity[gid]) == 15
        exp_pos = [0.5 * (cw_aabb[i] + cw_aabb[i + 3]) for i in range(3)]
        exp_half = [0.5 * (cw_aabb[i + 3] - cw_aabb[i]) for i in range(3)]
        assert np.allclose(cell.model.geom_pos[gid], exp_pos, atol=1e-4)
        assert np.allclose(cell.model.geom_size[gid], exp_half, atol=1e-4)
    finally:
        cell.close()


def test_plan_replay_verifier_passes_safe_and_blocks_grazing_and_counterweight(tmp_path):
    rt = MuJoCoSimRuntime()
    cell = rt._ensure_cell()
    try:
        q_standby = np.radians([35.0, -55.0, -115.0, -70.0, 115.0, 75.0]).tolist()
        q_obs = np.radians([42.0, -60.0, -112.0, -68.0, 110.0, 72.0]).tolist()

        # 1. Safe unloaded trajectory -> PASS
        safe_plan = {
            "world": "real",
            "scope": "load",
            "total_duration_s": 2.0,
            "start_joints_rad": q_standby,
            "segments": [
                {
                    "phase": "observe:workpiece_coarse_efficient",
                    "carrying": False,
                    "safety_profile": "unloaded_observe",
                    "points": [{"t": 0.0, "q": q_standby}, {"t": 2.0, "q": q_obs}],
                }
            ],
        }
        p_safe = tmp_path / "safe_plan.json"
        p_safe.write_text(json.dumps(safe_plan), encoding="utf-8")
        v_safe = rt.verify_plan_file(p_safe)
        assert v_safe["verdict"] == "PASS", f"Expected safe plan PASS, got {v_safe}"
        assert v_safe["collision_count"] == 0
        assert v_safe["min_self_clearance_mm"] >= 20.0
        assert v_safe["min_motor_guard_clearance_mm"] >= 20.0

        # 2. Grazing / self-collision J5=141.36 deg -> BLOCK
        q_fold = np.radians([35.0, -75.0, -135.0, -15.0, 141.36, 90.0]).tolist()
        bad_self = {
            "world": "real",
            "scope": "load",
            "total_duration_s": 2.0,
            "start_joints_rad": q_standby,
            "segments": [
                {
                    "phase": "nbv:workpiece",
                    "carrying": False,
                    "safety_profile": "unloaded_observe",
                    "points": [{"t": 0.0, "q": q_standby}, {"t": 2.0, "q": q_fold}],
                }
            ],
        }
        p_bad_self = tmp_path / "bad_self.json"
        p_bad_self.write_text(json.dumps(bad_self), encoding="utf-8")
        v_bad_self = rt.verify_plan_file(p_bad_self)
        assert v_bad_self["verdict"] == "BLOCK"
        assert v_bad_self["clearance_violations"] >= 1 or v_bad_self["collision_count"] >= 1

        # 3. Carried 465 mm workpiece driven straight into slot_fixture during transit -> BLOCK!
        # Compute grasp pose on default table, then drive low into slot body (Z=0.45 m, X=1.18 m, Y=-0.04 m)
        giw = cell.cfgs["common"]["grasp_in_workpiece_frame"]
        from sim_mujoco.geometry_extract import pose_to_mat
        wp_p, wp_r = cell.get_workpiece_pose()
        T_w_mod = np.eye(4); T_w_mod[:3, :3] = wp_r; T_w_mod[:3, 3] = wp_p
        T_w_g = T_w_mod @ pose_to_mat(giw["translation"], giw["quaternion"])
        ik_g = solve_site_ik(cell.model, T_w_g[:3, 3], T_w_g[:3, :3], q_init=np.array(q_standby), mode="sim_relaxed")
        assert ik_g.success
        ik_hit = solve_site_ik(
            cell.model, np.array([1.15, -0.04, 0.45]), T_w_g[:3, :3], q_init=ik_g.q, mode="sim_relaxed"
        )
        assert ik_hit.success
        bad_wp = {
            "world": "real",
            "scope": "load",
            "total_duration_s": 3.0,
            "start_joints_rad": ik_g.q.tolist(),
            "segments": [
                {
                    "phase": "grip",
                    "carrying": False,
                    "carrying_after": True,
                    "points": [{"t": 0.0, "q": ik_g.q.tolist(), "span_mm": 292.0}],
                },
                {
                    "phase": "transit",
                    "carrying": True,
                    "safety_profile": "loaded",
                    "points": [
                        {"t": 0.0, "q": ik_g.q.tolist(), "span_mm": 292.0},
                        {"t": 3.0, "q": ik_hit.q.tolist(), "span_mm": 292.0},
                    ],
                },
            ],
        }
        p_bad_wp = tmp_path / "bad_wp.json"
        p_bad_wp.write_text(json.dumps(bad_wp), encoding="utf-8")
        v_bad_wp = rt.verify_plan_file(p_bad_wp)
        assert v_bad_wp["verdict"] == "BLOCK", f"Expected carried-workpiece slot crash BLOCK, got {v_bad_wp}"
        assert v_bad_wp["collision_count"] >= 1
        assert "workpiece" in v_bad_wp["collision_detail"].lower() or "slot" in v_bad_wp["collision_detail"].lower()
    finally:
        rt.close()


def test_ros_bridge_wrist_reliable_qos_and_6s_timeout_and_force_sync():
    # 1. Source inspection verifies RELIABLE QoS for /camera/color/image_raw & /camera/depth/image_raw
    src = (REPO_ROOT / "cs625_hmi" / "ros_bridge.py").read_text(encoding="utf-8")
    assert "ReliabilityPolicy.RELIABLE" in src
    assert '"/camera/color/image_raw", _on_color, wrist_img_qos' in src
    assert '"/camera/depth/image_raw", _on_depth, wrist_img_qos' in src

    # 2. Live 6.0 s freshness window (fresh at 4.5 s, offline at 7.0 s)
    br = Ros2TelemetryBridge()
    br.camera_jpeg = b"\xff\xd8\xff\xe0test"
    br.last_color_ts = time.time() - 4.5
    jpg1, fresh1 = br.get_wrist_jpeg()
    assert fresh1 is True and jpg1 == b"\xff\xd8\xff\xe0test"

    br.last_color_ts = time.time() - 7.0
    jpg2, fresh2 = br.get_wrist_jpeg()
    assert fresh2 is False and jpg2 != b"\xff\xd8\xff\xe0test"

    # 3. Force-sync pushes non-zero ROS joints into MuJoCo snapshot even when called twice with same q
    rt = MuJoCoSimRuntime()
    try:
        q_live = np.radians([22.0, -70.0, -110.0, -65.0, 95.0, 40.0])
        rt.sync_from_ros_joints(q_live, span_mm=240.0, carrying=False, force=True)
        v1 = rt._state_version
        rt.sync_from_ros_joints(q_live, span_mm=240.0, carrying=False, force=False)
        assert rt._state_version == v1  # debounced when force=False
        rt.sync_from_ros_joints(q_live, span_mm=240.0, carrying=False, force=True)
        assert rt._state_version > v1   # forced push for :8766 sync!
        assert np.allclose(rt.joints_deg, [22.0, -70.0, -110.0, -65.0, 95.0, 40.0], atol=0.1)
    finally:
        rt.close()


def test_real_3step_workflow_api_interlocks_and_offline_fail_fast():
    app = create_app(source="sim")
    with TestClient(app) as client:
        html = client.get("/").text
        assert 'id="btnRealPerceivePreview"' in html
        assert 'id="btnRealExecPreview"' in html
        assert 'id="realPreviewGateBox"' in html

        # Switch to real mode
        assert client.post("/api/mode", json={"source": "ros2"}).status_code == 200
        st = client.get("/api/state").json()
        assert st["real_preview_gate"]["verdict"] == "NONE"
        assert st["real_preview_gate"]["ready"] is False

        # Step ② MUST refuse with HTTP 409 before Step ① passes!
        r_exec_locked = client.post("/api/mission/execute_after_preview", json={"confirmed": True, "scope": "load"})
        assert r_exec_locked.status_code == 409
        assert "PREVIEW_GATE_BLOCKED" in r_exec_locked.json()["error"]

        # Step ① MUST fail fast with HTTP 503 (< 2.5 s) when real MoveIt is offline
        t0 = time.perf_counter()
        r_p1 = client.post("/api/mission/perceive_and_preview", json={"scope": "load"})
        assert r_p1.status_code == 503 and (time.perf_counter() - t0) < 2.5
        assert "MoveIt" in r_p1.json()["error"]

    # Direct controller test: PASS unlocks ready, E-stop immediately revokes to BLOCK, >15min expires to STALE
    ctrl = HMIController(source="ros2")
    try:
        ctrl._update_preview_gate_from_replay({
            "verdict": "PASS",
            "verified_at_ts": time.time(),
            "min_self_clearance_mm": 92.4,
            "min_motor_guard_clearance_mm": 45.0,
            "min_workpiece_slot_clearance_mm": 88.0,
            "limit_violations": 0,
            "collision_count": 0,
            "summary": "3D 预演 PASS",
        })
        assert ctrl.get_real_preview_gate_snapshot()["ready"] is True

        # >15 min -> STALE
        ctrl.real_preview_gate["verified_at_ts"] = time.time() - 950.0
        g_stale = ctrl.get_real_preview_gate_snapshot()
        assert g_stale["verdict"] == "STALE" and g_stale["ready"] is False

        # Fresh PASS + E-stop -> BLOCK
        ctrl.real_preview_gate["verified_at_ts"] = time.time()
        ctrl.estop_active = True
        g_estop = ctrl.get_real_preview_gate_snapshot()
        assert g_estop["verdict"] == "BLOCK" and g_estop["ready"] is False
    finally:
        ctrl.close()


def test_15cm_foam_tray_open_table_park_and_inproc_payload_signature():
    import run_pick_and_place as rpp

    # 1. Backward-compatible node=None optional parameter on switch_payload & sync_attached_workpiece
    assert "node" in inspect.signature(rpp.switch_payload).parameters
    assert "node" in inspect.signature(rpp.sync_attached_workpiece).parameters

    # 2. 15 cm foam-tray open-table park pose CLI dry-run + MuJoCo clearance checks
    r = subprocess.run(
        [sys.executable, str(SCRIPTS_DIR / "goto_park_pose.py"), "--profile", "long_term", "--pad-height-cm", "15.0", "--dry-run"],
        cwd=str(REPO_ROOT), capture_output=True, text=True, timeout=30,
    )
    assert r.returncode == 0 and "15.0 cm" in r.stdout

    cell = CS625MuJoCoCell()
    try:
        qd = [78.0, -116.0, -117.0, -37.0, 90.0, 78.0]
        cell.set_arm_joints_immediate(np.radians(qd), finger_q_m=0.0)
        mujoco.mj_forward(cell.model, cell.data)
        tcp, _ = cell.get_tcp_pose()
        self_clr, _ = compute_tool_arm_min_clearance_mm(cell.model, cell.data)
        z_ft = cell.get_ft_site_rot()[:, 2]
        tilt_deg = math.degrees(math.acos(np.clip(-float(z_ft[2]), -1.0, 1.0)))
        wp_gid = cell.model.geom("workpiece_table").id
        cw_gid = cell.model.geom("robot_base_counterweight").id
        tool_gids = [
            i for i in range(cell.model.ngeom)
            if cell.model.geom_contype[i] != 0
            and any(k in (cell.model.geom(i).name or "") for k in ("tool0_", "finger_", "ft_sensor", "gripper"))
        ]
        wp_gap = min(float(mujoco.mj_geomDistance(cell.model, cell.data, wp_gid, g, 2.0, None) * 1000.0) for g in tool_gids)
        cw_gap = min(float(mujoco.mj_geomDistance(cell.model, cell.data, cw_gid, g, 2.0, None) * 1000.0) for g in tool_gids)
        assert 150.0 <= wp_gap <= 162.0
        assert cw_gap >= 220.0
        assert self_clr >= 80.0
        assert tilt_deg < 0.2
        assert tcp[1] >= 0.78
    finally:
        cell.close()


def test_moveit_counterweight_box_and_withdraw_preview_no_false_block(tmp_path):
    """Pre-hardware audit guard: MoveIt publishes exact 8.5 cm counterweight box & withdraw preview has zero false BLOCK."""
    import apply_real_cell_scene as arcs
    from scipy.spatial.transform import Rotation as R
    from sim_mujoco.geometry_extract import pose_to_mat
    from sim_mujoco.ik_trajectory import derive_live_insertion_chain

    # 1. MoveIt body_specs includes real_cell_robot_base_counterweight matching common.yaml 8.5 cm height
    cw = sl.load_counterweight_aabb_m()
    specs = arcs.body_specs(arcs.load_scene(), table_margin_mm=20.0)
    cw_specs = [s for s in specs if s["id"] == "real_cell_robot_base_counterweight"]
    assert len(cw_specs) == 1
    assert math.isclose(cw_specs[0]["size"][2], cw[5] - cw[2], abs_tol=1e-4)

    # 2. Full straighten -> release -> withdraw (+10mm tool-X backoff) -> standby_dual_table MUST PASS verify_plan_file!
    rt = MuJoCoSimRuntime()
    cell = rt._ensure_cell()
    try:
        chain = derive_live_insertion_chain(cell.slot_origin_xyz, cell.slot_origin_xyzw)
        str_pos, str_rot = chain["straighten"]
        pi_pos, pi_rot = chain["pre_insert"]
        q_sb = cell.standby_joints_rad()
        ik_pi = solve_site_ik(cell.model, pi_pos, pi_rot, q_init=q_sb, mode="real_strict")
        ik_str = solve_site_ik(cell.model, str_pos, str_rot, q_init=ik_pi.q, mode="real_strict")
        wd_pos = str_pos + str_rot @ np.array([0.010, 0.0, 0.0]) + np.array([0.0, 0.0, 0.25])
        ik_wd = solve_site_ik(cell.model, wd_pos, str_rot, q_init=ik_str.q, mode="real_strict")
        assert ik_pi.success and ik_str.success and ik_wd.success

        giw = cell.cfgs["common"]["grasp_in_workpiece_frame"]
        T_str = np.eye(4); T_str[:3, :3] = str_rot; T_str[:3, 3] = str_pos
        T_wp_seated = T_str @ np.linalg.inv(pose_to_mat(giw["translation"], giw["quaternion"]))
        q_wp = R.from_matrix(T_wp_seated[:3, :3]).as_quat().tolist()
        plan = {
            "world": "real",
            "scope": "load",
            "workpiece_pose_world": {"translation": T_wp_seated[:3, 3].tolist(), "quaternion": q_wp},
            "start_joints_rad": ik_str.q.tolist(),
            "segments": [
                {"phase": "straighten", "carrying": True, "points": [{"t": 0.0, "q": ik_str.q.tolist(), "span_mm": 292.0}]},
                {"phase": "release", "carrying": True, "carrying_after": False, "points": [{"t": 0.0, "q": ik_str.q.tolist(), "span_mm": 240.0}]},
                {"phase": "withdraw", "carrying": False, "points": [{"t": 0.0, "q": ik_str.q.tolist(), "span_mm": 240.0}, {"t": 2.0, "q": ik_wd.q.tolist(), "span_mm": 240.0}]},
                {"phase": "standby_dual_table", "carrying": False, "safety_profile": "unloaded_observe", "points": [{"t": 0.0, "q": ik_wd.q.tolist(), "span_mm": 240.0}, {"t": 3.0, "q": q_sb.tolist(), "span_mm": 240.0}]},
            ],
        }
        p_plan = tmp_path / "withdraw_pass.json"
        p_plan.write_text(json.dumps(plan), encoding="utf-8")
        verdict = rt.verify_plan_file(p_plan)
        assert verdict["verdict"] == "PASS", f"Expected withdraw+standby PASS, got {verdict}"
        assert verdict["collision_count"] == 0 and verdict["min_self_clearance_mm"] >= 20.0
    finally:
        rt.close()
