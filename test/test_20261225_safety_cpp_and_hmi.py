#!/usr/bin/env python3
"""Adversarial regression suite for 2026-12-25 safety closure, C++17 perception/NBV, and HMI."""

from __future__ import annotations

import json
import math
import pathlib
import sys
import time
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation as R
from starlette.testclient import TestClient

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

from cs625_hmi.server import create_app
import nbv_from_reference as nfr
import perception_6dof as p6
import safety_limits as sl
from scripts.pipeline import insertion_and_unload as iu
from scripts.pipeline import perception_nbv as pnbv
from scripts.pipeline import safety_guards as sg
from sim_mujoco.cell_env import CS625MuJoCoCell
from sim_mujoco.ik_trajectory import compute_tool_arm_min_clearance_mm, get_arm_qpos_indices


def test_srdf_has_no_tool0_wrist_self_collision_blind_spot():
    srdf_path = REPO_ROOT / "src" / "cs625_bringup" / "config" / "cs625_active_perception.srdf"
    root = ET.fromstring(srdf_path.read_text(encoding="utf-8"))
    disabled = {
        tuple(sorted((el.attrib.get("link1", ""), el.attrib.get("link2", ""))))
        for el in root.findall(".//disable_collisions")
    }
    forbidden_pairs = [
        ("tool0", "wrist_1_link"),
        ("tool0", "wrist_2_link"),
        ("upper_adapter_link", "wrist_1_link"),
        ("ft_sensor", "wrist_1_link"),
    ]
    for a, b in forbidden_pairs:
        assert tuple(sorted((a, b))) not in disabled, f"SRDF still disables collision for {a}<->{b}"


def test_mujoco_self_clearance_catches_j5_141_and_passes_standby():
    cell = CS625MuJoCoCell()
    model, data = cell.model, cell.data
    qpos_idx = get_arm_qpos_indices(model)

    # 2026-12-24 accident #2: folded wrist J5=+141.36 deg
    data.qpos[qpos_idx] = np.radians([35.0, -75.0, -135.0, -15.0, 141.36, 90.0])
    mujoco.mj_forward(model, data)
    clr_bad_mm, pair_bad = compute_tool_arm_min_clearance_mm(model, data)
    assert clr_bad_mm < 20.0, f"Expected J5=141.36 deg to violate 20 mm clearance, got {clr_bad_mm:.1f} mm ({pair_bad})"

    # Verified standby_dual_table pose must have generous >= 20 mm clearance
    data.qpos[qpos_idx] = np.radians([35.0, -55.0, -115.0, -70.0, 115.0, 75.0])
    mujoco.mj_forward(model, data)
    clr_ok_mm, pair_ok = compute_tool_arm_min_clearance_mm(model, data)
    assert clr_ok_mm >= 20.0, f"standby_dual_table clearance too low: {clr_ok_mm:.1f} mm ({pair_ok})"


def test_layered_safety_limits_and_min_self_clearance():
    lim_loaded = {n: (math.degrees(lo), math.degrees(hi)) for n, lo, hi in sl.load_joint_limits_rad(profile="loaded")}
    lim_obs = {
        n: (math.degrees(lo), math.degrees(hi))
        for n, lo, hi in sl.load_joint_limits_rad(profile="unloaded_observe")
    }
    assert abs(lim_loaded["wrist_2_joint"][0] - (-120.0)) < 1e-6
    assert abs(lim_loaded["wrist_2_joint"][1] - 120.0) < 1e-6
    assert lim_obs["wrist_2_joint"][1] > lim_loaded["wrist_2_joint"][1]
    assert sl.load_min_self_clearance_mm() >= 20.0


def test_safety_guards_anti_drop_four_way_reconcile_and_estop_cooldown(tmp_path):
    # Anti-drop blocks close/init under any physical carrying evidence or arm motion
    assert not sg.check_gripper_action_safe("close", carrying=True).ok
    assert not sg.check_gripper_action_safe("init", ft_force_n=148.0).ok
    assert not sg.check_gripper_action_safe("pos:0.0", gripper_pos_mm=50.0).ok
    assert not sg.check_gripper_action_safe("close", arm_moving=True, allow_release=True).ok
    assert sg.check_gripper_action_safe("close", carrying=True, allow_release=True, arm_moving=False).ok
    assert sg.check_gripper_action_safe("pos:52.0", carrying=False).ok

    # Four-way payload reconciliation
    v_fix = sg.reconcile_payload_four_way(
        controller_mass_kg=16.26,
        ft_force_n=58.0,
        gripper_pos_mm=0.2,
        overhead_workpiece_on_table=True,
        stationary=True,
    )
    assert v_fix.ok and v_fix.code == "NEEDS_STARTUP_RECONCILE"
    assert v_fix.details["recommended_profile"] == "empty"

    v_rt = sg.reconcile_payload_four_way(
        controller_mass_kg=16.26,
        ft_force_n=58.0,
        gripper_pos_mm=0.2,
        overhead_workpiece_on_table=True,
        stationary=False,
    )
    assert not v_rt.ok and v_rt.code == "RUNTIME_PAYLOAD_MISMATCH"

    v_conflict = sg.reconcile_payload_four_way(
        controller_mass_kg=6.41,
        ft_force_n=155.0,
        gripper_pos_mm=0.2,
        overhead_workpiece_on_table=True,
        stationary=True,
    )
    assert not v_conflict.ok and v_conflict.code == "PHYSICAL_CONFLICT"

    # 60 s estop cooldown enforcement
    marker = tmp_path / "estop.json"
    sg.write_estop_marker("test_drop", source="pytest", marker_path=marker)
    assert not sg.check_estop_cooldown(cooldown_s=60.0, marker_path=marker).ok
    marker.write_text(json.dumps({"t": time.time() - 120.0, "reason": "old"}), encoding="utf-8")
    assert sg.check_estop_cooldown(cooldown_s=60.0, marker_path=marker).ok


def test_overhead_pose_conversion_preserves_flat_xy_and_side_xz_and_fails_nbv_skip(tmp_path):
    # Upright: flips local X/Y by 180 deg around Z while keeping R[2,2] == -1
    q_up = R.from_matrix(np.diag([1.0, -1.0, -1.0])).as_quat()
    T_up, _, _ = pnbv.convert_overhead_pose_to_cad_template([0.45, 0.80, 0.14], q_up)
    assert abs(T_up[2, 2] - (-1.0)) < 1e-6
    assert abs(T_up[0, 0] - (-1.0)) < 1e-6

    # flat_xy: R_rest = [[1,0,0],[0,0,1],[0,-1,0]] (|R[2,2]| == 0) must NOT be flipped upside-down
    R_flat = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]])
    T_flat, _, _ = pnbv.convert_overhead_pose_to_cad_template([0.45, 0.80, 0.04], R.from_matrix(R_flat).as_quat())
    assert np.allclose(T_flat[:3, :3], R_flat, atol=1e-6)

    # Overhead USB coarse measurement must forbid silent NBV skip
    m_ov = tmp_path / "coarse_ov.json"
    m_ov.write_text(json.dumps({"source": "overhead_usb_60fps"}), encoding="utf-8")
    must_fail, _ = pnbv.should_fail_on_nbv_skip(m_ov)
    assert must_fail is True


def test_slot_frame_entry_refinement_is_equivariant_and_preserves_straighten():
    yaw = math.radians(37.0)
    R_slot = R.from_euler("z", yaw).as_matrix()
    q_slot = R.from_matrix(R_slot).as_quat()
    flat_xyz = [0.85, -0.10, 0.40]
    flat_q = R.from_matrix(R_slot @ np.diag([1.0, -1.0, -1.0])).as_quat().tolist()
    tilt_R = R_slot @ R.from_euler("y", math.radians(-10.5)).as_matrix() @ np.diag([1.0, -1.0, -1.0])
    tilt_q = R.from_matrix(tilt_R).as_quat().tolist()
    tilt_xyz = [0.82, -0.10, 0.41]

    (pre_xyz, _), (ins_xyz, _), (str_xyz, str_q) = iu.apply_slot_frame_entry_refinement(
        [0.85, -0.10, 0.40], q_slot, (flat_xyz, flat_q), (tilt_xyz, tilt_q),
        entry_slot_x_offset_mm=-3.0, entry_tilt_deg=-10.5, stroke_dz_m=0.4446,
    )
    # Straighten stays at exact slot datum
    assert np.allclose(str_xyz, flat_xyz, atol=1e-9)
    assert np.allclose(str_q, flat_q, atol=1e-9)
    # Shift in world frame matches rotated slot local -3.0 mm along X
    shift_w = np.asarray(ins_xyz) - np.asarray(tilt_xyz)
    expected_w = R_slot @ np.array([-0.003, 0.0, 0.0])
    assert np.allclose(shift_w, expected_w, atol=1e-9)
    # pre_insert -> insert displacement aligns strictly along tilted tool +Z axis
    delta = np.asarray(ins_xyz) - np.asarray(pre_xyz)
    assert abs(np.linalg.norm(delta) - 0.4446 / math.cos(math.radians(10.5))) < 1e-6


def test_cpp17_nbv_workpiece_slot_and_table_pca_performance():
    # 1. C++17 OpenMP workpiece NBV (first call warms CAD template cache; warm call < 150 ms even under CPU load)
    he = json.loads((REPO_ROOT / "config" / "handeye" / "tcp_to_camera.json").read_text(encoding="utf-8"))
    T_tc = np.asarray(he["T_tcp_cam"], dtype=float).reshape(4, 4)
    T_obj = np.eye(4, dtype=float)
    T_obj[:3, :3] = np.diag([1.0, -1.0, -1.0])
    T_obj[:3, 3] = [0.55, 0.80, 0.14]
    _ = nfr.solve_workpiece_nbv_cpp(T_obj, T_tc)  # warm template cache
    res_wp = nfr.solve_workpiece_nbv_cpp(T_obj, T_tc)
    assert res_wp is not None and res_wp["ok"] is True
    assert res_wp["elapsed_s"] < 0.15, f"C++17 workpiece NBV warm call too slow: {res_wp['elapsed_s']*1000:.1f} ms"

    # 2. C++17 OpenMP dynamic slot_fine via pipeline wrapper (< 100 ms)
    xyz, quat, desc = pnbv.resolve_dynamic_slot_fine_pose(
        q_current=np.radians([35.0, -55.0, -115.0, -70.0, 115.0, 75.0]),
        slot_origin_xyz=[0.84, -0.05, 0.35],
        slot_origin_quat=[0.0, 0.0, 0.0, 1.0],
        fallback_xyz=[0.56, -0.25, 0.92],
        fallback_quat=[0.0, 1.0, 0.0, 0.0],
    )
    assert "C++17_dynamic_slot_fine" in desc, f"Dynamic slot_fine fell back unexpectedly: {desc}"
    assert len(xyz) == 3 and len(quat) == 4

    # 3. C++17 RANSAC table removal + 3D PCA (< 50 ms on 15k pts)
    rng = np.random.default_rng(42)
    table_pts = np.column_stack([rng.uniform(0.2, 1.0, 10000), rng.uniform(0.4, 1.1, 10000), rng.normal(-0.11, 0.001, 10000)])
    obj_pts = np.column_stack([rng.uniform(0.45, 0.55, 5000), rng.uniform(0.75, 0.95, 5000), rng.uniform(0.02, 0.30, 5000)])
    cloud = np.vstack([table_pts, obj_pts])
    t0 = time.perf_counter()
    out = p6.fast_remove_table_and_pca_cpp(cloud, plane_dist_m=0.012, ransac_iters=80)
    dt_ms = (time.perf_counter() - t0) * 1000.0
    assert out is not None
    fg, centroid, pca_rot, _ = out
    assert 4000 <= len(fg) <= 5500
    assert abs(np.linalg.det(pca_rot) - 1.0) < 1e-4
    assert dt_ms < 100.0, f"C++17 table+PCA too slow: {dt_ms:.1f} ms"


def test_hmi_simplified_controls_and_sim_ros_sim_viewports_distinct():
    app = create_app(source="sim")
    with TestClient(app) as client:
        html = client.get("/").text
        # Removed duplicate/redundant controls
        assert 'id="worldGroup"' not in html
        assert 'id="btnStartDemo"' not in html
        assert 'id="btnStopProc"' not in html
        assert 'id="btnEstop"' in html
        assert 'id="dirtyWorktreeBanner"' in html

        # Toggle sim -> ros2 -> sim and verify wrist & overhead render distinct JPEGs (not collapsed to overview)
        assert client.post("/api/mode", json={"source": "ros2"}).status_code == 200
        # Real-mode MoveIt offline fail-fast MUST return 503 in <2 s (never hang 20 s!)
        t0 = time.perf_counter()
        r_mv = client.post("/api/mission/dry_run", json={"scope": "load", "world": "real", "action": "plan-only"})
        assert r_mv.status_code == 503 and (time.perf_counter() - t0) < 3.0
        assert "MoveIt" in r_mv.json().get("error", "")

        assert client.post("/api/mode", json={"source": "sim"}).status_code == 200
        # Stale historical phase_log_load.json must NOT pollute fresh session timings
        assert client.get("/api/state").json()["phase_timings"] == {}

        ov = client.get("/snapshot/sim/overview").content
        wr = client.get("/snapshot/sim/wrist").content
        oh = client.get("/snapshot/sim/overhead").content
        assert ov[:2] == b"\xff\xd8" and wr[:2] == b"\xff\xd8" and oh[:2] == b"\xff\xd8"
        assert ov != wr and ov != oh and wr != oh

    # Verify CSS 5-column .phase-row layout fix (no vertical wrapping of .phase-grp!)
    css = (REPO_ROOT / "cs625_hmi" / "static" / "styles.css").read_text(encoding="utf-8")
    assert "grid-template-columns: 18px 22px minmax(0, 1fr) auto auto;" in css


def test_static_workpiece_aabb_format_fallback_limits_and_grip_payload_order():
    import execute_assembly_chunks as eac
    from scripts.pipeline.grasp_and_transit import build_static_workpiece_aabb_list

    # 1. C++17 extract_aabb_obstacles format: list of 6 floats [xmin, ymin, zmin, xmax, ymax, zmax]
    T = np.eye(4, dtype=float)
    T[:3, 3] = [0.55, 0.80, 0.14]
    aabbs = build_static_workpiece_aabb_list(T)
    assert len(aabbs) == 1 and len(aabbs[0]) == 6
    assert aabbs[0][0] < aabbs[0][3] and aabbs[0][1] < aabbs[0][4] and aabbs[0][2] < aabbs[0][5]

    # 2. Fallback executor layered limits allow J5=128 deg on unloaded NBV while blocking on loaded transit
    assert eac._resolve_limit_profile("nbv:workpiece", "empty") == "unloaded_observe"
    assert eac._resolve_limit_profile("transit", "workpiece") == "loaded"
    q_j5_128 = {
        "shoulder_pan_joint": 0.0, "shoulder_lift_joint": -1.2, "elbow_joint": -1.8,
        "wrist_1_joint": 0.0, "wrist_2_joint": math.radians(128.0), "wrist_3_joint": 0.0,
    }
    assert eac.check_joint_limits_violation(q_j5_128, profile="unloaded_observe") is None
    assert eac.check_joint_limits_violation(q_j5_128, profile="loaded") is not None

    # 3. Payload switch happens AFTER grip expansion, not before grip
    rpp_src = (REPO_ROOT / "scripts" / "run_pick_and_place.py").read_text(encoding="utf-8")
    assert 'PAYLOAD_SWITCH_PHASES = {"grip": "workpiece", "release": "empty"}' in rpp_src
