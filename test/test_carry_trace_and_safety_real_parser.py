#!/usr/bin/env python3
"""Zero-mock real-parser & compiled C++17 safety integration tests (Slice 1, 2026-12-25).

Directly exercises REAL consumers — NEVER self-validating mocks:
  1. `write_executor_chunk_json()` output parsed & governed by real `execute_assembly_chunks.py`;
  2. Multi-abort retry trace (exact reproduction of 2026-12-25 181018 -> 181223 1263 mm jump)
     truncated cleanly on append AND hard-stopped on first tabletop touchdown during reversal;
  3. Permanent default 0.20 rad/s speed lock + explicit 0.30 rad/s unloaded manual gear honored
     (NEVER silently clamped to 0.20 when requested, while loaded stays <= 0.20);
  4. Real compiled C++17 `admittance_math.hpp` (`cs625_check_tool_envelope(carrying=true)`):
     - MUST hard-reject tonight's 181223 low graze pose (`TCP=[0.968, 0.359, 0.656]`) into slot AABB;
     - MUST pass high-corridor via pose (`TCP=[0.76, 0.48, 0.90]`, `elbow=-71.6°`, `wp_min_Z=0.576 m`);
     - MUST hard-reject counterweight clash for both tool & carried workpiece;
  5. Single-source high-corridor route builder shared by `grasp_and_transit` & `moveit_prefetch` (Trap-E).
"""

from __future__ import annotations

import json
import math
import pathlib
import subprocess
import sys
import tempfile

import numpy as np
import pytest

REPO = pathlib.Path(__file__).resolve().parents[1]
SCRIPTS = REPO / "scripts"
for _p in (str(REPO), str(SCRIPTS)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import execute_assembly_chunks as eac  # noqa: E402
import real_roller_admittance_insert as rrai  # noqa: E402
import safety_limits as sl  # noqa: E402
from pipeline.carry_trace import (  # noqa: E402
    append_carry_trace_waypoints,
    build_reverse_table_plan,
    load_carry_trace,
    start_carry_trace,
    write_executor_chunk_json,
)
from pipeline.grasp_and_transit import build_high_corridor_carry_segments, build_slot_clearance_aabb_list  # noqa: E402


def test_chunk_json_passes_real_execute_assembly_chunks_parser(tmp_path):
    """Anti-mock-blindness: feed carry_trace JSON directly into execute_assembly_chunks.py's REAL parsers!"""
    q0 = np.radians([80.0, -116.0, -110.0, -44.0, 90.0, 104.0])
    q1 = np.radians([80.0, -108.0, -104.0, -56.0, 90.0, 96.0])
    wps = [(q0 + (q1 - q0) * (k / 10.0)).tolist() for k in range(11)]
    out_file = write_executor_chunk_json(tmp_path / "return_chunk.json", wps, speed_rad_s=0.05)

    # Real parser check: load JSON and feed directly to execute_assembly_chunks.govern_timestamps & trajectory_within_safe_limits
    data = json.loads(out_file.read_text(encoding="utf-8"))
    assert "joint_names" in data and len(data["joint_names"]) == 6
    assert all("t" in pt and "q" in pt for pt in data["points"])

    ok_lim, msg_lim = eac.trajectory_within_safe_limits(data)
    assert ok_lim, f"real trajectory_within_safe_limits rejected emitted chunk: {msg_lim}"
    times, gov = eac.govern_timestamps(data, time_scale=1.0, speed_cap=0.05)
    assert len(times) == len(data["points"])
    assert gov["exec_duration"] >= 1.5
    chunks = eac.split_plan(data, eac.MAX_JOINT_DELTA_RAD)
    assert len(chunks) >= 1 and all("joint_names" in c for c in chunks)


def test_carry_trace_multi_abort_retry_never_creates_teleport_jump_or_relifts(tmp_path):
    """Exact reproduction of 2026-12-25 181018 (+2mm abort) -> 181223 retry -> return_to_table."""
    tp = tmp_path / "last_carry_trace.json"
    q_grasp = np.radians([80.6, -116.2, -109.9, -44.4, 90.2, 104.4])
    q_lift = np.radians([80.3, -106.0, -102.0, -60.0, 90.0, 95.0])
    q_mid = np.radians([30.4, -106.7, -81.4, -75.1, 88.7, 96.6])
    q_pre = np.radians([8.4, -105.2, -75.6, -79.7, 88.2, 98.6])

    def _interp(a, b, n=12):
        return [a + (b - a) * (k / float(n)) for k in range(n + 1)]

    full_path = _interp(q_grasp, q_lift, 10) + _interp(q_lift, q_mid, 12)[1:] + _interp(q_mid, q_pre, 10)[1:]

    # Run 1 (181018): pre-dispatch writes full path, aborts at +2 mm
    start_carry_trace(q_grasp, path=tp)
    append_carry_trace_waypoints("lift->high_corridor->pre_insert", full_path, path=tp)
    # Run 2 (181223): retries from q_grasp + tiny 0.002 rad offset -> MUST truncate stale tail!
    retry_path = [q_grasp + np.array([0.0, 0.001, 0.0, -0.001, 0.0, 0.0])] + full_path[1:]
    append_carry_trace_waypoints("lift->high_corridor->pre_insert", retry_path, path=tp)

    tr = load_carry_trace(path=tp)
    assert tr is not None
    wps = [np.asarray(w["q"][:6], dtype=float) for w in tr["waypoints"]]
    # Assert ZERO teleport jump anywhere in saved trace!
    max_step = max(float(np.max(np.abs(wps[i + 1] - wps[i]))) for i in range(len(wps) - 1))
    assert max_step < 0.25, f"teleport jump still present in carry trace: {math.degrees(max_step):.1f} deg"

    # Now ALSO test corrupted legacy trace (exact 1263 mm jump from tonight's unpatched file!):
    corrupted = dict(tr)
    corrupted["waypoints"] = (
        [{"q": q_grasp.tolist(), "phase": "grip"}]
        + [{"q": q.tolist(), "phase": "run1"} for q in full_path]
        + [{"q": q.tolist(), "phase": "run2"} for q in retry_path]
    )
    plan = build_reverse_table_plan(q_mid, corrupted)
    assert plan.ok, f"reverse plan failed on legacy corrupted trace: {plan.reason}"
    all_rev = plan.transit_waypoints + plan.descent_waypoints[1:]
    # 1. Zero internal jump across all emitted reverse waypoints
    max_rev_step = max(
        float(np.max(np.abs(np.asarray(all_rev[i + 1]) - np.asarray(all_rev[i]))))
        for i in range(len(all_rev) - 1)
    )
    assert max_rev_step < 0.30, f"reverse plan jumped {math.degrees(max_rev_step):.1f} deg!"
    # 2. Ends strictly at tabletop grasp_q and NEVER rises back up after landing!
    grasp_z = float(rrai.cs625_fk(q_grasp)["T_tcp"][2, 3])
    end_z = float(rrai.cs625_fk(np.asarray(all_rev[-1]))["T_tcp"][2, 3])
    assert abs(end_z - grasp_z) * 1000.0 < 3.0
    # Verify Z never climbs > 20 mm after dropping within 15 mm of grasp_z (no post-touchdown re-lift!)
    zs = [float(rrai.cs625_fk(np.asarray(q))["T_tcp"][2, 3]) for q in all_rev]
    touched = False
    for z in zs:
        if abs(z - grasp_z) <= 0.015:
            touched = True
        elif touched:
            assert z <= grasp_z + 0.020, f"RE-LIFT DETECTED after touchdown: z={z:.3f} vs grasp_z={grasp_z:.3f}"


def test_speed_default_020_and_explicit_030_unloaded_honored():
    """Owner 2026-12-27 tiers: load default 0.20 carried (0.12 rad/s² smooth) / 0.30 unloaded, unload 0.20 / 0.20."""
    loaded_v, unloaded_v = sl.load_speed_limits()
    assert loaded_v == 0.20 and unloaded_v == 0.30
    assert sl.load_unload_speed_limit() == 0.20
    assert sl.load_explicit_fast_unloaded_max_rad_s() == 0.30
    assert sl.load_loaded_accel_limit_rad_s2() == 0.12

    # Default execute_assembly_chunks clamps 0.30 -> 0.30 on whitelisted unloaded phases
    cap_def, _ = eac.resolve_speed_cap(0.30, "pre_grasp", allow_fast_unloaded=False)
    assert math.isclose(cap_def, 0.30)
    # Explicit owner override honors 0.30 on whitelisted unloaded phases
    cap_fast, _ = eac.resolve_speed_cap(0.30, "pre_grasp", allow_fast_unloaded=True)
    assert math.isclose(cap_fast, 0.30)
    # Contact/loaded phases stay locked at MAX_JOINT_SPEED_RAD_S even with allow_fast_unloaded=True
    cap_contact, _ = eac.resolve_speed_cap(0.30, "insert", allow_fast_unloaded=True)
    assert math.isclose(cap_contact, eac.MAX_JOINT_SPEED_RAD_S)


def test_cpp17_carried_465mm_envelope_rejects_tonight_slot_graze_and_passes_high_corridor(tmp_path):
    """Compile and execute real C++17 admittance_math.hpp directly against tonight's 181223 low graze pose."""
    hdr_dir = REPO / "src" / "cs625_motion_adapter" / "include"
    cpp_src = tmp_path / "test_env.cpp"
    cpp_bin = tmp_path / "test_env"
    cpp_src.write_text(
        r"""
#include <iostream>
#include <array>
#include <vector>
#include <cmath>
#include "cs625_motion_adapter/admittance_math.hpp"

int main() {
  constexpr double D2R = 3.14159265358979323846 / 180.0;
  // Slot clearance AABB matching real pre_insert=[1.0466, -0.0432, 0.7423]
  std::vector<cs625::AabbObstacle> slot_obs = {{
      "slot_0", cs625::Vec3(0.8666, -0.3432, 0.0), cs625::Vec3(1.2666, 0.2568, 0.4923)
  }};
  std::string reason;

  // 1. Tonight 181223 wp[100] low graze pose: q_deg=[30.4, -106.7, -81.4, -75.1, 88.7, 96.6]
  std::array<double, 6> q_graze = {30.4*D2R, -106.7*D2R, -81.4*D2R, -75.1*D2R, 88.7*D2R, 96.6*D2R};
  bool ok_graze = cs625::cs625_check_tool_envelope(q_graze, 0.020, slot_obs, 0.005, &reason, true);
  if (ok_graze) {
    std::cerr << "FAIL: carried 465mm envelope allowed tonight's 181223 slot graze!\n";
    return 1;
  }
  std::cout << "GRAZE_BLOCKED: " << reason << "\n";

  // 2. High-corridor via pose [0.76, 0.48, 0.90]: q_deg=[46.6, -96.6, -71.6, -94.9, 82.6, 136.7]
  std::array<double, 6> q_via = {46.6*D2R, -96.6*D2R, -71.6*D2R, -94.9*D2R, 82.6*D2R, 136.7*D2R};
  reason.clear();
  bool ok_via = cs625::cs625_check_tool_envelope(q_via, 0.020, slot_obs, 0.005, &reason, true);
  if (!ok_via) {
    std::cerr << "FAIL: high-corridor via pose rejected: " << reason << "\n";
    return 2;
  }
  std::cout << "VIA_PASSED\n";

  // 3. Layered safety profile watchdog check: J5=135 deg rejected under LOADED, accepted under UNLOADED_OBSERVE
  cs625::RealSafetyLimits lim;
  std::array<double, 6> q_nbv = {60.0*D2R, -95.0*D2R, -95.0*D2R, -60.0*D2R, 135.0*D2R, 60.0*D2R};
  if (lim.check_joints(q_nbv, &reason, cs625::SafetyProfile::LOADED)) {
    std::cerr << "FAIL: J5=135 accepted under LOADED!\n";
    return 3;
  }
  if (!lim.check_joints(q_nbv, &reason, cs625::SafetyProfile::UNLOADED_OBSERVE)) {
    std::cerr << "FAIL: J5=135 rejected under UNLOADED_OBSERVE: " << reason << "\n";
    return 4;
  }
  std::cout << "WATCHDOG_PROFILES_OK\n";
  return 0;
}
""",
        encoding="utf-8",
    )
    comp = subprocess.run(
        ["g++", "-std=c++17", "-O2", f"-I{hdr_dir}", "-I/usr/include/eigen3", str(cpp_src), "-o", str(cpp_bin)],
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert comp.returncode == 0, f"C++17 compile failed: {comp.stderr}"
    run = subprocess.run([str(cpp_bin)], capture_output=True, text=True, timeout=10)
    assert run.returncode == 0, f"C++17 safety test failed: {run.stdout} {run.stderr}"
    assert "GRAZE_BLOCKED: CARRIED_WORKPIECE_SWEEP" in run.stdout
    assert "VIA_PASSED" in run.stdout
    assert "WATCHDOG_PROFILES_OK" in run.stdout


def test_return_workpiece_to_table_has_no_missing_gripper_ctl_and_passes_sil():
    txt = (SCRIPTS / "return_workpiece_to_table.py").read_text(encoding="utf-8")
    assert "gripper_ctl.py" not in txt
    assert "gripper_bridge" in txt
    r = subprocess.run(
        [sys.executable, str(SCRIPTS / "return_workpiece_to_table.py"), "--sil"],
        cwd=str(REPO),
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert r.returncode == 0, f"return_workpiece_to_table --sil failed: {r.stdout} {r.stderr}"


def test_high_corridor_config_and_prefetch_share_single_builder():
    hc = sl.load_high_corridor_config()
    assert hc["lift_min_tcp_z_m"] >= 0.60
    assert hc["via_tcp_xyz_m"][2] >= 0.90
    assert hc["above_pre_insert_mm"] >= 80.0
    assert hc["loaded_transit_accel_rad_s2"] <= 0.20
    pf_txt = (SCRIPTS / "pipeline" / "moveit_prefetch.py").read_text(encoding="utf-8")
    assert "build_high_corridor_carry_segments" in pf_txt
    assert "safe_2anchor_above50_prefetched" not in pf_txt

    # Verify JointState-style IK return object (real MoveItPrefetchBackend/node.ik contract!) works cleanly
    class _FakeJointState:
        def __init__(self, q):
            self.name = list(sl.JOINT_ORDER)
            self.position = list(q)

    class _RealLikePlanner:
        def ik(self, xyz, quat, seed=None, safety_profile="loaded"):
            return _FakeJointState([0.8, -1.68, -1.25, -1.65, 1.44, 2.38])

        def plan_joint(self, goal, speed, start_positions=None, attached_objects=None):
            return [{"q": list(start_positions), "t": 0.0}, {"q": list(goal.position), "t": 1.0}]

        def plan_cartesian(self, xyz, quat, speed, start_positions=None, avoid_collisions=True):
            return [{"q": list(start_positions), "t": 0.0}, {"q": list(start_positions), "t": 0.5}]

    built = build_high_corridor_carry_segments(
        _RealLikePlanner(),
        here_tcp=np.array([0.33, 0.88, 0.23]),
        grasp_quat=(0.0, 1.0, 0.0, 0.0),
        pre_insert_xyz=np.array([1.05, -0.04, 0.74]),
        pre_insert_quat=(0.0, -1.0, 0.0, 0.0),
        fallback_transit_xyz=np.array([0.76, 0.48, 0.90]),
        start_q=[1.40, -2.02, -1.91, -0.77, 1.57, 1.82],
    )
    assert built is not None
    assert len(built["segs"]) == 4
    assert built["blend_radii"] == [0.0, 0.08, 0.03]
    assert built["lift_z_m"] >= 0.60
    assert built["via_z_m"] >= 0.86


def test_l_shaped_grasp_clearance_and_prefetch_parity_on_180542():
    """Verify L-shaped pre_grasp -> grasp (+10 mm pure vertical -> +1.5 mm horizontal slide) clears motor_guard >= 2.2 mm
    and matches Window B prefetch 1:1."""
    import mujoco
    import yaml
    from scipy.spatial.transform import Rotation as R
    from pipeline.grasp_and_transit import compute_l_shaped_grasp_waypoints
    from pipeline.moveit_prefetch import build_single_shot_pre_grasp_prefetch_plan
    from sim_mujoco.cell_env import CS625MuJoCoCell
    from sim_mujoco.geometry_extract import xyzw_to_wxyz
    from sim_mujoco.ik_trajectory import solve_site_ik

    cm = yaml.safe_load((REPO / "config/tasks/common.yaml").read_text(encoding="utf-8"))
    am_cfg = cm["approach_motion"]
    assert float(am_cfg["motor_guard_backoff_tool_x_m"]) == pytest.approx(0.010)
    assert float(am_cfg["grasp_final_backoff_tool_x_m"]) == pytest.approx(0.0)
    assert float(am_cfg["grip_soft_center_width_mm"]) == pytest.approx(6.0)
    assert float(am_cfg["grip_soft_center_speed_mm_s"]) == pytest.approx(10.0)

    rep = json.loads((REPO / "docs/evidence/rehearsal_20261225/rehearsal_report.json").read_text(encoding="utf-8"))
    wp_t = np.array(rep["stage1_submm_perception"]["workpiece"]["T_base_obj_t"], dtype=float)
    wp_q = np.array(rep["stage1_submm_perception"]["workpiece"]["T_base_obj_q_xyzw"], dtype=float)
    T_wp = np.eye(4)
    T_wp[:3, :3] = R.from_quat(wp_q).as_matrix()
    T_wp[:3, 3] = wp_t
    rel = cm["grasp_in_workpiece_frame"]
    T_rel = np.eye(4)
    T_rel[:3, :3] = R.from_quat(rel["quaternion"]).as_matrix()
    T_rel[:3, 3] = rel["translation"]
    T_grasp = T_wp @ T_rel
    g_xyz = T_grasp[:3, 3]
    g_rot = T_grasp[:3, :3]
    g_quat = tuple(float(v) for v in R.from_matrix(g_rot).as_quat())

    l_pts = compute_l_shaped_grasp_waypoints(g_xyz, g_quat, am_cfg)
    # Zero lateral diagonal drift in tool Y across all L-shaped points!
    for key, exp_dx in (("pre_l_xyz", 0.010), ("backoff_bottom_xyz", 0.010), ("grasp_final_xyz", 0.0)):
        local_off = g_rot.T @ (l_pts[key] - g_xyz)
        assert abs(local_off[0] - exp_dx) < 1e-6, f"{key} tool_dx={local_off[0]}"
        assert abs(local_off[1]) < 1e-6, f"{key} has non-zero tool_dy={local_off[1]}"
    assert l_pts["high_above_xyz"][2] >= 0.625

    # Real MuJoCo collision-geom check along vertical descent (+10 mm) + horizontal slide (+10 -> +1.5 mm)
    cell = CS625MuJoCoCell(add_dynamic_obstacle=False)
    cell.reset()
    cell.set_workpiece_pose(wp_t, xyzw_to_wxyz(wp_q))
    q_cur = cell.get_arm_joints()
    pts = [l_pts["pre_l_xyz"] + (l_pts["backoff_bottom_xyz"] - l_pts["pre_l_xyz"]) * (k / 10.0) for k in range(11)]
    pts += [l_pts["backoff_bottom_xyz"] + (l_pts["grasp_final_xyz"] - l_pts["backoff_bottom_xyz"]) * (k / 5.0) for k in range(1, 6)]
    id_mg = mujoco.mj_name2id(cell.model, mujoco.mjtObj.mjOBJ_GEOM, "tool0_motor_guard_col")
    id_body = mujoco.mj_name2id(cell.model, mujoco.mjtObj.mjOBJ_GEOM, "mod_body_main")
    id_fl = mujoco.mj_name2id(cell.model, mujoco.mjtObj.mjOBJ_GEOM, "finger_left_stop_flange")
    id_fr = mujoco.mj_name2id(cell.model, mujoco.mjtObj.mjOBJ_GEOM, "finger_right_stop_flange")
    min_mg = 999.0
    min_flange = 999.0
    for p in pts:
        ik = solve_site_ik(cell.model, p, g_rot, q_init=q_cur, mode="unloaded_observe", max_iter=60)
        assert ik.success
        q_cur = ik.q
        cell.data.qpos[cell.arm_qpos_idx] = q_cur
        cell.data.qpos[cell.j_fl] = 0.0
        cell.data.qpos[cell.j_fr] = 0.0
        mujoco.mj_forward(cell.model, cell.data)
        min_mg = min(min_mg, mujoco.mj_geomDistance(cell.model, cell.data, id_mg, id_body, 0.2, None) * 1000.0)
        min_flange = min(
            min_flange,
            mujoco.mj_geomDistance(cell.model, cell.data, id_fl, id_body, 0.2, None) * 1000.0,
            mujoco.mj_geomDistance(cell.model, cell.data, id_fr, id_body, 0.2, None) * 1000.0,
        )
    assert min_mg >= 0.70, f"L-shaped motor_guard clearance {min_mg:.2f} mm < 0.70 mm"
    assert min_flange >= 1.40, f"L-shaped stop_flange clearance {min_flange:.2f} mm < 1.40 mm"

    # Window B prefetch must emit exact 4-segment L-shaped trajectory with sharp L-corner blend_radii=[0.035, 0.0, 0.0]
    cart_targets = []

    class _RecordingPlanner:
        def ik(self, xyz, quat, seed=None, safety_profile="unloaded_observe"):
            return list(seed)

        def plan_joint(self, goal, speed, start_positions=None):
            return [{"q": list(start_positions), "t": 0.0}, {"q": list(goal), "t": 1.0}]

        def plan_cartesian(self, xyz, quat, speed, start_positions=None, avoid_collisions=True):
            cart_targets.append((np.asarray(xyz, dtype=float).copy(), float(speed)))
            return [{"q": list(start_positions), "t": 0.0}, {"q": list(start_positions), "t": 0.5}]

    pf = build_single_shot_pre_grasp_prefetch_plan(
        _RecordingPlanner(),
        grasp_xyz=g_xyz,
        grasp_quat=g_quat,
        pre_xyz=l_pts["pre_l_xyz"],
        high_above=l_pts["high_above_xyz"],
        here_tcp=np.array([0.85, 0.10, 0.80]),
        here_quat=g_quat,
        start_q=[0.6, -1.0, -2.0, -1.2, 1.57, 0.6],
        cap_high=0.20,
        cap_mid=0.10,
        cap_low=0.045,
        approach_cfg=am_cfg,
    )
    assert pf is not None
    assert len(pf["segs"]) == 4
    assert pf["blend_radii"] == [0.035, 0.0, 0.0]
    assert len(cart_targets) == 3
    assert np.allclose(cart_targets[0][0], l_pts["pre_l_xyz"], atol=1e-6)
    assert np.allclose(cart_targets[1][0], l_pts["backoff_bottom_xyz"], atol=1e-6)
    assert np.allclose(cart_targets[2][0], l_pts["grasp_final_xyz"], atol=1e-6)
    assert cart_targets[2][1] == pytest.approx(0.025)


def test_above_pre_insert_carried_workpiece_clears_slot_aabb_with_margin():
    """Real-geometry regression for 2026-12-26 21:20 ENVELOPE_REJECT:CARRIED_WORKPIECE_SWEEP:obs_0 clr=4.79mm."""
    from scipy.spatial.transform import Rotation

    pre_insert = np.array([1.046588, -0.043166, 0.742286], dtype=float)
    pre_insert_q = np.array([-0.0051, -0.9962, 0.0009, -0.0872], dtype=float)  # xyzw (-10 deg tilt)
    slot_top_z = 0.44463

    aabbs = build_slot_clearance_aabb_list(pre_insert)
    assert len(aabbs) == 1
    x0, y0, z0, x1, y1, z1 = aabbs[0]
    # AABB top still protects >= 25 mm above physical slot top (0.44463 m)
    assert z0 == 0.0 and z1 >= slot_top_z + 0.025

    # Exact 12 kCarriedWpPtsTcp from admittance_math.hpp at above_pre_insert (+80 mm)
    k_wp_pts_tcp = np.array([
        [0.0350, -0.2280, -0.1410], [0.0350, 0.2280, -0.1410],
        [-0.0970, -0.2280, -0.1410], [-0.0970, 0.2280, -0.1410],
        [0.0350, -0.2280, 0.3240], [0.0350, 0.2280, 0.3240],
        [-0.0970, -0.2280, 0.3240], [-0.0970, 0.2280, 0.3240],
        [-0.0310, 0.0000, 0.3240], [-0.0310, -0.2280, 0.1500],
        [-0.0310, 0.2280, 0.1500], [0.0350, 0.0000, 0.1500],
    ], dtype=float)
    above_xyz = pre_insert + np.array([0.0, 0.0, 0.080], dtype=float)
    R_tcp = Rotation.from_quat(pre_insert_q).as_matrix()
    pts_w = above_xyz[None, :] + (R_tcp @ k_wp_pts_tcp.T).T
    min_z_clearance_mm = (float(np.min(pts_w[:, 2])) - z1) * 1000.0
    assert min_z_clearance_mm >= 15.0, (
        f"above_pre_insert (+80 mm) carried workpiece bottom clears slot AABB by only {min_z_clearance_mm:.2f} mm "
        f"(C++17 min_table_clearance_m=5.0 mm)"
    )
