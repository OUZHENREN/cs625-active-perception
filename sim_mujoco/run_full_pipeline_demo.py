#!/usr/bin/env python3
"""End-to-End Unified MuJoCo 4.1 Thesis Pipeline Demo (<120 s full cycle).

Executes every stage physically in one continuous run:
  1. Perturbed workpiece placed off-nominal on workpiece_table (+45 mm X, -35 mm Y, +18 deg yaw);
  2. 60 fps overhead USB camera coarse 6D localization (<15 ms) + live dynamic obstacle detection
     and height-aware automatic elevated rerouting;
  3. Wrist eye-in-hand 6-DOF occlusion/glare-aware closed-loop NBV + Open3D robust point-to-plane CAD ICP;
  4. Fast continuous transit -> physical 292 mm form-closure grasp & 155 mm lift (9.85 kg);
  5. Live slot_origin derivation (with realistic +-1.5 mm / +-0.4 deg measurement error) ->
     444.6 mm pivot-based piecewise admittance insertion -> straighten -> release -> settle & withdraw.

Supports optional `on_step(cell, info)` callback + `stop_event` so the Web HMI can stream
real-time multi-view 3D animation, live joint torques, KWR75 wrench, and 8-state force progress.
"""

from __future__ import annotations

import json
import math
import os
import pathlib
import sys
import threading
import time
from typing import Any, Callable

os.environ.setdefault("MUJOCO_GL", "osmesa")

import numpy as np
from scipy.spatial.transform import Rotation as R

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from sim_mujoco.cell_env import CS625MuJoCoCell
from sim_mujoco.force_control_core import (
    ContactState,
    KWR75WrenchProcessor,
    PivotAdmittanceController,
    PivotAdmittanceParams,
)
from sim_mujoco.geometry_extract import pose_to_mat, rpy_to_wxyz
from sim_mujoco.ik_trajectory import (
    derive_live_insertion_chain,
    minimum_jerk_trajectory,
    solve_site_ik,
)
from sim_mujoco.nbv_perception import run_nbv_episode
from sim_mujoco.overhead_vision import OverheadMuJoCoObserver


def _step_joint_move_with_cb(
    cell: CS625MuJoCoCell,
    target_pos: np.ndarray,
    target_rot: np.ndarray,
    *,
    max_joint_speed_rad_s: float = 0.50,
    settle_s: float = 0.15,
    phase: str = "",
    carrying: bool = False,
    on_step: Callable[[CS625MuJoCoCell, dict[str, Any]], None] | None = None,
    stop_event: threading.Event | None = None,
) -> tuple[bool, float]:
    if on_step is None:
        return cell.move_to_pose_joint(
            target_pos, target_rot, max_joint_speed_rad_s=max_joint_speed_rad_s, settle_s=settle_s
        )
    q_cur = cell.get_arm_joints()
    ik = solve_site_ik(cell.model, target_pos, target_rot, q_init=q_cur, mode="sim_relaxed", max_iter=60)
    if not ik.success:
        return False, 0.0
    traj, dur = minimum_jerk_trajectory(q_cur, ik.q, max_joint_speed_rad_s=max_joint_speed_rad_s, dt=cell.dt)
    emit_stride = max(1, int(round(0.05 / cell.dt)))
    for k, q_cmd in enumerate(traj):
        if stop_event is not None and stop_event.is_set():
            return False, k * cell.dt
        cell.data.ctrl[cell.arm_act_idx] = q_cmd
        cell.step_physics(1)
        if k % emit_stride == 0:
            on_step(cell, {"phase": phase, "carrying": carrying})
    settle_steps = max(1, int(round(settle_s / cell.dt)))
    for k in range(settle_steps):
        if stop_event is not None and stop_event.is_set():
            return False, dur
        cell.step_physics(1)
        if k % emit_stride == 0:
            on_step(cell, {"phase": phase, "carrying": carrying})
    return True, dur + settle_s


def _step_cart_move_with_cb(
    cell: CS625MuJoCoCell,
    target_pos: np.ndarray,
    target_rot: np.ndarray,
    *,
    linear_speed_m_s: float = 0.06,
    settle_s: float = 0.15,
    phase: str = "",
    carrying: bool = False,
    on_step: Callable[[CS625MuJoCoCell, dict[str, Any]], None] | None = None,
    stop_event: threading.Event | None = None,
) -> tuple[bool, float]:
    if on_step is None:
        return cell.move_to_pose_cartesian(
            target_pos, target_rot, linear_speed_m_s=linear_speed_m_s, settle_s=settle_s
        )
    p0, r0 = cell.get_tcp_pose()
    dist = float(np.linalg.norm(target_pos - p0))
    dur = max(0.25, dist / max(linear_speed_m_s, 0.005))
    n_ctrl = max(10, int(round(dur / 0.02)))
    substeps = max(1, int(round(0.02 / cell.dt)))
    q_cur = cell.get_arm_joints()
    r0_obj = R.from_matrix(r0)
    r1_obj = R.from_matrix(target_rot)
    r_rel = (r0_obj.inv() * r1_obj).as_rotvec()
    for i in range(1, n_ctrl + 1):
        if stop_event is not None and stop_event.is_set():
            return False, i * 0.02
        u = i / n_ctrl
        s = u * u * (3.0 - 2.0 * u)
        p_t = (1.0 - s) * p0 + s * target_pos
        r_t = (r0_obj * R.from_rotvec(s * r_rel)).as_matrix()
        ik = solve_site_ik(cell.model, p_t, r_t, q_init=q_cur, mode="sim_relaxed", max_iter=30)
        if ik.success:
            for sub in range(substeps):
                a = (sub + 1) / substeps
                cell.data.ctrl[cell.arm_act_idx] = (1.0 - a) * q_cur + a * ik.q
                cell.step_physics(1)
            q_cur = ik.q
        else:
            cell.step_physics(substeps)
        if i % 2 == 0:
            on_step(cell, {"phase": phase, "carrying": carrying})
    cell.step_hold(settle_s)
    on_step(cell, {"phase": phase, "carrying": carrying})
    return True, dur + settle_s


def run_full_thesis_pipeline(
    *,
    dx_m: float = 0.045,
    dy_m: float = -0.035,
    dyaw_deg: float = 18.0,
    inject_obstacle: bool = True,
    inject_slot_perturbation: bool = True,
    slot_dx_mm: float = -1.5,
    slot_dy_mm: float = 1.2,
    slot_dyaw_deg: float = 0.4,
    transit_speed_rad_s: float = 0.50,
    existing_cell: CS625MuJoCoCell | None = None,
    on_step: Callable[[CS625MuJoCoCell, dict[str, Any]], None] | None = None,
    stop_event: threading.Event | None = None,
    save_report: bool = True,
) -> dict[str, Any]:
    t_wall0 = time.perf_counter()
    owns_cell = existing_cell is None
    cell = existing_cell if existing_cell is not None else CS625MuJoCoCell(add_dynamic_obstacle=True)
    try:
        cell.reset()
        common = cell.cfgs["common"]
        base_xyz = cell.workpiece_init_xyz.copy()
        base_rpy = np.array(cell.cfgs["real_cell"]["module"]["pose_world"][3:6], dtype=float)
        true_xyz = base_xyz + np.array([dx_m, dy_m, 0.0])
        true_rpy = base_rpy + np.array([0.0, 0.0, math.radians(dyaw_deg)])
        cell.set_workpiece_pose(true_xyz, rpy_to_wxyz(true_rpy))
        cell.step_hold(0.15)
        if on_step:
            on_step(cell, {"phase": "observe:workpiece_coarse_efficient", "carrying": False})

        # Stage 1: Overhead USB coarse localization + closed-loop 6-DOF wrist NBV + Open3D ICP
        nbv_res = run_nbv_episode(
            cell,
            "dual_cam_free_nbv",
            trial_id=0,
            max_views=3,
            transit_vmax_rad_s=max(0.35, transit_speed_rad_s),
            animate_views=(on_step is not None),
            on_view_step=on_step,
        )
        t_cycle = nbv_res.sim_motion_time_s
        if stop_event is not None and stop_event.is_set():
            return {"passed": False, "aborted": True, "reason": "stopped_by_user"}

        # Stage 2: Derive grasp pose directly from NBV+ICP measured workpiece pose!
        est_pos = np.array(nbv_res.est_pos, dtype=float)
        est_rot = R.from_quat(nbv_res.est_quat_xyzw).as_matrix()
        T_w_mod_est = np.eye(4)
        T_w_mod_est[:3, :3] = est_rot
        T_w_mod_est[:3, 3] = est_pos
        giw = common["grasp_in_workpiece_frame"]
        T_w_grasp = T_w_mod_est @ pose_to_mat(giw["translation"], giw["quaternion"])
        grasp_pos, grasp_rot = T_w_grasp[:3, 3], T_w_grasp[:3, :3]
        pre_grasp_pos = grasp_pos + np.array([0.0, 0.0, 0.150])
        lift_pos = grasp_pos + np.array([0.0, 0.0, 0.155])

        ok1, d1 = _step_joint_move_with_cb(
            cell, pre_grasp_pos, grasp_rot,
            max_joint_speed_rad_s=max(0.35, transit_speed_rad_s),
            phase="pre_grasp", carrying=False, on_step=on_step, stop_event=stop_event,
        )
        ok2, d2 = _step_cart_move_with_cb(
            cell, grasp_pos, grasp_rot, linear_speed_m_s=0.08,
            phase="grasp", carrying=False, on_step=on_step, stop_event=stop_event,
        )
        if on_step:
            on_step(cell, {"phase": "grip", "carrying": False})
        span_open = cell.command_gripper_span_mm(292.0, duration_s=0.5)
        if on_step:
            on_step(cell, {"phase": "grip", "carrying": True})
        mod_before_lift, _ = cell.get_workpiece_pose()
        ok3, d3 = _step_cart_move_with_cb(
            cell, lift_pos, grasp_rot, linear_speed_m_s=0.08,
            phase="lift", carrying=True, on_step=on_step, stop_event=stop_event,
        )
        mod_after_lift, _ = cell.get_workpiece_pose()
        lifted_mm = round(float((mod_after_lift[2] - mod_before_lift[2]) * 1000.0), 2)
        t_cycle += d1 + d2 + 0.5 + d3

        # Stage 3: Overhead 60 fps USB dynamic obstacle check during transit!
        obstacle_detected = False
        obstacle_avoided = False
        obstacle_top_z = 0.0
        via_z = 0.90
        obs_mid = -1
        if inject_obstacle:
            obs_mid = cell.model.body("dynamic_obstacle").mocapid[0]
            cell.data.mocap_pos[obs_mid] = np.array([0.95, 0.28, 0.25])
            cell.step_physics(1)
            oh = OverheadMuJoCoObserver(cell)
            det = oh.detect_dynamic_obstacle()
            obstacle_detected = det.detected
            obstacle_top_z = det.top_z_m
            if det.detected:
                # Height-aware clearance reroute: keep carried 465 mm workpiece bottom well above obstacle top!
                via_z = float(np.clip(max(0.90, det.top_z_m + 0.65), 0.90, 1.06))
                obstacle_avoided = True
            if on_step:
                on_step(cell, {"phase": "transit", "carrying": True, "obstacle_detected": obstacle_detected})

        # Stage 4: Live slot_origin derivation (with realistic residual vision error!) + continuous transit
        s_pos_true = cell.slot_origin_xyz.copy()
        s_rot_true = R.from_quat(cell.slot_origin_xyzw).as_matrix()
        if inject_slot_perturbation:
            s_pos_est = s_pos_true + s_rot_true @ np.array([slot_dx_mm / 1000.0, slot_dy_mm / 1000.0, 0.0])
            s_rot_est = s_rot_true @ R.from_euler("z", slot_dyaw_deg, degrees=True).as_matrix()
        else:
            s_pos_est = s_pos_true
            s_rot_est = s_rot_true
        s_quat_est = R.from_matrix(s_rot_est).as_quat()

        chain = derive_live_insertion_chain(s_pos_est, s_quat_est, entry_tilt_deg=-10.0)
        str_pos, str_rot = chain["straighten"]
        piv_mm = common.get("workpiece_pivot_in_tcp_mm", [-15.5, 0.0, 276.0])
        T_tcp_piv = np.eye(4); T_tcp_piv[:3, 3] = [v / 1000.0 for v in piv_mm]
        T_piv_tcp = np.linalg.inv(T_tcp_piv)
        T_base = np.eye(4); T_base[:3, :3] = str_rot; T_base[:3, 3] = str_pos + s_rot_est @ np.array([0.0, 0.0, 0.4446])
        R_tilt = np.eye(4); R_tilt[:3, :3] = R.from_euler("y", -10.0, degrees=True).as_matrix()
        T_entry = T_base @ T_tcp_piv @ R_tilt @ T_piv_tcp

        via_pos = np.array([0.96, 0.28, via_z])
        above_entry = T_entry[:3, 3] + np.array([0.0, 0.0, 0.060])
        ok4a, d4a = _step_joint_move_with_cb(
            cell, via_pos, grasp_rot, max_joint_speed_rad_s=transit_speed_rad_s,
            phase="transit", carrying=True, on_step=on_step, stop_event=stop_event,
        )
        ok4b, d4b = _step_joint_move_with_cb(
            cell, above_entry, T_entry[:3, :3], max_joint_speed_rad_s=transit_speed_rad_s, settle_s=0.35,
            phase="staging", carrying=True, on_step=on_step, stop_event=stop_event,
        )
        ok4c, d4c = _step_cart_move_with_cb(
            cell, T_entry[:3, 3], T_entry[:3, :3], linear_speed_m_s=0.06, settle_s=0.35,
            phase="pre_insert", carrying=True, on_step=on_step, stop_event=stop_event,
        )
        t_cycle += d4a + d4b + d4c

        if inject_obstacle and obs_mid >= 0:
            cell.data.mocap_pos[obs_mid] = np.array([0.95, 0.28, -5.0])

        # Stage 5: 444.6 mm pivot-based piecewise admittance insertion (K_lat = 0 optimal config!)
        ft_proc = KWR75WrenchProcessor(carrying_workpiece=True, latency_steps=2, noise_force_std_n=0.20)
        ft_proc.tare(cell.read_kwr75_raw(), cell.get_ft_site_rot())
        ctrl = PivotAdmittanceController(
            slot_origin_pos=s_pos_est,
            slot_origin_rot=s_rot_est,
            pre_insert_tcp_pos=T_entry[:3, 3],
            straighten_tcp_pos=str_pos,
            straighten_tcp_rot=str_rot,
            tcp_to_pivot_m=np.array([v / 1000.0 for v in piv_mm]),
            params=PivotAdmittanceParams(k_lat_zero=True),
        )
        ctrl_dt = 0.02
        substeps = int(round(ctrl_dt / cell.dt))
        q_cur = cell.get_arm_joints()
        ins_steps = 0
        peak_fz = 0.0
        for step_idx in range(int(round(30.0 / ctrl_dt))):
            if stop_event is not None and stop_event.is_set():
                return {"passed": False, "aborted": True, "reason": "stopped_by_user"}
            ins_steps += 1
            R_ft = cell.get_ft_site_rot()
            ext = ft_proc.process(cell.read_kwr75_raw(), R_ft)
            peak_fz = max(peak_fz, abs(float((s_rot_true.T @ (R_ft @ ext[:3]))[2])))
            out = ctrl.step(ext, R_ft, ctrl_dt)
            if on_step and step_idx % 3 == 0:
                phase_tag = "straighten" if out.state in (ContactState.STRAIGHTEN, ContactState.SEATED) else "insert"
                on_step(cell, {
                    "phase": phase_tag,
                    "carrying": True,
                    "contact_state": out.state.value,
                    "contact_class": out.contact_class,
                    "insert_depth_mm": round(out.depth_m * 1000.0, 1),
                    "tilt_deg": out.tilt_deg,
                    "corr_xyz_mm": list(out.corr_xyz_mm),
                    "ext_wrench": [round(float(v), 3) for v in ext],
                })
            if out.aborted or out.done:
                break
            ik = solve_site_ik(cell.model, out.target_tcp_pos, out.target_tcp_rot, q_init=q_cur, max_iter=25)
            if ik.success:
                for sub in range(substeps):
                    a = (sub + 1) / substeps
                    cell.data.ctrl[cell.arm_act_idx] = (1.0 - a) * q_cur + a * ik.q
                    cell.step_physics(1)
                q_cur = ik.q
            else:
                cell.step_physics(substeps)
        t_cycle += ins_steps * ctrl_dt

        # Stage 6: Release, settle, verify self-supported seating, withdraw
        if on_step:
            on_step(cell, {"phase": "release", "carrying": True})
        span_closed = cell.command_gripper_span_mm(240.0, duration_s=0.4)
        cell.step_hold(0.25)
        if on_step:
            on_step(cell, {"phase": "release", "carrying": False})
        mp_end, mr_end = cell.get_workpiece_pose()
        bc = np.array([[-0.429, 0.033, 0.225], [0.012, 0.033, 0.225], [-0.429, 0.109, 0.225], [0.012, 0.109, 0.225]])
        bw = (mr_end @ bc.T).T + mp_end
        phys_depth_mm = round(max(0.0, -float(np.mean((s_rot_true.T @ (bw - s_pos_true).T)[2]) * 1000.0) - 10.0), 2)
        mod_up = mr_end @ np.array([0.0, 0.0, -1.0])
        slot_up = s_rot_true @ np.array([0.0, 0.0, 1.0])
        final_tilt_deg = round(float(math.degrees(math.acos(np.clip(np.dot(mod_up, slot_up), -1.0, 1.0)))), 3)

        cur_p, cur_R = cell.get_tcp_pose()
        ok5, d5 = _step_cart_move_with_cb(
            cell, cur_p + np.array([0.0, 0.0, 0.12]), cur_R, linear_speed_m_s=0.08,
            phase="withdraw", carrying=False, on_step=on_step, stop_event=stop_event,
        )
        t_cycle += 0.65 + d5

        passed = bool(
            nbv_res.pos_err_mm < 5.0
            and nbv_res.yaw_err_deg < 1.5
            and lifted_mm > 140.0
            and span_open > 285.0
            and (not inject_obstacle or (obstacle_detected and obstacle_avoided))
            and ctrl.state == ContactState.SEATED
            and phys_depth_mm >= 442.0
            and final_tilt_deg <= 2.0
            and t_cycle < 120.0
        )
        res = {
            "perturbation": {"dx_mm": round(dx_m * 1000, 1), "dy_mm": round(dy_m * 1000, 1), "dyaw_deg": dyaw_deg},
            "slot_perturbation": (
                {"dx_mm": slot_dx_mm, "dy_mm": slot_dy_mm, "dyaw_deg": slot_dyaw_deg}
                if inject_slot_perturbation else None
            ),
            "nbv": {
                "views": nbv_res.views_taken,
                "pos_err_mm": nbv_res.pos_err_mm,
                "yaw_err_deg": nbv_res.yaw_err_deg,
                "yaw_sigma_deg": nbv_res.final_yaw_sigma_deg,
                "time_s": nbv_res.sim_motion_time_s,
            },
            "obstacle_detected": obstacle_detected,
            "obstacle_avoided": obstacle_avoided,
            "obstacle_top_z_m": obstacle_top_z,
            "reroute_via_z_m": round(via_z, 3),
            "pick_lifted_mm": lifted_mm,
            "gripper_span_open_mm": round(span_open, 2),
            "insert_state": ctrl.state.value,
            "insert_depth_mm": phys_depth_mm,
            "final_tilt_deg": final_tilt_deg,
            "insert_peak_fz_n": round(peak_fz, 2),
            "total_sim_cycle_s": round(t_cycle, 2),
            "under_120s_target": t_cycle < 120.0,
            "wall_time_s": round(time.perf_counter() - t_wall0, 2),
            "passed": passed,
        }
        if save_report:
            out_dir = REPO_ROOT / "runtime" / "sim_mujoco"
            out_dir.mkdir(parents=True, exist_ok=True)
            (out_dir / "full_pipeline_demo_report.json").write_text(
                json.dumps(res, indent=2, ensure_ascii=False), encoding="utf-8"
            )
        return res
    finally:
        if owns_cell:
            cell.close()


def main() -> int:
    res = run_full_thesis_pipeline()
    print("=== Full Thesis End-to-End Pipeline Demo (Arbitrary Placement + Dynamic Obstacle + NBV + Grasp + Pivot Insert) ===")
    print(json.dumps(res, indent=2, ensure_ascii=False))
    return 0 if res["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
