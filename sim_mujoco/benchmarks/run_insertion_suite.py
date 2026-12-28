#!/usr/bin/env python3
"""24-core MuJoCo 4.1 Insertion Benchmark (A1 vs A2 vs B) + Efficiency Speed-Up Tiers.

Runs paired Common Random Numbers (CRN) trials of the full 444.6 mm wedge-slot insertion:
  - A1: Fixed nominal pose open-loop straight insertion (keeps -10 deg tilt -> jams on wedge)
  - A2: Perturbed visual-estimate open-loop straight insertion (no force feedback)
  - B : KWR75 online gravity comp + contact FSM + piecewise pivot-based admittance
        (about independent pivot (-46, 0, 375.5) mm, K_z = 0, progressive tilt -10 -> -1.5 -> 0 deg,
        bottom +-1-2 mm Y-relief, simulated 40 ms RS485/servo latency + KWR75 sensor noise)
  - B_klat0 (optional ablation): B with K_x = K_y = 0

Also benchmarks:
  - Full-arm end-to-end physical pick -> fast continuous transit -> pivot insertion -> release!
  - Efficiency speed-up tiers (0.10 / 0.20 / 0.35 / 0.50 / 0.70 rad/s) with real_strict re-screening!
"""

from __future__ import annotations

import argparse
import concurrent.futures
import json
import math
import os
import pathlib
import sys
import time
from dataclasses import asdict, dataclass
from typing import Any

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation as R

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from sim_mujoco.cell_env import CS625MuJoCoCell
from sim_mujoco.force_control_core import (
    ContactState,
    KWR75WrenchProcessor,
    PivotAdmittanceController,
    PivotAdmittanceParams,
)
from sim_mujoco.geometry_extract import pose_to_mat
from sim_mujoco.ik_trajectory import (
    minimum_jerk_trajectory,
    screen_trajectory_for_real,
    solve_site_ik,
)


def wilson_ci_95(successes: int, total: int) -> tuple[float, float]:
    if total <= 0:
        return (0.0, 0.0)
    z = 1.959963984540054
    p = successes / total
    denom = 1.0 + z * z / total
    center = (p + z * z / (2.0 * total)) / denom
    half = z * math.sqrt((p * (1.0 - p) + z * z / (4.0 * total)) / total) / denom
    return (round(max(0.0, center - half), 4), round(min(1.0, center + half), 4))


@dataclass
class InsertionTrialResult:
    arm: str
    trial_id: int
    dx_mm: float
    dy_mm: float
    dyaw_deg: float
    dpitch_deg: float
    success: bool
    aborted: bool
    abort_reason: str
    final_depth_mm: float
    final_tilt_deg: float
    peak_fz_n: float
    peak_fy_n: float
    peak_my_nm: float
    sim_time_s: float
    fsm_counts: dict[str, int]
    confusion: dict[str, int]


def run_insertion_trial(
    arm: str,
    trial_id: int,
    dx_mm: float,
    dy_mm: float,
    dyaw_deg: float,
    dpitch_deg: float,
    *,
    latency_ms: float = 40.0,
    noise_f_n: float = 0.25,
    noise_m_nm: float = 0.015,
    k_lat_zero: bool = False,
    control_hz: float = 50.0,
    floor_dz_mm: float = 0.0,
    slot_friction_mu: float = 0.12,
    servo_tau_s: float = 0.22,
    ft_rate_hz: float = 50.0,
) -> InsertionTrialResult:
    """Execute one 444.6 mm rigid-aluminum insertion trial under 220 ms servo lag for arm in {A1, A2, B, B_klat0, C_RL}."""
    cell = CS625MuJoCoCell(slot_friction_mu=slot_friction_mu, floor_dz_mm=floor_dz_mm)
    try:
        # True slot pose sits at cell.slot_origin; vision estimate has perturbation (dx, dy, dyaw, dpitch)
        s_pos_true = cell.slot_origin_xyz.copy()
        s_rot_true = R.from_quat(cell.slot_origin_xyzw).as_matrix()

        if arm == "A1":
            # Fixed nominal pose: no live vision correction, experiences full physical slot drift!
            dR = R.from_euler("zyx", [dyaw_deg, dpitch_deg, 0.0], degrees=True).as_matrix()
            s_pos_est = s_pos_true + s_rot_true @ np.array([dx_mm / 1000.0, dy_mm / 1000.0, 0.0])
            s_rot_est = s_rot_true @ dR
        else:
            # Visual-guided estimate with residual camera/ICP error (dx, dy, dyaw, dpitch)
            dR = R.from_euler("zyx", [dyaw_deg, dpitch_deg, 0.0], degrees=True).as_matrix()
            s_pos_est = s_pos_true + s_rot_true @ np.array([dx_mm / 1000.0, dy_mm / 1000.0, 0.0])
            s_rot_est = s_rot_true @ dR

        params = PivotAdmittanceParams.from_common_yaml(include_bench_y_bias=False, use_spline=True)
        if k_lat_zero or arm == "B_klat0":
            params.k_lat_zero = True
            params.K_xyz = (0.0, 0.0, 0.0)
        entry_dx_offset_m = (
            float(params.nominal_spline_knots[0][1]) / 1000.0
            if params.nominal_spline_knots
            else 0.0
        )
        setup = cell.setup_grasped_at_pre_insert(
            slot_pos_est=s_pos_est,
            slot_rot_est=s_rot_est,
            entry_tilt_deg=params.entry_tilt_deg,
            entry_dx_offset_m=entry_dx_offset_m,
        )
        ctrl_dt = 1.0 / control_hz
        substeps = max(1, int(round(ctrl_dt / cell.dt)))
        latency_steps = int(round((latency_ms / 1000.0) / ctrl_dt))

        rng = np.random.default_rng(10000 + trial_id)
        ft_proc = KWR75WrenchProcessor(
            carrying_workpiece=True,
            latency_steps=latency_steps,
            noise_force_std_n=noise_f_n,
            noise_torque_std_nm=noise_m_nm,
            rng=rng,
        )
        # Free-space tare at entry pose
        ft_proc.tare(cell.read_kwr75_raw(), cell.get_ft_site_rot())

        rl_policy = None
        if arm == "C_RL":
            from sim_mujoco.rl_variable_damping import load_trained_rl_policy
            rl_policy = load_trained_rl_policy()
            if rl_policy is not None:
                rl_policy.reset()
        ctrl = PivotAdmittanceController(
            slot_origin_pos=setup["slot_pos_est"],
            slot_origin_rot=setup["slot_rot_est"],
            pre_insert_tcp_pos=setup["start_tcp_pos"],
            straighten_tcp_pos=setup["straighten_tcp_pos"],
            straighten_tcp_rot=setup["straighten_tcp_rot"],
            tcp_to_pivot_m=setup["tcp_to_pivot_m"],
            params=params,
            admittance_policy_fn=rl_policy,
        )

        peak_fz = 0.0
        peak_fy = 0.0
        peak_my = 0.0
        aborted = False
        abort_reason = ""
        fsm_counts: dict[str, int] = {}
        confusion: dict[str, int] = {}
        max_steps = int(round(115.0 / ctrl_dt))
        q_cur = cell.get_arm_joints()
        q_act = q_cur.copy()
        zoh_period_s = (1.0 / float(ft_rate_hz)) if float(ft_rate_hz) > 0.0 else 0.0
        zoh_accum_s = zoh_period_s
        held_raw_w = cell.read_kwr75_raw()
        overforce_open = 0

        for step_i in range(max_steps):
            if zoh_period_s > 0.0:
                zoh_accum_s += ctrl_dt
                if zoh_accum_s >= zoh_period_s - 1e-9:
                    zoh_accum_s = zoh_accum_s % zoh_period_s
                    held_raw_w = cell.read_kwr75_raw()
                raw_w = held_raw_w
            else:
                raw_w = cell.read_kwr75_raw()
            R_ft = cell.get_ft_site_rot()
            ext_w = ft_proc.process(raw_w, R_ft)

            # Monitor real forces in true slot frame for fair apples-to-apples grading
            f_world = R_ft @ ext_w[:3]
            m_world = R_ft @ ext_w[3:]
            f_slot = s_rot_true.T @ f_world
            m_slot = s_rot_true.T @ m_world
            peak_fz = max(peak_fz, abs(float(f_slot[2])))
            peak_fy = max(peak_fy, abs(float(f_slot[1])))
            peak_my = max(peak_my, abs(float(m_slot[1])))

            done_now = False
            if arm in ("A1", "A2"):
                # Open-loop baselines WITHOUT force compliance:
                #   A1: Open-loop vertical straight-down descent (no -10 deg inclined baseline, jams against slot wedge/back wall)
                #   A2: Open-loop -10 deg inclined descent + open-loop +10 deg bottom pivot straighten (zero force feedback)
                f_mag = float(np.linalg.norm(f_slot))
                if f_mag > params.abort_force_n:
                    overforce_open += 1
                    if overforce_open >= params.abort_hold_steps:
                        aborted = True
                        abort_reason = f"open-loop jam |F|={f_mag:.1f}N at depth={ctrl.depth_m*1000:.1f}mm"
                        break
                else:
                    overforce_open = 0

                if ctrl.depth_m < params.stroke_m:
                    ctrl.depth_m = min(params.stroke_m, ctrl.depth_m + params.nominal_feed_m_s * ctrl_dt)
                    ctrl.tilt_deg = params.entry_tilt_deg
                    if arm == "A1":
                        # Naive straight vertical descent from entry pose (ignores -10 deg inclined track)
                        rem_z = params.stroke_m - ctrl.depth_m
                        dx_entry = -params.stroke_m * math.tan(math.radians(abs(params.entry_tilt_deg)))
                        t_pos, t_rot = ctrl._compose_tcp_from_pivot(
                            ctrl.depth_m,
                            ctrl.tilt_deg,
                            np.array([dx_entry - (-max(0.0, rem_z) * math.tan(math.radians(abs(params.entry_tilt_deg)))), 0.0, 0.0]),
                        )
                    else:
                        t_pos, t_rot = ctrl._compose_tcp_from_pivot(ctrl.depth_m, ctrl.tilt_deg, np.zeros(3))
                    state_label = ContactState.WEDGE_SLIDE
                else:
                    ctrl._straighten_progress = min(1.0, ctrl._straighten_progress + ctrl_dt / 2.2)
                    s = ctrl._straighten_progress
                    eased = s * s * (3.0 - 2.0 * s)
                    ctrl.tilt_deg = (1.0 - eased) * params.entry_tilt_deg
                    t_pos, t_rot = ctrl._compose_tcp_from_pivot(ctrl.depth_m, ctrl.tilt_deg, np.zeros(3))
                    state_label = ContactState.STRAIGHTEN if ctrl._straighten_progress < 1.0 else ContactState.SEATED
                    if ctrl._straighten_progress >= 1.0:
                        break
                fsm_counts[state_label.value] = fsm_counts.get(state_label.value, 0) + 1
            else:
                pause_feed_now = False
                feed_throttle_now = 1.0
                if servo_tau_s > 0.05:
                    q_lag_now = float(np.max(np.abs(q_cur - q_act)))
                    cmd_pos_now = ctrl._compose_tcp_from_pivot(
                        ctrl.depth_m, ctrl.tilt_deg, ctrl.e_xyz,
                        math.degrees(ctrl.e_rz), math.degrees(ctrl.e_rx),
                    )[0]
                    lag_mm_now = float(np.linalg.norm(cell.get_tcp_pose()[0] - cmd_pos_now) * 1000.0)
                    in_contact_now = (
                        (ctrl.depth_m < 0.095) or (ctrl.depth_m >= 0.390)
                        or float(np.linalg.norm(ext_w[:3])) >= 3.0
                        or float(np.linalg.norm(ext_w[3:])) >= 0.9
                        or ctrl.state == ContactState.RIM_SEARCH
                    )
                    if in_contact_now:
                        feed_throttle_now = float(np.clip(1.0 - max(0.0, lag_mm_now - 2.6) / 1.5, 0.0, 1.0))
                        pause_feed_now = (lag_mm_now > 2.8) or (q_lag_now > 0.015)
                    else:
                        v_cmd_mm_s = max(float(ctrl._smooth_base_feed) * 1000.0, 2.0)
                        lag_allow_mm = min(2.5 + 0.90 * v_cmd_mm_s * float(servo_tau_s), 4.8)
                        feed_throttle_now = float(np.clip(1.0 - max(0.0, lag_mm_now - lag_allow_mm) / 2.2, 0.0, 1.0))
                        pause_feed_now = (lag_mm_now > lag_allow_mm + 2.2) or (q_lag_now > 0.020)
                out = ctrl.step(
                    ext_w, R_ft, ctrl_dt,
                    raw_moment_norm_nm=float(np.linalg.norm(raw_w[3:])),
                    pause_feed=pause_feed_now,
                    feed_throttle=feed_throttle_now,
                )
                t_pos, t_rot = out.target_tcp_pos, out.target_tcp_rot
                fsm_counts[out.state.value] = fsm_counts.get(out.state.value, 0) + 1

                # Record decoupled real-time contact classifier vs MuJoCo <contact> ground-truth confusion cell
                gt = cell.get_slot_contact_truth()["label"]
                pred_bucket = out.contact_class if out.contact_class != "JAM_ABORT" else "WALL_CONTACT"
                ckey = f"gt:{gt}|pred:{pred_bucket}"
                confusion[ckey] = confusion.get(ckey, 0) + 1

                if out.aborted:
                    aborted = True
                    abort_reason = out.abort_reason
                    break
                done_now = out.done

            ik = solve_site_ik(cell.model, t_pos, t_rot, q_init=q_cur, mode="sim_relaxed", max_iter=30)
            if ik.success:
                if servo_tau_s > 1e-4:
                    sub_alpha = cell.dt / (float(servo_tau_s) + cell.dt)
                    for sub in range(substeps):
                        a = (sub + 1) / substeps
                        q_des_sub = (1.0 - a) * q_cur + a * ik.q
                        q_act = q_act + sub_alpha * (q_des_sub - q_act)
                        cell.data.ctrl[cell.arm_act_idx] = q_act
                        cell.step_physics(1)
                else:
                    for sub in range(substeps):
                        a = (sub + 1) / substeps
                        cell.data.ctrl[cell.arm_act_idx] = (1.0 - a) * q_cur + a * ik.q
                        cell.step_physics(1)
                    q_act = ik.q.copy()
                q_cur = ik.q
            else:
                cell.step_physics(substeps)
            if done_now:
                if servo_tau_s > 1e-4:
                    sub_alpha = cell.dt / (float(servo_tau_s) + cell.dt)
                    for _ in range(int(round(0.50 / cell.dt))):
                        q_act = q_act + sub_alpha * (q_cur - q_act)
                        cell.data.ctrl[cell.arm_act_idx] = q_act
                        cell.step_physics(1)
                else:
                    cell.step_hold(0.30)
                break

        # Release fingers (292 -> 240 mm) and settle 0.30 s if seated cleanly -> verify physical self-supported seating!
        seated_ok = (ctrl.state == ContactState.SEATED) if arm not in ("A1", "A2") else (ctrl._straighten_progress >= 0.99)
        if seated_ok and not aborted:
            cell.set_payload_compensation(False)
            cell.command_gripper_span_mm(240.0, duration_s=0.35)
            cur_p, cur_r = cell.get_tcp_pose()
            cell.move_to_pose_cartesian(cur_p + np.array([0.0, 0.0, 0.06]), cur_r, linear_speed_m_s=0.08, settle_s=0.25)

        # Measure actual physical workpiece seating depth & verticality in true slot frame AFTER release & settle!
        mod_pos, mod_rot = cell.get_workpiece_pose()
        bot_corners_mod = np.array([
            [-0.429, 0.033, 0.225],
            [ 0.012, 0.033, 0.225],
            [-0.429, 0.109, 0.225],
            [ 0.012, 0.109, 0.225],
        ])
        bot_world = (mod_rot @ bot_corners_mod.T).T + mod_pos
        bot_slot_z_mm = float(np.mean((s_rot_true.T @ (bot_world - s_pos_true).T)[2]) * 1000.0)
        # Slot mouth is at z_slot = -10 mm; rigid aluminum floor is at z_slot = -459.64 + floor_dz_mm (nominal stroke 449.64 mm)
        physical_depth_mm = round(max(0.0, -bot_slot_z_mm - 10.0), 2)
        expected_depth_mm = 449.64 - float(floor_dz_mm)
        final_depth_mm = physical_depth_mm
        # Actual verticality error of workpiece -Z axis vs slot +Z axis
        mod_up_world = mod_rot @ np.array([0.0, 0.0, -1.0])
        slot_up_world = s_rot_true @ np.array([0.0, 0.0, 1.0])
        tilt_err_deg = float(math.degrees(math.acos(np.clip(np.dot(mod_up_world, slot_up_world), -1.0, 1.0))))

        success = (
            not aborted
            and seated_ok
            and abs(physical_depth_mm - expected_depth_mm) <= 2.0
            and tilt_err_deg <= 1.5
            and peak_fz <= params.abort_force_n + 3.0
        )
        return InsertionTrialResult(
            arm=arm,
            trial_id=trial_id,
            dx_mm=round(dx_mm, 3),
            dy_mm=round(dy_mm, 3),
            dyaw_deg=round(dyaw_deg, 3),
            dpitch_deg=round(dpitch_deg, 3),
            success=success,
            aborted=aborted,
            abort_reason=abort_reason,
            final_depth_mm=final_depth_mm,
            final_tilt_deg=round(tilt_err_deg, 3),
            peak_fz_n=round(peak_fz, 2),
            peak_fy_n=round(peak_fy, 2),
            peak_my_nm=round(peak_my, 3),
            sim_time_s=round((step_i + 1) * ctrl_dt, 2),
            fsm_counts=fsm_counts,
            confusion=confusion,
        )
    finally:
        cell.close()


def _worker_star(args):
    return run_insertion_trial(*args)


def run_efficiency_speedup_benchmark() -> list[dict[str, Any]]:
    """Benchmark long-distance transit speed-up tiers (0.10 -> 0.70 rad/s) & real_strict screening."""
    cell = CS625MuJoCoCell()
    try:
        common = cell.cfgs["common"]
        grasp_pos = np.array(common["grasp"], dtype=float)
        grasp_rot = R.from_quat(common["grasp_q"]).as_matrix()
        lift_pos = grasp_pos + np.array([0.0, 0.0, 0.155])
        pre_ins_pos = np.array(common["pre_insert"], dtype=float)
        pre_ins_rot = R.from_quat(common["pre_insert_q"]).as_matrix()

        ik_lift = solve_site_ik(cell.model, lift_pos, grasp_rot, mode="real_strict")
        ik_pre = solve_site_ik(cell.model, pre_ins_pos, pre_ins_rot, q_init=ik_lift.q, mode="real_strict")

        results = []
        # Conservative chunked baseline (4 chunks with 1.0 s dwell + MoveIt planning overhead) vs continuous tiers
        for tier_name, vmax, chunks, dwell_s in (
            ("safe_chunked_0.10", 0.10, 4, 1.0),
            ("real_hard_0.20", 0.20, 1, 0.1),
            ("tier1_0.35_continuous", 0.35, 1, 0.05),
            ("tier2_0.50_continuous", 0.50, 1, 0.05),
            ("tier3_0.70_continuous", 0.70, 1, 0.05),
        ):
            traj, dur = minimum_jerk_trajectory(ik_lift.q, ik_pre.q, max_joint_speed_rad_s=vmax, dt=cell.dt)
            scr = screen_trajectory_for_real(cell.model, traj, cell.dt, speed_cap_rad_s=vmax)
            total_dur = dur + chunks * dwell_s
            results.append({
                "tier": tier_name,
                "max_joint_speed_rad_s": vmax,
                "chunks": chunks,
                "motion_time_s": round(dur, 2),
                "total_transit_time_s": round(total_dur, 2),
                "real_limits_ok": len(scr.real_limit_violations) == 0,
                "wrist_flip": scr.wrist_flip_detected,
                "collision_steps": scr.collision_steps,
                "screen_passed": scr.passed,
            })
        return results
    finally:
        cell.close()


def run_end_to_end_pick_and_insert_demo() -> dict[str, Any]:
    """Full-arm physical pick from workpiece_table -> fast transit -> 444.6 mm pivot insertion -> release."""
    cell = CS625MuJoCoCell()
    try:
        common = cell.cfgs["common"]
        cell.step_hold(0.20)
        mod_pos, mod_rot = cell.get_workpiece_pose()
        T_w_mod = np.eye(4)
        T_w_mod[:3, :3] = mod_rot
        T_w_mod[:3, 3] = mod_pos
        giw = common["grasp_in_workpiece_frame"]
        T_w_grasp = T_w_mod @ pose_to_mat(giw["translation"], giw["quaternion"])
        grasp_raw, grasp_rot = T_w_grasp[:3, 3], T_w_grasp[:3, :3]
        grasp_backoff = grasp_raw + grasp_rot @ np.array([0.0100, 0.0, 0.0])
        grasp_pos = grasp_raw + grasp_rot @ np.array([0.0015, 0.0, 0.0])
        pre_grasp_pos = grasp_backoff + np.array([0.0, 0.0, 0.150])
        lift_pos = grasp_pos + np.array([0.0, 0.0, 0.165])

        t_total = 0.0
        ok1, d1 = cell.move_to_pose_joint(pre_grasp_pos, grasp_rot, max_joint_speed_rad_s=0.60)
        t_total += d1
        ok2a, d2a = cell.move_to_pose_cartesian(grasp_backoff, grasp_rot, linear_speed_m_s=0.07)
        ok2b, d2b = cell.move_to_pose_cartesian(grasp_pos, grasp_rot, linear_speed_m_s=0.03)
        ok2 = ok2a and ok2b
        t_total += d2a + d2b
        span_open = cell.command_gripper_span_mm(292.0, duration_s=0.5)
        cell.set_payload_compensation(True)
        t_total += 0.5
        ok3, d3 = cell.move_to_pose_cartesian(lift_pos, grasp_rot, linear_speed_m_s=0.08)
        t_total += d3
        mod_after_lift, _ = cell.get_workpiece_pose()
        picked_lift_mm = round(float((mod_after_lift[2] - mod_pos[2]) * 1000.0), 2)

        # Live slot derivation -> high-speed continuous transit to pre_insert (0.50 rad/s!)
        s_pos = cell.slot_origin_xyz
        s_rot = R.from_quat(cell.slot_origin_xyzw).as_matrix()
        # Use exact depth=0 entry pose aligned to 2026-12-28 common.yaml 11-pt spline
        e2e_params = PivotAdmittanceParams.from_common_yaml(include_bench_y_bias=False, use_spline=True)
        from sim_mujoco.ik_trajectory import derive_live_insertion_chain
        chain = derive_live_insertion_chain(s_pos, cell.slot_origin_xyzw, entry_tilt_deg=e2e_params.entry_tilt_deg)
        str_pos, str_rot = chain["straighten"]
        piv_mm = common.get("workpiece_pivot_in_tcp_mm", [-15.5, 0.0, 276.0])
        T_tcp_piv = np.eye(4); T_tcp_piv[:3, 3] = [v / 1000.0 for v in piv_mm]
        T_piv_tcp = np.linalg.inv(T_tcp_piv)
        dx_incl = -0.4446 * math.tan(math.radians(abs(e2e_params.entry_tilt_deg))) + (
            float(e2e_params.nominal_spline_knots[0][1]) / 1000.0
            if e2e_params.nominal_spline_knots
            else 0.0
        )
        T_base = np.eye(4); T_base[:3, :3] = str_rot; T_base[:3, 3] = str_pos + s_rot @ np.array([dx_incl, 0.0, 0.4446])
        R_tilt = np.eye(4); R_tilt[:3, :3] = R.from_euler("y", e2e_params.entry_tilt_deg, degrees=True).as_matrix()
        T_entry = T_base @ T_tcp_piv @ R_tilt @ T_piv_tcp

        # Safe elevated staging above slot mouth (+60 mm clearance over slot_wall_y_pos!)
        via_pos = np.array([0.96, 0.28, 0.90])
        above_entry = T_entry[:3, 3] + np.array([0.0, 0.0, 0.060])
        ok4a, d4a = cell.move_to_pose_joint(via_pos, grasp_rot, max_joint_speed_rad_s=0.50)
        ok4b, d4b = cell.move_to_pose_joint(above_entry, T_entry[:3, :3], max_joint_speed_rad_s=0.50, settle_s=0.35)
        ok4c, d4c = cell.move_to_pose_cartesian(T_entry[:3, 3], T_entry[:3, :3], linear_speed_m_s=0.06, settle_s=0.35)
        t_total += d4a + d4b + d4c

        # Run 444.6 mm pivot admittance insertion under realistic 220 ms servo lag
        ft_proc = KWR75WrenchProcessor(carrying_workpiece=True, latency_steps=2, noise_force_std_n=0.2)
        ft_proc.tare(cell.read_kwr75_raw(), cell.get_ft_site_rot())
        ctrl = PivotAdmittanceController(
            slot_origin_pos=s_pos,
            slot_origin_rot=s_rot,
            pre_insert_tcp_pos=T_entry[:3, 3],
            straighten_tcp_pos=str_pos,
            straighten_tcp_rot=str_rot,
            tcp_to_pivot_m=np.array([v / 1000.0 for v in piv_mm]),
            params=e2e_params,
        )
        ctrl_dt = 0.02
        substeps = int(round(ctrl_dt / cell.dt))
        q_cur = cell.get_arm_joints()
        q_act = q_cur.copy()
        servo_tau_s = 0.22
        sub_alpha = cell.dt / (servo_tau_s + cell.dt)
        ins_steps = 0
        peak_fz = 0.0
        for _ in range(int(round(115.0 / ctrl_dt))):
            ins_steps += 1
            R_ft = cell.get_ft_site_rot()
            raw_w = cell.read_kwr75_raw()
            ext_w = ft_proc.process(raw_w, R_ft)
            peak_fz = max(peak_fz, abs(float((s_rot.T @ (R_ft @ ext_w[:3]))[2])))
            out = ctrl.step(ext_w, R_ft, ctrl_dt, raw_moment_norm_nm=float(np.linalg.norm(raw_w[3:])))
            if out.aborted:
                break
            ik = solve_site_ik(cell.model, out.target_tcp_pos, out.target_tcp_rot, q_init=q_cur, max_iter=25)
            if ik.success:
                for sub in range(substeps):
                    a = (sub + 1) / substeps
                    q_des_sub = (1.0 - a) * q_cur + a * ik.q
                    q_act = q_act + sub_alpha * (q_des_sub - q_act)
                    cell.data.ctrl[cell.arm_act_idx] = q_act
                    cell.step_physics(1)
                q_cur = ik.q
            else:
                cell.step_physics(substeps)
            if out.done:
                for _ in range(int(round(0.45 / cell.dt))):
                    q_act = q_act + sub_alpha * (q_cur - q_act)
                    cell.data.ctrl[cell.arm_act_idx] = q_act
                    cell.step_physics(1)
                break

        t_ins = ins_steps * ctrl_dt + 0.30
        t_total += t_ins

        # Release fingers, withdraw clear, then measure self-supported physical workpiece seating in slot frame!
        cell.set_payload_compensation(False)
        span_closed = cell.command_gripper_span_mm(240.0, duration_s=0.4)
        cell.step_hold(0.25)
        cur_p, cur_R = cell.get_tcp_pose()
        ok5, d5 = cell.move_to_pose_cartesian(cur_p + np.array([0.0, 0.0, 0.12]), cur_R, linear_speed_m_s=0.08, settle_s=0.25)
        mp_end, mr_end = cell.get_workpiece_pose()
        bc = np.array([[-0.429, 0.033, 0.225], [0.012, 0.033, 0.225], [-0.429, 0.109, 0.225], [0.012, 0.109, 0.225]])
        bw = (mr_end @ bc.T).T + mp_end
        phys_depth_mm = round(max(0.0, -float(np.mean((s_rot.T @ (bw - s_pos).T)[2]) * 1000.0) - 10.0), 2)
        mod_up = mr_end @ np.array([0.0, 0.0, -1.0])
        slot_up = s_rot @ np.array([0.0, 0.0, 1.0])
        final_tilt_deg = round(float(math.degrees(math.acos(np.clip(np.dot(mod_up, slot_up), -1.0, 1.0)))), 3)
        t_total += 0.90 + d5

        return {
            "pick_ok": bool(ok1 and ok2 and ok3 and picked_lift_mm > 140.0 and span_open > 285.0),
            "picked_lift_mm": picked_lift_mm,
            "gripper_span_open_mm": round(span_open, 2),
            "gripper_span_closed_mm": round(span_closed, 2),
            "transit_ok": bool(ok4a and ok4b and ok4c),
            "insert_state": ctrl.state.value,
            "insert_depth_mm": phys_depth_mm,
            "final_tilt_deg": final_tilt_deg,
            "insert_peak_fz_n": round(peak_fz, 2),
            "withdraw_ok": bool(ok5),
            "total_sim_cycle_s": round(t_total, 2),
            "passed": bool(picked_lift_mm > 140.0 and span_open > 285.0 and ctrl.state == ContactState.SEATED and phys_depth_mm >= 442.0 and final_tilt_deg <= 2.0),
        }
    finally:
        cell.close()


def main() -> int:
    ap = argparse.ArgumentParser(description="MuJoCo 4.1 24-core insertion & speedup benchmark")
    ap.add_argument("--trials", type=int, default=30, help="Paired trials per arm (default 30)")
    ap.add_argument("--workers", type=int, default=min(24, os.cpu_count() or 8))
    ap.add_argument("--seed", type=int, default=20261220)
    ap.add_argument("--smoke", action="store_true", help="Fast 3-trial smoke test")
    ap.add_argument("--skip-e2e", action="store_true")
    args = ap.parse_args()

    n_trials = 3 if args.smoke else args.trials
    t0 = time.perf_counter()

    e2e = None
    if not args.skip_e2e:
        print("=== [1/3] End-to-End Physical Pick -> Fast Transit -> 444.6 mm Pivot Admittance -> Release ===")
        e2e = run_end_to_end_pick_and_insert_demo()
        print("E2E:", json.dumps(e2e, ensure_ascii=False))

    print("\n=== [2/3] Efficiency Speed-Up Tiers & real_strict Screening ===")
    tiers = run_efficiency_speedup_benchmark()
    for t in tiers:
        print(f"  {t['tier']:24s} vmax={t['max_joint_speed_rad_s']:.2f} rad/s  transit={t['total_transit_time_s']:5.2f}s  real_screen={'PASS' if t['screen_passed'] else 'FAIL'}")

    print(f"\n=== [3/3] Paired CRN Insertion Suite (N={n_trials} trials x 4 arms, workers={args.workers}) ===")
    rng = np.random.default_rng(args.seed)
    # Realistic residual calibration/vision perturbations: +-2.5 mm X/Y, +-0.8 deg yaw/pitch
    perts = [
        (
            float(rng.uniform(-2.5, 2.5)),
            float(rng.uniform(-2.5, 2.5)),
            float(rng.uniform(-0.8, 0.8)),
            float(rng.uniform(-0.8, 0.8)),
        )
        for _ in range(n_trials)
    ]

    arms = ("A1", "A2", "B", "B_klat0", "C_RL")
    tasks = [(arm, idx, *perts[idx]) for arm in arms for idx in range(n_trials)]

    results: list[InsertionTrialResult] = []
    with concurrent.futures.ProcessPoolExecutor(max_workers=args.workers) as pool:
        for res in pool.map(_worker_star, tasks):
            results.append(res)

    def _confusion_metrics(conf: dict[str, int]) -> dict[str, Any]:
        if not conf:
            return {}
        classes = ("FREE", "WALL_CONTACT", "BOTTOM_CONTACT")
        total = sum(conf.values())
        correct = sum(conf.get(f"gt:{c}|pred:{c}", 0) for c in classes)
        per_cls = {}
        f1s = []
        for c in classes:
            tp = conf.get(f"gt:{c}|pred:{c}", 0)
            fp = sum(conf.get(f"gt:{o}|pred:{c}", 0) for o in classes if o != c)
            fn = sum(conf.get(f"gt:{c}|pred:{o}", 0) for o in classes if o != c)
            prec = tp / (tp + fp) if (tp + fp) > 0 else 0.0
            rec = tp / (tp + fn) if (tp + fn) > 0 else 0.0
            f1 = 2 * prec * rec / (prec + rec) if (prec + rec) > 0 else 0.0
            per_cls[c] = {"precision": round(prec, 4), "recall": round(rec, 4), "f1": round(f1, 4), "support": tp + fn}
            if (tp + fn) > 0:
                f1s.append(f1)
        return {
            "accuracy": round(correct / max(1, total), 4),
            "macro_f1": round(float(np.mean(f1s)) if f1s else 0.0, 4),
            "per_class": per_cls,
        }

    summary: dict[str, Any] = {}
    for arm in arms:
        sub = [r for r in results if r.arm == arm]
        succ = sum(1 for r in sub if r.success)
        ci = wilson_ci_95(succ, len(sub))
        conf_agg: dict[str, int] = {}
        for r in sub:
            for k, v in r.confusion.items():
                conf_agg[k] = conf_agg.get(k, 0) + v
        cm_metrics = _confusion_metrics(conf_agg)
        summary[arm] = {
            "n": len(sub),
            "success": succ,
            "success_rate": round(succ / max(1, len(sub)), 4),
            "wilson_95_ci": list(ci),
            "mean_depth_mm": round(float(np.mean([r.final_depth_mm for r in sub])), 2),
            "mean_peak_fz_n": round(float(np.mean([r.peak_fz_n for r in sub])), 2),
            "mean_peak_fy_n": round(float(np.mean([r.peak_fy_n for r in sub])), 2),
            "mean_peak_my_nm": round(float(np.mean([r.peak_my_nm for r in sub])), 3),
            "mean_time_s": round(float(np.mean([r.sim_time_s for r in sub])), 2),
            "confusion_matrix": conf_agg,
            "confusion_metrics": cm_metrics,
        }
        cm_str = f" acc={cm_metrics['accuracy']*100:.1f}% F1={cm_metrics['macro_f1']:.3f}" if cm_metrics else ""
        print(
            f"  [{arm:8s}] success={succ:2d}/{len(sub):2d} ({summary[arm]['success_rate']*100:5.1f}%, CI={ci}) "
            f"depth={summary[arm]['mean_depth_mm']:6.1f}mm peakFz={summary[arm]['mean_peak_fz_n']:5.1f}N "
            f"peakFy={summary[arm]['mean_peak_fy_n']:4.1f}N peakMy={summary[arm]['mean_peak_my_nm']:5.2f}Nm "
            f"t={summary[arm]['mean_time_s']:4.1f}s{cm_str}"
        )

    out_dir = REPO_ROOT / "runtime" / "sim_mujoco"
    out_dir.mkdir(parents=True, exist_ok=True)
    report = {
        "wall_time_s": round(time.perf_counter() - t0, 2),
        "n_trials": n_trials,
        "e2e_pick_insert": e2e,
        "speedup_tiers": tiers,
        "summary": summary,
        "trials": [asdict(r) for r in results],
    }
    out_path = out_dir / "insertion_benchmark_report.json"
    out_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"\nSaved report -> {out_path} (wall {report['wall_time_s']} s)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
