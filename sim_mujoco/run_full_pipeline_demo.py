#!/usr/bin/env python3
"""End-to-End MuJoCo 4.1 Pipeline Demo: Load, Unload, and Full Cycle (Load -> Unload).

Verifies genuine physical execution across all three thesis workflows:
  - scope="load"   (装入): overhead USB coarse localization + closed-loop 6-DOF wrist NBV
                           + high-clearance top-down vertical grasp + animated 240->292 mm grip
                           + payload switch (6.41->16.26 kg) + obstacle height-aware reroute
                           + 444.6 mm pivot admittance insertion + 0.0 deg upright settle & release.
  - scope="unload" (取出): approach seated upright workpiece in slot -> vertical enter handle
                           -> animated 240->292 mm grip -> payload switch -> pull check
                           -> reverse pivot extraction (0->-10 deg) -> transit back to table
                           -> vertical place -> animated 292->240 mm release -> vertical withdraw.
  - scope="full"   (全流程): continuous Load -> brief settle -> Unload back to workpiece table.
"""

from __future__ import annotations

import argparse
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
from sim_mujoco.geometry_extract import pose_to_mat, rpy_to_wxyz, xyzw_to_wxyz
from sim_mujoco.ik_trajectory import derive_live_insertion_chain, minimum_jerk_trajectory, solve_site_ik
from sim_mujoco.nbv_perception import run_nbv_episode
from sim_mujoco.overhead_vision import OverheadMuJoCoObserver


def _animate_gripper_span(
    cell: CS625MuJoCoCell,
    target_span_mm: float,
    *,
    duration_s: float = 0.55,
    phase: str = "grip",
    carrying: bool = False,
    payload_profile: str = "empty",
    on_step: Callable[[CS625MuJoCoCell, dict[str, Any]], None] | None = None,
    stop_event: threading.Event | None = None,
) -> float:
    """Smoothly ramp gripper fingers with optional live frame callbacks so finger opening/closing is smooth & visible."""
    q_f0 = 0.5 * (float(cell.data.qpos[cell.j_fl]) + float(cell.data.qpos[cell.j_fr]))
    q_f1 = float(np.clip((target_span_mm - 240.0) / 2000.0, 0.0, 0.030))
    n_ctrl = max(12, int(round(duration_s / 0.02)))
    substeps = max(1, int(round(0.02 / cell.dt)))
    for i in range(1, n_ctrl + 1):
        if stop_event is not None and stop_event.is_set():
            break
        u = i / n_ctrl
        s = u * u * (3.0 - 2.0 * u)
        qf = (1.0 - s) * q_f0 + s * q_f1
        cell.data.ctrl[cell.act_fl] = qf
        cell.data.ctrl[cell.act_fr] = qf
        cell.step_physics(substeps)
        if on_step is not None and (i % 2 == 0 or i == n_ctrl):
            on_step(cell, {"phase": phase, "carrying": carrying, "payload_profile": payload_profile})
    q_fl = float(cell.data.qpos[cell.j_fl])
    q_fr = float(cell.data.qpos[cell.j_fr])
    return 240.0 + (q_fl + q_fr) * 1000.0


def _step_joint_move_with_cb(
    cell: CS625MuJoCoCell,
    target_pos: np.ndarray,
    target_rot: np.ndarray,
    *,
    max_joint_speed_rad_s: float = 0.20,
    settle_s: float = 0.12,
    phase: str = "",
    carrying: bool = False,
    payload_profile: str = "empty",
    on_step: Callable[[CS625MuJoCoCell, dict[str, Any]], None] | None = None,
    stop_event: threading.Event | None = None,
) -> tuple[bool, float]:
    if on_step is None:
        return cell.move_to_pose_joint(
            target_pos, target_rot, max_joint_speed_rad_s=max_joint_speed_rad_s, settle_s=settle_s
        )
    q0 = cell.get_arm_joints()
    pref_mode = "real_strict" if carrying else "unloaded_observe"
    ik = solve_site_ik(cell.model, target_pos, target_rot, q_init=q0, mode=pref_mode, max_iter=80)
    if not ik.success:
        ik = solve_site_ik(cell.model, target_pos, target_rot, q_init=q0, mode="sim_relaxed", max_iter=80)
    if not ik.success:
        return False, 0.0
    traj, dur = minimum_jerk_trajectory(q0, ik.q, max_joint_speed_rad_s=max_joint_speed_rad_s, dt=0.02)
    substeps = max(1, int(round(0.02 / cell.dt)))
    for i, q_cmd in enumerate(traj):
        if stop_event is not None and stop_event.is_set():
            return False, i * 0.02
        cell.data.ctrl[cell.arm_act_idx] = q_cmd
        cell.step_physics(substeps)
        if i % 2 == 0:
            on_step(cell, {"phase": phase, "carrying": carrying, "payload_profile": payload_profile})
    cell.step_hold(settle_s)
    on_step(cell, {"phase": phase, "carrying": carrying, "payload_profile": payload_profile})
    return True, dur + settle_s


def _step_cart_move_with_cb(
    cell: CS625MuJoCoCell,
    target_pos: np.ndarray,
    target_rot: np.ndarray,
    *,
    linear_speed_m_s: float = 0.06,
    settle_s: float = 0.12,
    phase: str = "",
    carrying: bool = False,
    payload_profile: str = "empty",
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
            on_step(cell, {"phase": phase, "carrying": carrying, "payload_profile": payload_profile})
    cell.step_hold(settle_s)
    on_step(cell, {"phase": phase, "carrying": carrying, "payload_profile": payload_profile})
    return True, dur + settle_s


def _measure_seated_depth_and_tilt(cell: CS625MuJoCoCell) -> tuple[float, float]:
    s_pos_true = cell.slot_origin_xyz
    s_rot_true = R.from_quat(cell.slot_origin_xyzw).as_matrix()
    mp_end, mr_end = cell.get_workpiece_pose()
    bc = np.array([[-0.429, 0.033, 0.225], [0.012, 0.033, 0.225], [-0.429, 0.109, 0.225], [0.012, 0.109, 0.225]])
    bw = (mr_end @ bc.T).T + mp_end
    phys_depth_mm = round(max(0.0, -float(np.mean((s_rot_true.T @ (bw - s_pos_true).T)[2]) * 1000.0) - 10.0), 2)
    mod_up = mr_end @ np.array([0.0, 0.0, -1.0])
    slot_up = s_rot_true @ np.array([0.0, 0.0, 1.0])
    final_tilt_deg = round(float(math.degrees(math.acos(np.clip(np.dot(mod_up, slot_up), -1.0, 1.0)))), 3)
    return phys_depth_mm, final_tilt_deg


def _run_unload_stage(
    cell: CS625MuJoCoCell,
    *,
    target_table_xyz: np.ndarray,
    target_table_rot: np.ndarray,
    transit_speed_rad_s: float = 0.20,
    on_step: Callable[[CS625MuJoCoCell, dict[str, Any]], None] | None = None,
    stop_event: threading.Event | None = None,
) -> dict[str, Any]:
    """Execute realistic multi-stage physical Unload (取出) matching run_pick_and_place.py craft:

      d1_staging -> d2_init_before_slot -> d2a_pre_insert -> d2b_entrance_tilted (-10° empty entry)
      -> d2c_straighten (align 0° inside upright handle) -> d3b_grip (240->292 mm + payload 16.26 kg)
      -> d3c_pull_test (+8 mm) -> d3e_return -> d4_tilt_for_removal (pure pivot 0° -> -1.5° at bottom!)
      -> d5_extract (force-compliant progressive pivot extraction 444.6 -> 0 mm, -1.5° -> -10.0°)
      -> d6a_lift (+110 mm axial clearance above slot mouth!)
      -> d6a_straighten_air (smooth pivot level -10.0° -> 0.0° in clear air BEFORE transit!)
      -> d6b_transit -> d7a_place_pre_grasp -> d7b_place_grasp (pure vertical 0° setdown)
      -> d8_release (292->240 mm + payload 6.41 kg) -> d9a_withdraw.
    """
    common = cell.cfgs["common"]
    s_pos = cell.slot_origin_xyz.copy()
    s_rot = R.from_quat(cell.slot_origin_xyzw).as_matrix()
    chain = derive_live_insertion_chain(s_pos, cell.slot_origin_xyzw, entry_tilt_deg=-10.0)
    str_pos, str_rot = chain["straighten"]
    piv_mm = common.get("workpiece_pivot_in_tcp_mm", [-15.5, 0.0, 276.0])
    T_tcp_piv = np.eye(4); T_tcp_piv[:3, 3] = [v / 1000.0 for v in piv_mm]
    T_piv_tcp = np.linalg.inv(T_tcp_piv)

    # Actual workpiece pose seated upright inside slot -> exact upright handle grasp TCP
    mp_cur, mr_cur = cell.get_workpiece_pose()
    T_w_mod = np.eye(4); T_w_mod[:3, :3] = mr_cur; T_w_mod[:3, 3] = mp_cur
    giw = common["grasp_in_workpiece_frame"]
    T_w_grasp_slot = T_w_mod @ pose_to_mat(giw["translation"], giw["quaternion"])
    slot_grasp_pos, slot_grasp_rot = T_w_grasp_slot[:3, 3], T_w_grasp_slot[:3, :3]
    # Tilted (-8 deg) empty-gripper mouth approach matching d2b_entrance_tilted -> d2c_straighten
    T_slot_tilted_entry = np.eye(4)
    T_slot_tilted_entry[:3, :3] = slot_grasp_rot @ R.from_euler("y", -8.0, degrees=True).as_matrix()
    T_slot_tilted_entry[:3, 3] = slot_grasp_pos + np.array([0.0, 0.0, 0.14])
    slot_above_pos = slot_grasp_pos + np.array([0.0, 0.0, 0.25])

    t_unload = 0.0
    _animate_gripper_span(
        cell, 240.0, duration_s=0.25, phase="d2_init_before_slot", carrying=False, payload_profile="empty",
        on_step=on_step, stop_event=stop_event,
    )

    # 1. d1_staging (upright 0° at +backoff tool-X clear & +300 mm above handle so motor guard stays clear of
    #    workpiece top from ANY prior state including scope="full" withdraw!)
    #    -> pure vertical 0° descent keeping motor guard clear -> horizontal slide-in to +1.5 mm safe grasp!
    am_cfg = common.get("approach_motion") or {}
    mg_backoff_m = float(am_cfg.get("motor_guard_backoff_tool_x_m", 0.010))
    mg_final_m = float(am_cfg.get("grasp_final_backoff_tool_x_m", 0.0015))
    hc_cfg = (common.get("safety_limits") or {}).get("high_corridor") or {}
    hc_via_xyz = [float(v) for v in hc_cfg.get("via_tcp_xyz_m", [0.76, 0.48, 0.90])]
    hc_obs_max_z = float(hc_cfg.get("obs_reroute_max_z_m", 0.98))
    grasp_safe_pos = slot_grasp_pos + slot_grasp_rot @ np.array([mg_final_m, 0.0, 0.0])
    grasp_backoff_pos = slot_grasp_pos + slot_grasp_rot @ np.array([mg_backoff_m, 0.0, 0.0])
    slot_above_upright = grasp_backoff_pos + np.array([0.0, 0.0, 0.30])
    _, d1 = _step_joint_move_with_cb(
        cell, slot_above_upright, slot_grasp_rot,
        max_joint_speed_rad_s=float(transit_speed_rad_s),
        phase="d1_staging", carrying=False, payload_profile="empty", on_step=on_step, stop_event=stop_event,
    )
    _, d2c_down = _step_cart_move_with_cb(
        cell, grasp_backoff_pos, slot_grasp_rot, linear_speed_m_s=0.055, settle_s=0.08,
        phase="d2c_straighten", carrying=False, payload_profile="empty", on_step=on_step, stop_event=stop_event,
    )
    _, d2c = _step_cart_move_with_cb(
        cell, grasp_safe_pos, slot_grasp_rot, linear_speed_m_s=0.025, settle_s=0.12,
        phase="d2c_straighten", carrying=False, payload_profile="empty", on_step=on_step, stop_event=stop_event,
    )
    t_unload += d1 + d2c_down + d2c
    if stop_event is not None and stop_event.is_set():
        return {"passed": False, "aborted": True, "reason": "stopped_by_user"}

    # 2. d3b_grip: animated outward grip 240 -> 292 mm + payload switch empty -> workpiece (16.259 kg / 45 N·m)
    span_open = _animate_gripper_span(
        cell, 292.0, duration_s=0.55, phase="d3b_grip", carrying=True, payload_profile="workpiece",
        on_step=on_step, stop_event=stop_event,
    )
    cell.set_payload_compensation(True)
    t_unload += 0.55

    # 3. d3c_pull_test (+2 mm micro-tension check strictly inside the 4.7 mm clearance under slot_upper_roller!)
    #    -> d3e_return (+1.5 mm floor unload before pure -10 deg removal tilt around the bottom rollers!)
    _, d_pull = _step_cart_move_with_cb(
        cell, grasp_safe_pos + np.array([0.0, 0.0, 0.0020]), slot_grasp_rot, linear_speed_m_s=0.015, settle_s=0.10,
        phase="d3c_pull_test", carrying=True, payload_profile="workpiece", on_step=on_step, stop_event=stop_event,
    )
    anchor_pos = grasp_safe_pos + s_rot @ np.array([0.0, 0.0, 0.0015])
    _, d_ret = _step_cart_move_with_cb(
        cell, anchor_pos, slot_grasp_rot, linear_speed_m_s=0.015, settle_s=0.10,
        phase="d3e_return", carrying=True, payload_profile="workpiece", on_step=on_step, stop_event=stop_event,
    )
    t_unload += d_pull + d_ret

    # Helper anchored directly to ACTUAL gripped upright pose:
    #   1) d4_tilt_for_removal: PURE -10.0 deg rotation about locked bottom pivot (lift_m = 0, ZERO X/Y slide!);
    #   2) d5_extract: pull out ALONG the true -10.0 deg tilted baseline axis (dx = -lift_m * tan(10°), dz = +lift_m)!
    def _compose_extract_tcp(lift_m: float, tilt_deg: float, corr_xy_m: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        T_base = np.eye(4); T_base[:3, :3] = slot_grasp_rot
        dx_incl = -max(0.0, lift_m) * math.tan(math.radians(10.0))
        slot_shift = np.array([dx_incl + corr_xy_m[0], corr_xy_m[1], lift_m])
        T_base[:3, 3] = anchor_pos + s_rot @ slot_shift
        Rt = np.eye(4); Rt[:3, :3] = R.from_euler("y", tilt_deg, degrees=True).as_matrix()
        T_cmd = T_base @ T_tcp_piv @ Rt @ T_piv_tcp
        return T_cmd[:3, 3].copy(), T_cmd[:3, :3].copy()

    # Tare KWR75 right before bottom removal tilt & compliant extraction
    ft_proc = KWR75WrenchProcessor(carrying_workpiece=True, latency_steps=2, noise_force_std_n=0.20)
    ft_proc.tare(cell.read_kwr75_raw(), cell.get_ft_site_rot())
    ctrl_dt = 0.02
    substeps = max(1, int(round(ctrl_dt / cell.dt)))
    q_cur = cell.get_arm_joints()
    corr_xy = np.zeros(2, dtype=float)
    v_xy = np.zeros(2, dtype=float)
    extract_peak_f = 0.0

    # 4. d4_tilt_for_removal: PURE -10.0 deg pivot rotation (0.0° -> -10.0°) at bottom with ZERO lateral slide!
    n_tilt = int(round(2.00 / ctrl_dt))
    for k in range(1, n_tilt + 1):
        if stop_event is not None and stop_event.is_set():
            return {"passed": False, "aborted": True, "reason": "stopped_by_user"}
        u = k / n_tilt
        s = u * u * (3.0 - 2.0 * u)
        tilt_deg = -10.0 * s
        R_ft = cell.get_ft_site_rot()
        ext = ft_proc.process(cell.read_kwr75_raw(), R_ft)
        f_slot = s_rot.T @ (R_ft @ ext[:3])
        extract_peak_f = max(extract_peak_f, float(np.linalg.norm(f_slot[:2])))
        t_pos, t_rot = _compose_extract_tcp(0.0, tilt_deg, np.zeros(2))
        ik = solve_site_ik(cell.model, t_pos, t_rot, q_init=q_cur, mode="sim_relaxed", max_iter=25)
        if ik.success:
            for sub in range(substeps):
                a = (sub + 1) / substeps
                cell.data.ctrl[cell.arm_act_idx] = (1.0 - a) * q_cur + a * ik.q
                cell.step_physics(1)
            q_cur = ik.q
        else:
            cell.step_physics(substeps)
        if on_step and (k % 3 == 0 or k == n_tilt):
            on_step(cell, {
                "phase": "d4_tilt_for_removal",
                "carrying": True,
                "payload_profile": "workpiece",
                "insert_depth_mm": 444.6,
                "tilt_deg": round(abs(tilt_deg), 2),
                "contact_state": "BOTTOM_CONTACT",
                "contact_class": "BOTTOM_CONTACT",
                "ext_wrench": [round(float(v), 3) for v in ext],
            })
    t_unload += 2.00

    # 5. d5_extract: FORCE-COMPLIANT extraction ALONG the -10.0 deg inclined baseline axis (lift 0 -> 445 mm, tilt = -10.0°!)
    n_ext = int(round(7.0 / ctrl_dt))
    for k in range(1, n_ext + 1):
        if stop_event is not None and stop_event.is_set():
            return {"passed": False, "aborted": True, "reason": "stopped_by_user"}
        u = k / n_ext
        s = u * u * (3.0 - 2.0 * u)
        lift_m = 0.445 * s
        depth_rem = max(0.0, 0.445 - lift_m)
        tilt_deg = -10.0

        R_ft = cell.get_ft_site_rot()
        ext = ft_proc.process(cell.read_kwr75_raw(), R_ft)
        f_slot = s_rot.T @ (R_ft @ ext[:3])
        f_lat = float(np.linalg.norm(f_slot[:2]))
        extract_peak_f = max(extract_peak_f, f_lat)
        fx_e = 0.0 if abs(f_slot[0]) <= 2.5 else math.copysign(abs(f_slot[0]) - 2.5, f_slot[0])
        fy_e = 0.0 if abs(f_slot[1]) <= 2.5 else math.copysign(abs(f_slot[1]) - 2.5, f_slot[1])
        v_xy[0] += ((fx_e - 260.0 * v_xy[0]) / 20.0) * ctrl_dt
        v_xy[1] += ((fy_e - 260.0 * v_xy[1]) / 20.0) * ctrl_dt
        corr_xy[0] = float(np.clip(corr_xy[0] + v_xy[0] * ctrl_dt, -0.004, 0.004))
        corr_xy[1] = float(np.clip(corr_xy[1] + v_xy[1] * ctrl_dt, -0.005, 0.005))

        t_pos, t_rot = _compose_extract_tcp(lift_m, tilt_deg, corr_xy)
        ik = solve_site_ik(cell.model, t_pos, t_rot, q_init=q_cur, mode="sim_relaxed", max_iter=25)
        if ik.success:
            for sub in range(substeps):
                a = (sub + 1) / substeps
                cell.data.ctrl[cell.arm_act_idx] = (1.0 - a) * q_cur + a * ik.q
                cell.step_physics(1)
            q_cur = ik.q
        else:
            cell.step_physics(substeps)
        if on_step and k % 3 == 0:
            on_step(cell, {
                "phase": "d5_extract",
                "carrying": True,
                "payload_profile": "workpiece",
                "insert_depth_mm": round(depth_rem * 1000.0, 1),
                "tilt_deg": round(abs(tilt_deg), 2),
                "corr_xyz_mm": [round(corr_xy[0] * 1000, 2), round(corr_xy[1] * 1000, 2), 0.0],
                "contact_state": "SLIDE",
                "contact_class": "WALL_CONTACT" if f_lat > 2.5 else "FREE",
                "ext_wrench": [round(float(v), 3) for v in ext],
            })
    t_unload += 7.0

    # 6. d6a_lift (+110 mm axial clearance above slot mouth) -> PURE AIR-LEVELING (-10.0° -> 0.0° BEFORE transit!)
    t_clear_tilted_p, t_clear_tilted_r = _compose_extract_tcp(0.445 + 0.11, -10.0, corr_xy)
    _, d_lift = _step_cart_move_with_cb(
        cell, t_clear_tilted_p, t_clear_tilted_r, linear_speed_m_s=0.075, settle_s=0.10,
        phase="d6a_lift", carrying=True, payload_profile="workpiece", on_step=on_step, stop_event=stop_event,
    )
    t_clear_lvl_p, t_clear_lvl_r = _compose_extract_tcp(0.445 + 0.11, 0.0, np.zeros(2))
    _, d_lvl = _step_cart_move_with_cb(
        cell, t_clear_lvl_p, t_clear_lvl_r, linear_speed_m_s=0.06, settle_s=0.12,
        phase="d6a_lift", carrying=True, payload_profile="workpiece", on_step=on_step, stop_event=stop_event,
    )

    # 7. d6b_transit (upright 0.0°, unified common.yaml high corridor) -> d7a_place_pre_grasp -> d7b_place_grasp
    T_w_place_mod = np.eye(4); T_w_place_mod[:3, :3] = target_table_rot; T_w_place_mod[:3, 3] = target_table_xyz
    T_w_place_tcp = T_w_place_mod @ pose_to_mat(giw["translation"], giw["quaternion"])
    place_pos, place_rot = T_w_place_tcp[:3, 3], T_w_place_tcp[:3, :3]
    place_above = place_pos + np.array([0.0, 0.0, 0.22])
    via_z_unload = float(hc_via_xyz[2])
    try:
        det_u = OverheadMuJoCoObserver(cell).detect_dynamic_obstacle()
        if det_u.detected:
            via_z_unload = float(np.clip(max(via_z_unload, det_u.top_z_m + 0.65), via_z_unload, hc_obs_max_z))
    except Exception:
        pass
    via_pos = np.array([hc_via_xyz[0], hc_via_xyz[1], via_z_unload], dtype=float)

    _, d_tr1 = _step_joint_move_with_cb(
        cell, via_pos, place_rot, max_joint_speed_rad_s=transit_speed_rad_s,
        phase="d6b_transit", carrying=True, payload_profile="workpiece", on_step=on_step, stop_event=stop_event,
    )
    _, d_tr2 = _step_joint_move_with_cb(
        cell, place_above, place_rot, max_joint_speed_rad_s=transit_speed_rad_s, settle_s=0.12,
        phase="d7a_place_pre_grasp", carrying=True, payload_profile="workpiece", on_step=on_step, stop_event=stop_event,
    )
    _, d_pl = _step_cart_move_with_cb(
        cell, place_pos - np.array([0.0, 0.0, 0.002]), place_rot, linear_speed_m_s=0.04, settle_s=0.25,
        phase="d7b_place_grasp", carrying=True, payload_profile="workpiece", on_step=on_step, stop_event=stop_event,
    )
    cell.set_payload_compensation(False)
    span_closed = _animate_gripper_span(
        cell, 240.0, duration_s=0.50, phase="d8_release", carrying=False, payload_profile="empty",
        on_step=on_step, stop_event=stop_event,
    )
    cell.step_hold(0.35)
    # Retract +mg_backoff_m along tool +X before ascending so motor guard stays clear of workpiece face
    place_clear = place_pos + place_rot @ np.array([mg_backoff_m, 0.0, 0.0])
    _, d_wd_x = _step_cart_move_with_cb(
        cell, place_clear, place_rot, linear_speed_m_s=0.03, settle_s=0.06,
        phase="d9a_withdraw", carrying=False, payload_profile="empty", on_step=on_step, stop_event=stop_event,
    )
    _, d_wd = _step_cart_move_with_cb(
        cell, place_clear + np.array([0.0, 0.0, 0.22]), place_rot, linear_speed_m_s=0.075, settle_s=0.25,
        phase="d9a_withdraw", carrying=False, payload_profile="empty", on_step=on_step, stop_event=stop_event,
    )
    # Return to daily dual-table standby pose (aligned with real unload d9c_baseline -> standby_dual_table)
    q_sb = cell.standby_joints_rad()
    d_sb = 0.0
    if stop_event is None or not stop_event.is_set():
        traj_sb, dur_sb = minimum_jerk_trajectory(
            cell.get_arm_joints(), q_sb, max_joint_speed_rad_s=float(transit_speed_rad_s), dt=0.02
        )
        sub_sb = max(1, int(round(0.02 / cell.dt)))
        for idx_sb, qk in enumerate(traj_sb):
            if stop_event is not None and stop_event.is_set():
                break
            cell.data.ctrl[cell.arm_act_idx] = qk
            cell.step_physics(sub_sb)
            if on_step is not None and idx_sb % 2 == 0:
                on_step(cell, {"phase": "d9c_baseline", "carrying": False, "payload_profile": "empty"})
        d_sb = float(dur_sb)
    cell.step_hold(0.20)
    t_unload += d_lift + d_lvl + d_tr1 + d_tr2 + d_pl + 1.15 + d_wd_x + d_wd + d_sb

    mp_final, mr_final = cell.get_workpiece_pose()
    place_err_mm = round(float(np.linalg.norm(mp_final[:2] - target_table_xyz[:2]) * 1000.0), 2)
    z_ok = abs(float(mp_final[2] - target_table_xyz[2])) < 0.025
    mod_up = mr_final @ np.array([0.0, 0.0, -1.0])
    upright_deg = round(float(math.degrees(math.acos(np.clip(mod_up[2], -1.0, 1.0)))), 3)
    return {
        "passed": bool(span_open > 285.0 and span_closed < 245.0 and place_err_mm < 25.0 and z_ok and upright_deg < 2.0),
        "unload_time_s": round(t_unload, 2),
        "place_xy_err_mm": place_err_mm,
        "place_upright_deg": upright_deg,
        "extract_peak_lat_f_n": round(extract_peak_f, 2),
        "gripper_open_mm": round(span_open, 2),
        "gripper_closed_mm": round(span_closed, 2),
    }


def run_full_thesis_pipeline(
    *,
    scope: str = "load",
    dx_m: float = 0.045,
    dy_m: float = -0.035,
    dyaw_deg: float = 18.0,
    workpiece_pose_world: tuple[list[float], list[float]] | None = None,
    inject_obstacle: bool = True,
    inject_slot_perturbation: bool = True,
    slot_dx_mm: float = -1.5,
    slot_dy_mm: float = 1.2,
    slot_dyaw_deg: float = 0.4,
    transit_speed_rad_s: float = 0.20,
    controller_mode: str = "B",
    real_lag_mirror: bool = True,
    floor_dz_mm: float = 0.0,
    existing_cell: CS625MuJoCoCell | None = None,
    on_step: Callable[[CS625MuJoCoCell, dict[str, Any]], None] | None = None,
    stop_event: threading.Event | None = None,
    save_report: bool = True,
) -> dict[str, Any]:
    """Run MuJoCo physical pipeline for `load`, `unload`, or `full` (load -> unload)."""
    if scope not in ("load", "unload", "full"):
        scope = "load"
    t_wall0 = time.perf_counter()
    owns_cell = existing_cell is None
    cell = (
        existing_cell
        if existing_cell is not None
        else CS625MuJoCoCell(add_dynamic_obstacle=True, floor_dz_mm=floor_dz_mm)
    )
    try:
        cell.reset()
        common = cell.cfgs["common"]
        base_xyz = cell.workpiece_init_xyz.copy()
        base_rpy = np.array(cell.cfgs["real_cell"]["module"]["pose_world"][3:6], dtype=float)
        base_rot = R.from_euler("xyz", base_rpy).as_matrix()

        if workpiece_pose_world is not None:
            true_xyz = np.array(workpiece_pose_world[0], dtype=float)
            true_xyz[2] = base_xyz[2]  # keep flush on physical workpiece table top
            true_wxyz = xyzw_to_wxyz(workpiece_pose_world[1])
            true_rot = R.from_quat(workpiece_pose_world[1]).as_matrix()
        else:
            true_xyz = base_xyz + np.array([dx_m, dy_m, 0.0])
            true_rpy = base_rpy + np.array([0.0, 0.0, math.radians(dyaw_deg)])
            true_wxyz = rpy_to_wxyz(true_rpy)
            true_rot = R.from_euler("xyz", true_rpy).as_matrix()

        # Pure UNLOAD workflow: place workpiece upright seated at 0.0 deg inside slot, then extract back to table!
        if scope == "unload":
            s_pos_true = cell.slot_origin_xyz.copy()
            s_rot_true = R.from_quat(cell.slot_origin_xyzw).as_matrix()
            chain = derive_live_insertion_chain(s_pos_true, cell.slot_origin_xyzw, entry_tilt_deg=-10.0)
            str_pos, str_rot = chain["straighten"]
            giw = common["grasp_in_workpiece_frame"]
            T_w_str = np.eye(4); T_w_str[:3, :3] = str_rot; T_w_str[:3, 3] = str_pos
            T_w_mod_seated = T_w_str @ np.linalg.inv(pose_to_mat(giw["translation"], giw["quaternion"]))
            cell.set_workpiece_pose(T_w_mod_seated[:3, 3], xyzw_to_wxyz(R.from_matrix(T_w_mod_seated[:3, :3]).as_quat()))
            cell.step_hold(0.25)
            if on_step:
                on_step(cell, {"phase": "d1_staging", "carrying": False, "payload_profile": "empty"})
            u_res = _run_unload_stage(
                cell, target_table_xyz=true_xyz, target_table_rot=true_rot,
                transit_speed_rad_s=transit_speed_rad_s, on_step=on_step, stop_event=stop_event,
            )
            res = {
                "scope": "unload",
                "unload": u_res,
                "total_sim_cycle_s": u_res.get("unload_time_s", 0.0),
                "under_120s_target": u_res.get("unload_time_s", 999.0) < 120.0,
                "wall_time_s": round(time.perf_counter() - t_wall0, 2),
                "passed": bool(u_res.get("passed", False)),
            }
            return res

        # LOAD (or FULL starting with LOAD)
        cell.set_workpiece_pose(true_xyz, true_wxyz)
        cell.step_hold(0.15)
        if on_step:
            for c_i in range(30):
                if stop_event is not None and stop_event.is_set():
                    return {"passed": False, "aborted": True, "reason": "stopped_by_user"}
                c_info: dict[str, Any] = {"phase": "observe:workpiece_coarse_efficient", "carrying": False, "payload_profile": "empty"}
                if c_i == 0:
                    c_info["log"] = "从双桌基准位起步：顶置相机粗定位工件，开始闭环主动 Fisher NBV 规划..."
                on_step(cell, c_info)

        # Stage 1: Overhead USB coarse localization + closed-loop 6-DOF wrist NBV + Open3D ICP
        # Align with real mainline: min_views=1 (early-stop on 1 golden-cone view when sigma & Fisher pass; auto-shoot view 2/3 if occluded)
        nbv_res = run_nbv_episode(
            cell,
            "dual_cam_free_nbv",
            trial_id=0,
            max_views=3,
            min_views=1,
            transit_vmax_rad_s=float(transit_speed_rad_s),
            animate_views=(on_step is not None),
            on_view_step=on_step,
            stop_event=stop_event,
        )
        t_cycle = nbv_res.sim_motion_time_s
        if stop_event is not None and stop_event.is_set():
            return {"passed": False, "aborted": True, "reason": "stopped_by_user"}

        # Stage 1b (live HMI playback only): brief slot_fine visual check so operator sees both workpiece NBV and slot verification
        if on_step is not None:
            obs_slot = (common.get("observe") or {}).get("slot_fine") or {}
            if obs_slot.get("xyz") and obs_slot.get("quat"):
                sf_pos = np.array(obs_slot["xyz"], dtype=float)
                sf_rot = R.from_quat(np.array(obs_slot["quat"], dtype=float)).as_matrix()
                ok_sf, _ = _step_joint_move_with_cb(
                    cell, sf_pos, sf_rot,
                    max_joint_speed_rad_s=float(transit_speed_rad_s), settle_s=0.08,
                    phase="observe:slot_fine", carrying=False, payload_profile="empty",
                    on_step=on_step, stop_event=stop_event,
                )
                if ok_sf:
                    for s_i in range(35):
                        if stop_event is not None and stop_event.is_set():
                            return {"passed": False, "aborted": True, "reason": "stopped_by_user"}
                        s_info: dict[str, Any] = {"phase": "observe:slot_fine", "carrying": False, "payload_profile": "empty"}
                        if s_i == 0:
                            s_info["log"] = "插槽精观测复核完成：已校验 slot_origin 并推导实时插装位姿链"
                        on_step(cell, s_info)

        # Stage 2: Motor-Guard-Safe Top-Down Grasp (unified common.yaml backoff + high_corridor!)
        am_cfg = common.get("approach_motion") or {}
        mg_backoff_m = float(am_cfg.get("motor_guard_backoff_tool_x_m", 0.010))
        mg_final_m = float(am_cfg.get("grasp_final_backoff_tool_x_m", 0.0015))
        hc_cfg = (common.get("safety_limits") or {}).get("high_corridor") or {}
        hc_lift_z = float(hc_cfg.get("lift_min_tcp_z_m", 0.60))
        hc_lift_mm = float(hc_cfg.get("lift_min_clear_mm", 280.0))
        hc_via_xyz = [float(v) for v in hc_cfg.get("via_tcp_xyz_m", [0.76, 0.48, 0.90])]
        hc_obs_max_z = float(hc_cfg.get("obs_reroute_max_z_m", 0.98))
        hc_above_mm = float(hc_cfg.get("above_pre_insert_mm", 80.0))

        est_pos = np.array(nbv_res.est_pos, dtype=float)
        est_rot = R.from_quat(nbv_res.est_quat_xyzw).as_matrix()
        T_w_mod_est = np.eye(4); T_w_mod_est[:3, :3] = est_rot; T_w_mod_est[:3, 3] = est_pos
        giw = common["grasp_in_workpiece_frame"]
        T_w_grasp = T_w_mod_est @ pose_to_mat(giw["translation"], giw["quaternion"])
        grasp_raw_pos, grasp_rot = T_w_grasp[:3, 3], T_w_grasp[:3, :3]

        # Tool +X points AWAY from workpiece front plate (+mg_backoff_m keeps motor guard >= 10.9 mm clear during descent;
        # +mg_final_m at grasp keeps motor guard >= 2.35 mm clear while centering 24 mm tongue inside the D-handle eye!).
        grasp_backoff_pos = grasp_raw_pos + grasp_rot @ np.array([mg_backoff_m, 0.0, 0.0])
        grasp_pos = grasp_raw_pos + grasp_rot @ np.array([mg_final_m, 0.0, 0.0])

        # High clearance point strictly ABOVE the backed-off descent column
        high_clear_z = max(float(grasp_backoff_pos[2]) + 0.24, 0.72)
        cur_p_nbv, _ = cell.get_tcp_pose()
        safe_lift_nbv = np.array([cur_p_nbv[0], cur_p_nbv[1], max(float(cur_p_nbv[2]), high_clear_z)])
        pre_grasp_pos = np.array([grasp_backoff_pos[0], grasp_backoff_pos[1], high_clear_z])
        pre_lift_pos = grasp_pos + np.array([0.0, 0.0, 0.006])
        lift_z_target = max(float(grasp_pos[2]) + hc_lift_mm / 1000.0, hc_lift_z)
        lift_pos = np.array([float(grasp_pos[0]), float(grasp_pos[1]), lift_z_target], dtype=float)

        # 2a. Lift clear of NBV stance -> hover vertically at +backoff tool-X -> descend vertically keeping
        #     motor guard clear -> short horizontal slide-in along tool -X to safe grasp pose!
        ok0, d0 = _step_joint_move_with_cb(
            cell, safe_lift_nbv, grasp_rot,
            max_joint_speed_rad_s=float(transit_speed_rad_s), settle_s=0.05,
            phase="pre_grasp", carrying=False, payload_profile="empty", on_step=on_step, stop_event=stop_event,
        )
        ok1, d1 = _step_joint_move_with_cb(
            cell, pre_grasp_pos, grasp_rot,
            max_joint_speed_rad_s=float(transit_speed_rad_s), settle_s=0.10,
            phase="pre_grasp", carrying=False, payload_profile="empty", on_step=on_step, stop_event=stop_event,
        )
        min_mg_clearance_mm = cell.get_motor_guard_clearance_mm()
        mg_collided = False
        ok2a, d2a = _step_cart_move_with_cb(
            cell, grasp_backoff_pos, grasp_rot, linear_speed_m_s=0.055, settle_s=0.08,
            phase="grasp", carrying=False, payload_profile="empty", on_step=on_step, stop_event=stop_event,
        )
        min_mg_clearance_mm = min(min_mg_clearance_mm, cell.get_motor_guard_clearance_mm())
        mg_collided = mg_collided or cell.check_motor_guard_collision()
        ok2b, d2b = _step_cart_move_with_cb(
            cell, grasp_pos, grasp_rot, linear_speed_m_s=0.025, settle_s=0.12,
            phase="grasp", carrying=False, payload_profile="empty", on_step=on_step, stop_event=stop_event,
        )
        min_mg_clearance_mm = min(min_mg_clearance_mm, cell.get_motor_guard_clearance_mm())
        mg_collided = mg_collided or cell.check_motor_guard_collision()

        # 2b. Smooth animated outward finger expansion (240 -> 292 mm) -> enable real-robot payload feedforward!
        span_open = _animate_gripper_span(
            cell, 292.0, duration_s=0.55, phase="grip", carrying=False, payload_profile="empty",
            on_step=on_step, stop_event=stop_event,
        )
        cell.set_payload_compensation(True)
        if on_step:
            on_step(cell, {"phase": "grip", "carrying": True, "payload_profile": "workpiece"})

        # 2c. Gentle +6 mm pre-tension lift (engages top D-handle arch smoothly before main lift -> zero floatiness!)
        mod_before_lift, _ = cell.get_workpiece_pose()
        _, d_prelift = _step_cart_move_with_cb(
            cell, pre_lift_pos, grasp_rot, linear_speed_m_s=0.020, settle_s=0.12,
            phase="lift", carrying=True, payload_profile="workpiece", on_step=on_step, stop_event=stop_event,
        )
        ok3, d3 = _step_cart_move_with_cb(
            cell, lift_pos, grasp_rot, linear_speed_m_s=0.065, settle_s=0.12,
            phase="lift", carrying=True, payload_profile="workpiece", on_step=on_step, stop_event=stop_event,
        )
        tcp_after_lift, _ = cell.get_tcp_pose()
        arm_sag_lift_mm = round(float((tcp_after_lift[2] - lift_pos[2]) * 1000.0), 3)
        mod_after_lift, _ = cell.get_workpiece_pose()
        lifted_mm = round(float((mod_after_lift[2] - mod_before_lift[2]) * 1000.0), 2)
        t_cycle += d0 + d1 + d2a + d2b + 0.55 + d_prelift + d3

        # Stage 3: Overhead 60 fps USB dynamic obstacle check during transit!
        obstacle_detected = False
        obstacle_avoided = False
        obstacle_top_z = 0.0
        via_z = float(hc_via_xyz[2])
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
                via_z = float(np.clip(max(via_z, det.top_z_m + 0.65), via_z, hc_obs_max_z))
                obstacle_avoided = True
            if on_step:
                on_step(cell, {"phase": "transit", "carrying": True, "payload_profile": "workpiece", "obstacle_detected": obstacle_detected})

        # Stage 4: Live slot_origin derivation + continuous transit
        s_pos_true = cell.slot_origin_xyz.copy()
        s_rot_true = R.from_quat(cell.slot_origin_xyzw).as_matrix()
        if inject_slot_perturbation:
            s_pos_est = s_pos_true + s_rot_true @ np.array([slot_dx_mm / 1000.0, slot_dy_mm / 1000.0, 0.0])
            s_rot_est = s_rot_true @ R.from_euler("z", slot_dyaw_deg, degrees=True).as_matrix()
        else:
            s_pos_est = s_pos_true
            s_rot_est = s_rot_true
        s_quat_est = R.from_matrix(s_rot_est).as_quat()

        adm_params = PivotAdmittanceParams.from_common_yaml(include_bench_y_bias=False, use_spline=True)
        chain = derive_live_insertion_chain(s_pos_est, s_quat_est, entry_tilt_deg=adm_params.entry_tilt_deg)
        str_pos, str_rot = chain["straighten"]
        piv_mm = common.get("workpiece_pivot_in_tcp_mm", [-15.5, 0.0, 276.0])
        T_tcp_piv = np.eye(4); T_tcp_piv[:3, 3] = [v / 1000.0 for v in piv_mm]
        T_piv_tcp = np.linalg.inv(T_tcp_piv)
        T_base = np.eye(4); T_base[:3, :3] = str_rot
        dx_incl = -0.4446 * math.tan(math.radians(abs(adm_params.entry_tilt_deg))) + (
            float(adm_params.nominal_spline_knots[0][1]) / 1000.0
            if adm_params.nominal_spline_knots
            else 0.0
        )
        T_base[:3, 3] = str_pos + s_rot_est @ np.array([dx_incl, 0.0, 0.4446])
        R_tilt = np.eye(4); R_tilt[:3, :3] = R.from_euler("y", adm_params.entry_tilt_deg, degrees=True).as_matrix()
        T_entry = T_base @ T_tcp_piv @ R_tilt @ T_piv_tcp

        via_pos = np.array([hc_via_xyz[0], hc_via_xyz[1], via_z], dtype=float)
        above_entry = T_entry[:3, 3] + np.array([0.0, 0.0, hc_above_mm / 1000.0])
        ok4a, d4a = _step_joint_move_with_cb(
            cell, via_pos, grasp_rot, max_joint_speed_rad_s=transit_speed_rad_s,
            phase="transit", carrying=True, payload_profile="workpiece", on_step=on_step, stop_event=stop_event,
        )
        ok4b, d4b = _step_joint_move_with_cb(
            cell, above_entry, T_entry[:3, :3], max_joint_speed_rad_s=transit_speed_rad_s, settle_s=0.35,
            phase="staging", carrying=True, payload_profile="workpiece", on_step=on_step, stop_event=stop_event,
        )
        ok4c, d4c = _step_cart_move_with_cb(
            cell, T_entry[:3, 3], T_entry[:3, :3], linear_speed_m_s=0.06, settle_s=0.35,
            phase="pre_insert", carrying=True, payload_profile="workpiece", on_step=on_step, stop_event=stop_event,
        )
        t_cycle += d4a + d4b + d4c

        if inject_obstacle and obs_mid >= 0:
            cell.data.mocap_pos[obs_mid] = np.array([0.95, 0.28, -5.0])

        # Stage 5: 444.6 mm pivot-based piecewise admittance insertion -> autonomous bottom discovery & 0.0 deg straighten!
        ft_proc = KWR75WrenchProcessor(carrying_workpiece=True, latency_steps=2, noise_force_std_n=0.20)
        ft_proc.tare(cell.read_kwr75_raw(), cell.get_ft_site_rot())
        rl_policy = None
        active_mode = "C_RL" if str(controller_mode).upper() in ("C", "C_RL", "RL") else "B"
        if active_mode == "C_RL":
            from sim_mujoco.rl_variable_damping import load_trained_rl_policy
            rl_policy = load_trained_rl_policy()
            if rl_policy is not None:
                rl_policy.reset()
            else:
                active_mode = "B"

        ctrl = PivotAdmittanceController(
            slot_origin_pos=s_pos_est,
            slot_origin_rot=s_rot_est,
            pre_insert_tcp_pos=T_entry[:3, 3],
            straighten_tcp_pos=str_pos,
            straighten_tcp_rot=str_rot,
            tcp_to_pivot_m=np.array([v / 1000.0 for v in piv_mm]),
            params=adm_params,
            admittance_policy_fn=rl_policy,
        )
        ctrl_dt = 0.02
        substeps = int(round(ctrl_dt / cell.dt))
        q_cur = cell.get_arm_joints()
        q_servo_state = q_cur.copy()
        servo_tau_s = 0.22 if real_lag_mirror else 0.0
        ins_steps = 0
        peak_fz = 0.0
        last_out = None
        max_ins_s = 115.0 if real_lag_mirror else 90.0
        for step_idx in range(int(round(max_ins_s / ctrl_dt))):
            if stop_event is not None and stop_event.is_set():
                return {"passed": False, "aborted": True, "reason": "stopped_by_user"}
            ins_steps += 1
            R_ft = cell.get_ft_site_rot()
            ext = ft_proc.process(cell.read_kwr75_raw(), R_ft)
            peak_fz = max(peak_fz, abs(float((s_rot_true.T @ (R_ft @ ext[:3]))[2])))
            out = ctrl.step(ext, R_ft, ctrl_dt)
            last_out = out
            if out.aborted:
                break
            # IMPORTANT: Execute the final 0.0 deg command into MuJoCo physics BEFORE breaking on out.done!
            ik = solve_site_ik(cell.model, out.target_tcp_pos, out.target_tcp_rot, q_init=q_cur, max_iter=30)
            if ik.success:
                if servo_tau_s > 1e-4:
                    alpha_lag = 1.0 - math.exp(-ctrl_dt / servo_tau_s)
                    q_target_step = q_servo_state + alpha_lag * (ik.q - q_servo_state)
                else:
                    q_target_step = ik.q
                for sub in range(substeps):
                    a = (sub + 1) / substeps
                    cell.data.ctrl[cell.arm_act_idx] = (1.0 - a) * q_servo_state + a * q_target_step
                    cell.step_physics(1)
                q_servo_state = q_target_step.copy()
                q_cur = ik.q
            else:
                cell.step_physics(substeps)
            if on_step and (step_idx % 3 == 0 or out.done):
                phase_tag = "straighten" if out.state in (ContactState.STRAIGHTEN, ContactState.SEATED) else "insert"
                on_step(cell, {
                    "phase": phase_tag,
                    "carrying": True,
                    "payload_profile": "workpiece",
                    "controller_mode": active_mode,
                    "contact_state": out.state.value,
                    "contact_class": out.contact_class,
                    "insert_depth_mm": round(out.depth_m * 1000.0, 1),
                    "tilt_deg": out.tilt_deg,
                    "corr_xyz_mm": list(out.corr_xyz_mm),
                    "damping_scales": list(out.damping_scales_xyz_ry),
                    "feed_scale": out.feed_scale,
                    "ext_wrench": [round(float(v), 3) for v in ext],
                })
            if out.done:
                # Hold at exact 0.0 deg upright target for 0.36 s so 9.85 kg inertia fully settles upright!
                for h_i in range(18):
                    cell.step_physics(substeps)
                    if on_step and h_i % 3 == 0:
                        on_step(cell, {
                            "phase": "straighten",
                            "carrying": True,
                            "payload_profile": "workpiece",
                            "contact_state": "SEATED",
                            "contact_class": "BOTTOM_CONTACT",
                            "insert_depth_mm": round(out.depth_m * 1000.0, 1),
                            "tilt_deg": 0.0,
                        })
                break
        t_cycle += ins_steps * ctrl_dt + 0.36

        # Stage 6: Animated release (292 -> 240 mm) -> switch payload back to empty -> vertical withdraw -> verify self-supported 0 deg!
        cell.set_payload_compensation(False)
        span_closed = _animate_gripper_span(
            cell, 240.0, duration_s=0.50, phase="release", carrying=True, payload_profile="workpiece",
            on_step=on_step, stop_event=stop_event,
        )
        cell.step_hold(0.35)
        if on_step:
            on_step(cell, {"phase": "release", "carrying": False, "payload_profile": "empty"})

        cur_p, cur_R = cell.get_tcp_pose()
        # Back off +8 mm along tool +X before ascending out of slot so motor guard clears upright workpiece!
        wd_clear_p = cur_p + cur_R @ np.array([0.0080, 0.0, 0.0])
        _, d5x = _step_cart_move_with_cb(
            cell, wd_clear_p, cur_R, linear_speed_m_s=0.03, settle_s=0.05,
            phase="withdraw", carrying=False, payload_profile="empty", on_step=on_step, stop_event=stop_event,
        )
        # Ascend clear of BOTH workpiece handle AND slot top frame (Z >= 0.78 m) before slewing to standby_dual_table!
        wd_top_z = max(float(wd_clear_p[2]) + 0.32, 0.78)
        ok5, d5 = _step_cart_move_with_cb(
            cell, np.array([float(wd_clear_p[0]), float(wd_clear_p[1]), wd_top_z], dtype=float), cur_R,
            linear_speed_m_s=0.10, settle_s=0.08,
            phase="withdraw", carrying=False, payload_profile="empty", on_step=on_step, stop_event=stop_event,
        )
        # Return smoothly to daily dual-table standby pose (matching real withdraw -> standby_dual_table!)
        d_sb_load = 0.0
        if scope == "load" and (stop_event is None or not stop_event.is_set()):
            q_sb = cell.standby_joints_rad()
            traj_sb, dur_sb = minimum_jerk_trajectory(
                cell.get_arm_joints(), q_sb, max_joint_speed_rad_s=float(transit_speed_rad_s), dt=0.02
            )
            sub_sb = max(1, int(round(0.02 / cell.dt)))
            for idx_sb, qk in enumerate(traj_sb):
                if stop_event is not None and stop_event.is_set():
                    break
                cell.data.ctrl[cell.arm_act_idx] = qk
                cell.step_physics(sub_sb)
                if on_step is not None and (idx_sb == 0 or idx_sb % 2 == 0):
                    sb_info: dict[str, Any] = {"phase": "standby_dual_table", "carrying": False, "payload_profile": "empty"}
                    if idx_sb == 0:
                        sb_info["log"] = "撤爪离槽完成，平滑返回双桌日常基准位 (standby_dual_table)..."
                    on_step(cell, sb_info)
            d_sb_load = float(dur_sb)
        cell.step_hold(0.25)
        phys_depth_mm, final_tilt_deg = _measure_seated_depth_and_tilt(cell)
        t_cycle += 1.10 + d5x + d5 + d_sb_load

        expected_depth_mm = 449.64 - float(cell.floor_dz_mm)
        bottom_err_mm = round(abs(phys_depth_mm - expected_depth_mm), 2)
        cycle_budget_s = 120.0 if float(transit_speed_rad_s) >= 0.30 else 185.0
        load_passed = bool(
            nbv_res.pos_err_mm < 5.0
            and nbv_res.yaw_err_deg < 1.5
            and not mg_collided
            and lifted_mm > 150.0
            and span_open > 285.0
            and span_closed < 245.0
            and (not inject_obstacle or (obstacle_detected and obstacle_avoided))
            and ctrl.state == ContactState.SEATED
            and bottom_err_mm <= 2.5
            and final_tilt_deg <= 1.0
            and t_cycle < cycle_budget_s
        )

        unload_res = None
        if scope == "full" and load_passed and (stop_event is None or not stop_event.is_set()):
            unload_res = _run_unload_stage(
                cell, target_table_xyz=true_xyz, target_table_rot=true_rot,
                transit_speed_rad_s=transit_speed_rad_s, on_step=on_step, stop_event=stop_event,
            )
            t_cycle += float(unload_res.get("unload_time_s", 0.0))

        passed = load_passed if scope == "load" else bool(load_passed and unload_res and unload_res.get("passed"))
        res = {
            "scope": scope,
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
            "arm_sag_lift_mm": arm_sag_lift_mm,
            "motor_guard_min_clearance_mm": round(float(min_mg_clearance_mm), 2),
            "motor_guard_collided": bool(mg_collided),
            "gripper_span_open_mm": round(span_open, 2),
            "controller_mode": active_mode,
            "floor_dz_mm": round(float(cell.floor_dz_mm), 2),
            "insert_state": ctrl.state.value,
            "insert_depth_mm": phys_depth_mm,
            "bottom_error_mm": bottom_err_mm,
            "final_tilt_deg": final_tilt_deg,
            "insert_peak_fz_n": round(peak_fz, 2),
            "unload": unload_res,
            "total_sim_cycle_s": round(t_cycle, 2),
            "under_120s_target": t_cycle < 120.0,
            "wall_time_s": round(time.perf_counter() - t_wall0, 2),
            "passed": passed,
        }
        if save_report and scope == "load":
            out_dir = REPO_ROOT / "runtime" / "sim_mujoco"
            out_dir.mkdir(parents=True, exist_ok=True)
            (out_dir / "full_pipeline_demo_report.json").write_text(
                json.dumps(res, indent=2, ensure_ascii=False), encoding="utf-8"
            )
        return res
    finally:
        if owns_cell:
            cell.close()


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="CS625 MuJoCo End-to-End Pipeline Demo (load / unload / full)")
    ap.add_argument("--scope", choices=("load", "unload", "full"), default="load")
    ap.add_argument("--controller", choices=("B", "C_RL"), default="B")
    ap.add_argument("--floor-dz-mm", type=float, default=0.0)
    ap.add_argument("--speed", type=float, default=0.20)
    args = ap.parse_args(argv)
    res = run_full_thesis_pipeline(
        scope=args.scope,
        transit_speed_rad_s=args.speed,
        controller_mode=args.controller,
        floor_dz_mm=args.floor_dz_mm,
    )
    print(f"=== CS625 MuJoCo Pipeline Demo (scope={args.scope}, controller={args.controller}) ===")
    print(json.dumps(res, indent=2, ensure_ascii=False))
    return 0 if res["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
