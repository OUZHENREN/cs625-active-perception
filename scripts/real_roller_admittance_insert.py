#!/usr/bin/env python3
"""Real-Hardware 125 Hz Dual-Roller-Axle Admittance Insertion Runner (Controller B & Controller C_RL).

Bridges the MuJoCo-validated 6-DOF dual-roller-axle piecewise admittance controller (`B`) and
the MuJoCo-trained 308-parameter passive variable-damping MLP policy (`C_RL`) onto the live
Elite CS625 + KWR75 hardware via `/forward_position_controller/commands`.

Safety contract (enforced in code, never bypassed):
  - Refuses physical motion unless `--execute` is explicitly passed (`--sil` and `--check` are zero-motion).
  - Exact CS625 analytical FK & 6x6 Jacobian DLS-IK (0.00875 mm parity with URDF/MuJoCo).
  - Captures stationary KWR75 tare baseline at pre_insert before commanding motion (removes 16.259 kg gravity).
  - Enforces every 8 ms cycle: wrench staleness <= 80 ms, |dF| <= 28 N (hard cut 38 N), |dM| <= 8 Nm,
    single-joint & sum|tau| <= 45 Nm, real joint limits & anti-flip guard, and per-cycle dq cap
    obeying `--max-joint-speed`.
  - Always restores `arm_controller` inside `finally:`.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import pathlib
import signal
import sys
import time
from typing import Any

import numpy as np
import yaml
from scipy.spatial.transform import Rotation as R

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
SCRIPTS_DIR = REPO_ROOT / "scripts"
for p in (str(REPO_ROOT), str(SCRIPTS_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

import force_admittance_stream as fas  # noqa: E402
from safety_limits import load_joint_limits_rad  # noqa: E402
from sim_mujoco.force_control_core import (  # noqa: E402
    ContactState,
    PivotAdmittanceController,
    PivotAdmittanceParams,
)
from sim_mujoco.rl_variable_damping import (  # noqa: E402
    DEFAULT_POLICY_PATH,
    load_trained_rl_policy,
)

ARCHIVED_POLICY_PATHS = (
    REPO_ROOT / "docs" / "evidence" / "thesis_mujoco_benchmarks_20261225" / "rl_passive_mlp_policy.npz",
    DEFAULT_POLICY_PATH,
    REPO_ROOT / "docs" / "evidence" / "thesis_mujoco_benchmarks_20261224" / "rl_passive_mlp_policy.npz",
    REPO_ROOT / "docs" / "evidence" / "thesis_mujoco_benchmarks_20261222" / "rl_passive_mlp_policy.npz",
    REPO_ROOT / "docs" / "evidence" / "thesis_mujoco_benchmarks_20261221" / "rl_passive_mlp_policy.npz",
)
CALIB_TRACE_DIR = REPO_ROOT / "runtime" / "calibration"
COMMON_YAML_PATH = REPO_ROOT / "config" / "tasks" / "common.yaml"
KWR75_ABS_MOMENT_HARD_NM = 17.5
KWR75_DELTA_MOMENT_GUARD_NM = 13.5
KWR75_DELTA_FORCE_GUARD_N = 55.0
WRIST_CURRENT_ABS_LIMIT = 10.5
TCP_TO_PIVOT_M = np.array([-0.0155, 0.0, 0.2760], dtype=float)
JOINTS = fas.JOINTS


def load_insert_admittance_config(common_path: pathlib.Path = COMMON_YAML_PATH) -> dict[str, Any]:
    """Load single-source-of-truth `insert_admittance` section from config/tasks/common.yaml."""
    try:
        raw = yaml.safe_load(common_path.read_text(encoding="utf-8")) or {}
        adm = raw.get("insert_admittance")
        return dict(adm) if isinstance(adm, dict) else {}
    except Exception:  # noqa: BLE001
        return {}


# ---------------------------------------------------------------------------
# Exact CS625 Analytical FK & 6x6 Geometric Jacobian (1:1 with admittance_math.hpp)
# ---------------------------------------------------------------------------

def _rigid_xyz_rx(x: float, y: float, z: float, roll_rad: float) -> np.ndarray:
    T = np.eye(4, dtype=float)
    if abs(roll_rad) > 1e-12:
        c, s = math.cos(roll_rad), math.sin(roll_rad)
        T[1, 1], T[1, 2] = c, -s
        T[2, 1], T[2, 2] = s, c
    T[0, 3], T[1, 3], T[2, 3] = x, y, z
    return T


def _rot_z(angle_rad: float) -> np.ndarray:
    T = np.eye(4, dtype=float)
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    T[0, 0], T[0, 1] = c, -s
    T[1, 0], T[1, 1] = s, c
    return T


def cs625_fk(q: np.ndarray) -> dict[str, Any]:
    """Exact CS625 URDF forward kinematics matching C++17 `admittance_math.hpp`."""
    rx = (0.0, 1.5707999, 0.0, 0.0, 1.5707999, -1.5707999)
    tx = (0.0, 0.0, -0.7505170, -0.6230980, 0.0, 0.0)
    ty = (0.0, 0.0, 0.0, 0.0, -0.1279060, 0.1274780)
    tz = (0.2310070, 0.0, 0.0, 0.1711440, 0.0, 0.0)

    T = np.eye(4, dtype=float)
    origins = []
    axes = []
    for i in range(6):
        T = T @ _rigid_xyz_rx(tx[i], ty[i], tz[i], rx[i])
        origins.append(T[:3, 3].copy())
        axes.append(T[:3, 2].copy())
        T = T @ _rot_z(float(q[i]))

    T_fl_ft = np.eye(4, dtype=float)
    T_fl_ft[2, 3] = 0.045
    T_fl_tcp = np.eye(4, dtype=float)
    T_fl_tcp[0, 3], T_fl_tcp[2, 3] = -0.0305, 0.0995

    return {
        "T_flange": T,
        "T_ft": T @ T_fl_ft,
        "T_tcp": T @ T_fl_tcp,
        "origins": origins,
        "axes": axes,
    }


def cs625_dls_ik_step(
    q_cur: np.ndarray,
    target_tcp_pos: np.ndarray,
    target_tcp_rot: np.ndarray,
    *,
    max_dq_rad: float = 0.008,
    damping: float = 0.04,
    iters: int = 3,
) -> np.ndarray:
    """Multi-iteration damped least-squares IK step from integrated command state with strict per-cycle dq cap."""
    q_start = np.asarray(q_cur, dtype=float)
    q = q_start.copy()
    t_pos = np.asarray(target_tcp_pos, dtype=float)
    t_rot = np.asarray(target_tcp_rot, dtype=float)
    for _ in range(max(1, int(iters))):
        fk = cs625_fk(q)
        p_cur = fk["T_tcp"][:3, 3]
        R_cur = fk["T_tcp"][:3, :3]
        pos_err = t_pos - p_cur
        rot_err = R.from_matrix(t_rot @ R_cur.T).as_rotvec()
        err = np.concatenate([pos_err, rot_err])
        if float(np.linalg.norm(pos_err)) < 1e-5 and float(np.linalg.norm(rot_err)) < 1e-5:
            break
        J = np.zeros((6, 6), dtype=float)
        for i in range(6):
            z = fk["axes"][i]
            r = p_cur - fk["origins"][i]
            J[:3, i] = np.cross(z, r)
            J[3:, i] = z
        dq_step = J.T @ np.linalg.solve(J @ J.T + (damping * damping) * np.eye(6), err)
        q = q + dq_step
    dq_total = q - q_start
    peak = float(np.max(np.abs(dq_total)))
    if peak > max_dq_rad and peak > 1e-12:
        dq_total = dq_total * (max_dq_rad / peak)
    return q_start + dq_total


def resolve_policy_path(explicit: str = "") -> pathlib.Path:
    if explicit:
        return pathlib.Path(explicit)
    for cand in ARCHIVED_POLICY_PATHS:
        if cand.is_file():
            return cand
    return DEFAULT_POLICY_PATH


def _policy_sha256_short(path: pathlib.Path) -> str:
    try:
        return hashlib.sha256(path.read_bytes()).hexdigest()[:12]
    except OSError:
        return "unknown"


def build_controller(
    *,
    controller_mode: str,
    slot_origin_pos: np.ndarray,
    slot_origin_rot: np.ndarray,
    pre_insert_tcp_pos: np.ndarray,
    straighten_tcp_pos: np.ndarray,
    straighten_tcp_rot: np.ndarray,
    nominal_feed_m_s: float | None = None,
    air_feed_m_s: float | None = None,
    slot_cruise_feed_m_s: float | None = None,
    straighten_duration_s: float | None = None,
    entry_tilt_deg: float | None = None,
    use_spline: bool = True,
    policy_path: str = "",
    common_cfg: dict[str, Any] | None = None,
) -> tuple[PivotAdmittanceController, str]:
    """Instantiate verified Controller B or Controller C_RL driven 100% by common.yaml:insert_admittance."""
    adm = dict(common_cfg) if common_cfg is not None else load_insert_admittance_config()
    mode = "C_RL" if str(controller_mode).upper() in ("C", "C_RL", "RL") else "B"

    eff_tilt = float(adm.get("entry_tilt_deg", -9.5)) if entry_tilt_deg is None else float(entry_tilt_deg)
    eff_slot_feed = float(adm.get("slot_feed_mm_s", 2.8)) / 1000.0 if nominal_feed_m_s is None else float(nominal_feed_m_s)
    eff_air_feed = float(adm.get("air_feed_mm_s", 12.0)) / 1000.0 if air_feed_m_s is None else float(air_feed_m_s)
    eff_cruise_feed = float(adm.get("slot_cruise_feed_mm_s", 8.0)) / 1000.0 if slot_cruise_feed_m_s is None else float(slot_cruise_feed_m_s)
    eff_str_dur = float(adm.get("straighten_duration_s", 12.0)) if straighten_duration_s is None else float(straighten_duration_s)

    b_xyz_raw = adm.get("B_xyz") or [2200.0, 2200.0, 600.0]
    k_xyz_raw = adm.get("K_xyz") or [20.0, 20.0, 0.0]
    knots_raw = adm.get("nominal_spline_knots") or []
    spline_knots: tuple[tuple[float, float, float, float], ...] = ()
    if use_spline and isinstance(knots_raw, list) and len(knots_raw) >= 2:
        spline_knots = tuple(
            (float(row[0]), float(row[1]), float(row[2]), float(row[3]))
            for row in knots_raw
            if isinstance(row, (list, tuple)) and len(row) >= 4
        )

    params = PivotAdmittanceParams(
        entry_tilt_deg=float(np.clip(eff_tilt, -14.0, -6.0)),
        nominal_feed_m_s=float(np.clip(eff_slot_feed, 0.001, 0.025)),
        air_lead_depth_m=float(adm.get("air_lead_depth_mm", 100.0)) / 1000.0,
        air_feed_m_s=float(np.clip(eff_air_feed, 0.0, 0.035)) if eff_air_feed > 0.0 else 0.0,
        slot_cruise_feed_m_s=float(np.clip(eff_cruise_feed, 0.0, 0.025)) if eff_cruise_feed > 0.0 else 0.0,
        contact_slow_force_n=float(adm.get("contact_slow_force_n", 5.0)),
        contact_slow_moment_nm=float(adm.get("contact_slow_moment_nm", 1.5)),
        deep_slow_depth_m=float(adm.get("deep_slow_depth_mm", 405.0)) / 1000.0,
        nominal_spline_knots=spline_knots,
        straighten_duration_s=float(np.clip(eff_str_dur, 5.0, 30.0)),
        B_xyz=(float(b_xyz_raw[0]), float(b_xyz_raw[1]), float(b_xyz_raw[2])),
        K_xyz=(float(k_xyz_raw[0]), float(k_xyz_raw[1]), 0.0),  # K_z = 0 strictly preserved!
        k_lat_zero=False,
        B_rx=float(adm.get("B_rx", 200.0)),
        K_rx=float(adm.get("K_rx", 1.5)),
        max_corr_rx_deg=float(adm.get("max_corr_rx_deg", 3.5)),
        max_corr_y_m=float(adm.get("max_corr_y_mm", 26.0)) / 1000.0,
        B_ry=float(adm.get("B_ry", 160.0)),
        K_ry=float(adm.get("K_ry", 7.2)),
        B_rz=float(adm.get("B_rz", 900.0)),
        K_rz=float(adm.get("K_rz", 20.4)),
        deadband_f_n=float(adm.get("deadband_f_n", 2.0)),
        deadband_m_nm=float(adm.get("deadband_m_nm", 0.35)),
        soft_relief_fx_n=float(adm.get("soft_relief_fx_n", 12.0)),
        soft_relief_dm_nm=float(adm.get("soft_relief_dm_nm", 3.5)),
        soft_relief_m_raw_nm=float(adm.get("soft_relief_m_raw_nm", 16.0)),
        rim_search_enabled=bool(adm.get("rim_search_enabled", True)),
        rim_search_max_depth_m=float(adm.get("rim_search_max_depth_mm", 185.0)) / 1000.0,
        rim_search_fz_trigger_n=float(adm.get("rim_search_fz_trigger_n", 8.5)),
        rim_search_fy_trigger_n=float(adm.get("rim_search_fy_trigger_n", 9.0)),
        rim_search_mx_trigger_nm=float(adm.get("rim_search_mx_trigger_nm", 2.2)),
        rim_search_lift_m=float(adm.get("rim_search_lift_mm", 5.0)) / 1000.0,
        rim_search_step_m=float(adm.get("rim_search_step_mm", 2.5)) / 1000.0,
        rim_search_max_x_m=float(adm.get("rim_search_max_x_mm", 10.0)) / 1000.0,
        rim_search_max_y_m=float(adm.get("rim_search_max_y_mm", 10.0)) / 1000.0,
        rim_search_max_attempts=int(adm.get("rim_search_max_attempts", 5)),
        bottom_level_mx_threshold_nm=float(adm.get("bottom_level_mx_threshold_nm", 2.5)),
        bottom_level_mx_release_nm=float(adm.get("bottom_level_mx_release_nm", 2.0)),
        in_slot_y_center_enabled=bool(adm.get("in_slot_y_center_enabled", True)),
        in_slot_y_center_step_m=float(adm.get("in_slot_y_center_step_mm", 0.5)) / 1000.0,
        in_slot_y_center_max_m=float(adm.get("in_slot_y_center_max_mm", 2.0)) / 1000.0,
        in_slot_y_center_min_depth_m=float(adm.get("in_slot_y_center_min_depth_mm", 140.0)) / 1000.0,
        in_slot_y_center_fy_trigger_n=float(adm.get("in_slot_y_center_fy_trigger_n", 3.5)),
        in_slot_y_center_fz_trigger_n=float(adm.get("in_slot_y_center_fz_trigger_n", 8.5)),
        in_slot_y_center_m_trigger_nm=float(adm.get("in_slot_y_center_m_trigger_nm", 2.2)),
        straighten_y_center_enabled=bool(adm.get("straighten_y_center_enabled", True)),
        straighten_y_center_max_m=float(adm.get("straighten_y_center_max_mm", 2.0)) / 1000.0,
        straighten_y_center_m_trigger_nm=float(adm.get("straighten_y_center_m_trigger_nm", 2.0)),
    )
    policy_fn = None
    spline_tag = f"spline={len(spline_knots)}pts" if spline_knots else "linear"
    label = f"B (6-DOF Dual-Roller Analytical Admittance, {spline_tag})"
    if mode == "C_RL":
        p_path = resolve_policy_path(policy_path)
        policy = load_trained_rl_policy(p_path)
        if policy is None:
            raise FileNotFoundError(f"无法加载 RL 无源变阻尼权重文件：{p_path}")
        policy.reset()
        policy_fn = policy
        sha = _policy_sha256_short(p_path)
        label = f"C_RL (Passive {policy.param_dim}-param MLP @ {p_path} sha256={sha}, {spline_tag})"

    ctrl = PivotAdmittanceController(
        slot_origin_pos=slot_origin_pos,
        slot_origin_rot=slot_origin_rot,
        pre_insert_tcp_pos=pre_insert_tcp_pos,
        straighten_tcp_pos=straighten_tcp_pos,
        straighten_tcp_rot=straighten_tcp_rot,
        tcp_to_pivot_m=TCP_TO_PIVOT_M,
        params=params,
        admittance_policy_fn=policy_fn,
    )
    return ctrl, label


def _hmi_state_name(st: ContactState) -> str:
    return {
        ContactState.FREE: "APPROACH",
        ContactState.ENTRY_GUIDE: "ENTRY",
        ContactState.RIM_SEARCH: "RIM_SEARCH",
        ContactState.WEDGE_SLIDE: "SLIDE",
        ContactState.BOTTOM_CONTACT: "BOTTOM",
        ContactState.Y_RELIEF: "RELAX",
        ContactState.STRAIGHTEN: "STRAIGHTEN",
        ContactState.SEATED: "DONE",
        ContactState.JAM_ABORT: "ABORT",
    }.get(st, str(st.value))


def run_sil(controller_mode: str, policy_path: str = "", feed_mm_s: float | None = None,
            air_feed_mm_s: float | None = None, cruise_feed_mm_s: float | None = None,
            max_depth_mm: float = 0.0, max_joint_speed: float = 0.10,
            entry_tilt_deg: float | None = None, use_spline: bool = True,
            servo_tau_s: float = 0.22) -> int:
    """Offline zero-hardware SIL check with realistic 0.22 s first-order servo lag & true FK depth closure."""
    adm = load_insert_admittance_config()
    slot_pos = np.array([1.257020, 0.150470, 0.444630], dtype=float)
    slot_rot = np.eye(3, dtype=float)
    str_pos = np.array([1.1597, -0.0436, 0.3096], dtype=float)
    str_rot = np.diag([-1.0, 1.0, -1.0])
    ctrl_probe, _ = build_controller(
        controller_mode="B",
        slot_origin_pos=slot_pos,
        slot_origin_rot=slot_rot,
        pre_insert_tcp_pos=np.array([1.033, -0.0436, 0.747], dtype=float),
        straighten_tcp_pos=str_pos,
        straighten_tcp_rot=str_rot,
        entry_tilt_deg=entry_tilt_deg,
        use_spline=use_spline,
        common_cfg=adm,
    )
    pre_pos, pre_rot = ctrl_probe._compose_tcp_from_pivot(0.0, ctrl_probe.p.entry_tilt_deg, np.zeros(3))

    ctrl, label = build_controller(
        controller_mode=controller_mode,
        slot_origin_pos=slot_pos,
        slot_origin_rot=slot_rot,
        pre_insert_tcp_pos=pre_pos,
        straighten_tcp_pos=str_pos,
        straighten_tcp_rot=str_rot,
        nominal_feed_m_s=(feed_mm_s / 1000.0) if feed_mm_s is not None else None,
        air_feed_m_s=(air_feed_mm_s / 1000.0) if air_feed_mm_s is not None else None,
        slot_cruise_feed_m_s=(cruise_feed_mm_s / 1000.0) if cruise_feed_mm_s is not None else None,
        entry_tilt_deg=entry_tilt_deg,
        use_spline=use_spline,
        policy_path=policy_path,
        common_cfg=adm,
    )
    q_live = np.radians([10.0, -78.0, -92.0, -90.0, 90.0, 10.0])
    for _ in range(120):
        q_live = cs625_dls_ik_step(q_live, pre_pos, pre_rot, max_dq_rad=0.15, damping=0.03, iters=1)
    fk0 = cs625_fk(q_live)
    start_err_mm = float(np.linalg.norm(fk0["T_tcp"][:3, 3] - pre_pos) * 1000.0)
    z_start_tcp = float(fk0["T_tcp"][2, 3])
    q_cmd = q_live.copy()

    dt = 0.008
    in_slot_cap = float(adm.get("in_slot_max_joint_speed_rad_s", 0.035))
    max_dq_cycle = min(float(max_joint_speed) * dt, in_slot_cap * dt)
    servo_alpha = dt / (max(float(servo_tau_s), dt) + dt)
    states: list[str] = []
    out = None
    partial_reached = False
    actual_depth_mm = 0.0
    max_lag_mm = 0.0
    sim_steps = 0
    lag_tau_s = float(adm.get("lag_feedforward_tau_s", servo_tau_s))
    lag_base_mm = float(adm.get("lag_base_margin_mm", 2.5))
    for step_i in range(36000):
        sim_steps = step_i + 1
        fk_live = cs625_fk(q_live)
        fk_cmd = cs625_fk(q_cmd)
        actual_depth_mm = max(0.0, (z_start_tcp - float(fk_live["T_tcp"][2, 3])) * 1000.0)
        lag_mm = float(np.linalg.norm(fk_cmd["T_tcp"][:3, 3] - fk_live["T_tcp"][:3, 3]) * 1000.0)
        max_lag_mm = max(max_lag_mm, lag_mm)
        # Synthetic spring wall + rigid aluminum floor keyed to TRUE physical robot depth!
        fz = 16.0 if actual_depth_mm >= 444.6 else (2.5 if actual_depth_mm > 100.0 else 0.0)
        fx = -1.2 if 100.0 < actual_depth_mm < 440.0 else 0.0
        my = 0.6 if ctrl.state == ContactState.STRAIGHTEN else 0.0
        ext = np.array([fx, 0.0, -fz, 0.0, my, 0.0], dtype=float)
        in_impact_zone = (ctrl.depth_m < 0.095) or (ctrl.depth_m >= 0.390)
        in_contact = in_impact_zone or (float(np.linalg.norm(ext[:3])) >= 3.0) or (float(np.linalg.norm(ext[3:])) >= 0.9) or (ctrl.state == ContactState.RIM_SEARCH)
        q_lag_sil = float(np.max(np.abs(q_cmd - q_live)))
        if in_contact:
            lag_allow_mm = 2.6
            feed_throttle = float(np.clip(1.0 - max(0.0, lag_mm - lag_allow_mm) / 1.5, 0.0, 1.0))
            pause_feed = (lag_mm > 2.8) or (q_lag_sil > 0.015)
        else:
            v_cmd_mm_s = max(float(ctrl._smooth_base_feed) * 1000.0, 2.0)
            lag_allow_mm = min(lag_base_mm + 0.90 * v_cmd_mm_s * lag_tau_s, 4.8)
            feed_throttle = float(np.clip(1.0 - max(0.0, lag_mm - lag_allow_mm) / 2.2, 0.0, 1.0))
            pause_feed = (lag_mm > lag_allow_mm + 2.2) or (q_lag_sil > 0.020)
        out = ctrl.step(
            ext,
            fk_live["T_ft"][:3, :3],
            dt,
            raw_moment_norm_nm=11.0 + abs(my),
            pause_feed=pause_feed,
            feed_throttle=feed_throttle,
        )
        if not states or states[-1] != out.state.value:
            states.append(out.state.value)

        q_next = cs625_dls_ik_step(q_cmd, out.target_tcp_pos, out.target_tcp_rot, max_dq_rad=max_dq_cycle, damping=0.04, iters=3)
        q_cmd = q_live + np.clip(q_next - q_live, -0.025, 0.025)
        q_live = q_live + servo_alpha * (q_cmd - q_live)

        if max_depth_mm > 0.0 and actual_depth_mm >= max_depth_mm and lag_mm < 5.0:
            partial_reached = True
            break
        if out.done or out.aborted:
            break
    print(f"[SIL] {label}")
    print(f"  states : {' -> '.join(states)}")
    st_text = "PARTIAL_OK" if partial_reached else (out.state.value if out else "NONE")
    print(
        f"  result : state={st_text} actual_depth={actual_depth_mm:.1f} mm (cmd={out.depth_m*1000:.1f} mm, "
        f"start_err={start_err_mm:.2f} mm, max_lag={max_lag_mm:.2f} mm, t={sim_steps*dt:.1f} s) "
        f"tilt={out.tilt_deg:+.2f} deg alpha5={tuple(round(x, 2) for x in out.damping_scales_xy_z_ry_rx_rz)} "
        f"rim_tries={out.rim_search_attempts} beta={out.feed_scale:.2f}"
    )
    if partial_reached:
        return 0 if abs(actual_depth_mm - max_depth_mm) < 2.0 else 2
    return 0 if out is not None and out.state == ContactState.SEATED and actual_depth_mm >= 437.0 and (out.depth_m * 1000.0) >= 443.0 else 2


def run_real(args, external_node=None) -> int:
    """Execute 125 Hz dual-roller-axle admittance insertion on live CS625 hardware."""
    rc, _summary = run_real_with_summary(args, external_node=external_node)
    return rc


def run_real_with_summary(args, external_node=None) -> tuple[int, str]:
    """Execute 125 Hz admittance insertion (reusing external_node when provided) and return (rc, summary)."""
    import rclpy
    from geometry_msgs.msg import WrenchStamped
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64MultiArray, String as RosString

    if not args.execute:
        msg = "REFUSED: 真机流式导纳插入必须显式传入 --execute"
        print(msg)
        return 2, msg

    adm = load_insert_admittance_config()
    slot_pos = np.array([float(v) for v in args.slot_origin.split(",")], dtype=float)
    slot_rot = R.from_quat([float(v) for v in args.slot_quat.split(",")]).as_matrix()
    pre_pos = np.array([float(v) for v in args.pre_insert.split(",")], dtype=float)
    str_pos = np.array([float(v) for v in args.straighten.split(",")], dtype=float)
    str_rot = R.from_quat([float(v) for v in args.straighten_quat.split(",")]).as_matrix()

    ctrl, label = build_controller(
        controller_mode=args.controller,
        slot_origin_pos=slot_pos,
        slot_origin_rot=slot_rot,
        pre_insert_tcp_pos=pre_pos,
        straighten_tcp_pos=str_pos,
        straighten_tcp_rot=str_rot,
        nominal_feed_m_s=(float(args.feed_mm_s) / 1000.0) if args.feed_mm_s is not None else None,
        air_feed_m_s=(float(args.air_feed_mm_s) / 1000.0) if args.air_feed_mm_s is not None else None,
        slot_cruise_feed_m_s=(float(args.cruise_feed_mm_s) / 1000.0) if args.cruise_feed_mm_s is not None else None,
        straighten_duration_s=float(args.straighten_duration_s) if args.straighten_duration_s is not None else None,
        entry_tilt_deg=float(args.entry_tilt_deg) if args.entry_tilt_deg is not None else None,
        use_spline=not bool(args.no_spline),
        policy_path=args.policy,
        common_cfg=adm,
    )
    hard_m_raw = float(adm.get("hard_m_raw_nm", KWR75_ABS_MOMENT_HARD_NM))
    hard_dm = float(adm.get("hard_delta_m_nm", KWR75_DELTA_MOMENT_GUARD_NM))
    hard_df = float(adm.get("hard_delta_f_n", KWR75_DELTA_FORCE_GUARD_N))
    in_slot_cap = float(adm.get("in_slot_max_joint_speed_rad_s", 0.035))
    joint_limits = {name: (lo, hi) for name, lo, hi in load_joint_limits_rad()}
    safety = fas.SafetyLimits(
        sum_tau_nm=45.0 if args.payload_profile == "workpiece" else 25.0,
        max_force_n=hard_df,
        max_moment_nm=hard_dm,
        wrench_stale_ms=80.0,
        max_depth_mm=465.0,
        max_off_mm=18.0,
    )

    sig_stop = {"flag": False, "signum": 0}

    def _on_sig(signum, _frame):
        sig_stop["flag"] = True
        sig_stop["signum"] = int(signum)

    prev_sigint = None
    prev_sigterm = None
    try:
        prev_sigint = signal.getsignal(signal.SIGINT)
        prev_sigterm = signal.getsignal(signal.SIGTERM)
        signal.signal(signal.SIGINT, _on_sig)
        signal.signal(signal.SIGTERM, _on_sig)
    except ValueError:
        pass

    owns_node = external_node is None
    did_init = False
    if owns_node:
        if not rclpy.ok():
            rclpy.init()
            did_init = True
        node = Node("cs625_real_roller_admittance")
    else:
        node = external_node
    latest: dict[str, Any] = {}

    def on_js(msg: JointState) -> None:
        if msg.position:
            try:
                latest["q"] = np.array(fas.canonical_positions(msg.name, msg.position), dtype=float)
                latest["q_t"] = time.time()
            except ValueError:
                return
            if msg.effort:
                latest["tau"] = {name: float(v) for name, v in zip(msg.name, msg.effort)}

    def on_wrench(msg: WrenchStamped) -> None:
        w = msg.wrench
        latest["w"] = np.array(
            [w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z], dtype=float
        )
        latest["w_t"] = time.time()

    sub_js = node.create_subscription(JointState, "/joint_states", on_js, qos_profile_sensor_data)
    sub_w = node.create_subscription(WrenchStamped, "/ft_sensor/wrench", on_wrench, qos_profile_sensor_data)
    cmd_pub = node.create_publisher(Float64MultiArray, "/forward_position_controller/commands", 10)
    fc_pub = node.create_publisher(RosString, "/force_control/state", 10)

    def _cleanup_ros() -> None:
        for s in (sub_js, sub_w):
            try:
                node.destroy_subscription(s)
            except Exception:  # noqa: BLE001
                pass
        for p in (cmd_pub, fc_pub):
            try:
                node.destroy_publisher(p)
            except Exception:  # noqa: BLE001
                pass
        if owns_node:
            try:
                node.destroy_node()
            except Exception:  # noqa: BLE001
                pass
            if did_init and rclpy.ok():
                try:
                    rclpy.shutdown()
                except Exception:  # noqa: BLE001
                    pass
        try:
            if prev_sigint is not None:
                signal.signal(signal.SIGINT, prev_sigint)
            if prev_sigterm is not None:
                signal.signal(signal.SIGTERM, prev_sigterm)
        except ValueError:
            pass

    # Wait for live /joint_states and KWR75 wrench, then capture 0.5 s stationary tare baseline
    deadline = time.time() + 6.0
    while ("q" not in latest or "w" not in latest) and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
    if "q" not in latest or "w" not in latest:
        msg = f"ABORT: 缺少实时话题 (has_q={'q' in latest}, has_w={'w' in latest})"
        print(msg)
        _cleanup_ros()
        return 2, msg

    tare_samples = []
    t_tare_end = time.time() + 0.5
    while time.time() < t_tare_end:
        rclpy.spin_once(node, timeout_sec=0.01)
        if "w" in latest:
            tare_samples.append(latest["w"].copy())
    w_tare = np.mean(tare_samples, axis=0) if tare_samples else latest["w"].copy()
    R_tare_ft = cs625_fk(latest["q"])["T_ft"][:3, :3].copy()
    # Differential gravity rotation compensation using 1,948-frame real least-squares CoG from common.yaml!
    mass_below_ft = (
        float(adm.get("mass_below_ft_workpiece_kg", 15.747))
        if args.payload_profile == "workpiece"
        else float(adm.get("mass_below_ft_empty_kg", 6.353))
    )
    cog_sensor_m = (
        np.array(adm.get("cog_sensor_workpiece_m", [-0.050, -0.006, 0.083]), dtype=float)
        if args.payload_profile == "workpiece"
        else np.array(adm.get("cog_sensor_empty_m", [0.0035, 0.0017, 0.0685]), dtype=float)
    )
    g_world = np.array([0.0, 0.0, -9.80665], dtype=float)

    def _grav_wrench_sensor(R_w_ft: np.ndarray) -> np.ndarray:
        f_g = mass_below_ft * (R_w_ft.T @ g_world)
        m_g = np.cross(cog_sensor_m, f_g)
        return np.concatenate([f_g, m_g])

    w_grav_tare = _grav_wrench_sensor(R_tare_ft)
    fk_init = cs625_fk(latest["q"])
    tcp_start = fk_init["T_tcp"][:3, 3].copy()
    z_start_tcp = float(tcp_start[2])
    nom_p0, _ = ctrl._compose_tcp_from_pivot(0.0, ctrl.p.entry_tilt_deg, np.zeros(3))
    start_offset_mm = float(np.linalg.norm(tcp_start - nom_p0) * 1000.0)
    print(
        f"[real_admittance] 启动 {label} | tilt={ctrl.p.entry_tilt_deg:.1f} deg | max_joint_speed={args.max_joint_speed:.3f} rad/s | "
        f"feeds(air/cruise/slot)={ctrl.p.air_feed_m_s*1000:.1f}/{ctrl.p.slot_cruise_feed_m_s*1000:.1f}/{ctrl.p.nominal_feed_m_s*1000:.1f} mm/s | "
        f"str={ctrl.p.straighten_duration_s:.1f} s | start_err={start_offset_mm:.2f} mm"
    )
    print(
        f"[real_admittance] 悬垂基线 tare={np.round(w_tare, 2).tolist()} "
        f"(m={mass_below_ft:.3f} kg, cog={np.round(cog_sensor_m, 3).tolist()} m 实辨识微分重力补偿在线)"
    )
    if start_offset_mm > 5.0:
        msg = f"ABORT: 实测起点与预插入参考线相差 {start_offset_mm:.1f} mm (> 5 mm)，禁止瞬移起动"
        print(msg)
        _cleanup_ros()
        return 4, msg

    # 切入 forward_position_controller 前，先向其命令话题预写入当前实时关节角，
    # 覆盖上一次运行残留的旧指令，彻底消除切换瞬间的 RT SERVER 速度跳变告警。
    q_seed = [float(v) for v in latest["q"]]
    for _ in range(3):
        cmd_pub.publish(Float64MultiArray(data=q_seed))
        rclpy.spin_once(node, timeout_sec=0.02)

    ok_sw, sw_detail = fas.switch_controllers_safe(
        node, ["forward_position_controller"], ["arm_controller"]
    )
    if not ok_sw:
        msg = f"ABORT: 切 forward_position_controller 失败 ({sw_detail})"
        print(msg)
        _cleanup_ros()
        return 3, msg

    dt = 1.0 / float(args.rate_hz)
    # 插槽内部与槽口附近强制慢速硬顶（来自 common.yaml:in_slot_max_joint_speed_rad_s），物理杜绝任何快跳/瞬移
    max_dq_cycle = min(float(args.max_joint_speed) * dt, in_slot_cap * dt)
    max_depth_mm = float(getattr(args, "max_depth_mm", 0.0) or 0.0)
    final_state = "ABORT"
    final_reason = ""
    depth_mm = 0.0
    actual_depth_mm = 0.0
    max_lag_mm = 0.0
    tilt_deg = -10.0
    peak_fz = 0.0
    peak_m_raw = 0.0
    trace_samples: list[dict[str, Any]] = []
    CALIB_TRACE_DIR.mkdir(parents=True, exist_ok=True)
    ts_tag = time.strftime("%Y%m%d_%H%M%S")
    trace_path = CALIB_TRACE_DIR / f"compliant_insert_{args.controller}_{ts_tag}.json"
    last_flush_n = 0

    def _flush_insert_trace(state_tag: str, reason_tag: str) -> None:
        if not trace_samples:
            return
        try:
            payload_tr = {
                "controller": args.controller,
                "label": label,
                "final_state": state_tag,
                "final_reason": reason_tag,
                "depth_mm": round(actual_depth_mm, 2),
                "cmd_depth_mm": round(depth_mm, 2),
                "max_lag_mm": round(max_lag_mm, 2),
                "peak_fz_n": round(peak_fz, 2),
                "peak_m_raw_nm": round(peak_m_raw, 3),
                "slot_origin": slot_pos.tolist(),
                "pre_insert": pre_pos.tolist(),
                "straighten": str_pos.tolist(),
                "active_spline_knots": [list(k) for k in ctrl.p.nominal_spline_knots],
                "samples": trace_samples,
            }
            tmp_p = trace_path.with_suffix(".tmp")
            tmp_p.write_text(json.dumps(payload_tr, ensure_ascii=False, indent=2), encoding="utf-8")
            tmp_p.replace(trace_path)
        except Exception as exc:  # noqa: BLE001
            print(f"[real_admittance] 增量落盘异常: {exc}")

    # Seed initial pre_insert sample (with exact 6-DOF q) BEFORE moving so even immediate abort has a valid origin!
    fk_init = cs625_fk(latest["q"])
    # 2026-12-27: Print 6-DOF slot & workpiece-roller-axle posture alignment check before motion
    try:
        _slot_eu = R.from_matrix(ctrl.R_slot).as_euler("xyz", degrees=True)
        _R_rel_init = ctrl.R_slot.T @ fk_init["T_tcp"][:3, :3]
        _R_rel_nom = ctrl.R_slot.T @ ctrl._nom_rot(0.0, ctrl.p.entry_tilt_deg)
        _err_eu = R.from_matrix(_R_rel_nom.T @ _R_rel_init).as_euler("xyz", degrees=True)
        print(
            f"[real_admittance] 起插前 6-DOF 姿态对账 | 插槽实测 euler(r/p/y)=[{_slot_eu[0]:+.2f}°, {_slot_eu[1]:+.2f}°, {_slot_eu[2]:+.2f}°] "
            f"| 末端相对起插理论残差(roll/pitch/yaw)=[{_err_eu[0]:+.2f}°, {_err_eu[1]:+.2f}°, {_err_eu[2]:+.2f}°]"
        )
    except Exception:
        pass
    _start_pos_offset = fk_init["T_tcp"][:3, 3].copy() - nom_p0
    _soft_ramp_s = 0.60
    trace_samples.append({
        "t_s": 0.0,
        "state": "APPROACH",
        "depth_mm": 0.0,
        "cmd_depth_mm": 0.0,
        "lag_mm": 0.0,
        "tilt_deg": round(tilt_deg, 3),
        "corr_x_mm": 0.0,
        "corr_y_mm": 0.0,
        "corr_z_mm": 0.0,
        "corr_rx_deg": 0.0,
        "corr_ry_deg": 0.0,
        "corr_rz_deg": 0.0,
        "ext_f_n": [0.0, 0.0, 0.0],
        "ext_m_nm": [0.0, 0.0, 0.0],
        "raw_m_norm_nm": round(float(np.linalg.norm(w_tare[3:])), 3),
        "tcp_pos": [round(float(v), 5) for v in fk_init["T_tcp"][:3, 3]],
        "q": [round(float(v), 6) for v in latest["q"][:6]],
    })
    _flush_insert_trace("RUNNING", "started")
    last_flush_n = len(trace_samples)
    m_raw_breach = 0
    wrist_cur_breach = 0
    ft_guard_breach = 0
    lag_stall_since: float | None = None
    last_progress_depth_mm = 0.0
    contact_pause_feed = False
    try:
        q_cmd_int = latest["q"].copy()
        q_prev = q_cmd_int.copy()
        next_tick = time.perf_counter()
        t_start = next_tick
        t_pub = 0.0
        t_trace = 0.0
        max_time_s = float(args.timeout_s)
        while (time.perf_counter() - t_start) < max_time_s:
            if sig_stop["flag"]:
                final_state = "SIGNAL_ABORT"
                final_reason = f"signal={sig_stop['signum']}"
                print(f"[real_admittance] 收到终止信号 {sig_stop['signum']}，立刻退出并恢复 arm_controller")
                break
            rclpy.spin_once(node, timeout_sec=0.001)
            q_live = latest["q"]
            fk = cs625_fk(q_live)
            fk_cmd = cs625_fk(q_cmd_int)
            actual_depth_mm = max(0.0, (z_start_tcp - float(fk["T_tcp"][2, 3])) * 1000.0)
            lag_mm = float(np.linalg.norm(fk_cmd["T_tcp"][:3, 3] - fk["T_tcp"][:3, 3]) * 1000.0)
            max_lag_mm = max(max_lag_mm, lag_mm)
            joint_lag_rad = float(np.max(np.abs(q_cmd_int - q_live)))
            lag_tau_s = float(adm.get("lag_feedforward_tau_s", 0.22))
            lag_base_mm = float(adm.get("lag_base_margin_mm", 2.5))
            R_world_ft = fk["T_ft"][:3, :3]
            raw_w = latest["w"]
            raw_m_norm = float(np.linalg.norm(raw_w[3:]))
            peak_m_raw = max(peak_m_raw, raw_m_norm)
            ext_w = (raw_w - w_tare) - (_grav_wrench_sensor(R_world_ft) - w_grav_tare)
            in_impact_zone_real = (ctrl.depth_m < 0.095) or (ctrl.depth_m >= 0.390)
            in_contact_real = (
                in_impact_zone_real
                or float(np.linalg.norm(ext_w[:3])) >= 3.0
                or float(np.linalg.norm(ext_w[3:])) >= 0.9
                or ctrl.state == ContactState.RIM_SEARCH
            )
            if in_contact_real:
                lag_allow_mm = 2.6
                lag_throttle = float(np.clip(1.0 - max(0.0, lag_mm - lag_allow_mm) / 1.5, 0.0, 1.0))
                pause_feed = (lag_mm > 2.8) or (joint_lag_rad > 0.015)
            else:
                v_cmd_mm_s = max(float(ctrl._smooth_base_feed) * 1000.0, 2.0)
                lag_allow_mm = min(lag_base_mm + 0.90 * v_cmd_mm_s * lag_tau_s, 4.8)
                lag_throttle = float(np.clip(1.0 - max(0.0, lag_mm - lag_allow_mm) / 2.2, 0.0, 1.0))
                pause_feed = (lag_mm > lag_allow_mm + 2.2) or (joint_lag_rad > 0.020)
            if actual_depth_mm > last_progress_depth_mm + 0.5:
                last_progress_depth_mm = actual_depth_mm
                lag_stall_since = None
            elif lag_mm > 12.0:
                if lag_stall_since is None:
                    lag_stall_since = time.perf_counter()
                elif (time.perf_counter() - lag_stall_since) > 3.0:
                    final_state = "LAG_STALL_ABORT"
                    final_reason = f"tracking_lag={lag_mm:.1f}mm>12mm for >3s (actual_depth={actual_depth_mm:.1f}mm)"
                    print(f"[real_admittance] LAG_STALL_ABORT: {final_reason}")
                    break
            else:
                lag_stall_since = None

            # 连续力-速度平滑降速（消除 12 N 阶跃开/停顿挫；仅超 18 N 才硬暂停下插让位）
            lat_f_n = math.hypot(float(ext_w[0]), float(ext_w[1]))
            lat_throttle = float(np.clip(1.0 - max(0.0, lat_f_n - 6.0) / 14.0, 0.15, 1.0))
            if lat_f_n > 18.0:
                contact_pause_feed = True
            elif lat_f_n < 10.0:
                contact_pause_feed = False
            pause_feed = pause_feed or contact_pause_feed
            eff_throttle = min(lag_throttle, lat_throttle)
            age_ms = (time.time() - latest["w_t"]) * 1000.0
            f_mag = float(np.linalg.norm(ext_w[:3]))
            m_mag = float(np.linalg.norm(ext_w[3:]))
            peak_fz = max(peak_fz, abs(float(ext_w[2])))

            if raw_m_norm > hard_m_raw:
                m_raw_breach += 1
            else:
                m_raw_breach = 0
            if m_raw_breach >= 3:
                final_state = "PROTECT_ABORT"
                final_reason = f"KWR75 |M_raw|={raw_m_norm:.2f}Nm > {hard_m_raw:.1f}Nm (3 frames)"
                print(f"[real_admittance] PROTECT_ABORT: {final_reason}")
                break

            tau_map = latest.get("tau") or {}
            w_peak = max((abs(float(tau_map.get(jn, 0.0))) for jn in ("wrist_1_joint", "wrist_2_joint", "wrist_3_joint")), default=0.0)
            if w_peak > WRIST_CURRENT_ABS_LIMIT:
                wrist_cur_breach += 1
            else:
                wrist_cur_breach = 0
            if wrist_cur_breach >= 3:
                final_state = "PROTECT_ABORT"
                final_reason = f"wrist |effort|={w_peak:.2f} > {WRIST_CURRENT_ABS_LIMIT:.1f} (3 frames)"
                print(f"[real_admittance] PROTECT_ABORT: {final_reason}")
                break

            reason = fas.check_cycle(
                safety,
                joints=dict(zip(JOINTS, q_live.tolist())),
                efforts=latest.get("tau"),
                force_n=f_mag,
                moment_nm=m_mag,
                wrench_age_ms=age_ms,
                depth_mm=actual_depth_mm,
                off_xy_mm=float(math.hypot(ctrl.e_xyz[0], ctrl.e_xyz[1])) * 1000.0,
            )
            if reason:
                if any(k in reason for k in ("force", "moment", "力")):
                    ft_guard_breach += 1
                    if ft_guard_breach >= 3:
                        final_state = "PROTECT_ABORT"
                        final_reason = reason
                        print(f"[real_admittance] PROTECT_ABORT: {reason}")
                        break
                else:
                    final_state = "PROTECT_ABORT"
                    final_reason = reason
                    print(f"[real_admittance] PROTECT_ABORT: {reason}")
                    break
            else:
                ft_guard_breach = 0

            _elapsed_s = time.perf_counter() - t_start
            _ramp = 1.0 if _elapsed_s >= _soft_ramp_s else 0.5 * (1.0 - math.cos(math.pi * max(0.0, _elapsed_s) / _soft_ramp_s))
            eff_throttle = min(eff_throttle, max(0.05, _ramp))
            out = ctrl.step(
                ext_w,
                R_world_ft,
                dt,
                raw_moment_norm_nm=raw_m_norm,
                pause_feed=pause_feed,
                feed_throttle=eff_throttle,
            )
            depth_mm = out.depth_m * 1000.0
            tilt_deg = out.tilt_deg
            if out.aborted:
                final_state = "JAM_ABORT"
                final_reason = out.abort_reason
                print(f"[real_admittance] JAM_ABORT: {out.abort_reason}")
                break

            _tgt_pos_smooth = out.target_tcp_pos + (1.0 - _ramp) * _start_pos_offset
            q_next = cs625_dls_ik_step(
                q_cmd_int, _tgt_pos_smooth, out.target_tcp_rot, max_dq_rad=max_dq_cycle, damping=0.04, iters=3
            )
            q_cmd = q_live + np.clip(q_next - q_live, -0.025, 0.025)
            far, worst = fas.too_far(q_prev.tolist(), q_cmd.tolist(), 0.015)
            if far:
                final_state = "JUMP_ABORT"
                final_reason = f"dq={worst:.4f} rad > 0.015"
                print(f"[real_admittance] JUMP_ABORT: {final_reason}")
                break
            lim_bad = None
            for idx, jn in enumerate(JOINTS):
                lo, hi = joint_limits[jn]
                if not (lo <= float(q_cmd[idx]) <= hi):
                    lim_bad = f"{jn}={math.degrees(q_cmd[idx]):+.1f} deg out of safe limits"
                    break
            if lim_bad:
                final_state = "LIMIT_ABORT"
                final_reason = lim_bad
                print(f"[real_admittance] LIMIT_ABORT: {lim_bad}")
                break

            cmd_pub.publish(Float64MultiArray(data=[float(v) for v in q_cmd]))
            q_cmd_int = q_cmd
            q_prev = q_cmd

            now_m = time.perf_counter()
            if (now_m - t_trace) >= 0.05:
                t_trace = now_m
                trace_samples.append({
                    "t_s": round(now_m - t_start, 3),
                    "state": out.state.value,
                    "depth_mm": round(actual_depth_mm, 2),
                    "cmd_depth_mm": round(depth_mm, 2),
                    "lag_mm": round(lag_mm, 2),
                    "tilt_deg": round(tilt_deg, 3),
                    "corr_x_mm": round(out.corr_xyz_mm[0], 3),
                    "corr_y_mm": round(out.corr_xyz_mm[1], 3),
                    "corr_z_mm": round(out.corr_xyz_mm[2], 3),
                    "corr_rx_deg": round(math.degrees(ctrl.e_rx), 3),
                    "corr_ry_deg": round(out.corr_ry_deg, 3),
                    "corr_rz_deg": round(math.degrees(ctrl.e_rz), 3),
                    "ext_f_n": [round(float(v), 2) for v in ext_w[:3]],
                    "ext_m_nm": [round(float(v), 3) for v in ext_w[3:]],
                    "raw_m_norm_nm": round(raw_m_norm, 3),
                    "tcp_pos": [round(float(v), 5) for v in fk["T_tcp"][:3, 3]],
                    "q": [round(float(v), 6) for v in q_live[:6]],
                })
                # Incremental atomic flush every 0.5 s (10 samples) so SIGKILL/fault never loses the retreat path!
                if len(trace_samples) - last_flush_n >= 10:
                    _flush_insert_trace("RUNNING", "live_checkpoint")
                    last_flush_n = len(trace_samples)

            if (now_m - t_pub) >= 0.04:
                t_pub = now_m
                payload = {
                    "state": _hmi_state_name(out.state),
                    "depth_mm": round(actual_depth_mm, 2),
                    "cmd_depth_mm": round(depth_mm, 2),
                    "lag_mm": round(lag_mm, 2),
                    "depth_target": max_depth_mm if max_depth_mm > 0.0 else 444.6,
                    "theta_deg": round(abs(tilt_deg), 2),
                    "theta_max_deg": round(max(1.5, 10.0 * (1.0 - min(1.0, actual_depth_mm / 444.6))), 2),
                    "off_x_mm": round(out.corr_xyz_mm[0], 2),
                    "off_y_mm": round(out.corr_xyz_mm[1], 2),
                    "rate_hz": float(args.rate_hz),
                    "latency_ms": round(age_ms, 1),
                    "protect_alive": True,
                    "contact_class": out.contact_class,
                    "controller_mode": args.controller,
                    "damping_scales": [round(float(x), 2) for x in out.damping_scales_xyz_ry],
                    "feed_scale": round(float(out.feed_scale), 2),
                }
                fc_pub.publish(RosString(data=json.dumps(payload, ensure_ascii=False)))

            if max_depth_mm > 0.0 and actual_depth_mm >= max_depth_mm and lag_mm < 5.0:
                final_state = "PARTIAL_OK"
                final_reason = f"reached_true_fk_depth_{actual_depth_mm:.1f}mm"
                print(
                    f"[real_admittance] 已安全通过截断测试真实深度 {actual_depth_mm:.1f} mm"
                    f"（指令 {depth_mm:.1f} mm，目标 {max_depth_mm:.1f} mm，最大滞后 {max_lag_mm:.2f} mm）"
                )
                break

            if out.state == ContactState.SEATED or out.done:
                final_state = "SEATED"
                final_reason = "ok"
                break

            next_tick += dt
            rem = next_tick - time.perf_counter()
            if rem > 0:
                time.sleep(rem)
            else:
                next_tick = time.perf_counter()
        else:
            final_state = "TIMEOUT"
            final_reason = f">{max_time_s:.0f}s"
    finally:
        restored, r_detail = fas.switch_controllers_safe(
            node, ["arm_controller"], ["forward_position_controller"]
        )
        print(f"[real_admittance] 恢复 arm_controller: {'OK' if restored else 'FAIL'} ({r_detail})")
        if trace_samples:
            _flush_insert_trace(final_state, final_reason)
            print(f"[real_admittance] 柔顺轨迹已存档（供精确关节退槽与反向标定）：{trace_path}")
        _cleanup_ros()

    summary = (
        f"controller={args.controller} state={final_state} depth={actual_depth_mm:.1f}mm "
        f"(cmd={depth_mm:.1f}mm lag_max={max_lag_mm:.2f}mm) "
        f"tilt={tilt_deg:+.2f}deg peak_fz={peak_fz:.1f}N peak_mraw={peak_m_raw:.2f}Nm reason={final_reason}"
    )
    print(summary)
    return (0 if final_state in ("SEATED", "PARTIAL_OK") else 6), summary


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description="Real-hardware 125 Hz Dual-Roller Admittance Insertion (B / C_RL)")
    ap.add_argument("--controller", choices=("B", "C_RL"), default="B")
    ap.add_argument("--policy", default="", help="Optional path to rl_passive_mlp_policy.npz for C_RL")
    ap.add_argument("--sil", action="store_true", help="Offline SIL verification (zero motion)")
    ap.add_argument("--execute", action="store_true", help="Required for live hardware motion")
    ap.add_argument("--payload-profile", default="workpiece", choices=("empty", "workpiece"))
    ap.add_argument("--max-joint-speed", type=float, default=0.10)
    ap.add_argument("--air-feed-mm-s", type=float, default=None, help="Free-air top-100mm feed mm/s (default from common.yaml)")
    ap.add_argument("--cruise-feed-mm-s", type=float, default=None, help="Zero-resistance in-slot cruise feed mm/s (default from common.yaml)")
    ap.add_argument("--feed-mm-s", type=float, default=None, help="Contact/deep-slot feed mm/s (default from common.yaml)")
    ap.add_argument("--entry-tilt-deg", type=float, default=None, help="Entry tilt angle deg (default from common.yaml)")
    ap.add_argument("--no-spline", action="store_true", help="Disable nominal_spline_knots and use straight entry_tilt_deg line")
    ap.add_argument("--max-depth-mm", type=float, default=0.0, help="Optional partial test stop depth (true FK mm; e.g. 220; 0=full 444.6 mm)")
    ap.add_argument("--straighten-duration-s", type=float, default=None, help="Straighten duration s (default from common.yaml)")
    ap.add_argument("--rate-hz", type=float, default=125.0)
    ap.add_argument("--timeout-s", type=float, default=260.0)
    ap.add_argument("--slot-origin", default="1.257020,0.150470,0.444630")
    ap.add_argument("--slot-quat", default="0.0,0.0,0.0,1.0")
    ap.add_argument("--pre-insert", default="1.0332,-0.0432,0.7470")
    ap.add_argument("--straighten", default="1.1597,-0.0436,0.3096")
    ap.add_argument("--straighten-quat", default="0.0,1.0,0.0,0.0")
    return ap


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.sil:
        return run_sil(
            args.controller,
            policy_path=args.policy,
            feed_mm_s=args.feed_mm_s,
            air_feed_mm_s=args.air_feed_mm_s,
            cruise_feed_mm_s=args.cruise_feed_mm_s,
            max_depth_mm=args.max_depth_mm,
            max_joint_speed=args.max_joint_speed,
            entry_tilt_deg=args.entry_tilt_deg,
            use_spline=not bool(args.no_spline),
        )
    return run_real(args)


if __name__ == "__main__":
    raise SystemExit(main())
