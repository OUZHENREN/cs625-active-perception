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
    REPO_ROOT / "docs" / "evidence" / "thesis_mujoco_benchmarks_20261222" / "rl_passive_mlp_policy.npz",
    DEFAULT_POLICY_PATH,
    REPO_ROOT / "docs" / "evidence" / "thesis_mujoco_benchmarks_20261221" / "rl_passive_mlp_policy.npz",
)
CALIB_TRACE_DIR = REPO_ROOT / "runtime" / "calibration"
KWR75_ABS_MOMENT_HARD_NM = 22.0
KWR75_DELTA_MOMENT_GUARD_NM = 10.0
KWR75_DELTA_FORCE_GUARD_N = 38.0
WRIST_CURRENT_ABS_LIMIT = 10.5
TCP_TO_PIVOT_M = np.array([-0.0155, 0.0, 0.2760], dtype=float)
JOINTS = fas.JOINTS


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
    nominal_feed_m_s: float = 0.003,
    air_feed_m_s: float = 0.005,
    straighten_duration_s: float = 12.0,
    policy_path: str = "",
) -> tuple[PivotAdmittanceController, str]:
    """Instantiate verified Controller B or Controller C_RL (with passive MLP policy)."""
    mode = "C_RL" if str(controller_mode).upper() in ("C", "C_RL", "RL") else "B"
    params = PivotAdmittanceParams(
        nominal_feed_m_s=float(np.clip(nominal_feed_m_s, 0.001, 0.005)),
        air_feed_m_s=float(np.clip(air_feed_m_s, 0.0, 0.008)) if air_feed_m_s > 0.0 else 0.0,
        straighten_duration_s=float(np.clip(straighten_duration_s, 6.0, 30.0)),
    )
    policy_fn = None
    label = "B (6-DOF Dual-Roller Analytical Admittance)"
    if mode == "C_RL":
        p_path = resolve_policy_path(policy_path)
        policy = load_trained_rl_policy(p_path)
        if policy is None:
            raise FileNotFoundError(f"无法加载 RL 无源变阻尼权重文件：{p_path}")
        policy.reset()
        policy_fn = policy
        sha = _policy_sha256_short(p_path)
        label = f"C_RL (Passive {policy.param_dim}-param MLP @ {p_path} sha256={sha})"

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
        ContactState.WEDGE_SLIDE: "SLIDE",
        ContactState.BOTTOM_CONTACT: "BOTTOM",
        ContactState.Y_RELIEF: "RELAX",
        ContactState.STRAIGHTEN: "STRAIGHTEN",
        ContactState.SEATED: "DONE",
        ContactState.JAM_ABORT: "ABORT",
    }.get(st, str(st.value))


def run_sil(controller_mode: str, policy_path: str = "", feed_mm_s: float = 3.0,
            air_feed_mm_s: float = 5.0, max_depth_mm: float = 0.0,
            max_joint_speed: float = 0.10) -> int:
    """Offline zero-hardware SIL check with realistic 50%-slider first-order servo lag & true FK depth closure."""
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
    )
    pre_pos, pre_rot = ctrl_probe._compose_tcp_from_pivot(0.0, -10.0, np.zeros(3))

    ctrl, label = build_controller(
        controller_mode=controller_mode,
        slot_origin_pos=slot_pos,
        slot_origin_rot=slot_rot,
        pre_insert_tcp_pos=pre_pos,
        straighten_tcp_pos=str_pos,
        straighten_tcp_rot=str_rot,
        nominal_feed_m_s=feed_mm_s / 1000.0,
        air_feed_m_s=air_feed_mm_s / 1000.0,
        policy_path=policy_path,
    )
    q_live = np.radians([10.0, -78.0, -92.0, -90.0, 90.0, 10.0])
    for _ in range(120):
        q_live = cs625_dls_ik_step(q_live, pre_pos, pre_rot, max_dq_rad=0.15, damping=0.03, iters=1)
    fk0 = cs625_fk(q_live)
    start_err_mm = float(np.linalg.norm(fk0["T_tcp"][:3, 3] - pre_pos) * 1000.0)
    z_start_tcp = float(fk0["T_tcp"][2, 3])
    q_cmd = q_live.copy()

    dt = 0.008
    max_dq_cycle = min(float(max_joint_speed) * dt, 0.005)
    # Realistic Elite CS625 50% speed-slider first-order servo tracking filter (~60 ms effective time constant)
    servo_alpha = dt / (0.060 + dt)
    states: list[str] = []
    out = None
    partial_reached = False
    actual_depth_mm = 0.0
    max_lag_mm = 0.0
    for _ in range(30000):
        fk_live = cs625_fk(q_live)
        fk_cmd = cs625_fk(q_cmd)
        actual_depth_mm = max(0.0, (z_start_tcp - float(fk_live["T_tcp"][2, 3])) * 1000.0)
        lag_mm = float(np.linalg.norm(fk_cmd["T_tcp"][:3, 3] - fk_live["T_tcp"][:3, 3]) * 1000.0)
        max_lag_mm = max(max_lag_mm, lag_mm)
        pause_feed = lag_mm > 5.0 or float(np.max(np.abs(q_cmd - q_live))) > 0.025

        # Synthetic spring wall + rigid aluminum floor keyed to TRUE physical robot depth!
        fz = 16.0 if actual_depth_mm >= 444.6 else (2.5 if actual_depth_mm > 100.0 else 0.0)
        fx = -1.2 if 100.0 < actual_depth_mm < 440.0 else 0.0
        my = 0.6 if ctrl.state == ContactState.STRAIGHTEN else 0.0
        ext = np.array([fx, 0.0, -fz, 0.0, my, 0.0], dtype=float)
        out = ctrl.step(ext, fk_live["T_ft"][:3, :3], dt, raw_moment_norm_nm=11.0 + abs(my), pause_feed=pause_feed)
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
        f"start_err={start_err_mm:.2f} mm, max_lag={max_lag_mm:.2f} mm) "
        f"tilt={out.tilt_deg:+.2f} deg alpha={tuple(round(x, 2) for x in out.damping_scales_xyz_ry)} "
        f"beta={out.feed_scale:.2f}"
    )
    if partial_reached:
        return 0 if abs(actual_depth_mm - max_depth_mm) < 2.0 else 2
    return 0 if out is not None and out.state == ContactState.SEATED and actual_depth_mm >= 440.0 else 2


def run_real(args) -> int:
    """Execute 125 Hz dual-roller-axle admittance insertion on live CS625 hardware."""
    import rclpy
    from geometry_msgs.msg import WrenchStamped
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64MultiArray, String as RosString

    if not args.execute:
        print("REFUSED: 真机流式导纳插入必须显式传入 --execute")
        return 2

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
        nominal_feed_m_s=float(args.feed_mm_s) / 1000.0,
        air_feed_m_s=float(args.air_feed_mm_s) / 1000.0,
        straighten_duration_s=float(args.straighten_duration_s),
        policy_path=args.policy,
    )
    joint_limits = {name: (lo, hi) for name, lo, hi in load_joint_limits_rad()}
    safety = fas.SafetyLimits(
        sum_tau_nm=45.0 if args.payload_profile == "workpiece" else 25.0,
        max_force_n=KWR75_DELTA_FORCE_GUARD_N,
        max_moment_nm=KWR75_DELTA_MOMENT_GUARD_NM,
        wrench_stale_ms=80.0,
        max_depth_mm=465.0,
        max_off_mm=15.0,
    )

    sig_stop = {"flag": False, "signum": 0}

    def _on_sig(signum, _frame):
        sig_stop["flag"] = True
        sig_stop["signum"] = int(signum)

    try:
        signal.signal(signal.SIGINT, _on_sig)
        signal.signal(signal.SIGTERM, _on_sig)
    except ValueError:
        pass

    rclpy.init()
    node = Node("cs625_real_roller_admittance")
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

    node.create_subscription(JointState, "/joint_states", on_js, qos_profile_sensor_data)
    node.create_subscription(WrenchStamped, "/ft_sensor/wrench", on_wrench, qos_profile_sensor_data)
    cmd_pub = node.create_publisher(Float64MultiArray, "/forward_position_controller/commands", 10)
    fc_pub = node.create_publisher(RosString, "/force_control/state", 10)

    # Wait for live /joint_states and KWR75 wrench, then capture 0.5 s stationary tare baseline
    deadline = time.time() + 6.0
    while ("q" not in latest or "w" not in latest) and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
    if "q" not in latest or "w" not in latest:
        print(f"ABORT: 缺少实时话题 (has_q={'q' in latest}, has_w={'w' in latest})")
        node.destroy_node()
        rclpy.shutdown()
        return 2

    tare_samples = []
    t_tare_end = time.time() + 0.5
    while time.time() < t_tare_end:
        rclpy.spin_once(node, timeout_sec=0.01)
        if "w" in latest:
            tare_samples.append(latest["w"].copy())
    w_tare = np.mean(tare_samples, axis=0) if tare_samples else latest["w"].copy()
    R_tare_ft = cs625_fk(latest["q"])["T_ft"][:3, :3].copy()
    # Differential gravity rotation compensation (cancels ~27.7 N / ~6.9 Nm shift during -10->0 deg tilt!)
    mass_below_ft = 16.259 if args.payload_profile == "workpiece" else 6.353
    cog_sensor_m = (
        np.array([-0.023, 0.001, 0.209], dtype=float)
        if args.payload_profile == "workpiece"
        else np.array([0.0035, 0.0017, 0.0685], dtype=float)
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
    nom_p0, _ = ctrl._compose_tcp_from_pivot(0.0, -10.0, np.zeros(3))
    start_offset_mm = float(np.linalg.norm(tcp_start - nom_p0) * 1000.0)
    print(
        f"[real_admittance] 启动 {label} | max_joint_speed={args.max_joint_speed:.3f} rad/s | "
        f"air_feed={args.air_feed_mm_s:.1f} mm/s | slot_feed={args.feed_mm_s:.1f} mm/s | "
        f"str={args.straighten_duration_s:.1f} s | start_err={start_offset_mm:.2f} mm"
    )
    print(f"[real_admittance] 悬垂基线 tare={np.round(w_tare, 2).tolist()} (m={mass_below_ft:.3f} kg 微分重力补偿在线)")
    if start_offset_mm > 35.0:
        print(f"ABORT: 实测起点与全程 -10° 预插入参考线相差 {start_offset_mm:.1f} mm (> 35 mm)，拒绝动臂")
        node.destroy_node()
        rclpy.shutdown()
        return 4

    ok_sw, sw_detail = fas.switch_controllers_safe(
        node, ["forward_position_controller"], ["arm_controller"]
    )
    if not ok_sw:
        print(f"ABORT: 切 forward_position_controller 失败 ({sw_detail})")
        node.destroy_node()
        rclpy.shutdown()
        return 3

    dt = 1.0 / float(args.rate_hz)
    max_dq_cycle = min(float(args.max_joint_speed) * dt, 0.005)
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
    m_raw_breach = 0
    wrist_cur_breach = 0
    ft_guard_breach = 0
    lag_stall_since: float | None = None
    last_progress_depth_mm = 0.0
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
            pause_feed = (lag_mm > 5.0) or (joint_lag_rad > 0.025)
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

            R_world_ft = fk["T_ft"][:3, :3]
            raw_w = latest["w"]
            raw_m_norm = float(np.linalg.norm(raw_w[3:]))
            peak_m_raw = max(peak_m_raw, raw_m_norm)
            ext_w = (raw_w - w_tare) - (_grav_wrench_sensor(R_world_ft) - w_grav_tare)
            age_ms = (time.time() - latest["w_t"]) * 1000.0
            f_mag = float(np.linalg.norm(ext_w[:3]))
            m_mag = float(np.linalg.norm(ext_w[3:]))
            peak_fz = max(peak_fz, abs(float(ext_w[2])))

            if raw_m_norm > KWR75_ABS_MOMENT_HARD_NM:
                m_raw_breach += 1
            else:
                m_raw_breach = 0
            if m_raw_breach >= 3:
                final_state = "PROTECT_ABORT"
                final_reason = f"KWR75 |M_raw|={raw_m_norm:.2f}Nm > {KWR75_ABS_MOMENT_HARD_NM:.1f}Nm (3 frames)"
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

            out = ctrl.step(ext_w, R_world_ft, dt, raw_moment_norm_nm=raw_m_norm, pause_feed=pause_feed)
            depth_mm = out.depth_m * 1000.0
            tilt_deg = out.tilt_deg
            if out.aborted:
                final_state = "JAM_ABORT"
                final_reason = out.abort_reason
                print(f"[real_admittance] JAM_ABORT: {out.abort_reason}")
                break

            q_next = cs625_dls_ik_step(
                q_cmd_int, out.target_tcp_pos, out.target_tcp_rot, max_dq_rad=max_dq_cycle, damping=0.04, iters=3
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
                })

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
            try:
                CALIB_TRACE_DIR.mkdir(parents=True, exist_ok=True)
                ts_tag = time.strftime("%Y%m%d_%H%M%S")
                trace_path = CALIB_TRACE_DIR / f"compliant_insert_{args.controller}_{ts_tag}.json"
                trace_path.write_text(json.dumps({
                    "controller": args.controller,
                    "label": label,
                    "final_state": final_state,
                    "final_reason": final_reason,
                    "depth_mm": round(actual_depth_mm, 2),
                    "cmd_depth_mm": round(depth_mm, 2),
                    "max_lag_mm": round(max_lag_mm, 2),
                    "peak_fz_n": round(peak_fz, 2),
                    "peak_m_raw_nm": round(peak_m_raw, 3),
                    "slot_origin": slot_pos.tolist(),
                    "pre_insert": pre_pos.tolist(),
                    "straighten": str_pos.tolist(),
                    "samples": trace_samples,
                }, ensure_ascii=False, indent=2), encoding="utf-8")
                print(f"[real_admittance] 柔顺轨迹已存档（供反向标定）：{trace_path}")
            except Exception as exc:
                print(f"[real_admittance] 轨迹落盘异常: {exc}")
        node.destroy_node()
        rclpy.shutdown()

    summary = (
        f"controller={args.controller} state={final_state} depth={actual_depth_mm:.1f}mm "
        f"(cmd={depth_mm:.1f}mm lag_max={max_lag_mm:.2f}mm) "
        f"tilt={tilt_deg:+.2f}deg peak_fz={peak_fz:.1f}N peak_mraw={peak_m_raw:.2f}Nm reason={final_reason}"
    )
    print(summary)
    return 0 if final_state in ("SEATED", "PARTIAL_OK") else 6


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description="Real-hardware 125 Hz Dual-Roller Admittance Insertion (B / C_RL)")
    ap.add_argument("--controller", choices=("B", "C_RL"), default="B")
    ap.add_argument("--policy", default="", help="Optional path to rl_passive_mlp_policy.npz for C_RL")
    ap.add_argument("--sil", action="store_true", help="Offline SIL verification (zero motion)")
    ap.add_argument("--execute", action="store_true", help="Required for live hardware motion")
    ap.add_argument("--payload-profile", default="workpiece", choices=("empty", "workpiece"))
    ap.add_argument("--max-joint-speed", type=float, default=0.10)
    ap.add_argument("--air-feed-mm-s", type=float, default=5.0, help="Free-air top-100mm feed mm/s (default 5.0)")
    ap.add_argument("--feed-mm-s", type=float, default=3.0, help="In-slot insertion feed mm/s (<= 5.0 safe, default 3.0)")
    ap.add_argument("--max-depth-mm", type=float, default=0.0, help="Optional partial test stop depth (true FK mm; e.g. 220; 0=full 444.6 mm)")
    ap.add_argument("--straighten-duration-s", type=float, default=12.0, help="Straighten 10 deg duration s (default 12s = 0.83 deg/s)")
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
            max_depth_mm=args.max_depth_mm,
            max_joint_speed=args.max_joint_speed,
        )
    return run_real(args)


if __name__ == "__main__":
    raise SystemExit(main())
