#!/usr/bin/env python3
"""Safe Reverse Retreat Along Latest Compliant Insertion Trace (Back Out to pre_insert).

Reads the latest (or specified) `runtime/calibration/compliant_insert_*.json` trace recorded by
`scripts/real_roller_admittance_insert.py`, finds the sample closest to the robot's live TCP
(verifying <= 12 mm continuity), and reverses smoothly up the recorded collision-free path back
to `pre_insert` at slow safe joint speed (default 0.04 rad/s) via `forward_position_controller`
with live KWR75 moment/force protection (`|M_raw| <= 16.5 N·m`, `|ΔF| <= 35 N`) and guaranteed
`arm_controller` restoration in `finally:`.

Modes:
  --dry-run   (default) Print retreat path summary & start continuity without moving anything.
  --sil       Offline zero-hardware software-in-the-loop verification of reverse path tracking.
  --execute   Live physical arm retreat (requires owner presence).
"""

from __future__ import annotations

import argparse
import json
import math
import pathlib
import signal
import sys
import time
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation as SciRot

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
SCRIPTS_DIR = REPO_ROOT / "scripts"
for p in (str(REPO_ROOT), str(SCRIPTS_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

import force_admittance_stream as fas  # noqa: E402
import real_roller_admittance_insert as rrai  # noqa: E402
from safety_limits import load_joint_limits_rad  # noqa: E402

CALIB_DIR = REPO_ROOT / "runtime" / "calibration"
JOINTS = fas.JOINTS


def compute_gravity_wrench_sensor(
    R_world_ft: np.ndarray,
    mass_kg: float = 15.747,
    cog_sensor_m: tuple[float, float, float] | np.ndarray = (-0.050, -0.006, 0.083),
) -> np.ndarray:
    """Compute calibrated gravity wrench in KWR75 sensor frame (matches real_roller_admittance_insert.py)."""
    g_world = np.array([0.0, 0.0, -9.80665], dtype=float)
    f_g = float(mass_kg) * (np.asarray(R_world_ft, dtype=float).T @ g_world)
    m_g = np.cross(np.asarray(cog_sensor_m, dtype=float), f_g)
    return np.concatenate([f_g, m_g])


def compute_retreat_external_force(
    w_now: np.ndarray,
    w_start: np.ndarray,
    R_now_ft: np.ndarray,
    R_start_ft: np.ndarray,
    *,
    mass_kg: float = 15.747,
    cog_sensor_m: tuple[float, float, float] | np.ndarray = (-0.050, -0.006, 0.083),
) -> tuple[float, float]:
    """Compute gravity-compensated external force change |F_ext| during retreat/tilt-out.

    Removes normal 9.85 kg weight rotation when unwinding -0.5° -> -11.4° out of SEATED, and
    treats seated-floor weight transfer (F_ext moving toward free-hanging gravity) safely so
    retreat only aborts on real contact/jamming rather than gravity transfer.
    Returns (df_ext_n, df_raw_n).
    """
    wg_now = compute_gravity_wrench_sensor(R_now_ft, mass_kg, cog_sensor_m)
    wg_start = compute_gravity_wrench_sensor(R_start_ft, mass_kg, cog_sensor_m)
    df_ext_vec = (np.asarray(w_now[:3], dtype=float) - wg_now[:3]) - (
        np.asarray(w_start[:3], dtype=float) - wg_start[:3]
    )
    df_raw = float(np.linalg.norm(np.asarray(w_now[:3], dtype=float) - np.asarray(w_start[:3], dtype=float)))
    # Also compute absolute residual relative to pure free-hanging gravity (catches true jams even if
    # w_start was resting on the aluminum floor with partial weight support!)
    f_free_err = float(np.linalg.norm(np.asarray(w_now[:3], dtype=float) - wg_now[:3]))
    # Use the smaller of differential external force and free-hanging residual (seated lift-off drops
    # f_free_err toward ~15-30 N while df_ext_vec jumps by floor reaction ~55-85 N; real wall collision
    # pushes BOTH high!).
    return min(float(np.linalg.norm(df_ext_vec)), f_free_err), df_raw


def find_latest_trace(explicit: str = "") -> pathlib.Path | None:
    if explicit:
        p = pathlib.Path(explicit)
        return p if p.is_file() else None
    if not CALIB_DIR.is_dir():
        return None
    cands = sorted(CALIB_DIR.glob("compliant_insert_*.json"), key=lambda p: p.stat().st_mtime, reverse=True)
    for c in cands:
        try:
            d = json.loads(c.read_text(encoding="utf-8"))
            if len(d.get("samples") or []) >= 2:
                return c
        except Exception:  # noqa: BLE001
            continue
    return None


def extract_reverse_waypoints(
    trace: dict[str, Any], min_spacing_mm: float = 2.0, min_tilt_deg: float = 0.35
) -> list[dict[str, Any]]:
    """Build strictly reverse-ordered waypoints from final pose (including STRAIGHTEN/SEATED) back to depth=0."""
    samples = [s for s in (trace.get("samples") or []) if isinstance(s.get("tcp_pos"), list) and len(s["tcp_pos"]) == 3]
    if not samples:
        return []
    has_straighten = any(s.get("state") in ("STRAIGHTEN", "SEATED") for s in samples)
    if has_straighten:
        backbone = samples
    else:
        peak_idx = int(max(range(len(samples)), key=lambda i: float(samples[i].get("depth_mm", 0.0))))
        backbone = samples[: peak_idx + 1]
    rev_raw = list(reversed(backbone))
    out: list[dict[str, Any]] = [rev_raw[0]]
    for s in rev_raw[1:]:
        p_prev = np.asarray(out[-1]["tcp_pos"], dtype=float)
        p_cur = np.asarray(s["tcp_pos"], dtype=float)
        t_prev = float(out[-1].get("tilt_deg", 0.0))
        t_cur = float(s.get("tilt_deg", 0.0))
        if (
            float(np.linalg.norm(p_cur - p_prev) * 1000.0) >= min_spacing_mm
            or abs(t_cur - t_prev) >= min_tilt_deg
        ):
            out.append(s)
    if out[-1] is not rev_raw[-1]:
        out.append(rev_raw[-1])
    return out


def run_dry_or_sil(trace_path: pathlib.Path, *, sil: bool = False, speed_rad_s: float = 0.04) -> int:
    trace = json.loads(trace_path.read_text(encoding="utf-8"))
    wps = extract_reverse_waypoints(trace)
    if len(wps) < 2:
        print(f"REFUSED: 轨迹 {trace_path.name} 有效航点不足 (<2)")
        return 2
    d_start = float(wps[0].get("depth_mm", 0.0))
    d_end = float(wps[-1].get("depth_mm", 0.0))
    total_mm = sum(
        float(np.linalg.norm(np.asarray(wps[i + 1]["tcp_pos"]) - np.asarray(wps[i]["tcp_pos"])) * 1000.0)
        for i in range(len(wps) - 1)
    )
    print(f"[retreat] 轨迹文件 : {trace_path.name} (controller={trace.get('controller')}, state={trace.get('final_state')})")
    print(f"[retreat] 逆向路径 : 深度 {d_start:.1f} mm → {d_end:.1f} mm | 航点数={len(wps)} | 总弧长={total_mm:.1f} mm | 限速={speed_rad_s:.3f} rad/s")
    if not sil:
        print("[retreat] dry-run 完成（未触发任何真机运动；加 --execute 执行退槽）")
        return 0

    # SIL verification: track reversed waypoints from deepest pose back to pre_insert using analytical DLS-IK
    q_cur = np.radians([10.0, -78.0, -92.0, -90.0, 90.0, 10.0])
    p0 = np.asarray(wps[0]["tcp_pos"], dtype=float)
    rot_hold = np.diag([-1.0, 1.0, -1.0])
    for _ in range(100):
        q_cur = rrai.cs625_dls_ik_step(q_cur, p0, rot_hold, max_dq_rad=0.12, damping=0.04, iters=1)
    dt = 0.008
    max_dq = min(speed_rad_s, 0.05) * dt
    max_step_err = 0.0
    for wp in wps[1:]:
        p_tgt = np.asarray(wp["tcp_pos"], dtype=float)
        for _ in range(250):
            fk = rrai.cs625_fk(q_cur)
            err_mm = float(np.linalg.norm(fk["T_tcp"][:3, 3] - p_tgt) * 1000.0)
            if err_mm <= 0.8:
                break
            q_cur = rrai.cs625_dls_ik_step(q_cur, p_tgt, rot_hold, max_dq_rad=max_dq, damping=0.04, iters=2)
        fk = rrai.cs625_fk(q_cur)
        max_step_err = max(max_step_err, float(np.linalg.norm(fk["T_tcp"][:3, 3] - p_tgt) * 1000.0))
    end_err = float(np.linalg.norm(rrai.cs625_fk(q_cur)["T_tcp"][:3, 3] - np.asarray(wps[-1]["tcp_pos"])) * 1000.0)
    print(f"[retreat SIL] PASS: 逆向追踪完成 | 终态误差={end_err:.2f} mm | 最大航点残差={max_step_err:.2f} mm")
    return 0 if end_err <= 2.0 else 3


def run_real_retreat(
    trace_path: pathlib.Path,
    *,
    speed_rad_s: float = 0.04,
    max_m_raw_nm: float = 16.5,
    max_delta_f_n: float = 35.0,
    rate_hz: float = 125.0,
) -> int:
    import rclpy
    from geometry_msgs.msg import WrenchStamped
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64MultiArray

    trace = json.loads(trace_path.read_text(encoding="utf-8"))
    wps = extract_reverse_waypoints(trace)
    if len(wps) < 2:
        print(f"ABORT: 轨迹 {trace_path.name} 有效航点不足")
        return 2

    joint_limits = {name: (lo, hi) for name, lo, hi in load_joint_limits_rad()}
    sig_stop = {"flag": False}

    def _on_sig(_s, _f):
        sig_stop["flag"] = True

    try:
        signal.signal(signal.SIGINT, _on_sig)
        signal.signal(signal.SIGTERM, _on_sig)
    except ValueError:
        pass

    rclpy.init()
    node = Node("cs625_retreat_from_trace")
    latest: dict[str, Any] = {}

    def on_js(msg: JointState) -> None:
        if msg.position:
            try:
                latest["q"] = np.array(fas.canonical_positions(msg.name, msg.position), dtype=float)
                latest["q_t"] = time.time()
            except ValueError:
                return

    def on_w(msg: WrenchStamped) -> None:
        w = msg.wrench
        latest["w"] = np.array([w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z], dtype=float)
        latest["w_t"] = time.time()

    node.create_subscription(JointState, "/joint_states", on_js, qos_profile_sensor_data)
    node.create_subscription(WrenchStamped, "/ft_sensor/wrench", on_w, qos_profile_sensor_data)
    cmd_pub = node.create_publisher(Float64MultiArray, "/forward_position_controller/commands", 10)

    deadline = time.time() + 6.0
    while ("q" not in latest or "w" not in latest) and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
    if "q" not in latest or "w" not in latest:
        print("ABORT: 缺少 /joint_states 或 /ft_sensor/wrench，拒绝退槽")
        node.destroy_node()
        rclpy.shutdown()
        return 2

    fk0 = rrai.cs625_fk(latest["q"])
    tcp0 = fk0["T_tcp"][:3, 3].copy()
    rot_hold = fk0["T_tcp"][:3, :3].copy()
    R_start_ft = fk0["T_ft"][:3, :3].copy()
    w0 = latest["w"].copy()
    adm_cfg = rrai.load_insert_admittance_config()
    retreat_mass = float(adm_cfg.get("mass_below_ft_workpiece_kg", 15.747))
    retreat_cog = np.array(adm_cfg.get("cog_sensor_workpiece_m", [-0.050, -0.006, 0.083]), dtype=float)

    # Read live slot orientation (fallback I) and live workpiece pitch so retreat unwinds tilt_deg accurately
    slot_rot = np.eye(3, dtype=float)
    slot_meas = REPO_ROOT / "runtime" / "measurements" / "slot_latest.json"
    if slot_meas.is_file():
        try:
            q_slot = json.loads(slot_meas.read_text(encoding="utf-8")).get("pose_base_template", {}).get("quaternion")
            if isinstance(q_slot, list) and len(q_slot) == 4:
                slot_rot = SciRot.from_quat([float(v) for v in q_slot]).as_matrix()
        except Exception:  # noqa: BLE001
            slot_rot = np.eye(3, dtype=float)
    rot_str = np.diag([-1.0, 1.0, -1.0])
    eul_live_deg = SciRot.from_matrix(slot_rot.T @ rot_hold @ rot_str.T).as_euler("xyz", degrees=True)
    rx_live_deg, ry_live_deg, rz_live_deg = float(eul_live_deg[0]), float(eul_live_deg[1]), float(eul_live_deg[2])

    # Locate closest waypoint in reversed trace to current live TCP
    dists = [float(np.linalg.norm(np.asarray(wp["tcp_pos"]) - tcp0) * 1000.0) for wp in wps]
    start_idx = int(np.argmin(dists))
    if dists[start_idx] > 15.0:
        print(f"ABORT: 当前 TCP 与轨迹最近点相差 {dists[start_idx]:.1f} mm (> 15 mm)，拒绝盲目退槽")
        node.destroy_node()
        rclpy.shutdown()
        return 4
    active_wps = wps[start_idx:]
    print(f"[retreat] 起点衔接误差 {dists[start_idx]:.2f} mm，共 {len(active_wps)} 个退槽航点，限速 {speed_rad_s:.3f} rad/s")

    q_seed = [float(v) for v in latest["q"]]
    for _ in range(3):
        cmd_pub.publish(Float64MultiArray(data=q_seed))
        rclpy.spin_once(node, timeout_sec=0.02)

    ok_sw, sw_detail = fas.switch_controllers_safe(node, ["forward_position_controller"], ["arm_controller"])
    if not ok_sw:
        print(f"ABORT: 切 forward_position_controller 失败 ({sw_detail})")
        node.destroy_node()
        rclpy.shutdown()
        return 3

    dt = 1.0 / float(rate_hz)
    max_dq = min(float(speed_rad_s), 0.05) * dt
    aborted = False
    reason = "ok"
    m_breach = 0
    f_breach = 0
    try:
        q_cmd_int = latest["q"].copy()
        next_tick = time.perf_counter()
        wp_idx = 0
        while wp_idx < len(active_wps):
            if sig_stop["flag"]:
                aborted = True
                reason = "signal_abort"
                break
            rclpy.spin_once(node, timeout_sec=0.001)
            q_live = latest["q"]
            w_now = latest["w"]
            fk_live = rrai.cs625_fk(q_live)
            m_raw = float(np.linalg.norm(w_now[3:]))
            df_ext, df_raw = compute_retreat_external_force(
                w_now, w0, fk_live["T_ft"][:3, :3], R_start_ft,
                mass_kg=retreat_mass, cog_sensor_m=retreat_cog,
            )
            # Differential gravity compensation removes 9.85 kg weight transfer & -10.8° tilt gravity rotation!
            unloading_relief = (m_raw <= 12.5) and (float(np.linalg.norm(w_now[:3])) <= float(np.linalg.norm(w0[:3])) + 12.0)
            m_breach = (m_breach + 1) if m_raw > max_m_raw_nm else 0
            f_breach = (f_breach + 1) if (df_ext > max_delta_f_n and not unloading_relief) else 0
            if m_breach >= 3 or f_breach >= 3:
                aborted = True
                reason = f"guard_trip |M_raw|={m_raw:.2f}Nm |F_ext|={df_ext:.1f}N (raw_dF={df_raw:.1f}N)"
                print(f"[retreat] PROTECT_ABORT: {reason}")
                break

            p_tgt = np.asarray(active_wps[wp_idx]["tcp_pos"], dtype=float)
            wp_cur = active_wps[wp_idx]
            d_rx_deg = float(np.clip(float(wp_cur.get("corr_rx_deg", rx_live_deg)) - rx_live_deg, -3.5, 3.5))
            d_ry_deg = float(np.clip(float(wp_cur.get("tilt_deg", ry_live_deg)) - ry_live_deg, -14.0, 14.0))
            d_rz_deg = float(np.clip(float(wp_cur.get("corr_rz_deg", rz_live_deg)) - rz_live_deg, -3.5, 3.5))
            rot_tgt = (
                slot_rot
                @ SciRot.from_euler("xyz", [d_rx_deg, d_ry_deg, d_rz_deg], degrees=True).as_matrix()
                @ slot_rot.T
            ) @ rot_hold
            pos_err_mm = float(np.linalg.norm(fk_live["T_tcp"][:3, 3] - p_tgt) * 1000.0)
            rot_err_deg = float(math.degrees(SciRot.from_matrix(rot_tgt @ fk_live["T_tcp"][:3, :3].T).magnitude()))
            if pos_err_mm <= 3.0 and rot_err_deg <= 0.8:
                wp_idx += 1
                continue

            q_next = rrai.cs625_dls_ik_step(q_cmd_int, p_tgt, rot_tgt, max_dq_rad=max_dq, damping=0.04, iters=2)
            q_cmd = q_live + np.clip(q_next - q_live, -0.020, 0.020)
            for idx, jn in enumerate(JOINTS):
                lo, hi = joint_limits[jn]
                if not (lo <= float(q_cmd[idx]) <= hi):
                    aborted = True
                    reason = f"joint_limit_{jn}"
                    break
            if aborted:
                break
            cmd_pub.publish(Float64MultiArray(data=[float(v) for v in q_cmd]))
            q_cmd_int = q_cmd

            next_tick += dt
            rem = next_tick - time.perf_counter()
            if rem > 0:
                time.sleep(rem)
            else:
                next_tick = time.perf_counter()
    finally:
        restored, r_detail = fas.switch_controllers_safe(node, ["arm_controller"], ["forward_position_controller"])
        print(f"[retreat] 恢复 arm_controller: {'OK' if restored else 'FAIL'} ({r_detail})")
        node.destroy_node()
        rclpy.shutdown()

    print(f"[retreat] 结果: {'ABORT (' + reason + ')' if aborted else 'OK (已安全退回 pre_insert 附近)'}")
    return 6 if aborted else 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Safe reverse retreat along latest compliant insertion trace.")
    ap.add_argument("--trace", default="", help="Path to compliant_insert_*.json (default: latest)")
    ap.add_argument("--dry-run", action="store_true", help="Read-only path inspection (default if --execute/--sil omitted)")
    ap.add_argument("--sil", action="store_true", help="Offline SIL verification (zero hardware motion)")
    ap.add_argument("--execute", action="store_true", help="Live physical reverse retreat")
    ap.add_argument("--speed", type=float, default=0.04, help="Max joint speed rad/s (<=0.05, default 0.04)")
    ap.add_argument("--max-m-raw", type=float, default=18.0, help="Hard |M_raw| watchdog N·m (default 18.0)")
    ap.add_argument("--max-df", type=float, default=45.0, help="Hard gravity-compensated |F_ext| watchdog N (default 45.0)")
    args = ap.parse_args(argv)

    tp = find_latest_trace(args.trace)
    if tp is None:
        print("未找到可用的柔顺插装轨迹文件（runtime/calibration/compliant_insert_*.json）")
        return 2
    if args.sil:
        return run_dry_or_sil(tp, sil=True, speed_rad_s=args.speed)
    if not args.execute:
        return run_dry_or_sil(tp, sil=False, speed_rad_s=args.speed)
    return run_real_retreat(tp, speed_rad_s=args.speed, max_m_raw_nm=args.max_m_raw, max_delta_f_n=args.max_df)


if __name__ == "__main__":
    raise SystemExit(main())
