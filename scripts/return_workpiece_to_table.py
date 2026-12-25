#!/usr/bin/env python3
"""Safe Reverse Return-to-Table Recovery for Interrupted 9.85 kg Carrying Runs.

Handles BOTH carrying interruption zones on the physical CS625 cell:
  1. Inside slot (`insert` / `straighten`, depth > 5 mm):
     First detects proximity (<= 15 mm) to the latest `runtime/calibration/compliant_insert_*.json`
     trace and executes `retreat_from_insert_trace.run_real_retreat()` at slow 0.04 rad/s with
     125 Hz gravity-compensated KWR75 protection (`|M_raw| <= 16.5 N·m`, `|ΔF_ext| <= 35 N`)
     back to `pre_insert` (depth = 0 mm).
  2. Outside slot (`lift` / `transit` / `staging` / `pre_insert`):
     Matches live `/joint_states` against the exact carried joint path in
     `runtime/last_carry_trace.json` (continuity gate <= 0.12 rad / <= 25 mm + loaded joint limits),
     and replays the reversed collision-free path back to the workpiece table in two speed-graded
     chunks via `execute_assembly_chunks.py` (`/check_state_validity` + 125 Hz effort/FT watchdogs):
       - Segment 1 (reverse transit to ~150 mm above table): <= 0.05 rad/s (loaded 45 N·m guard)
       - Segment 2 (final vertical touchdown to `grasp`):    <= 0.025 rad/s + KWR75 contact guard

Safety contract (AGENTS.md Section 1):
  - Default mode is `--dry-run` (zero motion).
  - Default `--execute` sets the 9.85 kg workpiece smoothly onto the wooden table and HOLDS the
    outward grip (NO silent release!).
  - Releasing on the table requires explicit `--allow-release` AND verifies live TCP is within
    <= 5.0 mm of tabletop `grasp` before touching the HITBOT gripper.
"""

from __future__ import annotations

import argparse
import json
import math
import pathlib
import subprocess
import sys
import tempfile
import time
from typing import Any

import numpy as np

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
SCRIPTS_DIR = REPO_ROOT / "scripts"
for _p in (str(REPO_ROOT), str(SCRIPTS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import force_admittance_stream as fas  # noqa: E402
import real_roller_admittance_insert as rrai  # noqa: E402
import retreat_from_insert_trace as rfit  # noqa: E402
from pipeline.carry_trace import (  # noqa: E402
    CARRY_TRACE_PATH,
    build_reverse_table_plan,
    load_carry_trace,
    mark_carry_trace_released,
    write_executor_chunk_json,
)
from pipeline.safety_guards import check_estop_cooldown, check_gripper_action_safe  # noqa: E402


def inspect_slot_retreat_needed(
    tcp_now: np.ndarray,
    insert_trace_path: pathlib.Path | None,
    *,
    carry_started_ts: float = 0.0,
    max_dist_mm: float = 15.0,
    min_depth_mm: float = 5.0,
) -> tuple[bool, float, float, str]:
    """Check whether live TCP sits inside the slot along the latest compliant insertion trace.

    Returns (needs_retreat, depth_mm, dist_to_trace_mm, detail).
    """
    if insert_trace_path is None or not insert_trace_path.is_file():
        return False, 0.0, float("inf"), "无插槽轨迹文件，直接按搬运轨迹逆向回桌面"
    try:
        # Ignore insert traces older than the active carry session (allow 10 s clock slack)
        if carry_started_ts > 0.0 and insert_trace_path.stat().st_mtime < carry_started_ts - 10.0:
            return False, 0.0, float("inf"), f"插槽轨迹 {insert_trace_path.name} 早于本次搬运，无需退槽"
        trace = json.loads(insert_trace_path.read_text(encoding="utf-8"))
        wps = rfit.extract_reverse_waypoints(trace)
    except Exception as exc:  # noqa: BLE001
        return False, 0.0, float("inf"), f"读取插槽轨迹失败（忽略退槽）: {exc}"
    if len(wps) < 2:
        return False, 0.0, float("inf"), "插槽轨迹航点不足"

    dists = [float(np.linalg.norm(tcp_now - np.asarray(w["tcp_pos"], dtype=float)) * 1000.0) for w in wps]
    best_i = int(np.argmin(dists))
    best_d_mm = dists[best_i]
    depth_mm = float(wps[best_i].get("depth_mm", 0.0))
    if best_d_mm <= max_dist_mm and depth_mm > min_depth_mm:
        return (
            True,
            depth_mm,
            best_d_mm,
            f"检测到末端位于插槽内（深度 {depth_mm:.1f} mm，距 {insert_trace_path.name} 仅 {best_d_mm:.1f} mm），将先安全退槽至 pre_insert",
        )
    return (
        False,
        depth_mm,
        best_d_mm,
        f"末端未处于槽内深段（深度 {depth_mm:.1f} mm，距槽轨迹 {best_d_mm:.1f} mm）",
    )


def _read_live_joints_and_wrench(timeout_s: float = 5.0) -> tuple[np.ndarray | None, np.ndarray | None, str]:
    try:
        import rclpy
        from geometry_msgs.msg import WrenchStamped
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
    except Exception as exc:  # noqa: BLE001
        return None, None, f"rclpy 不可用: {exc}"

    did_init = False
    if not rclpy.ok():
        rclpy.init()
        did_init = True
    node = Node("cs625_return_to_table_probe")
    got: dict[str, Any] = {}

    def on_js(msg: JointState) -> None:
        if msg.position:
            try:
                got["q"] = np.asarray(fas.canonical_positions(msg.name, msg.position), dtype=float)
            except ValueError:
                pass

    def on_w(msg: WrenchStamped) -> None:
        w = msg.wrench
        got["w"] = np.array([w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z], dtype=float)

    node.create_subscription(JointState, "/joint_states", on_js, qos_profile_sensor_data)
    node.create_subscription(WrenchStamped, "/ft_sensor/wrench", on_w, qos_profile_sensor_data)
    deadline = time.time() + timeout_s
    while ("q" not in got) and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    # Brief extra spin for optional wrench
    w_end = time.time() + 0.5
    while ("w" not in got) and time.time() < w_end:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    if did_init:
        rclpy.shutdown()
    if "q" not in got:
        return None, None, "未收到 /joint_states（真机驱动离线）"
    return got["q"], got.get("w"), "OK"


def _run_chunk_executor(
    chunk_path: pathlib.Path,
    *,
    phase: str,
    max_speed_rad_s: float,
    force_guard: bool = False,
) -> tuple[bool, str]:
    cmd = [
        sys.executable,
        "-u",
        str(SCRIPTS_DIR / "execute_assembly_chunks.py"),
        str(chunk_path),
        "--phase",
        phase,
        "--payload-profile",
        "workpiece",
        "--max-joint-speed",
        f"{float(max_speed_rad_s):.4f}",
        "--single-segment-within-safe",
        "--time-scale",
        "1.0",
        "--dwell",
        "0.2",
    ]
    if force_guard:
        cmd += ["--force-guard-n", "25.0", "--force-guard-fz-n", "20.0", "--force-guard-hold", "2"]
    res = subprocess.run(cmd, cwd=str(REPO_ROOT), capture_output=True, text=True, timeout=300)
    tail = ((res.stdout or "") + "\n" + (res.stderr or "")).strip().splitlines()
    summary = " | ".join(tail[-3:]) if tail else f"rc={res.returncode}"
    return res.returncode == 0, summary


def run_sil() -> int:
    """Offline zero-hardware SIL verification of both mid-transit and inside-slot return-to-table."""
    with tempfile.TemporaryDirectory(prefix="cs625_return_sil_") as td:
        tp = pathlib.Path(td) / "last_carry_trace.json"
        # Realistic loaded-safe joint waypoints: grasp on table -> +180 mm lift -> corridor transit -> pre_insert
        q_grasp = np.radians([38.0, -96.0, -118.0, -56.0, 90.0, 38.0])
        q_lift = np.radians([38.0, -84.0, -114.0, -72.0, 90.0, 38.0])
        q_transit = np.radians([18.0, -78.0, -104.0, -88.0, 90.0, 18.0])
        q_pre_ins = np.radians([2.0, -82.0, -100.0, -88.0, 90.0, 2.0])

        from pipeline.carry_trace import append_carry_trace_waypoints, start_carry_trace

        start_carry_trace(q_grasp, path=tp)
        for ph, qa, qb in (
            ("lift", q_grasp, q_lift),
            ("transit", q_lift, q_transit),
            ("pre_insert", q_transit, q_pre_ins),
        ):
            seg = [qa + (qb - qa) * (k / 15.0) for k in range(16)]
            append_carry_trace_waypoints(ph, seg, path=tp)

        trace = load_carry_trace(path=tp)
        # Case A: interrupted mid-transit (small 1.5° servo stop offset)
        q_mid = q_transit + np.radians([1.2, -0.8, 0.5, 0.4, 0.0, -0.6])
        plan_a = build_reverse_table_plan(q_mid, trace)
        if not plan_a.ok:
            print(f"[return SIL] FAIL Case A (mid-transit): {plan_a.reason}")
            return 2
        end_a = np.asarray(plan_a.descent_waypoints[-1], dtype=float)
        err_a_mm = float(
            np.linalg.norm(rrai.cs625_fk(end_a)["T_tcp"][:3, 3] - rrai.cs625_fk(q_grasp)["T_tcp"][:3, 3]) * 1000.0
        )

        # Case B: interrupted at pre_insert (after slot retreat) -> full reverse back to grasp
        plan_b = build_reverse_table_plan(q_pre_ins, trace)
        if not plan_b.ok or not plan_b.transit_waypoints or not plan_b.descent_waypoints:
            print(f"[return SIL] FAIL Case B (from pre_insert): {plan_b.reason}")
            return 3
        end_b = np.asarray(plan_b.descent_waypoints[-1], dtype=float)
        err_b_mm = float(
            np.linalg.norm(rrai.cs625_fk(end_b)["T_tcp"][:3, 3] - rrai.cs625_fk(q_grasp)["T_tcp"][:3, 3]) * 1000.0
        )

        # Case C: continuity guard MUST refuse far-away arm pose!
        q_far = q_transit + np.radians([25.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        plan_c = build_reverse_table_plan(q_far, trace)
        if plan_c.ok:
            print("[return SIL] FAIL Case C: far pose was NOT refused!")
            return 4

        print(
            f"[return SIL] PASS: Case A (中途中断回桌) err={err_a_mm:.3f} mm, "
            f"transit={len(plan_a.transit_waypoints)} pts, descent={len(plan_a.descent_waypoints)} pts, eta={plan_a.est_duration_s} s | "
            f"Case B (退槽后回桌) err={err_b_mm:.3f} mm, eta={plan_b.est_duration_s} s | "
            f"Case C (超差拒止) OK"
        )
        return 0 if max(err_a_mm, err_b_mm) <= 0.5 else 5


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Safe reverse return-to-table recovery for carried 9.85 kg workpiece")
    ap.add_argument("--trace", default=str(CARRY_TRACE_PATH), help="搬运轨迹路径（默认 runtime/last_carry_trace.json）")
    ap.add_argument("--insert-trace", default="", help="可选：指定插槽轨迹 JSON（默认自动检索最新 compliant_insert_*.json）")
    ap.add_argument("--transit-speed", type=float, default=0.05, help="逆向回运速度上限 rad/s（默认 0.05，硬顶 0.08）")
    ap.add_argument("--descent-speed", type=float, default=0.025, help="末段垂直落桌速度上限 rad/s（默认 0.025，硬顶 0.04）")
    ap.add_argument("--retreat-speed", type=float, default=0.04, help="若在槽内，先退槽速度上限 rad/s（默认 0.04）")
    ap.add_argument("--ignore-inactive", action="store_true", help="允许调试检查已释放的历史轨迹（仅限 --dry-run）")
    ap.add_argument("--allow-release", action="store_true", help="落桌且确认 |ΔTCP|<=5 mm 后自动松爪释放并垂直抬离（默认不松爪！）")
    ap.add_argument("--dry-run", action="store_true", help="只检查轨迹连续性与限位，不触发真机运动（默认）")
    ap.add_argument("--sil", action="store_true", help="离线 SIL 闭环校验（不依赖真机）")
    ap.add_argument("--execute", action="store_true", help="在真机执行沿原轨迹安全放回桌面（默认落桌后保持夹持）")
    args = ap.parse_args(argv)

    if args.sil:
        return run_sil()

    trace_path = pathlib.Path(args.trace)
    trace = load_carry_trace(path=trace_path)
    if trace is None:
        print(f"REFUSED: 未找到搬运轨迹 {trace_path}（请先在真实搬运中完成抓取与抬升记录）")
        return 2

    if not args.execute:
        # Dry-run: use live joints if ROS 2 is online, else check final recorded waypoint
        q_live, _w, live_msg = _read_live_joints_and_wrench(timeout_s=1.5)
        if q_live is not None:
            q_probe = q_live
            src_lbl = "实测 /joint_states"
        else:
            raw_wps = trace.get("waypoints") or []
            if not raw_wps:
                print("REFUSED: 轨迹中无有效航点")
                return 2
            q_probe = np.asarray(raw_wps[-1]["q"][:6], dtype=float)
            src_lbl = f"轨迹末点（离线预检；{live_msg}）"

        tcp_probe = rrai.cs625_fk(q_probe)["T_tcp"][:3, 3]
        ins_path = rfit.find_latest_trace(args.insert_trace)
        needs_ret, d_mm, dist_mm, ret_msg = inspect_slot_retreat_needed(
            tcp_probe, ins_path, carry_started_ts=float(trace.get("started_ts") or 0.0)
        )
        print(f"[return-to-table dry-run] 起点来源 : {src_lbl}")
        print(f"[return-to-table dry-run] 槽内检测 : {ret_msg}")
        plan = build_reverse_table_plan(
            q_probe,
            trace,
            transit_speed_rad_s=args.transit_speed,
            descent_speed_rad_s=args.descent_speed,
            ignore_inactive=bool(args.ignore_inactive),
        )
        if not plan.ok and not needs_ret:
            print(f"REFUSED: {plan.reason}")
            return 2
        if plan.ok:
            print(
                f"[return-to-table dry-run] 逆向路径 : 匹配航点 {plan.matched_index + 1}/{plan.total_waypoints} "
                f"(Δq={math.degrees(plan.joint_continuity_rad):.2f}° / ΔTCP={plan.tcp_continuity_mm:.1f} mm) | "
                f"覆盖阶段={plan.phases_covered} | 回运 {len(plan.transit_waypoints)} 点 ({plan.transit_speed_rad_s:.3f} rad/s) "
                f"+ 末段落桌 {len(plan.descent_waypoints)} 点 ({plan.descent_speed_rad_s:.3f} rad/s) | 预估 {plan.est_duration_s:.1f} s"
            )
        print("[return-to-table dry-run] PASS（未触发真机运动；加 --execute 执行，落桌默认保持夹持不静默松爪）")
        return 0

    # ==================== Live Real-Hardware Execution ====================
    cd = check_estop_cooldown()
    if not cd.ok:
        print(f"SAFETY_BLOCK: {cd.code}: {cd.reason}")
        return 10

    q_now, w_now, msg = _read_live_joints_and_wrench(timeout_s=5.0)
    if q_now is None:
        print(f"ABORT: {msg}")
        return 2

    tcp_now = rrai.cs625_fk(q_now)["T_tcp"][:3, 3]
    ins_path = rfit.find_latest_trace(args.insert_trace)
    needs_ret, depth_mm, dist_mm, ret_msg = inspect_slot_retreat_needed(
        tcp_now, ins_path, carry_started_ts=float(trace.get("started_ts") or 0.0)
    )
    print(f"[return-to-table] 阶段 1 检测: {ret_msg}")
    if needs_ret and ins_path is not None:
        print(f"[return-to-table] 执行阶段 1：沿 {ins_path.name} 安全退槽至 pre_insert (v={args.retreat_speed:.3f} rad/s)...")
        rc_ret = rfit.run_real_retreat(ins_path, speed_rad_s=min(float(args.retreat_speed), 0.05))
        if rc_ret != 0:
            print(f"ABORT: 槽内退槽未完成 (rc={rc_ret})，已安全停机，拒绝继续回运")
            return rc_ret
        q_now, w_now, msg = _read_live_joints_and_wrench(timeout_s=5.0)
        if q_now is None:
            print(f"ABORT: 退槽后读取关节失败: {msg}")
            return 2

    plan = build_reverse_table_plan(
        q_now,
        trace,
        transit_speed_rad_s=args.transit_speed,
        descent_speed_rad_s=args.descent_speed,
        ignore_inactive=False,
    )
    if not plan.ok:
        print(f"REFUSED: {plan.reason}")
        return 3

    print(
        f"[return-to-table] 规划通过：匹配航点 {plan.matched_index + 1}/{plan.total_waypoints} "
        f"(Δq={math.degrees(plan.joint_continuity_rad):.2f}° / ΔTCP={plan.tcp_continuity_mm:.1f} mm) | "
        f"预估总耗时 {plan.est_duration_s:.1f} s"
    )

    with tempfile.TemporaryDirectory(prefix="cs625_return_exec_") as td:
        tdir = pathlib.Path(td)
        if len(plan.transit_waypoints) >= 2:
            p_tr = write_executor_chunk_json(tdir / "return_transit.json", plan.transit_waypoints, plan.transit_speed_rad_s)
            print(f"[return-to-table] 执行段 1：逆向回运至预放位 ({len(plan.transit_waypoints)} 点, v={plan.transit_speed_rad_s:.3f} rad/s)...")
            ok_tr, det_tr = _run_chunk_executor(
                p_tr, phase="return_transit", max_speed_rad_s=plan.transit_speed_rad_s, force_guard=False
            )
            if not ok_tr:
                print(f"ABORT: 逆向回运段中止：{det_tr}")
                return 4

        if len(plan.descent_waypoints) >= 2:
            p_ds = write_executor_chunk_json(tdir / "return_descent.json", plan.descent_waypoints, plan.descent_speed_rad_s)
            print(f"[return-to-table] 执行段 2：末段超慢垂直落桌 ({len(plan.descent_waypoints)} 点, v={plan.descent_speed_rad_s:.3f} rad/s + KWR75 触桌护卫)...")
            ok_ds, det_ds = _run_chunk_executor(
                p_ds, phase="return_descent", max_speed_rad_s=plan.descent_speed_rad_s, force_guard=True
            )
            if not ok_ds:
                print(f"ABORT: 末段垂直落桌中止：{det_ds}")
                return 5

    if not args.allow_release:
        print(
            "[return-to-table] 完成：9.85 kg 工件已沿原轨迹平稳放回桌面（未自动松爪，保持安全夹持）。"
            "请目视确认工件稳坐台面后，在控制台【力控与夹爪】勾选放行再点击闭合松爪，或带 --allow-release 执行。"
        )
        return 0

    # Explicit --allow-release path: verify physically seated on table (<= 5 mm) BEFORE touching gripper!
    q_end, w_end, msg_end = _read_live_joints_and_wrench(timeout_s=5.0)
    if q_end is None:
        print(f"ABORT: 释放前读取关节失败 ({msg_end})，拒绝松爪")
        return 6
    tcp_end = rrai.cs625_fk(q_end)["T_tcp"][:3, 3]
    seat_err_mm = float(np.linalg.norm(tcp_end - np.asarray(plan.grasp_tcp_xyz, dtype=float)) * 1000.0)
    if seat_err_mm > 5.0:
        print(f"SAFETY_BLOCK: 末端距桌面 grasp 位偏差 {seat_err_mm:.1f} mm > 5.0 mm，未确认落座，拒绝松爪！")
        return 7
    ft_n = float(np.linalg.norm(w_end[:3])) if w_end is not None else None
    gv = check_gripper_action_safe("close", carrying=True, ft_force_n=ft_n, allow_release=True, arm_moving=False)
    if not gv.ok:
        print(f"SAFETY_BLOCK: {gv.reason}")
        return 8

    print(f"[return-to-table] 已确认落座桌面 (偏差 {seat_err_mm:.2f} mm <= 5 mm)，执行闭合松爪与空载切换...")
    rc_grip = subprocess.run([sys.executable, str(SCRIPTS_DIR / "gripper_ctl.py"), "pos:0"], cwd=str(REPO_ROOT)).returncode
    if rc_grip != 0:
        print(f"ABORT: 夹爪松爪失败 (rc={rc_grip})")
        return 9
    subprocess.run([sys.executable, str(SCRIPTS_DIR / "set_payload.py"), "--profile", "empty"], cwd=str(REPO_ROOT))
    mark_carry_trace_released(path=trace_path)
    print("[return-to-table] 已松爪释放并切回空载负载档；请视情况安全抬离桌面。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
