#!/usr/bin/env python3
"""Authoritative carrying-trajectory journal & reverse return-to-table planner.

Records dense executed/dispatched joint-space carrying waypoints after `grip`
(when carrying the 9.85 kg optical workpiece) into `runtime/last_carry_trace.json`,
and builds a speed-graded, collision-free reversed trajectory back to the exact
tabletop `grasp` pose if a real-hardware run is interrupted while carrying.

Pure offline math (zero ROS dependency) so every safety gate and continuity check
can be verified deterministically in unit tests and SIL.
"""

from __future__ import annotations

import json
import math
import pathlib
import sys
import time
from dataclasses import dataclass, field
from typing import Any, Sequence

import numpy as np

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
SCRIPTS_DIR = REPO_ROOT / "scripts"
for _p in (str(REPO_ROOT), str(SCRIPTS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import real_roller_admittance_insert as rrai  # noqa: E402
from safety_limits import load_joint_limits_rad  # noqa: E402

CARRY_TRACE_PATH = REPO_ROOT / "runtime" / "last_carry_trace.json"
JOINTS = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)


def _atomic_write_json(path: pathlib.Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    tmp.replace(path)


def is_load_carry_phase(phase: str) -> bool:
    """Return True for forward load carrying phases (exclude unload/withdraw/observe)."""
    ph = (phase or "").strip().lower()
    if not ph:
        return False
    if ph.startswith(("d1", "d2", "d3", "d4", "d5", "d6", "d7", "d8", "d9", "unload", "withdraw", "observe:", "nbv:", "measure:")):
        return False
    return any(k in ph for k in ("lift", "transit", "staging", "pre_insert", "insert", "straighten", "carry"))


def start_carry_trace(
    grasp_q_rad: Sequence[float],
    *,
    grasp_tcp_xyz: Sequence[float] | None = None,
    scope: str = "load",
    path: pathlib.Path = CARRY_TRACE_PATH,
) -> pathlib.Path:
    """Initialize carry trace right after `grip` succeeds on the workpiece table."""
    q0 = [round(float(v), 6) for v in list(grasp_q_rad)[:6]]
    if len(q0) != 6:
        raise ValueError(f"grasp_q_rad must have 6 joints, got {len(q0)}")
    if grasp_tcp_xyz is None:
        tcp0 = rrai.cs625_fk(np.asarray(q0, dtype=float))["T_tcp"][:3, 3]
        tcp_list = [round(float(v), 5) for v in tcp0]
    else:
        tcp_list = [round(float(v), 5) for v in list(grasp_tcp_xyz)[:3]]
    now = time.time()
    payload: dict[str, Any] = {
        "version": 1,
        "active": True,
        "scope": str(scope),
        "started_ts": round(now, 3),
        "updated_ts": round(now, 3),
        "started_at": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(now)),
        "joint_names": list(JOINTS),
        "grasp_joints_rad": q0,
        "grasp_tcp_xyz": tcp_list,
        "phases": ["grip"],
        "waypoints": [{"q": q0, "phase": "grip"}],
    }
    _atomic_write_json(path, payload)
    return path


def append_carry_trace_waypoints(
    phase: str,
    q_list_rad: Sequence[Sequence[float]],
    *,
    min_step_rad: float = 0.015,
    max_reconnect_rad: float = 0.15,
    path: pathlib.Path = CARRY_TRACE_PATH,
) -> int:
    """Append deduplicated dense carrying joint waypoints right BEFORE dispatching motion.

    2026-12-25 晚间事故根治（防止重试拼接出 1263 mm 瞬移跳变导致放回桌面后二次强抬）：
      若上一次搬运在中途失败（例如 +2 mm 处中断），上一次下发前写入的尾部未执行航点仍在
      trace 末尾；本次重试从桌面或中断点重新下发时，先比对新段起点 `q_first` 与尾部 `wps[-1]`：
      若偏差 > max_reconnect_rad，则从尾向前找到最近的已执行匹配点并**截断其后所有未执行残留尾部**，
      确保 `last_carry_trace.json` 永远是单连通、无折返、无瞬移跳变的连续路径。
    """
    if not q_list_rad or not path.is_file():
        return 0
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return 0
    if not isinstance(data, dict) or not data.get("active", False):
        return 0

    raw_pts = [list(pt)[:6] for pt in q_list_rad if len(pt) >= 6]
    if not raw_pts:
        return 0

    wps: list[dict[str, Any]] = list(data.get("waypoints") or [])
    q_first = np.asarray(raw_pts[0], dtype=float)
    truncated = False
    if wps:
        tail_diff = float(np.max(np.abs(q_first - np.asarray(wps[-1]["q"][:6], dtype=float))))
        if tail_diff > float(max_reconnect_rad):
            # Walk backwards to find the most recent prior waypoint matching new retry start
            best_i = -1
            best_d = float("inf")
            for k in range(len(wps) - 1, -1, -1):
                dk = float(np.max(np.abs(q_first - np.asarray(wps[k]["q"][:6], dtype=float))))
                if dk < best_d:
                    best_d = dk
                    best_i = k
                if dk <= 0.03:
                    break
            if best_i >= 0 and best_d <= float(max_reconnect_rad):
                wps = wps[: best_i + 1]
                truncated = True
            else:
                # Re-anchor cleanly at grasp_joints_rad if retry started right on table
                grasp_q = np.asarray(data.get("grasp_joints_rad") or wps[0]["q"][:6], dtype=float)
                if float(np.max(np.abs(q_first - grasp_q))) <= float(max_reconnect_rad):
                    wps = [{"q": [round(float(v), 6) for v in grasp_q], "phase": "grip"}]
                    truncated = True
                else:
                    # Refuse to splice a disconnected teleport jump onto stale waypoints
                    wps = []
                    truncated = True

    last_q = np.asarray(wps[-1]["q"][:6], dtype=float) if wps else None
    added = 0
    for idx, pt in enumerate(raw_pts):
        q_arr = np.asarray(pt, dtype=float)
        is_last = idx == len(raw_pts) - 1
        if last_q is None or is_last or float(np.max(np.abs(q_arr - last_q))) >= min_step_rad:
            if last_q is not None and float(np.max(np.abs(q_arr - last_q))) < 1e-5:
                continue
            wps.append({"q": [round(float(v), 6) for v in q_arr], "phase": str(phase)})
            last_q = q_arr
            added += 1

    if added > 0 or truncated:
        phases = list(dict.fromkeys(str(w.get("phase", "")) for w in wps if w.get("phase")))
        data["phases"] = phases
        data["waypoints"] = wps
        data["updated_ts"] = round(time.time(), 3)
        _atomic_write_json(path, data)
    return added


def mark_carry_trace_released(*, path: pathlib.Path = CARRY_TRACE_PATH) -> None:
    """Mark carry trace inactive once the workpiece is safely released."""
    if not path.is_file():
        return
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        if isinstance(data, dict):
            data["active"] = False
            data["released_ts"] = round(time.time(), 3)
            data["updated_ts"] = data["released_ts"]
            _atomic_write_json(path, data)
    except Exception:
        pass


def load_carry_trace(*, path: pathlib.Path = CARRY_TRACE_PATH) -> dict[str, Any] | None:
    if not path.is_file():
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        return data if isinstance(data, dict) else None
    except Exception:
        return None


@dataclass
class ReverseTablePlan:
    ok: bool
    reason: str
    matched_index: int = -1
    total_waypoints: int = 0
    joint_continuity_rad: float = 0.0
    tcp_continuity_mm: float = 0.0
    grasp_joints_rad: list[float] = field(default_factory=list)
    grasp_tcp_xyz: list[float] = field(default_factory=list)
    transit_waypoints: list[list[float]] = field(default_factory=list)
    descent_waypoints: list[list[float]] = field(default_factory=list)
    transit_speed_rad_s: float = 0.05
    descent_speed_rad_s: float = 0.025
    est_duration_s: float = 0.0
    phases_covered: list[str] = field(default_factory=list)


def _estimate_path_duration_s(waypoints: Sequence[Sequence[float]], speed_rad_s: float) -> float:
    if len(waypoints) < 2:
        return 0.0
    v = max(1e-3, float(speed_rad_s))
    total = 0.0
    for i in range(len(waypoints) - 1):
        dq = float(np.max(np.abs(np.asarray(waypoints[i + 1], dtype=float) - np.asarray(waypoints[i], dtype=float))))
        total += dq / v
    return round(total, 2)


def build_reverse_table_plan(
    q_now_rad: Sequence[float],
    trace: dict[str, Any] | None,
    *,
    max_age_hours: float = 6.0,
    max_joint_continuity_rad: float = 0.12,
    max_tcp_continuity_mm: float = 25.0,
    descent_height_m: float = 0.15,
    transit_speed_rad_s: float = 0.05,
    descent_speed_rad_s: float = 0.025,
    ignore_inactive: bool = False,
) -> ReverseTablePlan:
    """Build a speed-graded reversed trajectory from live `q_now_rad` back to tabletop `grasp`."""
    if not trace or not isinstance(trace, dict):
        return ReverseTablePlan(False, "未找到已记录的搬运轨迹（runtime/last_carry_trace.json 缺失），拒绝盲目回放")

    if not ignore_inactive and not bool(trace.get("active", False)):
        return ReverseTablePlan(False, "最近一次搬运轨迹已标记释放完成（active=False），拒绝复用过期轨迹")

    updated_ts = float(trace.get("updated_ts") or trace.get("started_ts") or 0.0)
    age_h = (time.time() - updated_ts) / 3600.0 if updated_ts > 0.0 else 999.0
    if age_h > float(max_age_hours):
        return ReverseTablePlan(
            False,
            f"搬运轨迹已过期（距今 {age_h:.2f} h > {max_age_hours:.1f} h），拒绝复用旧轨迹",
        )

    raw_wps = [w for w in (trace.get("waypoints") or []) if isinstance(w, dict) and len(w.get("q") or []) >= 6]
    if len(raw_wps) < 2:
        return ReverseTablePlan(False, "搬运轨迹航点不足（<2），无法逆向规划")

    q_now = np.asarray(list(q_now_rad)[:6], dtype=float)
    q_list_all = [np.asarray(w["q"][:6], dtype=float) for w in raw_wps]
    grasp_q = np.asarray(trace.get("grasp_joints_rad") or q_list_all[0], dtype=float)[:6]
    grasp_tcp = rrai.cs625_fk(grasp_q)["T_tcp"][:3, 3]
    now_tcp = rrai.cs625_fk(q_now)["T_tcp"][:3, 3]

    # 2026-12-25 晚间事故双重防火墙（即使磁盘上已有旧版/异常拼接的含大跳变 trace 也能安全隔离）：
    #   1. 按内部跳变 > 0.35 rad 切分为若干连续段，仅在匹配当前位姿的那个连续段内逆向，绝不跨越瞬移跳变！
    #   2. 逆向回退首次落到 grasp_q 附近（<= 0.025 rad 且 <= 8 mm）立即停住，绝不允许“落桌后又重新抬起”！
    max_internal_jump_rad = 0.65  # 合法稀疏 MoveIt 段可达 ~30°；跨桌重试瞬移跳变 > 45–75°（今晚 72.2°/1263mm）必被切开隔离
    runs: list[tuple[int, int]] = []
    run_start = 0
    for i in range(len(q_list_all) - 1):
        if float(np.max(np.abs(q_list_all[i + 1] - q_list_all[i]))) > max_internal_jump_rad:
            runs.append((run_start, i + 1))
            run_start = i + 1
    runs.append((run_start, len(q_list_all)))

    # Project onto every continuous run (prefer latest matching run on tie)
    best_run_idx = len(runs) - 1
    best_seg_k = 0
    best_proj_q = q_list_all[0].copy()
    best_max_dq = float("inf")
    for r_i, (r_lo, r_hi) in enumerate(runs):
        sub_q = q_list_all[r_lo:r_hi]
        if len(sub_q) < 2:
            if len(sub_q) == 1:
                mdq = float(np.max(np.abs(q_now - sub_q[0])))
                if mdq < best_max_dq - 1e-4 or (abs(mdq - best_max_dq) <= 1e-4 and r_i >= best_run_idx):
                    best_max_dq = mdq
                    best_run_idx = r_i
                    best_seg_k = 0
                    best_proj_q = sub_q[0].copy()
            continue
        for idx in range(len(sub_q) - 1):
            qa = sub_q[idx]
            qb = sub_q[idx + 1]
            d = qb - qa
            denom = float(np.dot(d, d))
            alpha = float(np.clip(np.dot(q_now - qa, d) / denom, 0.0, 1.0)) if denom > 1e-12 else 0.0
            qp = qa + alpha * d
            mdq = float(np.max(np.abs(q_now - qp)))
            if mdq < best_max_dq - 1e-4 or (abs(mdq - best_max_dq) <= 1e-4 and (r_i > best_run_idx or (r_i == best_run_idx and idx > best_seg_k))):
                best_max_dq = mdq
                best_run_idx = r_i
                best_seg_k = idx
                best_proj_q = qp

    r_lo, r_hi = runs[best_run_idx]
    q_list = q_list_all[r_lo:r_hi]
    raw_wps_run = raw_wps[r_lo:r_hi]
    best_idx = r_lo + best_seg_k
    matched_tcp = rrai.cs625_fk(best_proj_q)["T_tcp"][:3, 3]
    tcp_err_mm = float(np.linalg.norm(now_tcp - matched_tcp) * 1000.0)

    if best_max_dq > float(max_joint_continuity_rad) or tcp_err_mm > float(max_tcp_continuity_mm):
        return ReverseTablePlan(
            False,
            f"当前实测姿态偏离记录的搬运轨迹（Δq_max={math.degrees(best_max_dq):.2f}° / ΔTCP={tcp_err_mm:.1f} mm，"
            f"上限 {math.degrees(max_joint_continuity_rad):.1f}° / {max_tcp_continuity_mm:.0f} mm），拒绝逆向放回",
            matched_index=best_idx,
            total_waypoints=len(raw_wps),
            joint_continuity_rad=round(best_max_dq, 5),
            tcp_continuity_mm=round(tcp_err_mm, 2),
        )

    # Build continuous reversed backbone strictly within the matched continuous run,
    # HARD-STOPPING on the VERY FIRST tabletop touchdown at grasp_q!
    rev_q: list[np.ndarray] = [q_now]
    if float(np.max(np.abs(best_proj_q - rev_q[-1]))) >= 1e-4:
        rev_q.append(best_proj_q)
    reached_touchdown = False
    for k in range(best_seg_k, -1, -1):
        qk = q_list[k]
        if float(np.max(np.abs(qk - rev_q[-1]))) >= 1e-4:
            rev_q.append(qk)
        dq_g = float(np.max(np.abs(qk - grasp_q)))
        tcp_k = rrai.cs625_fk(qk)["T_tcp"][:3, 3]
        if dq_g <= 0.025 and float(np.linalg.norm(tcp_k - grasp_tcp) * 1000.0) <= 8.0:
            reached_touchdown = True
            break

    # Verify the continuous run actually anchors back to grasp_q (never jump across space to reach grasp_q!)
    end_dq_to_grasp = float(np.max(np.abs(rev_q[-1] - grasp_q)))
    if not reached_touchdown and end_dq_to_grasp > 0.12:
        return ReverseTablePlan(
            False,
            f"轨迹连续段起点与桌面 grasp_q 存在断链（Δq={math.degrees(end_dq_to_grasp):.1f}°），"
            "拒绝跨段跳跃回放！请人工示教确认后再操作。",
            matched_index=best_idx,
            total_waypoints=len(raw_wps),
        )
    if end_dq_to_grasp >= 1e-4:
        rev_q.append(grasp_q)

    # Final continuity assertion: ZERO internal teleport jumps allowed in emitted reverse plan
    for pi in range(len(rev_q) - 1):
        step_dq = float(np.max(np.abs(rev_q[pi + 1] - rev_q[pi])))
        if step_dq > max_internal_jump_rad:
            return ReverseTablePlan(
                False,
                f"逆向轨迹第 {pi}→{pi+1} 点检测到异常关节跳变 Δq={math.degrees(step_dq):.1f}°，已硬拦截拒绝执行！",
                matched_index=best_idx,
                total_waypoints=len(raw_wps),
            )

    # Verify EVERY reversed waypoint against authoritative loaded joint limits
    loaded_limits = load_joint_limits_rad(profile="loaded")
    for pi, qk in enumerate(rev_q):
        for ji, (jname, lo, hi) in enumerate(loaded_limits):
            if not (lo - 1e-3 <= float(qk[ji]) <= hi + 1e-3):
                return ReverseTablePlan(
                    False,
                    f"逆向航点 #{pi} 违反带载关节硬限位：{jname}={math.degrees(qk[ji]):.1f}° "
                    f"超出 [{math.degrees(lo):.1f}°, {math.degrees(hi):.1f}°]",
                )

    # Split into Chunk 1 (reverse transit to ~150 mm above grasp) and Chunk 2 (slow final vertical touchdown)
    split_idx = len(rev_q) - 1
    for i in range(len(rev_q) - 1, -1, -1):
        ti = rrai.cs625_fk(rev_q[i])["T_tcp"][:3, 3]
        xy_mm = float(np.linalg.norm(ti[:2] - grasp_tcp[:2]) * 1000.0)
        dz_m = float(ti[2] - grasp_tcp[2])
        if xy_mm <= 30.0 and -0.01 <= dz_m <= float(descent_height_m) + 0.015:
            split_idx = i
        else:
            break

    transit_wps: list[list[float]] = []
    descent_wps: list[list[float]] = []
    if split_idx > 0:
        transit_wps = [[round(float(v), 6) for v in qk] for qk in rev_q[: split_idx + 1]]
        descent_wps = [[round(float(v), 6) for v in qk] for qk in rev_q[split_idx:]]
    else:
        descent_wps = [[round(float(v), 6) for v in qk] for qk in rev_q]

    t_spd = float(np.clip(transit_speed_rad_s, 0.01, 0.08))
    d_spd = float(np.clip(descent_speed_rad_s, 0.01, 0.04))
    est_s = round(_estimate_path_duration_s(transit_wps, t_spd) + _estimate_path_duration_s(descent_wps, d_spd), 1)
    phases_cov = list(dict.fromkeys(str(w.get("phase", "")) for w in raw_wps_run[: best_seg_k + 1] if w.get("phase")))

    return ReverseTablePlan(
        ok=True,
        reason="OK",
        matched_index=best_idx,
        total_waypoints=len(raw_wps),
        joint_continuity_rad=round(best_max_dq, 5),
        tcp_continuity_mm=round(tcp_err_mm, 2),
        grasp_joints_rad=[round(float(v), 6) for v in grasp_q],
        grasp_tcp_xyz=[round(float(v), 5) for v in grasp_tcp],
        transit_waypoints=transit_wps,
        descent_waypoints=descent_wps,
        transit_speed_rad_s=t_spd,
        descent_speed_rad_s=d_spd,
        est_duration_s=est_s,
        phases_covered=phases_cov,
    )


def write_executor_chunk_json(
    out_path: pathlib.Path,
    waypoints_q: Sequence[Sequence[float]],
    speed_rad_s: float,
) -> pathlib.Path:
    """Write trajectory chunk JSON compatible with `scripts/execute_assembly_chunks.py`."""
    if len(waypoints_q) < 2:
        raise ValueError("waypoints_q must have at least 2 points")
    v = max(1e-3, float(speed_rad_s))
    pts = []
    t_acc = 0.0
    for i, qk in enumerate(waypoints_q):
        q6 = [round(float(x), 6) for x in list(qk)[:6]]
        if i > 0:
            dq = float(np.max(np.abs(np.asarray(q6) - np.asarray(waypoints_q[i - 1][:6]))))
            t_acc += max(0.08, dq / v)
        pts.append({"q": q6, "t": round(t_acc, 4), "time_from_start": round(t_acc, 4)})
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(
        json.dumps({"joint_names": list(JOINTS), "name": list(JOINTS), "points": pts}, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    return out_path
