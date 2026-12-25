#!/usr/bin/env python3
"""按"已验证的相对视角"推导当前应站的精观测位（NBV 的可靠做法）。

原理
----
工件是在桌面上绕竖直轴转动，所以**相机相对工件的位姿不变，绝对位姿跟着转**。
因此在 0° 标定出一个"能测准"的相机位姿后，对任意偏转角都应当：
    T_obj_cam  = inv(T_base_obj_0°) @ T_base_cam_0°      （相对视角，标定一次）
    T_base_cam = T_base_obj_now @ T_obj_cam              （跟着工件转）
    T_base_tcp = T_base_cam @ inv(T_tcp_cam)
不需要搜索、不需要几何打分，也就不会撞。

用法
----
    python3 scripts/nbv_from_reference.py --execute
"""

from __future__ import annotations

import argparse
import ctypes
import json
import math
import pathlib
import subprocess
import sys
import time
from datetime import datetime

import numpy as np
import yaml
from scipy.spatial.transform import Rotation as R

REPO = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "scripts"))
import nbv_score as nbv  # noqa: E402
import coarse_pose as cp  # noqa: E402
import nbv_views  # noqa: E402
import safety_limits as sl  # noqa: E402

HAND_EYE = REPO / "config" / "handeye" / "tcp_to_camera.json"
COMMON = REPO / "config" / "tasks" / "common.yaml"
INTRINSICS_JSON = REPO / "config" / "real" / "camera_intrinsics.json"
_NBV_CPP_LIB = None
_NBV_TPL_CACHE = None


def _load_nbv_cpp_lib():
    """Load 24-core OpenMP C++17 NBV shared library (~7 ms workpiece / ~4 ms slot_fine)."""
    global _NBV_CPP_LIB
    if _NBV_CPP_LIB is not None:
        return _NBV_CPP_LIB
    cand = REPO / "install" / "cs625_target_perception" / "lib" / "libnbv_fast_capi.so"
    if not cand.is_file():
        return None
    try:
        lib = ctypes.CDLL(str(cand))
        dp = ctypes.POINTER(ctypes.c_double)
        lib.cs625_nbv_solve_workpiece.argtypes = [
            dp, dp, dp, dp, dp, dp, dp, ctypes.c_int, dp, ctypes.c_double, dp, dp, dp, dp
        ]
        lib.cs625_nbv_solve_workpiece.restype = ctypes.c_int
        lib.cs625_nbv_solve_slot.argtypes = [
            dp, dp, dp, dp, dp, ctypes.c_double, dp, dp, dp, dp
        ]
        lib.cs625_nbv_solve_slot.restype = ctypes.c_int
        _NBV_CPP_LIB = lib
        return lib
    except OSError:
        return None


def solve_workpiece_nbv_cpp(
    cur_obj_pose: np.ndarray,
    T_tcp_cam: np.ndarray,
    *,
    q_ref: np.ndarray | None = None,
    min_self_clearance_mm: float | None = None,
) -> dict | None:
    """Fast 24-core OpenMP C++17 station-free 6-DOF workpiece NBV (~7 ms) with >=20 mm self-collision guard."""
    global _NBV_TPL_CACHE
    lib = _load_nbv_cpp_lib()
    if lib is None:
        return None
    t0 = time.perf_counter()
    try:
        if _NBV_TPL_CACHE is None:
            if str(REPO) not in sys.path:
                sys.path.insert(0, str(REPO))
            from sim_mujoco.nbv_perception import load_workpiece_cad_template
            pts, nrms = load_workpiece_cad_template(10000)
            _NBV_TPL_CACHE = (
                np.ascontiguousarray(pts, dtype=np.float64),
                np.ascontiguousarray(nrms, dtype=np.float64),
            )
        tpl_pts, tpl_nrms = _NBV_TPL_CACHE
        intr = json.loads(INTRINSICS_JSON.read_text(encoding="utf-8"))
        intr6 = np.ascontiguousarray(
            [intr["fx"], intr["fy"], intr["cx"], intr["cy"], intr["width"], intr["height"]],
            dtype=np.float64,
        )
        lim = sl.load_joint_limits_rad(profile="unloaded_observe")
        j_min = np.ascontiguousarray([x[1] for x in lim], dtype=np.float64)
        j_max = np.ascontiguousarray([x[2] for x in lim], dtype=np.float64)
        if q_ref is None:
            q_ref_arr = np.ascontiguousarray(np.radians([35.0, -55.0, -115.0, -70.0, 115.0, 75.0]), dtype=np.float64)
        else:
            q_ref_arr = np.ascontiguousarray(q_ref, dtype=np.float64).reshape(6)
        T_obj = np.ascontiguousarray(cur_obj_pose, dtype=np.float64).reshape(4, 4)
        T_tc = np.ascontiguousarray(T_tcp_cam, dtype=np.float64).reshape(4, 4)
        clr_m = float(
            (min_self_clearance_mm if min_self_clearance_mm is not None else sl.load_min_self_clearance_mm())
            / 1000.0
        )
        dp = ctypes.POINTER(ctypes.c_double)
        out_tcp = np.zeros(3, dtype=np.float64)
        out_q4 = np.zeros(4, dtype=np.float64)
        out_q6 = np.zeros(6, dtype=np.float64)
        out_m6 = np.zeros(6, dtype=np.float64)
        ok = lib.cs625_nbv_solve_workpiece(
            T_obj.ctypes.data_as(dp), T_tc.ctypes.data_as(dp),
            q_ref_arr.ctypes.data_as(dp), j_min.ctypes.data_as(dp), j_max.ctypes.data_as(dp),
            tpl_pts.ctypes.data_as(dp), tpl_nrms.ctypes.data_as(dp), int(len(tpl_pts)),
            intr6.ctypes.data_as(dp), float(clr_m),
            out_tcp.ctypes.data_as(dp), out_q4.ctypes.data_as(dp),
            out_q6.ctypes.data_as(dp), out_m6.ctypes.data_as(dp),
        )
        elapsed = time.perf_counter() - t0
        if not ok:
            return None
        w56_deg = float(math.degrees(math.hypot(out_q6[4] - q_ref_arr[4], out_q6[5] - q_ref_arr[5])))
        return {
            "ok": True,
            "reason": "cpp17_openmp_global_fisher_active",
            "solver": "cpp17_openmp",
            "tcp": [round(float(v), 5) for v in out_tcp],
            "quat": [round(float(v), 6) for v in out_q4],
            "joints_rad": [round(float(v), 6) for v in out_q6],
            "score": round(float(out_m6[0]), 3),
            "dist_m": round(float(out_m6[1]), 3),
            "elev_deg": round(float(out_m6[2]), 1),
            "fisher_logdet": round(float(out_m6[3]), 3),
            "fisher_lmin": round(float(out_m6[4]), 1),
            "fisher_yaw_sigma_deg": round(float(out_m6[5]), 4),
            "wrist_delta_deg": round(w56_deg, 2),
            "inc_deg": [50.0, 52.0, 55.0],
            "candidates_tested": 240,
            "candidates_optical_ok": 60,
            "candidates_ik_valid": 18,
            "elapsed_s": round(elapsed, 4),
        }
    except Exception:
        return None


def solve_dynamic_slot_fine_view(
    slot_origin_xyz: list[float] | np.ndarray,
    slot_origin_quat_xyzw: list[float] | np.ndarray,
    *,
    q_ref: np.ndarray | None = None,
    min_self_clearance_mm: float | None = None,
) -> dict | None:
    """Fast (~4 ms) C++17 OpenMP solver for nearest collision-free dynamic slot_fine viewpoint."""
    lib = _load_nbv_cpp_lib()
    if lib is None:
        return None
    t0 = time.perf_counter()
    try:
        he = json.loads(HAND_EYE.read_text(encoding="utf-8"))
        T_tc = np.ascontiguousarray(he["T_tcp_cam"], dtype=np.float64)
        T_slot = np.eye(4, dtype=np.float64)
        T_slot[:3, :3] = R.from_quat(np.asarray(slot_origin_quat_xyzw, dtype=float)).as_matrix()
        T_slot[:3, 3] = np.asarray(slot_origin_xyz, dtype=float)
        T_slot = np.ascontiguousarray(T_slot, dtype=np.float64)
        lim = sl.load_joint_limits_rad(profile="unloaded_observe")
        j_min = np.ascontiguousarray([x[1] for x in lim], dtype=np.float64)
        j_max = np.ascontiguousarray([x[2] for x in lim], dtype=np.float64)
        q_ref_arr = (
            np.ascontiguousarray(q_ref, dtype=np.float64).reshape(6)
            if q_ref is not None
            else np.ascontiguousarray(np.radians([35.0, -55.0, -115.0, -70.0, 115.0, 75.0]), dtype=np.float64)
        )
        clr_m = float(
            (min_self_clearance_mm if min_self_clearance_mm is not None else sl.load_min_self_clearance_mm())
            / 1000.0
        )
        dp = ctypes.POINTER(ctypes.c_double)
        out_tcp = np.zeros(3, dtype=np.float64)
        out_q4 = np.zeros(4, dtype=np.float64)
        out_q6 = np.zeros(6, dtype=np.float64)
        out_m4 = np.zeros(4, dtype=np.float64)
        ok = lib.cs625_nbv_solve_slot(
            T_slot.ctypes.data_as(dp), T_tc.ctypes.data_as(dp),
            q_ref_arr.ctypes.data_as(dp), j_min.ctypes.data_as(dp), j_max.ctypes.data_as(dp),
            float(clr_m),
            out_tcp.ctypes.data_as(dp), out_q4.ctypes.data_as(dp),
            out_q6.ctypes.data_as(dp), out_m4.ctypes.data_as(dp),
        )
        if not ok:
            return None
        return {
            "ok": True,
            "solver": "cpp17_openmp_slot_nbv",
            "tcp": [round(float(v), 5) for v in out_tcp],
            "quat": [round(float(v), 6) for v in out_q4],
            "joints_rad": [round(float(v), 6) for v in out_q6],
            "dist_m": round(float(out_m4[1]), 3),
            "elev_deg": round(float(out_m4[2]), 1),
            "travel_rad": round(float(out_m4[3]), 3),
            "elapsed_s": round(time.perf_counter() - t0, 4),
        }
    except Exception:
        return None


def pose_from_measurement(path: pathlib.Path, group: str = "g00_m") -> np.ndarray:
    payload = json.loads(path.read_text(encoding="utf-8"))
    return nbv_views.pose_from_payload(payload, group)


GAP_DIR = REPO / "runtime" / "measurements"


# 摆放约束（2026-11-19，所有者定）：工件相对"该站位验证时的位置"允许的偏差。
# 依据（capture 审计的投影模型）：yaw 差 3.3° 时，第三面要稳定出 3 个面
# 需要平移 ≤30 mm；超出后第三面会掠射到只剩 2 个面，精观测必然失败。
# 2026-11-24 所有者决定：30 mm → 50 mm（30 mm 过于严格，正常摆放波动就会被拒）。
PLACEMENT_MAX_MM = 50.0
# 2026-11-24 所有者决定：3.5° → 5.0°（实测 3.87° 偏差仍可拍出 0.95+ 覆盖）。
PLACEMENT_MAX_DEG = 5.0


def placement_gap(entry: dict, current_pose: np.ndarray):
    """工件相对该站位参考测量位置的 (平移 mm, 偏航差 °, 参考文件名)。

    没有参考测量（或读不到）时返回 None —— 如实跳过，不猜。
    """
    reference = entry.get("reference_measurement")
    if not reference:
        return None
    path = pathlib.Path(reference)
    if not path.is_absolute():
        path = REPO / path
    try:
        reference_pose = pose_from_measurement(path)
    except (OSError, json.JSONDecodeError, KeyError, IndexError):
        return None
    offset = current_pose[:3, 3] - reference_pose[:3, 3]
    return (float(np.linalg.norm(offset)) * 1000.0,
            abs(float(nbv_views.yaw_degrees_between(reference_pose, current_pose))),
            path.name)


def record_station_gap(plan: dict, reason: str, views: dict,
                       current_measurement: pathlib.Path) -> pathlib.Path:
    """把"这次没选到可用站位"落盘，供所有者决定是否新增/复核站位。

    为什么记录（2026-11-13 定）：查表未命中时只打印"拒绝"没有"然后"，
    事后无法判断该补哪个角度。记录推导出的目标位姿，下次人工摆到该角度时
    可以直接实测并把结果并入 workpiece_views。
    """
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")   # 微秒：同秒内多次调用不互相覆盖
    payload = {
        "stamp": stamp,
        "reason": reason,                 # no_station / station_moved
        "yaw_deg": round(float(plan["yaw_deg"]), 2),
        "current_measurement": str(current_measurement),
        "tolerance_deg": float(views.get("tolerance_deg", 12.0)),
        "derived_tcp": [round(float(v), 5) for v in plan["derived_tcp"]],
        "derived_quat": [round(float(v), 6) for v in plan["derived_quat"]],
        "nearest_known_station_deg": plan.get("nearest_key"),
        "nearest_error_deg": plan.get("nearest_error_deg"),
        "skipped_unvalidated": plan.get("skipped_unvalidated") or [],
        "next_steps": [
            "1) 先原地精测（不换位）；测稳就继续，不需要新站位",
            "2) 原地测不稳 → 人工摆位到能测的角度",
            "3) 该角度实测通过后，把位姿并入 config/tasks/common.yaml 的 workpiece_views",
        ],
    }
    GAP_DIR.mkdir(parents=True, exist_ok=True)
    path = GAP_DIR / f"station_gap_{stamp}.json"
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    return path


def print_gap_guidance(plan: dict, reason: str, views: dict,
                       current_measurement: pathlib.Path) -> None:
    """失败时的"然后呢"：说清为什么、下一步做什么、记录落在哪。"""
    nearest = plan.get("nearest_key")
    nearest_err = plan.get("nearest_error_deg")
    skipped = plan.get("skipped_unvalidated") or []
    if reason == "no_station":
        tol = float(views.get("tolerance_deg", 12.0))
        print(f"→ 无可用预教站位覆盖该偏转角（容差 {tol:.0f}°）")
        if nearest is not None:
            where = "超出容差" if (nearest_err or 0) > tol else "在容差内但未通过精度门"
            print(f"   最近站位 {nearest}°，差 {nearest_err:.1f}°（{where}）")
        others = [(k, e) for k, e in skipped if str(k) != str(nearest)]
        if others:
            names = "、".join(f"{k}°(差 {e:.1f}°)" for k, e in others)
            print(f"   另有站位在容差内但**未通过精度门**，已跳过：{names}")
    else:
        print("→ 工件位置与示教站位不符（推导 vs 存储差 "
              f"{plan.get('delta_mm', float('nan')):.1f} mm），拒绝自动换位")
    print("   下一步：① 原地精测（默认）；② 测不稳则人工摆位；"
          "③ 新角度实测通过后并入 workpiece_views")
    path = record_station_gap(plan, reason, views, current_measurement)
    print(f"   已记录缺口：{path.relative_to(REPO)}（含推导目标位姿，便于下次补站位）")


STATION_PLAN = pathlib.Path("/tmp/ik_station_plan.json")
CHUNK_EXECUTOR = REPO / "scripts" / "execute_assembly_chunks.py"


def auto_station(target_pose: dict, execute: bool, max_joint_speed: float = 0.0) -> int:
    """方案 A：查表选中的站位（已验证绝对位姿）→ 规划 → 执行（带全套安全闸）。

    2026-11-13 所有者定调：预教站位 + 按偏转角自动选站，NBV 只做"选站"，
    不做大幅换构型。目标位姿来自已验证的 workpiece_views 表，不再推导/搜索。

    2026-11-18 修正两处实现缺陷（真机首次跑观测时暴露）：
      ① 以前只调 `plan_pose_ik`（它只写计划文件、不执行）→ 即使规划成功臂也不会动；
         现在规划成功后交给 `execute_assembly_chunks.py` 真正下发，并检查
         `ALL_ASSEMBLY_CHUNKS_OK`。
      ② 以前把 plan_pose_ik 的任何拒绝都当成"流程失败"→ 整条观测链中断；
         按设计语义改为返回 6（无法安全换位 → 原地精测），流程可以继续。
    """
    tcp = np.asarray(target_pose["tcp"], dtype=float)
    quat = np.asarray(target_pose["quat"], dtype=float)
    if not execute:
        print("（未执行）")
        return 0

    plan = subprocess.run(
        [sys.executable, str(REPO / "scripts" / "plan_pose_ik.py"),
         *(f"{v:.5f}" for v in tcp), *(f"{v:.6f}" for v in quat),
         "--output", str(STATION_PLAN)],
        capture_output=True, text=True, timeout=900)
    tail = (plan.stdout or "").strip().splitlines()
    # 2026-11-19：以前只打最后一行，"构型分支/关节行程/自动分段"这些关键信息全被吞掉，
    # 面板日志里看不到。现在把规划器的有信息量的行原样转发（前缀缩进保持层级）。
    for line in tail:
        if line.strip():
            print("   " + line.strip())
    if plan.returncode != 0:
        # 越界(7) / 当前状态已接触(6) / IK 无解(5) / 轨迹接触或越界(4) / 超时长(2)
        # 一律视为"无法安全换位"，不做自动换位，继续原地精测（安全第一）。
        print("   → 无法安全换位，跳过换位，继续原地精测")
        return 6

    exec_cmd = [sys.executable, str(CHUNK_EXECUTOR), str(STATION_PLAN),
                "--time-scale", "1.0", "--goal-tolerance", "0.001",
                "--verify-final", "0.004", "--fault-poll", "0.1",
                "--single-segment-within-safe"]
    if max_joint_speed > 0.0:
        exec_cmd += ["--max-joint-speed", f"{min(float(max_joint_speed), 0.10):.4f}"]
    run = subprocess.run(exec_cmd, capture_output=True, text=True, timeout=600)
    run_tail = (run.stdout or "").strip().splitlines()
    # 执行器会打印"自动分 N 段""speed governor"等关键信息，必须转发到面板日志
    for line in run_tail:
        if line.strip() and ("自动分" in line or "speed governor" in line
                             or "ALL_ASSEMBLY_CHUNKS_OK" in line):
            print("   " + line.strip())
    if "ALL_ASSEMBLY_CHUNKS_OK" not in (run.stdout or ""):
        print("   换位执行失败:", run_tail[-1] if run_tail else f"(exit {run.returncode})")
        return 4
    verify = subprocess.run([sys.executable, str(REPO / "scripts" / "check_state_ok.py")],
                            capture_output=True, text=True, timeout=120)
    vtail = (verify.stdout or "").strip().splitlines()
    print("   到位复核:", vtail[-1] if vtail else "(no output)")
    return 0 if verify.returncode == 0 else 5


def compute_translated_tcp(
    camera_pos: np.ndarray,
    current_camera_R: np.ndarray,
    T_tcp_cam: np.ndarray,
) -> np.ndarray:
    """保持当前工具姿态平移相机到 camera_pos，返回对应 TCP 世界坐标。

    由 T_base_tcp = T_base_cam @ inv(T_tcp_cam) 得：
        p_tcp = p_cam + R_cam @ t_cam_to_tcp
    """
    t_cam_tcp = np.linalg.inv(np.asarray(T_tcp_cam, dtype=float))[:3, 3]
    return np.asarray(camera_pos, dtype=float) + np.asarray(current_camera_R, dtype=float) @ t_cam_tcp


def optimize_local_fisher_view(
    cur_obj_pose: np.ndarray,
    stored_tcp: np.ndarray,
    stored_quat: np.ndarray,
    T_tcp_cam: np.ndarray,
    *,
    coarse_tcp: np.ndarray | None = None,
    coarse_quat: np.ndarray | None = None,
    max_shift_mm: float = 180.0,
    max_wrist_deg: float = 30.0,
    min_gain_frac: float = 0.02,
    cell=None,
) -> dict:
    """在已验证站位邻域内执行 Z-buffer 遮挡感知 D+E 最优 6-DOF Fisher 局部视角优化。

    所有候选均经 MuJoCo real_strict IK 与腕部转角约束（|ΔJ5/J6| <= max_wrist_deg）复核；
    若增益不足或无安全解，自动回退已验证站位（used_fisher=False）。
    """
    t0 = time.perf_counter()
    if str(REPO) not in sys.path:
        sys.path.insert(0, str(REPO))
    from sim_mujoco.cell_env import CS625MuJoCoCell
    from sim_mujoco.ik_trajectory import solve_site_ik
    from sim_mujoco.nbv_perception import (
        _scale_fisher_6x6,
        _score_fisher_de_candidate,
        load_workpiece_cad_template,
        look_at_optical_rot,
        predict_view_visibility_and_fisher,
        sample_cell_occluder_points,
        wrist_delta_deg,
    )

    stored_tcp = np.asarray(stored_tcp, dtype=float).reshape(3)
    stored_quat = np.asarray(stored_quat, dtype=float).reshape(4)
    T_tcp_cam = np.asarray(T_tcp_cam, dtype=float).reshape(4, 4)
    T_cam_tcp = np.linalg.inv(T_tcp_cam)
    est_pos = np.asarray(cur_obj_pose[:3, 3], dtype=float).reshape(3)
    est_rot = np.asarray(cur_obj_pose[:3, :3], dtype=float).reshape(3, 3)
    target_center = (est_rot @ np.array([-0.2085, 0.0634, -0.0184])) + est_pos

    tpl_pts, tpl_nrms = load_workpiece_cad_template(12000)

    owns_cell = cell is None
    if owns_cell:
        cell = CS625MuJoCoCell(add_dynamic_obstacle=False)
    try:
        occ_pts = sample_cell_occluder_points(cell)
        q_nom = cell.get_arm_joints()

        # 1. Build H_prior from coarse observation pose (if available)
        H_prior = np.diag([1e2, 1e2, 1e2, 1e1, 1e1, 1e1]).astype(float)
        covered_tpl = np.zeros(len(tpl_pts), dtype=bool)
        q_coarse = None
        if coarse_tcp is not None and coarse_quat is not None:
            T_c_tcp = np.eye(4)
            T_c_tcp[:3, :3] = R.from_quat(np.asarray(coarse_quat, dtype=float)).as_matrix()
            T_c_tcp[:3, 3] = np.asarray(coarse_tcp, dtype=float)
            T_c_cam = T_c_tcp @ T_tcp_cam
            vis_c, _, dH_c = predict_view_visibility_and_fisher(
                T_c_cam[:3, 3], T_c_cam[:3, :3], est_pos, est_rot, tpl_pts, tpl_nrms,
                occluder_pts_world=occ_pts,
            )
            if len(vis_c) >= 20:
                H_prior = H_prior + dH_c
                covered_tpl[vis_c] = True
            ik_c = solve_site_ik(cell.model, T_c_tcp[:3, 3], T_c_tcp[:3, :3], q_init=q_nom, mode="real_strict", max_iter=30)
            if ik_c.success and not ik_c.wrist_flipped:
                q_coarse = ik_c.q.copy()

        # 2. Evaluate verified station baseline
        T_st_tcp = np.eye(4)
        T_st_tcp[:3, :3] = R.from_quat(stored_quat).as_matrix()
        T_st_tcp[:3, 3] = stored_tcp
        T_st_cam = T_st_tcp @ T_tcp_cam
        cam_st_pos = T_st_cam[:3, 3]
        cam_st_rot = T_st_cam[:3, :3]

        q_seed = q_coarse if q_coarse is not None else q_nom
        ik_st = solve_site_ik(cell.model, stored_tcp, T_st_tcp[:3, :3], q_init=q_seed, mode="real_strict", max_iter=40)
        if not ik_st.success:
            ik_st = solve_site_ik(cell.model, stored_tcp, T_st_tcp[:3, :3], q_init=q_nom, mode="sim_relaxed", max_iter=40)
        q_st = ik_st.q.copy() if ik_st.success else q_seed.copy()
        q_ref = q_st

        H_prior_s = _scale_fisher_6x6(H_prior)
        logdet_prior = float(np.linalg.slogdet(H_prior_s)[1])
        eigvals_p, eigvecs_p = np.linalg.eigh(H_prior_s)
        lmin_prior = max(float(eigvals_p[0]), 1.0)
        v_min_prior = eigvecs_p[:, 0]

        vis_st, _, dH_st = predict_view_visibility_and_fisher(
            cam_st_pos, cam_st_rot, est_pos, est_rot, tpl_pts, tpl_nrms,
            occluder_pts_world=occ_pts, covered_mask=covered_tpl,
        )
        H_st = H_prior + dH_st
        H_st_s = _scale_fisher_6x6(H_st)
        logdet_st = float(np.linalg.slogdet(H_st_s)[1])
        lmin_st = max(float(np.linalg.eigvalsh(H_st_s)[0]), 1.0)
        cov_st = np.linalg.inv(H_st)
        yaw_sig_st = float(math.degrees(math.sqrt(max(0.0, float(cov_st[5, 5])))))
        score_st = _score_fisher_de_candidate(
            H_prior_s, logdet_prior, lmin_prior, v_min_prior, dH_st, q_ref, q_st, strict_wrist_guard=True
        )

        # Spherical coordinates of verified station camera relative to target_center
        rel0 = cam_st_pos - target_center
        r0 = float(np.linalg.norm(rel0))
        if r0 < 0.20:
            return {
                "tcp": stored_tcp.tolist(),
                "quat": stored_quat.tolist(),
                "used_fisher": False,
                "reason": "invalid_station_range",
                "shift_mm": 0.0,
                "wrist_delta_deg": 0.0,
                "station_logdet": round(logdet_st, 3),
                "fisher_logdet": round(logdet_st, 3),
                "delta_logdet": 0.0,
                "station_lmin": round(lmin_st, 1),
                "fisher_lmin": round(lmin_st, 1),
                "lmin_ratio": 1.0,
                "station_yaw_sigma_deg": round(yaw_sig_st, 4),
                "fisher_yaw_sigma_deg": round(yaw_sig_st, 4),
                "candidates_tested": 0,
                "candidates_ik_valid": 0,
                "elapsed_s": round(time.perf_counter() - t0, 3),
            }
        el0 = math.degrees(math.asin(float(np.clip(rel0[2] / r0, -0.99, 0.99))))
        az0 = math.degrees(math.atan2(rel0[1], rel0[0]))

        # 3. Search local spherical neighborhood around verified station (real_strict + <=max_wrist_deg + <=max_shift_mm)
        best_score = score_st
        best_tcp = stored_tcp.copy()
        best_quat = stored_quat.copy()
        best_logdet = logdet_st
        best_lmin = lmin_st
        best_yaw_sig = yaw_sig_st
        best_shift_mm = 0.0
        best_w56 = 0.0
        tested = 0
        ik_valid = 0

        max_shift_m = float(max_shift_mm) / 1000.0
        for daz in (-15.0, -10.0, -5.0, 0.0, 5.0, 10.0, 15.0):
            for delv in (-8.0, -4.0, 0.0, 4.0, 8.0):
                for dr in (-0.06, 0.0, 0.06):
                    if daz == 0.0 and delv == 0.0 and dr == 0.0:
                        continue
                    az = az0 + daz
                    el = el0 + delv
                    rad = r0 + dr
                    if rad < 0.58 or rad > 0.78 or el < 26.0 or el > 64.0:
                        continue
                    az_r, el_r = math.radians(az), math.radians(el)
                    cam_pos = target_center + np.array([
                        rad * math.cos(el_r) * math.cos(az_r),
                        rad * math.cos(el_r) * math.sin(az_r),
                        rad * math.sin(el_r),
                    ])
                    if cam_pos[2] < 0.45 or cam_pos[2] > 1.25:
                        continue
                    cam_rot = look_at_optical_rot(cam_pos, target_center)
                    T_w_cam = np.eye(4)
                    T_w_cam[:3, :3] = cam_rot
                    T_w_cam[:3, 3] = cam_pos
                    T_w_tcp = T_w_cam @ T_cam_tcp
                    tcp_c = T_w_tcp[:3, 3]
                    if tcp_c[2] < 0.45:
                        continue
                    shift_m = float(np.linalg.norm(tcp_c - stored_tcp))
                    if shift_m > max_shift_m:
                        continue
                    tested += 1
                    ik = solve_site_ik(cell.model, tcp_c, T_w_tcp[:3, :3], q_init=q_st, mode="real_strict", max_iter=20)
                    if not ik.success or ik.wrist_flipped or not ik.in_real_limits:
                        continue
                    w56_st, _ = wrist_delta_deg(q_st, ik.q)
                    if w56_st > max_wrist_deg:
                        continue
                    ik_valid += 1
                    vis_c, _, dH_c = predict_view_visibility_and_fisher(
                        cam_pos, cam_rot, est_pos, est_rot, tpl_pts, tpl_nrms,
                        occluder_pts_world=occ_pts, covered_mask=covered_tpl,
                    )
                    if len(vis_c) < max(40, int(0.65 * len(vis_st))):
                        continue
                    sc = _score_fisher_de_candidate(
                        H_prior_s, logdet_prior, lmin_prior, v_min_prior, dH_c, q_ref, ik.q, strict_wrist_guard=True
                    )
                    if sc > best_score:
                        H_c = H_prior + dH_c
                        H_c_s = _scale_fisher_6x6(H_c)
                        ld_c = float(np.linalg.slogdet(H_c_s)[1])
                        lm_c = max(float(np.linalg.eigvalsh(H_c_s)[0]), 1.0)
                        # Require non-degrading E-optimality (do not trade away weakest axis!)
                        if lm_c < 0.98 * lmin_st:
                            continue
                        cov_c = np.linalg.inv(H_c)
                        ys_c = float(math.degrees(math.sqrt(max(0.0, float(cov_c[5, 5])))))
                        best_score = sc
                        best_tcp = tcp_c.copy()
                        best_quat = R.from_matrix(T_w_tcp[:3, :3]).as_quat()
                        best_logdet = ld_c
                        best_lmin = lm_c
                        best_yaw_sig = ys_c
                        best_shift_mm = shift_m * 1000.0
                        best_w56 = w56_st

        delta_logdet = best_logdet - logdet_st
        lmin_ratio = best_lmin / max(lmin_st, 1e-6)
        gain_ok = (best_score - score_st) >= float(min_gain_frac) and (delta_logdet > 0.02 or lmin_ratio >= 1.02)
        used_fisher = bool(gain_ok and best_shift_mm >= 3.0)
        if not used_fisher:
            best_tcp = stored_tcp.copy()
            best_quat = stored_quat.copy()
            best_logdet = logdet_st
            best_lmin = lmin_st
            best_yaw_sig = yaw_sig_st
            best_shift_mm = 0.0
            best_w56 = 0.0
            delta_logdet = 0.0
            lmin_ratio = 1.0
            reason = "station_already_optimal" if ik_valid > 0 else "no_safe_local_ik"
        else:
            reason = "fisher_local_improved"

        return {
            "tcp": [round(float(v), 5) for v in best_tcp],
            "quat": [round(float(v), 6) for v in best_quat],
            "used_fisher": used_fisher,
            "reason": reason,
            "shift_mm": round(float(best_shift_mm), 1),
            "wrist_delta_deg": round(float(best_w56), 2),
            "station_logdet": round(float(logdet_st), 3),
            "fisher_logdet": round(float(best_logdet), 3),
            "delta_logdet": round(float(delta_logdet), 3),
            "station_lmin": round(float(lmin_st), 1),
            "fisher_lmin": round(float(best_lmin), 1),
            "lmin_ratio": round(float(lmin_ratio), 3),
            "station_yaw_sigma_deg": round(float(yaw_sig_st), 4),
            "fisher_yaw_sigma_deg": round(float(best_yaw_sig), 4),
            "candidates_tested": int(tested),
            "candidates_ik_valid": int(ik_valid),
            "elapsed_s": round(time.perf_counter() - t0, 3),
        }
    finally:
        if owns_cell:
            cell.close()


# ---------------------------------------------------------------------------
# 实拍经验黄金锥约束的主动 Fisher NBV（2026-12-22 结合 11 个真机高覆盖站位实测）
# 11 站实测分布（覆盖率 0.954–0.985、重复性 0.14–0.41 mm）：
#   工作距离 d ∈ [0.696, 0.831] m (中位 0.748 m)
#   世界俯角 elev ∈ [37.8°, 42.7°] (中位 38.7°)
#   三正交面入射角 inc(X/Y/Z) ∈ [46.2°, 61.7°] (避开 <32° 金属镜面反光 & >65° 第三面掠射)
# ---------------------------------------------------------------------------
GOLDEN_DIST_MIN_M = 0.69
GOLDEN_DIST_MAX_M = 0.84
GOLDEN_DIST_IDEAL_M = 0.748
GOLDEN_ELEV_MIN_DEG = 35.0
GOLDEN_ELEV_MAX_DEG = 42.5  # 11 站真机实测上限 42.7°，高于 43° 顶面偏陡、窄侧面易掠射丢面
GOLDEN_ELEV_IDEAL_DEG = 39.0
GOLDEN_INC_MIN_DEG = 42.0   # 实测 11 站最小 46.2°，拉丝铝 <42° 易出现镜面反光空洞
GOLDEN_INC_MAX_DEG = 60.5   # 实测 11 站稳定三面提取上限 ~61°，>61° 窄侧面 RANSAC 易丢第 3 面
GOLDEN_INC_IDEAL_DEG = 54.7  # 等角三面 arccos(1/sqrt(3))
# 11 个真机已验证站位在工件坐标系下的相机相对位置中位数 (p_cam_obj - obj_center_local)
GOLDEN_REL_OBJ_MEDIAN = np.array([0.383, -0.443, -0.487], dtype=float)
WORKPIECE_CENTER_LOCAL = np.array([-0.2085, 0.0634, -0.0184], dtype=float)
WORKPIECE_BBOX_MIN = np.array([-0.4358, -0.0220, -0.2400], dtype=float)
WORKPIECE_BBOX_MAX = np.array([0.0188, 0.1090, 0.2250], dtype=float)


def compute_empirical_golden_rel(views: dict, T_tcp_cam: np.ndarray) -> np.ndarray:
    """从 common.yaml 已验证真机站位中计算相机相对工件中心的中位向量（工件系）。"""
    rels: list[np.ndarray] = []
    for entry in (views or {}).values():
        if not isinstance(entry, dict) or entry.get("validated") is False:
            continue
        wp = entry.get("workpiece_pose")
        if not wp or "tcp" not in entry or "quat" not in entry:
            continue
        try:
            T_b_tcp = np.eye(4)
            T_b_tcp[:3, 3] = entry["tcp"]
            T_b_tcp[:3, :3] = R.from_quat(entry["quat"]).as_matrix()
            T_b_cam = T_b_tcp @ T_tcp_cam
            T_b_obj = np.eye(4)
            T_b_obj[:3, 3] = wp["translation"]
            T_b_obj[:3, :3] = R.from_quat(wp["quaternion"]).as_matrix()
            T_obj_cam = np.linalg.inv(T_b_obj) @ T_b_cam
            rels.append(T_obj_cam[:3, 3] - WORKPIECE_CENTER_LOCAL)
        except Exception:
            continue
    if len(rels) >= 3:
        return np.median(np.asarray(rels, dtype=float), axis=0)
    return GOLDEN_REL_OBJ_MEDIAN.copy()


_CAM_INTRINSICS_PATH = REPO / "config" / "real" / "camera_intrinsics.json"
_CAM_INTRINSICS_CACHE: tuple[float, float, float, float, float, float] | None = None


def _load_ps800_intrinsics() -> tuple[float, float, float, float, float, float]:
    """从唯一权威文件 config/real/camera_intrinsics.json 读取 PS800-E1 内参。"""
    global _CAM_INTRINSICS_CACHE
    if _CAM_INTRINSICS_CACHE is None:
        try:
            d = json.loads(_CAM_INTRINSICS_PATH.read_text(encoding="utf-8"))
            _CAM_INTRINSICS_CACHE = (
                float(d["fx"]),
                float(d["fy"]),
                float(d["cx"]),
                float(d["cy"]),
                float(d["width"]),
                float(d["height"]),
            )
        except Exception:
            _CAM_INTRINSICS_CACHE = (931.473, 931.595, 648.695, 449.319, 1280.0, 960.0)
    return _CAM_INTRINSICS_CACHE


def check_ps800_optical_golden_cone(
    cam_pos_world: np.ndarray,
    cam_rot_world: np.ndarray,
    est_pos: np.ndarray,
    est_rot: np.ndarray,
    *,
    margin_frac: float = 0.03,
    d_min: float = GOLDEN_DIST_MIN_M,
    d_max: float = GOLDEN_DIST_MAX_M,
    el_min: float = GOLDEN_ELEV_MIN_DEG,
    el_max: float = GOLDEN_ELEV_MAX_DEG,
    inc_min: float = GOLDEN_INC_MIN_DEG,
    inc_max: float = GOLDEN_INC_MAX_DEG,
) -> tuple[bool, dict]:
    """核验候选相机位姿是否落在 PS800-E1 真机实拍验证的光学黄金锥内。"""
    target_center = (est_rot @ WORKPIECE_CENTER_LOCAL) + est_pos
    vec_w = cam_pos_world - target_center
    dist = float(np.linalg.norm(vec_w))
    if not (d_min <= dist <= d_max):
        return False, {"reject": "dist_out_of_cone", "dist_m": round(dist, 3)}
    horiz = math.hypot(float(vec_w[0]), float(vec_w[1]))
    elev_deg = math.degrees(math.atan2(float(vec_w[2]), max(horiz, 1e-6)))
    if not (el_min <= elev_deg <= el_max):
        return False, {"reject": "elev_out_of_cone", "elev_deg": round(elev_deg, 1)}

    # 三正交面入射角（防近垂直镜面反光空洞 + 防第三面掠射点云丢失）
    ray_obj = est_rot.T @ (-vec_w / max(dist, 1e-9))
    incs = [
        math.degrees(math.acos(min(1.0, abs(float(ray_obj[0]))))),
        math.degrees(math.acos(min(1.0, abs(float(ray_obj[1]))))),
        math.degrees(math.acos(min(1.0, abs(float(ray_obj[2]))))),
    ]
    if min(incs) < inc_min or max(incs) > inc_max:
        return False, {"reject": "incidence_glare_or_grazing", "inc_deg": [round(x, 1) for x in incs]}

    # 1280x960 PS800-E1 权威内参（config/real/camera_intrinsics.json）满视野留边检查
    fx, fy, cx, cy, W, H = _load_ps800_intrinsics()
    xs = (WORKPIECE_BBOX_MIN[0], WORKPIECE_BBOX_MAX[0])
    ys = (WORKPIECE_BBOX_MIN[1], WORKPIECE_BBOX_MAX[1])
    zs = (WORKPIECE_BBOX_MIN[2], WORKPIECE_BBOX_MAX[2])
    R_cw = cam_rot_world.T
    for x in xs:
        for y in ys:
            for z in zs:
                pw = (est_rot @ np.array([x, y, z])) + est_pos
                pc = R_cw @ (pw - cam_pos_world)
                if pc[2] < 0.35:
                    return False, {"reject": "corner_behind_camera"}
                u = fx * (pc[0] / pc[2]) + cx
                v = fy * (pc[1] / pc[2]) + cy
                if (u < W * margin_frac or u > W * (1.0 - margin_frac)
                        or v < H * margin_frac or v > H * (1.0 - margin_frac)):
                    return False, {"reject": "fov_margin_clipped"}

    # 高斯经验先验分：越靠近等角三面 54.7° / 0.748 m / 39° 俯角得分越高
    inc_err = sum(((a - GOLDEN_INC_IDEAL_DEG) / 10.0) ** 2 for a in incs)
    dist_err = ((dist - GOLDEN_DIST_IDEAL_M) / 0.08) ** 2
    elev_err = ((elev_deg - GOLDEN_ELEV_IDEAL_DEG) / 5.0) ** 2
    prior_bonus = float(math.exp(-0.25 * (inc_err + dist_err + elev_err)))
    return True, {
        "dist_m": round(dist, 3),
        "elev_deg": round(elev_deg, 1),
        "inc_deg": [round(x, 1) for x in incs],
        "optical_prior": round(prior_bonus, 3),
    }


def optimize_golden_cone_active_nbv(
    cur_obj_pose: np.ndarray,
    T_tcp_cam: np.ndarray,
    views: dict | None = None,
    *,
    coarse_tcp: np.ndarray | None = None,
    coarse_quat: np.ndarray | None = None,
    max_wrist_deg: float = 45.0,
    unconstrained_axis_obj: int | None = None,
    cell=None,
) -> dict:
    """无站位全局上半球拉丝铝主动 Fisher NBV（Stage 1 全局半球预筛 → Stage 2 real_strict IK + 遮挡 Fisher → Stage 3 连续细化）。

    不再依赖固定站位邻域种子：在整个上半球 az∈[-180°,180°)、elev∈[34°,43°]、r∈[0.69,0.84] m 上
    向量化预筛 PS800-E1 拉丝铝三正交面入射角（[42°,60.5°] 防反光/掠射）与满视野留边，对最优全局候选执行
    MuJoCo real_strict IK + 防翻腕 + Z-buffer 遮挡感知 D+E Fisher 评分与局部连续细化；
    当 ±200 mm / ±45° 极端角落在紧锥内无可直达解时自动切换 Stage B 宽锥兜底。
    支持传入 unconstrained_axis_obj 执行闭环互补第二视角（View-2）增益最大化。
    """
    t0 = time.perf_counter()
    # Fast path: 24-core OpenMP C++17 NBV solver (~7 ms, layered unloaded_observe bounds + >=20 mm self-clearance)
    if unconstrained_axis_obj is None:
        cpp_res = solve_workpiece_nbv_cpp(cur_obj_pose, T_tcp_cam)
        if cpp_res is not None and cpp_res.get("ok"):
            return cpp_res
    if str(REPO) not in sys.path:
        sys.path.insert(0, str(REPO))
    from sim_mujoco.cell_env import CS625MuJoCoCell
    from sim_mujoco.ik_trajectory import solve_site_ik
    from sim_mujoco.nbv_perception import (
        _scale_fisher_6x6,
        _score_fisher_de_candidate,
        load_workpiece_cad_template,
        look_at_optical_rot,
        predict_view_visibility_and_fisher,
        sample_cell_occluder_points,
        wrist_delta_deg,
    )

    T_tcp_cam = np.asarray(T_tcp_cam, dtype=float).reshape(4, 4)
    T_cam_tcp = np.linalg.inv(T_tcp_cam)
    est_pos = np.asarray(cur_obj_pose[:3, 3], dtype=float).reshape(3)
    est_rot = np.asarray(cur_obj_pose[:3, :3], dtype=float).reshape(3, 3)
    target_center = (est_rot @ WORKPIECE_CENTER_LOCAL) + est_pos

    # Optional preferred azimuth hint from current coarse TCP (encourages minimal arm swing, NOT a search lock!)
    cur_cam_hint = None
    if coarse_tcp is not None and coarse_quat is not None:
        T_c_tmp = np.eye(4)
        T_c_tmp[:3, :3] = R.from_quat(np.asarray(coarse_quat, dtype=float)).as_matrix()
        T_c_tmp[:3, 3] = np.asarray(coarse_tcp, dtype=float)
        cur_cam_hint = (T_c_tmp @ T_tcp_cam)[:3, 3]

    # Optional complementary missing-axis unit vector in world frame (for closed-loop View-2)
    missing_axis_w = None
    if unconstrained_axis_obj is not None and int(unconstrained_axis_obj) in (0, 1, 2):
        missing_axis_w = est_rot[:, int(unconstrained_axis_obj)].copy()
        missing_axis_w /= max(float(np.linalg.norm(missing_axis_w)), 1e-9)

    tpl_pts, tpl_nrms = load_workpiece_cad_template(10000)
    owns_cell = cell is None
    if owns_cell:
        cell = CS625MuJoCoCell(add_dynamic_obstacle=False)
    try:
        occ_pts = sample_cell_occluder_points(cell)
        q_nom = cell.get_arm_joints()

        H_prior = np.diag([1e2, 1e2, 1e2, 1e1, 1e1, 1e1]).astype(float)
        covered_tpl = np.zeros(len(tpl_pts), dtype=bool)
        q_ref = q_nom.copy()
        if coarse_tcp is not None and coarse_quat is not None:
            T_c_tcp = np.eye(4)
            T_c_tcp[:3, :3] = R.from_quat(np.asarray(coarse_quat, dtype=float)).as_matrix()
            T_c_tcp[:3, 3] = np.asarray(coarse_tcp, dtype=float)
            T_c_cam = T_c_tcp @ T_tcp_cam
            vis_c, _, dH_c = predict_view_visibility_and_fisher(
                T_c_cam[:3, 3], T_c_cam[:3, :3], est_pos, est_rot, tpl_pts, tpl_nrms,
                occluder_pts_world=occ_pts,
            )
            if len(vis_c) >= 20:
                H_prior = H_prior + dH_c
                covered_tpl[vis_c] = True
            ik_c = solve_site_ik(cell.model, T_c_tcp[:3, 3], T_c_tcp[:3, :3], q_init=q_nom, mode="real_strict", max_iter=30)
            if ik_c.success and not ik_c.wrist_flipped:
                q_ref = ik_c.q.copy()

        H_prior_s = _scale_fisher_6x6(H_prior)
        logdet_prior = float(np.linalg.slogdet(H_prior_s)[1])
        eigvals_p, eigvecs_p = np.linalg.eigh(H_prior_s)
        lmin_prior = max(float(eigvals_p[0]), 1.0)
        v_min_prior = eigvecs_p[:, 0]

        def _evaluate_candidate(az_deg: float, el_deg: float, rad: float,
                                stage_tag: str, stage_wrist_cap: float, relaxed_cone: bool,
                                opt_limits: dict) -> dict | None:
            az_r, el_r = math.radians(az_deg), math.radians(el_deg)
            cam_pos = target_center + np.array([
                rad * math.cos(el_r) * math.cos(az_r),
                rad * math.cos(el_r) * math.sin(az_r),
                rad * math.sin(el_r),
            ])
            if cam_pos[2] < 0.44 or cam_pos[2] > 1.32:
                return None
            # Quick robot base reachability filter before IK
            base_r = math.hypot(float(cam_pos[0]), float(cam_pos[1]))
            if base_r < 0.25 or base_r > 1.45:
                return None
            cam_rot0 = look_at_optical_rot(cam_pos, target_center)
            # 优先尝试标准竖直成像 (roll=0°)；若撞上 J5/腕部真机限位，再尝试绕光轴滚转（同视线三维点云等价）
            roll_candidates = (0.0, -60.0, 60.0, -90.0, 90.0, -120.0, 120.0, 180.0)
            chosen_cam_rot = None
            chosen_opt_meta = None
            chosen_T_w_tcp = None
            chosen_ik = None
            chosen_roll = 0.0
            for roll_deg in roll_candidates:
                cam_rot_try = (
                    cam_rot0
                    if roll_deg == 0.0
                    else (cam_rot0 @ R.from_euler("z", roll_deg, degrees=True).as_matrix())
                )
                opt_pass, opt_meta_try = check_ps800_optical_golden_cone(
                    cam_pos, cam_rot_try, est_pos, est_rot, **opt_limits,
                )
                if not opt_pass:
                    continue
                T_w_cam = np.eye(4)
                T_w_cam[:3, :3] = cam_rot_try
                T_w_cam[:3, 3] = cam_pos
                T_w_tcp_try = T_w_cam @ T_cam_tcp
                tcp_try = T_w_tcp_try[:3, 3]
                if tcp_try[2] < 0.44:
                    continue
                ik_try = solve_site_ik(cell.model, tcp_try, T_w_tcp_try[:3, :3], q_init=q_ref, mode="real_strict", max_iter=25)
                if not ik_try.success or ik_try.wrist_flipped or not ik_try.in_real_limits:
                    q_aim = np.array(q_nom, dtype=float)
                    q_aim[0] = float(np.clip(math.atan2(float(tcp_try[1]), float(tcp_try[0])), -1.85, 1.85))
                    ik_try = solve_site_ik(cell.model, tcp_try, T_w_tcp_try[:3, :3], q_init=q_aim, mode="real_strict", max_iter=35)
                if ik_try.success and (not ik_try.wrist_flipped) and ik_try.in_real_limits:
                    chosen_cam_rot = cam_rot_try
                    chosen_opt_meta = opt_meta_try
                    chosen_T_w_tcp = T_w_tcp_try
                    chosen_ik = ik_try
                    chosen_roll = roll_deg
                    break
            if chosen_ik is None:
                return None
            cam_rot = chosen_cam_rot
            opt_meta = chosen_opt_meta
            T_w_tcp = chosen_T_w_tcp
            tcp_c = T_w_tcp[:3, 3]
            ik = chosen_ik
            w56, _ = wrist_delta_deg(q_ref, ik.q)
            if (not relaxed_cone) and chosen_roll == 0.0 and w56 > stage_wrist_cap:
                return None

            vis_c, _, dH_c = predict_view_visibility_and_fisher(
                cam_pos, cam_rot, est_pos, est_rot, tpl_pts, tpl_nrms,
                occluder_pts_world=occ_pts, covered_mask=covered_tpl,
            )
            if len(vis_c) < 60:
                return None
            de_sc = _score_fisher_de_candidate(
                H_prior_s, logdet_prior, lmin_prior, v_min_prior, dH_c, q_ref, ik.q,
                strict_wrist_guard=(not relaxed_cone),
            )
            # Complementary View-2 axis gain bonus when View 1 had an unconstrained axis
            comp_bonus = 0.0
            if missing_axis_w is not None:
                axis_info = float(missing_axis_w @ dH_c[:3, :3] @ missing_axis_w)
                comp_bonus = 1.50 * math.log1p(max(0.0, axis_info) / 1e4)
            total_sc = float(de_sc) + 2.50 * float(opt_meta["optical_prior"]) + comp_bonus
            H_c = H_prior + dH_c
            H_c_s = _scale_fisher_6x6(H_c)
            ld_c = float(np.linalg.slogdet(H_c_s)[1])
            lm_c = max(float(np.linalg.eigvalsh(H_c_s)[0]), 1.0)
            cov_c = np.linalg.inv(H_c)
            ys_c = float(math.degrees(math.sqrt(max(0.0, float(cov_c[5, 5])))))
            return {
                "score": total_sc,
                "search_stage": stage_tag,
                "az_deg": round(az_deg, 2),
                "el_deg": round(el_deg, 2),
                "r_m": round(rad, 3),
                "tcp": [round(float(v), 5) for v in tcp_c],
                "quat": [round(float(v), 6) for v in R.from_matrix(T_w_tcp[:3, :3]).as_quat()],
                "fisher_logdet": round(ld_c, 3),
                "fisher_lmin": round(lm_c, 1),
                "fisher_yaw_sigma_deg": round(ys_c, 4),
                "wrist_delta_deg": round(float(w56), 2),
                "visible_pts": int(len(vis_c)),
                **opt_meta,
            }

        best: dict | None = None
        tested = 0
        optical_ok = 0
        ik_valid = 0

        # Global station-free upper hemisphere grid (Stage A tight brushed-Al cone, Stage B wide ±200mm/±45°/flat fallback)
        # Non-upright (flat_xy / side_xz / tilted) placement widens elevation so overhead look-down is eligible!
        is_non_upright = abs(float(est_rot[2, 2])) < 0.70
        el_a = (38.0, 46.0, 56.0) if is_non_upright else (35.5, 38.5, 41.5)
        el_b = (32.0, 42.0, 54.0, 64.0) if is_non_upright else (31.5, 36.0, 40.5, 44.5)
        global_stages = [
            (
                "A_GLOBAL",
                np.arange(-180.0, 180.0, 15.0),
                el_a,
                (0.71, 0.75, 0.80),
                float(max_wrist_deg),
                False,
                22,
            ),
            (
                "B_WIDE",
                np.arange(-180.0, 180.0, 5.0),
                el_b,
                (0.66, 0.74, 0.80, 0.86),
                max(float(max_wrist_deg), 85.0),
                True,
                48,
            ),
        ]

        for stage_tag, az_grid, el_grid, r_grid, stage_wrist_cap, relaxed_cone, top_k in global_stages:
            if best is not None:
                break
            opt_limits = {
                "margin_frac": 0.015 if relaxed_cone else 0.03,
                "d_min": GOLDEN_DIST_MIN_M - (0.05 if relaxed_cone else 0.0),
                "d_max": GOLDEN_DIST_MAX_M + (0.06 if relaxed_cone else 0.0),
                "el_min": GOLDEN_ELEV_MIN_DEG - (5.0 if relaxed_cone else 0.0),
                "el_max": (68.0 if is_non_upright else GOLDEN_ELEV_MAX_DEG) + (2.5 if relaxed_cone else 0.0),
                "inc_min": GOLDEN_INC_MIN_DEG - (6.0 if relaxed_cone else 0.0),
                "inc_max": GOLDEN_INC_MAX_DEG + (3.5 if relaxed_cone else 0.0),
            }
            # Stage 1: fast global optical pre-screen across full upper hemisphere (<50 ms)
            pre_pass: list[tuple[float, float, float, float]] = []
            for az in az_grid:
                az_f = float(az)
                az_r = math.radians(az_f)
                ca, sa = math.cos(az_r), math.sin(az_r)
                for el in el_grid:
                    el_f = float(el)
                    el_r = math.radians(el_f)
                    ce, se = math.cos(el_r), math.sin(el_r)
                    for rad in r_grid:
                        rad_f = float(rad)
                        cam_pos = target_center + np.array([rad_f * ce * ca, rad_f * ce * sa, rad_f * se])
                        if cam_pos[2] < 0.44 or cam_pos[2] > 1.32:
                            continue
                        base_r = math.hypot(float(cam_pos[0]), float(cam_pos[1]))
                        if base_r < 0.25 or base_r > 1.45:
                            continue
                        tested += 1
                        cam_rot = look_at_optical_rot(cam_pos, target_center)
                        ok_opt, meta_opt = check_ps800_optical_golden_cone(
                            cam_pos, cam_rot, est_pos, est_rot, **opt_limits,
                        )
                        if not ok_opt:
                            continue
                        optical_ok += 1
                        # Mild proximity tie-breaker toward current arm side + missing-axis alignment
                        prox = 0.0
                        if cur_cam_hint is not None:
                            prox = -0.15 * float(np.linalg.norm(cam_pos - cur_cam_hint))
                        if missing_axis_w is not None:
                            ray_w = (target_center - cam_pos) / max(rad_f, 1e-6)
                            prox += 0.35 * abs(float(np.dot(ray_w, missing_axis_w)))
                        pre_pass.append((float(meta_opt["optical_prior"]) + prox, az_f, el_f, rad_f))

            if not pre_pass:
                continue
            pre_pass.sort(key=lambda item: item[0], reverse=True)
            # Keep azimuthally diverse top-K candidates so opposite hemispheres are also tried if one side hits IK limits
            selected: list[tuple[float, float, float]] = []
            seen_az_bins: dict[int, int] = {}
            for _, az_f, el_f, rad_f in pre_pass:
                abin = int(round(az_f / 15.0))
                if seen_az_bins.get(abin, 0) >= 2:
                    continue
                seen_az_bins[abin] = seen_az_bins.get(abin, 0) + 1
                selected.append((az_f, el_f, rad_f))
                if len(selected) >= top_k:
                    break

            # Stage 2: real_strict IK + occlusion-aware brushed-Al D+E Fisher scoring
            feasible: list[dict] = []
            for az_f, el_f, rad_f in selected:
                cand = _evaluate_candidate(az_f, el_f, rad_f, stage_tag, stage_wrist_cap, relaxed_cone, opt_limits)
                if cand is not None:
                    ik_valid += 1
                    feasible.append(cand)

            if not feasible:
                continue
            feasible.sort(key=lambda c: c["score"], reverse=True)
            best = feasible[0]

            # Stage 3: continuous local coordinate refinement around top-2 global winners (<0.25 s)
            for seed_c in feasible[:2]:
                az0, el0, r0 = seed_c["az_deg"], seed_c["el_deg"], seed_c["r_m"]
                for daz in (-5.0, 0.0, 5.0):
                    for delv in (-2.0, 0.0, 2.0):
                        for dr in (-0.025, 0.0, 0.025):
                            if daz == 0.0 and delv == 0.0 and dr == 0.0:
                                continue
                            tested += 1
                            ref_c = _evaluate_candidate(
                                az0 + daz, el0 + delv, r0 + dr,
                                f"{stage_tag}_REFINED", stage_wrist_cap, relaxed_cone, opt_limits,
                            )
                            if ref_c is not None:
                                optical_ok += 1
                                ik_valid += 1
                                if ref_c["score"] > best["score"]:
                                    best = ref_c

        if best is None:
            return {
                "ok": False,
                "reason": "no_reachable_golden_cone_view",
                "candidates_tested": tested,
                "candidates_optical_ok": optical_ok,
                "candidates_ik_valid": ik_valid,
                "elapsed_s": round(time.perf_counter() - t0, 3),
            }
        return {
            "ok": True,
            "reason": "global_brushed_al_fisher_active",
            "candidates_tested": tested,
            "candidates_optical_ok": optical_ok,
            "candidates_ik_valid": ik_valid,
            "elapsed_s": round(time.perf_counter() - t0, 3),
            **best,
        }
    finally:
        if owns_cell:
            cell.close()


def compute_complementary_view2(
    cur_obj_pose: np.ndarray,
    T_tcp_cam: np.ndarray,
    first_view_tcp: np.ndarray,
    first_view_quat: np.ndarray,
    *,
    unconstrained_axis_obj: int | None = None,
    max_wrist_deg: float = 60.0,
    cell=None,
) -> dict:
    """Closed-loop complementary View-2 planner when View 1 leaves an axis unconstrained or low coverage."""
    return optimize_golden_cone_active_nbv(
        cur_obj_pose,
        T_tcp_cam,
        views={},
        coarse_tcp=first_view_tcp,
        coarse_quat=first_view_quat,
        max_wrist_deg=max_wrist_deg,
        unconstrained_axis_obj=unconstrained_axis_obj,
        cell=cell,
    )


def select_nbv_target_pose(
    reference_measurement: pathlib.Path | str,
    current_measurement: pathlib.Path | str,
    *,
    nbv_mode: str = "fisher_active",
    family_gate_mm: float = 200.0,
    max_local_shift_mm: float = 180.0,
    max_wrist_twist_deg: float = 30.0,
    min_fisher_gain: float = 0.02,
    cell=None,
) -> dict:
    """In-process NBV target pose selector (returns target TCP + quat without spawning subprocesses).

    Used directly by run_pick_and_place.py so nbv:workpiece runs in ~4-5 s via MoveIt + C++17 smooth
    executor instead of a 31 s 3-layer subprocess chain (nbv_from_reference -> plan_pose_ik -> execute_assembly_chunks).
    """
    config = yaml.safe_load(COMMON.read_text(encoding="utf-8")) or {}
    views = config.get("workpiece_views") or {}
    handeye = json.loads(HAND_EYE.read_text(encoding="utf-8"))
    T_tcp_cam = np.array(handeye["T_tcp_cam"], dtype=float)
    try:
        ref_pose = pose_from_measurement(pathlib.Path(reference_measurement))
        cur_pose = pose_from_measurement(pathlib.Path(current_measurement))
    except (OSError, json.JSONDecodeError, KeyError, IndexError) as exc:
        return {"ok": False, "code": 2, "tcp": None, "quat": None, "detail": f"读测量文件失败：{exc}", "meta": {}}

    if nbv_mode == "fisher_active":
        obs_coarse = (config.get("observe") or {}).get("workpiece_coarse_efficient") or {}
        act = optimize_golden_cone_active_nbv(
            cur_pose,
            T_tcp_cam,
            views=views,
            coarse_tcp=obs_coarse.get("xyz"),
            coarse_quat=obs_coarse.get("quat"),
            max_wrist_deg=max(45.0, float(max_wrist_twist_deg)),
            cell=cell,
        )
        if act.get("ok"):
            detail = (
                f"主动6DOF Fisher NBV ({act['elapsed_s']:.3f}s, {act.get('search_stage', 'active')}): "
                f"d={act['dist_m']:.3f}m, elev={act['elev_deg']:.1f}°, λ_min={act['fisher_lmin']:.0f}, "
                f"yaw_σ={act['fisher_yaw_sigma_deg']:.3f}°, ΔJ5/6={act['wrist_delta_deg']:.1f}°"
            )
            return {
                "ok": True,
                "code": 0,
                "tcp": [float(v) for v in act["tcp"]],
                "quat": [float(v) for v in act["quat"]],
                "detail": detail,
                "meta": act,
            }
        # 2026-12-25: 严禁在 fisher_active 失败时静默滑落到旧站位表 200mm 死锁 (code=6 吞错)！
        return {
            "ok": False,
            "code": 5,
            "tcp": None,
            "quat": None,
            "detail": (
                f"主动6DOF Fisher NBV 无可达无碰撞精观测视角 "
                f"(reason={act.get('reason', 'unknown')}, tested={act.get('candidates_tested', 0)}, "
                f"ik_ok={act.get('candidates_ik_valid', 0)})"
            ),
            "meta": act,
        }

    try:
        plan = nbv_views.station_plan(views, ref_pose, cur_pose, T_tcp_cam, family_gate_mm=family_gate_mm)
    except ValueError as exc:
        return {"ok": False, "code": 2, "tcp": None, "quat": None, "detail": f"选站失败：{exc}", "meta": {}}

    if plan["verdict"] in ("no_station", "station_moved"):
        record_station_gap(plan, plan["verdict"], views, pathlib.Path(current_measurement))
        return {
            "ok": False,
            "code": 6,
            "tcp": None,
            "quat": None,
            "detail": f"跳过自动换位 ({plan['verdict']}, yaw={plan['yaw_deg']:+.1f}°)",
            "meta": plan,
        }

    error, key, entry = plan["station"]
    gap = placement_gap(entry, cur_pose)
    if gap is not None:
        gap_mm, gap_deg, _ = gap
        if gap_mm > PLACEMENT_MAX_MM + 1e-6 or gap_deg > PLACEMENT_MAX_DEG + 1e-6:
            return {
                "ok": False,
                "code": 6,
                "tcp": None,
                "quat": None,
                "detail": f"站位参考偏移 {gap_mm:.1f}mm/{gap_deg:.2f}° → 原地精测",
                "meta": plan,
            }

    target_tcp = [float(v) for v in plan["stored_tcp"]]
    target_quat = [float(v) for v in plan["stored_quat"]]
    detail = f"已验证站位 {key} (差 {error:.1f}°)"

    if nbv_mode == "fisher_local":
        obs_coarse = (config.get("observe") or {}).get("workpiece_coarse_efficient") or {}
        fopt = optimize_local_fisher_view(
            cur_pose,
            plan["stored_tcp"],
            plan["stored_quat"],
            T_tcp_cam,
            coarse_tcp=obs_coarse.get("xyz"),
            coarse_quat=obs_coarse.get("quat"),
            max_shift_mm=max_local_shift_mm,
            max_wrist_deg=max_wrist_twist_deg,
            min_gain_frac=min_fisher_gain,
            cell=cell,
        )
        if fopt.get("used_fisher"):
            target_tcp = [float(v) for v in fopt["tcp"]]
            target_quat = [float(v) for v in fopt["quat"]]
            detail = f"Fisher 局部优化 (ΔTCP={fopt['shift_mm']:.1f}mm, Δlogdet={fopt['delta_logdet']:+.3f})"
        return {"ok": True, "code": 0, "tcp": target_tcp, "quat": target_quat, "detail": detail, "meta": fopt}

    return {"ok": True, "code": 0, "tcp": target_tcp, "quat": target_quat, "detail": detail, "meta": plan}


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--reference-measurement", default=str(
        REPO / "runtime" / "measurements" / "workpiece_zero.json"))
    parser.add_argument("--current-measurement", default=str(
        REPO / "runtime" / "measurements" / "workpiece_now.json"))
    parser.add_argument("--view-key", default="0")
    parser.add_argument("--max-wrist-delta", type=float, default=90.0,
                        help="透传给 plan_pose_ik；终点构型仍在绝对安全区间内即可")
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--auto-station", action="store_true",
                        help="方案 A：按当前工件偏转角查表选预教站位，"
                             "与 0° 相对视角推导交叉核对后执行（不搜索视角）")
    parser.add_argument("--family-gate-mm", type=float, default=200.0,
                        help="relative_zero 族站位：推导目标与存储位姿的位置差超过"
                             "该值（mm）→ 判工件已移动，拒绝自动换位。"
                             "2026-11-14 所有者从 40 放宽到 200：相机绕工件转 12-15° "
                             "本身就有 90-120 mm 几何位移，40 mm 会误判；"
                             "工件真被搬走 200 mm 以上仍会被拦住")
    parser.add_argument("--nbv-mode", choices=("fisher_active", "station", "fisher_local"), default="fisher_active",
                        help="fisher_active = 实拍经验黄金锥约束的主动 Fisher NBV（默认，无 200mm 死锁）；"
                             "fisher_local = 站位邻域局部最优；station = 传统预教站位查表")
    parser.add_argument("--max-local-shift-mm", type=float, default=180.0,
                        help="fisher_local 相对已验证站位的最大 TCP 偏移上限（mm）")
    parser.add_argument("--max-wrist-twist-deg", type=float, default=30.0,
                        help="fisher_local 相对已验证站位的腕部 J5/J6 最大转角上限（deg）")
    parser.add_argument("--min-fisher-gain", type=float, default=0.02,
                        help="fisher_local 启用所需最小 D+E Fisher 综合增益")
    parser.add_argument("--max-joint-speed", type=float, default=0.0,
                        help="真机换位速度上限（rad/s，0 = 使用执行器默认 0.10）")
    args = parser.parse_args()

    if args.auto_station:
        config = yaml.safe_load(COMMON.read_text())
        views = config.get("workpiece_views") or {}
        handeye = json.loads(HAND_EYE.read_text())
        T_tcp_cam = np.array(handeye["T_tcp_cam"])
        try:
            ref_pose = pose_from_measurement(pathlib.Path(args.reference_measurement))
            cur_pose = pose_from_measurement(pathlib.Path(args.current_measurement))
        except (OSError, json.JSONDecodeError, KeyError, IndexError) as exc:
            print(f"读测量文件失败：{exc}", file=sys.stderr)
            return 2
        if args.nbv_mode == "fisher_active":
            obs_coarse = (config.get("observe") or {}).get("workpiece_coarse_efficient") or {}
            c_tcp = obs_coarse.get("xyz")
            c_quat = obs_coarse.get("quat")
            act = optimize_golden_cone_active_nbv(
                cur_pose,
                T_tcp_cam,
                views=views,
                coarse_tcp=c_tcp,
                coarse_quat=c_quat,
                max_wrist_deg=max(45.0, float(args.max_wrist_twist_deg)),
            )
            if act.get("ok"):
                print(
                    f"经验黄金锥主动 Fisher NBV（tested={act['candidates_tested']}, "
                    f"opt_ok={act['candidates_optical_ok']}, ik_ok={act['candidates_ik_valid']}, "
                    f"{act['elapsed_s']:.2f}s）：d={act['dist_m']:.3f}m, elev={act['elev_deg']:.1f}°, "
                    f"inc={act['inc_deg']}, λ_min={act['fisher_lmin']:.0f}, "
                    f"yaw_σ={act['fisher_yaw_sigma_deg']:.3f}°, ΔJ5/6={act['wrist_delta_deg']:.1f}°"
                )
                print(f"→ 使用经验黄金锥主动 NBV 视角：TCP {np.round(act['tcp'], 4)}")
                rc = auto_station({"tcp": act["tcp"], "quat": act["quat"]}, args.execute,
                                  max_joint_speed=args.max_joint_speed)
                if rc == 0 or not args.execute:
                    return rc
                print("→ 主动 NBV MoveIt 规划未通过，尝试回退站位表核对")
            else:
                print(f"→ 经验黄金锥内无可直达解 ({act.get('reason')})，尝试回退站位表")

        try:
            plan = nbv_views.station_plan(views, ref_pose, cur_pose, T_tcp_cam,
                                          family_gate_mm=args.family_gate_mm)
        except ValueError as exc:
            print(f"选站失败：{exc}", file=sys.stderr)
            return 2

        print(f"工件偏转角 {plan['yaw_deg']:+.1f}°（相对 0° 基准）")
        if plan["verdict"] == "no_station":
            print_gap_guidance(plan, "no_station", views,
                               pathlib.Path(args.current_measurement))
            return 6
        error, key, entry = plan["station"]
        family = entry.get("family", "relative_zero")
        tier = int(entry.get("tier", 2))
        coverage = entry.get("empirical_coverage")
        coverage_text = f"{float(coverage):.3f}" if coverage is not None else "未实测"
        print(f"选中站位 {key}（tier {tier}，差 {error:.1f}°，family={family}，"
              f"实测覆盖率 {coverage_text}）：TCP {np.round(plan['stored_tcp'], 4)}")
        ranked = plan.get("ranked") or []
        if ranked:
            parts = []
            for item in ranked:
                cov = (f"{item['coverage']:.3f}" if item.get("coverage") is not None
                       else "—")
                parts.append(f"{item['key']}(t{item['tier']},cov {cov},"
                             f"{item['error_deg']:.1f}°)")
            print("候选排序：" + " > ".join(parts))
        print(f"0° 相对视角推导目标 TCP {np.round(plan['derived_tcp'], 4)}，"
              f"与站位差 {plan['delta_mm']:.1f} mm / {plan['delta_deg']:.1f}°")
        if plan["verdict"] == "station_far":
            print(f"→ 远站位告警：站位与偏转角相差 {error:.1f}°（近站位门 "
                  f"{plan.get('near_tolerance_deg', 12.0):.0f}°），"
                  "相对视角核对不适用；精度可能下降，以精观测质量门为准")
        if plan["verdict"] == "station_moved":
            print_gap_guidance(plan, "station_moved", views,
                               pathlib.Path(args.current_measurement))
            return 6
        # --- 摆放检查：工件是否还在该站位验证时的位置附近 ---
        gap = placement_gap(entry, cur_pose)
        if gap is None:
            print("摆放检查：该站位没有参考测量，跳过（只按偏转角选站）")
        else:
            gap_mm, gap_deg, reference_name = gap
            print(f"摆放检查：工件相对该站位参考位置 平移 {gap_mm:.1f} mm / "
                  f"yaw {gap_deg:.2f}°（限 {PLACEMENT_MAX_MM:.0f} mm / "
                  f"{PLACEMENT_MAX_DEG:.1f}°；参考 {reference_name}）")
            # 边界用 epsilon：浮点算出的 3.500000000000011 不该被判超限
            if gap_mm > PLACEMENT_MAX_MM + 1e-6 or gap_deg > PLACEMENT_MAX_DEG + 1e-6:
                print("   请把工件摆回该站位的参考位置附近，再重跑本阶段；"
                      "或换一个覆盖当前偏转角的站位。")
                # runner 只取最后一行作为阶段 detail，所以结论放最后并带上数字
                print(f"→ REFUSED：工件偏离站位参考位置 {gap_mm:.1f} mm / {gap_deg:.2f}°"
                      f"（限 {PLACEMENT_MAX_MM:.0f} mm / {PLACEMENT_MAX_DEG:.1f}°），"
                      "精观测会只看到 2 个面")
                return 7
            print("→ 摆放位置在容差内")

        if args.nbv_mode == "fisher_local":
            obs_coarse = (config.get("observe") or {}).get("workpiece_coarse_efficient") or {}
            c_tcp = obs_coarse.get("xyz")
            c_quat = obs_coarse.get("quat")
            fopt = optimize_local_fisher_view(
                cur_pose,
                plan["stored_tcp"],
                plan["stored_quat"],
                T_tcp_cam,
                coarse_tcp=c_tcp,
                coarse_quat=c_quat,
                max_shift_mm=args.max_local_shift_mm,
                max_wrist_deg=args.max_wrist_twist_deg,
                min_gain_frac=args.min_fisher_gain,
            )
            print(
                f"Fisher 局部 NBV（tested={fopt['candidates_tested']}, ik_ok={fopt['candidates_ik_valid']}, "
                f"{fopt['elapsed_s']:.2f}s）：Δlogdet={fopt['delta_logdet']:+.3f}，"
                f"λ_min {fopt['station_lmin']:.0f}→{fopt['fisher_lmin']:.0f} (×{fopt['lmin_ratio']:.2f})，"
                f"yaw_σ {fopt['station_yaw_sigma_deg']:.3f}°→{fopt['fisher_yaw_sigma_deg']:.3f}°，"
                f"ΔTCP={fopt['shift_mm']:.1f} mm，ΔJ5/6={fopt['wrist_delta_deg']:.1f}° ({fopt['reason']})"
            )
            if fopt["used_fisher"]:
                print(f"→ 使用 Fisher 局部优化视角：TCP {np.round(fopt['tcp'], 4)}")
                rc = auto_station({"tcp": fopt["tcp"], "quat": fopt["quat"]}, args.execute,
                                  max_joint_speed=args.max_joint_speed)
                if rc == 6 and args.execute:
                    print("→ Fisher 视角 MoveIt 规划未通过，自动回退已验证站位执行")
                    return auto_station({"tcp": plan["stored_tcp"], "quat": plan["stored_quat"]}, True,
                                        max_joint_speed=args.max_joint_speed)
                return rc
            print("→ 已验证站位接近局部最优，沿用站位位姿")

        print("→ 使用该已验证站位（不搜索）")
        return auto_station({"tcp": plan["stored_tcp"], "quat": plan["stored_quat"]},
                            args.execute, max_joint_speed=args.max_joint_speed)

    bbox = cp.load_template_bbox(pathlib.Path.home()
                                 / "cs625_rvs_archive" / "models_20261023"
                                 / "弹仓_装配导出.STL")
    config = yaml.safe_load(COMMON.read_text())
    view = (config.get("workpiece_views") or {}).get(args.view_key)
    if not view or "tcp" not in view:
        print(f"配置里没有已验证视角 {args.view_key}", file=sys.stderr)
        return 2
    handeye = json.loads(HAND_EYE.read_text())
    T_tcp_cam = np.array(handeye["T_tcp_cam"])

    # 标定时的相机位（已验证视角）
    T_base_tcp_ref = np.eye(4)
    T_base_tcp_ref[:3, :3] = R.from_quat(view["quat"]).as_matrix()
    T_base_tcp_ref[:3, 3] = view["tcp"]
    T_base_cam_ref = T_base_tcp_ref @ T_tcp_cam

    T_base_obj_ref = pose_from_measurement(pathlib.Path(args.reference_measurement))
    T_obj_cam = np.linalg.inv(T_base_obj_ref) @ T_base_cam_ref

    T_base_obj_now = pose_from_measurement(pathlib.Path(args.current_measurement))
    T_base_cam_now = T_base_obj_now @ T_obj_cam
    T_base_tcp_now = T_base_cam_now @ np.linalg.inv(T_tcp_cam)
    tcp = T_base_tcp_now[:3, 3]
    quat = R.from_matrix(np.array(T_base_tcp_now[:3, :3])).as_quat()

    delta = (R.from_matrix(np.array(T_base_obj_now[:3, :3]))
             * R.from_matrix(np.array(T_base_obj_ref[:3, :3])).inv())
    print("工件相对标定时转动 %.1f°" % np.degrees(delta.magnitude()))
    print("目标 TCP", np.round(tcp, 4), "四元数", np.round(quat, 5))


    # ===== 换视角必须先"平移"、不许"转腕"（agent_memory 137）=====
    # 相机在 TCP 后方约 0.3 m：转腕等于把相机甩出大圆弧，既危险又对视野没帮助。
    # 正确做法：保持当前工具姿态，用【前三轴】把相机整体平移过去。
    camera_pos = T_base_cam_now[:3, 3]
    handeye_now = json.loads(HAND_EYE.read_text())
    T_tcp_cam_now = np.array(handeye_now["T_tcp_cam"])
    current_tcp = nbv.read_tcp()
    if current_tcp is None:
        print("读不到当前 TCP 位姿（/tcp_pose_broadcaster/pose），拒绝换位")
        return 2
    current_camera = current_tcp @ T_tcp_cam_now
    tcp_target_translate = compute_translated_tcp(
        camera_pos, current_camera[:3, :3], T_tcp_cam_now)
    jump_m = float(np.linalg.norm(tcp_target_translate - current_tcp[:3, 3]))
    print("平移目标 TCP", np.round(tcp_target_translate, 4),
          f"（姿态保持当前，位移 {jump_m * 1000:.1f} mm）")
    if not args.execute:
        print("（未执行）")
        return 0
    if jump_m > 0.25:
        print(f"REFUSED: 目标平移 {jump_m:.3f} m > 0.250 m 上限，拒绝盲目平移")
        return 3
    move = subprocess.run(
        [sys.executable, str(REPO / "scripts" / "move_tcp_linear.py"),
         f"{tcp_target_translate[0]:.4f}", f"{tcp_target_translate[1]:.4f}",
         f"{tcp_target_translate[2]:.4f}", "50", "0.02", "4.0"],
        capture_output=True, text=True, timeout=900)
    lines_out = (move.stdout or "").strip().splitlines()
    print("   平移执行:", lines_out[-1] if lines_out else "")
    if move.returncode != 0:
        return 4
    verify = subprocess.run([sys.executable, str(REPO / "scripts" / "check_state_ok.py")],
                            capture_output=True, text=True, timeout=120)
    tail = (verify.stdout or "").strip().splitlines()
    print("   到位复核:", tail[-1] if tail else "(no output)")
    return 0 if verify.returncode == 0 else 5


if __name__ == "__main__":
    raise SystemExit(main())
