#!/usr/bin/env python3
"""感知与主动 NBV 流程模块（顶置 60 fps 6-DOF 接管、动态 slot_fine、关节零速稳定等待）。

从 run_pick_and_place.py 抽离，消除：
  1. `R_ov @ diag(-1,-1,1)` 对 flat_xy / side_xz 倒置工件的坐标系 bug；
  2. 顶置 USB 接管粗定位后，NBV 失败（code=6 / MoveIt 无解）被吞成 ok=True 原地盲拍的漏洞；
  3. 观测到位后盲等 1.8 s / 10 s 的固定死等（改为实时 `/joint_states` 速度归零判稳）；
  4. 写死固定 `observe:slot_fine` 站位（改为调用 C++17 `solve_dynamic_slot_fine_view` 4 ms 动态优选）。
"""
from __future__ import annotations

import json
import math
import pathlib
import time
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation as R

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
WORKPIECE_CENTER_LOCAL = np.array([-0.2085, 0.0634, -0.0184], dtype=float)
WORKPIECE_TABLE_X_BOUNDS = (-0.35, 1.45)
WORKPIECE_TABLE_Y_BOUNDS = (0.35, 1.50)


def convert_overhead_pose_to_cad_template(
    ov_centre_m: list[float] | np.ndarray,
    ov_quat_xyzw: list[float] | np.ndarray,
) -> tuple[np.ndarray, list[float], list[float]]:
    """将顶置 USB 节点发布的几何中心 6-DOF 位姿转换为 CAD 模板原点位姿。

    - upright（|R[2,2]| >= 0.70）：绕工件局部 Z（竖直轴）旋转 180° 对齐 `workpiece_reference`
      的把手朝向约定（保持 `-Z_local -> +Z_world` 直立不翻转）；
    - flat_xy / side_xz（|R[2,2]| < 0.70）：保持顶置节点输出的合法物理支撑面姿态 `R_ov` 不动，
      避免对非竖立姿态右乘 `diag(-1,-1,1)` 导致工件被翻转倒置。
    """
    c_m = np.asarray(ov_centre_m, dtype=float).reshape(3)
    R_ov = R.from_quat(np.asarray(ov_quat_xyzw, dtype=float).reshape(4)).as_matrix()
    if abs(float(R_ov[2, 2])) >= 0.70:
        R_cad = R_ov @ np.diag([-1.0, -1.0, 1.0])
    else:
        R_cad = R_ov.copy()
    t_cad = (c_m - R_cad @ WORKPIECE_CENTER_LOCAL).tolist()
    q_cad = R.from_matrix(R_cad).as_quat().tolist()
    T_cad = np.eye(4, dtype=float)
    T_cad[:3, :3] = R_cad
    T_cad[:3, 3] = t_cad
    return T_cad, [float(v) for v in t_cad], [float(v) for v in q_cad]


def wait_joints_settled(
    node: Any,
    *,
    vel_thresh_rad_s: float = 0.002,
    hold_s: float = 0.25,
    max_wait_s: float = 2.0,
    min_wait_s: float = 0.15,
) -> tuple[bool, float]:
    """用 `/joint_states` 实时角速度归零判稳替代 1.8 s / 10 s 盲等。

    若节点当前 `/joint_states` 含非空 `velocity`，要求所有 6 轴 |dq| <= vel_thresh_rad_s
    连续保持 hold_s；否则用相邻采样位置差分估算角速度。返回 `(settled, elapsed_s)`。
    """
    t0 = time.monotonic()
    stable_since: float | None = None
    prev_pos: list[float] | None = None
    prev_t: float | None = None
    try:
        import rclpy
    except Exception:  # noqa: BLE001
        time.sleep(min(max_wait_s, 0.35))
        return True, round(time.monotonic() - t0, 3)

    while (time.monotonic() - t0) < float(max_wait_s):
        try:
            rclpy.spin_once(node, timeout_sec=0.04)
        except Exception:  # noqa: BLE001
            break
        now_t = time.monotonic()
        js = getattr(node, "_joints", None)
        max_vel = None
        if js is not None:
            vels = getattr(js, "velocity", None) or []
            if len(vels) >= 6:
                max_vel = max(abs(float(v)) for v in vels[:6])
            else:
                pos = [float(v) for v in (getattr(js, "position", None) or [])[:6]]
                if len(pos) >= 6:
                    if prev_pos is not None and prev_t is not None and (now_t - prev_t) > 1e-3:
                        dt = now_t - prev_t
                        max_vel = max(abs(a - b) / dt for a, b in zip(pos, prev_pos))
                    prev_pos = pos
                    prev_t = now_t
        if max_vel is not None and max_vel <= float(vel_thresh_rad_s):
            if stable_since is None:
                stable_since = now_t
            if (now_t - stable_since) >= float(hold_s) and (now_t - t0) >= float(min_wait_s):
                return True, round(now_t - t0, 3)
        else:
            stable_since = None
    return False, round(time.monotonic() - t0, 3)


def should_fail_on_nbv_skip(current_measurement_path: pathlib.Path | str) -> tuple[bool, str]:
    """判断当前粗测是否来自顶置 USB 接管（此时机械臂尚未移动至工件观测位，绝不可原地盲拍）。"""
    path = pathlib.Path(current_measurement_path)
    if not path.exists():
        return False, "no_coarse_measurement"
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        src = str(data.get("source") or "")
        if src == "overhead_usb_60fps":
            return True, "overhead_usb_60fps_requires_nbv_reposition"
    except Exception:  # noqa: BLE001
        pass
    return False, "wrist_coarse_already_in_view"


def resolve_dynamic_slot_fine_pose(
    q_current: list[float] | np.ndarray | None,
    slot_origin_xyz: list[float] | np.ndarray | None,
    slot_origin_quat: list[float] | np.ndarray | None,
    fallback_xyz: list[float] | np.ndarray,
    fallback_quat: list[float] | tuple[float, ...],
    *,
    T_tcp_cam: np.ndarray | None = None,
    force_dynamic: bool = False,
) -> tuple[np.ndarray, tuple[float, float, float, float], str]:
    """解析插槽精观测位：固定竖直插槽优先使用 12-24 实测验证的近距 common.yaml:slot_fine，
    仅当插槽发生移位 (>35 mm) 或倾斜 (>5°，如后续 30°/45°/90° 多角度工装) 或显式开启
    `force_dynamic` / `CS625_DYNAMIC_SLOT_VIEW=1` 时调用 C++17 近距动态 NBV ({0.56,0.62,0.68} m)。
    """
    import os
    import yaml

    fb_xyz = np.asarray(fallback_xyz, dtype=float).reshape(3)
    fb_q = tuple(float(v) for v in fallback_quat)
    if q_current is None or len(q_current) < 6 or slot_origin_xyz is None or slot_origin_quat is None:
        return fb_xyz, fb_q, "static_fallback(missing_inputs)"

    env_dyn = str(os.environ.get("CS625_DYNAMIC_SLOT_VIEW", "")).strip().lower() in ("1", "true", "yes")
    if not force_dynamic and not env_dyn:
        try:
            s_xyz = np.asarray(slot_origin_xyz, dtype=float).reshape(3)
            s_rot = R.from_quat(np.asarray(slot_origin_quat, dtype=float).reshape(4)).as_matrix()
            # Check whether slot is upright (<= 5 deg tilt) and near fixed bench slot_origin (<= 35 mm)
            tilt_deg = math.degrees(math.acos(float(np.clip(abs(s_rot[2, 2]), 0.0, 1.0))))
            common_p = REPO_ROOT / "config" / "tasks" / "common.yaml"
            ref_xyz = None
            if common_p.is_file():
                cm = yaml.safe_load(common_p.read_text(encoding="utf-8")) or {}
                if isinstance(cm.get("slot_origin"), list) and len(cm["slot_origin"]) == 3:
                    ref_xyz = np.asarray(cm["slot_origin"], dtype=float).reshape(3)
            disp_mm = float(np.linalg.norm(s_xyz - ref_xyz) * 1000.0) if ref_xyz is not None else 0.0
            if tilt_deg <= 5.0 and disp_mm <= 35.0:
                dist_slot_m = float(np.linalg.norm(fb_xyz - s_xyz))
                return (
                    fb_xyz,
                    fb_q,
                    f"near_fixed_slot_fine(upright_tilt={tilt_deg:.2f}deg, disp={disp_mm:.1f}mm, tcp_to_slot={dist_slot_m:.2f}m)",
                )
        except Exception:  # noqa: BLE001
            pass

    try:
        import nbv_from_reference as _nfr

        res = _nfr.solve_dynamic_slot_fine_view(
            slot_origin_xyz,
            slot_origin_quat,
            q_ref=np.asarray(q_current, dtype=float),
        )
        if res is not None and res.get("ok") and res.get("tcp") and res.get("quat"):
            return (
                np.asarray(res["tcp"], dtype=float),
                tuple(float(v) for v in res["quat"]),
                (
                    f"C++17_dynamic_slot_fine({res['elapsed_s']*1000:.1f}ms, "
                    f"dist={res.get('dist_m', 0.0):.2f}m, travel={res.get('travel_rad', 0.0):.2f}rad)"
                ),
            )
    except Exception as exc:  # noqa: BLE001
        return fb_xyz, fb_q, f"static_fallback({type(exc).__name__})"
    return fb_xyz, fb_q, "static_fallback(no_dynamic_candidate)"
