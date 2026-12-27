#!/usr/bin/env python3
"""STL 抓取对称性审计与单点微调标定工具（真机只读，绝不触发任何机械臂运动）。

用途：
  1. `--check-stl`（离线）：直接切片工件 STL（优先 弹仓_装配导出.STL，缺失回落 shielding_module.stl）
     与夹爪双指 STL（finger_left/right_20261205.stl），核对 config/tasks/common.yaml 中
     `grasp_in_workpiece_frame` 与双扶手严格对称中心的偏差、左右指间隙、姿态正交误差、
     L 型电机护罩净空以及与 2026-12-26 16:15:28 旧偏左抓取点的对照。
  2. `--from-live`（真机只读，绝不动臂）：读取最新工件位姿（默认 runtime/measurements/workpiece_latest.json）
     与当前实测 TCP 位姿（ROS 2 /joint_states 经单源 cs625_fk 或离线 --joints-deg / --tcp-pose），
     反算实机 T_wp_tcp = inv(T_base_wp) @ T_base_tcp 及相对 CAD 对称中心的 ΔX/ΔY/ΔZ 残差。
     残差超过 ±3.0 mm（或姿态 > 2.0°）自动拒止写回，防止误录破坏配置。
  3. `--apply`：仅在 `--from-live` 且通过安全阈值时，原子更新 common.yaml 的
     `grasp_in_workpiece_frame` 并同步重算 `grasp` / `grasp_q` / `pre_grasp`（保持单源锁定）。
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import math
import os
import pathlib
import re
import struct
import sys
import tempfile
from typing import Any

import numpy as np
import yaml
from scipy.spatial.transform import Rotation as R

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

COMMON_YAML = REPO_ROOT / "config" / "tasks" / "common.yaml"
FULL_WORKPIECE_STL = pathlib.Path.home() / "cs625_rvs_archive" / "models_20261023" / "弹仓_装配导出.STL"
FALLBACK_WORKPIECE_STL = (
    REPO_ROOT / "src" / "cs625_simulation" / "assets" / "cs625_task" / "shielding_module" / "meshes" / "shielding_module.stl"
)
FINGER_LEFT_STL = REPO_ROOT / "src" / "cs625_ap_description" / "meshes" / "tool" / "finger_left_20261205.stl"
FINGER_RIGHT_STL = REPO_ROOT / "src" / "cs625_ap_description" / "meshes" / "tool" / "finger_right_20261205.stl"
TOOL0_COL_STL = REPO_ROOT / "src" / "cs625_ap_description" / "meshes" / "tool" / "tool0_20261205_collision.stl"
DEFAULT_WP_MEAS = REPO_ROOT / "runtime" / "measurements" / "workpiece_latest.json"

CAD_SYMMETRY_TRANSLATION_M = np.array([-0.208500, 0.012464, -0.099000], dtype=float)
CAD_SYMMETRY_QUAT_XYZW = np.array([0.0, 0.0, -0.707107, 0.707107], dtype=float)
LEGACY_20261124_TRANSLATION_M = np.array([-0.206742, 0.012464, -0.096751], dtype=float)
LEGACY_20261124_QUAT_XYZW = np.array([0.004255, -0.000836, -0.705708, 0.708489], dtype=float)


def load_binary_stl_vertices(path: pathlib.Path) -> tuple[np.ndarray, int]:
    """Load all triangle vertices (N*3, 3) and triangle count from a binary STL."""
    data = pathlib.Path(path).read_bytes()
    if len(data) < 84:
        raise ValueError(f"STL 文件过短: {path}")
    n_tri = struct.unpack("<I", data[80:84])[0]
    expected = 84 + n_tri * 50
    if len(data) < expected:
        raise ValueError(f"STL 长度不匹配 ({len(data)} < {expected}): {path}")
    dt_stl = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    arr = np.frombuffer(data, dtype=dt_stl, offset=84, count=n_tri)
    verts = arr["v"].reshape(-1, 3).astype(np.float64)
    return verts, int(n_tri)


def resolve_workpiece_stl(override: str | None = None) -> pathlib.Path:
    if override:
        p = pathlib.Path(override).expanduser()
        if not p.exists():
            raise FileNotFoundError(f"指定 STL 不存在: {p}")
        return p
    if FULL_WORKPIECE_STL.exists():
        return FULL_WORKPIECE_STL
    if FALLBACK_WORKPIECE_STL.exists():
        return FALLBACK_WORKPIECE_STL
    raise FileNotFoundError("未找到 弹仓_装配导出.STL 或 shielding_module.stl")


def analyze_stl_grasp_symmetry(
    common_path: pathlib.Path = COMMON_YAML,
    stl_path: pathlib.Path | None = None,
) -> dict[str, Any]:
    """Slice real workpiece & finger STLs to audit grasp symmetry, clearances & motor-guard margin."""
    wp_stl = stl_path if stl_path is not None else resolve_workpiece_stl()
    verts, n_tri = load_binary_stl_vertices(wp_stl)

    # Pure upper handle region: Y < 5 mm, Z < 0
    uh = verts[(verts[:, 1] < 0.005) & (verts[:, 2] < 0.0)]
    if len(uh) < 20:
        raise ValueError(f"STL 扶手区顶点不足: {len(uh)}")
    left_h = uh[uh[:, 0] < -0.2085]
    right_h = uh[uh[:, 0] > -0.2085]
    left_inner_x_m = float(left_h[:, 0].max())
    right_inner_x_m = float(right_h[:, 0].min())
    inner_span_mm = (right_inner_x_m - left_inner_x_m) * 1000.0
    handle_x_mid_m = 0.5 * (left_inner_x_m + right_inner_x_m)
    handle_z_min_m = float(uh[:, 2].min())
    handle_z_max_m = float(uh[:, 2].max())
    handle_z_mid_m = 0.5 * (handle_z_min_m + handle_z_max_m)

    # Main wall front plane between handles (X in [-320, -95] mm, Z in [-170, -30] mm)
    front_plate = verts[
        (verts[:, 0] > -0.320) & (verts[:, 0] < -0.095) & (verts[:, 2] > -0.170) & (verts[:, 2] < -0.030)
    ]
    main_front_y_m = float(front_plate[:, 1].min()) if len(front_plate) else 0.033

    # Finger closed outer envelope in TCP frame (tool0 -> TCP = (-30.5, 0, +54.5) mm)
    cfg = yaml.safe_load(common_path.read_text(encoding="utf-8"))
    tcp_flange = np.asarray(cfg.get("tool_tcp_in_flange_mm", [-30.5, 0.0, 99.5]), dtype=float) / 1000.0
    tool0_to_tcp = tcp_flange - np.array([0.0, 0.0, 0.045], dtype=float)

    fl_v, _ = load_binary_stl_vertices(FINGER_LEFT_STL)
    fr_v, _ = load_binary_stl_vertices(FINGER_RIGHT_STL)
    fingers_tcp = np.vstack([fl_v, fr_v]) - tool0_to_tcp
    finger_y_min_m = float(fingers_tcp[:, 1].min())
    finger_y_max_m = float(fingers_tcp[:, 1].max())
    finger_z_min_m = float(fingers_tcp[:, 2].min())
    finger_z_max_m = float(fingers_tcp[:, 2].max())
    finger_closed_span_mm = (finger_y_max_m - finger_y_min_m) * 1000.0

    # Motor-guard front-most edge (in tool0 frame -> TCP frame):
    # tool0_20261205_collision.stl X_tool0 min = -0.050 m (motor guard faces -X_tcp = +Y_wp towards main plate)
    t0_v, _ = load_binary_stl_vertices(TOOL0_COL_STL)
    # Motor guard sits near Z_tool0 in [0.06, 0.1845] (body protruding past TCP toward front plate)
    t0_tcp = t0_v - tool0_to_tcp
    mg_x_min_tcp_m = float(t0_tcp[:, 0].min())  # most negative X_tcp => largest Y_wp!

    giw = cfg["grasp_in_workpiece_frame"]
    t_cfg = np.asarray(giw["translation"], dtype=float)
    q_cfg = np.asarray(giw["quaternion"], dtype=float)
    R_cfg = R.from_quat(q_cfg).as_matrix()

    # Transform finger vertices into workpiece frame under current common.yaml grasp
    fingers_wp = (fingers_tcp @ R_cfg.T) + t_cfg
    finger_wp_x_min_m = float(fingers_wp[:, 0].min())
    finger_wp_x_max_m = float(fingers_wp[:, 0].max())
    finger_wp_z_min_m = float(fingers_wp[:, 2].min())
    finger_wp_z_max_m = float(fingers_wp[:, 2].max())

    left_clearance_mm = (finger_wp_x_min_m - left_inner_x_m) * 1000.0
    right_clearance_mm = (right_inner_x_m - finger_wp_x_max_m) * 1000.0

    # Legacy 161528 comparison
    R_old = R.from_quat(LEGACY_20261124_QUAT_XYZW).as_matrix()
    fingers_wp_old = (fingers_tcp @ R_old.T) + LEGACY_20261124_TRANSLATION_M
    old_left_clr_mm = (float(fingers_wp_old[:, 0].min()) - left_inner_x_m) * 1000.0
    old_right_clr_mm = (right_inner_x_m - float(fingers_wp_old[:, 0].max())) * 1000.0

    # Orientation error vs exact orthogonal zero-tilt Rz(-90 deg)
    rot_err_deg = float(np.degrees((R.from_quat(CAD_SYMMETRY_QUAT_XYZW).inv() * R.from_quat(q_cfg)).magnitude()))

    # Motor-guard clearance vs workpiece front plate (Y = main_front_y_m) at backoff +10 mm and final backoff
    am = cfg.get("approach_motion", {})
    backoff_m = float(am.get("motor_guard_backoff_tool_x_m", 0.010))
    final_backoff_m = float(am.get("grasp_final_backoff_tool_x_m", 0.0))
    # Under tool +X -> wp -Y, shifting TCP by +dx along tool +X moves motor guard to:
    # p_wp = t_cfg + R_cfg @ (pt_tcp + [dx, 0, 0])
    mg_pts_tcp = t0_tcp[t0_tcp[:, 2] > 0.005]  # body below/around TCP plane facing workpiece
    mg_y_at_backoff_m = float(((mg_pts_tcp + np.array([backoff_m, 0.0, 0.0])) @ R_cfg.T + t_cfg)[:, 1].max())
    mg_y_at_final_m = float(((mg_pts_tcp + np.array([final_backoff_m, 0.0, 0.0])) @ R_cfg.T + t_cfg)[:, 1].max())
    mg_clr_backoff_mm = (main_front_y_m - mg_y_at_backoff_m) * 1000.0
    mg_clr_final_mm = (main_front_y_m - mg_y_at_final_m) * 1000.0

    # Also evaluate against main wall Y=41.0 mm (upper recessed panel) and inner bracket Y=main_front_y_m
    wp_tcp = (verts - t_cfg) @ R_cfg
    wp_bbox_tcp_min = [round(float(v), 6) for v in wp_tcp.min(0)]
    wp_bbox_tcp_max = [round(float(v), 6) for v in wp_tcp.max(0)]

    return {
        "stl_path": str(wp_stl),
        "stl_triangles": n_tri,
        "handle_left_inner_x_mm": round(left_inner_x_m * 1000.0, 4),
        "handle_right_inner_x_mm": round(right_inner_x_m * 1000.0, 4),
        "handle_inner_span_mm": round(inner_span_mm, 4),
        "handle_x_mid_mm": round(handle_x_mid_m * 1000.0, 4),
        "handle_z_range_mm": [round(handle_z_min_m * 1000.0, 3), round(handle_z_max_m * 1000.0, 3)],
        "handle_z_mid_mm": round(handle_z_mid_m * 1000.0, 4),
        "main_front_y_mm": round(main_front_y_m * 1000.0, 3),
        "finger_closed_span_mm": round(finger_closed_span_mm, 4),
        "finger_tcp_z_range_mm": [round(finger_z_min_m * 1000.0, 3), round(finger_z_max_m * 1000.0, 3)],
        "config_source": giw.get("source", ""),
        "config_translation_mm": [round(float(v) * 1000.0, 4) for v in t_cfg],
        "config_quaternion_xyzw": [round(float(v), 6) for v in q_cfg],
        "offset_vs_stl_center_mm": {
            "dx": round((t_cfg[0] - handle_x_mid_m) * 1000.0, 4),
            "dz": round((t_cfg[2] - handle_z_mid_m) * 1000.0, 4),
        },
        "orthogonality_err_deg": round(rot_err_deg, 5),
        "finger_clearance_mm": {
            "left": round(left_clearance_mm, 4),
            "right": round(right_clearance_mm, 4),
            "asymmetry": round(abs(left_clearance_mm - right_clearance_mm), 4),
            "finger_wp_z_range_mm": [round(finger_wp_z_min_m * 1000.0, 3), round(finger_wp_z_max_m * 1000.0, 3)],
        },
        "legacy_161528_comparison_mm": {
            "old_left_clearance": round(old_left_clr_mm, 4),
            "old_right_clearance": round(old_right_clr_mm, 4),
            "old_x_bias": round((LEGACY_20261124_TRANSLATION_M[0] - handle_x_mid_m) * 1000.0, 4),
            "old_z_bias": round((LEGACY_20261124_TRANSLATION_M[2] - handle_z_mid_m) * 1000.0, 4),
        },
        "motor_guard_clearance_mm": {
            "mg_x_min_tcp_mm": round(mg_x_min_tcp_m * 1000.0, 3),
            "final_backoff_mm": round(final_backoff_m * 1000.0, 3),
            "at_backoff_10mm": round(mg_clr_backoff_mm, 3),
            "at_final": round(mg_clr_final_mm, 3),
            "at_final_1_5mm": round(mg_clr_final_mm, 3),
        },
        "carried_wp_bbox_tcp_m": {
            "min": wp_bbox_tcp_min,
            "max": wp_bbox_tcp_max,
        },
    }


def _pose_to_mat(xyz: np.ndarray, quat_xyzw: np.ndarray) -> np.ndarray:
    T = np.eye(4, dtype=float)
    T[:3, :3] = R.from_quat(quat_xyzw).as_matrix()
    T[:3, 3] = xyz
    return T


def load_workpiece_pose_json(path: pathlib.Path) -> tuple[np.ndarray, np.ndarray]:
    """Read T_base_wp from runtime/measurements/workpiece_latest.json (supports multiple schema keys)."""
    raw = json.loads(path.read_text(encoding="utf-8"))
    if "pose" in raw and isinstance(raw["pose"], dict):
        p = raw["pose"]
        xyz = np.asarray(p.get("xyz") or p.get("position") or p.get("translation"), dtype=float)
        quat = np.asarray(p.get("quat") or p.get("quaternion") or p.get("orientation"), dtype=float)
        return xyz, quat
    if "T_base_obj_t" in raw and "T_base_obj_q_xyzw" in raw:
        return np.asarray(raw["T_base_obj_t"], dtype=float), np.asarray(raw["T_base_obj_q_xyzw"], dtype=float)
    if "xyz" in raw and ("quat" in raw or "quaternion" in raw):
        return np.asarray(raw["xyz"], dtype=float), np.asarray(raw.get("quat") or raw.get("quaternion"), dtype=float)
    if "translation" in raw and "quaternion" in raw:
        return np.asarray(raw["translation"], dtype=float), np.asarray(raw["quaternion"], dtype=float)
    raise ValueError(f"无法从测量文件解析工件位姿: {path}")


def read_live_tcp_from_ros(timeout_sec: float = 4.0) -> tuple[np.ndarray, np.ndarray, list[float]]:
    """Read-only ROS 2 subscriber for /joint_states -> exact cs625_fk(q). Never commands arm motion."""
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from real_roller_admittance_insert import JOINTS, cs625_fk

    rclpy.init(args=None)
    node = Node("calibrate_grasp_trim_readonly")
    got: dict[str, Any] = {}

    def _cb(msg: JointState) -> None:
        if got:
            return
        name_to_pos = dict(zip(msg.name, msg.position))
        if all(j in name_to_pos for j in JOINTS):
            got["q"] = [float(name_to_pos[j]) for j in JOINTS]

    sub = node.create_subscription(JointState, "/joint_states", _cb, 10)
    try:
        deadline = dt.datetime.now().timestamp() + float(timeout_sec)
        while not got and dt.datetime.now().timestamp() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_subscription(sub)
        node.destroy_node()
        rclpy.shutdown()

    if "q" not in got:
        raise RuntimeError(f"在 {timeout_sec:.1f}s 内未收到完整的 6 轴 /joint_states")
    q_rad = np.asarray(got["q"], dtype=float)
    T_tcp = cs625_fk(q_rad)["T_tcp"]
    q_deg = [round(math.degrees(v), 4) for v in q_rad]
    return T_tcp[:3, 3].copy(), R.from_matrix(T_tcp[:3, :3]).as_quat(), q_deg


def compute_live_trim(
    wp_xyz: np.ndarray,
    wp_quat_xyzw: np.ndarray,
    tcp_xyz: np.ndarray,
    tcp_quat_xyzw: np.ndarray,
    *,
    max_trim_mm: float = 3.0,
    max_rot_deg: float = 2.0,
) -> dict[str, Any]:
    """Compute T_wp_tcp = inv(T_base_wp) @ T_base_tcp and validate residual against CAD symmetry center."""
    T_base_wp = _pose_to_mat(wp_xyz, wp_quat_xyzw)
    T_base_tcp = _pose_to_mat(tcp_xyz, tcp_quat_xyzw)
    T_wp_tcp = np.linalg.inv(T_base_wp) @ T_base_tcp
    t_live = T_wp_tcp[:3, 3]
    q_live = R.from_matrix(T_wp_tcp[:3, :3]).as_quat()
    # Keep canonical w >= 0 sign for consistency with CAD_SYMMETRY_QUAT_XYZW
    if q_live[3] < 0:
        q_live = -q_live

    delta_mm = (t_live - CAD_SYMMETRY_TRANSLATION_M) * 1000.0
    max_abs_delta_mm = float(np.max(np.abs(delta_mm)))
    rot_err_deg = float(np.degrees((R.from_quat(CAD_SYMMETRY_QUAT_XYZW).inv() * R.from_quat(q_live)).magnitude()))
    within_limits = (max_abs_delta_mm <= float(max_trim_mm)) and (rot_err_deg <= float(max_rot_deg))
    reason = ""
    if max_abs_delta_mm > float(max_trim_mm):
        reason = f"平移残差超限 ({max_abs_delta_mm:.3f} mm > {max_trim_mm:.1f} mm)，拒绝写回（防误录）"
    elif rot_err_deg > float(max_rot_deg):
        reason = f"姿态残差超限 ({rot_err_deg:.3f}° > {max_rot_deg:.1f}°)，拒绝写回（防误录）"

    return {
        "live_translation_m": [round(float(v), 6) for v in t_live],
        "live_quaternion_xyzw": [round(float(v), 6) for v in q_live],
        "cad_symmetry_translation_m": [round(float(v), 6) for v in CAD_SYMMETRY_TRANSLATION_M],
        "delta_vs_cad_mm": {
            "dx": round(float(delta_mm[0]), 4),
            "dy": round(float(delta_mm[1]), 4),
            "dz": round(float(delta_mm[2]), 4),
            "max_abs": round(max_abs_delta_mm, 4),
        },
        "rot_err_vs_cad_deg": round(rot_err_deg, 4),
        "max_trim_mm": float(max_trim_mm),
        "max_rot_deg": float(max_rot_deg),
        "accepted": within_limits,
        "reason": reason,
    }


def apply_grasp_trim_atomic(
    common_path: pathlib.Path,
    new_translation_m: list[float],
    new_quaternion_xyzw: list[float],
    *,
    source_tag: str = "live_trim_verified_20261226",
    joints_deg: list[float] | None = None,
) -> dict[str, Any]:
    """Atomically update grasp_in_workpiece_frame + derived grasp/grasp_q/pre_grasp in common.yaml."""
    text = common_path.read_text(encoding="utf-8")
    cfg = yaml.safe_load(text)
    wp = cfg["workpiece_reference"]
    R_wp = R.from_quat(np.asarray(wp["quat"], dtype=float))
    t_new = np.asarray(new_translation_m, dtype=float)
    q_new = np.asarray(new_quaternion_xyzw, dtype=float)
    q_new = q_new / float(np.linalg.norm(q_new))

    derived_grasp = R_wp.apply(t_new) + np.asarray(wp["xyz"], dtype=float)
    derived_pre_grasp = derived_grasp + np.array([0.0, -0.010, 0.150], dtype=float)
    derived_grasp_q = (R_wp * R.from_quat(q_new)).as_quat()

    def _fmt_block(key: str, vals: list[float]) -> str:
        return f"{key}:\n" + "\n".join(f"- {v:.6f}" for v in vals)

    # Update top-level pre_grasp, grasp, grasp_q while preserving all comments
    updated = re.sub(
        r"^pre_grasp:\n(?:- [^\n]+\n){3}",
        _fmt_block("pre_grasp", derived_pre_grasp.tolist()) + "\n",
        text,
        count=1,
        flags=re.MULTILINE,
    )
    updated = re.sub(
        r"^grasp:\n(?:- [^\n]+\n){3}",
        _fmt_block("grasp", derived_grasp.tolist()) + "\n",
        updated,
        count=1,
        flags=re.MULTILINE,
    )
    updated = re.sub(
        r"^grasp_q:\n(?:- [^\n]+\n){4}",
        _fmt_block("grasp_q", derived_grasp_q.tolist()) + "\n",
        updated,
        count=1,
        flags=re.MULTILINE,
    )

    now_iso = dt.datetime.now().strftime("%Y-%m-%dT%H:%M")
    t_str = "[" + ", ".join(f"{float(v):.6f}" for v in t_new) + "]"
    q_str = "[" + ", ".join(f"{float(v):.6f}" for v in q_new) + "]"

    # Update fields inside grasp_in_workpiece_frame block
    m_giw = re.search(r"(^grasp_in_workpiece_frame:\n(?:(?:  .*|\s*)\n)*)", updated, flags=re.MULTILINE)
    if not m_giw:
        raise RuntimeError(f"在 {common_path} 中未找到 grasp_in_workpiece_frame 配置段")
    block = m_giw.group(1)
    if re.search(r"^  source:", block, flags=re.MULTILINE):
        block = re.sub(r"^  source:.*$", f'  source: "{source_tag}"', block, count=1, flags=re.MULTILINE)
    else:
        block = re.sub(
            r"^  translation:",
            f'  source: "{source_tag}"\n  translation:',
            block,
            count=1,
            flags=re.MULTILINE,
        )
    block = re.sub(r"^  translation:.*$", f"  translation: {t_str}", block, count=1, flags=re.MULTILINE)
    block = re.sub(r"^  quaternion:.*$", f"  quaternion: {q_str}", block, count=1, flags=re.MULTILINE)
    block = re.sub(r"^  recorded_at:.*$", f'  recorded_at: "{now_iso}"', block, count=1, flags=re.MULTILINE)
    if joints_deg is not None and len(joints_deg) == 6:
        j_str = "[" + ", ".join(f"{float(v):.4f}" for v in joints_deg) + "]"
        block = re.sub(
            r"^  joints_deg_at_verification:.*$",
            f"  joints_deg_at_verification: {j_str}",
            block,
            count=1,
            flags=re.MULTILINE,
        )
    updated = updated[: m_giw.start(1)] + block + updated[m_giw.end(1) :]

    # Verify round-trip parse before atomic swap
    parsed = yaml.safe_load(updated)
    assert np.allclose(parsed["grasp"], derived_grasp, atol=2e-6)
    assert np.allclose(parsed["pre_grasp"], derived_pre_grasp, atol=2e-6)

    fd, tmp_name = tempfile.mkstemp(prefix=".common_yaml_trim_", dir=str(common_path.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            fh.write(updated)
        os.replace(tmp_name, common_path)
    except Exception:
        if os.path.exists(tmp_name):
            os.unlink(tmp_name)
        raise

    return {
        "common_yaml": str(common_path),
        "grasp": [round(float(v), 6) for v in derived_grasp],
        "pre_grasp": [round(float(v), 6) for v in derived_pre_grasp],
        "grasp_q": [round(float(v), 6) for v in derived_grasp_q],
        "translation": [round(float(v), 6) for v in t_new],
        "quaternion": [round(float(v), 6) for v in q_new],
        "recorded_at": now_iso,
    }


def _print_stl_report(rep: dict[str, Any]) -> None:
    print("=== STL 双扶手对称抓取审计 ===")
    print(f"STL 文件      : {rep['stl_path']} ({rep['stl_triangles']} tris)")
    print(
        f"双扶手内壁    : 左 X={rep['handle_left_inner_x_mm']:.3f} mm | 右 X={rep['handle_right_inner_x_mm']:.3f} mm "
        f"| 内跨={rep['handle_inner_span_mm']:.3f} mm"
    )
    print(
        f"STL 对称中心  : X_mid={rep['handle_x_mid_mm']:.3f} mm | Z_mid={rep['handle_z_mid_mm']:.3f} mm "
        f"(扶手 Z={rep['handle_z_range_mm']} mm)"
    )
    print(
        f"夹爪闭合外跨  : {rep['finger_closed_span_mm']:.3f} mm | 指高(TCP)={rep['finger_tcp_z_range_mm']} mm"
    )
    print(
        f"当前配置      : source={rep['config_source'] or '<unset>'} | t={rep['config_translation_mm']} mm "
        f"| 相对 STL 中心偏差 dx={rep['offset_vs_stl_center_mm']['dx']:+.3f} mm, "
        f"dz={rep['offset_vs_stl_center_mm']['dz']:+.3f} mm | 正交误差={rep['orthogonality_err_deg']:.4f}°"
    )
    fc = rep["finger_clearance_mm"]
    print(
        f"当前双侧间隙  : -X壁(右指)={fc['left']:.3f} mm | +X壁(左指)={fc['right']:.3f} mm "
        f"(不对称度={fc['asymmetry']:.3f} mm) | 指在工件 Z={fc['finger_wp_z_range_mm']} mm"
    )
    leg = rep["legacy_161528_comparison_mm"]
    print(
        f"161528 旧对照 : -X壁(右指)={leg['old_left_clearance']:.3f} mm | +X壁(左指)={leg['old_right_clearance']:.3f} mm "
        f"(旧偏移 {leg['old_x_bias']:+.3f} mm + 0.55° 歪斜致 +Y_tcp 左指干涉，引发 Fy=-31 N 刮擦)"
    )
    mg = rep["motor_guard_clearance_mm"]
    fb_mm = float(mg.get("final_backoff_mm", 0.0))
    print(
        f"电机护罩净空  : L 型 +10.0 mm 竖降净空={mg['at_backoff_10mm']:+.2f} mm "
        f"| +{fb_mm:.1f} mm 最终抓位净空={mg['at_final']:+.2f} mm (相对主壁前凸面 Y={rep['main_front_y_mm']:.1f} mm)"
    )


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="STL 抓取对称性审计与真机只读单点微调标定工具")
    ap.add_argument("--check-stl", action="store_true", help="离线切片 STL 核对双扶手对称中心与间隙")
    ap.add_argument("--from-live", action="store_true", help="只读当前真机 TCP 与工件位姿，反算微调残差（绝不动臂）")
    ap.add_argument("--apply", action="store_true", help="将通过 ±3 mm 门限的微调结果原子写回 common.yaml")
    ap.add_argument("--common-yaml", default=str(COMMON_YAML), help="common.yaml 路径")
    ap.add_argument("--stl", default=None, help="指定工件 STL 路径")
    ap.add_argument("--workpiece-json", default=str(DEFAULT_WP_MEAS), help="工件测量 JSON 路径")
    ap.add_argument("--tcp-pose", default=None, help="离线指定 TCP 位姿 x,y,z,qx,qy,qz,qw（不连 ROS）")
    ap.add_argument("--joints-deg", default=None, help="离线指定 6 关节角（度，逗号分隔），经 cs625_fk 算 TCP")
    ap.add_argument("--max-trim-mm", type=float, default=3.0, help="允许写回的最大单轴微调残差（mm，默认 3.0）")
    ap.add_argument("--max-rot-deg", type=float, default=2.0, help="允许写回的最大姿态残差（deg，默认 2.0）")
    ap.add_argument("--ros-timeout", type=float, default=4.0, help="读取 /joint_states 超时（秒）")
    ap.add_argument("--json", action="store_true", help="输出 JSON 格式结果")
    args = ap.parse_args(argv)

    common_path = pathlib.Path(args.common_yaml).expanduser()
    if not args.check_stl and not args.from_live:
        args.check_stl = True

    out: dict[str, Any] = {}
    if args.check_stl:
        stl_path = resolve_workpiece_stl(args.stl)
        rep = analyze_stl_grasp_symmetry(common_path=common_path, stl_path=stl_path)
        out["stl_audit"] = rep
        if not args.json:
            _print_stl_report(rep)

    if args.from_live:
        wp_path = pathlib.Path(args.workpiece_json).expanduser()
        if not wp_path.exists():
            print(f"[ERROR] 工件测量文件不存在: {wp_path}", file=sys.stderr)
            return 2
        wp_xyz, wp_quat = load_workpiece_pose_json(wp_path)
        joints_deg: list[float] | None = None
        if args.tcp_pose:
            vals = [float(x.strip()) for x in args.tcp_pose.split(",")]
            if len(vals) != 7:
                raise ValueError("--tcp-pose 需要 7 个逗号分隔浮点数: x,y,z,qx,qy,qz,qw")
            tcp_xyz = np.asarray(vals[:3], dtype=float)
            tcp_quat = np.asarray(vals[3:], dtype=float)
        elif args.joints_deg:
            from real_roller_admittance_insert import cs625_fk

            joints_deg = [float(x.strip()) for x in args.joints_deg.split(",")]
            if len(joints_deg) != 6:
                raise ValueError("--joints-deg 需要 6 个逗号分隔角度（度）")
            T_tcp = cs625_fk(np.radians(joints_deg))["T_tcp"]
            tcp_xyz = T_tcp[:3, 3].copy()
            tcp_quat = R.from_matrix(T_tcp[:3, :3]).as_quat()
        else:
            tcp_xyz, tcp_quat, joints_deg = read_live_tcp_from_ros(timeout_sec=args.ros_timeout)

        trim = compute_live_trim(
            wp_xyz,
            wp_quat,
            tcp_xyz,
            tcp_quat,
            max_trim_mm=args.max_trim_mm,
            max_rot_deg=args.max_rot_deg,
        )
        out["live_trim"] = trim
        if not args.json:
            d = trim["delta_vs_cad_mm"]
            print("=== 真机单点微调对账（只读，未动臂） ===")
            print(f"反算 T_wp_tcp 平移 : {trim['live_translation_m']} m")
            print(f"反算 T_wp_tcp 姿态 : {trim['live_quaternion_xyzw']}")
            print(
                f"相对 CAD 对称残差  : ΔX={d['dx']:+.3f} mm, ΔY={d['dy']:+.3f} mm, ΔZ={d['dz']:+.3f} mm "
                f"(max={d['max_abs']:.3f} mm) | 姿态差={trim['rot_err_vs_cad_deg']:.3f}°"
            )
        if not trim["accepted"]:
            if not args.json:
                print(f"[REJECTED] {trim['reason']}", file=sys.stderr)
            else:
                print(json.dumps(out, ensure_ascii=False, indent=2))
            return 3
        if args.apply:
            applied = apply_grasp_trim_atomic(
                common_path,
                trim["live_translation_m"],
                trim["live_quaternion_xyzw"],
                joints_deg=joints_deg,
            )
            out["applied"] = applied
            if not args.json:
                print(f"[APPLIED] 已原子写回 {common_path}（grasp={applied['grasp']}）")
        elif not args.json:
            print("[OK] 残差在安全范围内；加 --apply 可原子写回 common.yaml。")

    if args.json:
        print(json.dumps(out, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
