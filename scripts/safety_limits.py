#!/usr/bin/env python3
"""单一权威安全限位加载器（读取 config/tasks/common.yaml:safety_limits）。

避免 execute_assembly_chunks / plan_pose_ik / goto_park_pose / record_insert_poses /
plan_pose_once / force_admittance_stream 各自维护一份过期副本。
"""
from __future__ import annotations

import math
import pathlib
from typing import Any

import yaml

REPO = pathlib.Path(__file__).resolve().parents[1]
COMMON_YAML = REPO / "config" / "tasks" / "common.yaml"

JOINT_ORDER: tuple[str, ...] = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)

# 与 config/tasks/common.yaml:safety_limits 同步的 fail-closed 分层默认值（2026-12-25 定案）：
#   - loaded（带 9.85 kg 工件与默认安全档）：守住 J1-J3 及 J5 ±120°
#   - unloaded_observe（空载观测/NBV）：放宽 J5 ±150° / J4,J6 ±165°，且强制叠加 ≥20 mm 自碰撞净空检查
_FALLBACK_JOINT_LIMITS_DEG: dict[str, tuple[float, float]] = {
    "shoulder_pan_joint": (-110.0, 150.0),
    "shoulder_lift_joint": (-135.0, 15.0),
    "elbow_joint": (-160.0, -45.0),
    "wrist_1_joint": (-160.0, 160.0),
    "wrist_2_joint": (-120.0, 120.0),
    "wrist_3_joint": (-160.0, 160.0),
}
_FALLBACK_UNLOADED_OBSERVE_LIMITS_DEG: dict[str, tuple[float, float]] = {
    "shoulder_pan_joint": (-110.0, 150.0),
    "shoulder_lift_joint": (-135.0, 15.0),
    "elbow_joint": (-160.0, -45.0),
    "wrist_1_joint": (-165.0, 165.0),
    "wrist_2_joint": (-150.0, 150.0),
    "wrist_3_joint": (-165.0, 165.0),
}


def load_safety_limits(path: pathlib.Path = COMMON_YAML) -> dict[str, Any]:
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        sec = data.get("safety_limits")
        if isinstance(sec, dict):
            return sec
    except Exception:  # noqa: BLE001
        pass
    return {}


def load_joint_limits_deg(
    path: pathlib.Path = COMMON_YAML,
    *,
    profile: str = "loaded",
) -> dict[str, tuple[float, float]]:
    sec = load_safety_limits(path)
    is_unloaded = str(profile or "loaded").strip().lower() in ("unloaded", "unloaded_observe", "observe")
    key = "unloaded_observe_joint_limits_deg" if is_unloaded else "joint_limits_deg"
    raw = sec.get(key)
    out = dict(_FALLBACK_UNLOADED_OBSERVE_LIMITS_DEG if is_unloaded else _FALLBACK_JOINT_LIMITS_DEG)
    if isinstance(raw, dict):
        for j in JOINT_ORDER:
            pair = raw.get(j)
            if isinstance(pair, (list, tuple)) and len(pair) == 2:
                out[j] = (float(pair[0]), float(pair[1]))
    return out


def load_joint_limits_rad(
    path: pathlib.Path = COMMON_YAML,
    *,
    profile: str = "loaded",
) -> tuple[tuple[str, float, float], ...]:
    deg = load_joint_limits_deg(path, profile=profile)
    return tuple((j, math.radians(deg[j][0]), math.radians(deg[j][1])) for j in JOINT_ORDER)


def load_min_self_clearance_mm(path: pathlib.Path = COMMON_YAML) -> float:
    sec = load_safety_limits(path)
    try:
        return max(10.0, float(sec.get("min_self_clearance_mm", 20.0)))
    except Exception:
        return 20.0


def load_speed_limits(path: pathlib.Path = COMMON_YAML) -> tuple[float, float]:
    """Return authoritative (loaded_max_joint_speed_rad_s, unloaded_default_max_rad_s).

    Owner 2026-12-27 approved load speed tiers: unloaded default 0.30 rad/s, carried default 0.20 rad/s
    (with smooth loaded accel 0.12 rad/s²). Unload scope stays at 0.20 / 0.20 rad/s (`load_unload_speed_limit`).
    """
    sec = load_safety_limits(path)
    try:
        loaded = max(0.05, min(0.25, float(sec.get("max_joint_speed_rad_s", 0.20))))
    except Exception:
        loaded = 0.20
    try:
        unloaded = max(loaded, min(0.30, float(sec.get("hard_max_joint_speed_rad_s", 0.30))))
    except Exception:
        unloaded = 0.30
    return loaded, unloaded


def load_unload_speed_limit(path: pathlib.Path = COMMON_YAML) -> float:
    """Authoritative speed ceiling for unload scope (one tier below load: 0.20 rad/s)."""
    sec = load_safety_limits(path)
    try:
        return max(0.05, min(0.25, float(sec.get("unload_max_joint_speed_rad_s", 0.20))))
    except Exception:
        return 0.20


def load_explicit_fast_unloaded_max_rad_s(path: pathlib.Path = COMMON_YAML) -> float:
    """Explicit manual fast-unloaded ceiling (only honored on explicit owner flag/gear)."""
    sec = load_safety_limits(path)
    try:
        return max(0.20, min(0.35, float(sec.get("explicit_fast_unloaded_max_rad_s", 0.30))))
    except Exception:
        return 0.30


def load_loaded_accel_limit_rad_s2(path: pathlib.Path = COMMON_YAML) -> float:
    """Authoritative smooth acceleration ceiling when carrying the 9.85 kg workpiece."""
    sec = load_safety_limits(path)
    try:
        return max(0.10, min(0.30, float(sec.get("loaded_max_joint_accel_rad_s2", 0.20))))
    except Exception:
        return 0.20


def load_effort_limits(path: pathlib.Path = COMMON_YAML) -> tuple[float, float]:
    """Return authoritative (empty_effort_cap, workpiece_effort_cap) from common.yaml.

    Single source of truth shared by execute_assembly_chunks.py and start_real_stack.sh -> C++17 executor.
    """
    sec = load_safety_limits(path)
    try:
        empty_cap = max(15.0, min(35.0, float(sec.get("effort_cap_empty_nm", 30.0))))
    except Exception:
        empty_cap = 30.0
    try:
        loaded_cap = max(30.0, min(46.0, float(sec.get("effort_cap_workpiece_nm", 45.0))))
    except Exception:
        loaded_cap = 45.0
    return empty_cap, loaded_cap


def load_high_corridor_config(path: pathlib.Path = COMMON_YAML) -> dict[str, Any]:
    """Single authoritative high-corridor carrying parameters shared by real & MuJoCo."""
    sec = load_safety_limits(path)
    raw = sec.get("high_corridor") if isinstance(sec.get("high_corridor"), dict) else {}
    via = raw.get("via_tcp_xyz_m")
    via_xyz = [float(v) for v in via[:3]] if isinstance(via, (list, tuple)) and len(via) >= 3 else [0.76, 0.48, 0.90]
    return {
        "lift_min_tcp_z_m": float(raw.get("lift_min_tcp_z_m", 0.60)),
        "lift_min_clear_mm": float(raw.get("lift_min_clear_mm", 280.0)),
        "via_tcp_xyz_m": via_xyz,
        "obs_reroute_max_z_m": float(raw.get("obs_reroute_max_z_m", 0.98)),
        "above_pre_insert_mm": float(raw.get("above_pre_insert_mm", 80.0)),
        "loaded_transit_accel_rad_s2": float(raw.get("loaded_transit_accel_rad_s2", 0.20)),
    }


def load_counterweight_aabb_m(path: pathlib.Path = COMMON_YAML) -> list[float]:
    """Measured robot-base-table rear silver counterweight AABB [xmin,ymin,zmin,xmax,ymax,zmax] in base_link."""
    sec = load_safety_limits(path)
    raw = sec.get("counterweight_aabb_m")
    if isinstance(raw, (list, tuple)) and len(raw) == 6:
        return [float(v) for v in raw]
    return [-0.08, 0.14, 0.00, 0.34, 0.41, 0.085]


# KWR75D static gravity bending-moment guard (rated Mx/My/Mz = +-18.0 N*m).
# Calibrated downstream payload from config/tasks/common.yaml + config/real/ft_sensor_calibration.json:
#   - Empty tool downstream of KWR75: 5.897 kg, CoM_sensor = [0.0035, 0.0017, 0.0685] m
#   - Loaded (tool + 9.85 kg workpiece): 15.747 kg, CoM_sensor = [-0.0259, -0.0001, 0.2334] m
KWR75_RATED_MOMENT_NM = 18.0
KWR75_STATIC_GUARD_MAX_NM = 14.5
_KWR75_GRAVITY_M_S2 = 9.80665


def estimate_kwr75_static_moment_nm(
    tool_quat_xyzw: tuple[float, float, float, float] | list[float],
    *,
    carrying: bool = True,
    workpiece_mass_kg: float = 9.85,
) -> tuple[float, float]:
    """Return (static_moment_norm_nm, tool_tilt_from_vertical_deg) on KWR75 sensing plane."""
    import numpy as np
    from scipy.spatial.transform import Rotation as _R

    R_bt = _R.from_quat(np.asarray(tool_quat_xyzw, dtype=float)).as_matrix()
    # In tool/flange frame, tool +Z points down toward workpiece when upright (R_bt[2, 2] ~ -1)
    tilt_deg = float(math.degrees(math.acos(max(-1.0, min(1.0, abs(float(R_bt[2, 2])))))))
    m_tool = 5.897
    r_tool = np.array([0.0035, 0.0017, 0.0685], dtype=float)
    if carrying and workpiece_mass_kg > 0.0:
        # Workpiece CoM relative to KWR75 top plane (flange Z=+45 mm): [-0.0435, -0.0012, 0.3321] m
        r_wp = np.array([-0.0435, -0.0012, 0.3321], dtype=float)
        m_tot = m_tool + float(workpiece_mass_kg)
        r_com = (m_tool * r_tool + float(workpiece_mass_kg) * r_wp) / m_tot
    else:
        m_tot = m_tool
        r_com = r_tool
    g_sensor = R_bt.T @ np.array([0.0, 0.0, -m_tot * _KWR75_GRAVITY_M_S2], dtype=float)
    m_vec = np.cross(r_com, g_sensor)
    return float(np.linalg.norm(m_vec)), tilt_deg


def check_kwr75_static_moment_guard(
    tool_quat_xyzw: tuple[float, float, float, float] | list[float],
    *,
    carrying: bool = True,
    workpiece_mass_kg: float = 9.85,
    max_static_nm: float = KWR75_STATIC_GUARD_MAX_NM,
) -> tuple[bool, float, float, str]:
    """Fail-closed pre-motion KWR75 overload guard preventing >14.5 Nm static cantilever bending."""
    m_nm, tilt_deg = estimate_kwr75_static_moment_nm(
        tool_quat_xyzw, carrying=carrying, workpiece_mass_kg=workpiece_mass_kg,
    )
    ok = m_nm <= float(max_static_nm)
    msg = (
        f"KWR75 静态弯矩预估 {m_nm:.2f} N·m (倾角 {tilt_deg:.1f}°, "
        f"{'带件' if carrying else '空载'} {workpiece_mass_kg if carrying else 0.0:.2f} kg, "
        f"红线 {max_static_nm:.1f} / 额定 {KWR75_RATED_MOMENT_NM:.0f} N·m)"
    )
    return ok, round(m_nm, 2), round(tilt_deg, 1), msg
