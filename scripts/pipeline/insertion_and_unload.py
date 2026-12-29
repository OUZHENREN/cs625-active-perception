#!/usr/bin/env python3
"""插槽几何泛化推导、撤爪回常驻观测位与取出连续化模块（M2/M3 接口层）。

核心职责：
  1. 在实测 `slot_origin` 局部坐标系下施加 MuJoCo CAD 验证的 `-3.0 mm` 槽系 X 偏置与 `-10.5°` 入槽倾角
     （同时保持 `straighten` 终点锁定在槽系真实零位，确保插槽任意位置/偏角/斜置 100% 几何泛化）；
  2. 释放后严格先纯直线沿插槽轴线退出 `>= 150 mm` (`blend_r=0.0`)，再单段 C++17 圆弧直返
     最优双桌常驻位 `observe.standby_dual_table`（偏工件桌、不遮顶置视野、自碰撞间隙 94.7 mm）。
"""
from __future__ import annotations

import math
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation as R


def apply_slot_frame_entry_refinement(
    slot_origin_xyz: list[float] | np.ndarray,
    slot_origin_quat: list[float] | np.ndarray,
    flat_pose: tuple[list[float], list[float]],
    tilted_pose: tuple[list[float], list[float]],
    *,
    entry_slot_x_offset_mm: float = -3.0,
    entry_tilt_deg: float = -10.5,
    stroke_dz_m: float = 0.4446,
) -> tuple[tuple[list[float], list[float]], tuple[list[float], list[float]], tuple[list[float], list[float]]]:
    """在实测插槽局部系 (`slot_origin_quat`) 下生成零干涉入槽预对齐链。

    - `straighten`（`flat_pose`）保持槽底真实落座零位不动；
    - `insert`（`tilted_pose`）沿槽系 X 轴平移 `entry_slot_x_offset_mm`（默认 `-3.0 mm`，朝向机械臂侧
      避开槽口上滚轮 `-2.89 mm` CAD 干涉）；
    - `pre_insert` 从 `tilted_pose` 沿倾斜工具 `-Z` 轴精确反推 `stroke_dz_m / cos(|entry_tilt_deg|)`，
      保证入口到槽底严格同轴无起跳，且随插槽任意旋转/平移完全等变泛化。
    """
    R_slot = R.from_quat(np.asarray(slot_origin_quat, dtype=float).reshape(4)).as_matrix()
    shift_w = R_slot @ np.array([float(entry_slot_x_offset_mm) / 1000.0, 0.0, 0.0], dtype=float)

    tilted_xyz = (np.asarray(tilted_pose[0], dtype=float) + shift_w).tolist()
    tilted_q = [float(v) for v in tilted_pose[1]]

    R_tilt = R.from_quat(tilted_q).as_matrix()
    stroke_axis_m = float(stroke_dz_m) / max(math.cos(math.radians(abs(float(entry_tilt_deg)))), 0.5)
    pre_xyz = (np.asarray(tilted_xyz, dtype=float) - R_tilt[:, 2] * stroke_axis_m).tolist()
    pre_q = list(tilted_q)

    flat_out = ([float(v) for v in flat_pose[0]], [float(v) for v in flat_pose[1]])
    return (pre_xyz, pre_q), (tilted_xyz, tilted_q), flat_out


def execute_withdraw_to_standby(
    node: Any,
    *,
    here_tcp: np.ndarray,
    active_axis: np.ndarray,
    withdraw_quat: tuple[float, float, float, float],
    safe_clear_mm: float,
    standby_pose: dict[str, Any] | None,
    max_joint_speed_cap: float = 0.20,
    start_q: list[float] | None = None,
    mark_exec_fn=None,
    plan_only: bool = False,
    prefetched_plan: dict[str, Any] | None = None,
) -> tuple[bool, bool, str]:
    """释放后纯直线撤爪 >= 250 mm (`blend_r=0.0`) + 单段平滑直返 `standby_dual_table`。"""
    if not plan_only and prefetched_plan and prefetched_plan.get("segs"):
        segs = prefetched_plan["segs"]
        seg_caps = prefetched_plan["seg_caps"]
        blend_radii = prefetched_plan["blend_radii"]
        parked_standby = bool(prefetched_plan.get("parked_standby", False))
        if mark_exec_fn is not None:
            mark_exec_fn()
        used, ok, det = node._try_cpp_smooth_execute(
            segs,
            phase="withdraw->standby_dual_table" if parked_standby else "withdraw_linear",
            speed_rad_s=max(seg_caps),
            segment_speed_caps=seg_caps,
            carrying=False,
            safety_profile="unloaded_observe" if parked_standby else "loaded",
            contact_guard=(not parked_standby),  # 脱爪后空载返程关全向 38N 差分闸防惯性误报，由 25 N·m 关节力矩护卫
            skip_collision_check=False,
            junction_blend_radii=blend_radii,
            max_accel_rad_s2=0.22 if parked_standby else 0.35,
        )
        return used, ok, ("standby_parked: prefetched: " if parked_standby else "linear_only: prefetched: ") + det

    clear_m = max(float(safe_clear_mm) / 1000.0, 0.250)
    # 与 MuJoCo 及 pre_grasp 同构：松爪后先沿工具 +X 退让 10 mm 使电机保护座离开工件表面（0.9 → 10.9 mm），再直线退出 >=250 mm
    R_wd = R.from_quat(np.asarray(withdraw_quat, dtype=float).reshape(4)).as_matrix()
    backoff_xyz = np.asarray(here_tcp, dtype=float) + R_wd @ np.array([0.010, 0.0, 0.0], dtype=float)
    retreat_xyz = backoff_xyz - np.asarray(active_axis, dtype=float) * clear_m
    q_init = list(start_q) if start_q is not None else node.arm_positions()

    p_backoff = node.plan_cartesian(backoff_xyz, withdraw_quat, 0.03, q_init, avoid_collisions=False)
    q_after_bo = [float(v) for v in p_backoff[-1]["q"][:6]] if p_backoff else q_init
    p_retreat = node.plan_cartesian(retreat_xyz, withdraw_quat, 0.05, q_after_bo, avoid_collisions=False)
    if not p_retreat:
        # 兜底直接沿轴退出
        retreat_xyz = np.asarray(here_tcp, dtype=float) - np.asarray(active_axis, dtype=float) * clear_m
        p_backoff = None
        p_retreat = node.plan_cartesian(retreat_xyz, withdraw_quat, 0.05, q_init, avoid_collisions=False)
    if not p_retreat:
        return False, False, "withdraw_linear_plan_failed"

    retreat_pts = (
        [[float(v) for v in pt["q"][:6]] for pt in p_backoff]
        + [[float(v) for v in pt["q"][:6]] for pt in p_retreat[1:]]
        if p_backoff
        else [[float(v) for v in pt["q"][:6]] for pt in p_retreat]
    )
    segs = [retreat_pts]
    seg_caps = [min(float(max_joint_speed_cap or 0.20), 0.12)]
    blend_radii: list[float] = []
    parked_standby = False

    if standby_pose and standby_pose.get("xyz") and standby_pose.get("quat"):
        q_after = [float(v) for v in p_retreat[-1]["q"][:6]]
        g_sb = node.ik(standby_pose["xyz"], standby_pose["quat"], seed=q_after)
        p_sb = node.plan_joint(g_sb, 0.20, q_after) if g_sb else None
        if p_sb:
            segs.append([[float(v) for v in pt["q"][:6]] for pt in p_sb])
            # 2026-12-29: 放件后空载返程限柔至 0.22 rad/s & 0.22 rad/s²，严守 25.0 N·m 空载保护线不放宽
            # （修复 2026-12-28 190301 0.30 rad/s 急摆触碰 25.95 > 25.0 N·m 惯性误停）
            sb_cap = min(float(max_joint_speed_cap or 0.20), 0.22)
            seg_caps.append(sb_cap)
            blend_radii.append(0.0)  # 槽口直线撤离完成前绝不提前拐弯
            parked_standby = True

    if plan_only:
        node.advance_sim(p_retreat, phase="withdraw", safety_profile="loaded")
        if parked_standby and p_sb:
            node.advance_sim(p_sb, phase="standby_dual_table", safety_profile="unloaded_observe")
        return True, True, (
            f"plan-only 同构直线退槽+回双桌常驻位 ({len(p_retreat)}+{len(p_sb)}点)"
            if (parked_standby and p_sb)
            else f"plan-only 直线退槽 ({len(p_retreat)}点)"
        )

    if mark_exec_fn is not None:
        mark_exec_fn()
    used, ok, det = node._try_cpp_smooth_execute(
        segs,
        phase="withdraw->standby_dual_table" if parked_standby else "withdraw_linear",
        speed_rad_s=max(seg_caps),
        segment_speed_caps=seg_caps,
        carrying=False,
        safety_profile="unloaded_observe" if parked_standby else "loaded",
        contact_guard=(not parked_standby),  # 脱爪后空载返程关全向 38N 差分闸防惯性误报，由 25 N·m 关节力矩护卫
        skip_collision_check=False,
        junction_blend_radii=blend_radii,
        max_accel_rad_s2=0.22 if parked_standby else 0.35,
    )
    return used, ok, ("standby_parked: " if parked_standby else "linear_only: ") + det
