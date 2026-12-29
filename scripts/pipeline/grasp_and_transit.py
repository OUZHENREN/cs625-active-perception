#!/usr/bin/env python3
"""两锚点自由轨迹优化与防侧扫安全抓取模块（M2 核心）。

负责：
  1. 抓取前将实测立于木桌上的工件碰撞盒注入 MoveIt `/planning_scene`（`real_cell_workpiece_static`），
     并同步构造 C++17 `static_obstacles` AABB 包络传给常驻执行器；抓取附着前必先移除，杜绝手册 #96 死锁；
  2. 单条 C++17 分段限速连续 `pre_grasp → grasp`（`[0.28, 0.10, 0.045] rad/s`，段间零死停），
     高位安全入口 `Z >= max(grasp_z + 0.36, 0.625)`，保留 `-10 mm` 电机保护座垂直进入；
  3. 两锚点直接搬运：去掉 `lift(155mm) → transit → staging → pre_insert` 死板固定中间站，
     改为 `80 mm` 纯垂直离桌 (`blend_r=0.0`) + 单段最短无碰撞 C++17 样条直达 `pre_insert`
     （仅在顶置 USB 走廊报出真实动态障碍时自动拉高过道绕行点）。
"""
from __future__ import annotations

import math
import time
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation as R

# 工件 CAD 局部包围盒（m）
DEFAULT_WORKPIECE_BBOX_MIN = np.array([-0.4358, -0.0220, -0.2400], dtype=float)
DEFAULT_WORKPIECE_BBOX_MAX = np.array([0.0188, 0.1090, 0.2250], dtype=float)
STATIC_WORKPIECE_COLLISION_ID = "real_cell_workpiece_static"


def compute_workpiece_world_aabb(
    measured_pose_4x4: np.ndarray,
    *,
    bbox_min: np.ndarray = DEFAULT_WORKPIECE_BBOX_MIN,
    bbox_max: np.ndarray = DEFAULT_WORKPIECE_BBOX_MAX,
    margin_m: float = 0.018,
) -> tuple[np.ndarray, np.ndarray]:
    """将实测工件 6-DOF 位姿下的 8 角点投影到 base_link 世界系并按 margin_m 外扩，返回 (lo, hi)。"""
    T = np.asarray(measured_pose_4x4, dtype=float).reshape(4, 4)
    lo_l = np.asarray(bbox_min, dtype=float).reshape(3)
    hi_l = np.asarray(bbox_max, dtype=float).reshape(3)
    corners = np.array(
        [[x, y, z] for x in (lo_l[0], hi_l[0]) for y in (lo_l[1], hi_l[1]) for z in (lo_l[2], hi_l[2])],
        dtype=float,
    )
    world_pts = (T[:3, :3] @ corners.T).T + T[:3, 3]
    return world_pts.min(axis=0) - float(margin_m), world_pts.max(axis=0) + float(margin_m)


def build_static_workpiece_aabb_list(
    measured_pose_4x4: np.ndarray | None,
    *,
    margin_m: float = 0.015,
) -> list[list[float]]:
    """构造与 C++17 `extract_aabb_obstacles()` 严格一致的 6 元组 AABB 列表 `[[xmin,ymin,zmin,xmax,ymax,zmax]]`。"""
    if measured_pose_4x4 is None:
        return []
    lo, hi = compute_workpiece_world_aabb(measured_pose_4x4, margin_m=margin_m)
    return [[round(float(v), 4) for v in (*lo, *hi)]]


def build_static_workpiece_obstacle_dict(
    measured_pose_4x4: np.ndarray | None,
    *,
    margin_m: float = 0.015,
    name: str = STATIC_WORKPIECE_COLLISION_ID,
) -> list[list[float]]:
    """向后兼容别名：返回 C++17 `static_obstacles` 6 元组 AABB 数组格式。"""
    _ = name
    return build_static_workpiece_aabb_list(measured_pose_4x4, margin_m=margin_m)


def publish_static_workpiece_collision(
    node: Any,
    measured_pose_4x4: np.ndarray | None,
    *,
    remove: bool = False,
    bbox_min: np.ndarray = DEFAULT_WORKPIECE_BBOX_MIN,
    bbox_max: np.ndarray = DEFAULT_WORKPIECE_BBOX_MAX,
    margin_m: float = 0.012,
    frame_id: str = "world",
) -> bool:
    """向 MoveIt `/planning_scene` 动态注入或移除木桌立放工件静态碰撞体。

    - 注入时机：进入 `pre_grasp` 规划前（阻断任何从插槽侧斜扫工件的关节轨迹）；
    - 移除时机：开始垂直落入 `grasp` / 挂接 `workpiece` 之前（防止与附着工件自身重叠触发手册 #96 死锁）。
    """
    try:
        from geometry_msgs.msg import Pose
        from moveit_msgs.msg import CollisionObject, PlanningScene
        from moveit_msgs.srv import ApplyPlanningScene
        from shape_msgs.msg import SolidPrimitive
        import rclpy
    except Exception:  # noqa: BLE001
        return False

    try:
        co = CollisionObject()
        co.header.frame_id = frame_id
        co.id = STATIC_WORKPIECE_COLLISION_ID
        if remove or measured_pose_4x4 is None:
            co.operation = CollisionObject.REMOVE
        else:
            T = np.asarray(measured_pose_4x4, dtype=float).reshape(4, 4)
            lo_l = np.asarray(bbox_min, dtype=float).reshape(3)
            hi_l = np.asarray(bbox_max, dtype=float).reshape(3)
            dims = (hi_l - lo_l) + 2.0 * float(margin_m)
            center_local = 0.5 * (lo_l + hi_l)
            center_world = (T[:3, :3] @ center_local) + T[:3, 3]
            quat = R.from_matrix(T[:3, :3]).as_quat()

            box = SolidPrimitive()
            box.type = SolidPrimitive.BOX
            box.dimensions = [float(dims[0]), float(dims[1]), float(dims[2])]
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = (float(v) for v in center_world)
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = (
                float(v) for v in quat
            )
            co.primitives.append(box)
            co.primitive_poses.append(pose)
            co.operation = CollisionObject.ADD

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects.append(co)

        # 2026-12-29: Use synchronous /apply_planning_scene service so REMOVE can never be dropped
        # in-flight by FastDDS when destroying a short-lived /planning_scene publisher (root cause
        # of 2026-12-29 lift pt=0 real_cell_workpiece_static collision block).
        if hasattr(node, "create_client"):
            cli = getattr(node, "_apply_scene_cli", None)
            if cli is None:
                cli = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
                setattr(node, "_apply_scene_cli", cli)
            if cli.wait_for_service(timeout_sec=2.0):
                req = ApplyPlanningScene.Request()
                req.scene = scene
                fut = cli.call_async(req)
                rclpy.spin_until_future_complete(node, fut, timeout_sec=4.0)
                res = fut.result()
                if res is not None:
                    # On REMOVE, MoveIt returns success=False harmlessly if the object was already absent.
                    ok = bool(res.success) or bool(remove or measured_pose_4x4 is None)
                    return ok

        pub = node.create_publisher(PlanningScene, "/planning_scene", 10)
        t_wait = time.time() + 0.35
        while pub.get_subscription_count() == 0 and time.time() < t_wait:
            rclpy.spin_once(node, timeout_sec=0.02)
        pub.publish(scene)
        for _ in range(5):
            rclpy.spin_once(node, timeout_sec=0.04)
        node.destroy_publisher(pub)
        return True
    except Exception as exc:  # noqa: BLE001
        if hasattr(node, "get_logger"):
            node.get_logger().warn(f"[static_workpiece_collision] {'remove' if remove else 'add'} failed: {exc}")
        return False


def query_corridor_obstacle_z(
    node: Any,
    timeout_s: float = 0.15,
    *,
    enable_corridor_obstacle: bool | None = None,
) -> float:
    """读取顶置 USB 走廊动态障碍顶高（m）；双保险阻断 BG_TINT 或手动关闭时的假障碍。"""
    import os as _os

    if enable_corridor_obstacle is None:
        env_v = _os.environ.get("CS625_ENABLE_CORRIDOR_OBSTACLE", "1").strip().lower()
        enable_corridor_obstacle = env_v not in ("0", "false", "off", "no")
    if not enable_corridor_obstacle:
        return 0.0
    try:
        has_z_pub = node.count_publishers("/overhead_usb/corridor_obstacle") > 0
        has_alert_pub = node.count_publishers("/overhead_usb/obstacle_alert") > 0
        if not has_z_pub and not has_alert_pub:
            return 0.0
        import json as _json
        import rclpy
        from std_msgs.msg import Float64, String

        obs_z: dict[str, float] = {}
        alert_info: dict[str, Any] = {}
        subs = []
        if has_z_pub:
            subs.append(
                node.create_subscription(
                    Float64,
                    "/overhead_usb/corridor_obstacle",
                    lambda m: obs_z.__setitem__("z", float(m.data)),
                    10,
                )
            )
        if has_alert_pub:
            def _on_alert(m: String) -> None:
                try:
                    alert_info.update(_json.loads(m.data))
                except Exception:
                    pass
            subs.append(node.create_subscription(String, "/overhead_usb/obstacle_alert", _on_alert, 10))
        t_end = time.time() + float(timeout_s)
        try:
            while time.time() < t_end:
                if ("z" in obs_z or not has_z_pub) and (alert_info or not has_alert_pub):
                    break
                rclpy.spin_once(node, timeout_sec=0.02)
        finally:
            for s in subs:
                node.destroy_subscription(s)
        # Double insurance: ignore corridor obstacle whenever background is tinted or node muted corridor obs
        if alert_info.get("bg_tinted") is True or alert_info.get("corridor_obs_enabled") is False:
            return 0.0
        if alert_info and alert_info.get("detected") is False:
            return 0.0
        return max(0.0, float(obs_z.get("z", 0.0)))
    except Exception:  # noqa: BLE001
        return 0.0


def compute_l_shaped_grasp_waypoints(
    grasp_xyz: np.ndarray,
    grasp_quat: tuple[float, float, float, float],
    approach_cfg: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """真机/预规划/3D预演唯一权威 L 型防擦碰入把航点计算（与 MuJoCo 闭环同构）。

    消除旧版从 pre_grasp(+150 mm Z, -10 mm world Y) 到 grasp(dx=0) 斜线直落的两大擦碰源：
      1. 去掉 `-2.08 mm` 工具系 Y 斜向分量，全程在工具 `Y=0` 对正扶手中心；
      2. 在工具 `+X = +motor_guard_backoff_tool_x_m`（默认 `+10 mm`）退让线上纯竖直下降到抓取高度
         （过扶手上拱全程电机保护座余量 `≥ +7.0 mm`），再以 `blend_r=0.0` 纯水平慢速滑入
         `+grasp_final_backoff_tool_x_m`（默认 `0.0 mm`，STL 实测保护座仍留 `+1.07 mm` 净空、双指背面缝隙压至 `2.04 mm`）。
    """
    cfg_a = approach_cfg or {}
    high_offset_m = float(cfg_a.get("pre_grasp_high_offset_m", 0.36) or 0.36)
    min_high_z_m = float(cfg_a.get("pre_grasp_min_high_z_m", 0.625) or 0.625)
    backoff_m = float(cfg_a.get("motor_guard_backoff_tool_x_m", 0.010) or 0.010)
    final_backoff_m = float(cfg_a.get("grasp_final_backoff_tool_x_m", 0.0))
    slide_vel = float(cfg_a.get("grasp_slide_velocity", 0.025) or 0.025)

    g_xyz = np.asarray(grasp_xyz, dtype=float).reshape(3)
    R_g = R.from_quat(np.asarray(grasp_quat, dtype=float).reshape(4)).as_matrix()
    pre_l_xyz = g_xyz + R_g @ np.array([backoff_m, 0.0, -0.150], dtype=float)
    high_above_xyz = pre_l_xyz.copy()
    high_above_xyz[2] = max(float(g_xyz[2]) + high_offset_m, min_high_z_m)
    backoff_bottom_xyz = g_xyz + R_g @ np.array([backoff_m, 0.0, 0.0], dtype=float)
    grasp_final_xyz = g_xyz + R_g @ np.array([final_backoff_m, 0.0, 0.0], dtype=float)
    return {
        "high_above_xyz": high_above_xyz,
        "pre_l_xyz": pre_l_xyz,
        "backoff_bottom_xyz": backoff_bottom_xyz,
        "grasp_final_xyz": grasp_final_xyz,
        "backoff_m": backoff_m,
        "final_backoff_m": final_backoff_m,
        "slide_vel": slide_vel,
    }


def plan_and_execute_single_shot_pre_grasp(
    node: Any,
    *,
    grasp_xyz: np.ndarray,
    grasp_quat: tuple[float, float, float, float],
    pre_xyz: np.ndarray,
    measured_pose_4x4: np.ndarray | None,
    approach_cfg: dict[str, Any] | None,
    start_q: list[float] | None,
    here_tcp: np.ndarray | None,
    here_quat: tuple[float, float, float, float] | None,
    max_joint_speed_cap: float,
    mark_exec_fn,
    plan_only: bool = False,
    prefetched_plan: dict[str, Any] | None = None,
) -> tuple[bool, bool, str]:
    """单条 C++17 分段限速 L 型防擦碰 `pre_grasp → grasp`（零斜扫 + 全程保护座 ≥2.35 mm）。

    返回 `(attempted_cpp, ok, detail)`:
      - 段 1（空域移至 `+10 mm` 退让线正上方 `Z >= max(grasp_z + 0.36, 0.625)`）：上限 `0.20 rad/s`（空载切档可至 `0.30`），启用 MoveIt + C++17 工件静碰包络；
      - 段 2（沿 `+10 mm` 退让线快速纯竖直降至 `+150 mm` 预抓口）：平滑减速至 `0.10 rad/s`；
      - 段 3（沿 `+10 mm` 退让线慢速纯竖直降至抓取高度，全程保护座余量 `≥7.0 mm`）：`0.045 rad/s`，`blend_r=0.0`；
      - 段 4（纯水平滑入 `+1.5 mm` 最终安全抓位，保护座余量 `≥2.35 mm`）：`0.035 rad/s`，`blend_r=0.0`（锐直角零切角）。
    """
    _ = pre_xyz  # 统一改由 compute_l_shaped_grasp_waypoints 从 grasp_xyz 严格按工具 +X 派生，消除 -2.08 mm 斜偏
    cfg_a = approach_cfg or {}
    l_pts = compute_l_shaped_grasp_waypoints(grasp_xyz, grasp_quat, cfg_a)
    high_above = l_pts["high_above_xyz"]
    pre_l_xyz = l_pts["pre_l_xyz"]
    backoff_bottom_xyz = l_pts["backoff_bottom_xyz"]
    grasp_final_xyz = l_pts["grasp_final_xyz"]
    slide_vel = float(l_pts["slide_vel"])

    raw_caps = cfg_a.get("graded_speed_caps_rad_s") or [0.30, 0.12, 0.045]
    cap_high = float(raw_caps[0]) if len(raw_caps) > 0 else 0.30
    cap_mid = float(raw_caps[1]) if len(raw_caps) > 1 else 0.12
    cap_low = float(raw_caps[2]) if len(raw_caps) > 2 else 0.045
    spd_global = float(max_joint_speed_cap or 0.30)
    if spd_global >= 0.25 - 1e-6:
        # 装入默认档（空载 0.30 / 带件 0.20）或显式 0.30 档：高空空载接近段按 0.30 rad/s 放行
        cap_high = min(max(cap_high, 0.30), 0.30)
    else:
        cap_high = min(cap_high, spd_global)
    cap_mid = min(cap_mid, spd_global)
    cap_low = min(cap_low, spd_global)
    cap_slide = min(cap_low, 0.035)

    # 若命中后台并行预规划（在 observe:slot_fine 测量静止期已带静碰体完成 L 型 MoveIt 规划），直入执行省 5–7 s
    if not plan_only and prefetched_plan and prefetched_plan.get("segs"):
        obs_aabbs = build_static_workpiece_aabb_list(measured_pose_4x4, margin_m=0.012)
        mark_exec_fn()
        used, ok, det = node._try_cpp_smooth_execute(
            prefetched_plan["segs"],
            phase="pre_grasp_single_shot_graded_prefetched",
            speed_rad_s=cap_high,
            segment_speed_caps=prefetched_plan["seg_caps"],
            static_obstacles=obs_aabbs,
            static_obstacles_until_seg=int(prefetched_plan.get("high_seg_idx", 0)),
            carrying=False,
            safety_profile="unloaded_observe",
            contact_guard=False,
            skip_collision_check=False,
            skip_collision_from_seg=int(prefetched_plan.get("high_seg_idx", 0)) + 1,
            junction_blend_radii=prefetched_plan["blend_radii"],
            max_accel_rad_s2=0.35,
        )
        return used, ok, f"prefetched: {det}"

    # 规划高空接近段前注入实测工件静态碰撞体，彻底杜绝从插槽侧低空斜扫工件
    injected_static = False
    if measured_pose_4x4 is not None:
        injected_static = publish_static_workpiece_collision(node, measured_pose_4x4, remove=False)
    try:
        q_cur = list(start_q) if start_q is not None else node.arm_positions()
        segs: list[list[list[float]]] = []
        seg_caps: list[float] = []
        blend_radii: list[float] = []

        # 若当前 TCP 偏低且横向距工件 >60 mm，先纯垂直抬离至安全高空
        q_after_clear = q_cur
        if here_tcp is not None:
            horiz_gap = float(np.hypot(high_above[0] - here_tcp[0], high_above[1] - here_tcp[1]))
            if float(here_tcp[2]) < 0.60 and horiz_gap > 0.06:
                lift_pt = np.array(
                    [float(here_tcp[0]), float(here_tcp[1]), max(float(high_above[2]) + 0.02, 0.65)],
                    dtype=float,
                )
                lift_q_ori = here_quat if here_quat is not None else grasp_quat
                p_lift = node.plan_cartesian(lift_pt, lift_q_ori, 0.05, q_cur, avoid_collisions=False)
                if p_lift:
                    segs.append([[float(v) for v in pt["q"][:6]] for pt in p_lift])
                    seg_caps.append(min(cap_mid, 0.08))
                    blend_radii.append(0.04)
                    q_after_clear = [float(v) for v in p_lift[-1]["q"][:6]]

        high_seg_idx = len(segs)
        g_high = node.ik(high_above, grasp_quat, seed=q_after_clear)
        p_high = node.plan_joint(g_high, 0.25, q_after_clear) if g_high else None
        if not p_high:
            return False, False, "high_above_plan_failed"
        segs.append([[float(v) for v in pt["q"][:6]] for pt in p_high])
        seg_caps.append(cap_high)

        # 高空接近段已规划完毕 → 移除静态碰撞体，避免垂直入把段与工件重叠触发误阻
        if injected_static:
            publish_static_workpiece_collision(node, None, remove=True)
            injected_static = False

        p_mid = node.plan_cartesian(pre_l_xyz, grasp_quat, 0.06, p_high[-1]["q"], avoid_collisions=False)
        p_vert = node.plan_cartesian(backoff_bottom_xyz, grasp_quat, 0.035, p_mid[-1]["q"], avoid_collisions=False) if p_mid else None
        p_slide = node.plan_cartesian(grasp_final_xyz, grasp_quat, slide_vel, p_vert[-1]["q"], avoid_collisions=False) if p_vert else None
        if not (p_mid and p_vert and p_slide):
            return False, False, "l_shaped_descent_plan_failed"

        segs.append([[float(v) for v in pt["q"][:6]] for pt in p_mid])
        seg_caps.append(cap_mid)
        blend_radii.append(0.035)  # 高空到位 → 退让线竖直下降平滑过渡

        segs.append([[float(v) for v in pt["q"][:6]] for pt in p_vert])
        seg_caps.append(cap_low)
        blend_radii.append(0.0)    # 退让线纯竖直下降零切角

        segs.append([[float(v) for v in pt["q"][:6]] for pt in p_slide])
        seg_caps.append(cap_slide)
        blend_radii.append(0.0)    # 底部直角转纯水平慢滑入（绝不提前斜切进工件大面！）

        if plan_only:
            # 同构 3D 预演：按与真机完全一致的高位入口 + L 型纯竖直退让下降 + 水平滑入记录轨迹，不触碰真机
            if len(segs) > 4:
                node.advance_sim([{"t": round(k * 0.08, 3), "q": q} for k, q in enumerate(segs[0])], phase="pre_grasp", safety_profile="unloaded_observe")
            node.advance_sim(p_high, phase="pre_grasp", safety_profile="unloaded_observe")
            node.advance_sim(p_mid, phase="pre_grasp", safety_profile="unloaded_observe")
            node.record_plan_gripper_transition("gripper_init", getattr(node, "_plan_gripper_span_mm", 240.0), 240.0, carrying_after=False, duration_s=0.4)
            node.advance_sim(p_vert, phase="grasp", safety_profile="loaded")
            node.advance_sim(p_slide, phase="grasp", safety_profile="loaded")
            return (
                True,
                True,
                f"plan-only 同构高位 L 型抓取 (Z>={high_above[2]:.3f}m, +{l_pts['backoff_m']*1e3:.0f}mm竖降→+{l_pts['final_backoff_m']*1e3:.1f}mm滑入, "
                f"4段={len(p_high)}+{len(p_mid)}+{len(p_vert)}+{len(p_slide)}点)",
            )

        obs_aabbs = build_static_workpiece_aabb_list(measured_pose_4x4, margin_m=0.012)
        mark_exec_fn()
        used, ok, det = node._try_cpp_smooth_execute(
            segs,
            phase="pre_grasp_single_shot_graded",
            speed_rad_s=cap_high,
            segment_speed_caps=seg_caps,
            static_obstacles=obs_aabbs,
            static_obstacles_until_seg=high_seg_idx,
            carrying=False,
            safety_profile="unloaded_observe",
            contact_guard=False,
            skip_collision_check=False,  # Trap-C 修复：高空段全程由 MoveIt+C++17 校验，仅退让线垂直/水平入把段放行
            skip_collision_from_seg=high_seg_idx + 1,
            junction_blend_radii=blend_radii,
            max_accel_rad_s2=0.35,
        )
        return used, ok, det
    finally:
        if injected_static:
            publish_static_workpiece_collision(node, None, remove=True)


def build_slot_clearance_aabb_list(
    pre_insert_xyz: np.ndarray,
    *,
    margin_xy_m: float = 0.040,
    margin_z_m: float = 0.015,
) -> list[list[float]]:
    """根据实时推导的 pre_insert 构造插槽主体外扩安全禁区 AABB（供 C++17 执行器逐毫秒硬检查，防跨桌搬运擦撞插槽）。

    实测插槽顶沿 Z=0.4446 m（pre_insert_z≈0.7423 m 下方 0.298 m），`max(0.45, p_z-0.28)+0.015`
    令禁区顶面位于 0.4773 m（仍高出真实插槽顶沿 +32.7 mm），同时保证 above_pre_insert(+80 mm)
    处 465 mm 带件最底角（Z≈0.4971 m）相对禁区保持 ~19.8 mm 余量（> C++17 5 mm 硬限）。
    """
    p = np.asarray(pre_insert_xyz, dtype=float).reshape(3)
    # Slot body spans roughly [-0.14, +0.18] in X, [-0.26, +0.26] in Y around pre_insert XY, and Z up to pre_insert_z - 0.28
    lo = [p[0] - 0.14 - margin_xy_m, p[1] - 0.26 - margin_xy_m, 0.0]
    hi = [p[0] + 0.18 + margin_xy_m, p[1] + 0.26 + margin_xy_m, max(0.45, p[2] - 0.28) + margin_z_m]
    return [[round(float(v), 4) for v in (*lo, *hi)]]


def _extract_q6(sol: Any) -> list[float] | None:
    """Extract ordered 6-DOF joint list from JointState, dict{'q': ...}, or list/ndarray."""
    if sol is None:
        return None
    if hasattr(sol, "position"):
        pos = list(sol.position)
        names = list(getattr(sol, "name", []) or [])
        if names and len(names) == len(pos):
            import safety_limits as _sl

            by_name = dict(zip(names, pos))
            if all(j in by_name for j in _sl.JOINT_ORDER):
                return [float(by_name[j]) for j in _sl.JOINT_ORDER]
        if len(pos) >= 6:
            return [float(v) for v in pos[:6]]
        return None
    if isinstance(sol, dict) and isinstance(sol.get("q"), (list, tuple, np.ndarray)) and len(sol["q"]) >= 6:
        return [float(v) for v in sol["q"][:6]]
    if isinstance(sol, (list, tuple, np.ndarray)) and len(sol) >= 6:
        return [float(v) for v in sol[:6]]
    return None


def _check_loaded_joints_safe(q: Any, *, elbow_margin_deg: float = 1.0) -> bool:
    """Pre-screen an IK solution (JointState/dict/list) against loaded joint limits + elbow margin."""
    q6 = _extract_q6(q)
    if not q6:
        return False
    import safety_limits as _sl

    lims = _sl.load_joint_limits_rad(profile="loaded")
    for idx, (jname, lo, hi) in enumerate(lims):
        v = float(q6[idx])
        hi_eff = hi - math.radians(elbow_margin_deg) if jname == "elbow_joint" else hi
        if not (lo <= v <= hi_eff):
            return False
    return True


def build_high_corridor_carry_segments(
    planner: Any,
    *,
    here_tcp: np.ndarray,
    grasp_quat: tuple[float, float, float, float],
    pre_insert_xyz: np.ndarray,
    pre_insert_quat: tuple[float, float, float, float],
    fallback_transit_xyz: np.ndarray,
    start_q: list[float],
    obs_z: float = 0.0,
    lift_clear_mm: float | None = None,
    above_pre_insert_mm: float | None = None,
    assembly_vel: float = 0.04,
    transit_vel: float = 0.20,
    attached_objects: list[Any] | None = None,
    route_suffix: str = "",
) -> dict[str, Any] | None:
    """仿真与真机唯一权威高走廊带件路径构造器（被 grasp_and_transit 与 moveit_prefetch 共用，消除 Trap-E）。

    四段安全结构（彻底杜绝 181223 低空扫槽与 180525 绕高撞肘限）：
      1. 纯竖直离桌至安全高位（TCP Z >= max(lift_min_tcp_z_m=0.60, here_z + 280 mm)，blend_r=0.0）；
      2. 强制经高空安全过道点 via_xyz（默认 [0.76, 0.48, 0.90] m，465 mm 工件底端 Z>=0.576 m 严格高于 450 mm 插槽顶沿；
         遇走廊障碍抬高至 <= obs_reroute_max_z_m=0.98 m 并逐级检查 elbow <= -46° 防撞限位）；
      3. 圆角滑入插槽正上方高位门廊 above_pre_insert（pre_insert + 80 mm）；
      4. 纯竖直慢速（<= 0.10 rad/s）落入 pre_insert。
    """
    import safety_limits as _sl

    hc = _sl.load_high_corridor_config()
    eff_lift_mm = float(lift_clear_mm) if lift_clear_mm is not None else float(hc["lift_min_clear_mm"])
    eff_above_mm = float(above_pre_insert_mm) if above_pre_insert_mm is not None else float(hc["above_pre_insert_mm"])
    lift_min_z = float(hc["lift_min_tcp_z_m"])
    obs_max_z = float(hc["obs_reroute_max_z_m"])

    lift_xyz = np.asarray(here_tcp, dtype=float).copy()
    lift_xyz[2] = max(float(lift_xyz[2]) + max(eff_lift_mm, 240.0) / 1000.0, lift_min_z)

    actual_above_mm = max(eff_above_mm, 80.0)
    above_pre_xyz = np.asarray(pre_insert_xyz, dtype=float).copy()
    above_pre_xyz[2] += actual_above_mm / 1000.0
    q_init = [float(v) for v in start_q[:6]]

    def _plan_j(goal_q: list[float], seed_q: list[float]):
        try:
            return planner.plan_joint(goal_q, transit_vel, seed_q, attached_objects=attached_objects)
        except TypeError:
            return planner.plan_joint(goal_q, transit_vel, seed_q)

    def _ik_loaded(xyz: np.ndarray, quat: tuple[float, float, float, float], seed_q: list[float]):
        try:
            return planner.ik(xyz, quat, seed=seed_q, safety_profile="loaded")
        except TypeError:
            return planner.ik(xyz, quat, seed=seed_q)

    # 1. Pure vertical lift off wooden table (zero XY drift before clearing table/adjacent space)
    p_lift = planner.plan_cartesian(lift_xyz, grasp_quat, assembly_vel, q_init, avoid_collisions=False)
    if not p_lift:
        lift_xyz[2] = max(float(here_tcp[2]) + 0.200, min(lift_min_z, float(here_tcp[2]) + 0.280))
        p_lift = planner.plan_cartesian(lift_xyz, grasp_quat, assembly_vel, q_init, avoid_collisions=False)
    if not p_lift:
        return None
    q_after_lift = [float(v) for v in p_lift[-1]["q"][:6]]

    # 2. Mandatory high-corridor via point (strictly clearing 450 mm slot top with 465 mm carried workpiece)
    base_via = np.asarray(hc["via_tcp_xyz_m"], dtype=float).copy()
    if obs_z > 0.10:
        target_via_z = min(obs_max_z, max(float(base_via[2]), obs_z + 0.52))
    else:
        target_via_z = float(base_via[2])

    p_via = None
    chosen_via_z = target_via_z
    z_trials = [target_via_z]
    z_step = target_via_z - 0.02
    while z_step >= 0.86 - 1e-6:
        z_trials.append(round(z_step, 3))
        z_step -= 0.02

    via_candidates = [
        (base_via[:2], pre_insert_quat),
        (base_via[:2], grasp_quat),
        (np.asarray(fallback_transit_xyz, dtype=float)[:2], grasp_quat),
    ]
    for z_try in z_trials:
        for xy_try, q_ori_try in via_candidates:
            cand_xyz = np.array([float(xy_try[0]), float(xy_try[1]), float(z_try)], dtype=float)
            g_via = _ik_loaded(cand_xyz, q_ori_try, q_after_lift)
            if not _check_loaded_joints_safe(g_via, elbow_margin_deg=1.0):
                continue
            pv = _plan_j(g_via, q_after_lift)
            if pv and all(_check_loaded_joints_safe(pt["q"], elbow_margin_deg=0.5) for pt in pv):
                p_via = pv
                chosen_via_z = float(z_try)
                break
        if p_via is not None:
            break

    if p_via is None:
        return None

    q_at_via = [float(v) for v in p_via[-1]["q"][:6]]
    g_above = _ik_loaded(above_pre_xyz, pre_insert_quat, q_at_via)
    if not _check_loaded_joints_safe(g_above, elbow_margin_deg=0.5):
        return None
    p_above = _plan_j(g_above, q_at_via)
    if not p_above:
        return None

    q_at_above = [float(v) for v in p_above[-1]["q"][:6]]
    p_drop = planner.plan_cartesian(pre_insert_xyz, pre_insert_quat, min(assembly_vel, 0.04), q_at_above, avoid_collisions=False)
    if not p_drop:
        return None

    segs = [
        [[float(v) for v in pt["q"][:6]] for pt in p_lift],
        [[float(v) for v in pt["q"][:6]] for pt in p_via],
        [[float(v) for v in pt["q"][:6]] for pt in p_above],
        [[float(v) for v in pt["q"][:6]] for pt in p_drop],
    ]
    blend_radii = [0.0, 0.08, 0.03]  # 离桌垂直段零提前拐弯；高空过道大圆角；门廊平顺转竖直
    transit_until_seg = 2
    tag_base = (
        f"obs_corridor(z={chosen_via_z:.2f}m)+above{actual_above_mm:.0f}"
        if obs_z > 0.10
        else f"high_corridor(z={chosen_via_z:.2f}m)+above{actual_above_mm:.0f}"
    )
    return {
        "segs": segs,
        "blend_radii": blend_radii,
        "transit_until_seg": transit_until_seg,
        "route_tag": f"{tag_base}{route_suffix}",
        "p_lift": p_lift,
        "p_drop": p_drop,
        "lift_z_m": float(lift_xyz[2]),
        "via_z_m": float(chosen_via_z),
    }


def plan_and_execute_two_anchor_transit(
    node: Any,
    *,
    here_tcp: np.ndarray,
    grasp_quat: tuple[float, float, float, float],
    pre_insert_xyz: np.ndarray,
    pre_insert_quat: tuple[float, float, float, float],
    fallback_transit_xyz: np.ndarray,
    lift_clear_mm: float | None = None,
    above_pre_insert_mm: float | None = None,
    assembly_vel: float = 0.04,
    transit_vel: float = 0.20,
    max_joint_speed_cap: float = 0.20,
    start_q: list[float] | None = None,
    mark_exec_fn=None,
    plan_only: bool = False,
    prefetched_plan: dict[str, Any] | None = None,
) -> tuple[bool, bool, str]:
    """仿真与真机同构高走廊防擦槽搬运：纯竖直离桌(Z>=0.60 m) → 高空安全过道(Z>=0.90 m) → above_pre_insert(+80 mm) → 纯竖直落入 pre_insert。

    四重插槽防擦撞保证：
      1. 复用单一权威 `build_high_corridor_carry_segments()`（与 moveit_prefetch 及 MuJoCo 同构）；
      2. 强制离桌至 TCP Z>=0.60 m 并经高空过道 Z>=0.90 m（465 mm 工件底端全程高出 450 mm 插槽顶沿 >=120 mm）；
      3. C++17 执行器对带件 465 mm 工件 12 个轮廓点 + 插槽/配重块 AABB 逐毫秒硬检查，且带件加速度硬限 0.20 rad/s²；
      4. 末段从 pre_insert + 80 mm 以 <=0.10 rad/s 纯竖直落入 pre_insert。
    """
    import safety_limits as _sl

    q_init = list(start_q) if start_q is not None else node.arm_positions()
    obs_z = query_corridor_obstacle_z(node)
    loaded_cap, _ = _sl.load_speed_limits()
    spd_chain = min(float(max_joint_speed_cap or loaded_cap), float(loaded_cap))
    loaded_accel = _sl.load_loaded_accel_limit_rad_s2()

    # 若走廊实时无障碍且命中 grip 期间后台预规划（已复用同一高走廊构造器），直接进入 C++17 执行省 4–6 s
    if not plan_only and obs_z <= 0.10 and prefetched_plan and prefetched_plan.get("segs"):
        segs = prefetched_plan["segs"]
        blend_radii = prefetched_plan["blend_radii"]
        transit_until_seg = int(prefetched_plan["transit_until_seg"])
        route_tag = str(prefetched_plan.get("route_tag", "high_corridor_prefetched"))
        seg_caps = [min(spd_chain, 0.12)] + [spd_chain] * (len(segs) - 2) + [min(spd_chain, 0.10)]
        slot_aabbs = build_slot_clearance_aabb_list(pre_insert_xyz)
        if mark_exec_fn is not None:
            mark_exec_fn()
        used, ok, det = node._try_cpp_smooth_execute(
            segs,
            phase=f"lift->{route_tag}->pre_insert",
            speed_rad_s=spd_chain,
            segment_speed_caps=seg_caps,
            static_obstacles=slot_aabbs,
            static_obstacles_until_seg=transit_until_seg,
            carrying=True,
            safety_profile="loaded",
            contact_guard=False,  # 离桌段 KWR75 承接 9.85 kg (96.6 N) 自重，由 45 N·m 力矩 + 动态 DROP_DETECTED + 465 mm 工件包络护卫
            skip_collision_check=False,
            junction_blend_radii=blend_radii,
            max_accel_rad_s2=loaded_accel,
        )
        return used, ok, f"{route_tag}: {det}"

    built = build_high_corridor_carry_segments(
        node,
        here_tcp=here_tcp,
        grasp_quat=grasp_quat,
        pre_insert_xyz=pre_insert_xyz,
        pre_insert_quat=pre_insert_quat,
        fallback_transit_xyz=fallback_transit_xyz,
        start_q=q_init,
        obs_z=obs_z,
        lift_clear_mm=lift_clear_mm,
        above_pre_insert_mm=above_pre_insert_mm,
        assembly_vel=assembly_vel,
        transit_vel=transit_vel,
    )
    if not built:
        return False, False, "high_corridor_carry_plan_failed"

    segs = built["segs"]
    blend_radii = built["blend_radii"]
    transit_until_seg = int(built["transit_until_seg"])
    route_tag = str(built["route_tag"])

    if plan_only:
        node.advance_sim(built["p_lift"], phase="lift", safety_profile="loaded")
        for s_i in range(1, len(segs) - 1):
            node.advance_sim([{"t": round(k * 0.08, 3), "q": q} for k, q in enumerate(segs[s_i])], phase="transit", safety_profile="loaded")
        node.advance_sim(built["p_drop"], phase="pre_insert", safety_profile="loaded")
        return True, True, f"plan-only 同构高走廊搬运 ({route_tag}, {len(segs)}段)"

    seg_caps = [min(spd_chain, 0.12)] + [spd_chain] * (len(segs) - 2) + [min(spd_chain, 0.10)]
    slot_aabbs = build_slot_clearance_aabb_list(pre_insert_xyz)
    if mark_exec_fn is not None:
        mark_exec_fn()
    used, ok, det = node._try_cpp_smooth_execute(
        segs,
        phase=f"lift->{route_tag}->pre_insert",
        speed_rad_s=spd_chain,
        segment_speed_caps=seg_caps,
        static_obstacles=slot_aabbs,
        static_obstacles_until_seg=transit_until_seg,
        carrying=True,
        safety_profile="loaded",
        contact_guard=False,  # 离桌段 KWR75 承接 9.85 kg (96.6 N) 自重，由 45 N·m 力矩 + 动态 DROP_DETECTED + 465 mm 工件包络护卫
        skip_collision_check=False,
        junction_blend_radii=blend_radii,
        max_accel_rad_s2=loaded_accel,
    )
    return used, ok, f"{route_tag}: {det}"
