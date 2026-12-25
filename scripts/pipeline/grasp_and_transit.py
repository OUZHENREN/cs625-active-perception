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
        from shape_msgs.msg import SolidPrimitive
        import rclpy
    except Exception:  # noqa: BLE001
        return False

    try:
        pub = node.create_publisher(PlanningScene, "/planning_scene", 10)
        t_wait = time.time() + 0.25
        while pub.get_subscription_count() == 0 and time.time() < t_wait:
            rclpy.spin_once(node, timeout_sec=0.02)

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
        pub.publish(scene)
        for _ in range(3):
            rclpy.spin_once(node, timeout_sec=0.03)
        node.destroy_publisher(pub)
        return True
    except Exception as exc:  # noqa: BLE001
        if hasattr(node, "get_logger"):
            node.get_logger().warn(f"[static_workpiece_collision] {'remove' if remove else 'add'} failed: {exc}")
        return False


def query_corridor_obstacle_z(node: Any, timeout_s: float = 0.15) -> float:
    """读取顶置 USB 走廊动态障碍顶高（m）；未接相机或无障碍返回 0.0。"""
    try:
        if node.count_publishers("/overhead_usb/corridor_obstacle") <= 0:
            return 0.0
        import rclpy
        from std_msgs.msg import Float64

        obs_z: dict[str, float] = {}
        sub = node.create_subscription(
            Float64,
            "/overhead_usb/corridor_obstacle",
            lambda m: obs_z.__setitem__("z", float(m.data)),
            10,
        )
        t_end = time.time() + float(timeout_s)
        try:
            while "z" not in obs_z and time.time() < t_end:
                rclpy.spin_once(node, timeout_sec=0.02)
        finally:
            node.destroy_subscription(sub)
        return max(0.0, float(obs_z.get("z", 0.0)))
    except Exception:  # noqa: BLE001
        return 0.0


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
    """单条 C++17 分段限速连续 `pre_grasp → grasp`（零段间刹停 + 静态工件防侧扫）。

    返回 `(attempted_cpp, ok, detail)`:
      - 段 1（空域移至工件正上方 `Z >= max(grasp_z + 0.36, 0.625)`）：上限 `0.28 rad/s`，启用 MoveIt + C++17 工件碰撞包络；
      - 段 2（垂直下降至 `pre_xyz` `+150 mm` 含 `-10 mm` 保护座偏置）：平滑减速至 `0.10 rad/s`；
      - 段 3（最终垂直落入 `grasp_xyz`）：平滑减速至 `0.045 rad/s`，段 2/3 连接处 `blend_r=0.0` 保严格竖直直线。
    """
    cfg_a = approach_cfg or {}
    high_offset_m = float(cfg_a.get("pre_grasp_high_offset_m", 0.36) or 0.36)
    min_high_z_m = float(cfg_a.get("pre_grasp_min_high_z_m", 0.625) or 0.625)
    raw_caps = cfg_a.get("graded_speed_caps_rad_s") or [0.28, 0.10, 0.045]
    cap_high = float(raw_caps[0]) if len(raw_caps) > 0 else 0.28
    cap_mid = float(raw_caps[1]) if len(raw_caps) > 1 else 0.10
    cap_low = float(raw_caps[2]) if len(raw_caps) > 2 else 0.045
    spd_global = float(max_joint_speed_cap or 0.30)
    cap_high = min(cap_high, spd_global)
    cap_mid = min(cap_mid, spd_global)
    cap_low = min(cap_low, spd_global)

    high_above = np.asarray(pre_xyz, dtype=float).copy()
    high_above[2] = max(float(grasp_xyz[2]) + high_offset_m, min_high_z_m)

    # 若命中后台并行预规划（在 observe:slot_fine 测量静止期已带静碰体完成 MoveIt 规划），直入执行省 5–7 s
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
            safety_profile="loaded",
            contact_guard=False,
            skip_collision_check=True,
            junction_blend_radii=prefetched_plan["blend_radii"],
            max_accel_rad_s2=0.40,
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

        p_mid = node.plan_cartesian(pre_xyz, grasp_quat, 0.06, p_high[-1]["q"], avoid_collisions=False)
        p_low = node.plan_cartesian(grasp_xyz, grasp_quat, 0.035, p_mid[-1]["q"], avoid_collisions=False) if p_mid else None
        if not (p_mid and p_low):
            return False, False, "vertical_descent_plan_failed"

        segs.append([[float(v) for v in pt["q"][:6]] for pt in p_mid])
        seg_caps.append(cap_mid)
        blend_radii.append(0.035)  # 高空到位 → 垂直下降平滑过渡，不硬刹停

        segs.append([[float(v) for v in pt["q"][:6]] for pt in p_low])
        seg_caps.append(cap_low)
        blend_radii.append(0.0)    # 预抓取 → 最终入把严格直线零偏角

        if plan_only:
            # 同构 3D 预演：按与真机完全一致的高位入口与三段垂直落入记录轨迹，不触碰真机
            if len(segs) > 3:
                node.advance_sim([{"t": round(k * 0.08, 3), "q": q} for k, q in enumerate(segs[0])], phase="pre_grasp", safety_profile="loaded")
            node.advance_sim(p_high, phase="pre_grasp", safety_profile="loaded")
            node.advance_sim(p_mid, phase="pre_grasp", safety_profile="loaded")
            node.record_plan_gripper_transition("gripper_init", getattr(node, "_plan_gripper_span_mm", 240.0), 240.0, carrying_after=False, duration_s=0.4)
            node.advance_sim(p_low, phase="grasp", safety_profile="loaded")
            return True, True, f"plan-only 同构高位单条抓取 (Z>={high_above[2]:.3f}m, 静态工件防扫, 3段={len(p_high)}+{len(p_mid)}+{len(p_low)}点)"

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
            safety_profile="loaded",
            contact_guard=False,
            skip_collision_check=True,  # 高空段已由 MoveIt+C++17 静态工件盒双重检验；垂直入把段由间隙闸检验
            junction_blend_radii=blend_radii,
            max_accel_rad_s2=0.40,
        )
        return used, ok, det
    finally:
        if injected_static:
            publish_static_workpiece_collision(node, None, remove=True)


def build_slot_clearance_aabb_list(
    pre_insert_xyz: np.ndarray,
    *,
    margin_xy_m: float = 0.040,
    margin_z_m: float = 0.030,
) -> list[list[float]]:
    """根据实时推导的 pre_insert 构造插槽主体外扩安全禁区 AABB（供 C++17 执行器逐毫秒硬检查，防跨桌搬运擦撞插槽）。

    插槽顶沿位于 pre_insert TCP 下方约 0.30 m（工件底端在 TCP 下方 0.45 m，故禁区覆盖插槽全高并向上预留安全余量）。
    """
    p = np.asarray(pre_insert_xyz, dtype=float).reshape(3)
    # Slot body spans roughly [-0.14, +0.18] in X, [-0.26, +0.26] in Y around pre_insert XY, and Z up to pre_insert_z - 0.28
    lo = [p[0] - 0.14 - margin_xy_m, p[1] - 0.26 - margin_xy_m, 0.0]
    hi = [p[0] + 0.18 + margin_xy_m, p[1] + 0.26 + margin_xy_m, max(0.45, p[2] - 0.28) + margin_z_m]
    return [[round(float(v), 4) for v in (*lo, *hi)]]


def plan_and_execute_two_anchor_transit(
    node: Any,
    *,
    here_tcp: np.ndarray,
    grasp_quat: tuple[float, float, float, float],
    pre_insert_xyz: np.ndarray,
    pre_insert_quat: tuple[float, float, float, float],
    fallback_transit_xyz: np.ndarray,
    lift_clear_mm: float = 120.0,
    above_pre_insert_mm: float = 50.0,
    assembly_vel: float = 0.04,
    transit_vel: float = 0.20,
    max_joint_speed_cap: float = 0.20,
    start_q: list[float] | None = None,
    mark_exec_fn=None,
    plan_only: bool = False,
    prefetched_plan: dict[str, Any] | None = None,
) -> tuple[bool, bool, str]:
    """两锚点防擦槽安全搬运：纯垂直离桌 (`120 mm`, `blend_r=0`) → 高空无碰撞跨桌直达 `pre_insert + 50 mm` → 平顺转竖直落入 `pre_insert`。

    四重插槽防擦撞保证：
      1. MoveIt `/planning_scene` 已附着完整 `454.6×131×465 mm` 工件碰撞网格与插槽/桌面碰撞体；
      2. 强制经过 `above_pre_insert = pre_insert + [0, 0, +50 mm]` 高空门廊后再纯垂直降落（`blend_r=0.03` 平顺转竖直无死停），杜绝水平斜扫插槽顶沿与上滚轮；
      3. C++17 执行器叠加实时插槽安全禁区 AABB（+40 mm XY / +30 mm Z），对跨桌段全轨迹做逐毫秒连续校验；
      4. 末段降落至 `pre_insert` 限速 `0.12 rad/s` 并启用 KWR75 接触护卫。
    """
    lift_xyz = np.asarray(here_tcp, dtype=float).copy()
    lift_xyz[2] += max(float(lift_clear_mm), 120.0) / 1000.0
    above_pre_xyz = np.asarray(pre_insert_xyz, dtype=float).copy()
    above_pre_xyz[2] += max(float(above_pre_insert_mm), 40.0) / 1000.0
    q_init = list(start_q) if start_q is not None else node.arm_positions()

    obs_z = query_corridor_obstacle_z(node)
    spd_chain = min(float(max_joint_speed_cap or 0.20), 0.20)

    # 若走廊实时无障碍且命中 grip 期间后台预规划（已内嵌 attached workpiece 碰撞体），直接进入 C++17 执行省 4–6 s
    if not plan_only and obs_z <= 0.10 and prefetched_plan and prefetched_plan.get("segs"):
        segs = prefetched_plan["segs"]
        blend_radii = prefetched_plan["blend_radii"]
        transit_until_seg = int(prefetched_plan["transit_until_seg"])
        route_tag = str(prefetched_plan.get("route_tag", "safe_2anchor_above50_prefetched"))
        seg_caps = [min(spd_chain, 0.12)] + [spd_chain] * (len(segs) - 2) + [min(spd_chain, 0.12)]
        slot_aabbs = build_slot_clearance_aabb_list(pre_insert_xyz)
        if mark_exec_fn is not None:
            mark_exec_fn()
        used, ok, det = node._try_cpp_smooth_execute(
            segs,
            phase=f"lift({max(lift_clear_mm, 120.0):.0f}mm)->{route_tag}->pre_insert",
            speed_rad_s=spd_chain,
            segment_speed_caps=seg_caps,
            static_obstacles=slot_aabbs,
            static_obstacles_until_seg=transit_until_seg,
            carrying=True,
            safety_profile="loaded",
            contact_guard=True,
            skip_collision_check=False,
            junction_blend_radii=blend_radii,
            max_accel_rad_s2=0.35,
        )
        return used, ok, f"{route_tag}: {det}"

    p_lift = node.plan_cartesian(lift_xyz, grasp_quat, assembly_vel, q_init, avoid_collisions=False)
    if not p_lift:
        return False, False, "lift_clear_cartesian_failed"

    q_after_lift = [float(v) for v in p_lift[-1]["q"][:6]]
    segs = [[[float(v) for v in pt["q"][:6]] for pt in p_lift]]
    blend_radii: list[float] = []
    route_tag = "safe_2anchor_above50"

    if obs_z > 0.10:
        via_xyz = np.asarray(fallback_transit_xyz, dtype=float).copy()
        via_xyz[2] = max(float(via_xyz[2]), min(1.06, obs_z + 0.63))
        g_via = node.ik(via_xyz, grasp_quat, seed=q_after_lift)
        p_via = node.plan_joint(g_via, transit_vel, q_after_lift) if g_via else None
        g_above = node.ik(above_pre_xyz, pre_insert_quat, seed=p_via[-1]["q"]) if p_via else None
        p_above = node.plan_joint(g_above, transit_vel, p_via[-1]["q"]) if g_above else None
        if not (p_via and p_above):
            return False, False, "obstacle_reroute_plan_failed"
        segs.append([[float(v) for v in pt["q"][:6]] for pt in p_via])
        segs.append([[float(v) for v in pt["q"][:6]] for pt in p_above])
        blend_radii = [0.0, 0.08]
        route_tag = f"obs_reroute(z={via_xyz[2]:.2f}m)+above50"
    else:
        g_above = node.ik(above_pre_xyz, pre_insert_quat, seed=q_after_lift)
        p_above = node.plan_joint(g_above, transit_vel, q_after_lift) if g_above else None
        if p_above:
            segs.append([[float(v) for v in pt["q"][:6]] for pt in p_above])
            blend_radii = [0.0]  # 垂直离桌完成前不提前拐弯
        else:
            # 若 MoveIt 直连绕障失败，自动退回高空过道点再进 above_pre_insert
            g_via = node.ik(fallback_transit_xyz, grasp_quat, seed=q_after_lift)
            p_via = node.plan_joint(g_via, transit_vel, q_after_lift) if g_via else None
            g_above2 = node.ik(above_pre_xyz, pre_insert_quat, seed=p_via[-1]["q"]) if p_via else None
            p_above2 = node.plan_joint(g_above2, transit_vel, p_via[-1]["q"]) if g_above2 else None
            if not (p_via and p_above2):
                return False, False, "two_anchor_and_via_plan_failed"
            segs.append([[float(v) for v in pt["q"][:6]] for pt in p_via])
            segs.append([[float(v) for v in pt["q"][:6]] for pt in p_above2])
            blend_radii = [0.0, 0.08]
            route_tag = "high_via+above50"

    # 末段从 pre_insert + 50 mm 平顺转竖直落入 pre_insert（零死停，防擦槽口滚轮）
    q_at_above = segs[-1][-1]
    p_drop = node.plan_cartesian(pre_insert_xyz, pre_insert_quat, min(assembly_vel, 0.04), q_at_above, avoid_collisions=False)
    if not p_drop:
        return False, False, "above_to_pre_insert_drop_failed"
    transit_until_seg = len(segs) - 1
    segs.append([[float(v) for v in pt["q"][:6]] for pt in p_drop])
    blend_radii.append(0.03)  # 平顺拐入竖直降落，省去 1.5 s 硬刹停

    if plan_only:
        node.advance_sim(p_lift, phase="lift", safety_profile="loaded")
        for s_i in range(1, len(segs) - 1):
            node.advance_sim([{"t": round(k * 0.08, 3), "q": q} for k, q in enumerate(segs[s_i])], phase="transit", safety_profile="loaded")
        node.advance_sim(p_drop, phase="pre_insert", safety_profile="loaded")
        return True, True, f"plan-only 同构防擦槽搬运 ({route_tag}, {len(segs)}段)"

    seg_caps = [min(spd_chain, 0.12)] + [spd_chain] * (len(segs) - 2) + [min(spd_chain, 0.12)]
    slot_aabbs = build_slot_clearance_aabb_list(pre_insert_xyz)
    if mark_exec_fn is not None:
        mark_exec_fn()
    used, ok, det = node._try_cpp_smooth_execute(
        segs,
        phase=f"lift({max(lift_clear_mm, 120.0):.0f}mm)->{route_tag}->pre_insert",
        speed_rad_s=spd_chain,
        segment_speed_caps=seg_caps,
        static_obstacles=slot_aabbs,
        static_obstacles_until_seg=transit_until_seg,
        carrying=True,
        safety_profile="loaded",
        contact_guard=True,
        skip_collision_check=False,
        junction_blend_radii=blend_radii,
        max_accel_rad_s2=0.35,
    )
    return used, ok, f"{route_tag}: {det}"
