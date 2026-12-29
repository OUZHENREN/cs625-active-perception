#!/usr/bin/env python3
"""真机 MoveIt 并行预规划流水线（MoveItPrefetcher，冲刺真机 60 s 周期）。

设计原则（线程安全 + Fail-Closed 零安全妥协）：
  1. 独立后台单线程 + 独立私有 ROS 2 节点（`cs625_moveit_prefetch`）与独立 `SingleThreadedExecutor`，
     只读调用 MoveIt `/compute_ik`、`/plan_kinematic_path`、`/compute_cartesian_path` 服务，
     绝不与主线程 `PickAndPlace` 节点争用回调组，绝不下发任何运动或改写在线控制状态；
  2. 四个高收益静止重叠窗口（全部利用相机采集/ICP 或夹爪动作时的真实机械臂静止期）：
       - 窗口 A：执行 `measure:workpiece_fine`（~5–8 s）期间预规划下一阶段 `observe:slot_fine`；
       - 窗口 B：执行 `observe:slot_fine`（~5–8 s）期间预规划整条 `pre_grasp → grasp`（带实测工件静碰体）；
       - 窗口 C：执行 `grip` 外撑夹紧（~2.2 s）期间预规划 `lift(120mm) → above_pre_insert(+50mm) → pre_insert`
         （`start_state.attached_collision_objects` 内嵌精确 `workpiece` 碰撞盒，且入槽前仍复查动态障碍与槽禁区）；
       - 窗口 D：执行 `release` 松爪卸件（~1.8 s）期间预规划 `withdraw(+250mm) → standby_dual_table`（空载态）；
  3. 严格 Fail-Closed 命中校验：`consume()` 逐项核验 `target_signature` 一致性、实测起动关节漂移
     `max(|q_actual - q_expected|) <= 0.015 rad (~0.86°)` 与时效 `<= 60 s`；任一不符或后台规划异常
     立即丢弃并无感回退同步 MoveIt 规划，绝不消费过期轨迹。
"""
from __future__ import annotations

import concurrent.futures
import hashlib
import json
import math
import pathlib
import sys
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable

import numpy as np
import yaml

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
SCRIPTS_DIR = REPO_ROOT / "scripts"
COMMON_YAML = REPO_ROOT / "config" / "tasks" / "common.yaml"

JOINTS: tuple[str, ...] = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)

FALLBACK_SEEDS: tuple[list[float], ...] = (
    [0.61, -0.96, -2.01, -1.22, 2.01, 1.31],   # standby_dual_table [35,-55,-115,-70,115,75] deg
    [1.83, -1.66, -2.18, -0.87, 1.57, 1.83],   # left-table grasp seed [105,-95,-125,-50,90,105] deg
    [0.76, -2.17, -1.73, -0.81, 1.57, 0.97],   # workpiece grasp neighborhood
    [0.26, -1.83, -1.83, -1.05, 1.57, 0.26],   # overhead transit
    [-0.21, -1.71, -1.92, -1.08, 1.57, -0.21], # slot staging / pre_insert
)


def make_target_signature(payload: Any) -> str:
    """将目标位姿/参数序列化为稳定短哈希，确保目标一旦变化绝不误用旧预规划结果。"""
    blob = json.dumps(payload, sort_keys=True, ensure_ascii=False, default=_json_default)
    return hashlib.sha1(blob.encode("utf-8")).hexdigest()[:16]


def _json_default(obj: Any) -> Any:
    if isinstance(obj, np.ndarray):
        return [round(float(v), 5) for v in obj.reshape(-1)]
    if isinstance(obj, (float, np.floating)):
        return round(float(obj), 5)
    if isinstance(obj, (int, np.integer)):
        return int(obj)
    return str(obj)


def _load_workspace_bounds() -> dict[str, list[float]]:
    try:
        cfg = yaml.safe_load(COMMON_YAML.read_text(encoding="utf-8")) or {}
        wb = cfg.get("workspace_bounds") or {}
        if all(k in wb for k in ("x", "y", "z")):
            return {k: [float(wb[k][0]), float(wb[k][1])] for k in ("x", "y", "z")}
    except Exception:
        pass
    return {}


class _RosMoveItBackend:
    """后台线程独占的轻量级 ROS 2 MoveIt 只读服务客户端（不干扰主线程执行器）。"""

    MAX_IK_BRANCH_JUMP = 2.6

    def __init__(self, goal_joint_tolerance: float = 0.002) -> None:
        self._goal_joint_tolerance = float(goal_joint_tolerance)
        self._node = None
        self._executor = None
        self._ik = None
        self._plan = None
        self._cart = None
        self._bounds = _load_workspace_bounds()
        self._joint_limits_cache: dict[str, dict[str, tuple[float, float]]] = {}

    def _within_joint_limits(self, sol: list[float], safety_profile: str = "loaded") -> bool:
        try:
            if safety_profile not in self._joint_limits_cache:
                if str(SCRIPTS_DIR) not in sys.path:
                    sys.path.insert(0, str(SCRIPTS_DIR))
                import safety_limits as _sl
                self._joint_limits_cache[safety_profile] = {
                    jname: (float(lo), float(hi))
                    for jname, lo, hi in _sl.load_joint_limits_rad(profile=safety_profile)
                }
            limits = self._joint_limits_cache[safety_profile]
            for jname, val in zip(JOINTS, sol):
                lo, hi = limits[jname]
                if not (lo - 1e-4 <= float(val) <= hi + 1e-4):
                    return False
            # Reject flipped wrist_3 (>170 deg) to match PickAndPlace safety contract
            if abs(float(sol[5])) > math.radians(170.0):
                return False
            return True
        except Exception:
            return False

    def _ensure_ready(self) -> bool:
        if self._node is not None:
            return True
        try:
            import rclpy
            from moveit_msgs.srv import GetCartesianPath, GetMotionPlan, GetPositionIK
            from rclpy.executors import SingleThreadedExecutor

            if not rclpy.ok():
                return False
            self._node = rclpy.create_node("cs625_moveit_prefetch")
            self._executor = SingleThreadedExecutor()
            self._executor.add_node(self._node)
            self._ik = self._node.create_client(GetPositionIK, "/compute_ik")
            self._plan = self._node.create_client(GetMotionPlan, "/plan_kinematic_path")
            self._cart = self._node.create_client(GetCartesianPath, "/compute_cartesian_path")
            for cli in (self._ik, self._plan, self._cart):
                if not cli.wait_for_service(timeout_sec=2.0):
                    return False
            return True
        except Exception:
            return False

    def _spin_future(self, future, timeout_s: float):
        deadline = time.monotonic() + timeout_s
        while not future.done() and time.monotonic() < deadline:
            self._executor.spin_once(timeout_sec=0.05)
        return future.result() if future.done() else None

    def _ik_once(self, xyz, quat, seed: list[float]) -> list[float] | None:
        from moveit_msgs.srv import GetPositionIK
        from sensor_msgs.msg import JointState

        req = GetPositionIK.Request()
        r = req.ik_request
        r.group_name = "cs625_arm"
        r.ik_link_name = "my_end_effector_link"
        r.avoid_collisions = True
        r.timeout.sec = 2
        r.pose_stamped.header.frame_id = "world"
        r.pose_stamped.pose.position.x = float(xyz[0])
        r.pose_stamped.pose.position.y = float(xyz[1])
        r.pose_stamped.pose.position.z = float(xyz[2])
        r.pose_stamped.pose.orientation.x = float(quat[0])
        r.pose_stamped.pose.orientation.y = float(quat[1])
        r.pose_stamped.pose.orientation.z = float(quat[2])
        r.pose_stamped.pose.orientation.w = float(quat[3])
        r.robot_state.joint_state = JointState(name=list(JOINTS), position=[float(v) for v in seed])
        res = self._spin_future(self._ik.call_async(req), timeout_s=5.0)
        if res is None or res.error_code.val != 1:
            return None
        vals = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        if not all(j in vals for j in JOINTS):
            return None
        return [float(vals[j]) for j in JOINTS]

    def ik(self, xyz, quat, seed: list[float] | None = None, *, safety_profile: str = "loaded"):
        if not self._ensure_ready() or seed is None:
            return None
        from sensor_msgs.msg import JointState

        base = [float(v) for v in seed[:6]]
        best: tuple[float, list[float]] | None = None
        for cand in (base, *FALLBACK_SEEDS):
            sol = self._ik_once(xyz, quat, cand)
            if sol is None:
                continue
            if not self._within_joint_limits(sol, safety_profile=safety_profile):
                continue
            jump = max(abs(a - b) for a, b in zip(sol, base))
            if best is None or jump < best[0]:
                best = (jump, sol)
            if cand is base and jump <= 1.2:
                break
        if best is None or best[0] > self.MAX_IK_BRANCH_JUMP:
            return None
        return JointState(name=list(JOINTS), position=best[1])

    def plan_joint(
        self,
        goal,
        speed: float,
        start_positions: list[float] | None = None,
        *,
        attached_objects: list[Any] | None = None,
    ) -> list[dict] | None:
        if not self._ensure_ready() or goal is None or start_positions is None:
            return None
        from moveit_msgs.msg import Constraints, JointConstraint, RobotState
        from moveit_msgs.srv import GetMotionPlan
        from sensor_msgs.msg import JointState

        constraints = Constraints()
        sol = dict(zip(goal.name, goal.position))
        for name in JOINTS:
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(sol[name])
            jc.tolerance_above = self._goal_joint_tolerance
            jc.tolerance_below = self._goal_joint_tolerance
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)
        req = GetMotionPlan.Request()
        m = req.motion_plan_request
        m.group_name = "cs625_arm"
        if self._bounds:
            m.workspace_parameters.header.frame_id = "base_link"
            m.workspace_parameters.min_corner.x = self._bounds["x"][0]
            m.workspace_parameters.min_corner.y = self._bounds["y"][0]
            m.workspace_parameters.min_corner.z = self._bounds["z"][0]
            m.workspace_parameters.max_corner.x = self._bounds["x"][1]
            m.workspace_parameters.max_corner.y = self._bounds["y"][1]
            m.workspace_parameters.max_corner.z = self._bounds["z"][1]
        m.start_state = RobotState()
        m.start_state.joint_state = JointState(name=list(JOINTS), position=[float(v) for v in start_positions[:6]])
        if attached_objects is not None:
            m.start_state.attached_collision_objects = list(attached_objects)
        m.start_state.is_diff = False
        m.goal_constraints.append(constraints)
        m.num_planning_attempts = 6
        m.allowed_planning_time = 4.5
        m.max_velocity_scaling_factor = float(speed)
        m.max_acceleration_scaling_factor = float(speed)
        res = self._spin_future(self._plan.call_async(req), timeout_s=15.0)
        if res is None or res.motion_plan_response.error_code.val != 1:
            return None
        traj = res.motion_plan_response.trajectory.joint_trajectory
        return [
            {"q": list(pt.positions), "t": pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9}
            for pt in traj.points
        ]

    def plan_cartesian(
        self,
        xyz,
        quat,
        speed: float,
        start_positions: list[float] | None = None,
        avoid_collisions: bool = True,
        *,
        attached_objects: list[Any] | None = None,
    ) -> list[dict] | None:
        if not self._ensure_ready() or start_positions is None:
            return None
        from geometry_msgs.msg import Pose
        from moveit_msgs.msg import RobotState
        from moveit_msgs.srv import GetCartesianPath
        from sensor_msgs.msg import JointState

        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = (float(v) for v in xyz)
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = (float(v) for v in quat)
        req = GetCartesianPath.Request()
        req.header.frame_id = "world"
        req.start_state = RobotState()
        req.start_state.joint_state = JointState(name=list(JOINTS), position=[float(v) for v in start_positions[:6]])
        if attached_objects is not None:
            req.start_state.attached_collision_objects = list(attached_objects)
        req.start_state.is_diff = False
        req.group_name = "cs625_arm"
        req.link_name = "my_end_effector_link"
        req.waypoints = [pose]
        req.max_step = 0.003
        req.jump_threshold = 0.0
        req.avoid_collisions = bool(avoid_collisions)
        req.max_velocity_scaling_factor = float(speed)
        req.max_acceleration_scaling_factor = float(speed)
        res = self._spin_future(self._cart.call_async(req), timeout_s=15.0)
        if res is None or res.fraction < 0.98:
            return None
        traj = res.solution.joint_trajectory
        return [
            {"q": list(pt.positions), "t": pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9}
            for pt in traj.points
        ]

    def close(self) -> None:
        try:
            if self._executor is not None and self._node is not None:
                self._executor.remove_node(self._node)
            if self._node is not None:
                self._node.destroy_node()
        except Exception:
            pass
        self._node = None
        self._executor = None


@dataclass
class _PrefetchJob:
    key: str
    expected_start_q: list[float]
    target_signature: str
    submitted_monotonic: float
    future: concurrent.futures.Future
    plan_elapsed_s: float = 0.0


class MoveItPrefetcher:
    """线程安全、Fail-Closed 的 MoveIt 并行预规划调度器。"""

    def __init__(
        self,
        *,
        backend: Any | None = None,
        goal_joint_tolerance: float = 0.002,
        enabled: bool = True,
    ) -> None:
        self._enabled = bool(enabled)
        self._backend = backend if backend is not None else _RosMoveItBackend(goal_joint_tolerance)
        self._pool = concurrent.futures.ThreadPoolExecutor(max_workers=1, thread_name_prefix="moveit-prefetch")
        self._lock = threading.Lock()
        self._jobs: dict[str, _PrefetchJob] = {}
        self._hits = 0
        self._misses = 0
        self._total_saved_s = 0.0
        self._closed = False

    def submit(
        self,
        key: str,
        expected_start_q: list[float],
        target_signature: str,
        plan_fn: Callable[[Any], Any],
    ) -> bool:
        if not self._enabled or self._closed or not expected_start_q or len(expected_start_q) < 6:
            return False
        q6 = [float(v) for v in expected_start_q[:6]]
        job_box: list[_PrefetchJob | None] = [None]

        def _runner():
            t0 = time.monotonic()
            out = plan_fn(self._backend)
            if job_box[0] is not None:
                job_box[0].plan_elapsed_s = max(0.0, time.monotonic() - t0)
            return out

        with self._lock:
            old = self._jobs.pop(key, None)
            if old is not None and not old.future.done():
                old.future.cancel()
            fut = self._pool.submit(_runner)
            job = _PrefetchJob(
                key=key,
                expected_start_q=q6,
                target_signature=str(target_signature),
                submitted_monotonic=time.monotonic(),
                future=fut,
            )
            job_box[0] = job
            self._jobs[key] = job
        return True

    def consume(
        self,
        key: str,
        actual_start_q: list[float] | None,
        target_signature: str,
        *,
        max_joint_drift_rad: float = 0.015,
        max_age_s: float = 60.0,
        wait_timeout_s: float = 8.0,
    ) -> tuple[Any | None, str]:
        with self._lock:
            job = self._jobs.pop(key, None)
        if job is None:
            return None, "MISS_NOT_SUBMITTED"
        if str(target_signature) != job.target_signature:
            job.future.cancel()
            self._misses += 1
            return None, "MISS_TARGET_CHANGED"
        age = time.monotonic() - job.submitted_monotonic
        if age > float(max_age_s):
            job.future.cancel()
            self._misses += 1
            return None, f"MISS_STALE({age:.1f}s)"
        if actual_start_q is None or len(actual_start_q) < 6:
            job.future.cancel()
            self._misses += 1
            return None, "MISS_NO_ACTUAL_Q"
        drift = max(abs(float(a) - float(b)) for a, b in zip(actual_start_q[:6], job.expected_start_q))
        if drift > float(max_joint_drift_rad):
            job.future.cancel()
            self._misses += 1
            return None, f"MISS_START_DRIFT({math.degrees(drift):.2f}deg)"

        t_wait0 = time.monotonic()
        try:
            result = job.future.result(timeout=float(wait_timeout_s))
        except Exception as exc:
            self._misses += 1
            return None, f"MISS_WORKER_ERROR({type(exc).__name__})"
        waited = time.monotonic() - t_wait0
        if result is None:
            self._misses += 1
            return None, "MISS_PLAN_NONE"
        saved = max(0.0, job.plan_elapsed_s - waited)
        self._hits += 1
        self._total_saved_s += saved
        return result, f"HIT(plan={job.plan_elapsed_s:.2f}s, wait={waited:.2f}s, saved={saved:.2f}s)"

    def invalidate_all(self) -> None:
        with self._lock:
            for job in self._jobs.values():
                if not job.future.done():
                    job.future.cancel()
            self._jobs.clear()

    def stats(self) -> dict[str, Any]:
        return {
            "enabled": self._enabled,
            "hits": self._hits,
            "misses": self._misses,
            "total_saved_s": round(self._total_saved_s, 2),
        }

    def shutdown(self) -> None:
        if self._closed:
            return
        self._closed = True
        self.invalidate_all()
        try:
            # Close backend on the same worker thread that created the ROS 2 node
            fut = self._pool.submit(lambda: self._backend.close() if hasattr(self._backend, "close") else None)
            fut.result(timeout=2.0)
        except Exception:
            pass
        self._pool.shutdown(wait=False)


# ---------------------------------------------------------------------------
# High-level reusable prefetch plan builders for the 4 real-hardware windows
# ---------------------------------------------------------------------------

def _call_ik(planner: Any, xyz, quat, seed: list[float], safety_profile: str) -> Any:
    if isinstance(planner, _RosMoveItBackend):
        return planner.ik(xyz, quat, seed=seed, safety_profile=safety_profile)
    return planner.ik(xyz, quat, seed=seed)


def build_joint_prefetch_plan(
    planner: Any,
    xyz,
    quat,
    speed: float,
    start_q: list[float],
    *,
    safety_profile: str = "unloaded_observe",
) -> dict[str, Any] | None:
    goal = _call_ik(planner, xyz, quat, start_q, safety_profile)
    if goal is None:
        return None
    points = planner.plan_joint(goal, speed, start_q)
    if not points:
        return None
    return {"goal": goal, "points": points}


def build_single_shot_pre_grasp_prefetch_plan(
    planner: Any,
    *,
    grasp_xyz: np.ndarray,
    grasp_quat: tuple[float, float, float, float],
    pre_xyz: np.ndarray,
    high_above: np.ndarray,
    here_tcp: np.ndarray | None,
    here_quat: tuple[float, float, float, float] | None,
    start_q: list[float],
    cap_high: float,
    cap_mid: float,
    cap_low: float,
    approach_cfg: dict[str, Any] | None = None,
) -> dict[str, Any] | None:
    """复用 grasp_and_transit.compute_l_shaped_grasp_waypoints 唯一权威 L 型防擦碰入把路径。"""
    from pipeline.grasp_and_transit import compute_l_shaped_grasp_waypoints

    _ = (pre_xyz, high_above)
    l_pts = compute_l_shaped_grasp_waypoints(grasp_xyz, grasp_quat, approach_cfg)
    ha_xyz = l_pts["high_above_xyz"]
    pre_l_xyz = l_pts["pre_l_xyz"]
    backoff_bottom_xyz = l_pts["backoff_bottom_xyz"]
    grasp_final_xyz = l_pts["grasp_final_xyz"]
    slide_vel = float(l_pts["slide_vel"])
    cap_slide = min(float(cap_low), 0.035)

    segs: list[list[list[float]]] = []
    seg_caps: list[float] = []
    blend_radii: list[float] = []
    q_after_clear = [float(v) for v in start_q[:6]]

    if here_tcp is not None:
        horiz_gap = float(np.hypot(ha_xyz[0] - here_tcp[0], ha_xyz[1] - here_tcp[1]))
        if float(here_tcp[2]) < 0.60 and horiz_gap > 0.06:
            lift_pt = np.array([float(here_tcp[0]), float(here_tcp[1]), max(float(ha_xyz[2]) + 0.02, 0.65)], dtype=float)
            lift_ori = here_quat if here_quat is not None else grasp_quat
            p_lift = planner.plan_cartesian(lift_pt, lift_ori, 0.05, q_after_clear, avoid_collisions=False)
            if p_lift:
                segs.append([[float(v) for v in pt["q"][:6]] for pt in p_lift])
                seg_caps.append(min(cap_mid, 0.08))
                blend_radii.append(0.04)
                q_after_clear = [float(v) for v in p_lift[-1]["q"][:6]]

    high_seg_idx = len(segs)
    g_high = _call_ik(planner, ha_xyz, grasp_quat, q_after_clear, "unloaded_observe")
    p_high = planner.plan_joint(g_high, 0.25, q_after_clear) if g_high else None
    if not p_high:
        return None
    segs.append([[float(v) for v in pt["q"][:6]] for pt in p_high])
    seg_caps.append(cap_high)

    p_mid = planner.plan_cartesian(pre_l_xyz, grasp_quat, 0.06, p_high[-1]["q"], avoid_collisions=False)
    p_vert = planner.plan_cartesian(backoff_bottom_xyz, grasp_quat, 0.035, p_mid[-1]["q"], avoid_collisions=False) if p_mid else None
    p_slide = planner.plan_cartesian(grasp_final_xyz, grasp_quat, slide_vel, p_vert[-1]["q"], avoid_collisions=False) if p_vert else None
    if not (p_mid and p_vert and p_slide):
        return None

    segs.append([[float(v) for v in pt["q"][:6]] for pt in p_mid])
    seg_caps.append(cap_mid)
    blend_radii.append(0.035)

    segs.append([[float(v) for v in pt["q"][:6]] for pt in p_vert])
    seg_caps.append(cap_low)
    blend_radii.append(0.0)

    segs.append([[float(v) for v in pt["q"][:6]] for pt in p_slide])
    seg_caps.append(cap_slide)
    blend_radii.append(0.0)

    return {
        "segs": segs,
        "seg_caps": seg_caps,
        "blend_radii": blend_radii,
        "high_seg_idx": high_seg_idx,
    }


def build_two_anchor_transit_prefetch_plan(
    planner: Any,
    *,
    here_tcp: np.ndarray,
    grasp_quat: tuple[float, float, float, float],
    pre_insert_xyz: np.ndarray,
    pre_insert_quat: tuple[float, float, float, float],
    fallback_transit_xyz: np.ndarray,
    start_q: list[float],
    lift_clear_mm: float | None = None,
    above_pre_insert_mm: float | None = None,
    assembly_vel: float = 0.04,
    transit_vel: float = 0.20,
    attached_objects: list[Any] | None = None,
) -> dict[str, Any] | None:
    """复用 grasp_and_transit.build_high_corridor_carry_segments 唯一权威高走廊构造器（彻底消除 Trap-E 重复代码）。"""
    from pipeline.grasp_and_transit import build_high_corridor_carry_segments

    built = build_high_corridor_carry_segments(
        planner,
        here_tcp=here_tcp,
        grasp_quat=grasp_quat,
        pre_insert_xyz=pre_insert_xyz,
        pre_insert_quat=pre_insert_quat,
        fallback_transit_xyz=fallback_transit_xyz,
        start_q=start_q,
        obs_z=0.0,
        lift_clear_mm=lift_clear_mm,
        above_pre_insert_mm=above_pre_insert_mm,
        assembly_vel=assembly_vel,
        transit_vel=transit_vel,
        attached_objects=attached_objects,
        route_suffix="_prefetched",
    )
    if not built:
        return None
    return {
        "segs": built["segs"],
        "blend_radii": built["blend_radii"],
        "transit_until_seg": built["transit_until_seg"],
        "route_tag": built["route_tag"],
    }


def build_withdraw_to_standby_prefetch_plan(
    planner: Any,
    *,
    here_tcp: np.ndarray,
    active_axis: np.ndarray,
    withdraw_quat: tuple[float, float, float, float],
    safe_clear_mm: float,
    standby_pose: dict[str, Any] | None,
    max_joint_speed_cap: float,
    start_q: list[float],
) -> dict[str, Any] | None:
    from scipy.spatial.transform import Rotation as _R
    clear_m = max(float(safe_clear_mm) / 1000.0, 0.250)
    R_wd = _R.from_quat(np.asarray(withdraw_quat, dtype=float).reshape(4)).as_matrix()
    backoff_xyz = np.asarray(here_tcp, dtype=float) + R_wd @ np.array([0.010, 0.0, 0.0], dtype=float)
    retreat_xyz = backoff_xyz - np.asarray(active_axis, dtype=float) * clear_m
    q_init = [float(v) for v in start_q[:6]]
    p_backoff = planner.plan_cartesian(backoff_xyz, withdraw_quat, 0.03, q_init, avoid_collisions=False)
    q_after_bo = [float(v) for v in p_backoff[-1]["q"][:6]] if p_backoff else q_init
    p_retreat = planner.plan_cartesian(retreat_xyz, withdraw_quat, 0.05, q_after_bo, avoid_collisions=False)
    if not p_retreat:
        retreat_xyz = np.asarray(here_tcp, dtype=float) - np.asarray(active_axis, dtype=float) * clear_m
        p_backoff = None
        p_retreat = planner.plan_cartesian(retreat_xyz, withdraw_quat, 0.05, q_init, avoid_collisions=False)
    if not p_retreat:
        return None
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
        g_sb = _call_ik(planner, standby_pose["xyz"], standby_pose["quat"], q_after, "unloaded_observe")
        # Empty tool state (explicit attached_objects=[] ensures detached collision check during release)
        p_sb = planner.plan_joint(g_sb, 0.20, q_after, attached_objects=[]) if g_sb else None
        if p_sb:
            segs.append([[float(v) for v in pt["q"][:6]] for pt in p_sb])
            # 2026-12-29: Match execute_withdraw_to_standby soft empty-return cap (0.22 rad/s) so
            # post-release inertia stays safely below the untouched 25.0 N·m empty effort guard.
            seg_caps.append(min(float(max_joint_speed_cap or 0.20), 0.22))
            blend_radii.append(0.0)
            parked_standby = True
    return {
        "segs": segs,
        "seg_caps": seg_caps,
        "blend_radii": blend_radii,
        "parked_standby": parked_standby,
    }
