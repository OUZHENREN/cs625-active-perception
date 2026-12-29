#!/usr/bin/env python3
"""Execute pre-planned assembly chunks slowly, with visible dwell between chunks.

Assembly means grasp / insert / extract.  The input JSON chunks use the same
[name, points, time_from_start] layout as the temporary planners.

Example:
  python3 scripts/execute_assembly_chunks.py '/tmp/grasp_chunk*.json' \
      --time-scale 2.0 --dwell 1.0
  # simulation (same trajectory, different controller name):
  python3 scripts/execute_assembly_chunks.py '/tmp/grasp_chunk*.json' \
      --action /joint_trajectory_controller/follow_joint_trajectory
"""

from __future__ import annotations

import argparse
import glob
import json
import math
import pathlib
import signal
import subprocess
import sys
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint


# Driver status codes, for turning a bare failure into a cause.  These mirror
# eli_common_interface/msg/{SafetyMode,RobotMode}.msg; they are repeated here so
# the script still starts when only the repo overlay is sourced.
SAFETY_MODE_NAMES = {
    1: "NORMAL", 2: "REDUCED", 3: "PROTECTIVE_STOP", 4: "RECOVERY",
    5: "SAFEGUARD_STOP", 6: "SYSTEM_EMERGENCY_STOP", 7: "ROBOT_EMERGENCY_STOP",
    8: "VIOLATION", 9: "FAULT", 10: "VALIDATE_JOINT_ID", 11: "UNDEFINED",
    12: "AUTOMATIC_MODE_SAFEGUARD_STOP", 13: "SYSTEM_THREE_POSITION_ENABLING_STOP",
    14: "TP_THREE_POSITION_ENABLING_STOP",
}
ROBOT_MODE_NAMES = {
    -2: "UNKNOWN", -1: "NO_CONTROLLER", 0: "DISCONNECTED", 1: "CONFIRM_SAFETY",
    2: "BOOTING", 3: "POWER_OFF", 4: "POWER_ON", 5: "IDLE", 6: "BACKDRIVE",
    7: "RUNNING", 8: "UPDATING_FIRMWARE", 9: "WAITING_CALIBRATION",
}
# FollowJointTrajectory result error codes.
TRAJECTORY_ERROR_NAMES = {
    0: "SUCCESSFUL", -1: "INVALID_GOAL", -2: "INVALID_JOINTS",
    -3: "OLD_HEADER_TIMESTAMP", -4: "PATH_TOLERANCE_VIOLATED",
    -5: "GOAL_TOLERANCE_VIOLATED",
}

# Real-arm action name.  Simulation uses a differently named controller
# (/joint_trajectory_controller/follow_joint_trajectory, see
# cs625_bringup/config/sim_controllers.yaml); config/tasks/world_sim.yaml
# overrides it through this flag, so the default stays the real-robot contract.
DEFAULT_ACTION = "/arm_controller/follow_joint_trajectory"

# --- 2026-11-19 硬性安全闸（所有者要求：速度与行程不允许任何逾越）-----------------
# 执行器**不再信任计划文件里的时间戳**：它按这两个上限重新配时/拒绝执行。
# 2026-11-18 事故：一份关节行程 47.6° 的计划被直接下发，机械臂最终停在"2 倍指令位移"
# 的位置并越界（J1 128.7°、J6 156.8°），随后驱动失联。此后速度与行程由代码强制。
MAX_JOINT_SPEED_RAD_S = 0.10     # 非白名单近件/默认单关节速度上限 ≈ 5.7 °/s（原安全契约）
# 为什么提高：2.86°/s 时控制周期（8 ms）内只前进 0.023°，已接近伺服死区，
# 表现为「来回抖动」、累积落后；落后超过控制器的 0.2 rad 终点容差就会
# Aborted due to state tolerance violation（走不到终点）。5.7°/s 仍远低于
# 任何示教/装配需求，是原有速度的 2 倍。
MAX_JOINT_DELTA_RAD = 0.44       # 单个计划文件里任一关节的行程硬上限 = 25°

# 2026-12-27 所有者定案：装入空载安全换位白名单默认 0.30 rad/s（17.2°/s），带件硬锁 0.20 rad/s（加速度 0.12 rad/s²），取出全段 0.20 rad/s。
HARD_MAX_JOINT_SPEED_RAD_S = 0.30   # 装入空载安全换位硬上限 ≈ 17.2 °/s（所有者 2026-12-27 批准）
EXPLICIT_FAST_UNLOADED_MAX_RAD_S = 0.30  # 空载安全换位上限 ≈ 17.2 °/s
SAFE_TRANSIT_PHASES = (
    "observe:workpiece_coarse_efficient",
    "observe:tables",
    "observe:slot_coarse",
    "observe:slot_fine",
    "baseline",             # 已验证的中间换位点（z≈0.73，高位自由空间）
    "pre_grasp",            # 只覆盖"关节空间到预抓取位上方 200 mm"那一段；
                            # 最后 200 mm 由 move_tcp_linear.py 执行，不带 --phase，
                            # 因此仍然是 0.10
    "goto_park_pose",       # 一键回停车位（goto_park_pose.py）
    "goto_workpiece_coarse",  # 一键回工件粗观测位（goto_workpiece_coarse.py）
    # 2026-12-02 所有者：易拆装位（tool_change_pose）登记为安全区间。
    # 该段是纯自由空间换位：从粗观测位附近到拆装位，全程远离夹具与桌面，
    # 不含任何槽内下降/转平动作，因此不需要 25 度分段。
    # 注意：与 goto_slot_insert 不同——后者含槽内动作，已被审计移出白名单。
    "goto_tool_change_pose",
)
# 注：不得将 goto_slot_insert 放进 SAFE_TRANSIT_PHASES——其包含槽内下降与转平，
# 必须保留 0.10 rad/s 硬上限与 0.25 s 时间戳地板（2026-12-01 审计修正）。


EFFORT_LIMIT_EXIT_CODE = 20  # 独立退出码（15 已被 REFUSED_CONTACT 占用）
FORCE_GUARD_EXIT_CODE = 21   # 六维力接触卫士触发（2026-12-18）
JOINT_EFFORT_EXIT_CODE = 22  # 单关节力矩越限（2026-12-18）
SIGNAL_CANCEL_EXIT_CODE = 130  # 收到 SIGINT/SIGTERM 并已取消控制器目标

# KWR75D 三级保护校准值（18 N·m 额定 / 54 N·m 300% 机械安全过载；
# 实测 pre_insert 静态 |M|≈10.3 N·m，健康受扰插装峰值 13.4 N·m / 外力矩 4.6 N·m）：
KWR75_ABS_MOMENT_HARD_NM = 22.0
KWR75_DELTA_MOMENT_GUARD_NM = 10.0
KWR75_DELTA_FORCE_GUARD_N = 38.0
# Elite CS625 /joint_states.effort 实际为电机电流标度（J4 满幅约 12.7），不是 100 N·m：
WRIST_CURRENT_ABS_LIMIT = 10.5

# 各关节力矩上限（来自 /robot_description，2026-12-18 实测）：
#   shoulder 730 / elbow 430 / wrist 100 N·m。
# 为什么需要单关节闸：Σ|effort| 是"总量"指标，某一轴单独过载会被其它轴的余量稀释；
# 2026-12-18 真机 wrist_1 过载时总量没有第一时间越过阈值，事后才发现。
JOINT_EFFORT_LIMIT_NM = {
    "shoulder_pan_joint": 730.0, "shoulder_lift_joint": 730.0, "elbow_joint": 430.0,
    "wrist_1_joint": 100.0, "wrist_2_joint": 100.0, "wrist_3_joint": 100.0,
}


def wrist_current_violation(per_joint: dict[str, list[float]],
                            limit: float = WRIST_CURRENT_ABS_LIMIT,
                            hold: int = 3) -> str | None:
    """Elite CS625 腕部电机电流标度保护（避免 J4 在 12.7 饱和而 70 N·m 阈值永不触发）。"""
    if limit <= 0:
        return None
    for name in ("wrist_1_joint", "wrist_2_joint", "wrist_3_joint"):
        samples = per_joint.get(name) or []
        if len(samples) >= hold and min(samples[-hold:]) > limit:
            return f"{name} |effort|={min(samples[-hold:]):.2f} > 腕部安全限 {limit:.1f}（连续 {hold} 帧）"
    return None


def moment_violation(
    baseline_6d: list[float] | None,
    samples_6d: list[list[float]],
    *,
    abs_moment_nm: float = KWR75_ABS_MOMENT_HARD_NM,
    delta_moment_nm: float = KWR75_DELTA_MOMENT_GUARD_NM,
    delta_force_n: float = KWR75_DELTA_FORCE_GUARD_N,
    hold: int = 3,
) -> str | None:
    """KWR75D 独立力矩与外力硬截停检查（连续 hold 帧确认，防单点尖峰）。"""
    need = max(1, int(hold))
    if len(samples_6d) < need:
        return None
    recent = samples_6d[-need:]
    if abs_moment_nm > 0:
        m_norms = [math.sqrt(s[3] ** 2 + s[4] ** 2 + s[5] ** 2) for s in recent if len(s) >= 6]
        if len(m_norms) == need and all(v > abs_moment_nm for v in m_norms):
            return f"KWR75 |M_raw|={m_norms[-1]:.2f} N·m > {abs_moment_nm:.1f} N·m（连续 {need} 帧）"
    if baseline_6d and len(baseline_6d) >= 6:
        dm_norms = [
            math.sqrt(sum((float(s[i]) - float(baseline_6d[i])) ** 2 for i in range(3, 6)))
            for s in recent if len(s) >= 6
        ]
        if delta_moment_nm > 0 and len(dm_norms) == need and all(v > delta_moment_nm for v in dm_norms):
            return f"KWR75 |ΔM|={dm_norms[-1]:.2f} N·m > {delta_moment_nm:.1f} N·m（连续 {need} 帧）"
        df_norms = [
            math.sqrt(sum((float(s[i]) - float(baseline_6d[i])) ** 2 for i in range(3)))
            for s in recent if len(s) >= 3
        ]
        if delta_force_n > 0 and len(df_norms) == need and all(v > delta_force_n for v in df_norms):
            return f"KWR75 |ΔF|={df_norms[-1]:.1f} N > {delta_force_n:.1f} N（连续 {need} 帧）"
    return None


def compute_smooth_velocities(
    points: list[list[float]],
    times: list[float],
    speed_cap: float,
) -> list[list[float]]:
    """Compute C1/C2-smooth interior joint velocities (zero at start & end) bounded by speed_cap."""
    n = len(points)
    if n == 0:
        return []
    dof = len(points[0])
    vels = [[0.0] * dof for _ in range(n)]
    if n < 3:
        return vels
    cap = max(float(speed_cap), 1e-4)
    for i in range(1, n - 1):
        dt = max(float(times[i + 1]) - float(times[i - 1]), 1e-4)
        for j in range(dof):
            v = (float(points[i + 1][j]) - float(points[i - 1][j])) / dt
            # Clamp to speed cap and zero out at local extrema (monotonicity-preserving Fritsch-Carlson)
            d_prev = float(points[i][j]) - float(points[i - 1][j])
            d_next = float(points[i + 1][j]) - float(points[i][j])
            if d_prev * d_next <= 0.0:
                v = 0.0
            else:
                v = max(-cap, min(cap, v))
            vels[i][j] = v
    return vels


def joint_effort_violation(per_joint: dict[str, list[float]], frac: float,
                           limits: dict[str, float] | None = None,
                           hold: int = 2) -> str | None:
    """任一关节 |effort| 连续 hold 次超过 frac*上限 就返回原因字符串。

    per_joint: {关节名: [近期 |effort| 采样]}
    """
    if frac <= 0:
        return None
    table = limits or JOINT_EFFORT_LIMIT_NM
    for name, samples in per_joint.items():
        limit = table.get(name)
        if not limit or len(samples) < hold:
            continue
        recent = samples[-hold:]
        if min(recent) > frac * limit:
            return (f"{name} |effort|={min(recent):.1f} N·m > "
                    f"{frac * 100:.0f}% × {limit:.0f} = {frac * limit:.1f} N·m")
    return None


class ForceGuardParams:
    """插入段接触卫士参数（普通类，不用 dataclass：本模块会被测试用 importlib
    以合成模块名加载，dataclass 在那种加载方式下会因 sys.modules 缺项报错）。

    为什么需要它：插入是紧配合（实测侧向偏差 8.6 mm），位置控制下侧向顶到槽壁时
    关节力矩只缓慢上升，45 N·m 的看门狗要等很久；六维力对侧向接触灵敏一个量级。
    """

    def __init__(self, limit_n: float = 25.0, limit_fz_n: float = 15.0,
                 hold: int = 2) -> None:
        self.limit_n = float(limit_n)      # |ΔF| 向量模上限（N）
        self.limit_fz_n = float(limit_fz_n)  # ΔFz 上限（N，世界系近似下压方向）
        self.hold = int(hold)              # 连续 N 个采样超限才判（抗单点噪声）


def force_violation(baseline: list[float], samples: list[list[float]],
                    params: ForceGuardParams) -> str | None:
    """返回触发原因（字符串）或 None。samples 为 [(fx,fy,fz), ...] 的近期采样。

    连续 ``params.hold`` 个采样**全部**超限才触发（抗单点尖峰误停）。
    """
    if not baseline or not samples:
        return None
    base = [float(v) for v in baseline[:3]]
    need = max(1, int(params.hold))
    recent = samples[-need:]
    if len(recent) < need:
        return None
    deltas = [[float(sample[i]) - base[i] for i in range(3)] for sample in recent]
    norms = [math.sqrt(sum(d * d for d in delta)) for delta in deltas]
    if params.limit_n > 0 and all(n > params.limit_n for n in norms):
        last_d, last_n = deltas[-1], norms[-1]
        return (f"|ΔF|={last_n:.1f} N > {params.limit_n:.1f} N（连续 {need} 帧）"
                f"（Δ=({last_d[0]:+.1f},{last_d[1]:+.1f},{last_d[2]:+.1f})）")
    if params.limit_fz_n > 0 and all(abs(d[2]) > params.limit_fz_n for d in deltas):
        last_fz = abs(deltas[-1][2])
        return f"|ΔFz|={last_fz:.1f} N > {params.limit_fz_n:.1f} N（连续 {need} 帧）"
    return None


# 绝对力矩上限按负载工况分档（单一权威来源：config/tasks/common.yaml:safety_limits）：
#   空载 30 N·m（2026-12-29 所有者批准由 25 上调：远伸展 R=1.08–1.15 m 静态 Σ|effort|≈19.0，
#   0.05 rad/s 准静态向上回撤物理上需 25.1–25.2；KWR75 六维力与 J4<=10.5 保护不变）；
#   带件 45 N·m（2026-12-18 所有者批准；机器人自身保护 46）。
def _load_effort_abs_limit_nm() -> dict[str, float]:
    try:
        _scripts_dir = str(pathlib.Path(__file__).resolve().parent)
        if _scripts_dir not in sys.path:
            sys.path.insert(0, _scripts_dir)
        from safety_limits import load_effort_limits
        empty_cap, loaded_cap = load_effort_limits()
        return {"empty": float(empty_cap), "workpiece": float(loaded_cap)}
    except Exception:  # noqa: BLE001
        return {"empty": 30.0, "workpiece": 45.0}


EFFORT_ABS_LIMIT_NM = _load_effort_abs_limit_nm()


def detect_payload_profile() -> str:
    """按控制器实际负载质量判定力矩档位（empty 6.409 kg / workpiece 16.259 kg）。"""
    try:
        import sys as _sys
        _sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
        from set_payload import dashboard_payload
        text = dashboard_payload() or ""
        mass = float(str(text).split(":")[-1].strip())
        return "workpiece" if mass >= 10.0 else "empty"
    except Exception:  # noqa: BLE001
        return "empty"


def effort_absolute_cap(profile: str) -> float:
    """按负载工况返回绝对力矩上限；未知工况按空载（更严）。"""
    return EFFORT_ABS_LIMIT_NM.get((profile or "empty").lower(), EFFORT_ABS_LIMIT_NM["empty"])


def compute_effort_ceiling(
    max_effort: float,
    max_effort_rise: float,
    baseline: float,
) -> float | None:
    """结合绝对上限与相对基线增量，两者同时开启时取较严者，防止相对阈值屏蔽绝对红线。"""
    candidates: list[float] = []
    if max_effort > 0:
        candidates.append(float(max_effort))
    if max_effort_rise > 0:
        candidates.append(float(baseline) + float(max_effort_rise))
    return min(candidates) if candidates else None


# 绝对安全关节区间（弧度），统一读取 config/tasks/common.yaml:safety_limits。
_SCRIPTS_DIR = str(pathlib.Path(__file__).resolve().parent)
if _SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, _SCRIPTS_DIR)
from safety_limits import load_joint_limits_rad as _load_joint_limits_rad  # noqa: E402

SAFE_JOINT_LIMITS = _load_joint_limits_rad(profile="loaded")
UNLOADED_OBSERVE_LIMITS = _load_joint_limits_rad(profile="unloaded_observe")
MIN_SEGMENT_SEC = 0.25           # 每段最短时间，避免时间戳过密导致控制器插值抖动
REPO = pathlib.Path(__file__).resolve().parents[1]
LAST_COMMANDED = REPO / "runtime" / "last_commanded_pose.json"


def _resolve_limit_profile(phase: str = "", payload_profile: str = "empty") -> str:
    """分层安全区间解析：空载观测/NBV/常驻位/空载预抓允许 unloaded_observe（J5 ±150°），带件与抓插严守 loaded（J5 ±120°）。"""
    ph = (phase or "").strip()
    if payload_profile != "workpiece" and (
        ph.startswith(("observe:", "nbv:", "pre_grasp"))
        or ph in ("baseline", "standby", "standby_dual_table", "goto_workpiece_coarse", "goto_park_pose")
    ):
        return "unloaded_observe"
    return "loaded"


def check_joint_limits_violation(
    latest: dict[str, float],
    *,
    profile: str = "loaded",
) -> tuple[str, float, float, float] | None:
    """检查当前六轴是否超出分层绝对安全区间；越界时返回 (joint_name, value, low, high)。"""
    active = UNLOADED_OBSERVE_LIMITS if profile == "unloaded_observe" else SAFE_JOINT_LIMITS
    for name, low, high in active:
        value = latest.get(name)
        if value is not None and not (low <= value <= high):
            return (name, value, low, high)
    return None


def _arm_indices(names: list[str]) -> list[int]:
    return [j for j, n in enumerate(names) if "finger" not in n]


def govern_timestamps(data: dict, time_scale: float,
                      speed_cap: float = MAX_JOINT_SPEED_RAD_S,
                      min_segment_sec: float = MIN_SEGMENT_SEC) -> tuple[list[float], dict]:
    """按 speed_cap 重新配时：只会更慢，绝不会比计划更快。

    返回 (times, info)。times 已经乘过 time_scale（>=1，只会更慢）。
    speed_cap 由 resolve_speed_cap() 决定：默认 MAX_JOINT_SPEED_RAD_S，
    只有白名单阶段且调用方显式要求时才升到 HARD_MAX_JOINT_SPEED_RAD_S。
    """
    names = data["joint_names"]
    points = data["points"]
    idx = _arm_indices(names)
    times = [0.0]
    for i in range(1, len(points)):
        plan_dt = float(points[i]["t"]) - float(points[i - 1]["t"])
        dq = max(abs(points[i]["q"][j] - points[i - 1]["q"][j]) for j in idx)
        needed = dq / speed_cap
        times.append(times[-1] + max(plan_dt, needed, min_segment_sec))
    # 2026-11-20：治理器已经是速度的唯一权威（MAX_JOINT_SPEED_RAD_S 就是硬上限）。
    # 以前这里再乘 time_scale，调用方习惯性传 3.0，实际速度变成上限的 1/3
    # （J4 转 94° 要 98 s，所有者反馈"太慢"）。现在 time_scale 不再叠加。
    # 需要额外放慢时，让计划自己的时间戳更慢（缩放因子），而不是乘一个倍数。
    if time_scale > 1.0 + 1e-9:
        print(f"注意：--time-scale {time_scale} 自 2026-11-20 起不再叠加到速度上；"
              f"慢速请改计划时间戳或 --max-joint-speed（否则按治理上限执行）")
    info = {
        "plan_duration": float(points[-1]["t"]),
        "exec_duration": times[-1],
        "max_speed": max(
            (max(abs(points[i]["q"][j] - points[i - 1]["q"][j]) for j in idx)
             / (times[i] - times[i - 1]))
            for i in range(1, len(times))
        ) if len(times) > 1 else 0.0,
    }
    return times, info


def safe_transit_min_segment(phase: str) -> float:
    """安全换位段的时间戳地板。

    MIN_SEGMENT_SEC（0.25 s）是为了避免"时间戳过密导致控制器抖动"而设的**每段**
    地板。但 MoveIt 给出的轨迹点很密（160 点 / 16 s ≈ 0.1 s 一点），逐点套 0.25 s
    会把 16 s 的轨迹拉成 39 s——2026-11-24 实测"计划 15.6 s、墙钟 69 s"就是这么来的。
    换位段不接触任何东西，抖动风险低，地板降到 0.05 s；接触/装配段保持 0.25 s。
    """
    if phase.strip() in SAFE_TRANSIT_PHASES:
        return 0.05
    return MIN_SEGMENT_SEC


def safe_joint_limit_map(profile: str = "loaded") -> dict[str, tuple[float, float]]:
    """分层关节限位的 {关节名: (下限, 上限)} 视图（支持 loaded / unloaded_observe）。"""
    active = UNLOADED_OBSERVE_LIMITS if profile == "unloaded_observe" else SAFE_JOINT_LIMITS
    return {name: (low, high) for name, low, high in active}


def trajectory_within_safe_limits(data: dict, *, profile: str = "loaded") -> tuple[bool, str]:
    """下发前逐点检查轨迹是否在分层绝对安全关节区间内。

    返回 (ok, reason)。ok=False 时调用方拒绝下发（exit 19）——这是"下发前"的最后一道
    静态检查，与执行中的在线看门狗互为补充（短轨迹的看门狗可能一次都不跑）。
    """
    limits = safe_joint_limit_map(profile=profile)
    indices = _arm_indices(data["joint_names"])
    for index, point in enumerate(data["points"]):
        for j in indices:
            name = data["joint_names"][j]
            low, high = limits.get(name, (-math.inf, math.inf))
            value = float(point["q"][j])
            if not (low - 1e-9 <= value <= high + 1e-9):
                return False, (f"计划第 {index} 点 {name}="
                               f"{math.degrees(value):.1f}° 超出安全区间 "
                               f"[{math.degrees(low):.0f}, {math.degrees(high):.0f}]")
    return True, ""


def resolve_speed_cap(
    requested: float,
    phase: str,
    *,
    allow_fast_unloaded: bool = False,
) -> tuple[float, str]:
    """决定这次下发用多大的关节速度上限。

    规则（所有者 2026-11-24 / 2026-12-25 修订）：默认非白名单 0.10（5.7°/s）；
    SAFE_TRANSIT_PHASES 白名单默认上限 HARD_MAX_JOINT_SPEED_RAD_S（0.20 rad/s）；
    若所有者显式开启 allow_fast_unloaded=True，白名单空载阶段可提至 0.30 rad/s。
    """
    try:
        asked = float(requested)
    except (TypeError, ValueError):
        return MAX_JOINT_SPEED_RAD_S, f"非法请求 {requested!r}"
    if asked <= 0:
        return MAX_JOINT_SPEED_RAD_S, "默认"
    if asked < MAX_JOINT_SPEED_RAD_S - 1e-9:
        return asked, f"调用方请求更慢 {asked:.3f}"
    if phase.strip() not in SAFE_TRANSIT_PHASES:
        return MAX_JOINT_SPEED_RAD_S, f"阶段 {phase or '(空)'} 不在可提速白名单"
    ceiling = EXPLICIT_FAST_UNLOADED_MAX_RAD_S if allow_fast_unloaded else HARD_MAX_JOINT_SPEED_RAD_S
    cap = min(asked, ceiling)
    note = "安全换位段" if cap < ceiling - 1e-9 else (
        "安全换位段（手动空载0.30上限）" if allow_fast_unloaded else "安全换位段（硬上限）"
    )
    return cap, note


def split_plan(data: dict, max_delta_rad: float) -> list[dict]:
    """把超出行程上限的计划切成若干段，每段任一关节的累计行程 ≤ max_delta_rad。

    所有者 2026-11-19：超过 25° 硬闸、但终点仍在绝对角度区间内时，程序应自己分段执行，
    不该让人手工拆。做法：先把关节空间折线加密（每步 ≤ 半个上限），再贪心切段；
    相邻段共享边界点，因此拼起来与原轨迹完全重合（关节线性插值等分，几何一致）。
    """
    names = data["joint_names"]
    points = data["points"]
    idx = _arm_indices(names)
    if len(points) < 2:
        return [data]
    half = max_delta_rad * 0.5
    dense = [{"q": list(points[0]["q"]), "t": float(points[0]["t"])}]
    for prev, cur in zip(points, points[1:]):
        span = max(abs(cur["q"][j] - prev["q"][j]) for j in idx)
        steps = max(1, int(math.ceil(span / half)))
        for step in range(1, steps + 1):
            alpha = step / steps
            q = [prev["q"][i] + (cur["q"][i] - prev["q"][i]) * alpha
                 for i in range(len(prev["q"]))]
            dense.append({"q": q,
                          "t": float(prev["t"]) + (float(cur["t"]) - float(prev["t"])) * alpha})
    chunks = []
    start = 0
    while start < len(dense) - 1:
        base = dense[start]["q"]
        end = start + 1
        while end + 1 < len(dense):
            if max(abs(dense[end + 1]["q"][j] - base[j]) for j in idx) > max_delta_rad:
                break
            end += 1
        chunk_points = [{"q": list(dense[k]["q"]),
                         "t": float(dense[k]["t"]) - float(dense[start]["t"])}
                        for k in range(start, end + 1)]
        chunks.append({"joint_names": names, "points": chunk_points})
        start = end
    return chunks


def trajectory_contact_free(node, joint_names: list[str], samples: list[list[float]],
                            steps: int = 8):
    """在发送前逐点校验轨迹是否有接触（2026-11-20 所有者：这是绝对底线）。

    规划器已经抽检过，但自动分段会把一条轨迹切成多段，**每段都必须自己再过一遍**，
    不能因为"上游检查过"就跳过。返回 (ok, reason)：
      · ok=True  → 可以发；
      · ok=False → 有接触，拒绝发送；
      · ok=None  → /check_state_validity 不可用，调用方按"拒绝"处理（不做无验证的移动）。
    """
    from moveit_msgs.msg import RobotState
    from moveit_msgs.srv import GetStateValidity

    client = node.create_client(GetStateValidity, "/check_state_validity")
    if not client.wait_for_service(timeout_sec=5.0):
        return None, "/check_state_validity 不可用"
    count = max(2, int(steps))
    indices = sorted({int(round(i * (len(samples) - 1) / (count - 1)))
                      for i in range(count)})
    for index in indices:
        request = GetStateValidity.Request()
        request.group_name = "cs625_arm"
        state = RobotState()
        state.joint_state.name = list(joint_names)
        state.joint_state.position = [float(v) for v in samples[index]]
        request.robot_state = state
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=8.0)
        result = future.result()
        if result is None:
            return None, f"碰撞服务无响应（sample {index}）"
        if not result.valid and result.contacts:
            pairs = [(c.contact_body_1, c.contact_body_2) for c in result.contacts[:3]]
            return False, f"point {index} 接触 {pairs}"
        if not result.valid and not result.contacts:
            return False, f"point {index} 状态无效（无接触信息）"
    return True, ""


def plan_jobs(files, allow_large_move: bool = False,
              no_auto_split: bool = False,
              single_shot_phase: str = "",
              single_segment_within_safe: bool = False) -> tuple[list[tuple[str, dict]], int | None]:
    """读入计划文件并按需要自动分段。

    返回 (jobs, refused)。refused 非 None 时需要直接返回该退出码（用于 --no-auto-split）。
    glob.glob 返回的是**字符串**，这里统一转成 Path（2026-11-19 真机踩过：字符串没有
    read_text，导致执行器在第一步就崩、机械臂一步都没动）。
    """
    jobs: list[tuple[str, dict]] = []
    for raw_path in files:
        path = pathlib.Path(raw_path)
        data = json.loads(path.read_text(encoding="utf-8"))
        deltas = joint_deltas(data)
        worst_joint, worst_delta = max(deltas.items(), key=lambda kv: kv[1])
        # 2026-11-24 所有者批准：安全换位段（白名单）不自动分段。
        # 分段的真实作用是"每 ≤25° 停一次核对终点、把失控损失截在 25° 内"，
        # 它不改变路径（分段前后几何完全一致），因此"会不会撞"与分段无关。
        # 白名单里的段都是已验证的自由空间换位，且在线关节区间看门狗（JOINT_OUT_OF_RANGE）
        # 与整段到位复核仍然生效；接触/装配段保持 25° 自动分段不变。
        single_shot = single_shot_phase.strip() in SAFE_TRANSIT_PHASES
        # 2026-11-26 所有者批准：**终点全程落在绝对安全关节区间内时，不自动分段**。
        # 理由：分段不改变几何路径，只提供"每 ≤25° 停一次核对"的责任边界；
        # 当整条轨迹的每个采样点都已在 SAFE_JOINT_LIMITS 内、且碰撞校验通过时，
        # 在线关节区间看门狗（JOINT_OUT_OF_RANGE）+ 到位复核 + 逐点先验检查仍然生效，
        # 因此允许一次性执行。**区间外的目标仍然自动分段/拒绝**（该保护不变）。
        if (single_segment_within_safe and worst_delta > MAX_JOINT_DELTA_RAD + 1e-9):
            inside, why = trajectory_within_safe_limits(data)
            if inside:
                table = "  ".join(f"{n.replace('_joint', '')}={math.degrees(v):.1f}°"
                                  for n, v in deltas.items())
                print(f"[{path.name}] 终点全在绝对安全区间内：单关节最大行程 "
                      f"{math.degrees(worst_delta):.1f}° 一次性执行（不分段）。{table}")
                print("           仍生效：逐点先验区间检查 + 碰撞校验 + 在线看门狗 + 到位复核")
                jobs.append((str(path), data))
                continue
            print(f"[{path.name}] --single-segment-within-safe 被拒绝：{why} → 继续自动分段")
        if worst_delta <= MAX_JOINT_DELTA_RAD + 1e-9 or allow_large_move or single_shot:
            if single_shot and worst_delta > MAX_JOINT_DELTA_RAD + 1e-9:
                print(f"[{path.name}] 安全换位段 {single_shot_phase}：单关节行程 "
                      f"{math.degrees(worst_delta):.1f}° 一次性执行（不自动分段；"
                      f"在线关节区间看门狗 + 到位复核仍生效）")
            jobs.append((str(path), data))
            continue
        if no_auto_split:
            table = "  ".join(f"{n.replace('_joint','')}={math.degrees(v):.1f}°"
                              for n, v in deltas.items())
            print(
                f"REFUSED_LARGE_MOVE: {path.name} asks {worst_joint} to travel "
                f"{math.degrees(worst_delta):.1f}° (> {math.degrees(MAX_JOINT_DELTA_RAD):.0f}° "
                f"hard limit) and --no-auto-split was given.  Joint deltas: {table}.  "
                "Nothing was sent."
            )
            return jobs, 13
        chunks = split_plan(data, MAX_JOINT_DELTA_RAD)
        print(f"[{path.name}] 单关节行程 {math.degrees(worst_delta):.1f}° > "
              f"{math.degrees(MAX_JOINT_DELTA_RAD):.0f}°，**自动分 {len(chunks)} 段**执行"
              f"（每段 ≤{math.degrees(MAX_JOINT_DELTA_RAD):.0f}°）")
        for part, chunk in enumerate(chunks, 1):
            jobs.append((f"{path.name}#{part}/{len(chunks)}", chunk))
    return jobs, None


def joint_deltas(data: dict) -> dict[str, float]:
    """每个关节在整个计划里的**累计**行程（弧度）。

    2026-11-24 audit：旧实现用 |末点−起点| 净值做 25° 闸，"摆出去再摆回来"
    的大幅振荡计划可以绕过自动分段。累计行程才是"这个关节实际走了多远"。
    """
    names = data["joint_names"]
    points = data["points"]
    travel = {names[j]: 0.0 for j in _arm_indices(names)}
    for i in range(1, len(points)):
        for j in _arm_indices(names):
            travel[names[j]] += abs(points[i]["q"][j] - points[i - 1]["q"][j])
    return travel


def build_parser() -> argparse.ArgumentParser:
    """Build the CLI parser without touching ROS.

    Kept separate from main() so the argument contract can be tested without a
    ROS runtime; main() still owns every motion-related code path.
    """
    parser = argparse.ArgumentParser()
    parser.add_argument("pattern")
    parser.add_argument("--time-scale", type=float, default=1.0,
                        help="已废弃：速度由治理器（MAX_JOINT_SPEED_RAD_S）统一决定，"
                             "这个倍数不再叠加到配时上。<1 仍会被拒绝（历史教训："
                             "2026-10-30 把 0.5 当成'半速'，实际是双倍速并撞了工作台）。")
    parser.add_argument("--tail-fraction", type=float, default=0.0,
                        help="last fraction of the trajectory to run slower (0 disables)")
    parser.add_argument("--tail-scale", type=float, default=2.0,
                        help="extra time factor applied to the tail section")
    parser.add_argument("--verify-final", type=float, default=0.0,
                        help="rad; after success compare the measured joints to the last point")
    parser.add_argument("--dwell", type=float, default=1.0)
    parser.add_argument("--goal-tolerance", type=float, default=0.02)
    parser.add_argument("--max-start-offset", type=float, default=0.03,
                        help="refuse to execute if the trajectory start is far from the measured state")
    parser.add_argument("--max-wait", type=float, default=0.0,
                        help="optional hard cap (s); 0 = disabled, wait for the controller verdict")
    parser.add_argument("--fault-poll", type=float, default=0.2,
                        help="safety/robot mode polling period for early abort (s)")
    parser.add_argument("--wait-scale", type=float, default=1.0,
                        help="Multiply the wait budget. Gazebo on a CPU renderer "
                             "advances slower than wall time, so a simulation run "
                             "needs a larger budget or it gives up on a trajectory "
                             "that is still executing.")
    parser.add_argument("--no-motion-window", type=float, default=10.0,
                        help="seconds to wait for the first real joint motion before "
                             "reporting NO_MOTION; only applies to a trajectory that "
                             "actually asks the arm to move")
    parser.add_argument("--auto-recover", action="store_true", default=True,
                        help="when a chunk shows NO_MOTION while safety/robot modes "
                             "are healthy, re-send the external_control script once "
                             "and retry (2026-11-03: the reverse-control channel drops "
                             "silently and the arm then ignores accepted goals)")
    parser.add_argument("--no-auto-recover", dest="auto_recover", action="store_false")
    parser.add_argument("--launch-hold", type=float, default=1.2,
                        help="每段开头原地保持的秒数，给伺服启动留时间（默认 1.2，0=关闭）")
    parser.add_argument("--skip-effort-guard", action="store_true",
                        help="跳过 Σ|effort| 绝对闸。**只允许仿真用**：gz 在位置接口下报的"
                             "effort 是位置伺服约束力的副产物（实测腕部恰好卡在 100 N·m 上限），"
                             "静态就有 29.4 N·m，不能当负载判据；真机绝不可跳过")
    parser.add_argument("--skip-command-sync", action="store_true",
                        help="跳过下发前的控制器记忆校正（不推荐）")
    parser.add_argument("--allow-large-move", action="store_true",
                        help="不自动分段，直接一次性下发（默认会自动分段）。加这个参数前"
                             "必须已打印 6 个关节角并得到所有者明确同意（AGENTS 安全红线）")
    parser.add_argument("--skip-contact-check", action="store_true",
                        help="跳过发送前的逐点碰撞校验（**不推荐**，默认每段都校验）")
    parser.add_argument("--phase", default="",
                        help="阶段名；只有 SAFE_TRANSIT_PHASES 白名单里的阶段才允许提速")
    parser.add_argument(
        "--max-effort-rise", type=float, default=0.0,
        help="力矩看门狗（相对基线）：执行中 6 轴 |effort| 之和比动作开始时的基线"
             "高出该值并连续确认即取消。适合姿态本身就让静态力矩很高的场合"
             "（2026-12-01 实测：平放 9.6、倾斜 21.8）。0 表示不启用，改用绝对阈值")
    parser.add_argument(
        "--max-effort", type=float, default=None,
        help="力矩看门狗：6 轴 |effort| 之和超过该值并连续确认即取消轨迹。"
             "不给时按 --payload-profile 读取 common.yaml（空载 30 / 带件 45）；"
             "显式给值则以显式值为准（正常换位约 10–25，2026-12-01 卡死时为 46）")
    parser.add_argument(
        "--payload-profile", default=None, choices=["empty", "workpiece"],
        help="负载工况：决定绝对力矩上限（读取 common.yaml：empty=30 N·m，workpiece=45 N·m）。"
             "不给时按控制器实际 payload 自动判定（≥10 kg 视为带件）")
    parser.add_argument("--force-guard-n", type=float, default=0.0,
                        help="六维力接触卫士：|ΔF|（相对动作前基线）超过该值并连续确认即取消轨迹。"
                             "0=关闭；插入/扶正建议 20–30 N（2026-12-18）")
    parser.add_argument("--force-guard-fz-n", type=float, default=0.0,
                        help="六维力接触卫士：|ΔFz|（世界系，近似下压方向）超过该值即取消。0=关闭")
    parser.add_argument("--force-guard-hold", type=int, default=2,
                        help="六维力接触卫士连续确认采样数（默认 2）")
    parser.add_argument("--abs-moment-limit", type=float, default=KWR75_ABS_MOMENT_HARD_NM,
                        help="KWR75 绝对力矩硬截停上限（N·m，默认 22.0；0=关闭）")
    parser.add_argument("--delta-moment-limit", type=float, default=KWR75_DELTA_MOMENT_GUARD_NM,
                        help="KWR75 增量力矩硬截停上限（N·m，默认 10.0；0=关闭）")
    parser.add_argument("--wrist-current-limit", type=float, default=WRIST_CURRENT_ABS_LIMIT,
                        help="Elite 腕部电流标度硬上限（默认 10.5；0=关闭）")
    parser.add_argument("--joint-effort-frac", type=float, default=0.70,
                        help="单关节力矩闸：任一关节 |effort| 超过该比例的上限即取消"
                             "（默认 0.70；上限 肩730/肘430/腕100 N·m）。0=关闭")
    parser.add_argument("--max-joint-speed", type=float, default=MAX_JOINT_SPEED_RAD_S,
                        help=f"请求的关节速度上限（rad/s）；默认 {MAX_JOINT_SPEED_RAD_S}，"
                             f"默认安全换位上限 {HARD_MAX_JOINT_SPEED_RAD_S}")
    parser.add_argument("--allow-fast-unloaded", action="store_true",
                        help="显式放行空载白名单阶段至 0.30 rad/s（仅限所有者手动切档/命令行显式授权）")
    parser.add_argument("--single-segment-within-safe", action="store_true", default=True,
                        help="终点全程落在绝对安全关节区间内且碰撞校验通过时，不自动分段"
                             "直接一次性执行（2026-12-21 所有者定案默认启用：有 MoveIt plan 即可，"
                             "永久去除 25° 分段；在线看门狗、速度治理、力矩/六维力卫士、逐点区间检查"
                             "与到位复核全部保留）。")
    parser.add_argument("--force-auto-split", dest="single_segment_within_safe", action="store_false",
                        help="恢复历史 25° 自动分段执行（覆盖默认单段模式）")
    parser.add_argument("--no-auto-split", action="store_true",
                        help="超过 25° 行程时拒绝而不是自动分段（默认分段，见 split_plan）")
    parser.add_argument("--action", default=DEFAULT_ACTION,
                        help="FollowJointTrajectory action name; the real-arm "
                             "controller by default, overridden for simulation "
                             f"(default: {DEFAULT_ACTION})")
    return parser


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    args = build_parser().parse_args(argv)
    # 2026-12-15：绝对力矩上限按负载工况分档；不给 --max-effort 时在这里落成数值。
    # （第一版把这段放在了 main() 里，锚点没匹配上 -> args.max_effort 一路是 None，
    #   阶段 1 里 `if max_effort > 0` 抛 TypeError，轨迹跑到第一段就崩停。）
    # 2026-12-18：以前默认 "empty"，于是"工件还在爪上"时执行器也用 25 N·m 的上限，
    # 抬升/退出必被 EFFORT_LIMIT 拦下（真机两次就是这样失败的）。改为不显式指定时
    # 读控制器实际负载：≥10 kg（empty 6.4 / workpiece 16.26）判为带件。
    if args.payload_profile is None:
        args.payload_profile = detect_payload_profile()
    if args.max_effort is None:
        args.max_effort = effort_absolute_cap(args.payload_profile)
    print(f"[力矩上限] {args.max_effort:.1f} N·m（payload profile = {args.payload_profile}）")
    if args.time_scale < 1.0:
        raise SystemExit(
            f"REFUSED: --time-scale {args.time_scale} would play the trajectory "
            "FASTER than planned (<1 multiplies timestamps down). Use >= 1.0; "
            "larger is slower."
        )
    return args


def resend_external_script(timeout: float = 30.0) -> bool:
    """Re-send the robot's external_control script (restores the reverse ports).

    Measured 2026-11-03 (twice): after a protective stop the three reverse-control
    connections are gone while safety_mode/robot_mode still look healthy; the
    controller accepts goals and the arm never moves.  The service that fixes it
    is /io_and_status_controller/resend_external_script.
    """
    command = ["ros2", "service", "call",
               "/io_and_status_controller/resend_external_script",
               "std_srvs/srv/Trigger", "{}"]
    try:
        done = subprocess.run(command, capture_output=True, text=True, timeout=timeout)
    except (OSError, subprocess.TimeoutExpired):
        return False
    text = (done.stdout or "") + (done.stderr or "")
    return "success=True" in text


def reverse_ports_up() -> bool:
    try:
        out = subprocess.run(["ss", "-tn"], capture_output=True, text=True,
                             timeout=5).stdout
    except (OSError, subprocess.TimeoutExpired):
        return False
    estab = [line for line in out.splitlines() if line.startswith("ESTAB")]
    return all(any(f":5000{port} " in line for line in estab) for port in ("1", "3", "4"))


def main() -> int:
    sys.stdout.reconfigure(line_buffering=True)
    args = parse_args()
    files = sorted(glob.glob(args.pattern))
    if not files:
        print("NO_CHUNKS")
        return 2

    rclpy.init()
    node = Node("execute_assembly_chunks")
    client = ActionClient(node, FollowJointTrajectory, args.action)
    if not client.wait_for_server(timeout_sec=10.0):
        print("NO_ACTION_SERVER")
        return 3

    # Defence in depth: refuse a trajectory whose first point is far from the
    # measured joint state.  Executing such a trajectory makes the arm snap
    # back to the stale start pose (this caused a visible oscillation).
    from sensor_msgs.msg import JointState

    latest: dict[str, float] = {}
    efforts: list[float] = []
    joint_efforts: dict[str, list[float]] = {k: [] for k in JOINT_EFFORT_LIMIT_NM}
    joint_peak: dict[str, float] = {k: 0.0 for k in JOINT_EFFORT_LIMIT_NM}

    def _on_joints(msg: JointState) -> None:
        latest.update(dict(zip(msg.name, msg.position)))
        effort = dict(zip(msg.name, msg.effort))
        order = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                 "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
        if all(k in effort for k in order):
            values = [effort[k] for k in order]
            if all(math.isfinite(v) and abs(v) < 1.0e4 for v in values):
                efforts.append(sum(abs(v) for v in values))
                for name, value in zip(order, values):
                    bucket = joint_efforts.setdefault(name, [])
                    bucket.append(abs(float(value)))
                    del bucket[:-64]
                    joint_peak[name] = max(joint_peak.get(name, 0.0), abs(float(value)))
        del efforts[:-64]  # keep only the newest window

    def robot_status_snapshot() -> dict:
        """抓一次 safety_mode / robot_mode，用于给 EFFORT_DEAD 定性。

        只报"力矩死流"无法区分：保护停止（safety_mode 变了）、模式切换
        （robot_mode 复归）还是单纯话题掉线——三者处置完全不同。
        """
        snapshot: dict = {}
        try:
            from eli_common_interface.msg import RobotMode, SafetyMode
        except Exception as error:  # noqa: BLE001
            return {"note": f"status msg unavailable: {error}"}

        captured: dict = {}

        def _on_safety(msg) -> None:
            captured["safety"] = int(getattr(msg, "mode", -1))

        def _on_mode(msg) -> None:
            captured["mode"] = int(getattr(msg, "mode", -1))

        # 这两个话题是 transient_local（latched）：用默认 volatile 订阅收不到
        # 历史的那一条，只有状态变化时才可能收到。必须显式声明 durability。
        from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                               ReliabilityPolicy)
        latched = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        subs = [
            node.create_subscription(SafetyMode, "/io_and_status_controller/safety_mode",
                                     _on_safety, latched),
            node.create_subscription(RobotMode, "/io_and_status_controller/robot_mode",
                                     _on_mode, latched),
        ]
        # 这两个话题是"状态变化时发布 + 低频重发"，1.5 s 有时抓不到（实测 3 s 更稳）
        deadline = time.time() + 3.0
        while time.time() < deadline and len(captured) < 2:
            rclpy.spin_once(node, timeout_sec=0.1)
        for sub in subs:
            node.destroy_subscription(sub)
        return captured or {"note": "no safety/mode samples within 3 s"}

    def effort_alive() -> tuple[str, float]:
        """The torque interface must show a plausible load before any motion.

        On 2026-11-03 a controller switch left the effort interface reading ~0 N
        while the arm was carrying a 6.8 kg part; every contact detector would
        then silently see nothing, and the run collided with the fixture.  A dead
        stream reads < 1.0; a loaded arm reads >= 8 on joint 2 alone.

        2026-11-18: the old version waited a fixed 0.8 s and reported
        ``EFFORT_DEAD`` whenever fewer than 10 samples had arrived.  With many
        participants (driver + several move_group + recorder + camera + panel) DDS
        discovery can take longer than that, so the gate fired with
        ``peak 0.000`` while the stream was actually alive (measured separately:
        Σ|effort| = 8.44 at the same moment).  The two situations need different
        actions, so they are now distinguished:

            "dead"    — samples arrived, but the load stays below 1.0  → real fault
            "unknown" — no samples at all (DDS discovery / no /joint_states) → retry
            "alive"   — plausible load observed

        It now waits for the first sample (up to 5 s) and only then requires a
        real window, instead of assuming 0.8 s is always enough.
        """
        first_deadline = time.time() + 5.0
        while not efforts and time.time() < first_deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        if not efforts:
            return "unknown", 0.0
        window_deadline = time.time() + 1.5
        while len(efforts) < 10 and time.time() < window_deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        if len(efforts) < 10:
            return "unknown", 0.0
        recent = efforts[-16:]
        peak = float(max(recent))
        return ("alive" if peak >= 1.0 else "dead"), peak

    node.create_subscription(JointState, "/joint_states", _on_joints, 10)
    # 2026-12-22：全流程常驻只读订阅 /ft_sensor/wrench（6D 力+力矩），
    # 即使未传 --force-guard-n，只要传感器在线就强制守住 |M_raw| ≤ 22 N·m 红线。
    wrenches: list[list[float]] = []
    wrenches_6d: list[list[float]] = []
    try:
        from geometry_msgs.msg import WrenchStamped

        def _on_wrench(msg) -> None:
            f = msg.wrench.force
            t = msg.wrench.torque
            wrenches.append([float(f.x), float(f.y), float(f.z)])
            wrenches_6d.append([float(f.x), float(f.y), float(f.z),
                                float(t.x), float(t.y), float(t.z)])
            del wrenches[:-200]
            del wrenches_6d[:-200]

        node.create_subscription(WrenchStamped, "/ft_sensor/wrench", _on_wrench, 50)
    except Exception:
        pass

    # 注册 SIGINT/SIGTERM 处理器：任务被强停时立刻取消当前 FollowJointTrajectory 目标，
    # 绝不让孤儿轨迹留在 arm_controller 里盲跑（2026-12-21 撞击事故根因修复）。
    active_goal_box: dict[str, object] = {"handle": None, "signaled": 0}

    def _on_terminate_signal(signum, _frame):
        active_goal_box["signaled"] = int(signum)
        h = active_goal_box.get("handle")
        if h is not None:
            try:
                print(f"\n[SAFETY_SIGNAL] 收到信号 {signum}，正在同步取消 arm_controller 轨迹目标...")
                cancel_fut = h.cancel_goal_async()
                t_c = time.time() + 2.5
                while not cancel_fut.done() and time.time() < t_c:
                    rclpy.spin_once(node, timeout_sec=0.05)
                print("[SAFETY_SIGNAL] 已下发 CancelGoal 回执。")
            except Exception as exc:
                print(f"[SAFETY_SIGNAL] CancelGoal 异常: {exc}")

    try:
        signal.signal(signal.SIGINT, _on_terminate_signal)
        signal.signal(signal.SIGTERM, _on_terminate_signal)
    except ValueError:
        pass
    probe_deadline = time.time() + 3.0
    while not latest and time.time() < probe_deadline:
        rclpy.spin_once(node, timeout_sec=0.1)

    def first_point_far(data) -> float:
        if not latest:
            return 0.0
        worst = 0.0
        for i, name in enumerate(data["joint_names"]):
            if name in latest:
                worst = max(worst, abs(data["points"][0]["q"][i] - latest[name]))
        return worst

    # Robot state, so that "the goal was accepted and then nothing happened" can
    # name its cause.  A protective stop, a powered-off robot and a missing
    # external-control script all look identical to an action client: the goal is
    # accepted (REJECTED would mean otherwise) and the result never arrives.
    state: dict[str, int] = {}

    def _status(name: str):
        def _callback(message) -> None:
            state[name] = int(message.mode)
        return _callback

    try:
        from eli_common_interface.msg import RobotMode, SafetyMode
        from rclpy.qos import DurabilityPolicy, QoSProfile

        # These two topics are latched (TRANSIENT_LOCAL) and published on change;
        # a volatile subscription never receives the current value, which is why
        # this probe used to print safety_mode=? and could not notice an E-stop.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(
            SafetyMode, "/io_and_status_controller/safety_mode", _status("safety"),
            latched)
        node.create_subscription(
            RobotMode, "/io_and_status_controller/robot_mode", _status("robot"),
            latched)
    except Exception as exc:  # driver messages are an underlay dependency
        print(f"robot-state probe unavailable ({exc}); failures report raw status only")

    # Protective-stop marker (2026-11-03 collision): a protective stop drops the
    # reverse-control channel, so the NEXT move would look like NO_MOTION and the
    # auto-recovery would silently resend the script and retry -- straight back
    # into whatever just collided.  The marker makes the executor refuse to
    # auto-recover within 60 s of a protective stop: the operator must look.
    estop_marker = pathlib.Path("/tmp/teaching_estop_marker.json")
    recent_estop = False
    try:
        if estop_marker.exists():
            marker = json.loads(estop_marker.read_text())
            if time.time() - float(marker.get("t", 0.0)) < 60.0:
                recent_estop = True
                print(f"recent protective stop ({marker.get('reason', '?')}); "
                      "auto-recovery is disabled -- operator review required")
    except (OSError, ValueError):
        pass

    def robot_state_text() -> str:
        safety = state.get("safety", "?")
        robot = state.get("robot", "?")
        return (f"safety_mode={safety}({SAFETY_MODE_NAMES.get(safety, '?')}) "
                f"robot_mode={robot}({ROBOT_MODE_NAMES.get(robot, '?')})")

    def _peak_line() -> str:
        return " ".join(f"{n.split('_')[0]}{n.split('_')[1][:2]}={joint_peak[n]:.0f}"
                        for n in JOINT_EFFORT_LIMIT_NM if joint_peak.get(n))

    # --- 2026-11-19 硬闸 1：单关节行程（超限自动分段，不再让人手工拆）---
    jobs, refused = plan_jobs(files, allow_large_move=args.allow_large_move,
                              single_segment_within_safe=args.single_segment_within_safe,
                              no_auto_split=args.no_auto_split,
                              single_shot_phase=args.phase)
    if refused is not None:
        return refused

    for index, (path, data) in enumerate(jobs, 1):
        # --- 2026-11-19 硬闸 2：速度（不信任计划时间戳，按上限重新配时）---
        speed_cap, cap_note = resolve_speed_cap(
            args.max_joint_speed,
            args.phase,
            allow_fast_unloaded=bool(getattr(args, "allow_fast_unloaded", False) and args.payload_profile != "workpiece"),
        )
        governed, gov = govern_timestamps(
            data, args.time_scale, speed_cap,
            min_segment_sec=safe_transit_min_segment(args.phase))
        print(f"[{index}/{len(jobs)}] speed governor: plan {gov['plan_duration']:.2f}s -> "
              f"exec {gov['exec_duration']:.2f}s, max joint speed "
              f"{gov['max_speed']:.3f} rad/s ({math.degrees(gov['max_speed']):.1f}°/s, "
              f"cap {speed_cap:.3f} [{cap_note}])")
        if gov["max_speed"] > speed_cap + 1e-6:
            print(f"REFUSED_SPEED: governed trajectory still exceeds the cap; nothing sent.")
            return 14

        # --- 2026-11-24 硬闸 2.5：下发前全轨迹点分层安全区间检查 ---
        limit_profile = _resolve_limit_profile(args.phase, args.payload_profile)
        in_range, reason = trajectory_within_safe_limits(data, profile=limit_profile)
        if not in_range:
            print(f"REFUSED_OUT_OF_RANGE_PLAN: {reason}；不下发")
            return 19

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = data["joint_names"]
        # 2026-11-20：每段开头加一个"保持原地"的死区（默认 1.2 s）。
        # 机械臂从静止起步有约 1.0–1.5 s 的伺服启动延迟；速度提到 5.7°/s 后，
        # 25° 的段只有 4.4 s，延迟占比过大 → 控制器在 t≈1.5 s 检查时发现
        # "目标已在动、机械臂还没动"，判 PATH_TOLERANCE_VIOLATED 直接中止
        # （2026-11-20 21:12 任务⑪ 就是这样失败的）。
        # 开头保持不动后，这段时间期望位置与实际位置都是静止，检查必然通过。
        lead = max(0.0, float(args.launch_hold))
        raw_q_list = [list(point["q"]) for point in data["points"]]
        smooth_vels = compute_smooth_velocities(raw_q_list, governed, speed_cap)
        if lead > 0.0:
            hold = JointTrajectoryPoint()
            hold.positions = list(data["points"][0]["q"])
            hold.velocities = [0.0] * len(hold.positions)
            hold.time_from_start = Duration(sec=0, nanosec=0)
            goal.trajectory.points.append(hold)
        for point, stamp, vel in zip(data["points"], governed, smooth_vels):
            message = JointTrajectoryPoint()
            message.positions = point["q"]
            message.velocities = vel
            shifted = stamp + lead
            message.time_from_start = Duration(
                sec=int(shifted), nanosec=int((shifted - int(shifted)) * 1e9)
            )
            goal.trajectory.points.append(message)
        # Slow the final approach instead of splitting the trajectory into
        # chunks: the tail keeps the same geometry (smooth) but has more time, so
        # contact and settling happen at low speed while the path stays single.
        if args.tail_fraction > 0.0 and args.tail_scale > 1.0:
            last_time = (goal.trajectory.points[-1].time_from_start.sec
                         + goal.trajectory.points[-1].time_from_start.nanosec * 1e-9)
            tail_start = last_time * (1.0 - args.tail_fraction)
            for message in goal.trajectory.points:
                now = (message.time_from_start.sec
                       + message.time_from_start.nanosec * 1e-9)
                if now > tail_start:
                    stretched = tail_start + (now - tail_start) * args.tail_scale
                    message.time_from_start = Duration(
                        sec=int(stretched), nanosec=int((stretched - int(stretched)) * 1e9))
        last_pt = goal.trajectory.points[-1]
        scaled_total = last_pt.time_from_start.sec + last_pt.time_from_start.nanosec * 1e-9
        # Tolerances (2026-11-05): a goal that carried only a POSITION tolerance left the
        # velocity tolerance at its zero default, so a trajectory that finished with a
        # residual tracking velocity (measured: 0.001 rad on elbow) was reported as
        # GOAL_TOLERANCE_VIOLATED even though the arm had completed the move.  Both
        # tolerances are now explicit, and a generous path tolerance stops the controller
        # from aborting on transient deviations along the way.
        for name in data["joint_names"]:
            tolerance = JointTolerance()
            tolerance.name = name
            tolerance.position = args.goal_tolerance
            tolerance.velocity = max(0.05, args.goal_tolerance * 5.0)
            goal.goal_tolerance.append(tolerance)

            path_tolerance = JointTolerance()
            path_tolerance.name = name
            path_tolerance.position = max(0.15, args.goal_tolerance * 10.0)
            path_tolerance.velocity = 1.0
            goal.path_tolerance.append(path_tolerance)

        # +5 s, not +25: the controller must say "I did not make it" quickly.
        goal.goal_time_tolerance = Duration(sec=int(scaled_total + 5))

        # 2026-11-20 硬闸 0：下发前校正"控制器记忆位置"。
        # 人手拖动机械臂后，控制器记忆仍停在旧目标；此时重连/重发脚本会让它
        # 全速冲向旧位置（当天三次事故）。这里在**静止状态、下发之前**把记忆
        # 对齐到实测位置，所以不需要所有者手动归位。
        sync = pathlib.Path(__file__).resolve().parent / "sync_command_position.py"
        if sync.exists() and not args.skip_command_sync:
            check = subprocess.run([sys.executable, str(sync)],
                                   capture_output=True, text=True, timeout=120)
            if check.returncode == 1:      # 需要校正
                print("控制器记忆与实际位置不一致，先校正（旧记忆会被作废）：")
                for line in (check.stdout or "").strip().splitlines()[-3:]:
                    print("  " + line)
                fix = subprocess.run([sys.executable, str(sync), "--apply", "--hold-only"],
                                     capture_output=True, text=True, timeout=180)
                for line in (fix.stdout or "").strip().splitlines()[-4:]:
                    print("  " + line)
                if fix.returncode != 0:
                    print("命令位置零位移同步失败（禁止自动失活/重发）；请人工检查现场并运行任务 ⑭ rehang_after_manual.py")
                    return 18
        offset = first_point_far(data)
        if offset > args.max_start_offset:
            print(
                f"FIRST_POINT_FAR offset={offset:.3f} rad > {args.max_start_offset}; "
                "refusing to execute a stale trajectory"
            )
            return 7
        if args.skip_effort_guard:
            print("[力矩闸] 已跳过（--skip-effort-guard：仿真位置接口下 effort 不是负载量）")
        effort_state, peak = effort_alive()
        effort_baseline = float(peak)   # 动作开始前的静态负载，供 --max-effort-rise 使用
        force_guard = ForceGuardParams(limit_n=args.force_guard_n,
                                        limit_fz_n=args.force_guard_fz_n,
                                        hold=max(1, args.force_guard_hold))
        force_baseline: list[float] = []
        wrench_baseline_6d: list[float] = []
        if len(wrenches_6d) < 5:
            deadline = time.time() + (2.0 if (force_guard.limit_n > 0 or force_guard.limit_fz_n > 0) else 0.5)
            while len(wrenches_6d) < 8 and time.time() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
        if len(wrenches_6d) >= 3:
            tail6 = wrenches_6d[-20:]
            wrench_baseline_6d = [sum(col) / len(tail6) for col in zip(*tail6)]
            if force_guard.limit_n > 0 or force_guard.limit_fz_n > 0:
                force_baseline = wrench_baseline_6d[:3]
                print(f"[六维力卫士] 基线 F=({force_baseline[0]:.1f},{force_baseline[1]:.1f},"
                      f"{force_baseline[2]:.1f}) N M=({wrench_baseline_6d[3]:.2f},{wrench_baseline_6d[4]:.2f},"
                      f"{wrench_baseline_6d[5]:.2f}) N·m｜红线 |M_raw|≤{args.abs_moment_limit:.1f} / "
                      f"|ΔM|≤{args.delta_moment_limit:.1f} / |ΔF|≤{force_guard.limit_n:.0f} N")
        elif force_guard.limit_n > 0 or force_guard.limit_fz_n > 0:
            print("[六维力卫士] 没有 /ft_sensor/wrench 采样 → 本段不启用（回落到力矩看门狗）")
        if effort_state != "alive":
            # 记录失败瞬间的机器人状态：只报"力矩死流"无法区分是保护停止、
            # 模式切换还是话题掉线，而这三者的处置完全不同。
            status = robot_status_snapshot()
            if effort_state == "unknown":
                print(
                    "EFFORT_UNKNOWN: no /joint_states samples arrived while probing "
                    "(DDS discovery or a dead publisher), so the load cannot be "
                    f"judged.  Nothing was executed.  robot_status={status}"
                )
                return 12
            print(
                f"EFFORT_DEAD: the torque interface shows no plausible load "
                f"(peak {peak:.3f}); every contact detector would be blind, so "
                "this trajectory is refused.  Restart the driver stack and "
                f"re-check before moving again.  robot_status={status}"
            )
            return 11
        # --- 2026-11-20 硬闸 3：发送前逐点碰撞校验（每段独立校验，不信任上游）---
        if not args.skip_contact_check:
            samples = [[float(v) for v in point.positions] for point in goal.trajectory.points]
            ok, reason = trajectory_contact_free(node, list(goal.trajectory.joint_names),
                                                 samples)
            if ok is None:
                print(f"CONTACT_CHECK_UNAVAILABLE: {reason}；拒绝发送（不做无验证的移动）")
                return 16
            if not ok:
                print(f"REFUSED_CONTACT: {reason}；这一段不发送")
                return 15
            print(f"[{index}/{len(jobs)}] 碰撞校验：{len(samples)} 点全部无接触 ✅")
        per_joint_limit = 0.0
        if args.joint_effort_frac > 0:
            per_joint_limit = args.joint_effort_frac
        print(f"[{index}/{len(jobs)}] start {path} "
              f"effort_peak={peak:.2f} 单关节闸={per_joint_limit * 100:.0f}%")
        future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10)
        handle = future.result()
        if handle is None or not handle.accepted:
            print("REJECTED")
            return 4
        active_goal_box["handle"] = handle
        result_future = handle.get_result_async()
        # 清空发包前的静态探针采样，避免残留采样在起动前误触 EFFORT_LIMIT
        efforts.clear()

        # Wait for the controller's own verdict instead of guessing.  The
        # controller aborts a trajectory at (duration + goal_time_tolerance),
        # which with the +25 s set above means 2*duration + 25 s; the previous
        # window was duration + 20 s, so the client gave up while the server was
        # still running the goal and then queued the next chunk on top of it.
        duration = scaled_total
        # The controller aborts at duration + 5 s now; give the result 20 s to
        # arrive instead of 2*duration + 40 (a failed 60 s insert used to keep the
        # caller blind for almost two minutes while the Qt panel already showed
        # the failure).
        # The FIRST goal-timeout (controller deadline) is duration + 5 s, so wait
        # for the verdict, not a wall clock: long inserts legitimately run for
        # minutes.  --max-wait remains as an optional hard stop for a call that
        # has already timed out once, not for normal execution.
        wait_budget = (duration + 20.0) * args.wait_scale
        if args.max_wait > 0 and args.max_wait < wait_budget:
            wait_budget = args.max_wait
        expected_span = max(
            (abs(a - b) for a, b in zip(data["points"][-1]["q"], data["points"][0]["q"])),
            default=0.0,
        )
        start_positions = dict(latest)
        started = time.time()
        # A hold-only chunk is not expected to move; anything else must start
        # moving, otherwise the robot is not executing what it accepted.
        motion_seen = expected_span <= 0.02
        while not result_future.done() and time.time() - started < wait_budget:
            if active_goal_box.get("signaled"):
                active_goal_box["handle"] = None
                return SIGNAL_CANCEL_EXIT_CODE
            rclpy.spin_once(node, timeout_sec=args.fault_poll)
            if active_goal_box.get("signaled"):
                active_goal_box["handle"] = None
                return SIGNAL_CANCEL_EXIT_CODE
            # An E-stop / protective stop ends the trajectory immediately; report
            # it as such instead of waiting for the controller's timeout.
            safety_now = state.get("safety")
            robot_now = state.get("robot")
            if (safety_now not in (None, 1)) or (robot_now not in (None, 7)):
                handle.cancel_goal_async()
                print(f"ESTOP_OR_PROTECTIVE_STOP: {robot_state_text()}; "
                      "the trajectory was cancelled")
                try:
                    estop_marker.write_text(json.dumps({
                        "t": time.time(),
                        "reason": f"safety={safety_now} robot={robot_now}",
                        "file": str(path),
                    }))
                except OSError:
                    pass
                return 9
            # 力矩看门狗（所有者 2026-12-01）：卡死时 Σ|effort| 会从 ~10 跳到 30–46，
            # 而机器人自身的保护要到 46 才急停——中间这段会让机械臂把工件"翘起来"。
            # 因此这里用更低的阈值提前终止：连续 3 个采样超过阈值才判（避免单点噪声）。
            # 同时设定 --max-effort 与 --max-effort-rise 时取两者较严者，避免屏蔽绝对上限。
            effort_ceiling = None if args.skip_effort_guard else compute_effort_ceiling(
                args.max_effort, args.max_effort_rise, effort_baseline
            )
            if effort_ceiling is not None and len(efforts) >= 3:
                recent = efforts[-3:]
                if min(recent) > effort_ceiling:
                    cancel = handle.cancel_goal_async()
                    rclpy.spin_until_future_complete(node, cancel, timeout_sec=5.0)
                    print(f"EFFORT_LIMIT: 连续 3 次采样 Σ|effort| "
                          f"{[round(v, 1) for v in recent]} 超过阈值 "
                          f"{effort_ceiling:.1f}（绝对 {args.max_effort:.1f} / "
                          f"基线 {effort_baseline:.1f} + "
                          f"上升 {args.max_effort_rise if args.max_effort_rise > 0 else '-'}）; "
                          "已取消轨迹（可能是工件卡住/槽壁干涉）")
                    try:
                        estop_marker.write_text(json.dumps({
                            "t": time.time(),
                            "reason": f"effort_limit {recent}",
                            "file": str(path),
                        }))
                    except OSError:
                        pass
                    return EFFORT_LIMIT_EXIT_CODE
            if per_joint_limit > 0:
                reason = None if args.skip_effort_guard else (
                    joint_effort_violation({k: v for k, v in joint_efforts.items() if v}, per_joint_limit)
                    or wrist_current_violation({k: v for k, v in joint_efforts.items() if v},
                                               limit=args.wrist_current_limit, hold=3)
                )
                if reason:
                    cancel = handle.cancel_goal_async()
                    rclpy.spin_until_future_complete(node, cancel, timeout_sec=5.0)
                    print(f"JOINT_EFFORT_LIMIT: {reason}；已取消轨迹")
                    try:
                        estop_marker.write_text(json.dumps({
                            "t": time.time(), "reason": f"joint_effort {reason}",
                            "file": str(path)}))
                    except OSError:
                        pass
                    return JOINT_EFFORT_EXIT_CODE
            if not args.skip_effort_guard and wrenches_6d:
                m_reason = moment_violation(
                    wrench_baseline_6d if (force_guard.limit_n > 0 or force_guard.limit_fz_n > 0) else None,
                    wrenches_6d,
                    abs_moment_nm=args.abs_moment_limit,
                    delta_moment_nm=args.delta_moment_limit,
                    delta_force_n=KWR75_DELTA_FORCE_GUARD_N,
                    hold=3,
                )
                if m_reason:
                    cancel = handle.cancel_goal_async()
                    rclpy.spin_until_future_complete(node, cancel, timeout_sec=5.0)
                    print(f"FORCE_GUARD: {m_reason}；已取消轨迹（KWR75 安全红线触发）")
                    try:
                        estop_marker.write_text(json.dumps({
                            "t": time.time(), "reason": f"kwr75_guard {m_reason}",
                            "file": str(path)}))
                    except OSError:
                        pass
                    return FORCE_GUARD_EXIT_CODE
            if force_baseline and wrenches:
                reason = force_violation(force_baseline, wrenches, force_guard)
                if reason:
                    cancel = handle.cancel_goal_async()
                    rclpy.spin_until_future_complete(node, cancel, timeout_sec=5.0)
                    print(f"FORCE_GUARD: {reason}；已取消轨迹（插入/扶正接触到槽壁或工件）")
                    try:
                        estop_marker.write_text(json.dumps({
                            "t": time.time(), "reason": f"force_guard {reason}",
                            "file": str(path)}))
                    except OSError:
                        pass
                    return FORCE_GUARD_EXIT_CODE
            if not motion_seen and start_positions:
                motion_seen = max(
                    (abs(latest.get(name, value) - value)
                     for name, value in start_positions.items()),
                    default=0.0,
                ) > 0.002
            if not motion_seen and time.time() - started > args.no_motion_window:
                handle.cancel_goal_async()
                print(
                    f"NO_MOTION: this chunk asks for {expected_span:.3f} rad of joint "
                    f"motion but the arm has not moved in {args.no_motion_window:.0f} s; "
                    f"{robot_state_text()}. The controller accepted the goal, so the "
                    "robot is not executing it: release the protective stop and power "
                    "the robot on at the teach pendant, then run "
                    "scripts/recover_control.sh."
                )
                # Auto-recovery (2026-11-03, owner request): health looks fine but
                # the reverse-control channel silently dropped.  Re-send the
                # external_control script and let the caller retry this chunk.
                # EXCEPT right after a protective stop: the channel drop then is
                # the stop's side effect, and retrying would drive straight back
                # into whatever just collided.
                if recent_estop:
                    print("  a protective stop happened < 60 s ago; refusing to "
                          "auto-recover -- operator must review first")
                    return 8
                # 2026-11-20 事故：这里以前会自动 resend_external_script。
                # 重发脚本会让控制器把它记着的"旧目标"重新下发 —— 机械臂会
                # 不受控地快速冲向旧位置（当天两次：一次抽搐着跳回轨迹终点，
                # 一次大角度偏转越过 J6 ±150° 安全区间，所有者按下急停）。
                # **运动脚本绝不能有"重新武装机器人"这种副作用。**
                # 现在只报告事实，由所有者确认臂位后再手工恢复。
                if not reverse_ports_up():
                    print("  reverse-control ports are down (protective stop / robot "
                          "powered off).")
                    print("  REFUSING TO AUTO-RECOVER: re-sending external_control "
                          "makes the controller replay its held target and the arm "
                          "can move uncontrolled.")
                    print("  Owner action: confirm the arm's pose on the pendant, "
                          "then run scripts/recover_control.sh deliberately.")
                return 8
            # 2026-11-20 硬闸：执行期间持续采样关节角，任一关节超出绝对安全区间
            # 立即取消目标（合并入主等待循环，避免原先写在主循环之后变成死代码）。
            out_of_range = check_joint_limits_violation(latest, profile=limit_profile)
            if out_of_range:
                print(f"JOINT_OUT_OF_RANGE during execution: {out_of_range[0]}="
                      f"{out_of_range[1]:.3f} rad outside [{out_of_range[2]:.3f}, "
                      f"{out_of_range[3]:.3f}]; cancelling the goal NOW")
                cancel = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(node, cancel, timeout_sec=5.0)
                return 17
        active_goal_box["handle"] = None
        if not result_future.done():
            print(f"TIMEOUT after {wait_budget:.0f} s; {robot_state_text()}")
            return 5
        result = result_future.result()
        print(
            f"[{index}/{len(jobs)}] status={result.status} "
            f"error={result.result.error_code}"
            f"({TRAJECTORY_ERROR_NAMES.get(result.result.error_code, '?')})"
        )
        if result.status != 4:
            # Name the joints that are actually off, not just the error code: a
            # GOAL_TOLERANCE_VIOLATED with 0.001 rad is noise, with 1 rad it is a
            # joint that never moved and the two need different fixes.
            try:
                target = data["points"][-1]["q"]
                names = data["joint_names"]
                worst = sorted(
                    ((abs(q - latest.get(name, q)), name)
                     for name, q in zip(names, target)), reverse=True)[:3]
                print("terminal error (rad): "
                      + ", ".join(f"{name}={err:.3f}" for err, name in worst))
            except Exception as exc:  # noqa: BLE001 - diagnostics must not mask it
                print(f"terminal error unavailable: {type(exc).__name__}: {exc}")
            return 6
        if args.verify_final > 0.0:
            target = data["points"][-1]["q"]
            names = data["joint_names"]
            worst = sorted(
                ((abs(q - latest.get(name, q)), name)
                 for name, q in zip(names, target)), reverse=True)[:3]
            deviation = worst[0][0] if worst else 0.0
            print("measured deviation (rad): "
                  + ", ".join(f"{name}={err:.4f}" for err, name in worst))
            if deviation > args.verify_final:
                print(f"FINAL_CHECK_FAILED deviation={deviation:.4f} rad "
                      f"> {args.verify_final}")
                return 10
        if args.dwell > 0:
            time.sleep(args.dwell)

    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    # 2026-11-20 事故：控制器把"最后一条轨迹的终点"当作保持目标。
    # 之后人手拖动机械臂，控制器仍记着这个旧目标；一旦重挂外部控制脚本
    # （ensure_robot_ready --force / recover_control.sh），它会把这个旧目标
    # 重新下发给机器人 —— 机械臂就会"抽搐着快速跳回旧位置"。
    # 所以每次成功执行都记下来，供 ensure_robot_ready 判断"是否被人手动挪过"。
    try:
        final = jobs[-1][1]["points"][-1]["q"]
        names = jobs[-1][1]["joint_names"]
        target = LAST_COMMANDED
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(json.dumps({
            "joint_names": names,
            "positions": [float(v) for v in final],
            "stamp": time.time(),
            "source": "execute_assembly_chunks",
        }, ensure_ascii=False, indent=2), encoding="utf-8")
    except Exception:  # noqa: BLE001 - 记录失败不影响执行结果
        pass
    print("ALL_ASSEMBLY_CHUNKS_OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
