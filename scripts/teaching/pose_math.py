#!/usr/bin/env python3
"""Pose math shared by the teaching and efficiency chains (2026-12-05 upgraded TCP).

Pre-upgrade (353 mm TCP = workpiece rotation pivot) snapshot is archived at
``docs/archive/2026-12-05-pre-kwr75-upgrade/pose_math.py``.

2026-12-05 KWR75 upgrade geometry:
    T_flange_tcp   = (-30.5, 0.0,  99.5) mm   gripper handle-entry center (new TCP)
    T_flange_pivot = (-46.0, 0.0, 375.5) mm   workpiece rotation pivot (fixed physical point)
    T_tcp_pivot    = (-15.5, 0.0, 276.0) mm   inv(T_flange_tcp) @ T_flange_pivot

Derived rigid transforms (exact right-multiplication by inv(T_tcp_pivot)):
    T_B_TCP = T_B_PIVOT @ inv(T_TCP_PIVOT) = diag(-1, 1, -1) + (-0.0195, -0.215, -0.135)
    T_S_TCP = T_S_PIVOT @ inv(T_TCP_PIVOT) = diag(-1, 1, -1) + (-0.0975, -0.193, -0.1365)

Derived poses (rotation is CONJUGATE around T_TCP_PIVOT so the workpiece bottom
pivot stays stationary when tilting/straightening inside the 2 mm slot):
    grasp     = box_pose      * T_B_TCP
    pre_grasp = grasp         * translate(+120 mm in TCP x)
    insert    = slot_pose     * T_S_TCP
    rotated   = insert        * T_TCP_PIVOT * Ry(-10 deg) * inv(T_TCP_PIVOT)
    pre_insert= rotated       * translate(-350 mm in TCP z)
    lock      = rotated       * T_TCP_PIVOT * Ry(+10 deg) * inv(T_TCP_PIVOT)

Everything is expressed in the base frame, metres, quaternion (x, y, z, w).
"""

from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation as R

# 2026-12-05 upgraded TCP (gripper handle-entry center) -> workpiece rotation pivot
# 2026-12-18：优先读 config/tasks/common.yaml:workpiece_pivot_in_tcp_mm（单一权威），
# 读不到才用下面的默认值（与 config 当前完全一致）。
def _pivot_from_config() -> np.ndarray:
    fallback = [-15.5, 0.0, 276.0]                     # mm
    try:
        import yaml
        from pathlib import Path as _P
        cfg = yaml.safe_load((_P(__file__).resolve().parents[2]
                              / "config" / "tasks" / "common.yaml").read_text(encoding="utf-8"))
        values = cfg.get("workpiece_pivot_in_tcp_mm") or fallback
        return np.array([float(v) for v in values], dtype=float) / 1000.0
    except Exception:  # noqa: BLE001
        return np.array(fallback, dtype=float) / 1000.0


TCP_TO_PIVOT_XYZ = _pivot_from_config()
T_TCP_PIVOT = np.eye(4)
T_TCP_PIVOT[:3, 3] = TCP_TO_PIVOT_XYZ
T_PIVOT_TCP = np.eye(4)
T_PIVOT_TCP[:3, 3] = -TCP_TO_PIVOT_XYZ

# Historical senior transforms expressed at the workpiece rotation pivot (= pre-2026-12-05 TCP)
T_B_PIVOT = np.array([
    [-1.0, 0.0, 0.0, -0.004],
    [0.0, 1.0, 0.0, -0.215],
    [0.0, 0.0, -1.0, -0.411],
    [0.0, 0.0, 0.0, 1.0],
])

T_S_PIVOT = np.array([
    [-1.0, 0.0, 0.0, -0.082],
    [0.0, 1.0, 0.0, -0.193],
    [0.0, 0.0, -1.0, -0.4125],
    [0.0, 0.0, 0.0, 1.0],
])

# Historical 2026-11-24 grasp calibration anchor (used when T_S_PIVOT was verified in-slot)
_T_WP_TCP_20261124_T = np.array([-0.206742, 0.012464, -0.096751], dtype=float)
_T_WP_TCP_20261124_Q = np.array([0.004255, -0.000836, -0.705708, 0.708489], dtype=float)


def _sync_t_s_tcp_from_grasp_config(t_s_tcp_anchor: np.ndarray) -> np.ndarray:
    """Keep the physical workpiece pose inside the slot strictly invariant when grasp_in_workpiece_frame changes.

    T_slot_wp = T_S_TCP_anchor @ inv(T_wp_tcp_20261124)
    T_S_TCP   = T_slot_wp @ T_wp_tcp_active
              = T_S_TCP_anchor @ inv(T_wp_tcp_20261124) @ T_wp_tcp_active

    Eliminates the +0.41 deg roll / 3.35 mm diagonal skew introduced when grasp_in_workpiece_frame moved
    from the legacy 2026-11-24 snapshot to the STL symmetric handle center without updating T_S_TCP.
    """
    try:
        import yaml
        from pathlib import Path as _P

        cfg = yaml.safe_load((_P(__file__).resolve().parents[2]
                              / "config" / "tasks" / "common.yaml").read_text(encoding="utf-8")) or {}
        g = cfg.get("grasp_in_workpiece_frame") or {}
        t_cur = g.get("translation")
        q_cur = g.get("quaternion") or g.get("rotation_xyzw")
        if not (isinstance(t_cur, list) and len(t_cur) == 3 and isinstance(q_cur, list) and len(q_cur) == 4):
            return t_s_tcp_anchor.copy()
        T_old = np.eye(4, dtype=float)
        T_old[:3, :3] = R.from_quat(_T_WP_TCP_20261124_Q).as_matrix()
        T_old[:3, 3] = _T_WP_TCP_20261124_T
        T_new = np.eye(4, dtype=float)
        T_new[:3, :3] = R.from_quat([float(v) for v in q_cur]).as_matrix()
        T_new[:3, 3] = [float(v) for v in t_cur]
        return t_s_tcp_anchor @ np.linalg.inv(T_old) @ T_new
    except Exception:  # noqa: BLE001
        return t_s_tcp_anchor.copy()


# Active transforms in the 2026-12-05 upgraded TCP frame:
#   T_B_TCP        = T_B_PIVOT @ inv(T_TCP_PIVOT) -> t = [-0.0195, -0.215, -0.135]
#   T_S_TCP_20261124 = T_S_PIVOT @ inv(T_TCP_PIVOT) -> t = [-0.0975, -0.193, -0.1365]
#   T_S_TCP        = T_S_TCP_20261124 analytically synced to common.yaml:grasp_in_workpiece_frame
T_B_TCP = T_B_PIVOT @ T_PIVOT_TCP
T_S_TCP_20261124 = T_S_PIVOT @ T_PIVOT_TCP
T_S_TCP = _sync_t_s_tcp_from_grasp_config(T_S_TCP_20261124)

PRE_GRASP_OFFSET_M = 0.120      # senior: box_pre_grasp = grasp * (x + 120 mm)
PRE_INSERT_BACKOFF_M = 0.350    # senior: pre_insert = rotated * (z - 350 mm)
TILT_DEG = -10.0                # senior: insert is entered with a 10 deg tilt


def to_matrix(xyz, quat) -> np.ndarray:
    matrix = np.eye(4)
    matrix[:3, :3] = R.from_quat(quat).as_matrix()
    matrix[:3, 3] = xyz
    return matrix


def to_pose(matrix: np.ndarray) -> tuple[list[float], list[float]]:
    xyz = [float(v) for v in matrix[:3, 3]]
    quat = [float(v) for v in R.from_matrix(matrix[:3, :3]).as_quat()]
    return xyz, quat


def translation(matrix: np.ndarray, dx: float, dy: float, dz: float) -> np.ndarray:
    """Offset in the frame of ``matrix`` (i.e. matrix * T(dx, dy, dz))."""
    offset = np.eye(4)
    offset[:3, 3] = [dx, dy, dz]
    return matrix @ offset


def grasp_from_box(box_xyz, box_quat):
    grasp = to_matrix(box_xyz, box_quat) @ T_B_TCP
    pre_grasp = translation(grasp, PRE_GRASP_OFFSET_M, 0.0, 0.0)
    return to_pose(grasp), to_pose(pre_grasp)


def rotate_around_pivot(matrix: np.ndarray, angle_deg: float, axis: str = "y") -> np.ndarray:
    """Conjugate rotation around the workpiece rotation pivot (T_TCP_PIVOT).

    Keeps the physical workpiece pivot point fixed in world space while rotating
    the tool/workpiece around ``axis`` by ``angle_deg`` (new TCP moves on the
    corresponding arc instead of swinging the workpiece bottom into the slot wall).
    """
    rot = np.eye(4)
    rot[:3, :3] = R.from_euler(axis, angle_deg, degrees=True).as_matrix()
    return matrix @ T_TCP_PIVOT @ rot @ T_PIVOT_TCP


def insert_from_slot(slot_xyz, slot_quat, tilt_deg=None, extra_height_m=0.0,
                     vertical_approach=False):
    """Insert chain from the slot pose.

    tilt_deg defaults to the senior's -10 deg entry tilt.  The owner chose to derive
    everything from TODAY's slot measurement (2026-11-04), so teaching_sequence passes
    tilt_deg=0.0: the entry attitude then comes purely from the R1 orientation instead
    of carrying an extra -10 deg that was tuned for the senior's own setup.
    """
    insert = to_matrix(slot_xyz, slot_quat) @ T_S_TCP
    angle = TILT_DEG if tilt_deg is None else tilt_deg
    rotated = rotate_around_pivot(insert, angle, axis="y")
    if vertical_approach:
        # Kept as an OPTION only.  Owner clarification 2026-11-04: the insertion runs along
        # the TOOL z axis, so x MUST change in world coordinates -- that is the slot's
        # direction, not an error.  (My earlier reading of "only z changes" as world z was
        # wrong: it also discarded the operator's lateral translation of the pre-insert.)
        # The default chain is the senior's: back off along the tilted tool z.
        pre_insert = rotated.copy()
        pre_insert[0, 3] = insert[0, 3]
        pre_insert[1, 3] = insert[1, 3]
        pre_insert[2, 3] = insert[2, 3] + PRE_INSERT_BACKOFF_M
    else:
        pre_insert = translation(rotated, 0.0, 0.0, -PRE_INSERT_BACKOFF_M)
    # Owner 2026-11-04: the pre-insert standing height is raised further (the 350 mm
    # back-off alone put the tool too low to inspect the entry).  The extra height is a
    # world +z offset applied after the back-off, so the insert end point is unchanged.
    if extra_height_m:
        pre_insert = pre_insert.copy()
        pre_insert[2, 3] += float(extra_height_m)
    return to_pose(insert), to_pose(rotated), to_pose(pre_insert)


def lock_from_insert(insert_tcp, insert_quat, tilt_deg: float = None):
    """转正（lock）位姿：绕工件旋转枢轴（T_TCP_PIVOT）把进槽倾角转回来。

    进槽时是 ``rotated = rotate_around_pivot(insert, tilt)``（tilt 默认 -10°），
    转正即共轭乘回 +10°，保证工件底部枢轴不动、新 TCP 沿对应弧线同步平动转正。
    """
    angle = -(TILT_DEG if tilt_deg is None else tilt_deg)
    return to_pose(rotate_around_pivot(to_matrix(insert_tcp, insert_quat), angle, axis="y"))


def derive_task_poses(part_xyz, part_quat, slot_xyz, slot_quat,
                      tilt_deg=None, extra_height_m=0.0, lateral_shift_mm=0.0):
    """一次给出四类任务位姿（RVS/师兄 tcp_server 的链条）。

        grasp      = part * T_b_tcp
        pre_grasp  = grasp * translate(+120 mm, tool x)
        insert     = slot * T_s_tcp
        rotated    = insert * Ry(-10 deg)
        pre_insert = rotated * translate(-350 mm, tool z) [+ extra height]
        lock       = insert * Ry(+10 deg)      （位置不变，姿态转正）

    ``lateral_shift_mm`` 是 2026-11-04 所有者对整条插入链做的横向修正
    （world -x，累计 45.5 mm）。**校验过的 slot 位姿已经包含它**，所以默认 0，
    只有喂"原始 slot 测量值"时才需要显式传入。
    """
    slot_xyz = list(slot_xyz)
    if lateral_shift_mm:
        slot_xyz[0] -= float(lateral_shift_mm) / 1000.0
    grasp, pre_grasp = grasp_from_box(part_xyz, part_quat)
    insert, rotated, pre_insert = insert_from_slot(
        slot_xyz, slot_quat, tilt_deg=tilt_deg, extra_height_m=extra_height_m)
    # 转正作用在"倾斜进入位姿"上（rotated），不是未倾斜的 insert：
    # 进槽时 insert -> rotated = insert*Ry(-10°)，转正就是 rotated*Ry(+10°)，位置不变。
    lock = lock_from_insert(rotated[0], rotated[1], tilt_deg=tilt_deg)
    return {
        "grasp": grasp,
        "pre_grasp": pre_grasp,
        "insert": insert,
        "rotated": rotated,
        "pre_insert": pre_insert,
        "lock": lock,
    }


# --- 示教模式实际使用的修正（2026-11-03/04/05 所有者实测） -------------------
APPROACH_HEIGHT_M = 0.150        # 预抓取改到抓取点正上方 150 mm（世界 +z）
GRASP_CLEARANCE_M = 0.010        # 抓取点沿工具 x 回退 10 mm（避开电机保护座）
PRE_INSERT_EXTRA_HEIGHT_M = 0.100  # 预插入再抬高 100 mm（世界 +z，插入终点不变）


def snap_vertical(pose):
    """把姿态压成"严格垂直"：工具 z 轴指向世界 −z，保留实测 yaw。

    为什么：RVS 给的工件姿态约有 0.8° 不垂直，夹爪的电机保护座会蹭到工件凹槽。
    做法与 teaching_sequence 完全一致：``Rz(yaw) * Rx(180°)``。
    """
    matrix = R.from_quat(pose[1]).as_matrix()
    jaw = matrix @ np.array([1.0, 0.0, 0.0])
    yaw = float(np.arctan2(jaw[1], jaw[0]))
    quat = (R.from_euler("z", yaw) * R.from_euler("x", 180.0, degrees=True)).as_quat()
    return (list(pose[0]), [float(v) for v in quat])


def teaching_task_poses(part_xyz, part_quat, slot_xyz, slot_quat,
                        approach_height_m: float = APPROACH_HEIGHT_M,
                        clearance_m: float = GRASP_CLEARANCE_M,
                        extra_height_m: float = PRE_INSERT_EXTRA_HEIGHT_M,
                        tilt_deg: float | None = None):
    """示教模式**实际执行**的四类任务位姿（与 senior 链条的差别都在这里）。

    抓取侧（2026-11-03/04/05 所有者改的）：
        grasp0     = part * T_b_tcp                       senior 的原始解
        grasp      = snap_vertical(grasp0) 后沿工具 x 回退 10 mm
        pre_grasp  = grasp + (0, 0, +150 mm)              正上方，不是横向 120 mm
    插槽侧：
        insert     = slot * T_s_tcp
        rotated    = insert * Ry(-10 deg)
        pre_insert = rotated * T(-350 mm, 工具 z) + (0, 0, +100 mm)
        lock       = rotated * Ry(+10 deg)
    注意：``slot_xyz/slot_quat`` 必须用**校验过的插槽位姿**；RVS 的原始 R1 会差 30–50 mm。
    """
    grasp, _senior_pre = grasp_from_box(part_xyz, part_quat)
    grasp = snap_vertical(grasp)
    matrix = R.from_quat(grasp[1]).as_matrix()
    pull = matrix @ np.array([clearance_m, 0.0, 0.0])
    grasp_xyz = [float(grasp[0][i] - pull[i]) for i in range(3)]
    pre_grasp = ([grasp_xyz[0], grasp_xyz[1], grasp_xyz[2] + approach_height_m], grasp[1])

    insert, rotated, pre_insert = insert_from_slot(
        slot_xyz, slot_quat, tilt_deg=tilt_deg, extra_height_m=extra_height_m)
    lock = lock_from_insert(rotated[0], rotated[1], tilt_deg=tilt_deg)
    return {
        "grasp": (grasp_xyz, grasp[1]),
        "pre_grasp": pre_grasp,
        "insert": insert,
        "rotated": rotated,
        "pre_insert": pre_insert,
        "lock": lock,
    }


if __name__ == "__main__":
    # sanity check against the values the senior's tcp_server printed on 2026-10-27
    box = ([0.5957, 0.7492, 0.3554], [0.0069, -0.0022, 0.5412, 0.8408])
    grasp, pre_grasp = grasp_from_box(*box)
    print("grasp    ", [round(v, 4) for v in grasp[0]])
    print("pre_grasp", [round(v, 4) for v in pre_grasp[0]])
