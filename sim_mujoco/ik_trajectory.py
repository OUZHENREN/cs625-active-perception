#!/usr/bin/env python3
"""Continuous collision-free 6-DOF DLS-IK, S-curve trajectories, and real-strict screening."""

from __future__ import annotations

import math
import pathlib
import sys
from dataclasses import dataclass
from typing import Sequence

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation as R

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))
if str(REPO_ROOT / "scripts" / "teaching") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts" / "teaching"))

import safety_limits as sl  # noqa: E402
import pose_math as pm  # noqa: E402
from sim_mujoco.geometry_extract import ARM_JOINT_NAMES  # noqa: E402


URDF_JOINT_LIMITS_RAD = np.array(
    [
        [-2.0 * math.pi, 2.0 * math.pi],
        [-2.0 * math.pi, 2.0 * math.pi],
        [-math.pi, math.pi],
        [-2.0 * math.pi, 2.0 * math.pi],
        [-2.0 * math.pi, 2.0 * math.pi],
        [-2.0 * math.pi, 2.0 * math.pi],
    ],
    dtype=float,
)

_REAL_LIMITS_MAP = {name: (lo, hi) for name, lo, hi in sl.load_joint_limits_rad(profile="loaded")}
REAL_JOINT_LIMITS_RAD = np.array(
    [_REAL_LIMITS_MAP[name] for name in ARM_JOINT_NAMES], dtype=float
)
_UNLOADED_OBS_MAP = {name: (lo, hi) for name, lo, hi in sl.load_joint_limits_rad(profile="unloaded_observe")}
UNLOADED_OBSERVE_LIMITS_RAD = np.array(
    [_UNLOADED_OBS_MAP[name] for name in ARM_JOINT_NAMES], dtype=float
)
MIN_SELF_CLEARANCE_MM = float(sl.load_min_self_clearance_mm())

# Clean elbow-up seeds covering full right-3/4 workpiece table (left & right sides) and slot table
DEFAULT_SEEDS_DEG = (
    [43.69, -124.52, -99.07, -46.30, 90.07, 55.70],   # workpiece grasp neighborhood (center-right)
    [105.0, -95.0, -125.0, -50.0, 90.0, 105.0],       # workpiece grasp neighborhood (left side of 2.42m table)
    [95.0, -70.0, -120.0, -65.0, 95.0, 95.0],         # left-table observation / NBV neighborhood
    [15.0, -105.0, -105.0, -60.0, 90.0, 15.0],        # transit / overhead
    [-12.0, -98.0, -110.0, -62.0, 90.0, -12.0],       # slot staging / pre_insert
    [-15.0, -82.0, -118.0, -70.0, 90.0, -15.0],       # slot insert / straighten
    [35.0, -95.0, -95.0, -80.0, 90.0, 35.0],          # workpiece observation
    [-25.0, -105.0, -95.0, -70.0, 90.0, -25.0],       # slot observation
)


@dataclass
class IKResult:
    success: bool
    q: np.ndarray
    pos_err_mm: float
    rot_err_deg: float
    in_real_limits: bool
    wrist_flipped: bool
    iterations: int


@dataclass
class ScreenReport:
    passed: bool
    max_joint_speed_rad_s: float
    max_joint_step_deg: float
    real_limit_violations: list[str]
    wrist_flip_detected: bool
    collision_steps: int
    min_self_clearance_mm: float = 999.0


def compute_tool_arm_min_clearance_mm(model: mujoco.MjModel, data: mujoco.MjData) -> tuple[float, str]:
    """Compute exact minimum distance (mm) between tool0/camera/fingers and arm links (shoulder..wrist_2)."""
    tool_ids = [
        i for i in range(model.ngeom)
        if model.geom_contype[i] != 0
        and any(k in (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, i) or "") for k in ("tool0_", "finger_"))
    ]
    arm_ids = [
        i for i in range(model.ngeom)
        if model.geom_contype[i] != 0
        and any(
            (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, i) or "") == f"{lnk}_col"
            for lnk in ("shoulder_link", "upperarm_link", "forearm_link", "wrist_1_link", "wrist_2_link")
        )
    ]
    min_mm = 999.0
    worst = ""
    for ag in arm_ids:
        an = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, ag) or ""
        for tg in tool_ids:
            dist_mm = float(mujoco.mj_geomDistance(model, data, ag, tg, 0.50, None) * 1000.0)
            if dist_mm < min_mm:
                min_mm = dist_mm
                tn = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, tg) or ""
                worst = f"{tn}<->{an}"
    return min_mm, worst


def get_arm_qpos_indices(model: mujoco.MjModel) -> np.ndarray:
    return np.array([model.joint(name).qposadr[0] for name in ARM_JOINT_NAMES], dtype=int)


def get_arm_dof_indices(model: mujoco.MjModel) -> np.ndarray:
    return np.array([model.joint(name).dofadr[0] for name in ARM_JOINT_NAMES], dtype=int)


def get_arm_actuator_indices(model: mujoco.MjModel) -> np.ndarray:
    return np.array([model.actuator(f"act_{name}").id for name in ARM_JOINT_NAMES], dtype=int)


def check_real_joint_limits(q: np.ndarray, *, profile: str = "loaded") -> list[str]:
    is_unloaded = str(profile or "loaded").strip().lower() in ("unloaded", "unloaded_observe", "observe")
    lim = UNLOADED_OBSERVE_LIMITS_RAD if is_unloaded else REAL_JOINT_LIMITS_RAD
    violations = []
    for idx, name in enumerate(ARM_JOINT_NAMES):
        lo, hi = lim[idx]
        if q[idx] < lo - 1e-4 or q[idx] > hi + 1e-4:
            violations.append(
                f"{name}={math.degrees(q[idx]):.1f}deg outside [{math.degrees(lo):.0f},{math.degrees(hi):.0f}]"
            )
    return violations


def solve_site_ik(
    model: mujoco.MjModel,
    target_pos: Sequence[float],
    target_rot: np.ndarray,
    *,
    site_name: str = "tcp_site",
    q_init: np.ndarray | None = None,
    mode: str = "sim_relaxed",
    pos_tol_m: float = 2e-4,
    rot_tol_rad: float = 1e-3,
    max_iter: int = 120,
    damping: float = 0.02,
    extra_seeds: Sequence[Sequence[float]] | None = None,
) -> IKResult:
    """Multi-seed damped-least-squares IK using exact MuJoCo site Jacobians.

    Modes:
      - ``sim_relaxed``: allows full URDF joint bounds while preferring continuity to ``q_init``.
      - ``real_strict``: clamps strictly inside authoritative real safety_limits.py bounds
        and rejects flipped wrist branches (|wrist_3| > 170 deg).
    """
    qpos_idx = get_arm_qpos_indices(model)
    dof_idx = get_arm_dof_indices(model)
    sid = model.site(site_name).id
    t_pos = np.asarray(target_pos, dtype=float)
    t_rot = np.asarray(target_rot, dtype=float)

    if mode == "real_strict":
        limits = REAL_JOINT_LIMITS_RAD
    elif mode == "unloaded_observe":
        limits = UNLOADED_OBSERVE_LIMITS_RAD
    else:
        limits = URDF_JOINT_LIMITS_RAD

    seeds: list[np.ndarray] = []
    if q_init is not None:
        seeds.append(np.asarray(q_init, dtype=float).copy())
    if extra_seeds:
        for s in extra_seeds:
            seeds.append(np.asarray(s, dtype=float).copy())
    for deg_seed in DEFAULT_SEEDS_DEG:
        seeds.append(np.radians(deg_seed))

    scratch = mujoco.MjData(model)
    jacp = np.zeros((3, model.nv), dtype=float)
    jacr = np.zeros((3, model.nv), dtype=float)

    best: IKResult | None = None
    best_cost = float("inf")

    for seed_i, seed in enumerate(seeds):
        q = np.clip(seed.copy(), limits[:, 0], limits[:, 1])
        iters = 0
        for it in range(max_iter):
            iters = it + 1
            scratch.qpos[qpos_idx] = q
            mujoco.mj_kinematics(model, scratch)
            mujoco.mj_comPos(model, scratch)

            cur_pos = scratch.site_xpos[sid]
            cur_rot = scratch.site_xmat[sid].reshape(3, 3)

            err_p = t_pos - cur_pos
            # Rotation error in world frame: rotvec of (t_rot @ cur_rot.T)
            err_r = R.from_matrix(t_rot @ cur_rot.T).as_rotvec()
            p_norm = float(np.linalg.norm(err_p))
            r_norm = float(np.linalg.norm(err_r))

            if p_norm <= pos_tol_m and r_norm <= rot_tol_rad:
                break

            mujoco.mj_jacSite(model, scratch, jacp, jacr, sid)
            J = np.vstack([jacp[:, dof_idx], jacr[:, dof_idx]])  # 6x6
            err = np.concatenate([err_p, err_r])

            # Adaptive Levenberg-Marquardt damping
            lam = damping + 0.08 * min(p_norm + r_norm, 0.5)
            JJt = J @ J.T + (lam * lam) * np.eye(6)
            dq = J.T @ np.linalg.solve(JJt, err)

            # Null-step size clamp for stability
            max_dq = float(np.max(np.abs(dq)))
            if max_dq > 0.35:
                dq *= 0.35 / max_dq
            q = np.clip(q + dq, limits[:, 0], limits[:, 1])

        scratch.qpos[qpos_idx] = q
        mujoco.mj_kinematics(model, scratch)
        p_err_mm = float(np.linalg.norm(t_pos - scratch.site_xpos[sid]) * 1000.0)
        r_err_deg = float(
            np.degrees(
                R.from_matrix(t_rot @ scratch.site_xmat[sid].reshape(3, 3).T).magnitude()
            )
        )
        lim_profile = "unloaded_observe" if mode == "unloaded_observe" else "loaded"
        violations = check_real_joint_limits(q, profile=lim_profile)
        wrist_flipped = abs(math.degrees(q[5])) > 170.0
        converged = p_err_mm <= max(pos_tol_m * 1000.0 * 2.5, 0.5) and r_err_deg <= max(
            math.degrees(rot_tol_rad) * 2.5, 0.15
        )
        if mode in ("real_strict", "unloaded_observe") and (violations or wrist_flipped):
            converged = False
        if mode == "unloaded_observe" and converged:
            mujoco.mj_forward(model, scratch)
            clr_mm, _ = compute_tool_arm_min_clearance_mm(model, scratch)
            if clr_mm < MIN_SELF_CLEARANCE_MM:
                converged = False

        # Prefer continuity to q_init when multiple seeds converge
        cont_cost = float(np.linalg.norm(q - seeds[0])) if q_init is not None else 0.0
        cost = p_err_mm * 10.0 + r_err_deg * 5.0 + (0.0 if converged else 1e4) + 0.5 * cont_cost
        cand = IKResult(
            success=converged,
            q=q,
            pos_err_mm=round(p_err_mm, 4),
            rot_err_deg=round(r_err_deg, 4),
            in_real_limits=(len(violations) == 0),
            wrist_flipped=wrist_flipped,
            iterations=iters,
        )
        if cost < best_cost:
            best_cost = cost
            best = cand
        # Early exit if primary seed (continuity seed) converged cleanly
        if seed_i == 0 and converged:
            break

    assert best is not None
    return best


def minimum_jerk_trajectory(
    q_start: np.ndarray,
    q_end: np.ndarray,
    *,
    max_joint_speed_rad_s: float = 0.50,
    dt: float = 0.002,
    min_duration_s: float = 0.10,
) -> tuple[np.ndarray, float]:
    """Generate smooth C2 quintic (minimum-jerk) joint trajectory obeying peak speed cap.

    For minimum-jerk s(u) = 10u^3 - 15u^4 + 6u^5, peak derivative s'(0.5) = 1.875,
    so T = 1.875 * max(|dq|) / max_joint_speed_rad_s guarantees exact peak speed compliance.
    """
    q0 = np.asarray(q_start, dtype=float)
    q1 = np.asarray(q_end, dtype=float)
    dq = q1 - q0
    max_abs_dq = float(np.max(np.abs(dq)))
    duration = max(min_duration_s, 1.875 * max_abs_dq / max(max_joint_speed_rad_s, 1e-4))
    n_steps = max(2, int(math.ceil(duration / dt)))
    u = np.linspace(0.0, 1.0, n_steps)
    s = 10.0 * u**3 - 15.0 * u**4 + 6.0 * u**5
    traj = q0[None, :] + s[:, None] * dq[None, :]
    return traj, duration


def cartesian_linear_trajectory(
    model: mujoco.MjModel,
    q_start: np.ndarray,
    p_start: np.ndarray,
    R_start: np.ndarray,
    p_end: np.ndarray,
    R_end: np.ndarray,
    *,
    linear_speed_m_s: float = 0.05,
    angular_speed_rad_s: float = 0.25,
    dt: float = 0.002,
    ik_stride: int = 5,
    mode: str = "sim_relaxed",
) -> tuple[np.ndarray, float, bool]:
    """Smooth S-curve Cartesian trajectory via continuous seeded DLS-IK."""
    dist = float(np.linalg.norm(p_end - p_start))
    ang = float(R.from_matrix(R_start.T @ R_end).magnitude())
    dur = max(0.10, dist / max(linear_speed_m_s, 1e-4), ang / max(angular_speed_rad_s, 1e-4))
    n_steps = max(2, int(math.ceil(dur / dt)))
    n_knots = max(2, n_steps // max(ik_stride, 1) + 1)

    rotvec = R.from_matrix(R_start.T @ R_end).as_rotvec()
    q_knots = [np.asarray(q_start, dtype=float).copy()]
    q_prev = q_knots[0]
    ok = True
    for k in range(1, n_knots):
        u = k / (n_knots - 1)
        s = 10.0 * u**3 - 15.0 * u**4 + 6.0 * u**5
        pk = p_start + s * (p_end - p_start)
        Rk = R_start @ R.from_rotvec(s * rotvec).as_matrix()
        res = solve_site_ik(model, pk, Rk, q_init=q_prev, mode=mode, max_iter=60)
        if not res.success:
            ok = False
        q_prev = res.q
        q_knots.append(q_prev)

    q_knots_arr = np.asarray(q_knots, dtype=float)
    t_knots = np.linspace(0.0, 1.0, n_knots)
    t_dense = np.linspace(0.0, 1.0, n_steps)
    traj = np.column_stack([np.interp(t_dense, t_knots, q_knots_arr[:, j]) for j in range(6)])
    return traj, dur, ok


def screen_trajectory_for_real(
    model: mujoco.MjModel,
    traj: np.ndarray,
    dt: float,
    *,
    speed_cap_rad_s: float = 0.20,
    min_self_clearance_mm: float = 20.0,
    profile: str = "loaded",
) -> ScreenReport:
    """Re-screen any sim_relaxed trajectory against real-hardware limits, env & tool-arm self-collisions."""
    qpos_idx = get_arm_qpos_indices(model)
    scratch = mujoco.MjData(model)

    diffs = np.abs(np.diff(traj, axis=0))
    max_speed = float(np.max(diffs) / dt) if len(diffs) else 0.0
    max_step_deg = float(math.degrees(np.max(diffs))) if len(diffs) else 0.0

    violations: list[str] = []
    wrist_flip = False
    col_steps = 0
    worst_self_mm = 999.0

    stride = max(1, len(traj) // 60)
    for k in range(0, len(traj), stride):
        q = traj[k]
        v = check_real_joint_limits(q, profile=profile)
        if v and not violations:
            violations = v
        if abs(math.degrees(q[5])) > 170.0:
            wrist_flip = True
        scratch.qpos[qpos_idx] = q
        mujoco.mj_forward(model, scratch)
        clr_mm, _ = compute_tool_arm_min_clearance_mm(model, scratch)
        if clr_mm < worst_self_mm:
            worst_self_mm = clr_mm
        if clr_mm < min_self_clearance_mm:
            col_steps += 1
            continue
        for c in range(scratch.ncon):
            g1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, scratch.contact[c].geom1) or ""
            g2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, scratch.contact[c].geom2) or ""
            # Flag arm-link collisions with tables/slot/floor/tool0/fingers
            if any(x in g1 or x in g2 for x in ("shoulder_link_col", "upperarm_link_col", "forearm_link_col", "wrist_")):
                if scratch.contact[c].dist < -0.002:
                    col_steps += 1
                    break

    passed = (
        len(violations) == 0
        and not wrist_flip
        and col_steps == 0
        and worst_self_mm >= min_self_clearance_mm
        and max_speed <= speed_cap_rad_s + 0.02
    )
    return ScreenReport(
        passed=passed,
        max_joint_speed_rad_s=round(max_speed, 4),
        max_joint_step_deg=round(max_step_deg, 4),
        real_limit_violations=violations,
        wrist_flip_detected=wrist_flip,
        collision_steps=col_steps,
        min_self_clearance_mm=round(worst_self_mm, 2),
    )


def derive_live_insertion_chain(
    slot_xyz: Sequence[float],
    slot_xyzw: Sequence[float],
    *,
    entry_tilt_deg: float = -10.0,
    extra_height_m: float = 0.100,
) -> dict[str, tuple[np.ndarray, np.ndarray]]:
    """Live runtime authority: derive pre_insert, insert_tilted, straighten directly from slot_origin."""
    insert_flat, insert_tilted, pre_insert = pm.insert_from_slot(
        list(slot_xyz), list(slot_xyzw), tilt_deg=entry_tilt_deg, extra_height_m=extra_height_m
    )
    straighten = pm.lock_from_insert(insert_tilted[0], insert_tilted[1], tilt_deg=entry_tilt_deg)

    def _to_pair(pose_tuple):
        return np.asarray(pose_tuple[0], dtype=float), R.from_quat(pose_tuple[1]).as_matrix()

    return {
        "pre_insert": _to_pair(pre_insert),
        "insert_tilted": _to_pair(insert_tilted),
        "insert_flat": _to_pair(insert_flat),
        "straighten": _to_pair(straighten),
    }
