#!/usr/bin/env python3
"""Thesis Ch. 5.5 Extension: Multi-Axis Passive MLP Variable-Damping RL on 24 CPU Cores.

Strictly preserves physical passivity (Kronander & Billard 2016) & thesis formulation:
  - Inertia M and stiffness K (with K_z = 0) remain 100% FIXED;
  - 2-layer bounded MLP policy pi_theta(s_t) (14 -> 16 tanh -> 4 tanh = 308 params) maps
    normalized 6D wrench / depth / compliance state -> positive-definite per-axis damping scales
    (alpha_xy, alpha_z, alpha_ry) in [0.35, 3.00] + bounded feed modulation beta_v in [0.35, 1.35],
    with strict passivity rate limiting |d(alpha_i)/dt| <= 4.0 / s;
  - Trained via 24-core parallel mirrored-sampling NES/Sep-CMA-ES with 2-stage curriculum domain
    randomization across 3 independent seeds x 70 generations (unknown aluminum floor height
    floor_dz in [-4, +4] mm, friction mu in [0.10, 0.30], rigid contact solref in [0.0010, 0.0018],
    KWR75 latency 20-60 ms, visual perturbations up to +-3.0 mm / +-1.0 deg);
  - Evaluated strictly on TWO held-out paired Common Random Numbers benchmarks (N=30 Standard
    Rigid Aluminum + N=30 Harsh OOD Unknown-Floor Stress) vs fixed-parameter analytical baseline B.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import json
import math
import os
import pathlib
import sys
import time
from typing import Any

os.environ.setdefault("MUJOCO_GL", "osmesa")

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation as R

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from sim_mujoco.benchmarks.run_insertion_suite import wilson_ci_95
from sim_mujoco.cell_env import CS625MuJoCoCell
from sim_mujoco.force_control_core import (
    ContactState,
    KWR75WrenchProcessor,
    PivotAdmittanceController,
    PivotAdmittanceParams,
)
from sim_mujoco.ik_trajectory import solve_site_ik


DEFAULT_POLICY_PATH = REPO_ROOT / "runtime" / "sim_mujoco" / "rl_passive_mlp_policy.npz"


class PassiveMLPAdmittancePolicy:
    """2-layer bounded MLP passive variable-admittance policy v6 (18 -> 16 tanh -> 7 tanh = 423 params).

    Decouples alpha_x (along -10.5 deg wedge groove) from alpha_y (1-2 mm in-slot lateral Y-centering
    against unilateral inner-wall binding), alongside independent alpha_z, alpha_ry, alpha_rx, alpha_rz,
    and bounded feed modulation beta_v. Zero-initialized output layer produces exact identity
    [alpha_x=1, alpha_y=1, alpha_z=1, alpha_ry=1, alpha_rx=1, alpha_rz=1, beta_v=1] (= analytical B).
    """

    OBS_DIM = 22
    IN_DIM = 18
    HIDDEN_DIM = 16
    OUT_DIM = 7
    ALPHA_MIN = 0.85
    ALPHA_RX_MIN = 0.70
    ALPHA_MAX = 2.50
    BETA_MIN = 0.35
    BETA_MAX = 1.35
    MAX_RATE_PER_S = 4.0

    FEAT_NAMES = (
        "fx_n", "fy_n", "fz_n", "fxy_norm",
        "mx_n", "my_n", "mz_n", "depth_ratio", "tilt_rad",
        "ex_cm", "ey_cm", "ez_cm", "e_rx_rad", "e_rz_rad",
        "vxy_dm", "vz_dm", "vry", "vrx",
    )

    def __init__(self, flat_weights: np.ndarray | None = None):
        self.param_dim = (
            self.HIDDEN_DIM * self.IN_DIM
            + self.HIDDEN_DIM
            + self.OUT_DIM * self.HIDDEN_DIM
            + self.OUT_DIM
        )  # 288 + 16 + 112 + 7 = 423
        if flat_weights is None:
            self.weights = np.zeros(self.param_dim, dtype=float)
        else:
            w = np.asarray(flat_weights, dtype=float).copy()
            if w.shape == (308,):
                # Backward-compatible lift: v2 (308) -> v3 (373) -> v4/v5 (406) -> v6 (423)
                w = self._lift_v4_to_v6(self._lift_v3_to_v4(self._lift_v2_to_v3(w)))
            elif w.shape == (373,):
                w = self._lift_v4_to_v6(self._lift_v3_to_v4(w))
            elif w.shape == (406,):
                w = self._lift_v4_to_v6(w)
            if w.shape != (self.param_dim,):
                raise ValueError(f"Expected {self.param_dim} (or legacy 308/373/406) weights, got {w.shape}")
            self.weights = w
        self._unpack()
        self._last_alpha = np.ones(6, dtype=float)
        self._last_beta = 1.0
        self.max_observed_rate_per_s = 0.0
        self.min_observed_alpha = 1.0
        self.max_observed_alpha = 1.0

    @classmethod
    def _lift_v2_to_v3(cls, w_v2: np.ndarray) -> np.ndarray:
        """Lift a legacy 308-param (14->16->4) checkpoint into (17->16->5, 373 params) preserving exact behavior."""
        H = cls.HIDDEN_DIM
        W1_old = w_v2[: H * 14].reshape(H, 14)
        b1_old = w_v2[H * 14 : H * 14 + H]
        W2_old = w_v2[H * 14 + H : H * 14 + H + 4 * H].reshape(4, H)
        b2_old = w_v2[H * 14 + H + 4 * H :]
        W1_v3 = np.zeros((H, 17), dtype=float)
        col_map = [0, 1, 2, 3, 4, 5, 7, 8, 9, 10, 11, 14, 15, 16]
        for old_c, new_c in enumerate(col_map):
            W1_v3[:, new_c] = W1_old[:, old_c]
        W2_v3 = np.zeros((5, H), dtype=float)
        b2_v3 = np.zeros(5, dtype=float)
        W2_v3[0:3] = W2_old[0:3]
        b2_v3[0:3] = b2_old[0:3]
        W2_v3[3] = W2_old[2]
        b2_v3[3] = b2_old[2]
        W2_v3[4] = W2_old[3]
        b2_v3[4] = b2_old[3]
        return np.concatenate([W1_v3.ravel(), b1_old, W2_v3.ravel(), b2_v3])

    @classmethod
    def _lift_v3_to_v4(cls, w_v3: np.ndarray) -> np.ndarray:
        """Lift a 373-param (17->16->5) v3 checkpoint into (18->16->6, 406 params) preserving exact behavior."""
        H = cls.HIDDEN_DIM
        W1_old = w_v3[: H * 17].reshape(H, 17)
        b1_old = w_v3[H * 17 : H * 17 + H]
        W2_old = w_v3[H * 17 + H : H * 17 + H + 5 * H].reshape(5, H)
        b2_old = w_v3[H * 17 + H + 5 * H :]
        W1_new = np.zeros((H, cls.IN_DIM), dtype=float)
        W1_new[:, :17] = W1_old
        W2_new = np.zeros((6, H), dtype=float)
        b2_new = np.zeros(6, dtype=float)
        W2_new[0:3] = W2_old[0:3]
        b2_new[0:3] = b2_old[0:3]
        W2_new[3] = W2_old[3]
        b2_new[3] = b2_old[3]
        W2_new[4] = W2_old[3]
        b2_new[4] = b2_old[3]
        W2_new[5] = W2_old[4]
        b2_new[5] = b2_old[4]
        return np.concatenate([W1_new.ravel(), b1_old, W2_new.ravel(), b2_new])

    @classmethod
    def _lift_v4_to_v6(cls, w_v4: np.ndarray) -> np.ndarray:
        """Lift a 406-param (18->16->6) v4/v5.1 checkpoint into (18->16->7, 423 params) decoupling alpha_x & alpha_y."""
        H = cls.HIDDEN_DIM
        n1 = H * cls.IN_DIM
        n2 = n1 + H
        W1_old = w_v4[:n1].reshape(H, cls.IN_DIM)
        b1_old = w_v4[n1:n2]
        W2_old = w_v4[n2 : n2 + 6 * H].reshape(6, H)
        b2_old = w_v4[n2 + 6 * H :]
        # Duplicate shared alpha_xy row (idx 0) into both alpha_x (idx 0) and alpha_y (idx 1), shift remaining rows +1
        W2_new = np.zeros((cls.OUT_DIM, H), dtype=float)
        b2_new = np.zeros(cls.OUT_DIM, dtype=float)
        W2_new[0] = W2_old[0]
        b2_new[0] = b2_old[0]
        W2_new[1] = W2_old[0]
        b2_new[1] = b2_old[0]
        W2_new[2:7] = W2_old[1:6]
        b2_new[2:7] = b2_old[1:6]
        return np.concatenate([W1_old.ravel(), b1_old, W2_new.ravel(), b2_new])

    @classmethod
    def _lift_v3_weights(cls, w_v3: np.ndarray) -> np.ndarray:
        """Backward-compatible helper: lift 373-param v3 weights directly to current 423-param v6 layout."""
        return cls._lift_v4_to_v6(cls._lift_v3_to_v4(w_v3))

    @classmethod
    def _lift_v2_weights(cls, w_v2: np.ndarray) -> np.ndarray:
        """Backward-compatible helper: lift 308-param v2 weights directly to current 423-param v6 layout."""
        return cls._lift_v4_to_v6(cls._lift_v3_to_v4(cls._lift_v2_to_v3(w_v2)))

    def _unpack(self) -> None:
        n1 = self.HIDDEN_DIM * self.IN_DIM
        n2 = n1 + self.HIDDEN_DIM
        n3 = n2 + self.OUT_DIM * self.HIDDEN_DIM
        self.W1 = self.weights[:n1].reshape(self.HIDDEN_DIM, self.IN_DIM)
        self.b1 = self.weights[n1:n2]
        self.W2 = self.weights[n2:n3].reshape(self.OUT_DIM, self.HIDDEN_DIM)
        self.b2 = self.weights[n3:]

    def reset(self) -> None:
        self._last_alpha = np.ones(6, dtype=float)
        self._last_beta = 1.0
        self.max_observed_rate_per_s = 0.0
        self.min_observed_alpha = 1.0
        self.max_observed_alpha = 1.0

    @staticmethod
    def extract_features(obs: np.ndarray) -> np.ndarray:
        x = np.clip(np.asarray(obs, dtype=float), -5.0, 5.0)
        fxy = float(math.hypot(x[0], x[1]))
        vxy = float(math.hypot(x[14], x[15]))
        e_rx = float(x[18]) if x.size > 18 else 0.0
        e_rz = float(x[19]) if x.size > 19 else 0.0
        v_rx = float(x[20]) if x.size > 20 else 0.0
        return np.array(
            [
                x[0], x[1], x[2], fxy,
                x[3], x[4], x[5], float(np.clip(x[6], 0.0, 1.2)), x[7],
                x[10], x[11], x[12], e_rx, e_rz,
                vxy, x[16], x[17], v_rx,
            ],
            dtype=float,
        )

    def __call__(self, obs: np.ndarray, dt: float = 0.02) -> tuple[float, float, float, float, float, float, float]:
        phi = self.extract_features(obs)
        h = np.tanh(self.W1 @ phi + self.b1)
        raw = np.tanh(self.W2 @ h + self.b2)

        # Zero-centered asymmetric passive mapping: raw==0 -> exactly 1.0 (= analytical B),
        # lag-safe floor ALPHA_MIN=0.85 (B_y_min = 0.85 * 3000 = 2550 N·s/m) on X/Y/Z/Ry/Rz,
        # roll-axis floor ALPHA_RX_MIN=0.70 (B_rx_min = 0.70 * 450 = 315 N·m·s/rad) for smoother leveling,
        # and ceiling ALPHA_MAX=2.50.
        alphas = np.empty(6, dtype=float)
        max_da = self.MAX_RATE_PER_S * max(dt, 1e-4)
        for i in range(6):
            r = float(raw[i])
            lo_i = self.ALPHA_RX_MIN if i == 4 else self.ALPHA_MIN
            neg_span = 1.0 - lo_i
            target = 1.0 + (1.50 * r if r >= 0.0 else neg_span * r)
            target = float(np.clip(target, lo_i, self.ALPHA_MAX))
            a = float(np.clip(target, self._last_alpha[i] - max_da, self._last_alpha[i] + max_da))
            a = float(np.clip(a, lo_i, self.ALPHA_MAX))
            rate = abs(a - self._last_alpha[i]) / max(dt, 1e-4)
            self.max_observed_rate_per_s = max(self.max_observed_rate_per_s, rate)
            self.min_observed_alpha = min(self.min_observed_alpha, a)
            self.max_observed_alpha = max(self.max_observed_alpha, a)
            self._last_alpha[i] = a
            alphas[i] = a

        rb = float(raw[6])
        beta_target = 1.0 + (0.35 * rb if rb >= 0.0 else 0.65 * rb)
        beta_target = float(np.clip(beta_target, self.BETA_MIN, self.BETA_MAX))
        max_db = 3.0 * max(dt, 1e-4)
        beta = float(np.clip(beta_target, self._last_beta - max_db, self._last_beta + max_db))
        self._last_beta = beta
        return (
            float(alphas[0]),
            float(alphas[1]),
            float(alphas[2]),
            float(alphas[3]),
            float(alphas[4]),
            float(alphas[5]),
            beta,
        )

    def save(self, path: pathlib.Path) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        np.savez(
            path,
            policy_type="passive_mlp_v6",
            weights=self.weights,
            in_dim=self.IN_DIM,
            hidden_dim=self.HIDDEN_DIM,
            out_dim=self.OUT_DIM,
            feat_names=np.array(self.FEAT_NAMES),
        )

    def export_json(self, path: pathlib.Path) -> str:
        """Export exact 423-param v6 weights to JSON for C++17 125 Hz RealtimeAdmittanceNode."""
        import hashlib
        path.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            "policy_type": "passive_mlp_v6",
            "in_dim": self.IN_DIM,
            "hidden_dim": self.HIDDEN_DIM,
            "out_dim": self.OUT_DIM,
            "alpha_min": self.ALPHA_MIN,
            "alpha_rx_min": self.ALPHA_RX_MIN,
            "alpha_max": self.ALPHA_MAX,
            "beta_min": self.BETA_MIN,
            "beta_max": self.BETA_MAX,
            "max_rate_per_s": self.MAX_RATE_PER_S,
            "weights": [float(w) for w in self.weights.tolist()],
        }
        raw = json.dumps(payload, indent=2)
        sha = hashlib.sha256(raw.encode("utf-8")).hexdigest()[:12]
        path.write_text(raw, encoding="utf-8")
        return sha

    @classmethod
    def load(cls, path: pathlib.Path = DEFAULT_POLICY_PATH) -> "PassiveMLPAdmittancePolicy":
        data = np.load(path, allow_pickle=False)
        return cls(data["weights"])


# Backward-compatible alias for legacy imports/tests
PassiveVariableDampingPolicy = PassiveMLPAdmittancePolicy


def load_trained_rl_policy(path: pathlib.Path | None = None) -> PassiveMLPAdmittancePolicy | None:
    candidates = [pathlib.Path(path)] if path is not None else [
        REPO_ROOT / "docs" / "evidence" / "thesis_mujoco_benchmarks_20261228" / "rl_passive_mlp_policy.npz",
        DEFAULT_POLICY_PATH,
        REPO_ROOT / "docs" / "evidence" / "thesis_mujoco_benchmarks_20261225" / "rl_passive_mlp_policy.npz",
        REPO_ROOT / "docs" / "evidence" / "thesis_mujoco_benchmarks_20261224" / "rl_passive_mlp_policy.npz",
        REPO_ROOT / "docs" / "evidence" / "thesis_mujoco_benchmarks_20261222" / "rl_passive_mlp_policy.npz",
        REPO_ROOT / "docs" / "evidence" / "thesis_mujoco_benchmarks_20261221" / "rl_passive_mlp_policy.npz",
    ]
    for cand in candidates:
        if cand.exists():
            try:
                return PassiveMLPAdmittancePolicy.load(cand)
            except Exception:
                continue
    return None


# ---------------------------------------------------------------------------
# Fast per-worker cached MuJoCo cell with in-place domain randomization
# ---------------------------------------------------------------------------

_WORKER_CELL: CS625MuJoCoCell | None = None
_WORKER_SLOT_WALL_GIDS: list[int] = []
_WORKER_SLOT_ROLLER_GIDS: list[int] = []
_WORKER_FLOOR_Z_GIDS: list[tuple[int, float]] = []
_WORKER_YWALL_GIDS: list[tuple[int, float, float]] = []  # (gid, base_y, inward_sign: +1 for y_neg, -1 for y_pos)


def _get_worker_cell() -> CS625MuJoCoCell:
    global _WORKER_CELL, _WORKER_SLOT_WALL_GIDS, _WORKER_SLOT_ROLLER_GIDS, _WORKER_FLOOR_Z_GIDS, _WORKER_YWALL_GIDS
    if _WORKER_CELL is None:
        cell = CS625MuJoCoCell(slot_friction_mu=0.12, slot_solref=(0.0012, 1.0), floor_dz_mm=0.0)
        _WORKER_SLOT_WALL_GIDS = []
        _WORKER_SLOT_ROLLER_GIDS = []
        _WORKER_FLOOR_Z_GIDS = []
        _WORKER_YWALL_GIDS = []
        for gid in range(cell.model.ngeom):
            gname = mujoco.mj_id2name(cell.model, mujoco.mjtObj.mjOBJ_GEOM, gid) or ""
            if not gname.startswith("slot_"):
                continue
            if "groove" in gname or "upper_roller" in gname:
                _WORKER_SLOT_ROLLER_GIDS.append(gid)
            else:
                _WORKER_SLOT_WALL_GIDS.append(gid)
            if gname in ("slot_floor_bottom", "slot_groove_left_seat", "slot_groove_right_seat"):
                _WORKER_FLOOR_Z_GIDS.append((gid, float(cell.model.geom_pos[gid, 2])))
            if gname in ("slot_wall_y_neg", "slot_wall_y_neg_chamfer"):
                _WORKER_YWALL_GIDS.append((gid, float(cell.model.geom_pos[gid, 1]), +1.0))
            elif gname in ("slot_wall_y_pos", "slot_wall_y_pos_chamfer"):
                _WORKER_YWALL_GIDS.append((gid, float(cell.model.geom_pos[gid, 1]), -1.0))
        _WORKER_CELL = cell
    return _WORKER_CELL


def _apply_dr_in_place(
    cell: CS625MuJoCoCell,
    *,
    floor_dz_mm: float,
    slot_mu: float,
    solref_timeconst: float,
    narrow_y_mm: float = 0.0,
) -> None:
    """Mutate slot floor/roller-pocket height, wall friction, stiffness, and Y side-wall clearance in-place."""
    dz_m = float(floor_dz_mm) / 1000.0
    dy_in_m = float(narrow_y_mm) / 1000.0
    cell.floor_dz_mm = float(floor_dz_mm)
    cell.slot_floor_z_m = -0.45964 + dz_m
    for gid, base_z in _WORKER_FLOOR_Z_GIDS:
        cell.model.geom_pos[gid, 2] = base_z + dz_m
    for gid, base_y, sgn in _WORKER_YWALL_GIDS:
        cell.model.geom_pos[gid, 1] = base_y + sgn * dy_in_m
    for gid in _WORKER_SLOT_WALL_GIDS:
        cell.model.geom_friction[gid, 0] = float(slot_mu)
        cell.model.geom_solref[gid, 0] = float(solref_timeconst)
        cell.model.geom_solref[gid, 1] = 1.0
    # Rolling bearings & groove pockets scale mildly (0.03-0.08) while preserving aluminum rigidity
    roller_mu = float(np.clip(0.25 * slot_mu, 0.03, 0.09))
    for gid in _WORKER_SLOT_ROLLER_GIDS:
        cell.model.geom_friction[gid, 0] = roller_mu
        cell.model.geom_solref[gid, 0] = float(solref_timeconst)
        cell.model.geom_solref[gid, 1] = 1.0


def evaluate_insertion_episode(
    *,
    weights: np.ndarray | None,
    use_policy: bool,
    trial_id: int,
    dx_mm: float,
    dy_mm: float,
    dyaw_deg: float,
    dpitch_deg: float,
    droll_deg: float = 0.0,
    floor_dz_mm: float = 0.0,
    slot_mu: float = 0.12,
    solref_tc: float = 0.0012,
    narrow_y_mm: float = 0.0,
    delay_ms: float = 40.0,
    servo_tau_s: float = 0.22,
    ft_rate_hz: float = 50.0,
    noise_f_n: float = 0.25,
    noise_m_nm: float = 0.015,
    fast_train_mode: bool = False,
    cell_override: CS625MuJoCoCell | None = None,
    params_override: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Run one complete 444.6 mm rigid-aluminum slot insertion rollout under specified DR + real-lag scenario."""
    cell = cell_override if cell_override is not None else _get_worker_cell()
    if cell_override is None:
        _apply_dr_in_place(cell, floor_dz_mm=floor_dz_mm, slot_mu=slot_mu, solref_timeconst=solref_tc, narrow_y_mm=narrow_y_mm)
    cell.reset()

    # Anchor baseline B 100% to 2026-12-28 real 4/4 SEATED common.yaml (bench -0.75 mm Y bias zeroed in sim
    # so symmetric DR never bakes an asymmetric Y offset into the learned policy, while preserving 11-pt dx/tilt!).
    params = PivotAdmittanceParams.from_common_yaml(include_bench_y_bias=False, use_spline=True)
    if servo_tau_s > 0.05:
        params.straighten_duration_s = max(params.straighten_duration_s, 5.0)
    if params_override:
        for k, v in params_override.items():
            if hasattr(params, k):
                setattr(params, k, v)

    s_pos_true = cell.slot_origin_xyz.copy()
    s_rot_true = R.from_quat(cell.slot_origin_xyzw).as_matrix()
    dR = R.from_euler("zyx", [dyaw_deg, dpitch_deg, droll_deg], degrees=True).as_matrix()
    s_pos_est = s_pos_true + s_rot_true @ np.array([dx_mm / 1000.0, dy_mm / 1000.0, 0.0])
    s_rot_est = s_rot_true @ dR

    entry_dx_offset_m = (
        float(params.nominal_spline_knots[0][1]) / 1000.0
        if params.nominal_spline_knots
        else 0.0
    )
    setup = cell.setup_grasped_at_pre_insert(
        slot_pos_est=s_pos_est,
        slot_rot_est=s_rot_est,
        entry_tilt_deg=params.entry_tilt_deg,
        entry_dx_offset_m=entry_dx_offset_m,
    )
    ctrl_dt = 0.02
    substeps = int(round(ctrl_dt / cell.dt))
    lat_steps = max(0, int(round((delay_ms / 1000.0) / ctrl_dt)))
    rng = np.random.default_rng(10000 + trial_id)
    ft_proc = KWR75WrenchProcessor(
        carrying_workpiece=True,
        latency_steps=lat_steps,
        noise_force_std_n=noise_f_n,
        noise_torque_std_nm=noise_m_nm,
        rng=rng,
    )
    ft_proc.tare(cell.read_kwr75_raw(), cell.get_ft_site_rot())

    policy = PassiveMLPAdmittancePolicy(weights) if (use_policy and weights is not None) else None
    if policy is not None:
        policy.reset()
    ctrl = PivotAdmittanceController(
        slot_origin_pos=setup["slot_pos_est"],
        slot_origin_rot=setup["slot_rot_est"],
        pre_insert_tcp_pos=setup["start_tcp_pos"],
        straighten_tcp_pos=setup["straighten_tcp_pos"],
        straighten_tcp_rot=setup["straighten_tcp_rot"],
        tcp_to_pivot_m=setup["tcp_to_pivot_m"],
        params=params,
        admittance_policy_fn=policy,
    )

    peak_fx = peak_fz = peak_fy = peak_mx = peak_my = peak_mz = peak_m_raw = 0.0
    mz_sign_flips = 0
    last_mz_sign = 0
    m_raw_over_count = 0
    max_rim_attempts = 0
    deep_roll_errs: list[float] = []
    aborted = False
    abort_reason = ""
    q_cur = cell.get_arm_joints()
    q_act = q_cur.copy()
    zoh_period_s = (1.0 / float(ft_rate_hz)) if float(ft_rate_hz) > 0.0 else 0.0
    zoh_accum_s = zoh_period_s
    held_raw_w = cell.read_kwr75_raw()
    steps = 0
    action_hist = []
    # Accommodate 2026-12-28 real-verified cadence (12/16/2.5 mm/s + 11.5 s straighten + 220 ms servo lag -> ~55-95 s)
    max_sim_s = (105.0 if fast_train_mode else 125.0) if servo_tau_s > 0.05 else (70.0 if fast_train_mode else 85.0)
    max_steps = int(round(max_sim_s / ctrl_dt))

    for step_i in range(max_steps):
        steps = step_i + 1
        # Early-stall exit during training if jammed near slot mouth > 42 s without entering (cuts straggler time 2x)
        if fast_train_mode and (steps * ctrl_dt > 42.0) and (ctrl.depth_m < 0.050):
            aborted = True
            abort_reason = "mouth_stall_timeout"
            break
        R_ft = cell.get_ft_site_rot()
        if zoh_period_s > 0.0:
            zoh_accum_s += ctrl_dt
            if zoh_accum_s >= zoh_period_s - 1e-9:
                zoh_accum_s = zoh_accum_s % zoh_period_s
                held_raw_w = cell.read_kwr75_raw()
            raw_w = held_raw_w
        else:
            raw_w = cell.read_kwr75_raw()
        m_raw_norm = float(np.linalg.norm(raw_w[3:]))
        peak_m_raw = max(peak_m_raw, m_raw_norm)
        ext = ft_proc.process(raw_w, R_ft)
        f_slot = s_rot_true.T @ (R_ft @ ext[:3])
        m_slot = s_rot_true.T @ (R_ft @ ext[3:])
        peak_fx = max(peak_fx, abs(float(f_slot[0])))
        peak_fz = max(peak_fz, abs(float(f_slot[2])))
        peak_fy = max(peak_fy, abs(float(f_slot[1])))
        peak_mx = max(peak_mx, abs(float(m_slot[0])))
        peak_my = max(peak_my, abs(float(m_slot[1])))
        mz_val = float(m_slot[2])
        peak_mz = max(peak_mz, abs(mz_val))
        if abs(mz_val) > 2.5:
            cur_sign = 1 if mz_val > 0.0 else -1
            if last_mz_sign != 0 and cur_sign != last_mz_sign:
                mz_sign_flips += 1
            last_mz_sign = cur_sign

        if ctrl.depth_m > 0.15 and (step_i % 5 == 0):
            _, mod_rot_step = cell.get_workpiece_pose()
            r_sw_step = s_rot_true.T @ mod_rot_step
            deep_roll_errs.append(abs(math.degrees(math.asin(float(np.clip(r_sw_step[2, 0], -1.0, 1.0))))))

        if m_raw_norm > 22.0:
            m_raw_over_count += 1
        else:
            m_raw_over_count = 0
        if m_raw_over_count >= 3:
            aborted = True
            abort_reason = f"kwr75_m_raw={m_raw_norm:.2f}Nm>22.0"
            break

        # Contact-aware velocity-feedforward lag budget (mirrors real_roller_admittance_insert.py & C++17):
        # Free air allows bounded feedforward lag (no stutter); any contact immediately tightens to 2.6/2.8 mm!
        pause_feed_now = False
        feed_throttle_now = 1.0
        if servo_tau_s > 0.05:
            q_lag_now = float(np.max(np.abs(q_cur - q_act)))
            cmd_pos_now = ctrl._compose_tcp_from_pivot(
                ctrl.depth_m, ctrl.tilt_deg, ctrl.e_xyz,
                math.degrees(ctrl.e_rz), math.degrees(ctrl.e_rx),
            )[0]
            lag_mm_now = float(np.linalg.norm(cell.get_tcp_pose()[0] - cmd_pos_now) * 1000.0)
            in_impact_zone = (ctrl.depth_m < 0.095) or (ctrl.depth_m >= 0.390)
            in_contact_now = (
                in_impact_zone
                or float(np.linalg.norm(ext[:3])) >= 3.0
                or float(np.linalg.norm(ext[3:])) >= 0.9
                or ctrl.state == ContactState.RIM_SEARCH
            )
            if in_contact_now:
                lag_allow_mm = 2.6
                feed_throttle_now = float(np.clip(1.0 - max(0.0, lag_mm_now - lag_allow_mm) / 1.5, 0.0, 1.0))
                pause_feed_now = (lag_mm_now > 2.8) or (q_lag_now > 0.015)
            else:
                v_cmd_mm_s = max(float(ctrl._smooth_base_feed) * 1000.0, 2.0)
                lag_allow_mm = min(2.5 + 0.90 * v_cmd_mm_s * float(servo_tau_s), 4.8)
                feed_throttle_now = float(np.clip(1.0 - max(0.0, lag_mm_now - lag_allow_mm) / 2.2, 0.0, 1.0))
                pause_feed_now = (lag_mm_now > lag_allow_mm + 2.2) or (q_lag_now > 0.020)

        out = ctrl.step(
            ext,
            R_ft,
            ctrl_dt,
            raw_moment_norm_nm=m_raw_norm,
            pause_feed=pause_feed_now,
            feed_throttle=feed_throttle_now,
        )
        max_rim_attempts = max(max_rim_attempts, int(out.rim_search_attempts))
        action_hist.append((*out.damping_scales_x_y_z_ry_rx_rz, out.feed_scale))
        if out.aborted:
            aborted = True
            abort_reason = out.abort_reason
            break

        if not (np.all(np.isfinite(out.target_tcp_pos)) and np.all(np.isfinite(out.target_tcp_rot))):
            aborted = True
            abort_reason = "non_finite_admittance_target"
            break
        ik = solve_site_ik(cell.model, out.target_tcp_pos, out.target_tcp_rot, q_init=q_cur, mode="sim_relaxed", max_iter=(16 if fast_train_mode else 25))
        if ik.success:
            if servo_tau_s > 1e-4:
                # Realistic first-order Elite CS625 joint servo tracking lag (50% speed slider tau ~ 0.18-0.28 s)
                sub_alpha = cell.dt / (float(servo_tau_s) + cell.dt)
                for sub in range(substeps):
                    a = (sub + 1) / substeps
                    q_des_sub = (1.0 - a) * q_cur + a * ik.q
                    q_act = q_act + sub_alpha * (q_des_sub - q_act)
                    cell.data.ctrl[cell.arm_act_idx] = q_act
                    cell.step_physics(1)
            else:
                for sub in range(substeps):
                    a = (sub + 1) / substeps
                    cell.data.ctrl[cell.arm_act_idx] = (1.0 - a) * q_cur + a * ik.q
                    cell.step_physics(1)
                q_act = ik.q.copy()
            q_cur = ik.q
        else:
            cell.step_physics(substeps)

        if out.done:
            if servo_tau_s > 1e-4:
                # Let lagged actuator finish settling to final q_cur before gripper release
                settle_steps = int(round((0.30 if fast_train_mode else 0.50) / cell.dt))
                sub_alpha = cell.dt / (float(servo_tau_s) + cell.dt)
                for _ in range(settle_steps):
                    q_act = q_act + sub_alpha * (q_cur - q_act)
                    cell.data.ctrl[cell.arm_act_idx] = q_act
                    cell.step_physics(1)
            else:
                cell.step_hold(0.18 if fast_train_mode else 0.30)
            break

    seated = (ctrl.state == ContactState.SEATED) and not aborted
    if seated:
        cell.set_payload_compensation(False)
        cell.command_gripper_span_mm(240.0, duration_s=0.18 if fast_train_mode else 0.30)
        cell.step_hold(0.14 if fast_train_mode else 0.25)

    mod_pos, mod_rot = cell.get_workpiece_pose()
    bc = np.array([[-0.429, 0.033, 0.225], [0.012, 0.033, 0.225], [-0.429, 0.109, 0.225], [0.012, 0.109, 0.225]])
    bw = (mod_rot @ bc.T).T + mod_pos
    depth_mm = max(0.0, -float(np.mean((s_rot_true.T @ (bw - s_pos_true).T)[2]) * 1000.0) - 10.0)
    expected_depth_mm = 449.64 - float(floor_dz_mm)
    bot_err_mm = abs(depth_mm - expected_depth_mm)
    mod_up = mod_rot @ np.array([0.0, 0.0, -1.0])
    slot_up = s_rot_true @ np.array([0.0, 0.0, 1.0])
    tilt_deg = float(math.degrees(math.acos(np.clip(np.dot(mod_up, slot_up), -1.0, 1.0))))
    r_sw_end = s_rot_true.T @ mod_rot
    end_roll_err_deg = abs(float(math.degrees(math.asin(float(np.clip(r_sw_end[2, 0], -1.0, 1.0))))))
    mean_deep_roll_err_deg = float(np.mean(deep_roll_errs)) if deep_roll_errs else end_roll_err_deg

    success = bool(seated and bot_err_mm <= 2.0 and tilt_deg <= 1.5 and peak_fz <= params.abort_force_n + 3.0)
    sim_s = steps * ctrl_dt
    act_arr = np.asarray(action_hist, dtype=float) if action_hist else np.ones((1, 7))
    act_jerk = float(np.mean(np.abs(np.diff(act_arr, axis=0)))) if len(act_arr) > 1 else 0.0

    # C_RL_v5.1 survival-first balanced reward:
    # Wide 400-pt success spread (+260 / -140) guarantees speed NEVER overrides seating reliability,
    # while -1.80*sim_s - 2.00*slow_excess + -12*mz_flips eliminates v5's +80% crawl & Mz ping-pong!
    m_raw_excess = max(0.0, peak_m_raw - 15.0)
    slow_budget_s = 68.0 if servo_tau_s > 0.05 else 48.0
    slow_excess_s = max(0.0, sim_s - slow_budget_s)
    reward = (
        (260.0 if success else -140.0)
        - 1.35 * min(peak_fz, 120.0)
        - 0.55 * min(peak_fx, 80.0)
        - 2.20 * min(peak_fy, 60.0)
        - 2.80 * min(peak_mx, 25.0)
        - 5.00 * min(peak_my, 35.0)
        - 3.50 * min(peak_mz, 25.0)
        - 12.00 * min(mz_sign_flips, 12)
        - 4.50 * min(m_raw_excess, 20.0)
        - 10.0 * min(mean_deep_roll_err_deg, 4.0)
        - 12.0 * min(end_roll_err_deg, 4.0)
        - 1.00 * sim_s
        - 2.00 * min(slow_excess_s, 30.0)
        - 8.0 * min(bot_err_mm, 15.0)
        - 15.0 * min(tilt_deg, 8.0)
        - 5.0 * act_jerk
    )
    if aborted:
        reward -= 75.0

    return {
        "trial_id": trial_id,
        "success": success,
        "aborted": aborted,
        "abort_reason": abort_reason,
        "depth_mm": round(depth_mm, 2),
        "expected_depth_mm": round(expected_depth_mm, 2),
        "bottom_err_mm": round(bot_err_mm, 3),
        "tilt_deg": round(tilt_deg, 3),
        "end_roll_err_deg": round(end_roll_err_deg, 3),
        "mean_deep_roll_err_deg": round(mean_deep_roll_err_deg, 3),
        "rim_search_attempts": int(max_rim_attempts),
        "in_slot_y_center_steps": int(getattr(ctrl, "_inslot_y_steps_count", 0)),
        "straighten_y_center_steps": int(getattr(ctrl, "_str_y_steps_count", 0)),
        "peak_fx_n": round(peak_fx, 2),
        "peak_fz_n": round(peak_fz, 2),
        "peak_fy_n": round(peak_fy, 2),
        "peak_mx_nm": round(peak_mx, 3),
        "peak_my_nm": round(peak_my, 3),
        "peak_mz_nm": round(peak_mz, 3),
        "mz_sign_flips": int(mz_sign_flips),
        "peak_m_raw_nm": round(peak_m_raw, 3),
        "sim_time_s": round(sim_s, 2),
        "alpha_min": round(float(policy.min_observed_alpha) if policy else 1.0, 3),
        "alpha_max": round(float(policy.max_observed_alpha) if policy else 1.0, 3),
        "max_alpha_rate_per_s": round(float(policy.max_observed_rate_per_s) if policy else 0.0, 3),
        "beta_range": [round(float(act_arr[:, -1].min()), 3), round(float(act_arr[:, -1].max()), 3)],
        "reward": round(float(reward), 3),
        "floor_dz_mm": round(float(floor_dz_mm), 2),
        "servo_tau_s": round(float(servo_tau_s), 3),
        "ft_rate_hz": round(float(ft_rate_hz), 1),
    }


def _eval_candidate_batch(args) -> tuple[int, float, float, float]:
    """Evaluate ONE candidate across all scenarios in the current generation batch inside a worker."""
    cand_idx, weights, scenarios, use_policy, fast_train = args
    rewards = []
    succs = []
    fzs = []
    for sc in scenarios:
        res = evaluate_insertion_episode(
            weights=weights,
            use_policy=use_policy,
            trial_id=sc["trial_id"],
            dx_mm=sc["dx_mm"],
            dy_mm=sc["dy_mm"],
            dyaw_deg=sc["dyaw_deg"],
            dpitch_deg=sc["dpitch_deg"],
            droll_deg=sc.get("droll_deg", 0.0),
            floor_dz_mm=sc["floor_dz_mm"],
            slot_mu=sc["slot_mu"],
            solref_tc=sc["solref_tc"],
            narrow_y_mm=sc.get("narrow_y_mm", 0.0),
            delay_ms=sc["delay_ms"],
            servo_tau_s=sc.get("servo_tau_s", 0.22),
            ft_rate_hz=sc.get("ft_rate_hz", 50.0),
            fast_train_mode=fast_train,
            params_override=sc.get("params_override"),
        )
        rewards.append(res["reward"])
        succs.append(1.0 if res["success"] else 0.0)
        fzs.append(res["peak_fz_n"])
    return cand_idx, float(np.mean(rewards)), float(np.mean(succs)), float(np.mean(fzs))


def _eval_single_star(args) -> dict[str, Any]:
    weights, use_policy, sc = args
    return evaluate_insertion_episode(
        weights=weights,
        use_policy=use_policy,
        trial_id=sc["trial_id"],
        dx_mm=sc["dx_mm"],
        dy_mm=sc["dy_mm"],
        dyaw_deg=sc["dyaw_deg"],
        dpitch_deg=sc["dpitch_deg"],
        droll_deg=sc.get("droll_deg", 0.0),
        floor_dz_mm=sc["floor_dz_mm"],
        slot_mu=sc["slot_mu"],
        solref_tc=sc["solref_tc"],
        narrow_y_mm=sc.get("narrow_y_mm", 0.0),
        delay_ms=sc["delay_ms"],
        servo_tau_s=sc.get("servo_tau_s", 0.22),
        ft_rate_hz=sc.get("ft_rate_hz", 50.0),
        fast_train_mode=False,
        params_override=sc.get("params_override"),
    )


def _eval_b_params_batch(args) -> tuple[int, float, float, float, float, int]:
    """Evaluate one candidate fixed-parameter B dictionary across real-lag + standard scenarios."""
    cand_idx, p_override, scenarios = args
    rewards, succs, fzs, mzs, flips = [], [], [], [], []
    for sc in scenarios:
        res = evaluate_insertion_episode(
            weights=None,
            use_policy=False,
            trial_id=sc["trial_id"],
            dx_mm=sc["dx_mm"],
            dy_mm=sc["dy_mm"],
            dyaw_deg=sc["dyaw_deg"],
            dpitch_deg=sc["dpitch_deg"],
            droll_deg=sc.get("droll_deg", 0.0),
            floor_dz_mm=sc["floor_dz_mm"],
            slot_mu=sc["slot_mu"],
            solref_tc=sc["solref_tc"],
            narrow_y_mm=sc.get("narrow_y_mm", 0.0),
            delay_ms=sc["delay_ms"],
            servo_tau_s=sc.get("servo_tau_s", 0.22),
            ft_rate_hz=sc.get("ft_rate_hz", 50.0),
            fast_train_mode=True,
            params_override=p_override,
        )
        rewards.append(res["reward"])
        succs.append(1.0 if res["success"] else 0.0)
        fzs.append(res["peak_fz_n"])
        mzs.append(res["peak_mz_nm"])
        flips.append(res["mz_sign_flips"])
    return cand_idx, float(np.mean(rewards)), float(np.mean(succs)), float(np.mean(fzs)), float(np.mean(mzs)), int(sum(flips))


def _sample_curriculum_batch(rng: np.random.Generator, batch_size: int, gen: int, total_gens: int, seed_tag: int) -> list[dict[str, Any]]:
    """2-stage curriculum DR batch injecting rim-collision (dy +-7mm), roll skew (+-1.5deg), and real hardware lag."""
    phase2 = gen >= int(total_gens * 0.40)
    scenarios: list[dict[str, Any]] = []
    for bi in range(batch_size):
        narrow_y = 0.0
        tid = 50000 + seed_tag * 10000 + gen * 32 + bi
        mode = bi % 5
        if not phase2:
            if mode == 0:
                # Stage 1 moderate top-rim hit + roll skew (100% real 220 ms servo lag enforced)
                sign_y = 1.0 if (bi % 2 == 0) else -1.0
                dx = float(rng.uniform(-3.0, 3.0))
                dy = float(sign_y * rng.uniform(4.2, 6.2))
                dyaw = float(rng.uniform(-0.8, 0.8))
                dpitch = float(rng.uniform(-1.0, 1.0))
                droll = float(rng.uniform(-1.1, 1.1))
                fdz = float(rng.uniform(-2.5, 2.5))
                mu = float(rng.uniform(0.11, 0.22))
                solref = 0.0012
                delay = float(rng.choice([40.0, 60.0]))
                tau_s = float(rng.uniform(0.18, 0.26))
                ft_hz = float(rng.choice([32.0, 50.0, 80.0]))
            elif mode == 1:
                # Stage 1 real lag + roll leveling
                dx = float(rng.uniform(-3.5, 3.5))
                dy = float(rng.uniform(-3.5, 3.5))
                dyaw = float(rng.uniform(-1.0, 1.0))
                dpitch = float(rng.uniform(-1.0, 1.0))
                droll = float(rng.uniform(-1.2, 1.2))
                fdz = float(rng.uniform(-3.0, 3.0))
                mu = float(rng.uniform(0.12, 0.24))
                solref = float(rng.uniform(0.0010, 0.0016))
                delay = float(rng.choice([40.0, 60.0]))
                tau_s = float(rng.uniform(0.18, 0.26))
                ft_hz = float(rng.choice([32.0, 50.0, 80.0]))
            else:
                # Stage 1 nominal/floor DR (100% real 220 ms servo lag, zero 0-ms paths)
                dx = float(rng.uniform(-2.8, 2.8))
                dy = float(rng.uniform(-3.0, 3.0))
                dyaw = float(rng.uniform(-0.9, 0.9))
                dpitch = float(rng.uniform(-1.0, 1.0))
                droll = float(rng.uniform(-0.8, 0.8))
                fdz = float(rng.uniform(-3.5, 3.5))
                mu = float(rng.uniform(0.10, 0.24))
                solref = float(rng.uniform(0.0010, 0.0018))
                delay = float(rng.choice([40.0, 40.0, 60.0]))
                tau_s = float(rng.uniform(0.18, 0.28))
                ft_hz = float(rng.choice([32.0, 50.0, 80.0, 100.0]))
        else:
            if mode == 0:
                # Coupled top-rim collision (dy +-4.8..7.2 mm) + roll skew (+-0.8..1.6 deg) + 220 ms real lag
                sign_y = 1.0 if ((bi + gen) % 2 == 0) else -1.0
                sign_r = 1.0 if (((bi + gen) // 2) % 2 == 0) else -1.0
                dx = float(rng.uniform(-3.5, 3.5))
                dy = float(sign_y * rng.uniform(4.8, 7.2))
                dyaw = float(rng.uniform(-1.0, 1.0))
                dpitch = float(rng.uniform(-1.2, 1.2))
                droll = float(sign_r * rng.uniform(0.8, 1.6))
                fdz = float(rng.uniform(-3.0, 3.0))
                mu = float(rng.uniform(0.14, 0.26))
                solref = 0.0012
                delay = float(rng.choice([40.0, 60.0]))
                tau_s = float(rng.uniform(0.18, 0.26))
                ft_hz = float(rng.choice([32.0, 32.0, 50.0, 80.0]))
            elif mode == 1:
                # Wide real-calibration entry X/pitch stress
                dx = float(rng.uniform(-5.2, 5.2))
                dy = float(rng.uniform(-3.5, 3.5))
                dyaw = float(rng.uniform(-1.1, 1.1))
                dpitch = float(rng.uniform(-2.4, 2.4))
                droll = float(rng.uniform(-1.0, 1.0))
                fdz = float(rng.uniform(-2.5, 2.5))
                mu = float(rng.uniform(0.11, 0.22))
                solref = 0.0012
                delay = 40.0
                tau_s = float(rng.uniform(0.18, 0.26))
                ft_hz = float(rng.choice([32.0, 50.0, 80.0]))
            elif mode == 2:
                # Direct real-hardware lag + 32 Hz KWR75 + roll skew (+-1.0..1.6 deg, >5x real <0.3 deg)
                sign_r = 1.0 if (rng.random() >= 0.5) else -1.0
                dx = float(rng.uniform(-3.5, 3.5))
                dy = float(rng.uniform(-4.0, 4.0))
                dyaw = float(rng.uniform(-1.0, 1.0))
                dpitch = float(rng.uniform(-1.4, 1.4))
                droll = float(sign_r * rng.uniform(1.0, 1.6))
                fdz = float(rng.uniform(-3.5, 3.5))
                mu = float(rng.uniform(0.15, 0.26))
                solref = float(rng.uniform(0.0010, 0.0016))
                delay = float(rng.choice([40.0, 60.0]))
                tau_s = float(rng.uniform(0.20, 0.26))
                ft_hz = float(rng.choice([32.0, 32.0, 50.0]))
            elif mode == 3:
                # Single-corner bottom roll (+-0.9..1.6 deg) + Y rim hit (+-4.8..7.2 mm)
                sign_y = -1.0 if ((bi + gen) % 2 == 0) else 1.0
                sign_r = 1.0 if (rng.random() >= 0.5) else -1.0
                dx = float(rng.uniform(-3.5, 3.5))
                dy = float(sign_y * rng.uniform(4.8, 7.2))
                dyaw = float(rng.uniform(-0.9, 0.9))
                dpitch = float(rng.uniform(-1.0, 1.0))
                droll = float(sign_r * rng.uniform(0.9, 1.6))
                fdz = float(rng.uniform(-3.0, 3.0))
                mu = float(rng.uniform(0.14, 0.26))
                solref = 0.0012
                delay = 50.0
                tau_s = float(rng.choice([0.18, 0.22]))
                ft_hz = float(rng.choice([32.0, 50.0]))
            else:
                # Mode 4 (2026-12-25 real-trace anchored): tight side clearance + unilateral eccentric Y
                # progressive binding & straighten side-wall pinch (mirrors real 203431 / 171638 / 183142 / 114948 logs!)
                sign_y = 1.0 if ((bi + gen) % 2 == 0) else -1.0
                dx = float(rng.uniform(-3.0, 3.0))
                dy = float(sign_y * rng.uniform(1.8, 3.4))
                dyaw = float(sign_y * rng.uniform(0.55, 1.25))
                dpitch = float(rng.uniform(-1.3, 1.3))
                droll = float(rng.uniform(-1.0, 1.0))
                fdz = float(rng.uniform(-3.5, 3.5))
                mu = float(rng.uniform(0.26, 0.38))
                solref = float(rng.uniform(0.0010, 0.0016))
                delay = float(rng.choice([40.0, 60.0]))
                tau_s = float(rng.uniform(0.18, 0.26))
                ft_hz = float(rng.choice([32.0, 50.0]))
                narrow_y = float(rng.uniform(0.8, 1.3))
        scenarios.append(
            {
                "trial_id": tid,
                "dx_mm": dx,
                "dy_mm": dy,
                "dyaw_deg": dyaw,
                "dpitch_deg": dpitch,
                "droll_deg": droll,
                "floor_dz_mm": fdz,
                "slot_mu": mu,
                "solref_tc": solref,
                "narrow_y_mm": narrow_y,
                "delay_ms": delay,
                "servo_tau_s": tau_s,
                "ft_rate_hz": ft_hz,
            }
        )
    return scenarios


def build_heldout_suites(
    eval_trials: int = 30,
) -> tuple[
    list[dict[str, Any]],
    list[dict[str, Any]],
    list[dict[str, Any]],
    list[dict[str, Any]],
    list[dict[str, Any]],
]:
    """Strictly disjoint held-out paired CRN suites — ALL 6 enforce realistic 220 ms servo lag (0 zero-lag suites)."""
    rng_std = np.random.default_rng(20261220)
    std_suite = [
        {
            "trial_id": i,
            "dx_mm": float(rng_std.uniform(-2.5, 2.5)),
            "dy_mm": float(rng_std.uniform(-2.5, 2.5)),
            "dyaw_deg": float(rng_std.uniform(-0.8, 0.8)),
            "dpitch_deg": float(rng_std.uniform(-0.8, 0.8)),
            "droll_deg": 0.0,
            "floor_dz_mm": 0.0,
            "slot_mu": 0.12,
            "solref_tc": 0.0012,
            "delay_ms": 40.0,
            "servo_tau_s": 0.22,
            "ft_rate_hz": 50.0,
        }
        for i in range(eval_trials)
    ]

    rng_ood = np.random.default_rng(20261221)
    ood_suite = [
        {
            "trial_id": 1000 + i,
            "dx_mm": float(rng_ood.uniform(-3.0, 3.0)),
            "dy_mm": float(rng_ood.uniform(-3.0, 3.0)),
            "dyaw_deg": float(rng_ood.uniform(-1.0, 1.0)),
            "dpitch_deg": float(rng_ood.uniform(-1.0, 1.0)),
            "droll_deg": 0.0,
            "floor_dz_mm": float(rng_ood.uniform(-4.0, 4.0)),
            "slot_mu": 0.26,
            "solref_tc": 0.0012,
            "delay_ms": 60.0,
            "servo_tau_s": 0.22,
            "ft_rate_hz": 50.0,
        }
        for i in range(eval_trials)
    ]

    rng_wide = np.random.default_rng(20261222)
    wide_suite = [
        {
            "trial_id": 2000 + i,
            "dx_mm": float(rng_wide.uniform(-5.5, 5.5)),
            "dy_mm": float(rng_wide.uniform(-3.5, 3.5)),
            "dyaw_deg": float(rng_wide.uniform(-1.2, 1.2)),
            "dpitch_deg": float(rng_wide.uniform(-2.5, 2.5)),
            "droll_deg": 0.0,
            "floor_dz_mm": float(rng_wide.uniform(-2.0, 2.0)),
            "slot_mu": 0.16,
            "solref_tc": 0.0012,
            "delay_ms": 40.0,
            "servo_tau_s": 0.22,
            "ft_rate_hz": 50.0,
        }
        for i in range(eval_trials)
    ]

    rng_lag = np.random.default_rng(20261223)
    reallag_suite = [
        {
            "trial_id": 3000 + i,
            "dx_mm": float(rng_lag.uniform(-4.0, 4.0)),
            "dy_mm": float(rng_lag.uniform(-2.8, 2.8)),
            "dyaw_deg": float(rng_lag.uniform(-1.1, 1.1)),
            "dpitch_deg": float(rng_lag.uniform(-1.2, 1.2)),
            "droll_deg": float(rng_lag.uniform(-0.6, 0.6)),
            "floor_dz_mm": float(rng_lag.uniform(-3.5, 3.5)),
            "slot_mu": float(rng_lag.uniform(0.12, 0.28)),
            "solref_tc": 0.0012,
            "delay_ms": float(rng_lag.choice([40.0, 60.0])),
            "servo_tau_s": float(rng_lag.uniform(0.18, 0.28)),
            "ft_rate_hz": float(rng_lag.choice([32.0, 50.0, 80.0, 100.0])),
        }
        for i in range(eval_trials)
    ]

    rng_rim = np.random.default_rng(20261224)
    rim_roll_suite = []
    half = eval_trials // 2
    for i in range(eval_trials):
        if i < half:
            # Guaranteed top-rim collision band dy in +/-[4.5, 7.0] mm paired with roll & lag
            sign_y = 1.0 if (i % 2 == 0) else -1.0
            dy_mm = float(sign_y * rng_rim.uniform(4.5, 7.0))
            droll_deg = float(rng_rim.uniform(-1.5, 1.5))
        else:
            # Full Y range paired with heavy roll-leveling skew (even trials biased to +/-[0.8, 1.5] deg)
            dy_mm = float(rng_rim.uniform(-7.0, 7.0))
            if i % 2 == 0:
                sign_r = 1.0 if ((i // 2) % 2 == 0) else -1.0
                droll_deg = float(sign_r * rng_rim.uniform(0.8, 1.5))
            else:
                droll_deg = float(rng_rim.uniform(-1.5, 1.5))
        rim_roll_suite.append(
            {
                "trial_id": 4000 + i,
                "dx_mm": float(rng_rim.uniform(-4.5, 4.5)),
                "dy_mm": dy_mm,
                "dyaw_deg": float(rng_rim.uniform(-1.0, 1.0)),
                "dpitch_deg": float(rng_rim.uniform(-1.2, 1.2)),
                "droll_deg": droll_deg,
                "floor_dz_mm": float(rng_rim.uniform(-3.0, 3.0)),
                "slot_mu": float(rng_rim.uniform(0.12, 0.26)),
                "solref_tc": 0.0012,
                "delay_ms": float(rng_rim.choice([40.0, 60.0])),
                "servo_tau_s": float(rng_rim.uniform(0.18, 0.28)),
                "ft_rate_hz": float(rng_rim.choice([32.0, 50.0, 80.0, 100.0])),
            }
        )
    return std_suite, ood_suite, wide_suite, reallag_suite, rim_roll_suite


def build_eccentric_y_binding_suite(eval_trials: int = 30) -> list[dict[str, Any]]:
    """6th held-out paired CRN suite anchored to real traces (203431/171638/183142/114948):
    tight 1.3-1.8 mm side clearance + unilateral in-slot Y eccentricity (1.8..3.4 mm) + high wall friction (0.26..0.38) + real lag."""
    rng_ey = np.random.default_rng(20261225)
    suite: list[dict[str, Any]] = []
    for i in range(eval_trials):
        sign_y = 1.0 if (i % 2 == 0) else -1.0
        suite.append({
            "trial_id": 6000 + i,
            "dx_mm": float(rng_ey.uniform(-3.0, 3.0)),
            "dy_mm": float(sign_y * rng_ey.uniform(1.8, 3.4)),
            "dyaw_deg": float(sign_y * rng_ey.uniform(0.55, 1.25)),
            "dpitch_deg": float(rng_ey.uniform(-1.2, 1.2)),
            "droll_deg": float(rng_ey.uniform(-1.0, 1.0)),
            "floor_dz_mm": float(rng_ey.uniform(-3.0, 3.0)),
            "slot_mu": float(rng_ey.uniform(0.26, 0.38)),
            "solref_tc": 0.0012,
            "narrow_y_mm": float(rng_ey.uniform(0.9, 1.4)),
            "delay_ms": float(rng_ey.choice([40.0, 60.0])),
            "servo_tau_s": float(rng_ey.uniform(0.18, 0.26)),
            "ft_rate_hz": float(rng_ey.choice([32.0, 50.0])),
        })
    return suite


def _aggregate_eval(rows: list[dict[str, Any]]) -> dict[str, Any]:
    succ = sum(1 for r in rows if r["success"])
    return {
        "n": len(rows),
        "success": succ,
        "success_rate": round(succ / max(1, len(rows)), 4),
        "wilson_95_ci": list(wilson_ci_95(succ, len(rows))),
        "aborted_count": sum(1 for r in rows if r["aborted"]),
        "mean_depth_mm": round(float(np.mean([r["depth_mm"] for r in rows])), 2),
        "mean_bottom_err_mm": round(float(np.mean([r["bottom_err_mm"] for r in rows])), 3),
        "mean_tilt_deg": round(float(np.mean([r["tilt_deg"] for r in rows])), 3),
        "mean_end_roll_err_deg": round(float(np.mean([r.get("end_roll_err_deg", 0.0) for r in rows])), 3),
        "mean_deep_roll_err_deg": round(float(np.mean([r.get("mean_deep_roll_err_deg", 0.0) for r in rows])), 3),
        "mean_rim_search_attempts": round(float(np.mean([r.get("rim_search_attempts", 0) for r in rows])), 2),
        "rim_search_triggered_count": int(sum(1 for r in rows if r.get("rim_search_attempts", 0) > 0)),
        "mean_in_slot_y_steps": round(float(np.mean([r.get("in_slot_y_center_steps", 0) for r in rows])), 2),
        "in_slot_y_triggered_count": int(sum(1 for r in rows if r.get("in_slot_y_center_steps", 0) > 0)),
        "mean_straighten_y_steps": round(float(np.mean([r.get("straighten_y_center_steps", 0) for r in rows])), 2),
        "straighten_y_triggered_count": int(sum(1 for r in rows if r.get("straighten_y_center_steps", 0) > 0)),
        "mean_peak_fx_n": round(float(np.mean([r.get("peak_fx_n", 0.0) for r in rows])), 2),
        "mean_peak_fz_n": round(float(np.mean([r["peak_fz_n"] for r in rows])), 2),
        "max_peak_fz_n": round(float(np.max([r["peak_fz_n"] for r in rows])), 2),
        "mean_peak_fy_n": round(float(np.mean([r["peak_fy_n"] for r in rows])), 2),
        "mean_peak_mx_nm": round(float(np.mean([r.get("peak_mx_nm", 0.0) for r in rows])), 3),
        "mean_peak_my_nm": round(float(np.mean([r["peak_my_nm"] for r in rows])), 3),
        "mean_peak_mz_nm": round(float(np.mean([r.get("peak_mz_nm", 0.0) for r in rows])), 3),
        "total_mz_sign_flips": int(sum(r.get("mz_sign_flips", 0) for r in rows)),
        "mean_peak_m_raw_nm": round(float(np.mean([r.get("peak_m_raw_nm", 0.0) for r in rows])), 3),
        "max_peak_m_raw_nm": round(float(np.max([r.get("peak_m_raw_nm", 0.0) for r in rows])), 3),
        "mean_time_s": round(float(np.mean([r["sim_time_s"] for r in rows])), 2),
        "alpha_range": [
            round(min(r["alpha_min"] for r in rows), 3),
            round(max(r["alpha_max"] for r in rows), 3),
        ],
        "max_alpha_rate_per_s": round(max(r["max_alpha_rate_per_s"] for r in rows), 3),
        "passivity_verified": bool(
            min(r["alpha_min"] for r in rows) >= PassiveMLPAdmittancePolicy.ALPHA_RX_MIN - 1e-6
            and max(r["max_alpha_rate_per_s"] for r in rows) <= PassiveMLPAdmittancePolicy.MAX_RATE_PER_S + 0.05
        ),
        "mean_reward": round(float(np.mean([r["reward"] for r in rows])), 3),
    }


def _eval_val_parallel(
    pool: concurrent.futures.ProcessPoolExecutor,
    weights: np.ndarray | None,
    val_scenarios: list[dict[str, Any]],
    use_policy: bool,
) -> tuple[float, float, float]:
    """Evaluate validation anchor scenarios in parallel across all 24 workers (~0.9 s)."""
    tasks = [(weights, use_policy, sc) for sc in val_scenarios]
    rows = list(pool.map(_eval_single_star, tasks))
    return (
        float(np.mean([r["reward"] for r in rows])),
        float(np.mean([1.0 if r["success"] else 0.0 for r in rows])),
        float(np.mean([r["peak_fz_n"] for r in rows])),
    )


def _train_single_seed(
    pool: concurrent.futures.ProcessPoolExecutor,
    *,
    seed_idx: int,
    seed: int,
    generations: int,
    pop_size: int,
    train_batch: int,
    val_scenarios: list[dict[str, Any]],
    init_weights: np.ndarray | None = None,
) -> dict[str, Any]:
    """Train one independent seed via antithetic mirrored NES + Adam momentum + parallel validation elitism."""
    t_s0 = time.perf_counter()
    rng = np.random.default_rng(seed)
    proto = PassiveMLPAdmittancePolicy()
    dim = proto.param_dim
    n_hid_w = proto.HIDDEN_DIM * proto.IN_DIM
    n_hid_end = n_hid_w + proto.HIDDEN_DIM

    # Fixed validation anchor score of baseline B (parallel across 24 workers!)
    base_val_r, base_val_succ, base_val_fz = _eval_val_parallel(pool, None, val_scenarios, False)

    if init_weights is not None:
        mu = np.asarray(init_weights, dtype=float).copy()
        # Surgical warm-start fine-tuning (v5.1 -> v6 decoupled X/Y): gentle sigma preserves 99%+ safety while unlocking alpha_x != alpha_y!
        sigma_base = np.full(dim, 0.030, dtype=float)
        sigma_base[n_hid_end:] = 0.085
        lr = 0.022
        init_r, init_succ, init_fz = _eval_val_parallel(pool, mu, val_scenarios, True)
        if init_r >= base_val_r:
            best_w = mu.copy()
            best_val_r, best_val_succ, best_val_fz = init_r, init_succ, init_fz
        else:
            best_w = np.zeros(dim, dtype=float)
            best_val_r, best_val_succ, best_val_fz = base_val_r, base_val_succ, base_val_fz
    else:
        # Identity-centered Xavier initialization:
        # W1 initialized with rich O(1/sqrt(18)) features so h = tanh(W1 phi) is immediately informative,
        # while output layer W2 = 0, b2 = 0 so initial policy output is EXACTLY [1..1] (= analytical B)!
        mu = np.zeros(dim, dtype=float)
        mu[:n_hid_w] = rng.normal(0.0, 1.0 / math.sqrt(proto.IN_DIM), size=n_hid_w)
        mu[n_hid_w:n_hid_end] = rng.normal(0.0, 0.10, size=proto.HIDDEN_DIM)
        sigma_base = np.full(dim, 0.080, dtype=float)
        sigma_base[n_hid_end:] = 0.155
        lr = 0.038
        best_w = mu.copy()
        best_val_r, best_val_succ, best_val_fz = base_val_r, base_val_succ, base_val_fz

    sigma = sigma_base.copy()
    m_adam = np.zeros(dim, dtype=float)
    v_adam = np.zeros(dim, dtype=float)
    last_val_r = best_val_r
    last_val_succ = best_val_succ

    half_pop = max(4, pop_size // 2)
    actual_pop = half_pop * 2
    history: list[dict[str, Any]] = []

    for gen in range(generations):
        scenarios = _sample_curriculum_batch(rng, train_batch, gen, generations, seed_idx)
        eps = rng.normal(0.0, 1.0, size=(half_pop, dim))
        # Antithetic mirrored perturbations (+eps, -eps) cut gradient variance in half!
        cands = []
        for k in range(half_pop):
            cands.append(mu + sigma * eps[k])
            cands.append(mu - sigma * eps[k])

        tasks = [(ci, cands[ci], scenarios, True, True) for ci in range(actual_pop)]
        outs = list(pool.map(_eval_candidate_batch, tasks))
        outs.sort(key=lambda x: x[0])

        rewards = np.array([o[1] for o in outs], dtype=float)
        succs = np.array([o[2] for o in outs], dtype=float)
        fzs = np.array([o[3] for o in outs], dtype=float)

        # Centered rank-based utility shaping (Salimans et al. 2017 ES / NES) -> robust to outlier spikes!
        ranks = np.empty(actual_pop, dtype=float)
        ranks[np.argsort(rewards)] = np.linspace(-0.5, 0.5, actual_pop)
        grad = np.zeros(dim, dtype=float)
        for k in range(half_pop):
            grad += (ranks[2 * k] - ranks[2 * k + 1]) * eps[k]
        grad /= (half_pop * np.maximum(sigma, 1e-4))
        grad -= 0.015 * mu

        # Trust-region Adam update on mu with cosine LR & sigma annealing for tight 3-seed convergence
        t_step = gen + 1
        m_adam = 0.85 * m_adam + 0.15 * grad
        v_adam = 0.98 * v_adam + 0.02 * (grad * grad)
        m_hat = m_adam / (1.0 - 0.85 ** t_step)
        v_hat = v_adam / (1.0 - 0.98 ** t_step)
        cos_fac = 0.5 * (1.0 + math.cos(math.pi * gen / max(1, generations)))
        lr_t = lr * (0.15 + 0.85 * cos_fac)
        step_mu = np.clip(lr_t * m_hat / (np.sqrt(v_hat) + 1e-6), -0.075, 0.075)
        mu = np.clip(mu + step_mu, -2.5, 2.5)

        anneal = 0.25 + 0.75 * cos_fac
        sigma = sigma_base * anneal

        # Evaluate current mu on fixed validation anchor every 2 generations (gives smooth dual-curve convergence!)
        # and also check top population candidate every 4 gens + final gen.
        val_r_log = None
        val_succ_log = None
        val_every = 2
        if gen == 0 or (gen + 1) % val_every == 0 or gen == generations - 1:
            vr_mu, vs_mu, vfz_mu = _eval_val_parallel(pool, mu.copy(), val_scenarios, True)
            val_r_log = round(float(vr_mu), 3)
            val_succ_log = round(float(vs_mu), 4)
            last_val_r = float(vr_mu)
            last_val_succ = float(vs_mu)
            if vr_mu > best_val_r:
                best_val_r = vr_mu
                best_val_succ = vs_mu
                best_val_fz = vfz_mu
                best_w = mu.copy()
            elif vr_mu < best_val_r - 20.0:
                # Soft elite pullback prevents noisy minibatch drift without freezing exploration
                mu = 0.65 * best_w + 0.35 * mu
                m_adam *= 0.30
            if (gen + 1) % (val_every * 2) == 0 or gen == generations - 1:
                top_ci = int(np.argmax(rewards))
                vr_top, vs_top, vfz_top = _eval_val_parallel(pool, cands[top_ci].copy(), val_scenarios, True)
                if vr_top > best_val_r:
                    best_val_r = vr_top
                    best_val_succ = vs_top
                    best_val_fz = vfz_top
                    best_w = cands[top_ci].copy()

        rec = {
            "gen": gen,
            "stage": 1 if gen < int(generations * 0.40) else 2,
            "mean_reward": round(float(rewards.mean()), 3),
            "max_reward": round(float(rewards.max()), 3),
            "mean_success": round(float(succs.mean()), 4),
            "mean_peak_fz_n": round(float(fzs.mean()), 2),
            "val_reward": val_r_log,
            "val_success": val_succ_log,
            "val_reward_held": round(float(last_val_r), 3),
            "val_success_held": round(float(last_val_succ), 4),
            "best_val_reward": round(float(best_val_r), 3),
            "best_val_success": round(float(best_val_succ), 4),
            "best_val_fz_n": round(float(best_val_fz), 2),
        }
        history.append(rec)
        if gen == 0 or (gen + 1) % 6 == 0 or gen == generations - 1:
            print(
                f"  [Seed {seed_idx+1} | Gen {gen+1:2d}/{generations} S{rec['stage']}] "
                f"train_R={rec['mean_reward']:+6.2f} succ={rec['mean_success']*100:5.1f}% Fz={rec['mean_peak_fz_n']:4.1f}N | "
                f"cur_val_R={last_val_r:+6.2f} best_val_R={best_val_r:+6.2f} (base={base_val_r:+6.2f}) "
                f"val_succ={best_val_succ*100:5.1f}% val_Fz={best_val_fz:4.1f}N",
                flush=True,
            )

    return {
        "seed_idx": seed_idx,
        "seed": seed,
        "baseline_val_reward": round(float(base_val_r), 3),
        "baseline_val_success": round(float(base_val_succ), 4),
        "baseline_val_fz_n": round(float(base_val_fz), 2),
        "best_val_reward": round(float(best_val_r), 3),
        "best_val_success": round(float(best_val_succ), 4),
        "best_val_fz_n": round(float(best_val_fz), 2),
        "best_weights": best_w,
        "wall_time_s": round(time.perf_counter() - t_s0, 2),
        "history": history,
    }


def train_and_evaluate(
    *,
    seeds: tuple[int, ...] = (20261221, 20261222, 20261223),
    generations: int = 70,
    pop_size: int = 24,
    train_batch: int = 5,
    eval_trials: int = 30,
    workers: int = 24,
    init_policy_path: pathlib.Path | None = None,
) -> dict[str, Any]:
    t0 = time.perf_counter()
    init_weights = None
    if init_policy_path is not None and init_policy_path.exists():
        init_weights = PassiveMLPAdmittancePolicy.load(init_policy_path).weights.copy()
        print(f"Warm-starting 3-seed RL fine-tuning from {init_policy_path}", flush=True)
    # Stratified 24-scenario internal validation anchor (strictly disjoint from held-out eval, 1 exact wave on 24 cores!):
    # 9 Stage-1 nominal/moderate-lag cases + 15 Stage-2 balanced rim/roll/real-lag/eccentric-Y cases (3 of each Mode 0..4).
    val_rng = np.random.default_rng(999999)
    val_scenarios = (
        _sample_curriculum_batch(val_rng, 9, 0, generations, 98)
        + _sample_curriculum_batch(val_rng, 15, generations - 1, generations, 99)
    )

    seed_runs = []
    with concurrent.futures.ProcessPoolExecutor(max_workers=workers) as pool:
        for s_idx, sd in enumerate(seeds):
            print(f"\n=== Training Passive MLP RL Seed {s_idx+1}/{len(seeds)} (seed={sd}, gens={generations}, pop={pop_size}, batch={train_batch}) ===", flush=True)
            s_out = _train_single_seed(
                pool,
                seed_idx=s_idx,
                seed=sd,
                generations=generations,
                pop_size=pop_size,
                train_batch=train_batch,
                val_scenarios=val_scenarios,
                init_weights=init_weights,
            )
            seed_runs.append(s_out)
            # Save best-so-far checkpoint after each completed seed for crash resilience
            best_so_far = max(seed_runs, key=lambda r: r["best_val_reward"])
            PassiveMLPAdmittancePolicy(best_so_far["best_weights"]).save(DEFAULT_POLICY_PATH)

        # Pick best checkpoint across all seeds on internal validation anchor
        best_seed_run = max(seed_runs, key=lambda r: r["best_val_reward"])
        best_w = best_seed_run["best_weights"]
        policy = PassiveMLPAdmittancePolicy(best_w)
        policy.save(DEFAULT_POLICY_PATH)
        policy.export_json(DEFAULT_POLICY_PATH.with_suffix(".json"))
        # Also save legacy path copy for backward compatibility
        legacy_p = REPO_ROOT / "runtime" / "sim_mujoco" / "rl_variable_damping_policy.npz"
        policy.save(legacy_p)

        # Strictly disjoint held-out CRN evaluation: 6 suites including Rim+Roll and Eccentric-Y Binding (N=30 each)
        std_suite, ood_suite, wide_suite, reallag_suite, rim_roll_suite = build_heldout_suites(eval_trials=eval_trials)
        ecc_y_suite = build_eccentric_y_binding_suite(eval_trials=eval_trials)
        print("\n=== Running Held-Out Paired CRN Evaluation (6 Suites x N=%d) ===" % eval_trials, flush=True)
        std_fixed = list(pool.map(_eval_single_star, [(None, False, sc) for sc in std_suite]))
        std_rl = list(pool.map(_eval_single_star, [(best_w, True, sc) for sc in std_suite]))
        ood_fixed = list(pool.map(_eval_single_star, [(None, False, sc) for sc in ood_suite]))
        ood_rl = list(pool.map(_eval_single_star, [(best_w, True, sc) for sc in ood_suite]))
        wide_fixed = list(pool.map(_eval_single_star, [(None, False, sc) for sc in wide_suite]))
        wide_rl = list(pool.map(_eval_single_star, [(best_w, True, sc) for sc in wide_suite]))
        lag_fixed = list(pool.map(_eval_single_star, [(None, False, sc) for sc in reallag_suite]))
        lag_rl = list(pool.map(_eval_single_star, [(best_w, True, sc) for sc in reallag_suite]))
        legacy_no_rim_ov = {
            "rim_search_enabled": False,
            "B_rx": 210.6,
            "K_rx": 36.3,
            "max_corr_rx_deg": 1.2,
            "max_corr_y_m": 0.010,
            "bottom_level_mx_threshold_nm": 999.0,
        }
        rim_legacy_b = list(pool.map(_eval_single_star, [(None, False, {**sc, "params_override": legacy_no_rim_ov}) for sc in rim_roll_suite]))
        rim_fixed = list(pool.map(_eval_single_star, [(None, False, sc) for sc in rim_roll_suite]))
        rim_rl = list(pool.map(_eval_single_star, [(best_w, True, sc) for sc in rim_roll_suite]))
        legacy_soft_y_ov = {
            "B_xyz": (820.0, 1400.0, 726.9),
            "B_rx": 200.0,
            "B_ry": 34.4,
            "B_rz": 180.0,
            "in_slot_y_center_enabled": False,
            "straighten_y_center_enabled": False,
        }
        ecc_legacy_b = list(pool.map(_eval_single_star, [(None, False, {**sc, "params_override": legacy_soft_y_ov}) for sc in ecc_y_suite]))
        ecc_fixed = list(pool.map(_eval_single_star, [(None, False, sc) for sc in ecc_y_suite]))
        ecc_rl = list(pool.map(_eval_single_star, [(best_w, True, sc) for sc in ecc_y_suite]))

    # Aggregate 3-seed learning curves (mean +- std per generation) for Thesis Ch. 5.5
    mean_curve = []
    for g in range(generations):
        tr_r = [sr["history"][g]["mean_reward"] for sr in seed_runs]
        tr_s = [sr["history"][g]["mean_success"] for sr in seed_runs]
        cv_r = [sr["history"][g].get("val_reward_held", sr["history"][g]["best_val_reward"]) for sr in seed_runs]
        cv_s = [sr["history"][g].get("val_success_held", sr["history"][g]["best_val_success"]) for sr in seed_runs]
        raw_vr = [sr["history"][g]["val_reward"] for sr in seed_runs if sr["history"][g].get("val_reward") is not None]
        bv_r = [sr["history"][g]["best_val_reward"] for sr in seed_runs]
        bv_s = [sr["history"][g]["best_val_success"] for sr in seed_runs]
        mean_curve.append({
            "gen": g + 1,
            "stage": seed_runs[0]["history"][g]["stage"],
            "train_reward_mean": round(float(np.mean(tr_r)), 3),
            "train_reward_std": round(float(np.std(tr_r)), 3),
            "train_success_mean": round(float(np.mean(tr_s)), 4),
            "val_reward_mean": round(float(np.mean(raw_vr)), 3) if len(raw_vr) == len(seed_runs) else None,
            "val_reward_std": round(float(np.std(raw_vr)), 3) if len(raw_vr) == len(seed_runs) else None,
            "val_reward_held_mean": round(float(np.mean(cv_r)), 3),
            "val_reward_held_std": round(float(np.std(cv_r)), 3),
            "val_success_held_mean": round(float(np.mean(cv_s)), 4),
            "best_val_reward_mean": round(float(np.mean(bv_r)), 3),
            "best_val_reward_std": round(float(np.std(bv_r)), 3),
            "best_val_success_mean": round(float(np.mean(bv_s)), 4),
        })

    agg_std_fixed = _aggregate_eval(std_fixed)
    agg_std_rl = _aggregate_eval(std_rl)
    agg_ood_fixed = _aggregate_eval(ood_fixed)
    agg_ood_rl = _aggregate_eval(ood_rl)
    agg_wide_fixed = _aggregate_eval(wide_fixed)
    agg_wide_rl = _aggregate_eval(wide_rl)
    agg_lag_fixed = _aggregate_eval(lag_fixed)
    agg_lag_rl = _aggregate_eval(lag_rl)
    agg_rim_legacy = _aggregate_eval(rim_legacy_b)
    agg_rim_fixed = _aggregate_eval(rim_fixed)
    agg_rim_rl = _aggregate_eval(rim_rl)
    agg_ecc_legacy = _aggregate_eval(ecc_legacy_b)
    agg_ecc_fixed = _aggregate_eval(ecc_fixed)
    agg_ecc_rl = _aggregate_eval(ecc_rl)

    total_rollouts = len(seeds) * generations * pop_size * train_batch
    curves_payload = {
        "policy_type": "PassiveMLPAdmittancePolicy v6 (18->16->7, 423 params, decoupled alpha_x/alpha_y)",
        "seeds": list(seeds),
        "generations": generations,
        "pop_size": pop_size,
        "train_batch": train_batch,
        "total_train_rollouts": total_rollouts,
        "baseline_val_reward": seed_runs[0]["baseline_val_reward"],
        "baseline_val_success": seed_runs[0]["baseline_val_success"],
        "mean_curve": mean_curve,
        "per_seed": [
            {k: v for k, v in sr.items() if k != "best_weights"}
            for sr in seed_runs
        ],
    }

    report = {
        "method": "24-core 3-seed Decoupled-XY Eccentric-Y + Rim+Roll + Real-Lag Curriculum Antithetic-NES Passive MLP Variable Admittance v6 (Ch. 5.5)",
        "policy_architecture": "18 -> 16 (tanh) -> 7 (tanh), 423 params -> [alpha_x, alpha_y, alpha_z, alpha_ry, alpha_rx, alpha_rz, beta_v]",
        "passivity_constraints": {
            "K_z": 0.0,
            "alpha_bounds": [PassiveMLPAdmittancePolicy.ALPHA_MIN, PassiveMLPAdmittancePolicy.ALPHA_MAX],
            "alpha_rx_bounds": [PassiveMLPAdmittancePolicy.ALPHA_RX_MIN, PassiveMLPAdmittancePolicy.ALPHA_MAX],
            "beta_feed_bounds": [PassiveMLPAdmittancePolicy.BETA_MIN, PassiveMLPAdmittancePolicy.BETA_MAX],
            "max_dalpha_dt_per_s": PassiveMLPAdmittancePolicy.MAX_RATE_PER_S,
        },
        "training": {
            "seeds": list(seeds),
            "generations": generations,
            "pop_size": pop_size,
            "train_batch": train_batch,
            "total_train_rollouts": total_rollouts,
            "best_seed": best_seed_run["seed"],
            "best_val_reward": best_seed_run["best_val_reward"],
            "baseline_val_reward": best_seed_run["baseline_val_reward"],
            "wall_time_s": round(time.perf_counter() - t0, 2),
        },
        "policy_path": str(DEFAULT_POLICY_PATH.relative_to(REPO_ROOT)),
        "fixed_damping_baseline": agg_std_fixed,
        "variable_damping_rl": agg_std_rl,
        "standard_rigid_al_n30": {
            "fixed_B": agg_std_fixed,
            "passive_mlp_C_RL": agg_std_rl,
            "trials_B": std_fixed,
            "trials_C_RL": std_rl,
        },
        "harsh_ood_unknown_floor_n30": {
            "fixed_B": agg_ood_fixed,
            "passive_mlp_C_RL": agg_ood_rl,
            "trials_B": ood_fixed,
            "trials_C_RL": ood_rl,
        },
        "wide_calib_error_n30": {
            "fixed_B": agg_wide_fixed,
            "passive_mlp_C_RL": agg_wide_rl,
            "trials_B": wide_fixed,
            "trials_C_RL": wide_rl,
        },
        "real_hardware_lag_n30": {
            "fixed_B": agg_lag_fixed,
            "passive_mlp_C_RL": agg_lag_rl,
            "trials_B": lag_fixed,
            "trials_C_RL": lag_rl,
        },
        "rim_collision_and_roll_n30": {
            "legacy_B_no_rim_old_rx": agg_rim_legacy,
            "fixed_B": agg_rim_fixed,
            "passive_mlp_C_RL": agg_rim_rl,
            "trials_legacy_B": rim_legacy_b,
            "trials_B": rim_fixed,
            "trials_C_RL": rim_rl,
        },
        "eccentric_y_binding_n30": {
            "legacy_B_soft_By1400": agg_ecc_legacy,
            "fixed_B": agg_ecc_fixed,
            "passive_mlp_C_RL": agg_ecc_rl,
            "trials_legacy_B": ecc_legacy_b,
            "trials_B": ecc_fixed,
            "trials_C_RL": ecc_rl,
        },
    }

    out_dir = REPO_ROOT / "runtime" / "sim_mujoco"
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "rl_training_curves.json").write_text(json.dumps(curves_payload, indent=2), encoding="utf-8")
    out_p = out_dir / "rl_variable_damping_report.json"
    out_p.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"\nSaved RL policy -> {DEFAULT_POLICY_PATH}")
    print(f"Saved 3-seed training curves -> {out_dir / 'rl_training_curves.json'}")
    print(f"Saved Ch. 5.5 RL report -> {out_p} (wall={report['training']['wall_time_s']} s)")
    print(
        f"STANDARD RIGID-AL N={eval_trials}: B={agg_std_fixed['success']}/{agg_std_fixed['n']} Fz={agg_std_fixed['mean_peak_fz_n']}N Mz={agg_std_fixed['mean_peak_mz_nm']}Nm Mraw={agg_std_fixed['mean_peak_m_raw_nm']}Nm"
        f" | C_RL={agg_std_rl['success']}/{agg_std_rl['n']} Fz={agg_std_rl['mean_peak_fz_n']}N Mz={agg_std_rl['mean_peak_mz_nm']}Nm Mraw={agg_std_rl['mean_peak_m_raw_nm']}Nm"
    )
    print(
        f"HARSH OOD +-4mm FLOOR N={eval_trials}: B={agg_ood_fixed['success']}/{agg_ood_fixed['n']} Fz={agg_ood_fixed['mean_peak_fz_n']}N Mraw={agg_ood_fixed['mean_peak_m_raw_nm']}Nm"
        f" | C_RL={agg_ood_rl['success']}/{agg_ood_rl['n']} Fz={agg_ood_rl['mean_peak_fz_n']}N Mraw={agg_ood_rl['mean_peak_m_raw_nm']}Nm"
    )
    print(
        f"WIDE CALIB (+-5.5mm/+-2.5deg) N={eval_trials}: B={agg_wide_fixed['success']}/{agg_wide_fixed['n']} Fx={agg_wide_fixed['mean_peak_fx_n']}N Mraw={agg_wide_fixed['mean_peak_m_raw_nm']}Nm"
        f" | C_RL={agg_wide_rl['success']}/{agg_wide_rl['n']} Fx={agg_wide_rl['mean_peak_fx_n']}N Mraw={agg_wide_rl['mean_peak_m_raw_nm']}Nm"
    )
    print(
        f"REAL-LAG (0.18-0.28s,32-100Hz,Rx/Rz) N={eval_trials}: B={agg_lag_fixed['success']}/{agg_lag_fixed['n']} Mz={agg_lag_fixed['mean_peak_mz_nm']}Nm flips={agg_lag_fixed['total_mz_sign_flips']} Mraw={agg_lag_fixed['mean_peak_m_raw_nm']}Nm"
        f" | C_RL={agg_lag_rl['success']}/{agg_lag_rl['n']} Mz={agg_lag_rl['mean_peak_mz_nm']}Nm flips={agg_lag_rl['total_mz_sign_flips']} Mraw={agg_lag_rl['mean_peak_m_raw_nm']}Nm"
    )
    print(
        f"RIM+ROLL (dy+-7mm,droll+-1.5deg,lag) N={eval_trials}: "
        f"legacy_B={agg_rim_legacy['success']}/{agg_rim_legacy['n']} (roll={agg_rim_legacy['mean_end_roll_err_deg']}deg Mx={agg_rim_legacy['mean_peak_mx_nm']}Nm) | "
        f"B_v6={agg_rim_fixed['success']}/{agg_rim_fixed['n']} (roll={agg_rim_fixed['mean_end_roll_err_deg']}deg Mx={agg_rim_fixed['mean_peak_mx_nm']}Nm Mraw={agg_rim_fixed['mean_peak_m_raw_nm']}Nm) | "
        f"C_RL_v6={agg_rim_rl['success']}/{agg_rim_rl['n']} (roll={agg_rim_rl['mean_end_roll_err_deg']}deg Mx={agg_rim_rl['mean_peak_mx_nm']}Nm Mraw={agg_rim_rl['mean_peak_m_raw_nm']}Nm)"
    )
    print(
        f"ECCENTRIC-Y BINDING (dy+-1.7..3.1mm,mu=0.24..0.35,lag) N={eval_trials}: "
        f"legacy_frozenY={agg_ecc_legacy['success']}/{agg_ecc_legacy['n']} (Fy={agg_ecc_legacy['mean_peak_fy_n']}N My={agg_ecc_legacy['mean_peak_my_nm']}Nm Mraw={agg_ecc_legacy['mean_peak_m_raw_nm']}Nm) | "
        f"B_v6={agg_ecc_fixed['success']}/{agg_ecc_fixed['n']} (Fy={agg_ecc_fixed['mean_peak_fy_n']}N My={agg_ecc_fixed['mean_peak_my_nm']}Nm Mraw={agg_ecc_fixed['mean_peak_m_raw_nm']}Nm) | "
        f"C_RL_v6={agg_ecc_rl['success']}/{agg_ecc_rl['n']} (Fy={agg_ecc_rl['mean_peak_fy_n']}N My={agg_ecc_rl['mean_peak_my_nm']}Nm Mraw={agg_ecc_rl['mean_peak_m_raw_nm']}Nm)"
    )
    return report


def run_reproduce_lag_pingpong(workers: int = 8) -> dict[str, Any]:
    """Reproduce today's real-hardware 0.25s lag + 32Hz KWR75 Mz<->Rz oscillation and verify overdamped fix."""
    stress_cases = [
        {"trial_id": 9100 + i, "dx_mm": dx, "dy_mm": dy, "dyaw_deg": dyaw, "dpitch_deg": dp,
         "droll_deg": dr, "floor_dz_mm": fz, "slot_mu": 0.22, "solref_tc": 0.0012,
         "delay_ms": 60.0, "servo_tau_s": 0.25, "ft_rate_hz": 32.0}
        for i, (dx, dy, dyaw, dp, dr, fz) in enumerate([
            (3.0, -2.5, 1.1, -1.1, 0.55, 0.0),
            (-3.2, 2.5, -1.1, 1.1, -0.55, 2.0),
            (3.8, 2.0, 1.1, -1.2, 0.60, -2.0),
            (-3.8, -2.0, -1.1, 1.2, -0.60, 0.0),
            (2.5, -2.8, 1.0, -1.0, 0.50, 3.0),
            (-2.5, 2.8, -1.0, 1.0, -0.50, -3.0),
        ])
    ]
    configs = {
        "afternoon_soft_Brz20": {"B_xyz": (450.0, 380.0, 500.0), "K_xyz": (0.0, 0.0, 0.0), "B_rx": 80.0, "B_ry": 18.0, "B_rz": 20.0, "K_rz": 10.0, "max_corr_rz_deg": 2.5},
        "afternoon_soft_Brz60": {"B_xyz": (450.0, 380.0, 500.0), "K_xyz": (0.0, 0.0, 0.0), "B_rx": 120.0, "B_ry": 18.0, "B_rz": 60.0, "K_rz": 20.0, "max_corr_rz_deg": 2.0},
        "overdamped_B_candidate": {"B_xyz": (760.0, 680.0, 580.0), "K_xyz": (8.0, 8.0, 0.0), "B_rx": 240.0, "B_ry": 30.0, "B_rz": 200.0, "K_rx": 35.0, "K_ry": 8.0, "K_rz": 28.0, "max_corr_rz_deg": 1.8},
    }
    report: dict[str, Any] = {}
    with concurrent.futures.ProcessPoolExecutor(max_workers=min(workers, 12)) as pool:
        for name, pov in configs.items():
            tasks = [(None, False, {**sc, "params_override": pov}) for sc in stress_cases]
            rows = list(pool.map(_eval_single_star, tasks))
            agg = _aggregate_eval(rows)
            report[name] = agg
            print(
                f"[LagRepro] {name:24s}: succ={agg['success']}/{agg['n']} "
                f"Mz={agg['mean_peak_mz_nm']:.2f}Nm flips={agg['total_mz_sign_flips']} "
                f"Mraw={agg['mean_peak_m_raw_nm']:.2f}Nm(max {agg['max_peak_m_raw_nm']:.2f}) "
                f"Fz={agg['mean_peak_fz_n']:.1f}N R={agg['mean_reward']:+.1f}",
                flush=True,
            )
    return report


def optimize_baseline_b(workers: int = 24, generations: int = 16, pop_size: int = 24) -> dict[str, Any]:
    """24-core optimization of fixed-parameter analytical baseline B under real-lag + OOD + standard scenarios."""
    t0 = time.perf_counter()
    rng = np.random.default_rng(2026122201)
    # 12 stratified scenarios covering standard, harsh floor, wide calib, and real 0.25s/32Hz lag + Rx/Rz skew
    scenarios = [
        {"trial_id": 8000 + i, "dx_mm": dx, "dy_mm": dy, "dyaw_deg": dyaw, "dpitch_deg": dp,
         "droll_deg": dr, "floor_dz_mm": fz, "slot_mu": mu, "solref_tc": 0.0012,
         "delay_ms": dly, "servo_tau_s": tau, "ft_rate_hz": hz}
        for i, (dx, dy, dyaw, dp, dr, fz, mu, dly, tau, hz) in enumerate([
            (2.2, -2.0, 0.7, -0.7, 0.0, 0.0, 0.12, 40.0, 0.22, 50.0),
            (-2.4, 2.2, -0.8, 0.8, 0.0, 3.5, 0.24, 60.0, 0.22, 50.0),
            (4.8, -2.5, 1.0, -2.2, 0.4, -2.0, 0.16, 40.0, 0.22, 50.0),
            (-4.8, 2.8, -1.0, 2.2, -0.4, 2.0, 0.18, 40.0, 0.22, 50.0),
            (3.0, -2.4, 1.1, -1.1, 0.55, 0.0, 0.20, 60.0, 0.25, 32.0),
            (-3.2, 2.4, -1.1, 1.1, -0.55, 3.0, 0.22, 60.0, 0.25, 32.0),
            (3.8, 2.2, 1.1, -1.2, 0.60, -3.0, 0.24, 60.0, 0.26, 32.0),
            (-3.6, -2.2, -1.1, 1.2, -0.60, -2.5, 0.26, 40.0, 0.22, 50.0),
            (2.8, -2.8, 0.9, -1.0, 0.50, 3.5, 0.26, 60.0, 0.24, 50.0),
            (-2.8, 2.8, -0.9, 1.0, -0.50, -3.5, 0.14, 40.0, 0.20, 80.0),
            (3.5, -1.5, 1.0, -1.2, 0.45, 1.5, 0.20, 40.0, 0.22, 100.0),
            (-3.8, 1.8, -1.0, 1.2, -0.45, -1.5, 0.22, 60.0, 0.28, 32.0),
        ])
    ]
    # Optimize 10 log-scaled physical parameters (K_z strictly fixed to 0.0!):
    # [B_x, B_y, B_z, B_rx, B_ry, B_rz, K_xy, K_rx, K_ry, K_rz]
    names = ["B_x", "B_y", "B_z", "B_rx", "B_ry", "B_rz", "K_xy", "K_rx", "K_ry", "K_rz"]
    lo = np.array([380.0, 340.0, 400.0, 150.0, 16.0, 130.0, 5.0, 15.0, 3.0, 12.0])
    hi = np.array([1400.0, 1200.0, 900.0, 450.0, 70.0, 380.0, 60.0, 80.0, 22.0, 70.0])
    mu_log = np.log(np.array([720.0, 640.0, 560.0, 240.0, 30.0, 200.0, 18.0, 35.0, 8.0, 28.0]))
    sigma_log = np.full(len(names), 0.24)

    def vec_to_override(log_v: np.ndarray) -> dict[str, Any]:
        v = np.clip(np.exp(log_v), lo, hi)
        return {
            "B_xyz": (round(float(v[0]), 1), round(float(v[1]), 1), round(float(v[2]), 1)),
            "K_xyz": (round(float(v[6]), 1), round(float(v[6]), 1), 0.0),
            "B_rx": round(float(v[3]), 1),
            "B_ry": round(float(v[4]), 1),
            "B_rz": round(float(v[5]), 1),
            "K_rx": round(float(v[7]), 1),
            "K_ry": round(float(v[8]), 1),
            "K_rz": round(float(v[9]), 1),
            "k_lat_zero": False,
        }

    best_score = -1e9
    best_cfg = vec_to_override(mu_log)
    best_meta: dict[str, Any] = {}
    history = []

    with concurrent.futures.ProcessPoolExecutor(max_workers=workers) as pool:
        # Evaluate current default PivotAdmittanceParams first for exact baseline comparison
        _, def_r, def_s, def_fz, def_mz, def_flips = _eval_b_params_batch((0, {"k_lat_zero": True}, scenarios))
        print(
            f"[OptB] Default B: R={def_r:+.2f} succ={def_s*100:.1f}% Fz={def_fz:.1f}N Mz={def_mz:.2f}Nm flips={def_flips}",
            flush=True,
        )
        best_score = def_r
        best_cfg = {
            "B_xyz": (450.0, 380.0, 500.0), "B_rx": 160.0, "B_ry": 18.0, "B_rz": 90.0,
            "K_rx": 35.0, "K_ry": 12.0, "K_rz": 25.0, "k_lat_zero": True,
        }
        best_meta = {"reward": def_r, "success": def_s, "fz": def_fz, "mz": def_mz, "flips": def_flips}

        for g in range(generations):
            cands_log = [mu_log] + [mu_log + rng.normal(0.0, sigma_log) for _ in range(pop_size - 1)]
            tasks = [(i, vec_to_override(c), scenarios) for i, c in enumerate(cands_log)]
            outs = list(pool.map(_eval_b_params_batch, tasks))
            outs.sort(key=lambda x: x[1], reverse=True)
            elites = [cands_log[o[0]] for o in outs[: max(4, pop_size // 4)]]
            mu_log = np.clip(np.mean(elites, axis=0), np.log(lo), np.log(hi))
            sigma_log = np.maximum(0.04, 0.86 * sigma_log)
            top = outs[0]
            if top[1] > best_score:
                best_score = top[1]
                best_cfg = vec_to_override(cands_log[top[0]])
                best_meta = {"reward": top[1], "success": top[2], "fz": top[3], "mz": top[4], "flips": top[5]}
            history.append({"gen": g + 1, "top_r": round(top[1], 2), "best_r": round(best_score, 2), "succ": round(top[2], 3)})
            if g == 0 or (g + 1) % 4 == 0 or g == generations - 1:
                print(
                    f"  [OptB Gen {g+1:2d}/{generations}] top_R={top[1]:+.2f} succ={top[2]*100:5.1f}% "
                    f"Fz={top[3]:.1f}N Mz={top[4]:.2f}Nm flips={top[5]} | best_R={best_score:+.2f}",
                    flush=True,
                )

    out = {
        "wall_time_s": round(time.perf_counter() - t0, 2),
        "default_b": {"reward": round(def_r, 3), "success": round(def_s, 4), "fz_n": round(def_fz, 2), "mz_nm": round(def_mz, 3), "flips": def_flips},
        "optimized_b": best_cfg,
        "optimized_metrics": {k: round(v, 3) if isinstance(v, float) else v for k, v in best_meta.items()},
        "history": history,
    }
    out_p = REPO_ROOT / "runtime" / "sim_mujoco" / "baseline_b_optimization.json"
    out_p.parent.mkdir(parents=True, exist_ok=True)
    out_p.write_text(json.dumps(out, indent=2), encoding="utf-8")
    print(f"\nSaved optimized B -> {out_p}")
    print(f"WINNING B: {json.dumps(best_cfg)}")
    return out


def run_stress_rim_roll_benchmark(
    workers: int = 24,
    policy_path: pathlib.Path | None = None,
    out_dir: pathlib.Path | None = None,
) -> dict[str, Any]:
    """24-core paired extreme stress suite: +-8 mm Y top-rim offset + +-2.5 deg roller-axle roll skew + 220 ms real lag."""
    t0 = time.perf_counter()
    rng = np.random.default_rng(2026122401)
    # 30 paired Common Random Numbers scenarios explicitly targeting the two highest-risk real failure modes:
    #   - Group 1 (10): Extreme Y top-rim collision (+-5.5..8.0 mm Y, moderate roll +-1.2 deg)
    #   - Group 2 (10): Extreme bottom roller-axle roll skew (+-1.6..2.5 deg roll, +-4.0 mm Y)
    #   - Group 3 (10): Coupled extreme Y (+-5.0..7.5 mm) + extreme roll (+-1.5..2.3 deg) + 220 ms lag + 32 Hz FT
    scenarios: list[dict[str, Any]] = []
    for i in range(30):
        s_y = 1.0 if (i % 2 == 0) else -1.0
        s_r = 1.0 if ((i // 2) % 2 == 0) else -1.0
        if i < 10:
            dy = float(s_y * rng.uniform(5.5, 8.0))
            droll = float(s_r * rng.uniform(0.4, 1.2))
            tag = "extreme_Y_rim"
        elif i < 20:
            dy = float(s_y * rng.uniform(1.5, 4.0))
            droll = float(s_r * rng.uniform(1.6, 2.5))
            tag = "extreme_roll_skew"
        else:
            dy = float(s_y * rng.uniform(5.0, 7.5))
            droll = float(s_r * rng.uniform(1.5, 2.3))
            tag = "coupled_Y_roll"
        scenarios.append({
            "trial_id": 9500 + i,
            "group": tag,
            "dx_mm": float(rng.uniform(-3.0, 3.0)),
            "dy_mm": dy,
            "dyaw_deg": float(rng.uniform(-0.8, 0.8)),
            "dpitch_deg": float(rng.uniform(-1.0, 1.0)),
            "droll_deg": droll,
            "floor_dz_mm": float(rng.uniform(-2.5, 2.5)),
            "slot_mu": float(rng.uniform(0.16, 0.24)),
            "solref_tc": 0.0012,
            "delay_ms": 50.0,
            "servo_tau_s": 0.22,
            "ft_rate_hz": 32.0,
        })

    # Match newly tuned real-cell parameters (B_xyz=(820,1250,726.9) + B_rx=200/K_rx=1.5/max_rx=3.5/max_y=26mm + RIM_SEARCH +-10mm Y)
    pov_new = {
        "B_xyz": (820.0, 1250.0, 726.9),
        "B_rx": 200.0,
        "K_rx": 1.5,
        "max_corr_rx_deg": 3.5,
        "max_corr_y_m": 0.0260,
        "rim_search_enabled": True,
        "rim_search_max_depth_m": 0.185,
        "rim_search_fz_trigger_n": 8.5,
        "rim_search_fy_trigger_n": 9.0,
        "rim_search_mx_trigger_nm": 2.2,
        "rim_search_lift_m": 0.0050,
        "rim_search_step_m": 0.0025,
        "rim_search_max_y_m": 0.0100,
        "rim_search_max_attempts": 5,
        "bottom_level_mx_threshold_nm": 2.5,
        "bottom_level_mx_release_nm": 2.0,
    }
    pol_p = policy_path or (REPO_ROOT / "docs" / "evidence" / "thesis_mujoco_benchmarks_20261224" / "rl_passive_mlp_policy.npz")
    if not pol_p.is_file():
        pol_p = DEFAULT_POLICY_PATH
    policy_obj = load_trained_rl_policy(pol_p)
    theta_vec = policy_obj.weights.copy() if policy_obj is not None else np.zeros(PassiveMLPAdmittancePolicy().param_dim)

    with concurrent.futures.ProcessPoolExecutor(max_workers=workers) as pool:
        rows_b = list(pool.map(_eval_single_star, [(None, False, {**sc, "params_override": pov_new}) for sc in scenarios]))
        rows_c = list(pool.map(_eval_single_star, [(theta_vec, True, {**sc, "params_override": pov_new}) for sc in scenarios]))

    agg_b = _aggregate_eval(rows_b)
    agg_c = _aggregate_eval(rows_c)
    by_group: dict[str, Any] = {}
    for g in ("extreme_Y_rim", "extreme_roll_skew", "coupled_Y_roll"):
        idx = [i for i, sc in enumerate(scenarios) if sc["group"] == g]
        by_group[g] = {
            "B": _aggregate_eval([rows_b[i] for i in idx]),
            "C_RL": _aggregate_eval([rows_c[i] for i in idx]),
        }

    print(f"\n=== MuJoCo 24-Core Extreme Y-Rim (+-8mm) & Roll (+-2.5deg) + 220ms Lag Benchmark (N=30 paired) ===", flush=True)
    for label, agg in (("B_upgraded", agg_b), ("C_RL", agg_c)):
        print(
            f"  {label:12s}: succ={agg['success']:2d}/{agg['n']} ({agg['success_rate']*100:5.1f}%) | "
            f"peak_Fz={agg['mean_peak_fz_n']:5.1f} N | peak_Mx={agg.get('mean_peak_mx_nm', 0.0):4.2f} Nm | "
            f"peak_Mraw={agg['mean_peak_m_raw_nm']:5.2f} Nm (max {agg['max_peak_m_raw_nm']:5.2f}) | "
            f"rim_trig={agg.get('rim_search_triggered_count', 0)} (avg {agg.get('mean_rim_search_attempts', 0.0):.2f}) | "
            f"time={agg['mean_time_s']:.1f}s | R={agg['mean_reward']:+.1f}",
            flush=True,
        )
    for g, gd in by_group.items():
        print(
            f"    [{g:18s}] B={gd['B']['success']}/{gd['B']['n']} (Fz={gd['B']['mean_peak_fz_n']:.1f}N, Mraw={gd['B']['mean_peak_m_raw_nm']:.2f}Nm) | "
            f"C_RL={gd['C_RL']['success']}/{gd['C_RL']['n']} (Fz={gd['C_RL']['mean_peak_fz_n']:.1f}N, Mraw={gd['C_RL']['mean_peak_m_raw_nm']:.2f}Nm)",
            flush=True,
        )

    save_dir = out_dir or (REPO_ROOT / "docs" / "evidence" / "thesis_mujoco_benchmarks_20261224")
    save_dir.mkdir(parents=True, exist_ok=True)
    report = {
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "wall_time_s": round(time.perf_counter() - t0, 2),
        "policy_path": str(pol_p),
        "n_paired": len(scenarios),
        "params_override": pov_new,
        "B_upgraded": agg_b,
        "C_RL": agg_c,
        "by_group": by_group,
        "trials_B": rows_b,
        "trials_C_RL": rows_c,
    }
    json_path = save_dir / "stress_rim_roll_20261224.json"
    json_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")

    # Save publication-ready comparison figure
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(1, 3, figsize=(13.5, 4.2), dpi=160)
        groups = ["extreme_Y_rim", "extreme_roll_skew", "coupled_Y_roll"]
        labels_cn = ["Y-Rim (+-8mm)", "Roll (+-2.5deg)", "Coupled Y+Roll"]
        x = np.arange(len(groups))
        w_bar = 0.34
        axes[0].bar(x - w_bar / 2, [by_group[g]["B"]["success_rate"] * 100 for g in groups], w_bar, label="B (Analytical)", color="#38bdf8")
        axes[0].bar(x + w_bar / 2, [by_group[g]["C_RL"]["success_rate"] * 100 for g in groups], w_bar, label="C_RL (Passive MLP)", color="#10b981")
        axes[0].set_ylim(0, 112); axes[0].set_ylabel("Success Rate (%)"); axes[0].set_title("Success Rate (N=30 Paired)"); axes[0].set_xticks(x, labels_cn); axes[0].legend(); axes[0].grid(axis="y", alpha=0.3)

        axes[1].bar(x - w_bar / 2, [by_group[g]["B"]["mean_peak_fz_n"] for g in groups], w_bar, label="B", color="#38bdf8")
        axes[1].bar(x + w_bar / 2, [by_group[g]["C_RL"]["mean_peak_fz_n"] for g in groups], w_bar, label="C_RL", color="#10b981")
        axes[1].set_ylabel("Mean Peak |Fz| (N)"); axes[1].set_title("Axial Contact Force"); axes[1].set_xticks(x, labels_cn); axes[1].grid(axis="y", alpha=0.3)

        axes[2].bar(x - w_bar / 2, [by_group[g]["B"]["mean_peak_m_raw_nm"] for g in groups], w_bar, label="B", color="#38bdf8")
        axes[2].bar(x + w_bar / 2, [by_group[g]["C_RL"]["mean_peak_m_raw_nm"] for g in groups], w_bar, label="C_RL", color="#10b981")
        axes[2].axhline(18.0, color="#ef4444", linestyle="--", linewidth=1.2, label="KWR75 18 Nm rating")
        axes[2].set_ylabel("Mean Peak |M_raw| (N·m)"); axes[2].set_title("Wrist Moment Safety"); axes[2].set_xticks(x, labels_cn); axes[2].legend(); axes[2].grid(axis="y", alpha=0.3)
        fig.tight_layout()
        fig.savefig(save_dir / "stress_rim_roll_b_vs_crl.png", dpi=160)
        plt.close(fig)
    except Exception as exc:  # noqa: BLE001
        print(f"[warn] plot skipped: {exc}")
    print(f"Saved stress report -> {json_path}", flush=True)
    return report


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Train & evaluate 24-core 3-seed Passive MLP Variable-Damping RL v4 (Ch. 5.5)")
    ap.add_argument("--reproduce-lag-pingpong", action="store_true", help="Reproduce real 0.25s lag + 32Hz Mz<->Rz ping-pong")
    ap.add_argument("--optimize-baseline-b", action="store_true", help="Optimize fixed-param analytical baseline B on 24 cores")
    ap.add_argument("--eval-stress-rim-roll", action="store_true", help="Run N=30 paired +-8mm Y-rim & +-2.5deg Roll + 220ms lag benchmark")
    ap.add_argument("--generations", type=int, default=45)
    ap.add_argument("--pop-size", type=int, default=24)
    ap.add_argument("--train-batch", type=int, default=5)
    ap.add_argument("--eval-trials", type=int, default=30)
    ap.add_argument("--workers", type=int, default=min(24, os.cpu_count() or 8))
    ap.add_argument("--seeds", type=int, nargs="+", default=[20261221, 20261222, 20261223])
    ap.add_argument("--init-policy", type=str, default="", help="Optional .npz policy for warm-start fine-tuning")
    args = ap.parse_args(argv)
    if args.reproduce_lag_pingpong:
        run_reproduce_lag_pingpong(workers=args.workers)
        return 0
    if args.optimize_baseline_b:
        optimize_baseline_b(workers=args.workers, generations=args.generations, pop_size=args.pop_size)
        return 0
    if args.eval_stress_rim_roll:
        run_stress_rim_roll_benchmark(
            workers=args.workers,
            policy_path=pathlib.Path(args.init_policy) if args.init_policy else None,
        )
        return 0
    train_and_evaluate(
        seeds=tuple(args.seeds),
        generations=args.generations,
        pop_size=args.pop_size,
        train_batch=args.train_batch,
        eval_trials=args.eval_trials,
        workers=args.workers,
        init_policy_path=pathlib.Path(args.init_policy) if args.init_policy else None,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
