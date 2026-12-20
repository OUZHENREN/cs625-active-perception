#!/usr/bin/env python3
"""Thesis Ch. 5.5 Optional Extension: Passive Variable-Damping RL Ablation on 24 CPU Cores.

Strictly preserves physical passivity (Kronander & Billard 2016) & thesis formulation:
  - Inertia M and stiffness K (with K_z = 0) remain 100% FIXED;
  - Policy pi_theta(s_t) maps 18-D force/depth/compliance state -> bounded positive-definite
    damping scale alpha_t in [0.4, 2.5] with rate limiter |d(alpha)/dt| <= 4.0 / s;
  - Trained via parallel 24-core Cross-Entropy Method (CEM / NES) directly inside real
    MuJoCo 4.1 444.6 mm wedge-slot contact physics (with 40 ms KWR75 delay + noise);
  - Evaluated strictly on N=30 held-out paired Common Random Numbers trials vs fixed damping!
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


class PassiveVariableDampingPolicy:
    """Interpretable low-D passive variable-damping policy (18-D obs -> 7 physical invariants -> alpha_t in [0.4, 2.5]).

    Keeping only 8 parameters (7 physical contact/depth/velocity features + bias) makes 24-core
    derivative-free CEM converge reliably without overfitting and lets Thesis Ch. 5.5 interpret
    every learned weight directly (e.g., stiffening damping under narrow-zone high contact force).
    """

    OBS_DIM = 18
    FEAT_NAMES = ("f_xy_norm", "f_z_abs", "m_y_abs", "depth_ratio", "v_xy_norm", "v_ry_abs", "deep_f_xy")
    ALPHA_MIN = 0.40
    ALPHA_MAX = 2.50
    MAX_RATE_PER_S = 4.0

    def __init__(self, flat_weights: np.ndarray | None = None):
        self.param_dim = len(self.FEAT_NAMES) + 1
        if flat_weights is None:
            self.weights = np.zeros(self.param_dim, dtype=float)
        else:
            self.weights = np.asarray(flat_weights, dtype=float).copy()
            assert self.weights.shape == (self.param_dim,)
        self._last_alpha = 1.0

    def reset(self) -> None:
        self._last_alpha = 1.0

    @staticmethod
    def extract_features(obs: np.ndarray) -> np.ndarray:
        x = np.clip(np.asarray(obs, dtype=float), -5.0, 5.0)
        f_xy = float(math.hypot(x[0], x[1]))
        f_z = abs(float(x[2]))
        m_y = abs(float(x[4]))
        depth_ratio = float(np.clip(x[6], 0.0, 1.2))
        v_xy = float(math.hypot(x[14], x[15]))
        v_ry = abs(float(x[17]))
        deep_f_xy = depth_ratio * f_xy
        return np.array([f_xy, f_z, m_y, depth_ratio, v_xy, v_ry, deep_f_xy], dtype=float)

    def __call__(self, obs: np.ndarray, dt: float = 0.02) -> float:
        phi = self.extract_features(obs)
        raw = float(math.tanh(float(np.dot(self.weights[:-1], phi) + self.weights[-1])))
        # Map [-1, 1] -> [0.4, 2.5] centered at 1.0 when raw == 0
        target = 1.0 + (1.5 * raw if raw >= 0.0 else 0.6 * raw)
        target = float(np.clip(target, self.ALPHA_MIN, self.ALPHA_MAX))
        max_delta = self.MAX_RATE_PER_S * dt
        alpha = float(np.clip(target, self._last_alpha - max_delta, self._last_alpha + max_delta))
        alpha = float(np.clip(alpha, self.ALPHA_MIN, self.ALPHA_MAX))
        self._last_alpha = alpha
        return alpha

    def save(self, path: pathlib.Path) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        np.savez(path, weights=self.weights, obs_dim=self.OBS_DIM, feat_names=np.array(self.FEAT_NAMES))

    @classmethod
    def load(cls, path: pathlib.Path) -> "PassiveVariableDampingPolicy":
        data = np.load(path)
        return cls(data["weights"])


def _eval_policy_single_trial(args) -> dict[str, Any]:
    weights, trial_id, dx_mm, dy_mm, dyaw_deg, dpitch_deg, use_policy = args
    cell = CS625MuJoCoCell()
    try:
        s_pos_true = cell.slot_origin_xyz.copy()
        s_rot_true = R.from_quat(cell.slot_origin_xyzw).as_matrix()
        dR = R.from_euler("zyx", [dyaw_deg, dpitch_deg, 0.0], degrees=True).as_matrix()
        s_pos_est = s_pos_true + s_rot_true @ np.array([dx_mm / 1000.0, dy_mm / 1000.0, 0.0])
        s_rot_est = s_rot_true @ dR

        setup = cell.setup_grasped_at_pre_insert(slot_pos_est=s_pos_est, slot_rot_est=s_rot_est, entry_tilt_deg=-10.0)
        ctrl_dt = 0.02
        substeps = int(round(ctrl_dt / cell.dt))
        rng = np.random.default_rng(10000 + trial_id)
        ft_proc = KWR75WrenchProcessor(
            carrying_workpiece=True, latency_steps=2, noise_force_std_n=0.25, noise_torque_std_nm=0.015, rng=rng
        )
        ft_proc.tare(cell.read_kwr75_raw(), cell.get_ft_site_rot())

        policy = PassiveVariableDampingPolicy(weights) if use_policy else None
        if policy is not None:
            policy.reset()

        params = PivotAdmittanceParams(k_lat_zero=True)
        ctrl = PivotAdmittanceController(
            slot_origin_pos=setup["slot_pos_est"],
            slot_origin_rot=setup["slot_rot_est"],
            pre_insert_tcp_pos=setup["start_tcp_pos"],
            straighten_tcp_pos=setup["straighten_tcp_pos"],
            straighten_tcp_rot=setup["straighten_tcp_rot"],
            tcp_to_pivot_m=setup["tcp_to_pivot_m"],
            params=params,
            damping_scale_fn=(lambda obs: policy(obs, ctrl_dt)) if policy is not None else None,
        )

        peak_fz = peak_fy = peak_my = 0.0
        aborted = False
        alphas = []
        q_cur = cell.get_arm_joints()
        steps = 0
        for step_i in range(int(round(26.0 / ctrl_dt))):
            steps = step_i + 1
            R_ft = cell.get_ft_site_rot()
            ext = ft_proc.process(cell.read_kwr75_raw(), R_ft)
            f_slot = s_rot_true.T @ (R_ft @ ext[:3])
            m_slot = s_rot_true.T @ (R_ft @ ext[3:])
            peak_fz = max(peak_fz, abs(float(f_slot[2])))
            peak_fy = max(peak_fy, abs(float(f_slot[1])))
            peak_my = max(peak_my, abs(float(m_slot[1])))

            out = ctrl.step(ext, R_ft, ctrl_dt)
            alphas.append(out.damping_scale)
            if out.aborted:
                aborted = True
                break
            if out.done:
                break

            ik = solve_site_ik(cell.model, out.target_tcp_pos, out.target_tcp_rot, q_init=q_cur, max_iter=25)
            if ik.success:
                for sub in range(substeps):
                    a = (sub + 1) / substeps
                    cell.data.ctrl[cell.arm_act_idx] = (1.0 - a) * q_cur + a * ik.q
                    cell.step_physics(1)
                q_cur = ik.q
            else:
                cell.step_physics(substeps)

        seated = (ctrl.state == ContactState.SEATED) and not aborted
        if seated:
            cell.command_gripper_span_mm(240.0, duration_s=0.30)
            cell.step_hold(0.25)

        mod_pos, mod_rot = cell.get_workpiece_pose()
        bc = np.array([[-0.429, 0.033, 0.225], [0.012, 0.033, 0.225], [-0.429, 0.109, 0.225], [0.012, 0.109, 0.225]])
        bw = (mod_rot @ bc.T).T + mod_pos
        depth_mm = max(0.0, -float(np.mean((s_rot_true.T @ (bw - s_pos_true).T)[2]) * 1000.0) - 10.0)
        mod_up = mod_rot @ np.array([0.0, 0.0, -1.0])
        slot_up = s_rot_true @ np.array([0.0, 0.0, 1.0])
        tilt_deg = float(math.degrees(math.acos(np.clip(np.dot(mod_up, slot_up), -1.0, 1.0))))

        success = bool(seated and depth_mm >= 442.0 and tilt_deg <= 2.0 and peak_fz <= params.abort_force_n + 3.0)
        sim_s = steps * ctrl_dt
        alpha_jerk = float(np.mean(np.abs(np.diff(alphas)))) if len(alphas) > 1 else 0.0
        reward = (120.0 if success else -30.0) - 1.2 * peak_fz - 2.0 * peak_fy - 6.0 * peak_my - 0.8 * sim_s - 4.0 * alpha_jerk
        return {
            "trial_id": trial_id,
            "success": success,
            "depth_mm": round(depth_mm, 2),
            "tilt_deg": round(tilt_deg, 3),
            "peak_fz_n": round(peak_fz, 2),
            "peak_fy_n": round(peak_fy, 2),
            "peak_my_nm": round(peak_my, 3),
            "sim_time_s": round(sim_s, 2),
            "alpha_min": round(min(alphas) if alphas else 1.0, 3),
            "alpha_max": round(max(alphas) if alphas else 1.0, 3),
            "reward": round(reward, 3),
        }
    finally:
        cell.close()


def train_and_evaluate(
    *,
    generations: int = 6,
    pop_size: int = 12,
    train_batch: int = 8,
    eval_trials: int = 30,
    workers: int = 24,
    seed: int = 20261220,
) -> dict[str, Any]:
    t0 = time.perf_counter()
    rng = np.random.default_rng(seed + 77)
    proto = PassiveVariableDampingPolicy()
    mu = np.zeros(proto.param_dim, dtype=float)
    sigma = np.full(proto.param_dim, 0.35, dtype=float)

    best_w = mu.copy()
    best_score = -1e18
    history = []

    # Stratified training perturbations covering all 4 (dx, dy) quadrants + yaw/pitch corners,
    # strictly disjoint from the held-out N=30 evaluation seed (20261220).
    base_quadrants = [
        (-2.2, -2.0, -0.7, 0.6),
        (-2.2, +2.0, +0.7, -0.6),
        (+2.2, -2.0, +0.7, +0.6),
        (+2.2, +2.0, -0.7, -0.6),
        (-1.2, +0.8, +0.4, +0.5),
        (+1.2, -0.8, -0.4, -0.5),
        (0.0, +2.3, -0.6, +0.3),
        (-2.3, 0.0, +0.6, -0.3),
    ]
    train_perts = base_quadrants[:train_batch]
    while len(train_perts) < train_batch:
        train_perts.append((
            float(rng.uniform(-2.5, 2.5)),
            float(rng.uniform(-2.5, 2.5)),
            float(rng.uniform(-0.8, 0.8)),
            float(rng.uniform(-0.8, 0.8)),
        ))

    with concurrent.futures.ProcessPoolExecutor(max_workers=workers) as pool:
        for gen in range(generations):
            cands = [mu + rng.normal(0.0, sigma) for _ in range(pop_size)]
            cands[0] = best_w.copy()  # elitism preserves best-so-far
            tasks = [
                (w, 500 + ti, *train_perts[ti], True)
                for w in cands
                for ti in range(train_batch)
            ]
            flat_out = list(pool.map(_eval_policy_single_trial, tasks))
            scores = []
            for ci in range(pop_size):
                chunk = flat_out[ci * train_batch : (ci + 1) * train_batch]
                mean_r = float(np.mean([r["reward"] for r in chunk]))
                scores.append(mean_r)
                if mean_r > best_score:
                    best_score = mean_r
                    best_w = cands[ci].copy()

            elite_idx = np.argsort(scores)[-max(3, pop_size // 3) :]
            elites = np.array([cands[i] for i in elite_idx])
            mu = 0.65 * elites.mean(axis=0) + 0.35 * mu
            sigma = np.clip(0.75 * elites.std(axis=0) + 0.25 * sigma, 0.04, 0.40)
            history.append({"gen": gen, "best_reward": round(best_score, 3), "mean_reward": round(float(np.mean(scores)), 3)})
            print(f"[CEM gen {gen+1}/{generations}] mean_R={history[-1]['mean_reward']:.2f} best_R={history[-1]['best_reward']:.2f}")

        # Held-out N=30 paired CRN evaluation (EXACT same perturbations as Phase 2 insertion benchmark!)
        eval_rng = np.random.default_rng(seed)
        eval_perts = [
            (float(eval_rng.uniform(-2.5, 2.5)), float(eval_rng.uniform(-2.5, 2.5)),
             float(eval_rng.uniform(-0.8, 0.8)), float(eval_rng.uniform(-0.8, 0.8)))
            for _ in range(eval_trials)
        ]

        tasks_fixed = [(best_w, i, *eval_perts[i], False) for i in range(eval_trials)]
        tasks_rl = [(best_w, i, *eval_perts[i], True) for i in range(eval_trials)]
        res_fixed = list(pool.map(_eval_policy_single_trial, tasks_fixed))
        res_rl = list(pool.map(_eval_policy_single_trial, tasks_rl))

    def _agg(rows):
        succ = sum(1 for r in rows if r["success"])
        return {
            "n": len(rows),
            "success": succ,
            "success_rate": round(succ / max(1, len(rows)), 4),
            "wilson_95_ci": list(wilson_ci_95(succ, len(rows))),
            "mean_depth_mm": round(float(np.mean([r["depth_mm"] for r in rows])), 2),
            "mean_peak_fz_n": round(float(np.mean([r["peak_fz_n"] for r in rows])), 2),
            "mean_peak_fy_n": round(float(np.mean([r["peak_fy_n"] for r in rows])), 2),
            "mean_peak_my_nm": round(float(np.mean([r["peak_my_nm"] for r in rows])), 3),
            "mean_time_s": round(float(np.mean([r["sim_time_s"] for r in rows])), 2),
            "alpha_range": [
                round(min(r["alpha_min"] for r in rows), 3),
                round(max(r["alpha_max"] for r in rows), 3),
            ],
            "mean_reward": round(float(np.mean([r["reward"] for r in rows])), 3),
        }

    out_dir = REPO_ROOT / "runtime" / "sim_mujoco"
    out_dir.mkdir(parents=True, exist_ok=True)
    ckpt = out_dir / "rl_var_damping_policy.npz"
    PassiveVariableDampingPolicy(best_w).save(ckpt)

    learned_weights = {
        name: round(float(val), 4)
        for name, val in zip((*PassiveVariableDampingPolicy.FEAT_NAMES, "bias"), best_w)
    }
    report = {
        "wall_time_s": round(time.perf_counter() - t0, 2),
        "passivity_bounds": {"alpha_min": 0.40, "alpha_max": 2.50, "max_rate_per_s": 4.0, "K_z": 0.0},
        "param_dim": proto.param_dim,
        "learned_weights": learned_weights,
        "training_history": history,
        "checkpoint": str(ckpt.relative_to(REPO_ROOT)),
        "comparison": {
            "B_fixed_damping": _agg(res_fixed),
            "C_rl_variable_damping": _agg(res_rl),
        },
    }
    out_json = out_dir / "rl_variable_damping_report.json"
    out_json.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")

    print("\n=== Held-Out Paired CRN Ablation (N=30): Fixed Damping vs Passive Variable-Damping RL ===")
    for k, v in report["comparison"].items():
        print(
            f"  [{k:24s}] success={v['success']:2d}/{v['n']} ({v['success_rate']*100:5.1f}%, CI={v['wilson_95_ci']}) "
            f"peakFz={v['mean_peak_fz_n']:5.2f}N peakMy={v['mean_peak_my_nm']:5.3f}Nm "
            f"alpha={v['alpha_range']} R={v['mean_reward']:.2f}"
        )
    print(f"Saved RL ablation -> {out_json} (wall {report['wall_time_s']} s)")
    return report


def main() -> int:
    ap = argparse.ArgumentParser(description="Ch. 5.5 24-core CPU passive variable-damping RL ablation")
    ap.add_argument("--generations", type=int, default=6)
    ap.add_argument("--pop-size", type=int, default=12)
    ap.add_argument("--train-batch", type=int, default=8)
    ap.add_argument("--eval-trials", type=int, default=30)
    ap.add_argument("--workers", type=int, default=min(24, os.cpu_count() or 8))
    args = ap.parse_args()
    train_and_evaluate(
        generations=args.generations,
        pop_size=args.pop_size,
        train_batch=args.train_batch,
        eval_trials=args.eval_trials,
        workers=args.workers,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
