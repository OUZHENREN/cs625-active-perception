#!/usr/bin/env python3
"""Paired MuJoCo 4.1 NBV Benchmark across all 5 Thesis Arms (with OSMesa/EGL offscreen rendering).

Arms evaluated under paired Common Random Numbers:
  1. fixed_station        - real-machine discrete station table baseline
  2. visible_area_nbv     - purely geometric visible surface coverage NBV
  3. global_nbv_reachable - full-space occlusion/glare-aware 6-DOF Fisher NBV + IK reachability
  4. station_local_nbv    - station-seeded local 6-DOF Fisher optimization within real_strict bounds
  5. dual_cam_free_nbv    - overhead 60 fps USB coarse + wrist 6-DOF Fisher NBV (handles arbitrary poses!)
"""

from __future__ import annotations

import argparse
import json
import math
import os
import pathlib
import sys
import time
from dataclasses import asdict
from typing import Any

# Ensure headless OpenGL backend works cleanly in WSL2/CI
os.environ.setdefault("MUJOCO_GL", "osmesa")

import numpy as np
from scipy.spatial.transform import Rotation as R

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from sim_mujoco.cell_env import CS625MuJoCoCell
from sim_mujoco.geometry_extract import rpy_to_wxyz
from sim_mujoco.nbv_perception import NBVEpisodeResult, run_nbv_episode


def run_nbv_benchmark(
    *,
    n_nominal: int = 6,
    n_free: int = 4,
    n_occluded: int = 4,
    seed: int = 20261220,
) -> dict[str, Any]:
    t0 = time.perf_counter()
    rng = np.random.default_rng(seed)

    cell = CS625MuJoCoCell(add_dynamic_obstacle=True)
    obs_mid = cell.model.body("dynamic_obstacle").mocapid[0]
    base_xyz = cell.workpiece_init_xyz.copy()
    base_rpy = np.array(cell.cfgs["real_cell"]["module"]["pose_world"][3:6], dtype=float)

    nominal_perts = [
        (float(rng.uniform(-0.025, 0.025)), float(rng.uniform(-0.025, 0.025)), float(rng.uniform(-10.0, 10.0)))
        for _ in range(n_nominal)
    ]
    # Wide arbitrary table placement & yaw strictly inside workpiece_table margins (-x:+323,+x:+21,-y:+221,+y:+158 mm)
    free_perts = [
        (float(rng.uniform(-0.200, 0.012)), float(rng.uniform(-0.150, 0.120)), float(rng.uniform(-45.0, 45.0)))
        for _ in range(n_free)
    ]
    occluded_perts = [
        (float(rng.uniform(-0.025, 0.025)), float(rng.uniform(-0.025, 0.025)), float(rng.uniform(-12.0, 12.0)))
        for _ in range(n_occluded)
    ]

    all_results: list[NBVEpisodeResult] = []
    nominal_arms = ("fixed_station", "visible_area_nbv", "global_nbv_reachable", "station_local_nbv", "dual_cam_free_nbv")

    print(f"=== [1/3] Nominal Perturbation NBV Suite (+-25mm, +-10deg, N={n_nominal}) ===")
    for arm in nominal_arms:
        sub = []
        for idx, (dx, dy, dyaw_deg) in enumerate(nominal_perts):
            cell.reset()
            cell.data.mocap_pos[obs_mid] = np.array([0.80, 0.25, -5.0])
            p_xyz = base_xyz + np.array([dx, dy, 0.0])
            p_rpy = base_rpy + np.array([0.0, 0.0, math.radians(dyaw_deg)])
            cell.set_workpiece_pose(p_xyz, rpy_to_wxyz(p_rpy))
            cell.step_hold(0.10)
            res = run_nbv_episode(cell, arm, idx, max_views=3, rng_seed=seed)
            sub.append(res)
            all_results.append(res)
        print(
            f"  [{arm:22s}] pos_err={np.mean([r.pos_err_mm for r in sub]):5.2f}mm "
            f"yaw_err={np.mean([r.yaw_err_deg for r in sub]):4.2f}deg "
            f"yaw_sig={np.mean([r.final_yaw_sigma_deg for r in sub]):5.3f}deg "
            f"dW={np.mean([r.max_wrist_delta_deg for r in sub]):4.1f}deg "
            f"views={np.mean([r.views_taken for r in sub]):3.1f} "
            f"t={np.mean([r.sim_motion_time_s for r in sub]):4.1f}s "
            f"real_ok={sum(r.real_strict_all_views for r in sub)}/{len(sub)}"
        )

    print(f"\n=== [2/3] Arbitrary Free-Placement Stress Suite (up to 200mm, +-45deg, N={n_free}) ===")
    free_results: list[NBVEpisodeResult] = []
    for arm in ("fixed_station", "dual_cam_free_nbv"):
        sub = []
        for idx, (dx, dy, dyaw_deg) in enumerate(free_perts):
            cell.reset()
            cell.data.mocap_pos[obs_mid] = np.array([0.80, 0.25, -5.0])
            p_xyz = base_xyz + np.array([dx, dy, 0.0])
            p_rpy = base_rpy + np.array([0.0, 0.0, math.radians(dyaw_deg)])
            cell.set_workpiece_pose(p_xyz, rpy_to_wxyz(p_rpy))
            cell.step_hold(0.10)
            res = run_nbv_episode(cell, arm, 100 + idx, max_views=3, rng_seed=seed + 999)
            sub.append(res)
            free_results.append(res)
        print(
            f"  [{arm:22s}] pos_err={np.mean([r.pos_err_mm for r in sub]):5.2f}mm "
            f"yaw_err={np.mean([r.yaw_err_deg for r in sub]):4.2f}deg "
            f"dW={np.mean([r.max_wrist_delta_deg for r in sub]):4.1f}deg "
            f"views={np.mean([r.views_taken for r in sub]):3.1f} "
            f"t={np.mean([r.sim_motion_time_s for r in sub]):4.1f}s "
            f"real_ok={sum(r.real_strict_all_views for r in sub)}/{len(sub)}"
        )

    print(f"\n=== [3/3] Occluded Workpiece Stress Suite (front-left baffle occluder, N={n_occluded}) ===")
    occluded_results: list[NBVEpisodeResult] = []
    occluded_arms = ("fixed_station", "visible_area_nbv", "station_local_nbv", "dual_cam_free_nbv")
    for arm in occluded_arms:
        sub = []
        for idx, (dx, dy, dyaw_deg) in enumerate(occluded_perts):
            cell.reset()
            p_xyz = base_xyz + np.array([dx, dy, 0.0])
            p_rpy = base_rpy + np.array([0.0, 0.0, math.radians(dyaw_deg)])
            cell.set_workpiece_pose(p_xyz, rpy_to_wxyz(p_rpy))
            # Place physical cylindrical occluder directly across the front-center line of sight of nominal stations!
            wc = p_xyz + R.from_euler("xyz", p_rpy).as_matrix() @ np.array([-0.2085, 0.0634, -0.0184])
            cell.data.mocap_pos[obs_mid] = np.array([wc[0] - 0.06, wc[1] - 0.30, wc[2] + 0.24])
            cell.step_hold(0.10)
            res = run_nbv_episode(cell, arm, 200 + idx, max_views=3, rng_seed=seed + 1999)
            sub.append(res)
            occluded_results.append(res)
        print(
            f"  [{arm:22s}] pos_err={np.mean([r.pos_err_mm for r in sub]):5.2f}mm "
            f"yaw_err={np.mean([r.yaw_err_deg for r in sub]):4.2f}deg "
            f"dW={np.mean([r.max_wrist_delta_deg for r in sub]):4.1f}deg "
            f"views={np.mean([r.views_taken for r in sub]):3.1f} "
            f"t={np.mean([r.sim_motion_time_s for r in sub]):4.1f}s "
            f"real_ok={sum(r.real_strict_all_views for r in sub)}/{len(sub)}"
        )

    cell.close()

    def _agg(rows: list[NBVEpisodeResult], arm_list: tuple[str, ...]) -> dict[str, Any]:
        out = {}
        for arm in arm_list:
            sub = [r for r in rows if r.arm == arm]
            if not sub:
                continue
            out[arm] = {
                "n": len(sub),
                "mean_pos_err_mm": round(float(np.mean([r.pos_err_mm for r in sub])), 3),
                "max_pos_err_mm": round(float(np.max([r.pos_err_mm for r in sub])), 3),
                "mean_yaw_err_deg": round(float(np.mean([r.yaw_err_deg for r in sub])), 3),
                "mean_pos_sigma_mm": round(float(np.mean([r.final_pos_sigma_mm for r in sub])), 3),
                "mean_yaw_sigma_deg": round(float(np.mean([r.final_yaw_sigma_deg for r in sub])), 4),
                "mean_lambda_min": round(float(np.mean([r.final_lambda_min for r in sub])), 1),
                "mean_max_wrist_delta_deg": round(float(np.mean([r.max_wrist_delta_deg for r in sub])), 2),
                "mean_views": round(float(np.mean([r.views_taken for r in sub])), 2),
                "mean_time_s": round(float(np.mean([r.sim_motion_time_s for r in sub])), 2),
                "real_strict_pass_rate": round(sum(r.real_strict_all_views for r in sub) / len(sub), 3),
            }
        return out

    report = {
        "wall_time_s": round(time.perf_counter() - t0, 2),
        "nominal_summary": _agg(all_results, nominal_arms),
        "free_placement_summary": _agg(free_results, ("fixed_station", "dual_cam_free_nbv")),
        "occluded_summary": _agg(occluded_results, occluded_arms),
        "nominal_trials": [asdict(r) for r in all_results],
        "free_trials": [asdict(r) for r in free_results],
        "occluded_trials": [asdict(r) for r in occluded_results],
    }
    out_dir = REPO_ROOT / "runtime" / "sim_mujoco"
    out_dir.mkdir(parents=True, exist_ok=True)
    out_path = out_dir / "nbv_benchmark_report.json"
    out_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"\nSaved NBV benchmark -> {out_path} (wall {report['wall_time_s']} s)")
    return report


def main() -> int:
    ap = argparse.ArgumentParser(description="MuJoCo 4.1 5-arm occlusion-aware NBV benchmark")
    ap.add_argument("--nominal", type=int, default=6)
    ap.add_argument("--free", type=int, default=4)
    ap.add_argument("--occluded", type=int, default=4)
    ap.add_argument("--smoke", action="store_true")
    args = ap.parse_args()
    run_nbv_benchmark(
        n_nominal=2 if args.smoke else args.nominal,
        n_free=2 if args.smoke else args.free,
        n_occluded=2 if args.smoke else args.occluded,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
