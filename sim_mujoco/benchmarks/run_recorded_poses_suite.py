#!/usr/bin/env python3
"""Batch MuJoCo replay stress suite over all real captured CS625 workpiece poses (runtime/measurements/).

Verifies that across all deduplicated real recorded workpiece poses (-34 deg to +34 deg):
  1. Overhead coarse + closed-loop wrist NBV localizes accurately;
  2. Strict high-clearance top-down vertical grasp physically lifts the 9.85 kg workpiece;
  3. 444.6 mm pivot admittance seats upright to 0.0 deg inside the vertical-back slot.
"""

from __future__ import annotations

import json
import os
import pathlib
import sys
import time

os.environ.setdefault("MUJOCO_GL", "osmesa")

import numpy as np

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from sim_mujoco.cell_env import CS625MuJoCoCell
from sim_mujoco.recorded_poses import load_recorded_workpiece_poses
from sim_mujoco.run_full_pipeline_demo import run_full_thesis_pipeline


def main() -> int:
    t0 = time.perf_counter()
    poses = load_recorded_workpiece_poses(max_poses=16)
    cell = CS625MuJoCoCell(add_dynamic_obstacle=True)
    results = []
    try:
        for idx, p in enumerate(poses):
            res = run_full_thesis_pipeline(
                scope="load",
                workpiece_pose_world=(p["translation"], p["quaternion"]),
                inject_obstacle=(idx % 2 == 0),
                inject_slot_perturbation=True,
                transit_speed_rad_s=0.50,
                existing_cell=cell,
                save_report=False,
            )
            row = {
                "id": p["id"],
                "file": p["file"],
                "dx_mm": p["dx_mm"],
                "dy_mm": p["dy_mm"],
                "dyaw_deg": p["dyaw_deg"],
                "nbv_pos_err_mm": res["nbv"]["pos_err_mm"],
                "nbv_yaw_err_deg": res["nbv"]["yaw_err_deg"],
                "pick_lifted_mm": res["pick_lifted_mm"],
                "insert_depth_mm": res["insert_depth_mm"],
                "final_tilt_deg": res["final_tilt_deg"],
                "insert_peak_fz_n": res["insert_peak_fz_n"],
                "total_sim_cycle_s": res["total_sim_cycle_s"],
                "passed": bool(res["passed"]),
            }
            results.append(row)
            print(
                f"  [{idx+1:2d}/{len(poses)}] {p['id']:26s} yaw={p['dyaw_deg']:+5.1f}° "
                f"nbv={row['nbv_pos_err_mm']:5.2f}mm/{row['nbv_yaw_err_deg']:4.2f}° "
                f"lift={row['pick_lifted_mm']:5.1f}mm depth={row['insert_depth_mm']:5.1f}mm "
                f"tilt={row['final_tilt_deg']:4.2f}° t={row['total_sim_cycle_s']:4.1f}s -> {'PASS' if row['passed'] else 'FAIL'}"
            )
    finally:
        cell.close()

    passed_n = sum(1 for r in results if r["passed"])
    report = {
        "total": len(results),
        "passed_count": passed_n,
        "pass_rate": round(passed_n / max(1, len(results)), 4),
        "mean_nbv_pos_err_mm": round(float(np.mean([r["nbv_pos_err_mm"] for r in results])), 3) if results else 0.0,
        "mean_final_tilt_deg": round(float(np.mean([r["final_tilt_deg"] for r in results])), 3) if results else 0.0,
        "mean_cycle_s": round(float(np.mean([r["total_sim_cycle_s"] for r in results])), 2) if results else 0.0,
        "wall_time_s": round(time.perf_counter() - t0, 2),
        "results": results,
    }
    out_p = REPO_ROOT / "runtime" / "sim_mujoco" / "recorded_poses_report.json"
    out_p.parent.mkdir(parents=True, exist_ok=True)
    out_p.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(
        f"\nSaved recorded poses batch report -> {out_p} "
        f"({passed_n}/{len(results)} passed, mean_tilt={report['mean_final_tilt_deg']}°, wall={report['wall_time_s']} s)"
    )
    return 0 if passed_n == len(results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
