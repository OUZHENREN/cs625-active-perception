#!/usr/bin/env python3
"""Parallel 50+ case MuJoCo stress suite over non-taught real captures + right-3/4 wooden table boundary poses.

Verifies across all >=50 challenging real & boundary-envelope poses (far-left J1>110 deg, far-back reach,
near-front lip, far-right slot-adjacent edge, and +-38..44 deg oblique yaw corners):
  1. Overhead 16.48 deg coarse + closed-loop 1-view/adaptive wrist NBV localizes accurately;
  2. Strict high-clearance top-down vertical grasp physically lifts the 9.85 kg workpiece with zero motor-guard collision;
  3. 444.6 mm pivot admittance seats upright to 0.0 deg inside the vertical-back slot & returns cleanly to standby.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import json
import os
import pathlib
import sys
import time
from typing import Any

os.environ.setdefault("MUJOCO_GL", "osmesa")

import numpy as np

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from sim_mujoco.recorded_poses import load_recorded_workpiece_poses


def _eval_chunk(args_tuple: tuple[list[tuple[int, dict[str, Any]]], str, str]) -> list[tuple[int, dict[str, Any]]]:
    os.environ.setdefault("MUJOCO_GL", "osmesa")
    items, scope, controller = args_tuple
    from sim_mujoco.cell_env import CS625MuJoCoCell
    from sim_mujoco.run_full_pipeline_demo import run_full_thesis_pipeline

    out: list[tuple[int, dict[str, Any]]] = []
    cell = CS625MuJoCoCell(add_dynamic_obstacle=True)
    try:
        for idx, p in items:
            res = run_full_thesis_pipeline(
                scope=scope,
                workpiece_pose_world=(p["translation"], p["quaternion"]),
                inject_obstacle=(idx % 2 == 0),
                inject_slot_perturbation=True,
                transit_speed_rad_s=0.50,
                controller_mode=controller,
                existing_cell=cell,
                save_report=False,
            )
            row = {
                "id": p["id"],
                "file": p["file"],
                "source": p.get("source", "real_capture"),
                "zone": p.get("zone", "real_perturbed"),
                "center_x_m": p.get("center_x_m", 0.0),
                "center_y_m": p.get("center_y_m", 0.0),
                "dx_mm": p["dx_mm"],
                "dy_mm": p["dy_mm"],
                "dyaw_deg": p["dyaw_deg"],
                "controller_mode": res.get("controller_mode", controller),
                "nbv_pos_err_mm": res["nbv"]["pos_err_mm"],
                "nbv_yaw_err_deg": res["nbv"]["yaw_err_deg"],
                "pick_lifted_mm": res["pick_lifted_mm"],
                "arm_sag_lift_mm": res.get("arm_sag_lift_mm", 0.0),
                "motor_guard_min_clearance_mm": res.get("motor_guard_min_clearance_mm", 0.0),
                "motor_guard_collided": bool(res.get("motor_guard_collided", False)),
                "insert_depth_mm": res["insert_depth_mm"],
                "bottom_error_mm": res.get("bottom_error_mm", 0.0),
                "final_tilt_deg": res["final_tilt_deg"],
                "insert_peak_fz_n": res["insert_peak_fz_n"],
                "unload_passed": bool(res["unload"]["passed"]) if res.get("unload") else None,
                "total_sim_cycle_s": res["total_sim_cycle_s"],
                "passed": bool(res["passed"]),
            }
            out.append((idx, row))
    finally:
        cell.close()
    return out


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="50+ case real-capture + right-3/4 table boundary MuJoCo stress suite")
    ap.add_argument("--scope", choices=("load", "full"), default="load")
    ap.add_argument("--controller", choices=("B", "C_RL"), default="C_RL")
    ap.add_argument("--workers", type=int, default=min(8, max(1, (os.cpu_count() or 4) // 2)))
    ap.add_argument("--real-only", action="store_true", help="Only run deduplicated non-taught real captures")
    args = ap.parse_args(argv)

    t0 = time.perf_counter()
    poses = load_recorded_workpiece_poses(
        max_poses=64,
        include_boundary=not args.real_only,
        exclude_nominal_taught=True,
    )
    n_workers = max(1, min(int(args.workers), len(poses)))
    indexed = list(enumerate(poses))
    chunks: list[list[tuple[int, dict[str, Any]]]] = [[] for _ in range(n_workers)]
    for i, item in enumerate(indexed):
        chunks[i % n_workers].append(item)

    results_by_idx: dict[int, dict[str, Any]] = {}
    if n_workers == 1:
        for idx, row in _eval_chunk((indexed, args.scope, args.controller)):
            results_by_idx[idx] = row
    else:
        with concurrent.futures.ProcessPoolExecutor(max_workers=n_workers) as pool:
            futs = [pool.submit(_eval_chunk, (ch, args.scope, args.controller)) for ch in chunks if ch]
            for fut in concurrent.futures.as_completed(futs):
                for idx, row in fut.result():
                    results_by_idx[idx] = row

    results = [results_by_idx[i] for i in range(len(poses))]
    for idx, row in enumerate(results):
        tag = "REAL" if row["source"] == "real_capture" else "BND "
        print(
            f"  [{idx+1:2d}/{len(results)}] [{tag}|{row['zone']:19s}] {row['id']:26s} "
            f"yaw={row['dyaw_deg']:+5.1f}° nbv={row['nbv_pos_err_mm']:4.2f}mm "
            f"mg={row['motor_guard_min_clearance_mm']:+4.1f}mm depth={row['insert_depth_mm']:5.1f}mm "
            f"tilt={row['final_tilt_deg']:4.2f}° Fz={row['insert_peak_fz_n']:4.1f}N "
            f"t={row['total_sim_cycle_s']:4.1f}s -> {'PASS' if row['passed'] else 'FAIL'}",
            flush=True,
        )

    passed_n = sum(1 for r in results if r["passed"])
    by_source: dict[str, dict[str, Any]] = {}
    for src in ("real_capture", "boundary_envelope"):
        sub = [r for r in results if r["source"] == src]
        if sub:
            sp = sum(1 for r in sub if r["passed"])
            by_source[src] = {
                "total": len(sub),
                "passed": sp,
                "pass_rate": round(sp / len(sub), 4),
                "mean_nbv_pos_err_mm": round(float(np.mean([r["nbv_pos_err_mm"] for r in sub])), 3),
                "mean_cycle_s": round(float(np.mean([r["total_sim_cycle_s"] for r in sub])), 2),
            }
    by_zone: dict[str, dict[str, int]] = {}
    for r in results:
        z = r["zone"]
        st = by_zone.setdefault(z, {"total": 0, "passed": 0})
        st["total"] += 1
        if r["passed"]:
            st["passed"] += 1

    report = {
        "scope": args.scope,
        "controller_mode": args.controller,
        "total": len(results),
        "passed_count": passed_n,
        "pass_rate": round(passed_n / max(1, len(results)), 4),
        "by_source": by_source,
        "by_zone": by_zone,
        "mean_nbv_pos_err_mm": round(float(np.mean([r["nbv_pos_err_mm"] for r in results])), 3) if results else 0.0,
        "mean_arm_sag_mm": round(float(np.mean([abs(r["arm_sag_lift_mm"]) for r in results])), 3) if results else 0.0,
        "min_motor_guard_clearance_mm": round(float(min(r["motor_guard_min_clearance_mm"] for r in results)), 2) if results else 0.0,
        "motor_guard_collisions": sum(1 for r in results if r["motor_guard_collided"]),
        "mean_final_tilt_deg": round(float(np.mean([r["final_tilt_deg"] for r in results])), 3) if results else 0.0,
        "mean_peak_fz_n": round(float(np.mean([r["insert_peak_fz_n"] for r in results])), 2) if results else 0.0,
        "mean_cycle_s": round(float(np.mean([r["total_sim_cycle_s"] for r in results])), 2) if results else 0.0,
        "wall_time_s": round(time.perf_counter() - t0, 2),
        "results": results,
    }
    out_p = REPO_ROOT / "runtime" / "sim_mujoco" / "recorded_poses_report.json"
    out_p.parent.mkdir(parents=True, exist_ok=True)
    out_p.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(
        f"\nSaved 50+ boundary & real stress report -> {out_p}\n"
        f"  Overall: {passed_n}/{len(results)} ({report['pass_rate']*100:.1f}%) | "
        f"by_source={json.dumps(by_source, ensure_ascii=False)} | wall={report['wall_time_s']} s"
    )
    return 0 if passed_n == len(results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
