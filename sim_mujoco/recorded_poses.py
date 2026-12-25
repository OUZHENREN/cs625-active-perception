#!/usr/bin/env python3
"""Loader and deduplicator for real captured CS625 workpiece poses in runtime/measurements/.

Scans real hardware measurement JSON files (workpiece_*.json, eff*.json, coarse_check*.json),
filters out physically invalid mis-registrations (|dz| > 15 mm, non-upright > 5 deg, or off-table),
and deduplicates by (xy, yaw) into ~12-16 distinct real poses spanning -45 deg to +30 deg.
"""

from __future__ import annotations

import json
import math
import pathlib
import sys
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation as R

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))
from sim_mujoco.geometry_extract import load_cell_configs


def load_recorded_workpiece_poses(*, max_poses: int = 24) -> list[dict[str, Any]]:
    """Return deduplicated real captured workpiece poses sorted by yaw offset (scans runtime + history + archive)."""
    cfgs = load_cell_configs()
    base_p = np.array(cfgs["real_cell"]["module"]["pose_world"][:3], dtype=float)
    base_rpy = np.array(cfgs["real_cell"]["module"]["pose_world"][3:6], dtype=float)
    base_up = R.from_euler("xyz", base_rpy).as_matrix() @ np.array([0.0, 0.0, -1.0])

    # Physical workpiece table XY bounds (with safety margin so the 455 mm module stays fully supported)
    wt = cfgs["real_cell"]["tables"]["workpiece_table"]
    x_min, y_min = float(wt["xy_min"][0]) + 0.04, float(wt["xy_min"][1]) + 0.04
    x_max, y_max = float(wt["xy_max"][0]) - 0.02, float(wt["xy_max"][1]) - 0.04

    meas_dir = REPO_ROOT / "runtime" / "measurements"
    scan_files: list[pathlib.Path] = []
    if meas_dir.is_dir():
        scan_files.extend(sorted(meas_dir.glob("*.json")))
        hist_dir = meas_dir / "history"
        if hist_dir.is_dir():
            scan_files.extend(sorted(hist_dir.glob("workpiece_*.json"), reverse=True))
    arch_dir = pathlib.Path.home() / "cs625_experiment_archive"
    if arch_dir.is_dir():
        scan_files.extend(sorted(arch_dir.glob("2026*/measurements/workpiece*.json"), reverse=True))
    if not scan_files:
        return []

    candidates: list[dict[str, Any]] = []
    for p in scan_files:
        if any(tok in p.name for tok in ("slot", "station_gap", "prior")):
            continue
        try:
            d = json.loads(p.read_text(encoding="utf-8"))
        except Exception:
            continue
        pb = d.get("pose_base") or d.get("pose_base_template")
        if not pb and isinstance(d.get("per_group"), list) and d["per_group"]:
            pb = d["per_group"][0].get("pose_base")
        if not pb or "translation" not in pb or "quaternion" not in pb:
            continue
        t = np.array(pb["translation"], dtype=float)
        q = np.array(pb["quaternion"], dtype=float)
        if t.shape != (3,) or q.shape != (4,) or np.linalg.norm(q) < 0.5:
            continue
        q = q / np.linalg.norm(q)
        rot = R.from_quat(q).as_matrix()
        # Filter 1: physically on table height (|dz| <= 15 mm) and upright (tilt <= 5 deg)
        dz_mm = (t[2] - base_p[2]) * 1000.0
        up_vec = rot @ np.array([0.0, 0.0, -1.0])
        tilt_deg = math.degrees(math.acos(float(np.clip(np.dot(up_vec, base_up), -1.0, 1.0))))
        if abs(dz_mm) > 15.0 or tilt_deg > 5.0:
            continue
        # Filter 2: workpiece center physically on table
        centre_w = rot @ np.array([-0.208, 0.071, 0.0]) + t
        if not (x_min <= centre_w[0] <= x_max and y_min <= centre_w[1] <= y_max):
            continue

        rpy = R.from_matrix(rot).as_euler("xyz", degrees=True)
        dyaw = ((rpy[2] - math.degrees(base_rpy[2]) + 180.0) % 360.0) - 180.0
        dx_mm = (t[0] - base_p[0]) * 1000.0
        dy_mm = (t[1] - base_p[1]) * 1000.0
        verdict = str(d.get("verdict", "OK" if d.get("ok") else "?"))
        stage = str(d.get("stage", "fine" if "fine" in p.name else "coarse"))
        is_recent_hist = (p.parent.name == "history") or (p.name == "workpiece_latest.json")
        score = (2 if verdict == "OK" else 0) + (1 if stage == "fine" else 0) + (3 if is_recent_hist else 0)
        pose_id = p.stem if p.parent.name != "measurements" else (f"arch_{p.parent.parent.name[:15]}" if "archive" in str(p) else p.stem)
        candidates.append({
            "id": pose_id,
            "file": p.name,
            "verdict": verdict,
            "stage": stage,
            "score": score,
            "dx_mm": round(float(dx_mm), 1),
            "dy_mm": round(float(dy_mm), 1),
            "dyaw_deg": round(float(dyaw), 1),
            "translation": [round(float(v), 5) for v in t],
            "quaternion": [round(float(v), 6) for v in q],
            "label": f"{p.stem} ({dyaw:+.1f}°, dx={dx_mm:+.0f}, dy={dy_mm:+.0f} mm)",
        })

    # Deduplicate by (dx/20mm, dy/25mm, dyaw/5deg) keeping highest-quality sample per cluster
    candidates.sort(key=lambda c: (-c["score"], c["file"]))
    selected: list[dict[str, Any]] = []
    for c in candidates:
        dup = False
        for s in selected:
            if (
                abs(c["dyaw_deg"] - s["dyaw_deg"]) < 4.5
                and abs(c["dx_mm"] - s["dx_mm"]) < 18.0
                and abs(c["dy_mm"] - s["dy_mm"]) < 25.0
            ):
                dup = True
                break
        if not dup:
            selected.append(c)
        if len(selected) >= max_poses:
            break

    selected.sort(key=lambda c: c["dyaw_deg"])
    return selected


if __name__ == "__main__":
    poses = load_recorded_workpiece_poses()
    print(f"Loaded {len(poses)} deduplicated real workpiece poses:")
    for p in poses:
        print(f"  {p['label']}  [{p['verdict']}]")
