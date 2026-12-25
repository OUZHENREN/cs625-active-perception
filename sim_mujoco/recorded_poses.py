#!/usr/bin/env python3
"""Loader for representative real-captured & right-3/4 boundary-envelope CS625 workpiece poses.

1. Scans real hardware captures in `runtime/measurements/` (+ `history/` & experiment archives),
   filters out invalid mis-registrations (`|dz| > 15 mm`, non-upright `> 5 deg`, off-table) and
   excludes redundant near-zero taught nominal repeats (`|dx| < 20 mm, |dy| < 25 mm, |dyaw| < 3 deg`)
   by default so benchmarks focus on non-trivial real placements (e.g. `dx=-503 mm`, `±34 deg`);
2. Generates systematic right-3/4 real wooden table (`2.42 × 1.10 m`) boundary & extreme-corner poses
   covering all 5 challenging edges:
     - `far_left_j1_gt110`  : left side (`x ≈ -0.25 .. +0.05 m`) requiring asymmetric `J1 ∈ [+110°, +145°]`
     - `far_back_reach`     : deep `+Y` reach limit (`base_dist ≈ 1.05 .. 1.22 m`)
     - `near_front_edge`    : front wooden-table lip (`y ≈ 0.52 .. 0.58 m`) near robot base / slot gap
     - `far_right_slot_side`: right edge (`x ≈ +0.98 .. +1.18 m`) adjacent to the slot fixture
     - `extreme_yaw`        : oblique `±38° .. ±44°` corners across left/center/right table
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


# Nominal CAD origin -> geometric plate center offset in workpiece local frame
_MOD_CENTER_LOCAL = np.array([-0.2085, 0.0710, -0.0184], dtype=float)


def _pose_from_center_and_yaw(
    center_xy: tuple[float, float],
    dyaw_deg: float,
    base_p: np.ndarray,
    base_rpy_rad: np.ndarray,
) -> tuple[list[float], list[float], float, float]:
    """Build exact upright CAD origin `(t, q_xyzw)` placing workpiece center at `center_xy` with relative `dyaw_deg`."""
    R_base = R.from_euler("xyz", base_rpy_rad).as_matrix()
    R_rot = R.from_euler("z", math.radians(dyaw_deg)).as_matrix() @ R_base
    c_world = np.array([float(center_xy[0]), float(center_xy[1]), float(base_p[2]) + 0.0184], dtype=float)
    t_origin = c_world - R_rot @ _MOD_CENTER_LOCAL
    t_origin[2] = float(base_p[2])  # exact flush seating on wooden table top_z = -0.10472 m
    q_xyzw = R.from_matrix(R_rot).as_quat()
    dx_mm = (float(t_origin[0]) - float(base_p[0])) * 1000.0
    dy_mm = (float(t_origin[1]) - float(base_p[1])) * 1000.0
    return (
        [round(float(v), 5) for v in t_origin],
        [round(float(v), 6) for v in q_xyzw],
        round(dx_mm, 1),
        round(dy_mm, 1),
    )


def generate_boundary_envelope_poses() -> list[dict[str, Any]]:
    """Return 36 systematic right-3/4 real wooden table boundary & extreme-corner stress poses."""
    cfgs = load_cell_configs()
    base_p = np.array(cfgs["real_cell"]["module"]["pose_world"][:3], dtype=float)
    base_rpy = np.array(cfgs["real_cell"]["module"]["pose_world"][3:6], dtype=float)

    # Curated (zone, tag, center_x_m, center_y_m, dyaw_deg) covering every reachable boundary of right-3/4 table:
    # Full wooden table: x[-0.92,+1.50], y[+0.405,+1.50]; right-3/4 active: x[-0.32,+1.50].
    # All points keep the 455x131 mm workpiece footprint fully supported on wood & inside CS625 J2 >= -135 deg reach!
    specs: list[tuple[str, str, float, float, float]] = [
        # 1. Far-left J1 > 110 deg boundary (10 cases, x = -0.12 .. +0.18 m, testing newly opened J1 [-110,+150])
        ("far_left_j1_gt110", "bnd_left_01", -0.10, 0.64,  -15.0),
        ("far_left_j1_gt110", "bnd_left_02", -0.10, 0.78,    0.0),
        ("far_left_j1_gt110", "bnd_left_03", -0.08, 0.90,  +18.0),
        ("far_left_j1_gt110", "bnd_left_04", -0.05, 0.68,  -30.0),
        ("far_left_j1_gt110", "bnd_left_05", -0.02, 0.84,  +28.0),
        ("far_left_j1_gt110", "bnd_left_06",  0.02, 0.60,  -22.0),
        ("far_left_j1_gt110", "bnd_left_07",  0.05, 0.96,  +12.0),
        ("far_left_j1_gt110", "bnd_left_08",  0.08, 0.72,  -35.0),
        ("far_left_j1_gt110", "bnd_left_09",  0.12, 0.88,  +32.0),
        ("far_left_j1_gt110", "bnd_left_10",  0.16, 0.62,  -10.0),

        # 2. Far-back +Y reach limit (8 cases, base_dist = 1.02 .. 1.18 m)
        ("far_back_reach", "bnd_back_01",  0.10, 1.06,  -18.0),
        ("far_back_reach", "bnd_back_02",  0.24, 1.08,  +15.0),
        ("far_back_reach", "bnd_back_03",  0.38, 1.06,  -25.0),
        ("far_back_reach", "bnd_back_04",  0.52, 1.04,  +20.0),
        ("far_back_reach", "bnd_back_05",  0.65, 0.98,  -12.0),
        ("far_back_reach", "bnd_back_06",  0.78, 0.92,  +22.0),
        ("far_back_reach", "bnd_back_07",  0.30, 1.12,    0.0),
        ("far_back_reach", "bnd_back_08",  0.46, 1.08,  -30.0),

        # 3. Near-front wooden-table lip (6 cases: true tightest 8-corner front-lip clearance >= 20 mm inside y=0.405 m!)
        ("near_front_edge", "bnd_near_01",  0.22, 0.56,  +12.0),
        ("near_front_edge", "bnd_near_02",  0.36, 0.59,  -15.0),
        ("near_front_edge", "bnd_near_03",  0.50, 0.57,  +20.0),
        ("near_front_edge", "bnd_near_04",  0.66, 0.60,  -18.0),
        ("near_front_edge", "bnd_near_05",  0.80, 0.56,  +15.0),
        ("near_front_edge", "bnd_near_06",  0.94, 0.58,  -12.0),

        # 4. Far-right +X edge adjacent to slot fixture (6 cases, x = 0.94 .. 1.10 m)
        ("far_right_slot_side", "bnd_right_01",  0.95, 0.68,  -24.0),
        ("far_right_slot_side", "bnd_right_02",  0.98, 0.78,  +18.0),
        ("far_right_slot_side", "bnd_right_03",  1.02, 0.64,  -12.0),
        ("far_right_slot_side", "bnd_right_04",  1.04, 0.72,  +25.0),
        ("far_right_slot_side", "bnd_right_05",  1.08, 0.60,   -8.0),
        ("far_right_slot_side", "bnd_right_06",  0.92, 0.84,  -30.0),

        # 5. Extreme oblique-yaw corners (+-38 deg .. +-44 deg across table, 6 cases)
        ("extreme_yaw", "bnd_yaw_01",  0.25, 0.78,  -42.0),
        ("extreme_yaw", "bnd_yaw_02",  0.42, 0.86,  +40.0),
        ("extreme_yaw", "bnd_yaw_03",  0.58, 0.74,  -44.0),
        ("extreme_yaw", "bnd_yaw_04",  0.74, 0.80,  +42.0),
        ("extreme_yaw", "bnd_yaw_05",  0.86, 0.66,  -38.0),
        ("extreme_yaw", "bnd_yaw_06",  0.18, 0.84,  +38.0),
    ]

    out: list[dict[str, Any]] = []
    for zone, tag, cx, cy, dyaw in specs:
        t, q, dx_mm, dy_mm = _pose_from_center_and_yaw((cx, cy), dyaw, base_p, base_rpy)
        out.append({
            "id": tag,
            "file": f"{zone}/{tag}",
            "source": "boundary_envelope",
            "zone": zone,
            "verdict": "BOUNDARY",
            "stage": "envelope",
            "score": 10,
            "center_x_m": round(cx, 3),
            "center_y_m": round(cy, 3),
            "dx_mm": dx_mm,
            "dy_mm": dy_mm,
            "dyaw_deg": round(float(dyaw), 1),
            "translation": t,
            "quaternion": q,
            "label": f"[边界:{zone}] {tag} (c=({cx:+.2f},{cy:+.2f})m, yaw={dyaw:+.0f}°)",
        })
    return out


def load_recorded_workpiece_poses(
    *,
    max_poses: int = 60,
    include_boundary: bool = True,
    exclude_nominal_taught: bool = True,
) -> list[dict[str, Any]]:
    """Return representative real-captured poses (excluding fixed nominal taught repeats) + right-3/4 boundary poses."""
    cfgs = load_cell_configs()
    base_p = np.array(cfgs["real_cell"]["module"]["pose_world"][:3], dtype=float)
    base_rpy = np.array(cfgs["real_cell"]["module"]["pose_world"][3:6], dtype=float)
    base_up = R.from_euler("xyz", base_rpy).as_matrix() @ np.array([0.0, 0.0, -1.0])

    # Active right-3/4 physical workpiece table XY bounds
    wt = cfgs["real_cell"]["tables"]["workpiece_table"]
    x_min = max(float(wt["xy_min"][0]) + 0.04, -0.34)
    y_min = float(wt["xy_min"][1]) + 0.04
    x_max = float(wt["xy_max"][0]) - 0.04
    y_max = float(wt["xy_max"][1]) - 0.04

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
        dz_mm = (t[2] - base_p[2]) * 1000.0
        up_vec = rot @ np.array([0.0, 0.0, -1.0])
        tilt_deg = math.degrees(math.acos(float(np.clip(np.dot(up_vec, base_up), -1.0, 1.0))))
        if abs(dz_mm) > 15.0 or tilt_deg > 5.0:
            continue
        centre_w = rot @ np.array([-0.208, 0.071, 0.0]) + t
        _corners_local = np.array(
            [[cx, cy, cz] for cx in (-0.4358, 0.0188) for cy in (-0.0220, 0.1090) for cz in (-0.2400, 0.2250)],
            dtype=float,
        )
        _wc = _corners_local @ rot.T + t
        if not (
            float(_wc[:, 0].min()) >= x_min - 0.04
            and float(_wc[:, 0].max()) <= x_max + 0.02
            and float(_wc[:, 1].min()) >= float(wt["xy_min"][1]) + 0.005
            and float(_wc[:, 1].max()) <= y_max + 0.02
        ):
            continue

        rpy = R.from_matrix(rot).as_euler("xyz", degrees=True)
        dyaw = ((rpy[2] - math.degrees(base_rpy[2]) + 180.0) % 360.0) - 180.0
        dx_mm = (t[0] - base_p[0]) * 1000.0
        dy_mm = (t[1] - base_p[1]) * 1000.0
        # Skip redundant near-zero taught nominal repeats when building diverse stress suites
        if exclude_nominal_taught and abs(dx_mm) < 20.0 and abs(dy_mm) < 25.0 and abs(dyaw) < 3.0:
            continue
        # Project verified upright real capture flush onto the flat wooden table plane (preserving exact real x, y, yaw
        # while removing 1-2 deg RGB-D pitch/z noise that would embed the rigid CAD bottom 5-8 mm inside the MuJoCo table)
        t_flush, q_flush, dx_mm, dy_mm = _pose_from_center_and_yaw(
            (float(centre_w[0]), float(centre_w[1])), float(dyaw), base_p, base_rpy
        )
        verdict = str(d.get("verdict", "OK" if d.get("ok") else "?"))
        stage = str(d.get("stage", "fine" if "fine" in p.name else "coarse"))
        is_recent_hist = (p.parent.name == "history") or (p.name == "workpiece_latest.json")
        # Prioritize large-offset / non-zero-yaw real captures over routine small perturbations
        extremeness = abs(dx_mm) / 100.0 + abs(dy_mm) / 100.0 + abs(dyaw) / 15.0
        score = (2.0 if verdict == "OK" else 0.0) + (1.0 if stage == "fine" else 0.0) + (3.0 if is_recent_hist else 0.0) + extremeness
        pose_id = p.stem if p.parent.name != "measurements" else (f"arch_{p.parent.parent.name[:15]}" if "archive" in str(p) else p.stem)
        candidates.append({
            "id": pose_id,
            "file": p.name,
            "source": "real_capture",
            "zone": "real_left_table" if centre_w[0] < 0.45 else "real_perturbed",
            "verdict": verdict,
            "stage": stage,
            "score": round(score, 2),
            "center_x_m": round(float(centre_w[0]), 3),
            "center_y_m": round(float(centre_w[1]), 3),
            "dx_mm": round(float(dx_mm), 1),
            "dy_mm": round(float(dy_mm), 1),
            "dyaw_deg": round(float(dyaw), 1),
            "translation": t_flush,
            "quaternion": q_flush,
            "label": f"[实拍] {p.stem} (yaw={dyaw:+.1f}°, dx={dx_mm:+.0f}, dy={dy_mm:+.0f} mm)",
        })

    # Deduplicate real captures by (dx/18mm, dy/25mm, dyaw/4.5deg) keeping highest-quality sample per cluster
    candidates.sort(key=lambda c: (-c["score"], c["file"]))
    real_selected: list[dict[str, Any]] = []
    for c in candidates:
        dup = False
        for s in real_selected:
            if (
                abs(c["dyaw_deg"] - s["dyaw_deg"]) < 4.5
                and abs(c["dx_mm"] - s["dx_mm"]) < 18.0
                and abs(c["dy_mm"] - s["dy_mm"]) < 25.0
            ):
                dup = True
                break
        if not dup:
            real_selected.append(c)

    real_selected.sort(key=lambda c: c["dyaw_deg"])
    combined = list(real_selected)
    if include_boundary:
        combined.extend(generate_boundary_envelope_poses())
    return combined[:max_poses]


if __name__ == "__main__":
    poses = load_recorded_workpiece_poses()
    n_real = sum(1 for p in poses if p["source"] == "real_capture")
    n_bnd = sum(1 for p in poses if p["source"] == "boundary_envelope")
    print(f"Loaded {len(poses)} stress poses ({n_real} non-taught real captures + {n_bnd} right-3/4 boundary poses):")
    for p in poses:
        print(f"  {p['label']}  [{p['verdict']}]")
