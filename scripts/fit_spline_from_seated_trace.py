#!/usr/bin/env python3
"""Exact FK-to-Pivot Spline Inversion & Overshoot-Checked Fitting Tool.

Replaces error-prone manual `corr_x/corr_y` summation (which caused PCHIP overshoot and
bottom-slot X/tilt wedge jams on 2026-12-27 `221535`/`222147`) with exact analytical
inversion of real seated joint trajectories `q(t)` through `cs625_fk(q)` and
`PivotAdmittanceController._compose_tcp_from_pivot()`.

Strictly read-only (zero robot motion); prints exact reconstruction error, fitted 10-knot
spline, and PCHIP monotonicity/overshoot diagnostics.
"""

from __future__ import annotations

import argparse
import json
import math
import pathlib
import sys
from typing import Any

import numpy as np
import yaml
from scipy.interpolate import PchipInterpolator
from scipy.spatial.transform import Rotation as R

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
for _p in (str(REPO_ROOT), str(REPO_ROOT / "scripts")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import real_roller_admittance_insert as rrai  # noqa: E402
import teaching.pose_math as pm  # noqa: E402

DEFAULT_KNOT_DEPTHS_MM = (0.0, 165.0, 200.0, 225.0, 250.0, 300.0, 350.0, 375.0, 400.0, 445.0)
COMMON_YAML = REPO_ROOT / "config" / "tasks" / "common.yaml"


def invert_seated_trace_fk(
    trace_path: pathlib.Path,
    *,
    slot_quat_xyzw: list[float] | np.ndarray | None = None,
    common_path: pathlib.Path = COMMON_YAML,
) -> dict[str, Any]:
    """Invert real joint trajectory `q(t)` from a SEATED trace into exact slot-frame `(depth, dx, dy, tilt)`."""
    raw = json.loads(pathlib.Path(trace_path).read_text(encoding="utf-8"))
    common = yaml.safe_load(pathlib.Path(common_path).read_text(encoding="utf-8")) or {}
    adm = common.get("insert_admittance") or {}

    slot_pos = np.asarray(raw["slot_origin"], dtype=float).reshape(3)
    if slot_quat_xyzw is None:
        sl_path = REPO_ROOT / "runtime" / "measurements" / "slot_latest.json"
        if sl_path.is_file():
            sl = json.loads(sl_path.read_text(encoding="utf-8"))
            slot_quat_xyzw = (sl.get("pose_base_template") or sl.get("pose_base") or {}).get("quaternion")
    if slot_quat_xyzw is None:
        slot_quat_xyzw = common.get("slot_origin_q", [0.0, 0.0, 0.0, 1.0])
    R_slot = R.from_quat(np.asarray(slot_quat_xyzw, dtype=float).reshape(4)).as_matrix()

    pre_pos = np.asarray(raw["pre_insert"], dtype=float).reshape(3)
    str_pos = np.asarray(raw["straighten"], dtype=float).reshape(3)
    str_rot = R_slot @ pm.T_S_TCP[:3, :3]

    ctrl, _ = rrai.build_controller(
        controller_mode="B",
        slot_origin_pos=slot_pos,
        slot_origin_rot=R_slot,
        pre_insert_tcp_pos=pre_pos,
        straighten_tcp_pos=str_pos,
        straighten_tcp_rot=str_rot,
        common_cfg=adm,
    )

    rows: list[list[float]] = []
    max_rec_err_mm = 0.0
    for s in raw.get("samples") or []:
        if s.get("state") not in ("FREE", "ENTRY_GUIDE", "WEDGE_SLIDE"):
            continue
        q = np.asarray(s["q"], dtype=float).reshape(6)
        fk = rrai.cs625_fk(q)
        T_tcp = fk["T_tcp"]
        p_piv = T_tcp[:3, 3] + T_tcp[:3, :3] @ ctrl.tcp_to_pivot
        sh = R_slot.T @ (p_piv - ctrl.piv_bottom_world)
        rem_z = float(sh[2])
        depth_m = ctrl.p.stroke_m - rem_z
        rem_x = -max(0.0, rem_z) * math.tan(math.radians(abs(ctrl.p.entry_tilt_deg)))
        dx_mm = (float(sh[0]) - rem_x) * 1000.0
        dy_mm = float(sh[1]) * 1000.0
        R_slot_rot = R_slot.T @ T_tcp[:3, :3] @ str_rot.T @ R_slot
        yaw_d, roll_d, tilt_d = R.from_matrix(R_slot_rot).as_euler("ZXY", degrees=True)

        # Round-trip forward verification through exact _compose_tcp_from_pivot()
        sdx, sdy, _ = ctrl.eval_nominal_spline(depth_m)
        p_rec, _ = ctrl._compose_tcp_from_pivot(
            depth_m,
            tilt_d,
            np.array([dx_mm / 1000.0 - sdx, dy_mm / 1000.0 - sdy, 0.0]),
            yaw_deg=yaw_d,
            roll_deg=roll_d,
        )
        rec_err_mm = float(np.linalg.norm(p_rec - T_tcp[:3, 3]) * 1000.0)
        max_rec_err_mm = max(max_rec_err_mm, rec_err_mm)
        rows.append([depth_m * 1000.0, dx_mm, dy_mm, tilt_d, roll_d, yaw_d])

    arr = np.asarray(rows, dtype=float)
    return {
        "trace_path": str(trace_path),
        "final_state": raw.get("final_state"),
        "n_descent_samples": int(len(arr)),
        "max_fk_reconstruction_err_mm": round(max_rec_err_mm, 6),
        "samples": arr,
        "ctrl": ctrl,
    }


def fit_wedge_free_spline_knots(
    inverted: dict[str, Any],
    *,
    baseline_knots: list[list[float]] | tuple[tuple[float, ...], ...] | None = None,
    blend_weight: float = 0.5,
    zero_dy: bool = True,
    max_bottom_dx_mm: float = 0.15,
) -> dict[str, Any]:
    """Fit a wedge-free, PCHIP-overshoot-checked 10-knot spline from FK-inverted descent samples."""
    arr = np.asarray(inverted["samples"], dtype=float)
    if baseline_knots is None:
        common = yaml.safe_load(COMMON_YAML.read_text(encoding="utf-8")) or {}
        baseline_knots = common["insert_admittance"]["nominal_spline_knots"]
    base = [tuple(float(v) for v in k) for k in baseline_knots]
    w = float(np.clip(blend_weight, 0.0, 1.0))

    fitted: list[list[float]] = []
    for dk, b_dx, b_dy, b_t in base:
        if dk <= 165.0:
            fitted.append([round(dk, 1), 0.0, 0.0, round(b_t, 2)])
            continue
        win = arr[np.abs(arr[:, 0] - dk) <= 6.0]
        fk_dx = float(np.median(win[:, 1])) if len(win) else b_dx
        fk_dy = float(np.median(win[:, 2])) if len(win) else b_dy
        fk_t = float(np.median(win[:, 3])) if len(win) else b_t

        if dk <= 350.0:
            nx = (1.0 - w) * b_dx + w * fk_dx
            nt = (1.0 - w) * b_t + w * fk_t
        else:
            # Lock narrow bottom channel (375..445 mm) against +X wedge pinch & deep-tilt overshoot
            nx = min((1.0 - w) * b_dx + w * fk_dx, float(max_bottom_dx_mm))
            nt = max(min(b_t, -10.8), -11.5)
        ny = 0.0 if zero_dy else ((1.0 - w) * b_dy + w * fk_dy)
        fitted.append([round(dk, 1), round(nx, 2), round(ny, 2), round(nt, 2)])

    # Check PCHIP smoothness & overshoot on dense 1 mm grid
    ds = np.array([k[0] for k in fitted], dtype=float)
    xs = np.array([k[1] for k in fitted], dtype=float)
    ys = np.array([k[2] for k in fitted], dtype=float)
    ts = np.array([k[3] for k in fitted], dtype=float)
    grid = np.linspace(ds[0], ds[-1], 446)
    px = PchipInterpolator(ds, xs)(grid)
    py = PchipInterpolator(ds, ys)(grid)
    pt = PchipInterpolator(ds, ts)(grid)

    overshoot_x_mm = float(max(0.0, px.max() - xs.max(), xs.min() - px.min()))
    overshoot_t_deg = float(max(0.0, pt.max() - ts.max(), ts.min() - pt.min()))
    bottom_max_dx = float(px[grid >= 375.0].max())
    return {
        "knots": fitted,
        "overshoot_x_mm": round(overshoot_x_mm, 4),
        "overshoot_t_deg": round(overshoot_t_deg, 4),
        "bottom_375_445_max_dx_mm": round(bottom_max_dx, 3),
        "dy_range_mm": [round(float(py.min()), 3), round(float(py.max()), 3)],
        "wedge_free_ok": (overshoot_x_mm < 0.05 and overshoot_t_deg < 0.05 and bottom_max_dx <= max_bottom_dx_mm + 0.05),
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Invert a real SEATED insertion trace via exact FK and fit a wedge-free spline.")
    ap.add_argument("--trace", required=True, help="Path to SEATED compliant_insert_*.json")
    ap.add_argument("--blend", type=float, default=0.5, help="Blend weight toward new trace on 0..350 mm (default 0.5)")
    ap.add_argument("--keep-dy", action="store_true", help="Keep session Y offset instead of centering dy=0")
    args = ap.parse_args(argv)

    inv = invert_seated_trace_fk(pathlib.Path(args.trace))
    fit = fit_wedge_free_spline_knots(inv, blend_weight=args.blend, zero_dy=not args.keep_dy)
    print(f"Trace: {inv['trace_path']} (state={inv['final_state']}, descent_samples={inv['n_descent_samples']})")
    print(f"Max FK->pivot->TCP reconstruction error: {inv['max_fk_reconstruction_err_mm']:.6f} mm")
    print(
        f"PCHIP diagnostics: overshoot_x={fit['overshoot_x_mm']:.4f} mm | "
        f"overshoot_t={fit['overshoot_t_deg']:.4f}° | bottom_max_dx={fit['bottom_375_445_max_dx_mm']:+.3f} mm | "
        f"wedge_free_ok={fit['wedge_free_ok']}"
    )
    print("Fitted nominal_spline_knots:")
    for k in fit["knots"]:
        print(f"  - [{k[0]:.1f}, {k[1]:.2f}, {k[2]:.2f}, {k[3]:.2f}]")
    return 0 if fit["wedge_free_ok"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
