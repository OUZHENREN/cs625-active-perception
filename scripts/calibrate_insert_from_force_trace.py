#!/usr/bin/env python3
"""Force-Guided Back-Calibration of Nominal Insertion Poses & Entry Angle.

Reads one or more low-resistance compliant insertion trajectories logged by
`scripts/real_roller_admittance_insert.py` (`runtime/calibration/compliant_insert_*.json`),
estimates systematic calibration offsets in:
  1. Entry / top-roller zone (depth 50–220 mm): optimal entry tilt angle & pre_insert X/Y shift;
  2. Bottom / seating zone (depth 420–455 mm): optimal insert & straighten X/Y/Z shift.

By default this script is READ-ONLY and prints a millimeter/degree comparison table against
`config/tasks/common.yaml`. Only when `--apply` is explicitly passed (and within sanity caps
<= 12 mm / <= 4 deg unless `--force`) does it back up `common.yaml` and apply the refined poses.
"""

from __future__ import annotations

import argparse
import json
import math
import pathlib
import shutil
import time
from typing import Any

import numpy as np
import yaml
from scipy.spatial.transform import Rotation as R

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
COMMON_YAML = REPO_ROOT / "config" / "tasks" / "common.yaml"
CALIB_DIR = REPO_ROOT / "runtime" / "calibration"


def analyze_compliant_traces(traces: list[dict[str, Any]]) -> dict[str, Any]:
    """Compute entry-zone and bottom-zone mean compliant offsets from compliant insert traces."""
    entry_x, entry_y, entry_ry, entry_rx, entry_rz = [], [], [], [], []
    bot_x, bot_y, bot_z, bot_rz = [], [], [], []

    for tr in traces:
        for s in tr.get("samples") or []:
            d = float(s.get("depth_mm", 0.0))
            st = str(s.get("state", ""))
            if 50.0 <= d <= 220.0 and st not in ("JAM_ABORT", "STRAIGHTEN", "SEATED"):
                entry_x.append(float(s.get("corr_x_mm", 0.0)))
                entry_y.append(float(s.get("corr_y_mm", 0.0)))
                entry_ry.append(float(s.get("corr_ry_deg", 0.0)))
                entry_rx.append(float(s.get("corr_rx_deg", 0.0)))
                entry_rz.append(float(s.get("corr_rz_deg", 0.0)))
            if d >= 420.0 or st in ("BOTTOM_CONTACT", "Y_RELIEF", "STRAIGHTEN", "SEATED"):
                bot_x.append(float(s.get("corr_x_mm", 0.0)))
                bot_y.append(float(s.get("corr_y_mm", 0.0)))
                bot_z.append(float(s.get("corr_z_mm", 0.0)))
                bot_rz.append(float(s.get("corr_rz_deg", 0.0)))

    def _med(arr: list[float]) -> float:
        return round(float(np.median(arr)), 3) if arr else 0.0

    entry_dx = _med(entry_x)
    entry_dy = _med(entry_y)
    entry_dry = _med(entry_ry)
    bot_dx = _med(bot_x) if bot_x else entry_dx
    bot_dy = _med(bot_y) if bot_y else entry_dy
    bot_dz = _med(bot_z)

    return {
        "traces_used": len(traces),
        "entry_samples": len(entry_x),
        "bottom_samples": len(bot_x),
        "entry_zone": {
            "delta_x_mm": entry_dx,
            "delta_y_mm": entry_dy,
            "delta_rx_deg": _med(entry_rx),
            "delta_ry_deg": entry_dry,
            "delta_rz_deg": _med(entry_rz),
            "recommended_entry_tilt_deg": round(-10.0 + entry_dry, 3),
        },
        "bottom_zone": {
            "delta_x_mm": bot_dx,
            "delta_y_mm": bot_dy,
            "delta_z_mm": bot_dz,
            "delta_rz_deg": _med(bot_rz),
        },
        "sanity_within_caps": bool(
            max(abs(entry_dx), abs(entry_dy), abs(bot_dx), abs(bot_dy), abs(bot_dz)) <= 12.0
            and abs(entry_dry) <= 4.0
        ),
    }


def propose_common_yaml_updates(common: dict[str, Any], analysis: dict[str, Any]) -> dict[str, Any]:
    """Produce proposed refined pre_insert / insert / straighten poses without mutating input."""
    ez = analysis["entry_zone"]
    bz = analysis["bottom_zone"]

    pre_old = [float(v) for v in common["pre_insert"]]
    ins_old = [float(v) for v in common["insert"]]
    str_old = [float(v) for v in common["straighten"]]
    pre_q_old = [float(v) for v in common["pre_insert_q"]]

    pre_new = [
        round(pre_old[0] + ez["delta_x_mm"] / 1000.0, 6),
        round(pre_old[1] + ez["delta_y_mm"] / 1000.0, 6),
        round(pre_old[2], 6),
    ]
    ins_new = [
        round(ins_old[0] + bz["delta_x_mm"] / 1000.0, 6),
        round(ins_old[1] + bz["delta_y_mm"] / 1000.0, 6),
        round(ins_old[2] + bz["delta_z_mm"] / 1000.0, 6),
    ]
    str_new = [
        round(str_old[0] + bz["delta_x_mm"] / 1000.0, 6),
        round(str_old[1] + bz["delta_y_mm"] / 1000.0, 6),
        round(str_old[2] + bz["delta_z_mm"] / 1000.0, 6),
    ]

    # Apply entry pitch refinement delta_ry around slot Y onto pre_insert_q / insert_q
    R_old = R.from_quat(pre_q_old).as_matrix()
    R_delta = R.from_euler("y", ez["delta_ry_deg"], degrees=True).as_matrix()
    q_new = [round(float(v), 6) for v in R.from_matrix(R_delta @ R_old).as_quat()]

    return {
        "pre_insert": {"old": pre_old, "new": pre_new, "delta_mm": [ez["delta_x_mm"], ez["delta_y_mm"], 0.0]},
        "insert": {"old": ins_old, "new": ins_new, "delta_mm": [bz["delta_x_mm"], bz["delta_y_mm"], bz["delta_z_mm"]]},
        "straighten": {"old": str_old, "new": str_new, "delta_mm": [bz["delta_x_mm"], bz["delta_y_mm"], bz["delta_z_mm"]]},
        "pre_insert_q": {"old": pre_q_old, "new": q_new, "delta_ry_deg": ez["delta_ry_deg"]},
        "recommended_entry_tilt_deg": ez["recommended_entry_tilt_deg"],
    }


DEFAULT_SPLINE_BINS_MM = (0.0, 80.0, 165.0, 200.0, 225.0, 250.0, 300.0, 350.0, 375.0, 400.0, 445.0)
def _eval_spline_xy_mm(knots: list[list[float]] | None, depth_mm: float) -> tuple[float, float]:
    """Evaluate active PCHIP nominal_spline_knots (dx_mm, dy_mm) at depth_mm (exact parity with force_control_core)."""
    if not knots or len(knots) < 2:
        return 0.0, 0.0
    from scipy.interpolate import PchipInterpolator
    arr = np.asarray(knots, dtype=float)
    order = np.argsort(arr[:, 0])
    arr = arr[order]
    d_clamped = float(np.clip(depth_mm, arr[0, 0], arr[-1, 0]))
    dx = float(PchipInterpolator(arr[:, 0], arr[:, 1])(d_clamped))
    dy = float(PchipInterpolator(arr[:, 0], arr[:, 2])(d_clamped))
    return dx, dy


def extract_spline_knots_from_traces(
    traces: list[dict[str, Any]],
    *,
    bins_mm: tuple[float, ...] = DEFAULT_SPLINE_BINS_MM,
    entry_tilt_deg: float = -9.5,
    max_force_n: float = 12.0,
    prior_spline_knots: list[list[float]] | None = None,
) -> dict[str, Any]:
    """Extract depth-binned minimum-friction total (depth_mm, dx_mm, dy_mm, tilt_deg) C2 spline knots in slot_frame.

    Adds each trace's active nominal_spline_knots (nom_spline(d) + corr_xyz(d)) so repeated calibrations
    NEVER drop previously learned feedforward, and weights low-resistance samples via exp(-0.25*(|F| + 3|M|)).
    """
    knots: list[list[float]] = []
    bin_stats: list[dict[str, Any]] = []
    for d_bin in bins_mm:
        if d_bin <= 0.1:
            knots.append([0.0, 0.0, 0.0, round(float(entry_tilt_deg), 2)])
            bin_stats.append({"depth_mm": 0.0, "traces": len(traces), "spread_x_mm": 0.0, "source": "anchored_pre_insert"})
            continue
        xs, ys, ts, tws = [], [], [], []
        for tr in traces:
            label_s = str(tr.get("label") or "")
            tr_knots = tr.get("active_spline_knots")
            if tr_knots is None and ("spline=" in label_s) and prior_spline_knots:
                tr_knots = prior_spline_knots
            near = []
            for s in tr.get("samples") or []:
                st = str(s.get("state", ""))
                if st in ("JAM_ABORT", "STRAIGHTEN", "SEATED"):
                    continue
                d = float(s.get("depth_mm", 0.0))
                if abs(d - d_bin) > 10.0:
                    continue
                ef = s.get("ext_f_n") or [0.0, 0.0, 0.0]
                f_n = float(np.linalg.norm(ef))
                if f_n > max_force_n:
                    continue
                em = s.get("ext_m_nm") or [0.0, 0.0, 0.0]
                cost = f_n + 3.0 * float(np.linalg.norm(em))
                nom_x, nom_y = _eval_spline_xy_mm(tr_knots, d)
                dx_tot = nom_x + float(s.get("corr_x_mm", 0.0))
                dy_tot = nom_y + float(s.get("corr_y_mm", 0.0))
                near.append((dx_tot, dy_tot, float(s.get("tilt_deg", entry_tilt_deg)), cost))
            if near:
                arr = np.asarray(near, dtype=float)
                w = np.exp(-0.25 * arr[:, 3])
                w /= max(float(np.sum(w)), 1e-12)
                xs.append(float(np.sum(w * arr[:, 0])))
                ys.append(float(np.sum(w * arr[:, 1])))
                ts.append(float(np.sum(w * arr[:, 2])))
                tws.append(1.0 / (1.0 + float(np.mean(arr[:, 3]))))
        if xs:
            w_t = np.asarray(tws, dtype=float)
            w_t /= max(float(np.sum(w_t)), 1e-12)
            mx = round(float(np.sum(w_t * np.asarray(xs))), 2)
            my = round(float(np.sum(w_t * np.asarray(ys))), 2)
            mt = round(float(np.clip(np.sum(w_t * np.asarray(ts)), -13.5, -8.5)), 2)
            if d_bin <= 85.0:
                mx = round(float(np.clip(mx, -0.5, 0.5)), 2)
                my = round(float(np.clip(my, -0.5, 0.5)), 2)
            sp = round(float(max(xs) - min(xs)), 2) if len(xs) > 1 else 0.0
            knots.append([round(float(d_bin), 1), mx, my, mt])
            bin_stats.append({"depth_mm": d_bin, "traces": len(xs), "spread_x_mm": sp, "source": "measured"})
        else:
            # Smooth bottom-pocket blend when traces did not yet reach 445 mm
            prev = knots[-1] if knots else [0.0, 0.0, 0.0, entry_tilt_deg]
            if d_bin >= 440.0:
                knots.append([round(float(d_bin), 1), 0.0, round(prev[2] * 0.5, 2), round(max(-11.5, prev[3]), 2)])
            else:
                knots.append([round(float(d_bin), 1), prev[1], prev[2], prev[3]])
            bin_stats.append({"depth_mm": d_bin, "traces": 0, "spread_x_mm": 0.0, "source": "cad_pocket_blend"})

    max_dx = max(abs(k[1]) for k in knots) if knots else 0.0
    max_dy = max(abs(k[2]) for k in knots) if knots else 0.0
    return {
        "knots": knots,
        "bin_stats": bin_stats,
        "sanity_within_caps": bool(max_dx <= 10.0 and max_dy <= 6.0),
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Back-calibrate nominal insertion poses & C2 spline from compliant force traces.")
    ap.add_argument("traces", nargs="*", help="Compliant insert JSON file(s); defaults to latest in runtime/calibration/")
    ap.add_argument("--common", default=str(COMMON_YAML))
    ap.add_argument("--update-spline", action="store_true", help="Extract slot_frame C2 nominal_spline_knots from low-resistance traces")
    ap.add_argument("--apply", action="store_true", help="Back up common.yaml and write refined poses or spline knots")
    ap.add_argument("--force", action="store_true", help="Allow applying deltas > 12 mm / 4 deg")
    ap.add_argument("--json", action="store_true")
    args = ap.parse_args(argv)

    paths = [pathlib.Path(p) for p in args.traces]
    if not paths:
        if CALIB_DIR.is_dir():
            cands = sorted(CALIB_DIR.glob("compliant_insert_*.json"), key=lambda p: p.stat().st_mtime, reverse=True)
            paths = cands[:4]
    if not paths:
        print("未找到柔顺插装轨迹文件（runtime/calibration/compliant_insert_*.json）")
        return 2

    traces = [json.loads(p.read_text(encoding="utf-8")) for p in paths if p.is_file()]
    common_p = pathlib.Path(args.common)
    common = yaml.safe_load(common_p.read_text(encoding="utf-8")) or {}

    if args.update_spline:
        entry_tilt = float((common.get("insert_admittance") or {}).get("entry_tilt_deg", -9.5))
        prior_knots = (common.get("insert_admittance") or {}).get("nominal_spline_knots") or []
        sp = extract_spline_knots_from_traces(
            traces,
            entry_tilt_deg=entry_tilt,
            prior_spline_knots=prior_knots if isinstance(prior_knots, list) else None,
        )
        if args.json:
            print(json.dumps(sp, ensure_ascii=False, indent=2))
        else:
            print(f"=== 非线性 C2 标称样条提取（{len(traces)} 条轨迹，锚定 pre_insert tilt={entry_tilt:.1f}°）===")
            for k, st in zip(sp["knots"], sp["bin_stats"]):
                print(f"  d={k[0]:5.1f} mm: dx={k[1]:+6.2f} mm, dy={k[2]:+5.2f} mm, tilt={k[3]:+6.2f}° "
                      f"(n={st['traces']}, spread_x={st['spread_x_mm']:.2f} mm, {st['source']})")
            print(f"  安全幅值校核: {'PASS' if sp['sanity_within_caps'] else 'EXCEEDS_CAP'}")
        if args.apply:
            if not sp["sanity_within_caps"] and not args.force:
                print("REFUSED: 样条节点偏移超安全上限（dx<=10mm, dy<=6mm），请复核或加 --force")
                return 3
            CALIB_DIR.mkdir(parents=True, exist_ok=True)
            bak = CALIB_DIR / f"common_backup_{time.strftime('%Y%m%d_%H%M%S')}.yaml"
            shutil.copy2(common_p, bak)
            common.setdefault("insert_admittance", {})["nominal_spline_knots"] = sp["knots"]
            common_p.write_text(yaml.safe_dump(common, sort_keys=False, allow_unicode=True), encoding="utf-8")
            print(f"已备份至 {bak} 并更新 insert_admittance.nominal_spline_knots")
        return 0

    analysis = analyze_compliant_traces(traces)
    diff = propose_common_yaml_updates(common, analysis)

    if args.json:
        print(json.dumps({"analysis": analysis, "diff": diff}, ensure_ascii=False, indent=2))
    else:
        print(f"=== 力控轨迹反向标定分析（{analysis['traces_used']} 条轨迹，"
              f"入口段 {analysis['entry_samples']} 帧 / 槽底段 {analysis['bottom_samples']} 帧）===")
        print(f"  推荐最优入口倾角 : {diff['recommended_entry_tilt_deg']:+.2f}° "
              f"（相对 -10.0° 修正 {analysis['entry_zone']['delta_ry_deg']:+.2f}°）")
        for key in ("pre_insert", "insert", "straighten"):
            it = diff[key]
            print(f"  {key:12s} : {it['old']} -> {it['new']}  (Δ={it['delta_mm']} mm)")
        print(f"  安全幅值校核     : {'PASS' if analysis['sanity_within_caps'] else 'EXCEEDS_CAP (>12mm or >4deg)'}")

    if args.apply:
        if not analysis["sanity_within_caps"] and not args.force:
            print("REFUSED: 推荐偏移超出安全幅值上限（12 mm / 4°），请复核轨迹或加 --force")
            return 3
        CALIB_DIR.mkdir(parents=True, exist_ok=True)
        bak = CALIB_DIR / f"common_backup_{time.strftime('%Y%m%d_%H%M%S')}.yaml"
        shutil.copy2(common_p, bak)
        common["pre_insert"] = diff["pre_insert"]["new"]
        common["insert"] = diff["insert"]["new"]
        common["straighten"] = diff["straighten"]["new"]
        common["pre_insert_q"] = diff["pre_insert_q"]["new"]
        common["insert_q"] = diff["pre_insert_q"]["new"]
        common_p.write_text(yaml.safe_dump(common, sort_keys=False, allow_unicode=True), encoding="utf-8")
        print(f"已备份原配置至 {bak} 并更新 {common_p}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
