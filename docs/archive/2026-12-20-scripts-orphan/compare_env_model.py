#!/usr/bin/env python3
"""对比两次环境模型（含台面高度 / 插槽位姿 / 工件位姿），给出是否需要更新场景的结论。

用法：
    python3 scripts/compare_env_model.py                     # 基线 vs 最新
    python3 scripts/compare_env_model.py --baseline A.json --latest B.json
    python3 scripts/compare_env_model.py --record            # 把当前 latest 记为基线

判据（沿用仓库既有口径）：
  · 台面 top_z：|Δ| ≤ 20 mm 视为一致（config 的 warn_threshold_m）
  · 插槽：|Δxyz| ≤ 10 mm 且 |Δ角度| ≤ 2°（check_slot_reference 的 REFUSE 线）
  · 工件：|Δxyz| ≤ 40 mm 且 ≤ 15°（measure_object 的先验容差）
"""
from __future__ import annotations
import argparse, json, math, pathlib, shutil

ROOT = pathlib.Path(__file__).resolve().parents[1]
LATEST = ROOT / "runtime/environment/latest/model.json"
BASELINE = ROOT / "runtime/environment/baseline.json"
TABLE_TOL_MM, SLOT_TOL_MM, SLOT_TOL_DEG, WP_TOL_MM, WP_TOL_DEG = 20.0, 10.0, 2.0, 40.0, 15.0


def _load(p: pathlib.Path) -> dict:
    return json.loads(pathlib.Path(p).read_text(encoding="utf-8"))


def _quat_deg(a, b) -> float:
    import numpy as np
    from scipy.spatial.transform import Rotation as R
    return float((R.from_quat(a) * R.from_quat(b).inv()).magnitude() * 180.0 / math.pi)


def compare(base: dict, new: dict) -> int:
    import numpy as np
    problems: list[str] = []
    print(f"基线: {base.get('created_at')}  点数 {base.get('valid_points')}")
    print(f"最新: {new.get('created_at')}  点数 {new.get('valid_points')}\n")

    print(f"{'项':<22}{'基线':>14}{'最新':>14}{'差':>12}  结论")
    for name in ("workpiece_table", "slot_table"):
        b = (base.get("tables") or {}).get(name) or {}
        n = (new.get("tables") or {}).get(name) or {}
        bz, nz = b.get("z"), n.get("z")
        if bz is None or nz is None:
            print(f"{name:<22}{'—':>14}{'—':>14}{'—':>12}  缺数据"); problems.append(f"{name} 缺数据"); continue
        d = (nz - bz) * 1000.0
        ok = abs(d) <= TABLE_TOL_MM
        print(f"{name:<22}{bz:>14.4f}{nz:>14.4f}{d:>9.1f} mm  {'一致' if ok else '★需更新场景'}")
        if not ok:
            problems.append(f"{name} 高度差 {d:.1f} mm")

    bs, ns = base.get("slot") or {}, new.get("slot") or {}
    if bs.get("xyz") and ns.get("xyz"):
        d = (np.asarray(ns["xyz"]) - np.asarray(bs["xyz"])) * 1000.0
        deg = _quat_deg(ns["quat"], bs["quat"]) if bs.get("quat") and ns.get("quat") else 0.0
        ok = float(np.linalg.norm(d)) <= SLOT_TOL_MM and deg <= SLOT_TOL_DEG
        print(f"{'slot 位移':<22}{'':>14}{'':>14}{np.linalg.norm(d):>9.1f} mm  "
              f"角度 {deg:.2f}°  {'一致' if ok else '★插槽被移动'}")
        if not ok:
            problems.append(f"插槽位移 {np.linalg.norm(d):.1f} mm / {deg:.2f}°")

    bw, nw = base.get("workpiece") or {}, new.get("workpiece") or {}
    if bw.get("xyz") and nw.get("xyz"):
        d = (np.asarray(nw["xyz"]) - np.asarray(bw["xyz"])) * 1000.0
        deg = _quat_deg(nw["quat"], bw["quat"]) if bw.get("quat") and nw.get("quat") else 0.0
        ok = float(np.linalg.norm(d)) <= WP_TOL_MM and deg <= WP_TOL_DEG
        print(f"{'工件 位移':<22}{'':>14}{'':>14}{np.linalg.norm(d):>9.1f} mm  "
              f"角度 {deg:.2f}°  {'一致' if ok else '工件已移动（属任务变量，按最新为准）'}")

    print()
    if problems:
        print("结论：★需要重新生成场景/world（build_sim_world.py），原因：")
        for p in problems:
            print("  -", p)
        return 1
    print("结论：与基线一致，场景不需要重建（按现有 config 继续即可）。")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--baseline", default=str(BASELINE))
    ap.add_argument("--latest", default=str(LATEST))
    ap.add_argument("--record", action="store_true", help="把当前 latest 记为基线")
    a = ap.parse_args()
    if a.record:
        src = pathlib.Path(a.latest)
        if not src.is_file():
            print(f"没有 {src}"); return 2
        BASELINE.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(src, BASELINE)
        print(f"已记录基线：{BASELINE} ← {src}（{_load(src).get('created_at')}）")
        return 0
    for p in (a.baseline, a.latest):
        if not pathlib.Path(p).is_file():
            print(f"缺文件: {p}"); return 2
    return compare(_load(pathlib.Path(a.baseline)), _load(pathlib.Path(a.latest)))


if __name__ == "__main__":
    raise SystemExit(main())
