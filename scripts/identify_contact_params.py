#!/usr/bin/env python3
"""接触参数辨识（L1，2026-12-18）：刚度 / 摩擦平台 / 延迟。

为什么要它：力控阈值表（`config/tasks/common.yaml:force_control`）里的数字必须有实测依据，
否则就是凭感觉。这里给出**可复用的辨识器**，输入是"深度 vs 轴向力"的记录，
输出接触刚度、摩擦平台力、以及是否已进入平台段；延迟用 `analyze_ft_latency.py`。

判读要点（对应手册 §23④）：
  · 弹性段：F_z 随深度线性上升 → 斜率就是接触刚度 k（N/mm）；
  · 平台段：F_z 不再随深度上涨 → 说明在"滑行"，平台高度 ≈ 侧壁摩擦；
  · 两者之比决定"直插会不会堵转"：k 大 + 平台高 = 必须边转边插。

用法：
    python3 scripts/identify_contact_params.py --selftest        # 用已知真值验证辨识器
    python3 scripts/identify_contact_params.py --csv rec.csv     # 列：depth_mm,fz_n
"""
from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path


def fit_stiffness(depths_mm: list[float], forces_n: list[float],
                  contact_n: float = 3.0, max_force_n: float | None = None) -> dict:
    """在**弹性段**上最小二乘拟合 F = k·d + b，返回 k(N/mm)、b、R²、点数。

    两个边界都必要：
      · 只取 F ≥ contact_n —— 接触前的零力段是自由行程，会把斜率压平；
      · 只取 F ≤ max_force_n —— 平台段（摩擦力饱和）斜率为 0，会把 k 拉低
        （第一版没加上界，97 N/mm 被拟合成 0.61 N/mm，R²=0.10）。
    """
    upper = float("inf") if max_force_n is None else float(max_force_n)
    pairs = [(float(d), float(f)) for d, f in zip(depths_mm, forces_n)
             if contact_n <= float(f) <= upper]
    if len(pairs) < 3:
        return {"k_n_per_mm": None, "b_n": None, "r2": None, "n": len(pairs)}
    n = len(pairs)
    mean_d = sum(p[0] for p in pairs) / n
    mean_f = sum(p[1] for p in pairs) / n
    sxx = sum((p[0] - mean_d) ** 2 for p in pairs)
    if sxx <= 1e-12:
        return {"k_n_per_mm": None, "b_n": None, "r2": None, "n": n}
    sxy = sum((p[0] - mean_d) * (p[1] - mean_f) for p in pairs)
    k = sxy / sxx
    b = mean_f - k * mean_d
    ss_tot = sum((p[1] - mean_f) ** 2 for p in pairs)
    ss_res = sum((p[1] - (k * p[0] + b)) ** 2 for p in pairs)
    r2 = None if ss_tot <= 1e-12 else 1.0 - ss_res / ss_tot
    return {"k_n_per_mm": k, "b_n": b, "r2": r2, "n": n}


def plateau_force(forces_n: list[float], tail_ratio: float = 0.3) -> float | None:
    """取记录尾段的中位数作为平台力（摩擦量级）。点太少返回 None。"""
    values = [float(v) for v in forces_n]
    if len(values) < 10:
        return None
    tail = values[max(0, int(len(values) * (1.0 - tail_ratio))):]
    tail = sorted(tail)
    mid = len(tail) // 2
    return tail[mid] if len(tail) % 2 else 0.5 * (tail[mid - 1] + tail[mid])


def regime(forces_n: list[float], depths_mm: list[float],
           slope_threshold: float = 20.0) -> str:
    """后 30% 的 dF/dz 低于阈值 → 已平台化；否则仍在弹性段。"""
    values = [float(v) for v in forces_n]
    depths = [float(v) for v in depths_mm]
    if len(values) < 10:
        return "insufficient"
    start = int(len(values) * 0.7)
    d0, d1 = depths[start], depths[-1]
    f0, f1 = values[start], values[-1]
    if abs(d1 - d0) < 1e-9:
        return "insufficient"
    slope = (f1 - f0) / (d1 - d0)
    return "plateau" if abs(slope) <= slope_threshold else "elastic"


def selftest() -> int:
    """合成已知真值：先弹性（k=97 N/mm）后平台（12 N），检查能否复原。"""
    print("[selftest] 合成 k=97 N/mm、平台 12 N、接触阈值 3 N")
    depths, forces = [], []
    for i in range(400):
        depth = i * 0.005          # 每步 5 µm，总 2 mm
        force = min(97.0 * depth, 12.0)
        depths.append(depth)
        forces.append(force)
    plate = plateau_force(forces)
    # 用平台的 80% 当弹性段上界：平台点斜率≈0，混进去会把刚度拉低
    fit = fit_stiffness(depths, forces, contact_n=3.0,
                        max_force_n=None if plate is None else 0.8 * plate)
    state = regime(forces, depths)
    print(f"  拟合 k = {fit['k_n_per_mm']:.2f} N/mm（真值 97）  R²={fit['r2']:.4f}  点数 {fit['n']}")
    print(f"  平台力 {plate:.2f} N（真值 12）  末段判定 {state}")
    ok = (fit["k_n_per_mm"] is not None and abs(fit["k_n_per_mm"] - 97.0) < 5.0
          and plate is not None and abs(plate - 12.0) < 0.5 and state == "plateau")
    print("[selftest]", "PASS" if ok else "FAIL")
    return 0 if ok else 1


def load_csv(path: Path) -> tuple[list[float], list[float]]:
    with path.open(newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        fields = {name.lower(): name for name in (reader.fieldnames or [])}
        need = ["depth_mm", "fz_n"]
        missing = [n for n in need if n not in fields]
        if missing:
            raise SystemExit(f"CSV 缺少列 {missing}；现有 {list(fields)}")
        depths, forces = [], []
        for row in reader:
            try:
                depths.append(float(row[fields["depth_mm"]]))
                forces.append(float(row[fields["fz_n"]]))
            except (TypeError, ValueError):
                continue
    return depths, forces


def main() -> int:
    parser = argparse.ArgumentParser(description="接触参数辨识（刚度/摩擦平台）")
    parser.add_argument("--selftest", action="store_true")
    parser.add_argument("--csv", metavar="PATH")
    parser.add_argument("--contact-n", type=float, default=3.0)
    args = parser.parse_args()
    if args.selftest or not args.csv:
        return selftest()
    depths, forces = load_csv(Path(args.csv))
    plate = plateau_force(forces)
    fit = fit_stiffness(depths, forces, args.contact_n,
                        max_force_n=None if plate is None else 0.8 * plate)
    state = regime(forces, depths)
    print(f"点数 {len(depths)}｜k = {fit['k_n_per_mm']} N/mm｜截距 {fit['b_n']}"
          f"｜R² = {fit['r2']}｜拟合点 {fit['n']}")
    print(f"平台力 {plate} N｜末段判定 {state}")
    if fit["k_n_per_mm"] is None:
        print("判读：有效接触点不足 3 个，记录不可用（加大压入量或降低 contact-n）")
        return 2
    print("判读：k 越大、平台越高 → 越必须'边转边插'（手册 §23④）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
