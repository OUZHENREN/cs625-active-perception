#!/usr/bin/env python3
"""站位标称 vs 站位+局部优化的对照分析（第 3.5 节）。

输入 CSV 字段（每行一次测量）：
    station, mode, repeat, coverage, repeatability_mm, duration_s, accepted
        station            站位名（如 "0@20261120"）
        mode               nominal（标称位姿）/ optimized（局部优化位姿）
        repeat             重复编号
        coverage           覆盖率 0–1
        repeatability_mm   同会话重复性（mm）
        duration_s         该次测量耗时
        accepted           True/False（规划或测量是否成功）

用法：
    python3 scripts/station_compare.py --csv ch3_station_compare.csv
输出：每站两种模式的覆盖率/重复性/耗时对比 + 失败模式统计。
"""

from __future__ import annotations

import argparse
import csv
import statistics
from collections import defaultdict


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--csv", required=True)
    args = parser.parse_args()

    with open(args.csv, encoding="utf-8-sig") as fh:
        rows = list(csv.DictReader(fh))
    if not rows:
        print("空文件"); return 1

    grouped: dict[tuple[str, str], list[dict]] = defaultdict(list)
    for r in rows:
        grouped[(r["station"], r["mode"])].append(r)

    stations = sorted({r["station"] for r in rows})
    print(f"{'站位':16s} {'模式':10s} {'n':>3s} {'成功率':>7s} "
          f"{'覆盖率':>8s} {'重复性mm':>9s} {'耗时s':>7s}")
    for station in stations:
        for mode in ("nominal", "optimized"):
            sub = grouped.get((station, mode), [])
            if not sub:
                continue
            ok = sum(1 for r in sub if str(r["accepted"]).lower() in ("true", "1", "yes"))
            cov = [float(r["coverage"]) for r in sub if r["coverage"]]
            rep = [float(r["repeatability_mm"]) for r in sub if r["repeatability_mm"]]
            dur = [float(r["duration_s"]) for r in sub if r["duration_s"]]
            print(f"{station:16s} {mode:10s} {len(sub):3d} {ok/len(sub)*100:6.0f}% "
                  f"{statistics.median(cov) if cov else 0:8.4f} "
                  f"{statistics.median(rep) if rep else 0:9.3f} "
                  f"{statistics.median(dur) if dur else 0:7.1f}")
        print()

    # 成对改善统计
    print("配对比较（同站位 optimized − nominal）：")
    for station in stations:
        nom = grouped.get((station, "nominal"), [])
        opt = grouped.get((station, "optimized"), [])
        if not nom or not opt:
            continue
        cov_n = statistics.median([float(r["coverage"]) for r in nom if r["coverage"]] or [0])
        cov_o = statistics.median([float(r["coverage"]) for r in opt if r["coverage"]] or [0])
        rep_n = statistics.median([float(r["repeatability_mm"]) for r in nom if r["repeatability_mm"]] or [0])
        rep_o = statistics.median([float(r["repeatability_mm"]) for r in opt if r["repeatability_mm"]] or [0])
        print(f"  {station:16s} 覆盖率 {cov_n:.4f}→{cov_o:.4f}"
              f"｜重复性 {rep_n:.3f}→{rep_o:.3f} mm")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
