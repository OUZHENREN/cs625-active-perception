#!/usr/bin/env python3
"""站位标称 vs 站位+局部优化的对照分析（第 3.5 节）。

输入 CSV 字段（每行一次测量）：
    station, mode, repeat, coverage, repeatability_mm, duration_s, accepted
    可选列：rotation_deg, failure_mode

用法：
    python3 scripts/station_compare.py --csv runtime/ch3_station_compare.csv
输出：每站两种模式的通过率/覆盖率/平移与姿态重复性/耗时对比（仅对 accepted=True 统计）
      + 配对改善 + 失败模式帕累托表。
"""

from __future__ import annotations

import argparse
import csv
import math
import statistics
from collections import Counter, defaultdict


def _is_accepted(val: str | None) -> bool:
    return str(val or "").strip().lower() in ("true", "1", "yes", "ok", "pass")


def _parse_float(val: str | None) -> float | None:
    text = str(val or "").strip()
    if not text:
        return None
    try:
        num = float(text)
    except ValueError:
        return None
    return num if math.isfinite(num) else None


def _fmt(vals: list[float], fmt: str) -> str:
    return format(statistics.median(vals), fmt) if vals else "N/A"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--csv", required=True)
    args = parser.parse_args()

    with open(args.csv, encoding="utf-8-sig") as fh:
        rows = list(csv.DictReader(fh))
    if not rows:
        print("空文件")
        return 1

    grouped: dict[tuple[str, str], list[dict]] = defaultdict(list)
    for r in rows:
        grouped[(r["station"].strip(), r["mode"].strip())].append(r)

    stations = sorted({r["station"].strip() for r in rows})
    has_rot = "rotation_deg" in rows[0]
    header = (f"{'站位':16s} {'模式':10s} {'n':>3s} {'通过率':>7s} "
              f"{'覆盖率':>8s} {'平移mm':>8s} "
              + (f"{'姿态deg':>8s} " if has_rot else "")
              + f"{'耗时s':>7s}")
    print(header)
    for station in stations:
        for mode in ("nominal", "optimized"):
            sub = grouped.get((station, mode), [])
            if not sub:
                continue
            ok_rows = [r for r in sub if _is_accepted(r.get("accepted"))]
            cov = [v for v in (_parse_float(r.get("coverage")) for r in ok_rows) if v is not None]
            rep = [v for v in (_parse_float(r.get("repeatability_mm")) for r in ok_rows) if v is not None]
            rot = [v for v in (_parse_float(r.get("rotation_deg")) for r in ok_rows) if v is not None]
            dur = [v for v in (_parse_float(r.get("duration_s")) for r in ok_rows) if v is not None]
            line = (f"{station:16s} {mode:10s} {len(sub):3d} {len(ok_rows)/len(sub)*100:6.0f}% "
                    f"{_fmt(cov, '8.4f'):>8s} {_fmt(rep, '8.3f'):>8s} ")
            if has_rot:
                line += f"{_fmt(rot, '8.3f'):>8s} "
            line += f"{_fmt(dur, '7.1f'):>7s}"
            print(line)
        print()

    print("配对比较（同站位 optimized vs nominal，仅统计通过项）：")
    for station in stations:
        nom = [r for r in grouped.get((station, "nominal"), []) if _is_accepted(r.get("accepted"))]
        opt = [r for r in grouped.get((station, "optimized"), []) if _is_accepted(r.get("accepted"))]
        if not nom or not opt:
            print(f"  {station:16s} 缺少可配对通过样本（nominal={len(nom)}, optimized={len(opt)}）")
            continue
        cov_n = [v for v in (_parse_float(r.get("coverage")) for r in nom) if v is not None]
        cov_o = [v for v in (_parse_float(r.get("coverage")) for r in opt) if v is not None]
        rep_n = [v for v in (_parse_float(r.get("repeatability_mm")) for r in nom) if v is not None]
        rep_o = [v for v in (_parse_float(r.get("repeatability_mm")) for r in opt) if v is not None]
        print(f"  {station:16s} 覆盖率 {_fmt(cov_n, '.4f')}→{_fmt(cov_o, '.4f')}"
              f"｜平移重复性 {_fmt(rep_n, '.3f')}→{_fmt(rep_o, '.3f')} mm")

    # 失败模式帕累托统计
    failures = [r for r in rows if not _is_accepted(r.get("accepted"))]
    print(f"\n失败统计：{len(failures)}/{len(rows)} ({len(failures)/len(rows)*100:.1f}%)")
    if failures:
        counts = Counter(
            (r.get("failure_mode") or "未标注原因").strip() or "未标注原因"
            for r in failures
        )
        for reason, cnt in counts.most_common():
            print(f"  {cnt:3d}× ({cnt/len(failures)*100:5.1f}%)  {reason}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
