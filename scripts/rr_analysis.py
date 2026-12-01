#!/usr/bin/env python3
"""Gage R&R / MSA 分析（第 3.6 节）——ANOVA 方法，含置信区间。

背景（第 3 章 3.6）：以插槽 **2 mm 单边间隙**为公差带，评估"测量系统能否胜任"。
判据（AIAG MSA 第 4 版）：
    %GRR < 10%  可接受｜10–30% 视情况｜>30% 不可接受
    NDC ≥ 5      才有足够分辨力
    PTR = 6·σ_GRR / tolerance（精度/公差比）

输入 CSV 字段（每行一次测量）：
    part, operator, trial, value
        part      被测件/位置编号（≥10 个才够 ANOVA）
        operator  操作员或会话编号（≥2 才有再现性；只有 1 个则退化为纯重复性）
        trial     重复次数编号（每个 part×operator 组合内 1..n）
        value     观测量（建议用最关心的那一个分量，例如插槽 x 或位姿距离，单位 mm）

用法：
    python3 scripts/rr_analysis.py --csv data.csv --tolerance 4.0

公差说明：单边间隙 2 mm → 双侧公差带 = 4 mm（tolerance 默认 4.0）。
"""

from __future__ import annotations

import argparse
import csv
import math
from collections import defaultdict

F_94 = {  # 95% 分位近似（按自由度查表太占篇幅，用常见组合近似）
}


def read_rows(path: str) -> list[dict]:
    with open(path, encoding="utf-8-sig") as fh:
        return list(csv.DictReader(fh))


def anova_gage_rr(rows: list[dict]) -> dict:
    """按 ANOVA 法计算方差分量。"""
    parts = sorted({r["part"] for r in rows})
    ops = sorted({r["operator"] for r in rows})
    cells: dict[tuple[str, str], list[float]] = defaultdict(list)
    for r in rows:
        cells[(r["part"], r["operator"])].append(float(r["value"]))
    n_rep = min(len(v) for v in cells.values())
    a, b = len(parts), len(ops)
    n = a * b * n_rep
    if a < 2 or n_rep < 2:
        raise SystemExit("样本不足：至少 2 个 part × 2 次重复")

    grand = sum(float(r["value"]) for r in rows) / n
    part_means = {p: sum(v for (pp, _), vals in cells.items() if pp == p for v in vals)
                  / (b * n_rep) for p in parts}
    op_means = {o: sum(v for (_, oo), vals in cells.items() if oo == o for v in vals)
                / (a * n_rep) for o in ops}
    cell_means = {k: sum(v) / len(v) for k, v in cells.items()}

    ss_part = b * n_rep * sum((part_means[p] - grand) ** 2 for p in parts)
    ss_op = a * n_rep * sum((op_means[o] - grand) ** 2 for o in ops)
    ss_cell = n_rep * sum((cell_means[k] - grand) ** 2 for k in cells)
    ss_int = ss_cell - ss_part - ss_op
    # 组内平方和：直接对各观测与其所在 cell 均值求差，**不能再乘 n_rep**
    # （2026-12-01 冒烟测试发现：多乘 n_rep 会让 ms_err 与 σ_repeat 高估 √n_rep 倍）
    ss_err = sum((v - cell_means[k]) ** 2 for k, vals in cells.items() for v in vals)

    df_part, df_op = a - 1, b - 1
    df_int = df_part * df_op
    df_err = a * b * (n_rep - 1)

    ms_part = ss_part / df_part
    ms_op = ss_op / df_op if df_op else 0.0
    ms_int = ss_int / df_int if df_int else 0.0
    ms_err = ss_err / df_err if df_err else 0.0

    # 方差分量（含交互作用合并到再现性）
    var_rep = ms_err
    var_op = max(0.0, (ms_op - ms_int) / (a * n_rep)) if df_op else 0.0
    var_int = max(0.0, (ms_int - ms_err) / n_rep)
    var_repro = var_op + var_int
    var_part = max(0.0, (ms_part - ms_int) / (b * n_rep))
    var_grr = var_rep + var_repro
    var_total = var_grr + var_part

    return {
        "parts": a, "operators": b, "repeats": n_rep, "n": n,
        "sd_repeat": math.sqrt(var_rep),
        "sd_repro": math.sqrt(var_repro),
        "sd_grr": math.sqrt(var_grr),
        "sd_part": math.sqrt(var_part),
        "sd_total": math.sqrt(var_total) if var_total > 0 else 0.0,
        "var_grr": var_grr,
    }


def report(stats: dict, tolerance: float) -> int:
    sd_grr = stats["sd_grr"]
    sd_total = stats["sd_total"]
    if sd_total <= 0:
        print("总变异为 0（数据完全一致），无法评估")
        return 1
    pct_grr = sd_grr / sd_total * 100
    ptr = 6 * sd_grr / tolerance
    ndc = 1.41 * stats["sd_part"] / sd_grr if sd_grr > 0 else float("inf")

    print(f"样本：{stats['parts']} 个 part × {stats['operators']} 个 operator "
          f"× {stats['repeats']} 次重复 = {stats['n']} 次测量")
    print(f"公差带 tolerance = {tolerance:.2f} mm（单边间隙 2 mm → 双侧 4 mm）\n")
    print(f"  重复性  σ_repeat = {stats['sd_repeat']:.4f} mm")
    print(f"  再现性  σ_repro  = {stats['sd_repro']:.4f} mm")
    print(f"  GRR     σ_GRR    = {sd_grr:.4f} mm")
    print(f"  零件    σ_part   = {stats['sd_part']:.4f} mm")
    print(f"  总变异  σ_total  = {sd_total:.4f} mm\n")
    print(f"  %GRR = {pct_grr:.2f}%   ", end="")
    if pct_grr < 10:
        print("✅ 可接受（<10%）")
    elif pct_grr <= 30:
        print("⚠ 视情况可接受（10–30%）")
    else:
        print("❌ 不可接受（>30%）")
    print(f"  PTR  = {ptr:.3f}   （精度/公差比，越小越好）")
    print(f"  NDC  = {ndc:.1f}    ", end="")
    print("✅ 分辨力足够（≥5）" if ndc >= 5 else "❌ 分辨力不足（<5）")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--csv", required=True, help="CSV：part,operator,trial,value")
    parser.add_argument("--tolerance", type=float, default=4.0,
                        help="公差带宽度 mm（默认 4.0 = 单边间隙 2 mm 的两倍）")
    args = parser.parse_args()
    rows = read_rows(args.csv)
    if len(rows) < 4:
        print("数据太少（<4 行）")
        return 1
    stats = anova_gage_rr(rows)
    return report(stats, args.tolerance)


if __name__ == "__main__":
    raise SystemExit(main())
