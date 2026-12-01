#!/usr/bin/env python3
"""Gage R&R / MSA 分析（第 3.6 节）——遵循 AIAG MSA 第 4 版 ANOVA 与置信区间。

背景（第 3 章 3.6）：
    · Y 方向单边间隙约 2 mm → 双侧公差带 4.0 mm（默认 `--tolerance 4.0`）；
    · 窄间隙轴若单边约 1 mm，分析时须显式传 `--tolerance 2.0`。
    · 单操作员/单会话（b = 1）退化为单因素随机效应 ANOVA（仅评重复性，无法评再现性）；
    · 多操作员/多会话（b >= 2）按 AIAG MSA 第 4 版执行双因素 ANOVA，并以 α = 0.25
      检验交互项，不显著时自动池化交互项与误差项（Pooling）。

判据（AIAG MSA 第 4 版）：
    %GRR（%SV）与 %Tol（= PTR×100%）: <10% 可接受｜10–30% 视情况｜>30% 不可接受
    NDC = floor(1.41 · σ_part / σ_GRR) ≥ 5 才有足够分辨力
    注：视觉位姿对任意摆放的 10 个位置求 %SV 易受摆放跨度影响，论文应同时报告 %Tol (PTR)。

输入 CSV 字段（每行一次测量，须为均衡设计）：
    part, operator, trial, value

用法：
    python3 scripts/rr_analysis.py --csv data.csv --tolerance 4.0
"""

from __future__ import annotations

import argparse
import csv
import math
from collections import defaultdict

from scipy import stats as sp_stats


def read_rows(path: str) -> list[dict]:
    with open(path, encoding="utf-8-sig") as fh:
        return list(csv.DictReader(fh))


def _chi2_sd_ci(ms: float, df: int, alpha: float = 0.05) -> tuple[float, float]:
    """方差估计 ms（自由度 df）对应标准差的精确 (1-alpha) χ² 置信区间。"""
    if df <= 0 or ms <= 0:
        return 0.0, 0.0
    lo_var = df * ms / float(sp_stats.chi2.ppf(1.0 - alpha / 2.0, df))
    hi_var = df * ms / float(sp_stats.chi2.ppf(alpha / 2.0, df))
    return math.sqrt(max(0.0, lo_var)), math.sqrt(max(0.0, hi_var))


def _mls_linear_combo_ci(
    terms: list[tuple[float, float, int]],
    alpha: float = 0.05,
) -> tuple[float, float]:
    """Modified Large Sample (Burdick–Graybill) 线性方差组合 sum(c_i * MS_i) 的 (1-alpha) 置信区间。

    terms: [(c_i, ms_i, df_i), ...]，支持正系数与负系数。
    """
    est = sum(c * ms for c, ms, _ in terms)
    pos = [(c, ms, df) for c, ms, df in terms if c > 0 and df > 0]
    neg = [(-c, ms, df) for c, ms, df in terms if c < 0 and df > 0]

    g_pos = [(1.0 - 1.0 / float(sp_stats.f.ppf(1.0 - alpha / 2.0, df, 1e9))) for _, _, df in pos]
    h_pos = [(1.0 / float(sp_stats.f.ppf(alpha / 2.0, df, 1e9)) - 1.0) for _, _, df in pos]
    g_neg = [(1.0 - 1.0 / float(sp_stats.f.ppf(1.0 - alpha / 2.0, df, 1e9))) for _, _, df in neg]
    h_neg = [(1.0 / float(sp_stats.f.ppf(alpha / 2.0, df, 1e9)) - 1.0) for _, _, df in neg]

    vl = sum((g * c * ms) ** 2 for g, (c, ms, _) in zip(g_pos, pos))
    vl += sum((h * c * ms) ** 2 for h, (c, ms, _) in zip(h_neg, neg))
    vu = sum((h * c * ms) ** 2 for h, (c, ms, _) in zip(h_pos, pos))
    vu += sum((g * c * ms) ** 2 for g, (c, ms, _) in zip(g_neg, neg))

    for i, (ci, msi, dfi) in enumerate(pos):
        for j, (cj, msj, dfj) in enumerate(neg):
            f_hi = float(sp_stats.f.ppf(1.0 - alpha / 2.0, dfi, dfj))
            f_lo = float(sp_stats.f.ppf(alpha / 2.0, dfi, dfj))
            g_ij = ((f_hi - 1.0) ** 2 - (g_pos[i] * f_hi) ** 2 - h_neg[j] ** 2) / f_hi
            h_ij = ((1.0 - f_lo) ** 2 - (h_pos[i] * f_lo) ** 2 - g_neg[j] ** 2) / f_lo
            vl += g_ij * ci * cj * msi * msj
            vu += h_ij * ci * cj * msi * msj

    lo = max(0.0, est - math.sqrt(max(0.0, vl)))
    hi = max(0.0, est + math.sqrt(max(0.0, vu)))
    return lo, hi


def anova_gage_rr(rows: list[dict], pool_alpha: float = 0.25, alpha: float = 0.05) -> dict:
    """按 AIAG MSA 第 4 版 ANOVA 法计算方差分量与 95% 置信区间。"""
    parts = sorted({r["part"].strip() for r in rows})
    ops = sorted({r["operator"].strip() for r in rows})
    cells: dict[tuple[str, str], list[float]] = defaultdict(list)
    for r in rows:
        cells[(r["part"].strip(), r["operator"].strip())].append(float(r["value"]))

    a, b = len(parts), len(ops)
    if a < 2:
        raise SystemExit("样本不足：至少需要 2 个 part")

    # 均衡性硬检查：每个 (part, operator) 格必须存在且重复次数一致
    expected_cells = {(p, o) for p in parts for o in ops}
    missing_cells = sorted(expected_cells - set(cells.keys()))
    if missing_cells:
        raise SystemExit(f"非均衡设计：缺少 {len(missing_cells)} 个 (part, operator) 格，例如 {missing_cells[:3]}")
    counts = {len(v) for v in cells.values()}
    if len(counts) != 1:
        raise SystemExit(f"非均衡设计：各格重复次数不一致（{sorted(counts)}），ANOVA 要求每格重复次数相同")
    n_rep = next(iter(counts))
    if n_rep < 2:
        raise SystemExit("样本不足：每格至少需要 2 次重复")

    n = a * b * n_rep
    all_vals = [v for vals in cells.values() for v in vals]
    grand = sum(all_vals) / n
    part_means = {
        p: sum(v for o in ops for v in cells[(p, o)]) / (b * n_rep)
        for p in parts
    }
    op_means = {
        o: sum(v for p in parts for v in cells[(p, o)]) / (a * n_rep)
        for o in ops
    }
    cell_means = {k: sum(v) / n_rep for k, v in cells.items()}

    ss_part = b * n_rep * sum((part_means[p] - grand) ** 2 for p in parts)
    ss_op = a * n_rep * sum((op_means[o] - grand) ** 2 for o in ops)
    ss_cell = n_rep * sum((cell_means[k] - grand) ** 2 for k in cells)
    ss_int = max(0.0, ss_cell - ss_part - ss_op)
    ss_err = sum((v - cell_means[k]) ** 2 for k, vals in cells.items() for v in vals)

    df_part = a - 1
    df_op = b - 1
    df_int = df_part * df_op
    df_err = a * b * (n_rep - 1)

    ms_part = ss_part / df_part
    ms_err = ss_err / df_err

    pooled = False
    p_int: float | None = None

    if b == 1:
        # 单操作员/单会话：退化为单因素随机效应 ANOVA（无再现性估计）
        var_rep = ms_err
        var_op = 0.0
        var_int = 0.0
        var_repro = 0.0
        var_part = max(0.0, (ms_part - ms_err) / n_rep)
        var_grr = var_rep
        sd_grr_ci = _chi2_sd_ci(ms_err, df_err, alpha=alpha)
        # 精确 F 分布置信区间：ρ = σ_part² / σ_rep²
        if ms_err > 0:
            f_obs = ms_part / ms_err
            f_hi = float(sp_stats.f.ppf(1.0 - alpha / 2.0, df_part, df_err))
            f_lo = float(sp_stats.f.ppf(alpha / 2.0, df_part, df_err))
            rho_lo = max(0.0, (f_obs / f_hi - 1.0) / n_rep)
            rho_hi = max(0.0, (f_obs / f_lo - 1.0) / n_rep)
            pct_grr_ci = (100.0 / math.sqrt(1.0 + rho_hi), 100.0 / math.sqrt(1.0 + rho_lo))
        else:
            pct_grr_ci = (0.0, 0.0)
    else:
        ms_op = ss_op / df_op
        ms_int = ss_int / df_int
        f_int = ms_int / ms_err if ms_err > 0 else float("inf")
        p_int = float(sp_stats.f.sf(f_int, df_int, df_err)) if math.isfinite(f_int) else 0.0

        if p_int > pool_alpha:
            # AIAG MSA 第 4 版：交互不显著（p > 0.25）时池化交互项与误差项
            pooled = True
            df_pool = df_int + df_err
            ms_pool = (ss_int + ss_err) / df_pool
            var_rep = ms_pool
            var_int = 0.0
            var_op = max(0.0, (ms_op - ms_pool) / (a * n_rep))
            var_repro = var_op
            var_part = max(0.0, (ms_part - ms_pool) / (b * n_rep))
            var_grr = var_rep + var_repro
            # var_grr = (1/(a*n_rep)) * MS_op + (1 - 1/(a*n_rep)) * MS_pool
            grr_lo, grr_hi = _mls_linear_combo_ci(
                [(1.0 / (a * n_rep), ms_op, df_op),
                 (1.0 - 1.0 / (a * n_rep), ms_pool, df_pool)],
                alpha=alpha,
            )
            sd_grr_ci = (math.sqrt(grr_lo), math.sqrt(grr_hi))
            tot_lo, tot_hi = _mls_linear_combo_ci(
                [(1.0 / (b * n_rep), ms_part, df_part),
                 (1.0 / (a * n_rep), ms_op, df_op),
                 (1.0 - 1.0 / (a * n_rep) - 1.0 / (b * n_rep), ms_pool, df_pool)],
                alpha=alpha,
            )
        else:
            var_rep = ms_err
            var_int = max(0.0, (ms_int - ms_err) / n_rep)
            var_op = max(0.0, (ms_op - ms_int) / (a * n_rep))
            var_repro = var_op + var_int
            var_part = max(0.0, (ms_part - ms_int) / (b * n_rep))
            var_grr = var_rep + var_repro
            # var_grr = (1/(a*n_rep)) MS_op + ((a-1)/(a*n_rep)) MS_int + ((n_rep-1)/n_rep) MS_err
            grr_lo, grr_hi = _mls_linear_combo_ci(
                [(1.0 / (a * n_rep), ms_op, df_op),
                 ((a - 1.0) / (a * n_rep), ms_int, df_int),
                 ((n_rep - 1.0) / n_rep, ms_err, df_err)],
                alpha=alpha,
            )
            sd_grr_ci = (math.sqrt(grr_lo), math.sqrt(grr_hi))
            tot_lo, tot_hi = _mls_linear_combo_ci(
                [(1.0 / (b * n_rep), ms_part, df_part),
                 (1.0 / (a * n_rep), ms_op, df_op),
                 ((a * b - a - b) / (a * b * n_rep), ms_int, df_int),
                 ((n_rep - 1.0) / n_rep, ms_err, df_err)],
                alpha=alpha,
            )

        # 基于 var_part 与 var_grr 独立 MLS 界推算保守 %GRR 区间
        var_total_est = var_grr + var_part
        if var_total_est > 0:
            # 用 MLS 下界/上界构造 [sd_grr_lo / sd_tot_hi, sd_grr_hi / sd_tot_lo] 截断于 [0, 100]
            p_lo = (sd_grr_ci[0] / math.sqrt(tot_hi) * 100.0) if tot_hi > 0 else 0.0
            p_hi = (sd_grr_ci[1] / math.sqrt(tot_lo) * 100.0) if tot_lo > 0 else 100.0
            pct_grr_ci = (max(0.0, min(100.0, p_lo)), max(0.0, min(100.0, p_hi)))
        else:
            pct_grr_ci = (0.0, 0.0)

    var_total = var_grr + var_part
    return {
        "parts": a,
        "operators": b,
        "repeats": n_rep,
        "n": n,
        "pooled": pooled,
        "p_interaction": p_int,
        "sd_repeat": math.sqrt(var_rep),
        "sd_repro": None if b == 1 else math.sqrt(var_repro),
        "sd_grr": math.sqrt(var_grr),
        "sd_grr_ci95": sd_grr_ci,
        "sd_part": math.sqrt(var_part),
        "sd_total": math.sqrt(var_total) if var_total > 0 else 0.0,
        "var_grr": var_grr,
        "pct_grr_ci95": pct_grr_ci,
    }


def _verdict(pct: float) -> str:
    if pct < 10.0:
        return "✅ 可接受（<10%）"
    if pct <= 30.0:
        return "⚠ 视情况可接受（10–30%）"
    return "❌ 不可接受（>30%）"


def report(stats: dict, tolerance: float) -> int:
    sd_grr = stats["sd_grr"]
    sd_total = stats["sd_total"]
    if sd_total <= 0:
        print("总变异为 0（数据完全一致），无法评估")
        return 1
    pct_grr = sd_grr / sd_total * 100.0
    ptr = 6.0 * sd_grr / tolerance
    pct_tol = ptr * 100.0
    grr_lo, grr_hi = stats["sd_grr_ci95"]
    ptr_lo, ptr_hi = 6.0 * grr_lo / tolerance, 6.0 * grr_hi / tolerance
    pct_lo, pct_hi = stats["pct_grr_ci95"]
    ndc_raw = 1.41 * stats["sd_part"] / sd_grr if sd_grr > 0 else float("inf")
    ndc_int = int(math.floor(ndc_raw)) if math.isfinite(ndc_raw) else 9999

    model_desc = (
        "单因素 ANOVA（单操作员/单会话，仅评重复性）"
        if stats["operators"] == 1
        else f"双因素 ANOVA（交互项 p={stats['p_interaction']:.3f}，"
             + ("已按 α=0.25 池化" if stats["pooled"] else "保留交互项") + "）"
    )
    print(f"模型：{model_desc}")
    print(f"样本：{stats['parts']} 个 part × {stats['operators']} 个 operator "
          f"× {stats['repeats']} 次重复 = {stats['n']} 次测量")
    print(f"公差带 tolerance = {tolerance:.2f} mm（Y 轴单边 2 mm→双侧 4 mm；窄轴单边 1 mm→请设 2 mm）\n")
    print(f"  重复性  σ_repeat = {stats['sd_repeat']:.4f} mm")
    if stats["sd_repro"] is None:
        print("  再现性  σ_repro  = N/A（单操作员/单会话未测再现性；跨天漂移需多会话补测）")
    else:
        print(f"  再现性  σ_repro  = {stats['sd_repro']:.4f} mm")
    print(f"  GRR     σ_GRR    = {sd_grr:.4f} mm   (95% CI: [{grr_lo:.4f}, {grr_hi:.4f}])")
    print(f"  零件    σ_part   = {stats['sd_part']:.4f} mm")
    print(f"  总变异  σ_total  = {sd_total:.4f} mm\n")
    print(f"  %GRR (%SV)  = {pct_grr:.2f}%   (95% CI: [{pct_lo:.2f}%, {pct_hi:.2f}%])  {_verdict(pct_grr)}")
    print(f"  PTR (%Tol)  = {ptr:.3f} ({pct_tol:.2f}%)   "
          f"(95% CI: [{ptr_lo:.3f}, {ptr_hi:.3f}])  {_verdict(pct_tol)}")
    print(f"  NDC (截断)  = {ndc_int}（原始 {ndc_raw:.2f}）   "
          + ("✅ 分辨力足够（≥5）" if ndc_int >= 5 else "❌ 分辨力不足（<5）"))
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--csv", required=True, help="CSV：part,operator,trial,value")
    parser.add_argument("--tolerance", type=float, default=4.0,
                        help="双侧公差带宽度 mm（默认 4.0 = Y 轴单边间隙 2 mm 的两倍）")
    args = parser.parse_args()
    rows = read_rows(args.csv)
    if len(rows) < 4:
        print("数据太少（<4 行）")
        return 1
    stats = anova_gage_rr(rows)
    return report(stats, args.tolerance)


if __name__ == "__main__":
    raise SystemExit(main())
