#!/usr/bin/env python3
"""生成论文用图：纯视觉基线（师兄 2025-06～12 与 2026-03～06 两批历史数据）。

用法：
    python3 scripts/paper_figures/process_senior_trials.py   # 先跑，生成 trial_table.csv
    python3 scripts/paper_figures/make_purevision_figure.py
输出：
    <E 盘 00_⭐⭐_202612_纯视觉部分数据整理>/03_图/Fig_purevision_baseline.png
    <E 盘 00_⭐⭐_202612_纯视觉部分数据整理>/03_图/Fig_purevision_baseline_data.csv

2026-12-01 审计修正：
    · 路径对齐 README 的 `00_⭐⭐_202612_纯视觉部分数据整理/02_处理后数据` 与 `03_图`；
    · 修正面板编号 (a)–(i)（原缺 (b)）；
    · 修正热图色标 [-500, 500] N·m（原 ±300 截断 J2 479 N·m）；
    · 组内标准差改为样本标准差 ddof=1，并把 std 与概览计入导出 CSV；
    · 面板 (i) 全部数字由 trial_table.csv 动态计算，去除硬编码。
"""

from __future__ import annotations

import argparse
import csv
import os

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt

DEFAULT_ROOT = "/mnt/e/Desktop/Recent/Robotic arm/00_⭐⭐_202612_纯视觉部分数据整理"

BEST_LABEL = "CS625data_20260416002723⭐️插入"
BEST_UNLOAD = "CS625data_20260415010136⭐️拔出数据更好"
EARLY_LOAD = "CS625data20250617123833（装动作）"
EARLY_UNLOAD = "CS625data20250617120831（拆动作）"


def load_trial(trials_dir: str, name: str):
    path = os.path.join(trials_dir, f"{name}.csv")
    if not os.path.isfile(path):
        return None
    with open(path, encoding="utf-8-sig") as fh:
        rows = list(csv.DictReader(fh))
    t = np.array([float(r["t_rel_s"]) for r in rows], dtype=float)
    tau = np.array([[float(r[f"tau_Joint{j}"]) for j in range(1, 7)] for r in rows], dtype=float)
    tcp = np.array([[float(r["tcp_x_mm"]), float(r["tcp_y_mm"]), float(r["tcp_z_mm"])]
                    for r in rows], dtype=float)
    speed = np.array([float(r["speed_mm_s"]) for r in rows], dtype=float)
    return t, tau, tcp, speed


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--root", default=DEFAULT_ROOT, help="纯视觉整理根目录")
    args = parser.parse_args()

    data_dir = os.path.join(args.root, "02_处理后数据")
    trials_dir = os.path.join(data_dir, "trials")
    out_dir = os.path.join(args.root, "03_图")
    os.makedirs(out_dir, exist_ok=True)

    with open(os.path.join(data_dir, "trial_table.csv"), encoding="utf-8-sig") as fh:
        table = list(csv.DictReader(fh))

    usable = [r for r in table if r.get("用途") == "完整任务"]
    load = [r for r in usable if r["动作"] == "插入"]
    unload = [r for r in usable if r["动作"] == "拔出"]
    if not usable:
        print("trial_table.csv 中无完整任务记录")
        return 1

    plt.rcParams.update({
        "font.size": 9, "axes.titlesize": 10, "axes.labelsize": 9,
        "figure.dpi": 160, "savefig.dpi": 300,
    })
    fig = plt.figure(figsize=(15, 10))
    fig.suptitle(
        "Pure-vision baseline on CS625 (2025-06..12 & 2026-03..06 recordings, ~9.6 Hz)\n"
        f"{len(table)} segments processed, {len(usable)} complete tasks "
        f"({len(load)} insert / {len(unload)} extraction; zero-torque & stationary excluded)",
        fontsize=12, y=0.995,
    )

    # (a)(b) 六轴力矩时序：优先用作者标注的最佳样本
    for k, (tag, name, title) in enumerate([
        ("a", BEST_LABEL, "Insert (author-labelled best)"),
        ("b", BEST_UNLOAD, "Extraction (author-labelled best)"),
    ]):
        loaded = load_trial(trials_dir, name)
        ax = fig.add_subplot(3, 3, 1 + k)
        if loaded is None:
            ax.axis("off")
            continue
        t, tau, _, _ = loaded
        for j in range(6):
            ax.plot(t, tau[:, j], lw=0.7, alpha=0.85, label=f"J{j+1}")
        ax.set_title(f"({tag}) {title}")
        ax.set_xlabel("time (s)")
        ax.set_ylabel("torque (N·m)")
        ax.legend(fontsize=6, ncol=3, loc="upper right")
        ax.grid(alpha=0.3)

    # (c) TCP z 轨迹（两批数据各取代表）
    ax = fig.add_subplot(3, 3, 3)
    for name, style, lab in [
        (EARLY_LOAD, "-", "Load 2025-06"),
        (BEST_LABEL, "--", "Insert 2026-04"),
        (EARLY_UNLOAD, ":", "Unload 2025-06"),
        (BEST_UNLOAD, "-.", "Extract 2026-04"),
    ]:
        loaded = load_trial(trials_dir, name)
        if loaded is None:
            continue
        t, _, tcp, _ = loaded
        ax.plot(t, tcp[:, 2], style, lw=0.9, label=lab)
    ax.set_title("(c) TCP z vs time")
    ax.set_xlabel("time (s)")
    ax.set_ylabel("z (mm)")
    ax.legend(fontsize=7)
    ax.grid(alpha=0.3)

    # (d) 完整任务用时对比
    ax = fig.add_subplot(3, 3, 4)
    names, vals, cols = [], [], []
    for r in usable:
        names.append(r["trial"].replace("CS625data", "").lstrip("_")[:12])
        vals.append(float(r["时长_s"]))
        cols.append("#c0392b" if r["动作"] == "插入" else "#2471a3")
    ax.bar(range(len(vals)), vals, color=cols, alpha=0.85)
    ax.set_xticks(range(len(vals)))
    ax.set_xticklabels(names, rotation=60, ha="right", fontsize=6)
    ax.set_ylabel("trial duration (s)")
    ax.set_title(f"(d) Duration: insert n={len(load)} / extraction n={len(unload)}")
    ax.grid(alpha=0.3, axis="y")

    # (e) 各关节 |τ| P90 分组（ddof=1 样本标准差）
    ax = fig.add_subplot(3, 3, 5)

    def p90_by_group(group):
        arrs = []
        for r in group:
            loaded = load_trial(trials_dir, r["trial"])
            if loaded is not None:
                arrs.append(np.percentile(np.abs(loaded[1]), 90, axis=0))
        if not arrs:
            return np.zeros(6), np.zeros(6)
        ddof = 1 if len(arrs) > 1 else 0
        return np.mean(arrs, axis=0), np.std(arrs, axis=0, ddof=ddof)

    m_load, s_load = p90_by_group(load)
    m_unload, s_unload = p90_by_group(unload)
    x = np.arange(6)
    w = 0.36
    ax.bar(x - w / 2, m_load, w, yerr=s_load, capsize=2, label="Insert", color="#c0392b", alpha=0.85)
    ax.bar(x + w / 2, m_unload, w, yerr=s_unload, capsize=2, label="Extract", color="#2471a3", alpha=0.85)
    ax.set_xticks(x)
    ax.set_xticklabels([f"J{i+1}" for i in range(6)])
    ax.set_ylabel("|torque| P90 (N·m)")
    ax.set_title("(e) Torque P90 per joint (mean±sd, ddof=1)")
    ax.legend(fontsize=7)
    ax.grid(alpha=0.3, axis="y")

    # (f) J2 力矩 vs 位姿：重力主导
    ax = fig.add_subplot(3, 3, 6)
    for name, color, lab in [(EARLY_LOAD, "#c0392b", "Load 2025-06"),
                             (EARLY_UNLOAD, "#2471a3", "Unload 2025-06")]:
        loaded = load_trial(trials_dir, name)
        if loaded is None:
            continue
        _, tau, tcp, _ = loaded
        ax.scatter(tcp[:, 2], tau[:, 1], s=4, alpha=0.35, color=color, label=lab)
    ax.set_xlabel("TCP z (mm)")
    ax.set_ylabel("J2 torque (N·m)")
    ax.set_title("(f) J2 torque vs pose: gravity dominates\n(raw torque cannot indicate contact)")
    ax.legend(fontsize=7, markerscale=3)
    ax.grid(alpha=0.3)

    # (g) TCP 速度分布（复用 trials/*.csv 逐帧速度）
    ax = fig.add_subplot(3, 3, 7)
    for name, lab in [(EARLY_LOAD, "Load 2025-06"), (EARLY_UNLOAD, "Unload 2025-06")]:
        loaded = load_trial(trials_dir, name)
        if loaded is None:
            continue
        ax.hist(loaded[3], bins=40, alpha=0.6, label=lab)
    ax.set_yscale("log")
    ax.set_xlabel("TCP speed (mm/s)")
    ax.set_ylabel("count")
    ax.set_title("(g) TCP speed distribution (2025-06 pair)")
    ax.legend(fontsize=7)
    ax.grid(alpha=0.3)

    # (h) 力矩热图（色标 ±500 N·m 避免截断 J2 479 N·m）
    ax = fig.add_subplot(3, 3, 8)
    loaded = load_trial(trials_dir, BEST_LABEL)
    if loaded is not None:
        t, tau, _, _ = loaded
        im = ax.imshow(tau.T, aspect="auto", origin="lower",
                       extent=[t[0], t[-1], 0.5, 6.5], cmap="RdBu_r", vmin=-500, vmax=500)
        ax.set_yticks(range(1, 7))
        ax.set_xlabel("time (s)")
        ax.set_ylabel("joint")
        ax.set_title("(h) Torque heat-map (insert best)")
        plt.colorbar(im, ax=ax, label="N·m")

    # (i) 数据资产概览（全部由 table 动态统计）
    ax = fig.add_subplot(3, 3, 9)
    ax.axis("off")
    total = len(table)
    n_robot = sum(1 for r in table if r["来源"] == "robot_data")
    n_matlab = sum(1 for r in table if r["来源"] == "MATLAB")
    labeled = sum(1 for r in table if r["标签来源"] == "作者")
    n_star = sum(1 for r in table if r.get("⭐最佳") == "是")
    hz_med = float(np.median([float(r["采样_Hz"]) for r in usable]))
    ins_rng = (f"{min(float(r['时长_s']) for r in load):.0f}-{max(float(r['时长_s']) for r in load):.0f} s"
               if load else "N/A")
    ext_rng = (f"{min(float(r['时长_s']) for r in unload):.0f}-{max(float(r['时长_s']) for r in unload):.0f} s"
               if unload else "N/A")
    info = (
        "Historical pure-vision dataset (CS625)\n"
        "──────────────────────────────\n"
        f"segments processed        {total:>3d}\n"
        f"  robot_data (25-06..12)  {n_robot:>3d}\n"
        f"  MATLAB     (26-03..06)  {n_matlab:>3d}\n"
        f"author-labelled           {labeled:>3d}\n"
        f"  of which star-best      {n_star:>3d}\n"
        f"complete tasks            {len(usable):>3d}\n"
        f"  insert {len(load):>2d}   extract {len(unload):>2d}\n"
        f"sampling rate (med)  {hz_med:>5.1f} Hz\n"
        "──────────────────────────────\n"
        f"insert duration   {ins_rng}\n"
        f"extract duration  {ext_rng}"
    )
    ax.text(0.02, 0.98, info, va="top", ha="left", fontsize=8.5, family="monospace",
            bbox=dict(boxstyle="round", fc="#f4f6f7", ec="#95a5a6"))

    plt.tight_layout(rect=[0, 0, 1, 0.97])
    out_png = os.path.join(out_dir, "Fig_purevision_baseline.png")
    plt.savefig(out_png, bbox_inches="tight")
    plt.close(fig)
    print("已保存:", out_png)

    out_csv = os.path.join(out_dir, "Fig_purevision_baseline_data.csv")
    with open(out_csv, "w", newline="", encoding="utf-8-sig") as fh:
        w = csv.writer(fh)
        w.writerow(["panel", "item", "value"])
        for r in usable:
            w.writerow(["d_duration_s", r["trial"], r["时长_s"]])
        for j in range(6):
            w.writerow(["e_P90_insert_mean", f"J{j+1}", f"{m_load[j]:.2f}"])
            w.writerow(["e_P90_insert_sd", f"J{j+1}", f"{s_load[j]:.2f}"])
            w.writerow(["e_P90_extract_mean", f"J{j+1}", f"{m_unload[j]:.2f}"])
            w.writerow(["e_P90_extract_sd", f"J{j+1}", f"{s_unload[j]:.2f}"])
        w.writerow(["i_total", "", total])
        w.writerow(["i_robot_data", "", n_robot])
        w.writerow(["i_matlab", "", n_matlab])
        w.writerow(["i_labeled", "", labeled])
        w.writerow(["i_star", "", n_star])
        w.writerow(["i_complete", "", len(usable)])
        w.writerow(["i_insert", "", len(load)])
        w.writerow(["i_extract", "", len(unload)])
    print("已保存:", out_csv)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
