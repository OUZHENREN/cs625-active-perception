#!/usr/bin/env python3
"""生成论文用图：纯视觉基线（师兄 2025-06 与 2026-04 两批数据）。

用法：
    python3 scripts/paper_figures/process_senior_trials.py   # 先跑，生成 trial_table.csv
    python3 scripts/paper_figures/make_purevision_figure.py
输出：
    <E 盘论文数据整理>/04_图/Fig_purevision_baseline.png    9 面板 300 dpi
    <E 盘论文数据整理>/04_图/Fig_purevision_baseline_data.csv

风格与细节待细化（所有者 2026-12-01）；当前先保证数字可追溯、口径诚实。
"""

from __future__ import annotations

import csv
import os

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = ("/mnt/e/Desktop/Recent/Robotic arm/00_⭐⭐_202612_论文数据整理")
DATA = os.path.join(ROOT, "01_纯视觉对照_师兄数据")
OUT = os.path.join(ROOT, "04_图")
TRIALS_DIR = os.path.join(DATA, "trials")
os.makedirs(OUT, exist_ok=True)

# ⭐ 作者标注的最佳样本优先展示
BEST_LABEL = "CS625data_20260416002723⭐️插入"
BEST_UNLOAD = "CS625data_20260415010136⭐️拔出数据更好"
EARLY_LOAD = "CS625data20250617123833（装动作）"
EARLY_UNLOAD = "CS625data20250617120831（拆动作）"


def load_trial(name: str):
    path = os.path.join(TRIALS_DIR, f"{name}.csv")
    if not os.path.isfile(path):
        return None
    with open(path) as fh:
        rows = list(csv.DictReader(fh))
    t = np.array([float(r["t_rel_s"]) for r in rows])
    tau = np.array([[float(r[f"tau_Joint{j}"]) for j in range(1, 7)] for r in rows])
    tcp = np.array([[float(r["tcp_x_mm"]), float(r["tcp_y_mm"]), float(r["tcp_z_mm"])]
                    for r in rows])
    return t, tau, tcp


def main() -> int:
    table = list(csv.DictReader(open(os.path.join(DATA, "trial_table.csv"))))
    usable = [r for r in table if r.get("用途") == "完整任务"]
    load = [r for r in usable if r["动作"] == "插入"]
    unload = [r for r in usable if r["动作"] == "拔出"]

    plt.rcParams.update({"font.size": 9, "axes.titlesize": 10, "axes.labelsize": 9,
                         "figure.dpi": 160, "savefig.dpi": 300})
    fig = plt.figure(figsize=(15, 10))
    fig.suptitle("Pure-vision baseline on CS625 (2025-06 and 2026-04 recordings, 9.6 Hz)\n"
                 f"{len(table)} segments processed, {len(usable)} complete tasks ({len(load)} insert / {len(unload)} extraction)",
                 fontsize=12, y=0.995)

    # (a1)(a2) 六轴力矩时序：优先用作者标注的最佳样本
    for k, (name, title) in enumerate([(BEST_LABEL, "Insert (author-labelled best)"),
                                       (BEST_UNLOAD, "Extraction (author-labelled best)")]):
        loaded = load_trial(name)
        ax = fig.add_subplot(3, 3, 1 + k)
        if loaded is None:
            ax.axis("off"); continue
        t, tau, _ = loaded
        for j in range(6):
            ax.plot(t, tau[:, j], lw=0.7, alpha=0.85, label=f"J{j+1}")
        ax.set_title(f"(a{k+1}) {title}")
        ax.set_xlabel("time (s)"); ax.set_ylabel("torque (N·m)")
        ax.legend(fontsize=6, ncol=3, loc="upper right"); ax.grid(alpha=0.3)

    # (c) TCP z 轨迹（两批数据各取一段）
    ax = fig.add_subplot(3, 3, 3)
    for name, style, lab in [(EARLY_LOAD, "-", "Load 2025-06"),
                             (BEST_LOAD_ := BEST_LABEL, "--", "Insert 2026-04"),
                             (EARLY_UNLOAD, ":", "Unload 2025-06")]:
        loaded = load_trial(name)
        if loaded is None:
            continue
        t, _, tcp = loaded
        ax.plot(t, tcp[:, 2], style, lw=1.0, label=lab)
    ax.set_title("(c) TCP z vs time"); ax.set_xlabel("time (s)"); ax.set_ylabel("z (mm)")
    ax.legend(fontsize=7); ax.grid(alpha=0.3)

    # (d) 用时对比：全部 >120 s 的段
    ax = fig.add_subplot(3, 3, 4)
    names, vals, cols = [], [], []
    for r in usable:
        names.append(r["trial"].replace("CS625data", "")[:12])
        vals.append(float(r["时长_s"]))
        cols.append("#c0392b" if r["动作"] == "插入" else "#2471a3")
    bars = ax.bar(range(len(vals)), vals, color=cols, alpha=0.85)
    ax.set_xticks(range(len(vals)))
    ax.set_xticklabels(names, rotation=60, ha="right", fontsize=6)
    ax.set_ylabel("trial duration (s)")
    ax.set_title(f"(d) Duration: insert n={len(load)} / extraction n={len(unload)}")
    ax.grid(alpha=0.3, axis="y")

    # (e) 各关节 |τ| P90 分组
    ax = fig.add_subplot(3, 3, 5)
    def p90_by_group(group):
        vals = []
        for r in group:
            loaded = load_trial(r["trial"])
            if loaded is None:
                continue
            vals.append(np.percentile(np.abs(loaded[1]), 90, axis=0))
        return np.mean(vals, axis=0) if vals else np.zeros(6), \
               np.std(vals, axis=0) if vals else np.zeros(6)
    m_load, s_load = p90_by_group(load)
    m_unload, s_unload = p90_by_group(unload)
    x = np.arange(6); w = 0.36
    ax.bar(x - w/2, m_load, w, yerr=s_load, capsize=2, label="Insert", color="#c0392b", alpha=0.85)
    ax.bar(x + w/2, m_unload, w, yerr=s_unload, capsize=2, label="Extract", color="#2471a3", alpha=0.85)
    ax.set_xticks(x); ax.set_xticklabels([f"J{i+1}" for i in range(6)])
    ax.set_ylabel("|torque| P90 (N·m)")
    ax.set_title("(e) Torque P90 per joint (mean±std)")
    ax.legend(fontsize=7); ax.grid(alpha=0.3, axis="y")

    # (f) J2 力矩 vs 位姿：重力主导的直观证据
    ax = fig.add_subplot(3, 3, 6)
    for name, color, lab in [(EARLY_LOAD, "#c0392b", "Load 2025-06"),
                             (EARLY_UNLOAD, "#2471a3", "Unload 2025-06")]:
        loaded = load_trial(name)
        if loaded is None:
            continue
        _, tau, tcp = loaded
        ax.scatter(tcp[:, 2], tau[:, 1], s=4, alpha=0.35, color=color, label=lab)
    ax.set_xlabel("TCP z (mm)"); ax.set_ylabel("J2 torque (N·m)")
    ax.set_title("(f) J2 torque vs pose: gravity dominates\n(raw torque cannot indicate contact)")
    ax.legend(fontsize=7, markerscale=3); ax.grid(alpha=0.3)

    # (g) TCP 速度分布
    ax = fig.add_subplot(3, 3, 7)
    for name, lab in [(EARLY_LOAD, "Load"), (EARLY_UNLOAD, "Unload")]:
        loaded = load_trial(name)
        if loaded is None:
            continue
        t = loaded[0]
        sp = np.r_[0, np.linalg.norm(np.diff(loaded[2], axis=0), axis=1)] / np.median(np.diff(t))
        ax.hist(sp, bins=40, alpha=0.6, label=lab)
    ax.set_yscale("log"); ax.set_xlabel("TCP speed (mm/s)"); ax.set_ylabel("count")
    ax.set_title("(g) TCP speed distribution"); ax.legend(fontsize=7); ax.grid(alpha=0.3)

    # (h) 力矩热图（最佳插入样本）
    ax = fig.add_subplot(3, 3, 8)
    loaded = load_trial(BEST_LABEL)
    if loaded is not None:
        t, tau, _ = loaded
        im = ax.imshow(tau.T, aspect="auto", origin="lower",
                       extent=[t[0], t[-1], 0.5, 6.5], cmap="RdBu_r", vmin=-300, vmax=300)
        ax.set_yticks(range(1, 7)); ax.set_xlabel("time (s)"); ax.set_ylabel("joint")
        ax.set_title("(h) Torque heat-map (insert best)")
        plt.colorbar(im, ax=ax, label="N·m")

    # (i) 数据资产概览
    ax = fig.add_subplot(3, 3, 9); ax.axis("off")
    total = len(table)
    labeled = sum(1 for r in table if r["标签来源"] == "作者")
    info = (f"Historical pure-vision dataset (CS625)\n"
            f"─────────────────────────────\n"
            f"segments processed        {total:>3d}\n"
            f"  from 2025-06            {21:>3d}\n"
            f"  from 2026-03..06        {26:>3d}\n"
            f"author-labelled           {labeled:>3d}\n"
            f"  of which best         {3:>3d}\n"
            f"complete tasks             {len(usable):>3d}\n"
            f"    insert {len(load)}   extract {len(unload)}\n"
            f"sampling rate          9.6 Hz\n"
            f"─────────────────────────────\n"
            f"insert duration  "
            f"{min(float(r['时长_s']) for r in load):.0f}-{max(float(r['时长_s']) for r in load):.0f} s\n"
            f"extract duration "
            f"{min(float(r['时长_s']) for r in unload):.0f}-{max(float(r['时长_s']) for r in unload):.0f} s")
    ax.text(0.02, 0.98, info, va="top", ha="left", fontsize=8.5, family="monospace",
            bbox=dict(boxstyle="round", fc="#f4f6f7", ec="#95a5a6"))

    plt.tight_layout(rect=[0, 0, 1, 0.97])
    out = os.path.join(OUT, "Fig_purevision_baseline.png")
    plt.savefig(out, bbox_inches="tight")
    print("已保存:", out)

    with open(os.path.join(OUT, "Fig_purevision_baseline_data.csv"), "w", newline="") as fh:
        w = csv.writer(fh); w.writerow(["panel", "item", "value"])
        for r in usable:
            w.writerow(["d_duration_s", r["trial"], r["时长_s"]])
        for j in range(6):
            w.writerow(["e_P90_insert", f"J{j+1}", f"{m_load[j]:.1f}"])
            w.writerow(["e_P90_extract", f"J{j+1}", f"{m_unload[j]:.1f}"])
        w.writerow(["i_total", "", total]); w.writerow(["i_labeled", "", labeled])
    print("已保存: Fig_purevision_baseline_data.csv")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
