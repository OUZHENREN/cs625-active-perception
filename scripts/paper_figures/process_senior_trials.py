#!/usr/bin/env python3
"""把师兄的历史数据（两套来源）整理成论文可用的 trial 表 + 清洗后时序。

来源（2026-12-01 补齐第二套）：
    robot_data/           21 段可用（2025-06～12）
    MATLAB_cs625_data/    26 段可用（2026-03～06）
    合计                  47 段，其中 7 段带作者标签（含 3 段 ⭐ 最佳样本）

规则见 docs/reference/PAPER_DATA_METHOD_纯视觉数据.md：
    · 采样 ≈9.6 Hz，不报"冲击峰值"，只报 中位/P90/RMS
    · 力矩为关节力矩（含重力+惯性+摩擦），不是接触六维力
    · 阶段无标签 → 不做阶段断言
    · 动作类型：作者标签优先；否则用 fz（TCP 最深点时序占比）判别
      fz<0.5 → 插入；fz>0.5 → 拔出（在 7 段作者标签上自检 7/7 一致）

用法：
    python3 scripts/paper_figures/process_senior_trials.py
输出：
    <E 盘>/01_纯视觉对照_师兄数据/trial_table.csv
    <E 盘>/01_纯视觉对照_师兄数据/trials/<目录名>.csv
"""

from __future__ import annotations

import csv
import os

import numpy as np

RAW = ("/mnt/e/Desktop/Recent/Robotic arm/01_20261009_industrial robot/"
       "paper_optical_module_robot/00_raw_archive/CS625_实验资料汇总_20260921/"
       "01_state_monitor_CSV")
DST = ("/mnt/e/Desktop/Recent/Robotic arm/00_⭐⭐_202612_论文数据整理/"
       "01_纯视觉对照_师兄数据")
SOURCES = {"robot_data": os.path.join(RAW, "robot_data"),
           "MATLAB": os.path.join(RAW, "MATLAB_cs625_data")}
JOINTS = [f"Joint{i}" for i in range(1, 7)]

# 作者亲自标注（含 ⭐），最高优先级
AUTHOR_LABELS = {
    "CS625data20250617123833（装动作）": "插入",
    "CS625data20250617143106zhuangzhu": "插入",
    "CS625data20250617120831（拆动作）": "拔出",
    "CS625data20250617142256chaizhu": "拔出",
    "CS625data_20260416002723⭐️插入": "插入",
    "CS625data_20260415010136⭐️拔出数据更好": "拔出",
    "CS625data_20260416011919⭐️拔出": "拔出",
}
STAR = {"CS625data_20260416002723⭐️插入",
        "CS625data_20260415010136⭐️拔出数据更好",
        "CS625data_20260416011919⭐️拔出"}


def find_tool(path: str) -> str | None:
    for name in ("tool_data.csv", "tool_data_actual.csv"):
        candidate = os.path.join(path, name)
        if os.path.isfile(candidate):
            return candidate
    return None


def z_column(header: list[str]) -> str | None:
    for key in header:
        if "z" in key.lower() and "mm" in key.lower() and "offset" not in key.lower():
            return key
    return None


def process(source_tag: str, base: str) -> list[dict]:
    rows: list[dict] = []
    for name in sorted(os.listdir(base)):
        directory = os.path.join(base, name)
        torque_path = os.path.join(directory, "joint_torques.csv")
        tool_path = find_tool(directory)
        if not os.path.isfile(torque_path) or tool_path is None:
            continue
        with open(torque_path) as fh:
            torque_rows = list(csv.DictReader(fh))
        with open(tool_path) as fh:
            tool_reader = csv.DictReader(fh)
            tool_header = list(tool_reader.fieldnames or [])
            tool_rows = list(tool_reader)
        zkey = z_column(tool_header)
        if len(torque_rows) < 50 or zkey is None:
            continue

        t = np.array([float(r["Time(s)"]) for r in torque_rows])
        tau = np.array([[float(r[c]) for c in JOINTS] for r in torque_rows])
        tcp = np.array([[float(r["tcp_x_mm"]), float(r["tcp_y_mm"]), float(r[zkey])]
                        for r in tool_rows])
        n = min(len(tau), len(tcp))
        t, tau, tcp = t[:n], tau[:n], tcp[:n]
        dt = float(np.median(np.diff(t)))
        step = np.r_[0.0, np.linalg.norm(np.diff(tcp, axis=0), axis=1)]
        speed = step / dt
        fz = float(np.argmin(tcp[:, 2]) / max(n - 1, 1))

        label = AUTHOR_LABELS.get(name)
        if label is None:
            label = "插入" if fz < 0.5 else "拔出"
            confidence = "高" if (fz < 0.15 or fz > 0.85) else ("低" if 0.4 < fz < 0.6 else "中")
        else:
            confidence = "作者标签"

        abs_tau = np.abs(tau)
        duration = float(t[-1] - t[0])
        # 用途分级（2026-12-01）：区分"完整单次任务"与"片段/长记录/诊断会话"
        diagnostic = any(k in name for k in ("虚拟机", "实体机器"))
        if diagnostic:
            usage = "诊断会话"
        elif duration < 120:
            usage = "片段"
        elif duration > 600:
            usage = "长记录"
        else:
            usage = "完整任务"
        rows.append({
            "用途": usage,
            "trial": name,
            "来源": source_tag,
            "动作": label,
            "标签来源": "作者" if name in AUTHOR_LABELS else "fz判别",
            "判别置信": confidence,
            "⭐最佳": "是" if name in STAR else "",
            "时长_s": round(float(t[-1] - t[0]), 2),
            "采样_Hz": round(1.0 / dt, 2),
            "运动时长_s": round(float((speed > 5.0).sum() * dt), 2),
            "力矩中位_6轴max": round(float(np.median(abs_tau.max(axis=1))), 2),
            "力矩P90_J2": round(float(np.percentile(abs_tau[:, 1], 90)), 2),
            "力矩P90_J3": round(float(np.percentile(abs_tau[:, 2], 90)), 2),
            "力矩RMS_J2": round(float(np.sqrt((tau[:, 1] ** 2).mean())), 2),
            "TCP行程_mm": round(float(step.sum()), 1),
            "TCP_z范围_mm": f"{tcp[:,2].min():.1f}..{tcp[:,2].max():.1f}",
            "fz": round(fz, 3),
        })

        out_dir = os.path.join(DST, "trials")
        os.makedirs(out_dir, exist_ok=True)
        with open(os.path.join(out_dir, f"{name}.csv"), "w", newline="") as fh:
            writer = csv.writer(fh)
            writer.writerow(["t_s", "t_rel_s"] + [f"tau_{c}" for c in JOINTS]
                            + ["tcp_x_mm", "tcp_y_mm", "tcp_z_mm", "speed_mm_s"])
            for i in range(n):
                writer.writerow([f"{t[i]:.4f}", f"{t[i]-t[0]:.4f}"]
                                + [f"{tau[i,j]:.4f}" for j in range(6)]
                                + [f"{tcp[i,0]:.3f}", f"{tcp[i,1]:.3f}", f"{tcp[i,2]:.3f}",
                                   f"{speed[i]:.3f}"])
    return rows


def main() -> int:
    all_rows: list[dict] = []
    for tag, base in SOURCES.items():
        got = process(tag, base)
        print(f"{tag}: {len(got)} 段")
        all_rows.extend(got)
    os.makedirs(DST, exist_ok=True)
    fields = list(all_rows[0].keys())
    with open(os.path.join(DST, "trial_table.csv"), "w", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=fields)
        writer.writeheader()
        for row in all_rows:
            writer.writerow(row)
    labeled = [r for r in all_rows if r["标签来源"] == "作者"]
    print(f"\n合计 {len(all_rows)} 段；作者标签 {len(labeled)} 段；⭐最佳 {len(STAR)} 段")
    print(f"{'trial':44s} {'动作':4s} {'标签':4s} {'时长s':>8s} {'P90_J2':>8s}")
    for r in all_rows:
        if r["标签来源"] == "作者" or r["⭐最佳"]:
            print(f"{r['trial'][:44]:44s} {r['动作']:4s} {r['标签来源']:4s} "
                  f"{r['时长_s']:8.1f} {r['力矩P90_J2']:8.1f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
