#!/usr/bin/env python3
"""把师兄的历史数据（两套来源）整理成论文可用的 trial 表 + 清洗后时序。

来源（2026-12-01 核查，C_Robot_Data 经 MD5 核实为装动作副本故不重复计入）：
    robot_data/           21 段可用（2025-06～12）
    MATLAB_cs625_data/    26 段可用（2026-03～06）
    合计                  47 段，其中 7 段带作者标签（含 3 段 ⭐ 最佳样本）

用途分级（2026-12-01 审计修正：排除零力矩虚拟机与完全静止段）：
    · 诊断会话：文件名含 "虚拟机" / "实体机器"
    · 零力矩：  max(|τ|) < 1.0 N·m（多为虚拟机/空通道）
    · 静止段：  TCP 总行程 < 100 mm（全程未运动）
    · 片段：    时长 < 120 s
    · 长记录：  时长 > 600 s
    · 完整任务：其余 120–600 s 有效真机运动段（供基线统计）

用法：
    python3 scripts/paper_figures/process_senior_trials.py
    python3 scripts/paper_figures/process_senior_trials.py --raw <dir> --dst <dir>
"""

from __future__ import annotations

import argparse
import csv
import os

import numpy as np

DEFAULT_RAW = (
    "/mnt/e/Desktop/Recent/Robotic arm/01_20261009_industrial robot/"
    "paper_optical_module_robot/00_raw_archive/CS625_实验资料汇总_20260921/"
    "01_state_monitor_CSV"
)
DEFAULT_DST = (
    "/mnt/e/Desktop/Recent/Robotic arm/00_⭐⭐_202612_纯视觉部分数据整理/"
    "02_处理后数据"
)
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
STAR = {
    "CS625data_20260416002723⭐️插入",
    "CS625data_20260415010136⭐️拔出数据更好",
    "CS625data_20260416011919⭐️拔出",
}


def find_tool(path: str) -> str | None:
    for name in ("tool_data.csv", "tool_data_actual.csv"):
        candidate = os.path.join(path, name)
        if os.path.isfile(candidate):
            return candidate
    return None


def z_column(header: list[str]) -> str | None:
    for exact in ("tcp_z_mm", "actual_tcp_z_mm", "z_mm"):
        if exact in header:
            return exact
    for key in header:
        low = key.lower()
        if "tcp" in low and "z" in low and "mm" in low and "offset" not in low and "rot" not in low:
            return key
    for key in header:
        low = key.lower()
        if "z" in low and "mm" in low and "offset" not in low and "rot" not in low:
            return key
    return None


def _align_tcp_to_torque_time(
    t_tau: np.ndarray,
    tool_rows: list[dict],
    zkey: str,
) -> np.ndarray:
    """若 tool_data 含有效 Time(s) 且与力矩时间有偏移，按时间戳线性插值对齐；否则按索引对齐。"""
    tcp_raw = np.array(
        [[float(r["tcp_x_mm"]), float(r["tcp_y_mm"]), float(r[zkey])] for r in tool_rows],
        dtype=float,
    )
    if "Time(s)" in tool_rows[0] and len(tool_rows) >= 2:
        t_tool = np.array([float(r["Time(s)"]) for r in tool_rows], dtype=float)
        if np.all(np.diff(t_tool) >= 0) and (t_tool[-1] > t_tool[0]):
            aligned = np.column_stack([
                np.interp(t_tau, t_tool, tcp_raw[:, k]) for k in range(3)
            ])
            return aligned
    n = min(len(t_tau), len(tcp_raw))
    return tcp_raw[:n]


def process(source_tag: str, base: str, dst: str) -> list[dict]:
    rows: list[dict] = []
    if not os.path.isdir(base):
        return rows
    for name in sorted(os.listdir(base)):
        directory = os.path.join(base, name)
        if not os.path.isdir(directory):
            continue
        torque_path = os.path.join(directory, "joint_torques.csv")
        tool_path = find_tool(directory)
        if not os.path.isfile(torque_path) or tool_path is None:
            continue
        with open(torque_path, encoding="utf-8-sig") as fh:
            torque_rows = list(csv.DictReader(fh))
        with open(tool_path, encoding="utf-8-sig") as fh:
            tool_reader = csv.DictReader(fh)
            tool_header = list(tool_reader.fieldnames or [])
            tool_rows = list(tool_reader)
        zkey = z_column(tool_header)
        if len(torque_rows) < 50 or len(tool_rows) < 50 or zkey is None:
            continue

        t = np.array([float(r["Time(s)"]) for r in torque_rows], dtype=float)
        tau = np.array([[float(r[c]) for c in JOINTS] for r in torque_rows], dtype=float)
        tcp = _align_tcp_to_torque_time(t, tool_rows, zkey)
        n = min(len(t), len(tau), len(tcp))
        t, tau, tcp = t[:n], tau[:n], tcp[:n]

        dt_arr = np.diff(t)
        pos_dt = dt_arr[dt_arr > 0]
        if len(pos_dt) == 0:
            continue
        dt_med = float(np.median(pos_dt))
        safe_dt = np.where(dt_arr > 1e-4, dt_arr, dt_med)
        step = np.r_[0.0, np.linalg.norm(np.diff(tcp, axis=0), axis=1)]
        speed = np.r_[0.0, step[1:] / safe_dt]
        is_moving = speed > 5.0
        moving_s = float(np.sum(safe_dt[speed[1:] > 5.0]))
        path_mm = float(step.sum())
        fz = float(np.argmin(tcp[:, 2]) / max(n - 1, 1))

        label = AUTHOR_LABELS.get(name)
        if label is None:
            label = "插入" if fz < 0.5 else "拔出"
            confidence = "高" if (fz < 0.15 or fz > 0.85) else ("低" if 0.4 < fz < 0.6 else "中")
        else:
            confidence = "作者标签"

        abs_tau = np.abs(tau)
        max_abs_tau = float(abs_tau.max())
        duration = float(t[-1] - t[0])

        # 用途分级：先排除诊断/零力矩/静止，再按时长筛出完整任务
        diagnostic = any(k in name for k in ("虚拟机", "实体机器"))
        if diagnostic:
            usage = "诊断会话"
        elif max_abs_tau < 1.0:
            usage = "零力矩"
        elif path_mm < 100.0:
            usage = "静止段"
        elif duration < 120.0:
            usage = "片段"
        elif duration > 600.0:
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
            "时长_s": round(duration, 2),
            "采样_Hz": round(1.0 / dt_med, 2),
            "运动时长_s": round(moving_s, 2),
            "力矩中位_6轴max": round(float(np.median(abs_tau.max(axis=1))), 2),
            "力矩P90_J2": round(float(np.percentile(abs_tau[:, 1], 90)), 2),
            "力矩P90_J3": round(float(np.percentile(abs_tau[:, 2], 90)), 2),
            "力矩RMS_J2": round(float(np.sqrt((tau[:, 1] ** 2).mean())), 2),
            "TCP行程_mm": round(path_mm, 1),
            "TCP_z范围_mm": f"{tcp[:, 2].min():.1f}..{tcp[:, 2].max():.1f}",
            "fz": round(fz, 3),
        })

        out_dir = os.path.join(dst, "trials")
        os.makedirs(out_dir, exist_ok=True)
        with open(os.path.join(out_dir, f"{name}.csv"), "w", newline="", encoding="utf-8") as fh:
            writer = csv.writer(fh)
            writer.writerow(
                ["t_s", "t_rel_s"]
                + [f"tau_{c}" for c in JOINTS]
                + ["tcp_x_mm", "tcp_y_mm", "tcp_z_mm", "speed_mm_s", "is_moving"]
            )
            for i in range(n):
                writer.writerow(
                    [f"{t[i]:.4f}", f"{t[i] - t[0]:.4f}"]
                    + [f"{tau[i, j]:.4f}" for j in range(6)]
                    + [f"{tcp[i, 0]:.3f}", f"{tcp[i, 1]:.3f}", f"{tcp[i, 2]:.3f}",
                       f"{speed[i]:.3f}", "1" if is_moving[i] else "0"]
                )
    return rows


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--raw", default=DEFAULT_RAW, help="原始 01_state_monitor_CSV 目录")
    parser.add_argument("--dst", default=DEFAULT_DST, help="输出 02_处理后数据 目录")
    args = parser.parse_args()

    sources = {
        "robot_data": os.path.join(args.raw, "robot_data"),
        "MATLAB": os.path.join(args.raw, "MATLAB_cs625_data"),
    }
    all_rows: list[dict] = []
    for tag, base in sources.items():
        got = process(tag, base, args.dst)
        print(f"{tag}: {len(got)} 段")
        all_rows.extend(got)
    if not all_rows:
        print(f"未在 {args.raw} 下找到有效数据（确认 E 盘已挂载）")
        return 1

    os.makedirs(args.dst, exist_ok=True)
    fields = list(all_rows[0].keys())
    out_csv = os.path.join(args.dst, "trial_table.csv")
    with open(out_csv, "w", newline="", encoding="utf-8-sig") as fh:
        writer = csv.DictWriter(fh, fieldnames=fields)
        writer.writeheader()
        for row in all_rows:
            writer.writerow(row)

    labeled = [r for r in all_rows if r["标签来源"] == "作者"]
    stars_hit = [r for r in all_rows if r["⭐最佳"] == "是"]
    by_usage: dict[str, int] = {}
    for r in all_rows:
        by_usage[r["用途"]] = by_usage.get(r["用途"], 0) + 1
    complete = [r for r in all_rows if r["用途"] == "完整任务"]
    ins = [r for r in complete if r["动作"] == "插入"]
    ext = [r for r in complete if r["动作"] == "拔出"]
    print(f"\n合计 {len(all_rows)} 段；作者标签 {len(labeled)} 段；⭐最佳 {len(stars_hit)} 段")
    print("用途分级：", by_usage)
    print(f"完整任务 {len(complete)} 段（插入 {len(ins)} / 拔出 {len(ext)}）")
    if ins:
        p90_ins = np.array([float(r["力矩P90_J2"]) for r in ins])
        print(f"  插入 J2 P90: mean={p90_ins.mean():.1f} ± {p90_ins.std(ddof=1 if len(p90_ins)>1 else 0):.1f} N·m (median={np.median(p90_ins):.1f})")
    if ext:
        p90_ext = np.array([float(r["力矩P90_J2"]) for r in ext])
        print(f"  拔出 J2 P90: mean={p90_ext.mean():.1f} ± {p90_ext.std(ddof=1 if len(p90_ext)>1 else 0):.1f} N·m (median={np.median(p90_ext):.1f})")
    print(f"已写入：{out_csv}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
