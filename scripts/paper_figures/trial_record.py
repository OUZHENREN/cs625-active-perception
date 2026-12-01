#!/usr/bin/env python3
"""力控插入实验的单次记录模板与自动汇总（12 月计划 P1/P2 用）。

设计依据：docs/plans/2026-12_PLAN_FORCE_CONTROL_INSERTION.md
    P1 = 力控找可靠插入路径（≥10 次，成功率 ≥80%）
    P2 = 配对对照（A 组位置控制+力只记录 / B 组力控闭环，各 ≥10 次）

用法：
    python3 scripts/paper_figures/trial_record.py --new --group B --trial 1
    python3 scripts/paper_figures/trial_record.py --summarize
    python3 scripts/paper_figures/trial_record.py --file runtime/custom.csv --new --group A --trial 1

字段分四组（坐标单位 m，力 N，力矩 N·m，时间 s）：
  ① 标识：date / group(A/B) / trial_id / operator / workpiece_id
  ② 当次观测与位姿：slot_meas_xyz(m) / repeatability(mm) / drift(mm) / insert_xyz(m) / straighten_xyz(m)
  ③ 过程：阶段耗时(s)、六维力峰值与 RMS(N / N·m)、卡阻深度与人工干预
  ④ 结果：result(成功/部分成功/失败) / fail_reason / notes
"""

from __future__ import annotations

import argparse
import csv
import pathlib
import statistics

REPO = pathlib.Path(__file__).resolve().parents[2]
DEFAULT_CSV = REPO / "runtime" / "force_insert_trials.csv"

FIELDS = [
    # ① 标识
    "date", "group", "trial_id", "operator", "workpiece_id",
    # ② 当次观测与位姿（坐标 m，误差 mm）
    "slot_meas_x_m", "slot_meas_y_m", "slot_meas_z_m",
    "slot_repeatability_mm", "slot_drift_vs_ref_mm",
    "insert_x_m", "insert_y_m", "insert_z_m",
    "straighten_x_m", "straighten_y_m", "straighten_z_m",
    # ③ 过程（时间 s，力 N，力矩 N·m）
    "approach_s", "insert_s", "straighten_s", "withdraw_s", "total_s",
    "fx_max_N", "fy_max_N", "fz_max_N", "mx_max_Nm", "my_max_Nm", "mz_max_Nm",
    "fx_rms_N", "fy_rms_N", "fz_rms_N",
    "stuck_depth_mm", "stuck_count", "manual_intervention",
    # ④ 结果
    "result", "fail_reason", "notes",
]

GROUP_MEANING = {"A": "位置控制（力只记录，纯视觉等价）",
                 "B": "力控（分段位置型导纳闭环）"}
RESULT_LEVELS = ("成功", "部分成功", "失败")


def new_row(path: pathlib.Path, args) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if not path.exists():
        # 仅在新建文件时写入 UTF-8 BOM 方便 Excel 打开；后续追加用 utf-8 避免每行写 BOM
        with path.open("w", newline="", encoding="utf-8-sig") as fh:
            csv.DictWriter(fh, fieldnames=FIELDS).writeheader()
    row = {k: "" for k in FIELDS}
    row["date"] = args.date or ""
    row["group"] = (args.group or "").strip().upper()
    row["trial_id"] = "" if args.trial is None else str(args.trial)
    with path.open("a", newline="", encoding="utf-8") as fh:
        csv.DictWriter(fh, fieldnames=FIELDS).writerow(row)
    print(f"已追加空模板（组别 {row['group'] or '未定'}，试验 {row['trial_id'] or '未定'}）")
    print(f"记录文件：{path}")
    print("\n下一步：填入下面的字段后跑 --summarize")
    for i, name in enumerate(FIELDS, 1):
        print(f"  {i:2d}. {name}")


def _float(v: str | None) -> float | None:
    try:
        return float((v or "").strip())
    except (TypeError, ValueError):
        return None


def summarize(path: pathlib.Path) -> int:
    if not path.exists():
        print(f"没有记录文件：{path}")
        return 1
    with path.open(encoding="utf-8-sig") as fh:
        raw_rows = list(csv.DictReader(fh))
    rows = [r for r in raw_rows if (r.get("result") or "").strip() in RESULT_LEVELS]
    if not rows:
        print("还没有填完结果（result 需为 成功/部分成功/失败）的记录")
        return 1

    print(f"记录文件：{path}")
    print(f"已完成试验：{len(rows)} 次\n")

    group_counts: dict[str, int] = {}
    unknown_group = 0
    for r in rows:
        g = (r.get("group") or "").strip().upper()
        if g not in ("A", "B"):
            unknown_group += 1

    for group in ("A", "B"):
        sub = [r for r in rows if (r.get("group") or "").strip().upper() == group]
        group_counts[group] = len(sub)
        if not sub:
            continue
        ok = sum(1 for r in sub if (r.get("result") or "").strip() == "成功")
        partial = sum(1 for r in sub if (r.get("result") or "").strip() == "部分成功")
        fail = sum(1 for r in sub if (r.get("result") or "").strip() == "失败")
        times = [t for t in (_float(r.get("total_s")) for r in sub) if t is not None]
        # 兼容旧列名 fz_max 与新列名 fz_max_N
        fz = [f for f in (_float(r.get("fz_max_N") or r.get("fz_max")) for r in sub) if f is not None]
        print(f"[{group}] {GROUP_MEANING.get(group, group)}")
        print(f"    样本 {len(sub)}｜成功 {ok}｜部分 {partial}｜失败 {fail}"
              f"｜成功率 {ok / len(sub) * 100:.0f}%")
        if times:
            print(f"    总用时 中位 {statistics.median(times):.1f} s"
                  f"（{min(times):.1f}–{max(times):.1f}）")
        if fz:
            print(f"    Fz 峰值 中位 {statistics.median(fz):.1f} N"
                  f"（{min(fz):.1f}–{max(fz):.1f}）")
        print()

    if unknown_group:
        print(f"⚠ 有 {unknown_group} 条已完成记录未填有效 group（需为 A 或 B），未计入分组统计\n")

    reasons: dict[str, int] = {}
    for r in rows:
        res = (r.get("result") or "").strip()
        reason = (r.get("fail_reason") or "").strip()
        if res != "成功" and reason:
            reasons[reason] = reasons.get(reason, 0) + 1
    if reasons:
        print("失败原因分布：")
        for reason, count in sorted(reasons.items(), key=lambda kv: -kv[1]):
            print(f"    {count}× {reason}")
        print()

    under = [f"{g}={n}" for g, n in group_counts.items() if 0 < n < 10]
    if under or (group_counts.get("A", 0) == 0 and group_counts.get("B", 0) < 10):
        print(f"⚠ 分组样本不足 10（{', '.join(under) or '单组不足'}），不足以做统计检验："
              "只能写\"由 X 变为 Y（n=...）\"，禁止使用\"显著\"")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--new", action="store_true", help="追加一行空模板")
    parser.add_argument("--summarize", action="store_true", help="汇总统计")
    parser.add_argument("--group", choices=("A", "B"), help="A=位置控制 B=力控")
    parser.add_argument("--trial", type=int, help="试验编号")
    parser.add_argument("--date", help="日期 YYYY-MM-DD")
    parser.add_argument("--file", type=pathlib.Path, default=DEFAULT_CSV)
    args = parser.parse_args()

    rc = 0
    if args.new:
        new_row(args.file, args)
    if args.summarize:
        rc = summarize(args.file)
    if not args.new and not args.summarize:
        parser.print_help()
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
