#!/usr/bin/env python3
"""力控插入实验的单次记录模板与自动汇总（12 月计划 P1/P2 用）。

设计依据：docs/plans/2026-12_PLAN_FORCE_CONTROL_INSERTION.md
    P1 = 力控找可靠插入路径（≥10 次，成功率 ≥80%）
    P2 = 配对对照（A 组位置控制+力只记录 / B 组力控闭环，各 ≥10 次）

用法：
    python3 scripts/paper_figures/trial_record.py --new            # 追加一行空模板
    python3 scripts/paper_figures/trial_record.py --summarize      # 汇总统计
    python3 scripts/paper_figures/trial_record.py --new --group B --trial 7

字段分三组：
  ① 标识：日期/组别/试验号/操作者/工件号
  ② 当次位姿：观测结果 + 漂移 + 推导出的 insert/straighten
  ③ 结果：阶段耗时、力峰值、卡阻、结果等级、失败原因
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
    # ② 当次观测与位姿
    "slot_meas_x", "slot_meas_y", "slot_meas_z",
    "slot_repeatability_mm", "slot_drift_vs_ref_mm",
    "insert_x", "insert_y", "insert_z",
    "straighten_x", "straighten_y", "straighten_z",
    # ③ 过程
    "approach_s", "insert_s", "straighten_s", "withdraw_s", "total_s",
    "fx_max", "fy_max", "fz_max", "mx_max", "my_max", "mz_max",
    "fx_rms", "fy_rms", "fz_rms",
    "stuck_depth_mm", "stuck_count", "manual_intervention",
    # ④ 结果
    "result", "fail_reason", "notes",
]

GROUP_MEANING = {"A": "位置控制（力只记录，纯视觉等价）",
                 "B": "力控（分段位置型导纳闭环）"}
RESULT_LEVELS = ("成功", "部分成功", "失败")


def new_row(args) -> None:
    DEFAULT_CSV.parent.mkdir(parents=True, exist_ok=True)
    exists = DEFAULT_CSV.exists()
    if not exists:
        with DEFAULT_CSV.open("w", newline="", encoding="utf-8-sig") as fh:
            csv.DictWriter(fh, fieldnames=FIELDS).writeheader()
    row = {k: "" for k in FIELDS}
    row["date"] = args.date or ""
    row["group"] = args.group or ""
    row["trial_id"] = str(args.trial or "")
    with DEFAULT_CSV.open("a", newline="", encoding="utf-8-sig") as fh:
        csv.DictWriter(fh, fieldnames=FIELDS).writerow(row)
    print(f"已追加空模板（组别 {row['group'] or '未定'}，试验 {row['trial_id'] or '未定'}）")
    print(f"记录文件：{DEFAULT_CSV}")
    print("\n下一步：填入下面的字段后跑 --summarize")
    for i, name in enumerate(FIELDS, 1):
        print(f"  {i:2d}. {name}")


def _float(v: str):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def summarize(path: pathlib.Path) -> int:
    if not path.exists():
        print(f"没有记录文件：{path}")
        return 1
    rows = [r for r in csv.DictReader(path.open(encoding="utf-8-sig"))
            if (r.get("result") or "").strip() in RESULT_LEVELS]
    if not rows:
        print("还没有填完结果（result 需为 成功/部分成功/失败）的记录")
        return 1

    print(f"记录文件：{path}")
    print(f"已完成试验：{len(rows)} 次\n")
    for group in ("A", "B"):
        sub = [r for r in rows if (r.get("group") or "").strip() == group]
        if not sub:
            continue
        ok = sum(1 for r in sub if r["result"] == "成功")
        partial = sum(1 for r in sub if r["result"] == "部分成功")
        fail = sum(1 for r in sub if r["result"] == "失败")
        times = [t for t in (_float(r.get("total_s")) for r in sub) if t is not None]
        fz = [f for f in (_float(r.get("fz_max")) for r in sub) if f is not None]
        print(f"[{group}] {GROUP_MEANING.get(group, group)}")
        print(f"    样本 {len(sub)}｜成功 {ok}｜部分 {partial}｜失败 {fail}"
              f"｜成功率 {ok/len(sub)*100:.0f}%")
        if times:
            print(f"    总用时 中位 {statistics.median(times):.1f} s"
                  f"（{min(times):.1f}–{max(times):.1f}）")
        if fz:
            print(f"    Fz 峰值 中位 {statistics.median(fz):.1f} N"
                  f"（{min(fz):.1f}–{max(fz):.1f}）")
        print()

    # 失败模式帕累托
    reasons: dict[str, int] = {}
    for r in rows:
        if r["result"] != "成功" and (r.get("fail_reason") or "").strip():
            reasons[r["fail_reason"].strip()] = reasons.get(r["fail_reason"].strip(), 0) + 1
    if reasons:
        print("失败原因分布：")
        for reason, count in sorted(reasons.items(), key=lambda kv: -kv[1]):
            print(f"    {count}× {reason}")
        print()

    if len(rows) < 10:
        print(f"⚠ 样本仅 {len(rows)}，不足以做统计检验：只能写\"由 X 变为 Y（n={len(rows)}）\"，"
              "禁止使用\"显著\"")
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

    if args.new:
        new_row(args)
        return 0
    if args.summarize:
        return summarize(args.file)
    parser.print_help()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
