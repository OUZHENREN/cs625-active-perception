#!/usr/bin/env python3
"""第 3 章三批数据采集的引导器（相机装回后用）。

不做自动化采集（真机动作必须有人在场逐步确认），只做三件事：
    --protocol   打印三批数据的采集清单与顺序
    --check      检查输出 CSV 是否已具备分析条件（字段/样本量）
    --analyze    对已采集数据调用 rr_analysis.py / station_compare.py

三批数据（详见 docs/plans/2026-12_PLAN_CH3_VISION_DATA.md）：
    D1 手眼标定验证   15–20 个留出位姿        → runtime/ch3_handeye_holdout.csv
    D2 站位对照       6 站位 × 2 模式 × 2 重复 → runtime/ch3_station_compare.csv
    D3 Gage R&R       10 位置 × 3 重复(× 会话) → runtime/ch3_rr.csv
"""

from __future__ import annotations

import argparse
import csv
import pathlib
import subprocess
import sys

REPO = pathlib.Path(__file__).resolve().parents[1]
FILES = {
    "D1": (REPO / "runtime" / "ch3_handeye_holdout.csv",
           ["pose_id", "joints", "target_xyz", "reconstructed_xyz"], 15),
    "D2": (REPO / "runtime" / "ch3_station_compare.csv",
           ["station", "mode", "repeat", "coverage", "repeatability_mm",
            "duration_s", "accepted"], 24),
    "D3": (REPO / "runtime" / "ch3_rr.csv",
           ["part", "operator", "trial", "value"], 30),
}
PROTOCOL = """第 3 章数据采集清单（相机装回后按序执行）

[D1] 手眼标定验证 —— 约 12–15 min
     标定完成后摆 15–20 个物理留出位姿，每处测标定板/靶标
     每处记录：关节角 + 靶标位姿 + 重建位姿
     输出 → runtime/ch3_handeye_holdout.csv

[D2] 站位对照 —— 约 60–75 min
     6 个已验证站位 × {标称, 局部优化} × 2 次重复 = 24 次
     每次记录：覆盖率 / 重复性 / 耗时 / 是否成功
     输出 → runtime/ch3_station_compare.csv

[D3] Gage R&R —— 约 75–90 min
     10 个位置 × 3 次重复（有条件再加 2–3 个会话做再现性）
     输出 → runtime/ch3_rr.csv

合计约 2.5–3 小时（不含标定本身）。
"""


def protocol() -> int:
    print(PROTOCOL)
    return 0


def check() -> int:
    ok = True
    for tag, (path, fields, minimum) in FILES.items():
        if not path.exists():
            print(f"[{tag}] 缺文件：{path}")
            ok = False
            continue
        with path.open(encoding="utf-8-sig") as fh:
            rows = list(csv.DictReader(fh))
        missing = [f for f in fields if rows and f not in rows[0]]
        if missing:
            print(f"[{tag}] 缺字段：{missing}")
            ok = False
        elif len(rows) < minimum:
            print(f"[{tag}] 样本 {len(rows)} < 建议 {minimum}")
            ok = False
        else:
            print(f"[{tag}] ✅ {len(rows)} 行，字段齐全")
    return 0 if ok else 1


def analyze() -> int:
    rr = FILES["D3"][0]
    st = FILES["D2"][0]
    rc = 0
    if rr.exists():
        rc |= subprocess.run([sys.executable, str(REPO / "scripts" / "rr_analysis.py"),
                              "--csv", str(rr)]).returncode
    else:
        print(f"缺 {rr.name}，跳过 R&R")
    if st.exists():
        rc |= subprocess.run([sys.executable, str(REPO / "scripts" / "station_compare.py"),
                              "--csv", str(st)]).returncode
    else:
        print(f"缺 {st.name}，跳过站位对照")
    return rc


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--protocol", action="store_true")
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--analyze", action="store_true")
    args = parser.parse_args()
    if args.protocol:
        return protocol()
    if args.check:
        return check()
    if args.analyze:
        return analyze()
    parser.print_help()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
