#!/usr/bin/env python3
"""第 3 章四批数据的采集清单、自动追加记录桥、格式校验与一键分析入口。

定位说明：
    真机换位/摆件须有人在场逐步确认；本脚本补齐“测量 JSON → CSV”记录桥与校验分析：
    · --protocol   打印第 3 章（D1/D2/D3/D4）完整采集协议、独立站位表与操作命令
    · --log-d2     读取 measure_object.py 输出 JSON，自动追加写入 ch3_station_compare.csv
    · --log-d3     读取 measure_object.py 输出 JSON，自动追加写入 ch3_rr.csv（同时留存 x/y/z/yaw）
    · --check      校验三批必选 CSV 的表头、样本量及 D3 多会话再现性条件
    · --analyze    依次调用 handeye_compare.py / station_compare.py / rr_analysis.py

四批数据（详见 docs/plans/2026-12_PLAN_CH3_VISION_DATA.md）：
    D1 手眼标定与留出验证  ≥15 标定 + 15–20 留出位姿     → runtime/ch3_handeye_holdout.csv
    D2 站位对照            5 独立 TCP 站位 × 2 模式 × 3 重复 → runtime/ch3_station_compare.csv
    D3 Gage R&R / MSA      5 位置 × 2 独立会话 × 3 重复   → runtime/ch3_rr.csv
    D4 简化外部遮挡(O2-mini) 0@20261120 × {0,30,50}% × 3  → runtime/ch3_occlusion.csv
"""

from __future__ import annotations

import argparse
import csv
import json
import pathlib
import subprocess
import sys

REPO = pathlib.Path(__file__).resolve().parents[1]
D1_FIELDS = (
    ["pose_id"]
    + [f"ee_{k:02d}" for k in range(12)]
    + [f"ct_{k:02d}" for k in range(12)]
    + ["holdout"]
)
D2_FIELDS = [
    "station", "mode", "repeat", "coverage", "repeatability_mm",
    "rotation_deg", "duration_s", "accepted", "failure_mode",
]
D3_FIELDS = ["part", "operator", "trial", "value", "x_mm", "y_mm", "z_mm", "yaw_deg"]
D2_STATIONS = ("-44@20261120", "-29@20261120", "-9@20261120", "0@20261120", "+18@20261120")

FILES = {
    "D1": (REPO / "runtime" / "ch3_handeye_holdout.csv", D1_FIELDS, 30),
    "D2": (REPO / "runtime" / "ch3_station_compare.csv",
           ["station", "mode", "repeat", "coverage", "repeatability_mm", "duration_s", "accepted"], 30),
    "D3": (REPO / "runtime" / "ch3_rr.csv", ["part", "operator", "trial", "value"], 30),
}

PROTOCOL = """第 3 章数据采集清单（2026-12-01 审计升级版，补齐统计功效、再现性与遮挡实证）

[D2] 站位标称 vs 局部优化对照（3.5；建议拆相机前优先采）—— 约 1.5–2 h
     锁定 5 个独立 TCP 站位（彻底避开 +18/+23/+27 共用同一 TCP）：
       -44@20261120 | -29@20261120 | -9@20261120 | 0@20261120 | +18@20261120
     每站 × {nominal, optimized} × 3 次重复 = 30 次（每条件 n=3 可算稳健中位与极差）
     单次执行流：
       ① 摆件粗测：python3 scripts/measure_object.py --preset workpiece --stage coarse --out runtime/m_coarse.json
       ② 算局部优化位：python3 scripts/local_view_optimizer.py --station <站位> --workpiece-pose-json runtime/m_coarse.json --with-table
       ③ 标称/优化各精测 3 次并入表：
          python3 scripts/collect_ch3.py --log-d2 --station <站位> --mode nominal --repeat 1 --json runtime/m_fine.json --duration-s 48
     输出 → runtime/ch3_station_compare.csv

[D3] Gage R&R / MSA（3.6；与 D2 同批采）—— 约 1.5–2 h
     **5 个位置 × 2 个独立会话（重摆/重上电）× 3 次重复 = 30 次**
     （总测次与 10×1×3 相同，但可同时量化重复性 σ_repeat 与再现性 σ_repro，避免回避跨会话漂移）
     单次入表：
       python3 scripts/collect_ch3.py --log-d3 --part P1 --operator S1 --trial 1 --json runtime/m_fine.json --axis x
     输出 → runtime/ch3_rr.csv（同时留存 x_mm/y_mm/z_mm/yaw_deg，后续可按各轴分别跑 rr_analysis.py）

[D4] 简化外部遮挡实证 O2-mini（3.5 坐实题目“遮挡”，强烈建议顺手采）—— 约 20 min
     0@20261120 站位 × 挡板遮挡 {0%, 30%, 50%} × 3 次重复 = 9 次（30% 失败时切相邻站位验证恢复）
     输出 → runtime/ch3_occlusion.csv

[D1] 手眼标定与留出验证（3.1；KWR75 装机 + 手眼重标定完成后立即采）—— 约 35–50 min
     标定位姿 ≥15 个（holdout=0）+ 物理留出位姿 15–20 个（holdout=1）
     录制：python3 scripts/verify_handeye_board.py --record fit_01 --squares 12x9 --square-mm 25
     导出：python3 scripts/verify_handeye_board.py --export-csv runtime/ch3_handeye_holdout.csv --fit runtime/board_fit_*.npz --holdout runtime/board_ho_*.npz
     分析：python3 scripts/handeye_compare.py --csv runtime/ch3_handeye_holdout.csv --method all
"""


def _append_csv(path: pathlib.Path, fields: list[str], row: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if not path.exists():
        with path.open("w", newline="", encoding="utf-8-sig") as fh:
            csv.DictWriter(fh, fieldnames=fields).writeheader()
    with path.open("a", newline="", encoding="utf-8") as fh:
        csv.DictWriter(fh, fieldnames=fields).writerow(row)


def log_d2(args) -> int:
    payload = json.loads(pathlib.Path(args.json).read_text(encoding="utf-8"))
    rep = payload.get("repeatability") or {}
    accepted = str(payload.get("verdict", "")).upper() == "OK"
    reasons = payload.get("reasons") or []
    failure_mode = args.failure_mode or ("" if accepted else "; ".join(str(r) for r in reasons) or "verdict_refuse")
    row = {
        "station": args.station,
        "mode": args.mode,
        "repeat": str(args.repeat),
        "coverage": "" if payload.get("coverage_median") is None else f"{float(payload['coverage_median']):.4f}",
        "repeatability_mm": "" if rep.get("translation_mm") is None else f"{float(rep['translation_mm']):.3f}",
        "rotation_deg": "" if rep.get("rotation_deg") is None else f"{float(rep['rotation_deg']):.4f}",
        "duration_s": "" if args.duration_s is None else f"{float(args.duration_s):.1f}",
        "accepted": "True" if accepted else "False",
        "failure_mode": failure_mode,
    }
    target = args.out or FILES["D2"][0]
    _append_csv(target, D2_FIELDS, row)
    print(f"[D2] 已写入 {target}：{row}")
    return 0


def log_d3(args) -> int:
    payload = json.loads(pathlib.Path(args.json).read_text(encoding="utf-8"))
    centre = payload.get("pose_base_centre_mm")
    if not centre or len(centre) < 3:
        raise SystemExit(f"{args.json} 缺少 pose_base_centre_mm，无法写入 D3")
    x_mm, y_mm, z_mm = (float(centre[0]), float(centre[1]), float(centre[2]))
    yaw = payload.get("workpiece_yaw_deg")
    yaw_val = "" if yaw is None else f"{float(yaw):.4f}"
    axis_map = {"x": x_mm, "y": y_mm, "z": z_mm, "yaw": float(yaw) if yaw is not None else 0.0}
    row = {
        "part": args.part,
        "operator": args.operator,
        "trial": str(args.trial),
        "value": f"{axis_map[args.axis]:.4f}",
        "x_mm": f"{x_mm:.4f}",
        "y_mm": f"{y_mm:.4f}",
        "z_mm": f"{z_mm:.4f}",
        "yaw_deg": yaw_val,
    }
    target = args.out or FILES["D3"][0]
    _append_csv(target, D3_FIELDS, row)
    print(f"[D3] 已写入 {target}（主列 value={args.axis}）：{row}")
    return 0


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
            reader = csv.DictReader(fh)
            header = list(reader.fieldnames or [])
            rows = list(reader)
        missing = [f for f in fields if f not in header]
        if missing:
            print(f"[{tag}] 缺字段（共 {len(missing)} 项）：{missing[:6]}")
            ok = False
        elif len(rows) < minimum:
            print(f"[{tag}] 样本 {len(rows)} < 建议 {minimum}")
            ok = False
        else:
            extra = ""
            if tag == "D3":
                ops = {r["operator"].strip() for r in rows if r.get("operator")}
                if len(ops) < 2:
                    extra = "  ⚠ 仅 1 个会话/operator（无再现性估计，建议补第 2 会话）"
            print(f"[{tag}] ✅ {len(rows)} 行，字段齐全{extra}")
    d4 = REPO / "runtime" / "ch3_occlusion.csv"
    if d4.exists():
        with d4.open(encoding="utf-8-sig") as fh:
            n_d4 = sum(1 for _ in csv.DictReader(fh))
        print(f"[D4] ✅ 简化外部遮挡记录 {n_d4} 行")
    else:
        print(f"[D4] 提示：未发现 {d4.name}（建议补 9 次简化挡板遮挡坐实题目）")
    return 0 if ok else 1


def analyze() -> int:
    d1, d2, d3 = FILES["D1"][0], FILES["D2"][0], FILES["D3"][0]
    rc = 0
    if d1.exists():
        print("=== D1 手眼标定对比 ===")
        rc |= subprocess.run([sys.executable, str(REPO / "scripts" / "handeye_compare.py"),
                              "--csv", str(d1), "--method", "all"]).returncode
    else:
        print(f"缺 {d1.name}，跳过手眼对比")
    if d2.exists():
        print("\n=== D2 站位对照 ===")
        rc |= subprocess.run([sys.executable, str(REPO / "scripts" / "station_compare.py"),
                              "--csv", str(d2)]).returncode
    else:
        print(f"缺 {d2.name}，跳过站位对照")
    if d3.exists():
        print("\n=== D3 Gage R&R ===")
        rc |= subprocess.run([sys.executable, str(REPO / "scripts" / "rr_analysis.py"),
                              "--csv", str(d3)]).returncode
    else:
        print(f"缺 {d3.name}，跳过 R&R")
    return rc


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--protocol", action="store_true")
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--analyze", action="store_true")
    parser.add_argument("--log-d2", action="store_true", help="将一次 measure_object JSON 追加写入 D2 CSV")
    parser.add_argument("--log-d3", action="store_true", help="将一次 measure_object JSON 追加写入 D3 CSV")
    parser.add_argument("--json", help="measure_object.py 输出 JSON 路径")
    parser.add_argument("--out", type=pathlib.Path, default=None, help="可选：覆盖默认输出 CSV 路径")
    parser.add_argument("--station", help="D2 站位名，如 0@20261120")
    parser.add_argument("--mode", choices=("nominal", "optimized"), help="D2 模式")
    parser.add_argument("--repeat", type=int, help="D2 重复号 1..3")
    parser.add_argument("--duration-s", type=float, default=None, help="D2 单次耗时（s）")
    parser.add_argument("--failure-mode", default="", help="D2 失败分类（可选）")
    parser.add_argument("--part", help="D3 位置编号，如 P1")
    parser.add_argument("--operator", help="D3 会话/操作员编号，如 S1/S2")
    parser.add_argument("--trial", type=int, help="D3 重复号 1..3")
    parser.add_argument("--axis", choices=("x", "y", "z", "yaw"), default="x", help="D3 主分析分量")
    args = parser.parse_args()

    if args.protocol:
        return protocol()
    if args.log_d2:
        if not (args.json and args.station and args.mode and args.repeat is not None):
            raise SystemExit("--log-d2 需要 --json --station --mode --repeat")
        return log_d2(args)
    if args.log_d3:
        if not (args.json and args.part and args.operator and args.trial is not None):
            raise SystemExit("--log-d3 需要 --json --part --operator --trial")
        return log_d3(args)
    if args.check:
        return check()
    if args.analyze:
        return analyze()
    parser.print_help()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
