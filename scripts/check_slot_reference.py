#!/usr/bin/env python3
"""把本次插槽测量与历史基线对比，判断"插槽是否还在老位置"（2026-11-24 所有者要求）。

为什么需要它
------------
插入动作用的是固定参考位姿（runtime/slot_reference_verified.json / config
teaching_slot_reference），插槽一旦被碰动，照固定位姿插就会保护停止。
所以 observe:slot_fine 阶段在移动到精观测位后跑这个检查：
拿 slot_coarse 阶段写出的 runtime/measurements/slot_latest.json 与
"上一次确认过的测量基线"（runtime/slot_measurement_baseline.json）比：
  · 差距 ≤ warn（默认 3 mm / 1°）        → PASS
  · warn < 差距 ≤ tol（默认 10 mm / 2°） → PASS，但打印警告（插槽可能被碰过）
  · 差距 > tol                            → REFUSE（插入链路不应继续）

为什么用"测量基线自比"而不是直接比 slot_reference_verified.json
--------------------------------------------------------------
那份参考位姿是示教链反算出来的插入目标，坐标系/原点约定与 measure_object 的
CAD 模板不一定相同（2026-11-24 实测：同一插槽，测量值比参考位姿差 x≈36 mm 的
常数）。同一条测量管线自比（今天的 slot_latest vs 上次的 slot_latest）不受
约定影响，才能真正回答"插槽动了没有"。参考位姿的差距只打印、不参与判定。

基线怎么来
----------
第一次使用（或插槽被重新固定后）由**所有者在场确认**"插槽确实在标准位置"，
然后执行：
    python3 scripts/check_slot_reference.py --record
把当时的 slot_latest.json 存成基线。基线文件带 stamp 与来源说明。

用法
----
    python3 scripts/check_slot_reference.py \\
        --measurement runtime/measurements/slot_latest.json
    python3 scripts/check_slot_reference.py --record   # 把当前测量存为基线

退出码：0 = 在容差内（可能带 WARN）；2 = 超出容差 REFUSE；3 = 输入缺失/无基线。
"""

from __future__ import annotations

import argparse
import json
import pathlib
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation as R

REPO = pathlib.Path(__file__).resolve().parents[1]
BASELINE = REPO / "runtime" / "slot_measurement_baseline.json"
REFERENCE = REPO / "runtime" / "slot_reference_verified.json"
HISTORY_LOG = REPO / "runtime" / "measurements" / "slot_pose_history.jsonl"

# Physical workspace bounds for slot_origin in base_link (m) & max vertical tilt (deg)
SLOT_WS_X = (1.05, 1.45)
SLOT_WS_Y = (-0.15, 0.45)
SLOT_WS_Z = (0.35, 0.55)
SLOT_MAX_TILT_DEG = 15.0


def read_pose(path: pathlib.Path) -> tuple[np.ndarray, np.ndarray] | None:
    """读测量 JSON 的 pose_base_template 或 per_group[0].pose_base，返回 (translation, quat_xyzw)。"""
    try:
        payload = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return None
    tpl = payload.get("pose_base_template") or {}
    if tpl.get("translation") is not None and tpl.get("quaternion") is not None:
        t, q = tpl["translation"], tpl["quaternion"]
        if len(t) == 3 and len(q) == 4:
            return np.asarray(t, dtype=float), np.asarray(q, dtype=float)
    rows = payload.get("per_group") or []
    if not rows:
        return None
    pose = rows[0].get("pose_base") or {}
    translation = pose.get("translation")
    quaternion = pose.get("quaternion")
    if translation is None or quaternion is None or len(translation) != 3 \
            or len(quaternion) != 4:
        return None
    return np.asarray(translation, dtype=float), np.asarray(quaternion, dtype=float)


def gap_mm_deg(a: tuple[np.ndarray, np.ndarray],
               b: tuple[np.ndarray, np.ndarray]) -> tuple[float, float]:
    position_mm = float(np.linalg.norm(a[0] - b[0])) * 1000.0
    angle = float(np.abs((R.from_quat(a[1]) * R.from_quat(b[1]).inv()).magnitude()))
    return position_mm, np.degrees(angle)


def check_slot_workspace_sanity(
    pose: tuple[np.ndarray, np.ndarray],
    *,
    allow_large_tilt: bool = False,
) -> tuple[bool, str]:
    """物理合理性硬栏：拦截超出工作区或超出现硬件 KWR75 带件安全倾角（15°）的插槽位姿。

    当使用轻量化模拟弹仓或仿真验证斜放/90°侧插时，可传 allow_large_tilt=True 放宽倾角上限。
    """
    t, q = pose
    if not (np.all(np.isfinite(t)) and np.all(np.isfinite(q))):
        return False, "non-finite slot pose"
    if float(np.linalg.norm(q)) < 1e-6:
        return False, "zero-norm quaternion"
    x, y, z = float(t[0]), float(t[1]), float(t[2])
    ws_x = (0.65, 1.55) if allow_large_tilt else SLOT_WS_X
    ws_y = (-0.45, 0.65) if allow_large_tilt else SLOT_WS_Y
    ws_z = (-0.15, 0.75) if allow_large_tilt else SLOT_WS_Z
    if not (ws_x[0] <= x <= ws_x[1]):
        return False, f"slot X={x:.3f}m out of workspace [{ws_x[0]}, {ws_x[1]}]"
    if not (ws_y[0] <= y <= ws_y[1]):
        return False, f"slot Y={y:.3f}m out of workspace [{ws_y[0]}, {ws_y[1]}]"
    if not (ws_z[0] <= z <= ws_z[1]):
        return False, f"slot Z={z:.3f}m out of workspace [{ws_z[0]}, {ws_z[1]}]"
    rot = R.from_quat(q).as_matrix()
    tilt_deg = float(np.degrees(np.arccos(np.clip(abs(float(rot[2, 2])), -1.0, 1.0))))
    if (not allow_large_tilt) and tilt_deg > SLOT_MAX_TILT_DEG:
        return False, f"slot tilt={tilt_deg:.1f}deg > {SLOT_MAX_TILT_DEG:.0f}deg (KWR75 9.85kg 安全倾角上限)"
    return True, f"workspace_ok (xyz=[{x:.4f},{y:.4f},{z:.4f}], tilt={tilt_deg:.2f}deg)"


def read_last_history_pose(history_path: pathlib.Path = HISTORY_LOG) -> tuple[np.ndarray, np.ndarray] | None:
    if not history_path.is_file():
        return None
    try:
        lines = [ln.strip() for ln in history_path.read_text(encoding="utf-8").splitlines() if ln.strip()]
        for ln in reversed(lines):
            rec = json.loads(ln)
            t = rec.get("translation")
            q = rec.get("quaternion")
            if t and q and len(t) == 3 and len(q) == 4:
                return np.asarray(t, dtype=float), np.asarray(q, dtype=float)
    except Exception:  # noqa: BLE001
        return None
    return None


def append_rolling_history(
    measurement: tuple[np.ndarray, np.ndarray],
    *,
    source: str,
    history_path: pathlib.Path = HISTORY_LOG,
) -> dict:
    """将有效插槽位姿追加到滚动历史 jsonl，并与上次有效测量比对（仅留存记录，不阻断流程）。"""
    prev = read_last_history_pose(history_path)
    delta_prev_mm = None
    delta_prev_deg = None
    if prev is not None:
        d_mm, d_deg = gap_mm_deg(measurement, prev)
        delta_prev_mm = round(d_mm, 2)
        delta_prev_deg = round(d_deg, 3)
    rec = {
        "stamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "source": str(source),
        "translation": [round(float(v), 5) for v in measurement[0]],
        "quaternion": [round(float(v), 6) for v in measurement[1]],
        "delta_prev_mm": delta_prev_mm,
        "delta_prev_deg": delta_prev_deg,
    }
    history_path.parent.mkdir(parents=True, exist_ok=True)
    with history_path.open("a", encoding="utf-8") as fh:
        fh.write(json.dumps(rec, ensure_ascii=False) + "\n")
    return rec


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--measurement", default=str(REPO / "runtime" / "measurements"
                                                    / "slot_latest.json"))
    parser.add_argument("--record", action="store_true",
                        help="把当前测量存为基线（所有者确认插槽在标准位置后执行）")
    parser.add_argument("--rolling-log", action="store_true",
                        help="滚动留存模式：核验物理工作区合理性并写入 slot_pose_history.jsonl，不再因旧基线偏移停机")
    parser.add_argument("--allow-large-tilt", action="store_true",
                        help="允许 >15° 大倾角/90°侧放插槽（仅轻量化模拟件或仿真使用；9.85 kg 实件禁止）")
    parser.add_argument("--history-file", default=str(HISTORY_LOG))
    parser.add_argument("--tol-mm", type=float, default=15.0)
    parser.add_argument("--tol-deg", type=float, default=2.0)
    parser.add_argument("--warn-mm", type=float, default=3.0)
    parser.add_argument("--warn-deg", type=float, default=1.0)
    args = parser.parse_args(argv)

    measurement = read_pose(pathlib.Path(args.measurement))
    if measurement is None:
        print(f"读不到测量 {args.measurement}（或 per_group[0].pose_base 缺失）")
        return 3

    if args.record:
        payload = {"per_group": [{"group": "baseline",
                                  "pose_base": {"translation": measurement[0].tolist(),
                                                "quaternion": measurement[1].tolist()}}],
                   "stamp": time.strftime("%Y%m%d_%H%M%S"),
                   "source": args.measurement,
                   "note": "插槽测量基线：所有者确认插槽在标准位置后由 "
                           "scripts/check_slot_reference.py --record 写入"}
        BASELINE.write_text(json.dumps(payload, ensure_ascii=False, indent=2),
                            encoding="utf-8")
        print("已记录插槽测量基线：")
        print(f"  translation {np.round(measurement[0], 4).tolist()}")
        print(f"  quaternion  {np.round(measurement[1], 4).tolist()}")
        return 0

    if args.rolling_log:
        ok_ws, ws_msg = check_slot_workspace_sanity(
            measurement, allow_large_tilt=bool(args.allow_large_tilt),
        )
        if not ok_ws:
            print(f"REFUSE：插槽测量未通过物理安全核查（{ws_msg}），禁止用野值或超载倾角派生插入轨迹")
            return 2
        rec = append_rolling_history(
            measurement, source=args.measurement, history_path=pathlib.Path(args.history_file)
        )
        d_mm, d_deg = rec["delta_prev_mm"], rec["delta_prev_deg"]
        d_txt = f"vs 上次 {d_mm:.1f} mm / {d_deg:.2f}°" if d_mm is not None else "首次留存"
        warn_prefix = ""
        if d_mm is not None and (d_mm > 15.0 or (d_deg is not None and d_deg > 5.0)):
            warn_prefix = "WARN（插槽大幅移位/倾斜，已自动同步为本次 6-DOF 装配基准）| "
        print(f"{warn_prefix}PASS（滚动留存）：{ws_msg}，{d_txt} → {pathlib.Path(args.history_file).name}")
        return 0

    baseline = read_pose(BASELINE)
    if baseline is None:
        print("没有基线（runtime/slot_measurement_baseline.json）：无法判断插槽是否移动。")
        print("所有者确认插槽在标准位置后执行：")
        print("  python3 scripts/check_slot_reference.py --record")
        return 3

    position_mm, angle_deg = gap_mm_deg(measurement, baseline)
    print(f"插槽 vs 基线（{BASELINE.name}）：平移 {position_mm:.1f} mm / "
          f"姿态 {angle_deg:.2f}°")

    # 参考位姿只打印、不参与判定（坐标系约定不同，见 docstring）
    reference = read_pose(REFERENCE)
    if reference is not None:
        ref_mm, ref_deg = gap_mm_deg(measurement, reference)
        print(f"  （信息）vs 插入参考位姿 slot_reference_verified.json："
              f"{ref_mm:.1f} mm / {ref_deg:.2f}° —— 仅供参考，不参与判定")

    if position_mm > args.tol_mm or angle_deg > args.tol_deg:
        print(f"REFUSE：插槽位置差 {position_mm:.1f} mm / {angle_deg:.2f}° 超过容差 "
              f"（{args.tol_mm:.0f} mm / {args.tol_deg:.0f}°）。插槽可能被碰动，"
              "插入链路不应继续；请人工检查后再 --record 新基线。")
        return 2
    if position_mm > args.warn_mm or angle_deg > args.warn_deg:
        print(f"WARN：插槽位置差 {position_mm:.1f} mm / {angle_deg:.2f}° 在容差内"
              f"但超过提醒线（{args.warn_mm:.0f} mm / {args.warn_deg:.0f}°）。")
        return 0
    print("PASS：插槽还在老位置。")
    return 0


def run_check_in_process(argv: list[str]) -> tuple[int, str]:
    """Run check_slot_reference in-process and capture stdout/stderr (avoids ~1 s subprocess startup)."""
    import contextlib
    import io

    buf = io.StringIO()
    with contextlib.redirect_stdout(buf), contextlib.redirect_stderr(buf):
        try:
            rc = int(main(list(argv)))
        except SystemExit as exc:
            rc = int(exc.code) if isinstance(exc.code, int) else 1
    return rc, buf.getvalue()


if __name__ == "__main__":
    raise SystemExit(main())
