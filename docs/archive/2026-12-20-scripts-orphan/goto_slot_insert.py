#!/usr/bin/env python3
"""一键到"插槽插入位"（四步链，仅用于空载/目视校位或力控前对位；槽内直行仍需笛卡尔轨迹）。

为什么是四步而不是一步（手册第 87/88/89 条）
--------------------------------------------
师兄链路的物理含义是四个独立步骤，合并任何两步都会让工具斜着蹭槽壁：

    pre_insert  [1.1098, −0.0441, 0.4732]  斜 −10°，高位
      ↓ ① 竖直降 100 mm           （摘下 2026-11-04 追加的额外抬高）
    P0          [1.1098, −0.0441, 0.3732]  斜 −10°
      ↓ ② 沿工具轴降 350 mm        （世界 x 自动增加约 60.8 mm）
    insert      [1.1706, −0.0450, 0.0285]  斜 −10°   ← 插到底**但仍倾斜**
      ↓ ③ 带退让转 +10°            （ΔX≈−5.68 mm / ΔY≈+0.87 mm；原地转平会挤压工件）
    straighten  [1.1649, −0.0441, 0.0285]  平放       ← 最终到位

两个目标可选
------------
    --target derived  （默认）优先读 config 2026-12-01 定案四位姿，缺键时回退 slot_origin 推导
    --target hand     用 runtime/insert_calibration.json 里当前 active_set 手摆位（斜 −10°）

安全（2026-12-01 审计修正）
--------------------------
· 本脚本**不在** `SAFE_TRANSIT_PHASES` 白名单内：保留 0.10 rad/s 硬上限、0.25 s 时间戳地板
  与 25° 自动分段；
· 注意：当前使用 `plan_pose_ik.py` 做关节空间插值，**不得用于夹持工件进入 2 mm 窄槽**
  （持件槽内直行须用笛卡尔直线/力控）；
· 接近类动作默认 0.02 rad/s（所有者 2026-11-26 定），可用 --max-joint-speed / --max-effort-rise 调整；
· 每步失败立即停止，不会带着错误继续下一步。

用法
----
    python3 scripts/goto_slot_insert.py                    # 只规划，打印四步行程
    python3 scripts/goto_slot_insert.py --execute           # 真正动臂
    python3 scripts/goto_slot_insert.py --execute --stop-at insert   # 只到"插到底仍斜"
退出码：0 成功；2 配置/规划失败；4 执行失败。
"""

from __future__ import annotations

import argparse
import json
import pathlib
import subprocess
import sys

import numpy as np

sys.stdout.reconfigure(line_buffering=True)
REPO = pathlib.Path(__file__).resolve().parents[1]
COMMON = REPO / "config" / "tasks" / "common.yaml"
PLANNER = REPO / "scripts" / "plan_pose_ik.py"
EXECUTOR = REPO / "scripts" / "execute_assembly_chunks.py"
PHASE = "goto_slot_insert"
TILT_DEG = -10.0
BACKOFF_M = 0.350          # 沿工具轴后退距离（师兄常数）
EXTRA_Z_M = 0.100          # 额外竖直抬高（所有者 2026-11-04 要求）
# 转正（斜→平）必须带退让（所有者 2026-12-01 目视定案）：
# 2 mm 间隙内"原地转平"会把工件挤压，实测在 x=1.1706 转平后工件被夹紧、
# 退到 x=1.1649 才松开。相对插入位的退让量（世界系，m）：
STRAIGHTEN_RETREAT_XYZ = (-0.0057, 0.0009, 0.0)
STRAIGHTEN_RETREAT_NOTE = ("转平退让 ΔX=-5.7 mm / ΔY=+0.9 mm（2026-12-01 目视定案）。"
                           "原地转平会在 2 mm 间隙内挤压工件。")


def pose_matrix(xyz, quat) -> np.ndarray:
    from scipy.spatial.transform import Rotation as R
    m = np.eye(4)
    m[:3, :3] = R.from_quat(quat).as_matrix()
    m[:3, 3] = np.asarray(xyz, dtype=float)
    return m


def flat_insert_pose() -> tuple[np.ndarray, np.ndarray]:
    """slot_origin × T_S_TCP（2026-12-05 新 TCP 口径）→ 平放插入位。"""
    import yaml
    sys.path.insert(0, str(REPO / "scripts" / "teaching"))
    import pose_math as pm
    cfg = yaml.safe_load(COMMON.read_text(encoding="utf-8"))
    slot = pose_matrix(cfg["slot_origin"], cfg["slot_origin_q"])
    ins = slot @ pm.T_S_TCP
    from scipy.spatial.transform import Rotation as R
    return ins[:3, 3], R.from_matrix(ins[:3, :3]).as_quat()


def tilted_from_flat(pos, quat) -> tuple[np.ndarray, np.ndarray]:
    """平放位绕工件旋转枢轴（T_TCP_PIVOT）共轭旋转 Ry(−10°) → 倾斜插入位。"""
    from scipy.spatial.transform import Rotation as R
    sys.path.insert(0, str(REPO / "scripts" / "teaching"))
    import pose_math as pm
    ins = pose_matrix(pos, quat)
    rot = pm.rotate_around_pivot(ins, TILT_DEG, axis="y")
    return rot[:3, 3], R.from_matrix(rot[:3, :3]).as_quat()


def hand_pose() -> tuple[np.ndarray, np.ndarray]:
    payload = json.loads((REPO / "runtime" / "insert_calibration.json").read_text(encoding="utf-8"))
    poses = payload["sets"][payload.get("active_set", "S02")]["poses"]
    entry = poses.get("insert") or poses.get("straighten")
    if entry is None:
        raise SystemExit("insert_calibration.json 里没有 insert/straighten 位姿")
    return np.asarray(entry["tcp"], dtype=float), np.asarray(entry["quat"], dtype=float)


def chain_from_config() -> list[tuple[str, np.ndarray, np.ndarray]] | None:
    """2026-12-01 起优先使用 config 里**真机定案**的四个位姿。

    定案值来自真机目视确认（插入位斜 10°、转正位平放且带退让），
    比 `slot_origin` 推导更可信（手册第 88 条：插槽会漂移）。
    """
    import yaml
    cfg = yaml.safe_load(COMMON.read_text(encoding="utf-8"))
    keys = ("pre_insert", "insert", "straighten")
    if not all(k in cfg and k + "_q" in cfg for k in keys):
        return None
    out = [("pre_insert", np.asarray(cfg["pre_insert"], float), np.asarray(cfg["pre_insert_q"], float)),
           ("P0", np.asarray(cfg["pre_insert"], float) - np.asarray([0.0, 0.0, EXTRA_Z_M]),
            np.asarray(cfg["pre_insert_q"], float)),
           ("insert", np.asarray(cfg["insert"], float), np.asarray(cfg["insert_q"], float)),
           ("straighten", np.asarray(cfg["straighten"], float), np.asarray(cfg["straighten_q"], float))]
    return out


def chain(target: str) -> list[tuple[str, np.ndarray, np.ndarray]]:
    """返回四步链：[(名称, xyz, quat), ...]。"""
    if target == "derived":
        from_cfg = chain_from_config()
        if from_cfg is not None:
            return from_cfg
    if target == "hand":
        ins_tilted, q_tilted = hand_pose()
        from scipy.spatial.transform import Rotation as R
        sys.path.insert(0, str(REPO / "scripts" / "teaching"))
        import pose_math as pm
        flat = pm.rotate_around_pivot(pose_matrix(ins_tilted, q_tilted), -TILT_DEG, axis="y")
        ins_flat, q_flat = flat[:3, 3], R.from_matrix(flat[:3, :3]).as_quat()
    else:
        ins_flat, q_flat = flat_insert_pose()
        ins_tilted, q_tilted = tilted_from_flat(ins_flat, q_flat)

    tool_z = pose_matrix(ins_tilted, q_tilted)[:3, :3][:, 2]
    p0 = np.asarray(ins_tilted, dtype=float) - tool_z * BACKOFF_M
    pre = p0.copy()
    pre[2] += EXTRA_Z_M
    straighten_xyz = np.asarray(ins_flat, dtype=float) + np.asarray(STRAIGHTEN_RETREAT_XYZ)
    return [
        ("pre_insert", pre, np.asarray(q_tilted)),
        ("P0", p0, np.asarray(q_tilted)),
        ("insert", np.asarray(ins_tilted), np.asarray(q_tilted)),
        ("straighten", straighten_xyz, np.asarray(q_flat)),
    ]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--execute", action="store_true", help="真正移动（默认只规划）")
    parser.add_argument("--target", choices=("derived", "hand"), default="derived")
    parser.add_argument("--max-joint-speed", type=float, default=0.02)
    parser.add_argument("--max-effort", type=float, default=25.0)
    parser.add_argument("--max-effort-rise", type=float, default=0.0)
    parser.add_argument("--stop-at", choices=("pre_insert", "P0", "insert", "straighten"),
                        default="straighten", help="执行到哪一步停（默认走完四步）")
    args = parser.parse_args()

    steps = chain(args.target)
    names = [s[0] for s in steps]
    limit = names.index(args.stop_at)
    print(f"目标 = {args.target}｜走完到 {args.stop_at}｜速度 {args.max_joint_speed} rad/s")
    print(f"执行阶段：{PHASE}（受 0.10 rad/s 硬上限与 25° 分段约束）")
    print(STRAIGHTEN_RETREAT_NOTE + "\n")
    for name, xyz, quat in steps:
        print(f"  {name:12s} xyz={[round(float(v),4) for v in xyz]}  "
              f"quat={[round(float(v),4) for v in quat]}")

    for index, (name, xyz, quat) in enumerate(steps):
        if index > limit:
            break
        plan = REPO / "runtime" / f"plan_goto_insert_{index}_{name}.json"
        print(f"\n===== {index+1}/{limit+1} {name} =====", flush=True)
        planned = subprocess.run(
            [sys.executable, str(PLANNER), *[f"{float(v):.6f}" for v in xyz],
             *[f"{float(v):.6f}" for v in quat], "--ik-seeds", "24",
             "--output", str(plan)],
            capture_output=True, text=True, timeout=300)
        print("\n".join("  " + ln for ln in (planned.stdout or "").strip().splitlines()[-4:]))
        if planned.returncode != 0:
            print(f"  ✗ 规划失败 exit={planned.returncode}，停止")
            return 2
        if not args.execute:
            print("  （未执行；确认后加 --execute）")
            continue
        run = subprocess.run(
            [sys.executable, str(EXECUTOR), str(plan),
             "--max-joint-speed", str(args.max_joint_speed),
             "--max-effort", str(args.max_effort),
             "--max-effort-rise", str(args.max_effort_rise),
             "--goal-tolerance", "0.0005", "--phase", PHASE],
            capture_output=True, text=True, timeout=3600)
        print("\n".join("  " + ln for ln in (run.stdout or "").strip().splitlines()[-4:]))
        if run.returncode != 0:
            print(f"  ✗ 执行失败 exit={run.returncode}，停止")
            return 4
        print("  ✓ 完成")
    print("\n✅ 四步链完成")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
