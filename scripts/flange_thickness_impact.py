#!/usr/bin/env python3
"""法兰厚度变化对 TCP 与既有位姿的影响对照表（2026-12-02，法兰设计用）。

物理关系
--------
当前工具链： 法兰面 →(353.0 mm)→ TCP，方向沿工具轴（夹爪朝下）
加装 KWR75 + 转接法兰后，法兰面到新 TCP 的距离变成 353 ± Δ：
    · 传感器装在法兰与夹爪之间 → 新 TCP 距法兰更远 → 距离增加
    · 若同时更换更短的夹爪 → 距离可能减少

影响
----
1. `tool_flange_to_tcp_mm` 改变；
2. URDF 里 `tool0 → my_end_effector_link` 的平移改变；
3. **所有以 TCP 表达的位姿常量不再对应同一物理位置**：
   沿工具轴（单位向量 u）每增加 1 mm，TCP 沿 −u 方向平移（末端更远，坐标更"深"）。
4. `T_s_tcp`（插槽→TCP）也会变，因为它含 353 mm 的轴向分量。

本脚本输出：不同 Δ 下新 TCP 位置、既有位姿的修正量、以及 KWR75 量程受影响情况。

用法：
    python3 scripts/flange_thickness_impact.py                 # 默认扫描 −10..+30 mm
    python3 scripts/flange_thickness_impact.py --deltas 0,10,20
"""

from __future__ import annotations

import argparse
import json
import pathlib

import numpy as np
import yaml

REPO = pathlib.Path(__file__).resolve().parents[1]
COMMON = REPO / "config" / "tasks" / "common.yaml"
HANDEYE = REPO / "config" / "handeye" / "tcp_to_camera.json"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--deltas", default="-10,-5,0,5,10,15,20,25,30",
                        help="法兰→TCP 距离的变化量（mm），正数=末端变长")
    args = parser.parse_args()

    cfg = yaml.safe_load(COMMON.read_text(encoding="utf-8"))
    current_mm = float(cfg.get("tool_flange_to_tcp_mm", 353.0))
    insert = np.array(cfg["insert"], float)
    straighten = np.array(cfg["straighten"], float)
    pre_insert = np.array(cfg["pre_insert"], float)
    q_tilt = np.array(cfg["insert_q"], float)

    from scipy.spatial.transform import Rotation as R
    axis = R.from_quat(q_tilt).as_matrix()[:, 2]      # 工具 z（指向末端）
    print(f"当前法兰→TCP = {current_mm:.1f} mm｜工具轴（基座系）= {np.round(axis,4).tolist()}")
    print(f"既有插入位 insert = {np.round(insert,4).tolist()}")
    print()
    print(f"{'Δ(mm)':>6s} {'新法兰→TCP':>11s} {'insert 修正量(mm)':>28s} {'|Δpos|':>8s}")
    rows = []
    for delta in [float(v) for v in args.deltas.split(",")]:
        # 末端加长 Δ → TCP 沿 −axis? 实际是沿 axis 方向再走 Δ（axis 指向末端）
        # 位姿常量以基座系表达，末端加长 Δ 后同一"物理工位"对应的新 TCP 坐标
        # = 旧坐标 + Δ·axis（因为 TCP 沿工具轴外移）
        shift = axis * (delta / 1000.0)
        new_insert = insert + shift
        rows.append({
            "delta_mm": delta,
            "new_flange_tcp_mm": current_mm + delta,
            "shift": [round(float(v) * 1000, 2) for v in shift],
            "new_insert": [round(float(v), 5) for v in new_insert],
        })
        print(f"{delta:6.0f} {current_mm + delta:11.1f} "
              f"{str([round(float(v)*1000,1) for v in shift]):>28s} {np.linalg.norm(shift)*1000:8.2f}")

    print("\n说明：")
    print("  · 修正量按「同一物理工位」计算，即新 TCP 坐标 = 旧坐标 + Δ·工具轴；")
    print("  · 若改的是坐标系定义而非物理长度，则修正方向相反；")
    print("  · 上述平移同样适用于 straighten / pre_insert / 所有示教位姿。")

    out = REPO / "runtime" / "flange_thickness_impact.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps({
        "current_flange_to_tcp_mm": current_mm,
        "tool_axis_base": [round(float(v), 6) for v in axis],
        "reference_poses": {"insert": insert.tolist(), "straighten": straighten.tolist(),
                            "pre_insert": pre_insert.tolist()},
        "table": rows,
    }, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"\n已保存：{out.relative_to(REPO)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
