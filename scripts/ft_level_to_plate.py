#!/usr/bin/env python3
"""把工具轴对齐到实测的接触面法向（先抬高，再原地转姿态）。

法向来源：接触试验的"每 0.1 mm 力增量方向"≈表面法向（--normal 可直接给，默认用上一次数据）。
安全：先沿当前工具轴抬高 --lift-mm，再在抬高处转姿态；不接触时不加 --execute。
"""
from __future__ import annotations
import argparse, json, subprocess, sys
import numpy as np
from scipy.spatial.transform import Rotation as R

N_S_DEFAULT = [-0.312, -0.112, 0.943]     # 2026-12-15 实测（19.4°）


def pose():
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import PoseStamped
    rclpy.init(args=None); n = Node("level"); box = {}
    n.create_subscription(PoseStamped, "/tcp_pose_broadcaster/pose", lambda m: box.setdefault("p", m), 10)
    import time
    t0 = time.time()
    while "p" not in box and time.time() - t0 < 8:
        rclpy.spin_once(n, timeout_sec=0.2)
    p = box["p"].pose
    out = (np.array([p.position.x, p.position.y, p.position.z]),
           R.from_quat([p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]))
    n.destroy_node(); rclpy.shutdown(); return out


def move(xyz, rot: R, allow_flip=True) -> bool:
    q = rot.as_quat()
    plan = "/tmp/ft_level_plan.json"
    cmd = [sys.executable, "scripts/plan_pose_ik.py", *[f"{v:.6f}" for v in xyz],
           *[f"{v:.6f}" for v in q], "--ik-seeds", "32", "--output", plan]
    if allow_flip:
        cmd.append("--allow-flip")
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=600)
    if r.returncode != 0:
        print("  规划失败:", (r.stdout or "")[-200:]); return False
    e = subprocess.run([sys.executable, "scripts/execute_assembly_chunks.py", plan,
                        "--max-joint-speed", "0.05", "--max-effort-rise", "10.0",
                        "--allow-large-move"], capture_output=True, text=True, timeout=900)
    if e.returncode != 0:
        print("  执行失败:", (e.stdout or "")[-260:]); return False
    return True


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--execute", action="store_true")
    ap.add_argument("--lift-mm", type=float, default=40.0)
    ap.add_argument("--normal", default=None, help="传感器系法向 3 个数，逗号分隔")
    a = ap.parse_args()
    n_s = np.array([float(v) for v in a.normal.split(",")]) if a.normal else np.array(N_S_DEFAULT)
    n_s = n_s / np.linalg.norm(n_s)
    xyz, rot = pose()
    a_b = rot.as_matrix()[:, 2]                      # 当前工具轴（基座系）
    n_b = rot.as_matrix() @ n_s                      # 法向（基座系）
    angle = float(np.degrees(np.arccos(np.clip(a_b @ n_b, -1, 1))))
    axis = np.cross(a_b, n_b)
    print(f"当前工具轴 {np.round(a_b,3).tolist()}  法向 {np.round(n_b,3).tolist()}  需转 {angle:.1f}°")
    if angle < 0.5:
        print("已经足够平行（<0.5°），无需调整"); return 0
    R_align = R.from_rotvec(axis / np.linalg.norm(axis) * np.radians(angle))
    new_rot = R_align * rot
    print(f"新工具轴 {(new_rot.as_matrix()[:,2]).round(3).tolist()}（应≈法向）")
    if not a.execute:
        print("（未加 --execute：只计算，不动机械臂）"); return 0
    lift = xyz - a_b * (a.lift_mm / 1000.0)   # 工具轴朝下 → 反向才是抬高
    print(f"[1] 抬高 {a.lift_mm:.0f} mm 到 {np.round(lift,4).tolist()}")
    if not move(lift, rot):
        print("抬高失败，放弃（避免拖动接触面）"); return 4
    print(f"[2] 在抬高处转到与法向平行")
    if not move(lift, new_rot):
        print("转姿态失败，停在抬高位（安全）"); return 5
    print("完成：工具轴已对齐法向")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
