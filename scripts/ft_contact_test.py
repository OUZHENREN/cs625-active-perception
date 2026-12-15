#!/usr/bin/env python3
"""六维力静态接触试验：沿工具 −Z 逐级下压/回抬，测力-位移线性与迟滞。

安全约束（写死在脚本里，不可绕过）：
  · 每步都是"规划 → 检查 → 执行 → 读力"，单步 0.2 mm；
  · **力超过 --max-force-n 立即停止**，不再继续下压；
  · 执行速度 0.005 m/s（插入段速度），effort 看门狗基线 +4；
  · 不加 --execute 只打印计划，不动机械臂。

用法：
    python3 scripts/ft_contact_test.py                       # 只演算
    python3 scripts/ft_contact_test.py --execute --i-understand-this-contacts
产物：runtime/ft_contact_test_<时间>.csv（每级一行：方向/深度/6 分量）
"""
from __future__ import annotations
import argparse, csv, json, pathlib, subprocess, sys, time
import numpy as np
from scipy.spatial.transform import Rotation as R

REPO = pathlib.Path(__file__).resolve().parents[1]
READ = r"C:\Users\Public\ft_read.ps1"


def read_mean(ms: int = 800) -> np.ndarray:
    r = subprocess.run(["powershell.exe", "-NoProfile", "-ExecutionPolicy", "Bypass",
                        "-File", READ, "-Port", "COM7", "-Baud", "460800", "-Ms", str(ms)],
                       capture_output=True, timeout=120)
    d = json.loads(r.stdout.decode("utf-8", errors="replace").strip().splitlines()[-1])
    return np.array(d["mean"], float)


def current_pose():
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import PoseStamped
    rclpy.init(args=None); n = Node("ft_contact"); box = {}
    n.create_subscription(PoseStamped, "/tcp_pose_broadcaster/pose",
                          lambda m: box.setdefault("p", m), 10)
    t0 = time.time()
    while "p" not in box and time.time() - t0 < 8:
        rclpy.spin_once(n, timeout_sec=0.2)
    p = box["p"].pose
    out = (np.array([p.position.x, p.position.y, p.position.z]),
           np.array([p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]))
    n.destroy_node(); rclpy.shutdown(); return out


def move_to(xyz, quat) -> bool:
    plan = "/tmp/ft_contact_plan.json"
    r = subprocess.run([sys.executable, "scripts/plan_pose_ik.py",
                        *[f"{v:.6f}" for v in xyz], *[f"{v:.6f}" for v in quat],
                        "--ik-seeds", "24", "--output", plan],
                       capture_output=True, text=True, timeout=600)
    if r.returncode != 0:
        print("  规划失败:", (r.stdout or "")[-160:]); return False
    e = subprocess.run([sys.executable, "scripts/execute_assembly_chunks.py", plan,
                        "--max-joint-speed", "0.05", "--max-effort-rise", "4.0"],
                       capture_output=True, text=True, timeout=900)
    if e.returncode != 0:
        print("  执行失败:", (e.stdout or "")[-200:]); return False
    return True


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--execute", action="store_true")
    ap.add_argument("--i-understand-this-contacts", action="store_true")
    ap.add_argument("--step-mm", type=float, default=0.2)
    ap.add_argument("--depth-mm", type=float, default=1.0)
    ap.add_argument("--max-force-n", type=float, default=10.0)
    ap.add_argument("--settle-s", type=float, default=1.5)
    ap.add_argument("--approach", dest="approach", action="store_true", default=True,
                    help="先沿 −Z 逐级下降直到接触（默认开）")
    ap.add_argument("--no-approach", dest="approach", action="store_false")
    ap.add_argument("--approach-step-mm", type=float, default=2.0)
    ap.add_argument("--contact-n", type=float, default=1.5, help="判定接触的 |Fz| 阈值")
    ap.add_argument("--max-approach-mm", type=float, default=600.0)
    a = ap.parse_args()

    levels = []
    d = 0.0
    while d < a.depth_mm - 1e-9:
        d = min(a.depth_mm, d + a.step_mm)
        levels.append(round(d, 3))
    # 下行：0.2→1.0；上行：1.0→0.2→0（从最深往回抬）
    seq = [("down", v) for v in levels] + [("up", v) for v in (sorted(levels, reverse=True) + [0.0])]
    print(f"步长 {a.step_mm} mm，深度 {a.depth_mm} mm，共 {len(seq)} 段；"
          f"力上限 {a.max_force_n} N")
    for direction, depth in seq:
        print(f"  {direction:4s} {depth:+.1f} mm")
    if not a.execute:
        print("（未加 --execute：只演算，不动机械臂）"); return 0
    if not a.i_understand_this_contacts:
        print("拒绝：这会与工件/台面接触，必须显式加 --i-understand-this-contacts"); return 3

    xyz0, quat0 = current_pose()
    tool_z = R.from_quat(quat0).as_matrix()[:, 2]      # 工具 +Z（基座系）
    base = xyz0
    approach_info = None
    if a.approach:
        print(f"[找面] 沿 −Z 每 {a.approach_step_mm} mm 下降，|Fz|≥{a.contact_n} N 视为接触，"
              f"最多 {a.max_approach_mm} mm")
        depth = 0.0
        while depth < a.max_approach_mm:
            depth += a.approach_step_mm
            target = base - tool_z * (depth / 1000.0)
            if not move_to(target, quat0):
                print("  找面中途规划失败，停止"); return 4
            time.sleep(0.4)
            m = read_mean(400)
            if depth % 20 < 1e-9 or abs(m[2]) >= a.contact_n:
                print(f"  depth {depth:5.1f} mm  Fz {m[2]:+6.2f} N")
            if abs(m[2]) >= a.contact_n:
                base = target
                approach_info = depth
                print(f"[找面] 接触于 depth={depth:.1f} mm（Fz {m[2]:+.2f} N），以此为精细扫描起点")
                break
            if abs(m[2]) > a.max_force_n:
                print(f"  ⚠ |Fz|={abs(m[2]):.1f} N 超限，停止"); return 5
        if approach_info is None:
            print("未在行程内检测到接触，停止"); return 5
    out = REPO / "runtime" / f"ft_contact_test_{time.strftime('%Y%m%d_%H%M%S')}.csv"
    out.parent.mkdir(parents=True, exist_ok=True)
    rows = []
    try:
        for direction, depth in seq:
            # 目标 = 起点沿工具 −Z 位移 depth（上下行都用绝对值 depth，深度一致便于对比迟滞）
            target = base - tool_z * (depth / 1000.0)
            print(f"[{direction}] 目标 depth={depth:.1f} mm")
            if not move_to(target, quat0):
                print("  跳过后续"); break
            time.sleep(a.settle_s)
            m = read_mean(800)
            rows.append([direction, depth] + [round(v, 4) for v in m])
            print(f"  F = {[round(v, 2) for v in m[:3]]}  M = {[round(v, 3) for v in m[3:]]}")
            if abs(m[2]) > a.max_force_n:
                print(f"  ⚠ |Fz|={abs(m[2]):.1f} N 超过上限 {a.max_force_n} N，立即停止")
                break
    finally:
        with open(out, "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(["direction", "depth_mm", "fx", "fy", "fz", "mx", "my", "mz"])
            w.writerows(rows)
        print("已写", out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
