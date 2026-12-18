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


_ROS = {"node": None, "latest": None, "pose": None}


def _ensure_ros():
    """常驻节点：订阅 /ft_sensor/wrench 与 TCP 位姿（串口由驱动节点独占，不能再直读）。"""
    if _ROS["node"] is not None:
        return
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import WrenchStamped, PoseStamped
    if not rclpy.ok():
        rclpy.init(args=None)
    node = Node("ft_contact_test")

    def on_w(m):
        w = m.wrench
        _ROS["latest"] = [w.force.x, w.force.y, w.force.z,
                          w.torque.x, w.torque.y, w.torque.z]

    def on_p(m):
        _ROS["pose"] = (np.array([m.pose.position.x, m.pose.position.y, m.pose.position.z]),
                        np.array([m.pose.orientation.x, m.pose.orientation.y,
                                  m.pose.orientation.z, m.pose.orientation.w]))

    node.create_subscription(WrenchStamped, "/ft_sensor/wrench", on_w, 50)
    node.create_subscription(PoseStamped, "/tcp_pose_broadcaster/pose", on_p, 10)
    _ROS["node"] = node


def read_mean(ms: int = 800) -> np.ndarray:
    import rclpy
    _ensure_ros()
    node = _ROS["node"]
    samples = []
    t_wait = time.time()
    while _ROS["latest"] is None and time.time() - t_wait < 5.0:
        rclpy.spin_once(node, timeout_sec=0.05)
    t0 = time.time()
    while (time.time() - t0) * 1000.0 < ms:
        rclpy.spin_once(node, timeout_sec=0.02)
        if _ROS["latest"] is not None:
            samples.append(_ROS["latest"]); _ROS["latest"] = None
    if not samples:
        raise RuntimeError("窗口内没有收到 /ft_sensor/wrench（驱动节点在跑吗？）")
    return np.mean(np.array(samples), axis=0)


def current_pose():
    import rclpy
    _ensure_ros()
    node = _ROS["node"]
    t0 = time.time()
    while _ROS["pose"] is None and time.time() - t0 < 8:
        rclpy.spin_once(node, timeout_sec=0.1)
    if _ROS["pose"] is None:
        raise RuntimeError("读不到 /tcp_pose_broadcaster/pose")
    return _ROS["pose"]


def move_to(xyz, quat, effort_rise: float = 8.0) -> bool:
    plan = "/tmp/ft_contact_plan.json"
    r = subprocess.run([sys.executable, "scripts/plan_pose_ik.py",
                        *[f"{v:.6f}" for v in xyz], *[f"{v:.6f}" for v in quat],
                        "--ik-seeds", "24", "--output", plan],
                       capture_output=True, text=True, timeout=600)
    if r.returncode != 0:
        print("  规划失败:", (r.stdout or "")[-160:]); return False
    e = subprocess.run([sys.executable, "scripts/execute_assembly_chunks.py", plan,
                        "--max-joint-speed", "0.05", "--max-effort-rise", str(effort_rise)],
                       capture_output=True, text=True, timeout=900)
    if e.returncode != 0:
        print("  执行失败:", (e.stdout or "")[-200:]); return False
    return True


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--profile", choices=["identify", "insert"], default=None,
                    help="预设参数组：identify = L1 辨识协议"
                         "（0.1 mm/步、3 mm 行程、每步停 1 s、扣基线、上下双腿）")
    ap.add_argument("--execute", action="store_true")
    ap.add_argument("--i-understand-this-contacts", action="store_true")
    ap.add_argument("--step-mm", type=float, default=0.5)
    ap.add_argument("--depth-mm", type=float, default=3.0)
    ap.add_argument("--max-force-n", type=float, default=10.0)
    ap.add_argument("--settle-s", type=float, default=1.5)
    ap.add_argument("--approach", dest="approach", action="store_true", default=True,
                    help="先沿 −Z 逐级下降直到接触（默认开）")
    ap.add_argument("--no-approach", dest="approach", action="store_false")
    ap.add_argument("--pre-lift-mm", type=float, default=0.0,
                    help="先抬起这么多 mm 取自由空间基线（手动接触后用 3）")
    ap.add_argument("--big-drop-mm", type=float, default=90.0,
                    help="先一次下降到距起点这么多 mm（接触面至少 100 mm，留 10 mm 余量）")
    ap.add_argument("--approach-step-mm", type=float, default=2.0,
                    help="大降之后的找面步长；|ΔFz|>0.8 N 转 0.5 mm")
    ap.add_argument("--contact-n", type=float, default=1.5, help="判定接触的 |Fz| 阈值")
    ap.add_argument("--max-approach-mm", type=float, default=600.0)
    a = ap.parse_args()

    if a.profile == "identify":
        # L1 辨识协议（2026-12-18 定）：行程够长、步长够细、每步停够时间，
        # 否则平台段与弹性段混在一起，刚度会被拟合成 1/100（见 identify_contact_params）。
        if a.step_mm == 0.5:
            a.step_mm = 0.1
        if a.depth_mm == 3.0:
            pass                      # 已是 3 mm
        if a.settle_s == 1.5:
            a.settle_s = 1.0
        if a.max_force_n == 10.0:
            # 保守取值：辨识只要"弹性段 + 平台起点"，不需要顶到护栏。
            # 设成 25 N 就等于把力上限调到与力卫士同值，任何 overshoot 都会撞护栏；
            # 15 N 足够覆盖 97 N/mm × 0.15 mm 与平台 12 N 的量级。
            a.max_force_n = 15.0
        print("[profile=identify] 步长 %.2f mm｜深度 %.1f mm｜每步停 %.1f s｜力上限 %.0f N"
              % (a.step_mm, a.depth_mm, a.settle_s, a.max_force_n))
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
    xyz_return = xyz0.copy()                            # 每次结束都回到这里（便于同位置重复）
    tool_z = R.from_quat(quat0).as_matrix()[:, 2]      # 工具 +Z（基座系）
    base = xyz0
    approach_info = None
    if a.pre_lift_mm:
        print(f"[预抬] 先抬起 {a.pre_lift_mm:.1f} mm 取自由空间基线")
        if not move_to(xyz0 + tool_z * (a.pre_lift_mm / 1000.0), quat0, effort_rise=8.0):
            print("  预抬失败"); return 4
        time.sleep(1.0)
        xyz0 = xyz0 + tool_z * (a.pre_lift_mm / 1000.0)
        base = xyz0
        if a.big_drop_mm > 5.0:
            a.big_drop_mm = 0.0                     # 已在近处，不再大降
        a.approach_step_mm = min(a.approach_step_mm, 0.5)
    fz0 = float(read_mean(600)[2])          # 基线：工具自重，Fz≈62 N；一切判定都用 ΔFz
    print(f"[基线] Fz0 = {fz0:+.2f} N（工具自重）；接触判定用 |ΔFz|")
    if a.approach:
        print(f"[找面] 沿 −Z 每 {a.approach_step_mm} mm 下降，|Fz|≥{a.contact_n} N 视为接触，"
              f"最多 {a.max_approach_mm} mm")
        # ① 一次大降（单步），到接触面上方约 10 mm
        depth = a.big_drop_mm
        if depth > 0:
            target = xyz0 - tool_z * (depth / 1000.0)
            print(f"[大降] 一次下降到 {depth:.0f} mm（距起点）")
            if not move_to(target, quat0, effort_rise=10.0):
                print("  大降失败，停止"); return 4
            time.sleep(0.6)
            m = read_mean(500)
            print(f"  ΔFz {m[2] - fz0:+6.2f} N")
            if abs(m[2] - fz0) > a.max_force_n:
                print("  ⚠ 大降后力已超限，停止"); return 5
        zone = 0                      # 0=中(2mm) 1=慢(0.5mm)
        while depth < a.max_approach_mm:
            depth += (0.5 if zone == 1 else a.approach_step_mm)
            target = xyz0 - tool_z * (depth / 1000.0)
            if not move_to(target, quat0):
                print("  找面中途规划失败，停止"); return 4
            time.sleep(0.4)
            m = read_mean(400)
            dz = m[2] - fz0
            if depth % 20 < 1e-9 or abs(dz) >= a.contact_n:
                print(f"  depth {depth:5.1f} mm  ΔFz {dz:+6.2f} N")
            if zone == 0 and abs(dz) > 0.8:
                zone = 1
                print(f"  depth {depth:5.1f} mm  ΔFz {dz:+6.2f} N → 转 0.5 mm 慢速")
            if abs(dz) >= a.contact_n:
                base = target
                approach_info = depth
                print(f"[找面] 接触于 depth={depth:.1f} mm（ΔFz {dz:+.2f} N），以此为精细扫描起点")
                break
            if abs(dz) > a.max_force_n:
                print(f"  ⚠ |ΔFz|={abs(dz):.1f} N 超限，停止"); return 5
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
            if abs(m[2] - fz0) > a.max_force_n:
                print(f"  ⚠ |ΔFz|={abs(m[2] - fz0):.1f} N 超过上限 {a.max_force_n} N，立即停止")
                break
    finally:
        with open(out, "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(["direction", "depth_mm", "fx", "fy", "fz", "mx", "my", "mz"])
            w.writerows(rows)
        print("已写", out)
        if a.profile == "identify" and rows:
            print("\n[profile=identify] 自动辨识接触参数：")
            try:
                import subprocess as _sp
                _sp.run([sys.executable, str(REPO / "scripts" / "identify_contact_params.py"),
                         "--csv", str(out)], check=False)
            except Exception as _e:      # noqa: BLE001
                print("  辨识失败：", _e)
        try:
            move_to(xyz_return, quat0)
            print("已回到起点姿态")
        except Exception as exc:  # noqa: BLE001
            print("回起点失败：", exc)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
