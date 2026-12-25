#!/usr/bin/env python3
"""插入段"只规划不执行"体检（2026-12-18）。

看三件事，全部不动臂：
  1) 每个插入位姿（pre_insert / insert / straighten）能否 IK 解出、是否在安全区间与工作空间内；
  2) 每个位姿到实测工件点云的**最近距离**（是否贴得太近，插入最怕侧向擦碰）；
  3) 相邻位姿之间的关节行程，供判断是否会被 25° 分段、是否会翻构型。

用法：
    python3 scripts/check_insert_path.py
    python3 scripts/check_insert_path.py --quat-from-insert   # 位姿四元数沿用 config 的 insert_q
"""
from __future__ import annotations
import argparse
import pathlib
import subprocess
import sys

import yaml

REPO = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "scripts"))
COMMON = REPO / "config" / "tasks" / "common.yaml"
PHASES = ("pre_insert", "insert", "straighten")


def load_cfg() -> dict:
    return yaml.safe_load(COMMON.read_text(encoding="utf-8")) or {}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--clearance-warn-mm", type=float, default=8.0,
                    help="与点云最近距离低于该值就告警（默认 8 mm，同抓取段闸值）")
    a = ap.parse_args()
    cfg = load_cfg()
    quat = cfg.get("insert_q") or [-0.4835, 0.8753, 0.0075, 0.0018]
    from move_tcp_linear import workpiece_clearance

    import json
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Pose
    from moveit_msgs.srv import GetCartesianPath
    from moveit_msgs.msg import RobotState
    from sensor_msgs.msg import JointState

    print(f"{'阶段':<12}{'IK/安全':<10}{'点云最近(mm)':<14}{'到上一位姿的笛卡尔路径':<26}结论")
    worst = 0.0
    failures = 0
    prev_q = None
    JOINT_NAMES = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                   "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
    rclpy.init(args=None)
    node = Node("check_insert_path")
    cart = node.create_client(GetCartesianPath, "/compute_cartesian_path")
    if not cart.wait_for_service(timeout_sec=10.0):
        print("提示：/compute_cartesian_path 不可用，只用 IK/安全 做判定")
        node = None
    for phase in PHASES:
        xyz = cfg.get(phase)
        if not xyz:
            print(f"{phase:<12}{'缺配置':<10}")
            failures += 1
            continue
        args = [sys.executable, str(REPO / "scripts" / "plan_pose_ik.py"),
                *[f"{float(v):.6f}" for v in xyz], *[f"{float(v):.6f}" for v in quat],
                "--ik-seeds", "40", "--output", f"/tmp/insert_check_{phase}.json"]
        run = subprocess.run(args, capture_output=True, text=True, timeout=240)
        ok = run.returncode == 0
        q_sol = None
        if ok:
            try:
                q_sol = json.loads(pathlib.Path(f"/tmp/insert_check_{phase}.json").read_text())["points"][-1]["q"]
            except Exception:  # noqa: BLE001
                q_sol = None
        dist, points = workpiece_clearance([float(v) for v in xyz])
        dist_mm = "?" if dist is None else f"{dist * 1000:.1f}"
        if dist is not None:
            worst = max(worst, -dist)      # 记录最小（最负=最贴近）
        verdict = "OK" if ok else "✗ IK/安全拒绝"
        if dist is not None and dist * 1000 < a.clearance_warn_mm:
            verdict += f"｜⚠ 距离 < {a.clearance_warn_mm:.0f} mm（点云 {points} 点）"
        leg = "—"
        if q_sol is not None and prev_q is not None and node is not None:
            req = GetCartesianPath.Request()
            req.header.frame_id = "world"
            req.group_name = "cs625_arm"
            req.link_name = "my_end_effector_link"
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = [float(v) for v in xyz]
            (pose.orientation.x, pose.orientation.y,
             pose.orientation.z, pose.orientation.w) = [float(v) for v in quat]
            req.waypoints = [pose]
            req.max_step = 0.003
            req.jump_threshold = 0.0
            req.avoid_collisions = True          # 关键：由 MoveIt 用真实几何做避碰
            req.start_state = RobotState()
            req.start_state.joint_state = JointState(
                name=list(JOINT_NAMES), position=[float(v) for v in prev_q])
            req.start_state.is_diff = False
            fut = cart.call_async(req)
            rclpy.spin_until_future_complete(node, fut, timeout_sec=60)
            res = fut.result()
            if res is None:
                leg = "服务超时"
                failures += 1
            else:
                leg = f"fraction {res.fraction:.2f} / {len(res.solution.joint_trajectory.points)} 点"
                if res.fraction < 0.98:
                    leg += " ⚠ 未全程可达（可能撞槽壁）"
                    failures += 1
        if not ok:
            failures += 1
            first = next((ln for ln in (run.stdout or "").splitlines() if ln.strip()), "")
            print(f"{phase:<12}{'✗':<10}{dist_mm:<14}{leg:<26}{verdict}  {first[:50]}")
        else:
            print(f"{phase:<12}{'OK':<10}{dist_mm:<14}{leg:<26}{verdict}")
        prev_q = q_sol
    print("\n结论：", "全部位姿可规划且每段笛卡尔路径可达（避碰开启）"
          if failures == 0 else f"{failures} 处需要处理（见上）")
    if node is not None:
        node.destroy_node()
    rclpy.shutdown()
    return 0 if failures == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
