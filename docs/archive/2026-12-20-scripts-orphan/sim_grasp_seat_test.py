#!/usr/bin/env python3
"""仿真"入槽—撑满—承重"验收（2026-12-19）。

判定思路（等价于"抬升不脱座"）：把工件按**抓取位姿**套在两指上、悬在桌面之上，
打开重力后连续记录工件位姿。工件只可能被**两指接触**托住：
  · 撑到 292 mm（接触跨距：闭合 240 → 每侧 26 mm）→ 应被托住，z 漂移很小；
  · 撑到 240 mm（闭合基准，未撑到接触）→ 应**托不住而掉落**（负对照，证明测试有分辨力）。

为什么不在水平方向"拉"：gz 没有 ApplyLinkWrench 服务；但对静态承重来说，
"工件被重力拉、指被固定"与"指被抬起、工件被重力拉"是同一组力，1 g 静载即等价。

用法：
    python3 scripts/sim_grasp_seat_test.py --dry-run
    python3 scripts/sim_grasp_seat_test.py --execute --seconds 3
"""
from __future__ import annotations

import argparse
import math
import subprocess
import sys
import time
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
TASKS = REPO / "config" / "tasks" / "common.yaml"


def rot(rpy=None, quat=None):
    from scipy.spatial.transform import Rotation as R
    return R.from_quat(quat) if quat is not None else R.from_euler("xyz", rpy)


def load_constants():
    cfg = yaml.safe_load(TASKS.read_text(encoding="utf-8"))
    return cfg


def part_pose_for_grasp(tool_xyz, tool_quat, cfg):
    """给定 tool0 当前位姿，返回"刚好被抓住"的工件位姿（世界系）。

    grasp_in_workpiece_frame = T_part_tcp（TCP 在工件系里的位姿，2026-11-24 实测）。
    T_tool0_tcp：法兰→TCP=(−30.5,0,99.5) mm，法兰→tool0=(0,0,45) mm ⇒ TCP 在 tool0 系 (−30.5,0,54.5) mm。
    T_tool0_part = T_tool0_tcp @ T_part_tcp⁻¹  ⇒  part = T_world_tool0 @ T_tool0_part
    """
    import numpy as np
    from scipy.spatial.transform import Rotation as R

    g = cfg["grasp_in_workpiece_frame"]
    t_part_tcp = np.array(g["translation"], dtype=float)
    q_part_tcp = np.array(g["quaternion"], dtype=float)
    r_part_tcp = R.from_quat(q_part_tcp)

    t_tool0_tcp = np.array([-0.0305, 0.0, 0.0545])
    r_tool0_tcp = R.identity()

    # T_tcp_part
    t_tcp_part = -r_part_tcp.inv().apply(t_part_tcp)
    r_tcp_part = r_part_tcp.inv()
    # T_tool0_part = T_tool0_tcp @ T_tcp_part
    r_tool0_part = r_tool0_tcp * r_tcp_part
    t_tool0_part = t_tool0_tcp + r_tool0_tcp.apply(t_tcp_part)
    # part = T_world_tool0 @ T_tool0_part
    r_tool = R.from_quat(tool_quat)
    r_part = r_tool * r_tool0_part
    t_part = np.array(tool_xyz, dtype=float) + r_tool.apply(t_tool0_part)
    return [float(v) for v in t_part], [float(v) for v in r_part.as_quat()]


def set_pose_gz(world, model, position, quaternion):
    request = (f'name: "{model}", position: {{x: {position[0]:.6f}, y: {position[1]:.6f}, '
               f'z: {position[2]:.6f}}}, orientation: {{x: {quaternion[0]:.8f}, '
               f'y: {quaternion[1]:.8f}, z: {quaternion[2]:.8f}, w: {quaternion[3]:.8f}}}')
    done = subprocess.run(["gz", "service", "-s", f"/world/{world}/set_pose",
                           "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
                           "--timeout", "1000", "--req", request],
                          capture_output=True, text=True, timeout=5.0)
    return "true" in (done.stdout or "")


def read_model_pose(world, model):
    done = subprocess.run(["gz", "topic", "-e", "-t", f"/world/{world}/pose/info", "-n", "1"],
                          capture_output=True, text=True, timeout=10.0)
    text = done.stdout or ""
    index = text.find(f'name: "{model}"')
    if index < 0:
        return None
    block = text[index:index + 400]
    values = {}
    for axis in ("x", "y", "z"):
        marker = f"{axis}: "
        pos = block.find(marker)
        if pos < 0:
            return None
        values[axis] = float(block[pos + len(marker):].split()[0])
    return values


def main() -> int:
    parser = argparse.ArgumentParser(description="工件落座/承重验收（只读+一次 set_pose）")
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--world", default="cs625_real_cell")
    parser.add_argument("--model", default="shielding_module")
    parser.add_argument("--seconds", type=float, default=3.0)
    parser.add_argument("--lift-mm", type=float, default=0.0,
                        help="把工件沿世界 z 抬高这么多再放手（模拟从上方落下）")
    args = parser.parse_args()

    cfg = load_constants()
    import rclpy
    from rclpy.node import Node
    import tf2_ros

    rclpy.init(args=None)
    node = Node("sim_grasp_seat_test")
    buffer = tf2_ros.Buffer()
    tf2_ros.TransformListener(buffer, node)
    pose = None
    deadline = time.time() + 10
    while time.time() < deadline and pose is None:
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            tf = buffer.lookup_transform("world", "tool0", rclpy.time.Time())
            pose = ([tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z],
                    [tf.transform.rotation.x, tf.transform.rotation.y,
                     tf.transform.rotation.z, tf.transform.rotation.w])
        except Exception:  # noqa: BLE001
            pose = None
    if pose is None:
        print("拿不到 tool0 位姿（TF 未发布）")
        return 3

    part_xyz, part_quat = part_pose_for_grasp(pose[0], pose[1], cfg)
    print(f"tool0 = {[round(v, 4) for v in pose[0]]}")
    print(f"抓取位姿下工件应为 xyz={[round(v, 4) for v in part_xyz]} quat={[round(v, 4) for v in part_quat]}")
    if args.lift_mm:
        part_xyz[2] += args.lift_mm / 1000.0
        print(f"（再抬高 {args.lift_mm} mm 后放手：xyz z={part_xyz[2]:.4f}）")
    if args.dry_run or not args.execute:
        print("dry-run：未写入任何位姿")
        node.destroy_node(); rclpy.shutdown()
        return 0

    if not set_pose_gz(args.world, args.model, part_xyz, part_quat):
        print("set_pose 失败")
        return 4
    samples = []
    start = time.time()
    while time.time() - start < args.seconds:
        time.sleep(0.2)
        current = read_model_pose(args.world, args.model)
        if current:
            samples.append(current)
    node.destroy_node(); rclpy.shutdown()
    if len(samples) < 3:
        print("采样不足")
        return 5
    z0 = samples[0]["z"]
    zs = [s["z"] for s in samples]
    drift_mm = (zs[-1] - z0) * 1000.0
    drop_mm = (z0 - min(zs)) * 1000.0
    print(f"采样 {len(samples)} 次｜z 起 {z0:.4f} 末 {zs[-1]:.4f}｜漂移 {drift_mm:+.2f} mm｜最大下落 {drop_mm:.2f} mm")
    held = abs(drift_mm) < 1.0 and drop_mm < 1.0
    print("判定：", "被托住（未脱座）" if held else "**脱落/未托住**")
    return 0 if held else 1


if __name__ == "__main__":
    raise SystemExit(main())
