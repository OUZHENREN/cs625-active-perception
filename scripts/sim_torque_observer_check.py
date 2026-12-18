#!/usr/bin/env python3
"""仿真力矩/力观测器校验（只读，2026-12-18）。

为什么需要它：仿真机械臂用**位置接口**，gz 报出的 joint effort 会在关节上限处被
截断（实测 wrist_1/wrist_2 恰好 −100.00 = 限额），**不能用于 Σ|τ| 门槛**。
所以我们不看 gz 的 effort，而是用**自己的观测器**：

    F_world = Σ m_i · g          （工具侧各 link 求和）
    M_world = Σ (r_i − r_ft) × m_i·g
    再旋到 ft_sensor 系

用 URDF 里的质量与惯性原点（CoG）× /compute_fk 给出的各 link 位姿算出来，
和 `/ft_sensor/wrench` 实测对比。**观测器对了，力矩通道才可信**。

用法：
    python3 scripts/sim_torque_observer_check.py            # 默认读 /tmp 下的仿真模型
    python3 scripts/sim_torque_observer_check.py --model <urdf> --tolerance-n 2.0
"""
from __future__ import annotations

import argparse
import math
import re
import statistics
import sys
import time
from pathlib import Path

DEFAULT_MODEL = Path("/tmp/cs625_active_perception_gazebo_model.urdf")
G = 9.81
# 只算工具侧（传感器以下）——力矩就从这里来；臂身质量不计入 FT 读数
TOOL_LINKS = ("ft_sensor", "tool0", "gripper_left_finger_link", "gripper_right_finger_link")


def parse_links(model: Path) -> dict[str, dict]:
    """从模型里取每个 link 的质量与惯性原点（米）。缺 origin 视为 0。"""
    text = model.read_text(encoding="utf-8")
    out: dict[str, dict] = {}
    for match in re.finditer(r'<link name="([^"]+)">(.*?)</link>', text, re.S):
        name, body = match.group(1), match.group(2)
        mass = re.search(r'<mass value="([\d.eE+-]+)"', body)
        if not mass:
            continue
        origin = re.search(r'<inertial>\s*<origin[^>]*xyz="([^"]+)"', body)
        cog = [float(v) for v in origin.group(1).split()] if origin else [0.0, 0.0, 0.0]
        out[name] = {"mass": float(mass.group(1)), "cog": cog}
    return out


def predicted_wrench(links: dict[str, dict], poses: dict[str, tuple], frame: str = "ft_sensor"):
    """返回 (F_ft, M_ft)：重力在 ft_sensor 系下的力与力矩。"""
    if frame not in poses:
        raise KeyError(f"缺少 {frame} 的 FK 结果")
    r_ft, q_ft = poses[frame]
    from scipy.spatial.transform import Rotation as R

    rot_ft = R.from_quat(q_ft).as_matrix()
    total_force = [0.0, 0.0, 0.0]
    total_moment = [0.0, 0.0, 0.0]
    for name in TOOL_LINKS:
        if name not in links or name not in poses:
            continue
        item = links[name]
        r_link, q_link = poses[name]
        rot_link = R.from_quat(q_link).as_matrix()
        cog_world = [r_link[i] + sum(rot_link[i][j] * item["cog"][j] for j in range(3))
                     for i in range(3)]
        weight = [0.0, 0.0, -item["mass"] * G]
        for i in range(3):
            total_force[i] += weight[i]
        dx = [cog_world[i] - r_ft[i] for i in range(3)]
        moment = [dx[1] * weight[2] - dx[2] * weight[1],
                  dx[2] * weight[0] - dx[0] * weight[2],
                  dx[0] * weight[1] - dx[1] * weight[0]]
        for i in range(3):
            total_moment[i] += moment[i]
    force_ft = rot_ft.T @ total_force
    moment_ft = rot_ft.T @ total_moment
    return [float(v) for v in force_ft], [float(v) for v in moment_ft]


def main() -> int:
    parser = argparse.ArgumentParser(description="仿真力/力矩观测器校验（只读）")
    parser.add_argument("--model", default=str(DEFAULT_MODEL))
    parser.add_argument("--tolerance-n", type=float, default=2.0)
    parser.add_argument("--use-gz-effort", action="store_true",
                        help="同时打印 gz 的 joint effort（仅参考，位置接口下会被截断）")
    args = parser.parse_args()

    model = Path(args.model)
    if not model.is_file():
        print(f"找不到模型 {model}")
        return 2
    links = parse_links(model)
    tool_mass = sum(links[n]["mass"] for n in TOOL_LINKS if n in links)
    print(f"工具侧质量 {tool_mass:.4f} kg → 理论重力 {tool_mass * G:.2f} N")

    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from geometry_msgs.msg import WrenchStamped
    from moveit_msgs.srv import GetPositionFK
    from moveit_msgs.msg import RobotState
    from sensor_msgs.msg import JointState as JS

    rclpy.init(args=None)
    node = Node("sim_torque_observer_check")
    latest: dict = {}
    measured: list = []

    def on_js(msg):
        if msg.position:
            latest["q"] = dict(zip(msg.name, msg.position))

    def on_w(msg):
        measured.append(msg.wrench)

    node.create_subscription(JointState, "/joint_states", on_js, 20)
    node.create_subscription(WrenchStamped, "/ft_sensor/wrench", on_w, 50)
    fk = node.create_client(GetPositionFK, "/compute_fk")
    if not fk.wait_for_service(timeout_sec=10.0):
        print("没有 /compute_fk（仿真里需要 move_group 在跑）")
        return 3

    deadline = time.time() + 8
    while time.time() < deadline and not (latest.get("q") and measured):
        rclpy.spin_once(node, timeout_sec=0.1)
    if not latest.get("q") or not measured:
        print("数据不足：joint_states 或 wrench 没来")
        return 4

    names = list(latest["q"].keys())
    request = GetPositionFK.Request()
    request.header.frame_id = "world"
    request.fk_link_names = [n for n in TOOL_LINKS if n in links]
    state = RobotState()
    state.joint_state = JS(name=names, position=[latest["q"][n] for n in names])
    state.is_diff = False
    request.robot_state = state
    future = fk.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=15.0)
    result = future.result()
    if result is None or result.error_code.val != 1:
        print("FK 失败（/compute_fk 返回错误）")
        return 5

    poses = {}
    for index, name in enumerate(request.fk_link_names):
        pose = result.pose_stamped[index].pose
        poses[name] = ([pose.position.x, pose.position.y, pose.position.z],
                       [pose.orientation.x, pose.orientation.y, pose.orientation.z,
                        pose.orientation.w])

    force_pred, moment_pred = predicted_wrench(links, poses)
    wrench = measured[-1]
    force_meas = [wrench.force.x, wrench.force.y, wrench.force.z]
    moment_meas = [wrench.torque.x, wrench.torque.y, wrench.torque.z]
    diff = [force_pred[i] - force_meas[i] for i in range(3)]
    norm_pred = math.sqrt(sum(v * v for v in force_pred))
    norm_meas = math.sqrt(sum(v * v for v in force_meas))
    print(f"\n{'轴':<4}{'预测(N)':>12}{'实测(N)':>12}{'差(N)':>10}")
    for index, axis in enumerate("xyz"):
        print(f"{axis:<4}{force_pred[index]:>12.2f}{force_meas[index]:>12.2f}{diff[index]:>10.2f}")
    print(f"|F| 预测 {norm_pred:.2f} N ｜ 实测 {norm_meas:.2f} N ｜ 差 {abs(norm_pred - norm_meas):.2f} N")
    print(f"M 预测 [{moment_pred[0]:+.2f}, {moment_pred[1]:+.2f}, {moment_pred[2]:+.2f}] N·m")
    print(f"M 实测 [{moment_meas[0]:+.2f}, {moment_meas[1]:+.2f}, {moment_meas[2]:+.2f}] N·m")

    worst = max(abs(norm_pred - norm_meas),
                max(abs(diff[i]) for i in range(3)))
    ok = worst <= args.tolerance_n
    print(f"\n判定：{'PASS' if ok else 'FAIL'}（最大偏差 {worst:.2f} N，容差 {args.tolerance_n} N）")
    if not ok:
        print("提示：若数值差很大，先确认 tool_gravity:=true 且工具侧 4 个 link 都开了重力")
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
