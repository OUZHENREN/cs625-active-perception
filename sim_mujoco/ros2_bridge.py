#!/usr/bin/env python3
"""Thin ROS 2 bridge for CS625MuJoCoCell (publishes standard CS625 normalized topics).

Normalized topics published:
  - /joint_states                 (sensor_msgs/JointState, 100 Hz)
  - /ft_sensor/wrench             (geometry_msgs/WrenchStamped, 100 Hz)
  - /ft_sensor/wrench_compensated (geometry_msgs/WrenchStamped, 100 Hz)

Subscribes:
  - /cs625_mujoco/joint_command   (sensor_msgs/JointState) -> sets arm & finger ctrl targets
"""

from __future__ import annotations

import argparse
import pathlib
import sys
import time

import numpy as np

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from sim_mujoco.cell_env import CS625MuJoCoCell
from sim_mujoco.force_control_core import KWR75WrenchProcessor
from sim_mujoco.geometry_extract import ARM_JOINT_NAMES

ALL_JOINT_NAMES = list(ARM_JOINT_NAMES) + ["gripper_left_finger_joint", "gripper_right_finger_joint"]


def run_bridge(*, hz: float = 100.0, duration_s: float = 0.0) -> int:
    import rclpy
    from geometry_msgs.msg import WrenchStamped
    from sensor_msgs.msg import JointState

    cell = CS625MuJoCoCell()
    ft = KWR75WrenchProcessor(carrying_workpiece=False)
    ft.tare(cell.read_kwr75_raw(), cell.get_ft_site_rot())

    rclpy.init()
    node = rclpy.create_node("cs625_mujoco_ros2_bridge")
    pub_js = node.create_publisher(JointState, "/joint_states", 10)
    pub_ft = node.create_publisher(WrenchStamped, "/ft_sensor/wrench", 10)
    pub_ft_comp = node.create_publisher(WrenchStamped, "/ft_sensor/wrench_compensated", 10)

    def _on_cmd(msg: JointState):
        name_to_pos = dict(zip(msg.name, msg.position))
        q = cell.get_arm_joints()
        for idx, jn in enumerate(ARM_JOINT_NAMES):
            if jn in name_to_pos:
                q[idx] = float(name_to_pos[jn])
        cell.data.ctrl[cell.arm_act_idx] = q
        if "gripper_left_finger_joint" in name_to_pos:
            cell.data.ctrl[cell.act_fl] = float(np.clip(name_to_pos["gripper_left_finger_joint"], 0.0, 0.030))
        if "gripper_right_finger_joint" in name_to_pos:
            cell.data.ctrl[cell.act_fr] = float(np.clip(name_to_pos["gripper_right_finger_joint"], 0.0, 0.030))

    node.create_subscription(JointState, "/cs625_mujoco/joint_command", _on_cmd, 10)

    dt_wall = 1.0 / hz
    substeps = max(1, int(round(dt_wall / cell.dt)))
    t0 = time.monotonic()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            cell.step_physics(substeps)
            stamp = node.get_clock().now().to_msg()

            js = JointState()
            js.header.stamp = stamp
            js.name = ALL_JOINT_NAMES
            q_arm = cell.get_arm_joints()
            js.position = [float(v) for v in q_arm] + [
                float(cell.data.qpos[cell.j_fl]),
                float(cell.data.qpos[cell.j_fr]),
            ]
            pub_js.publish(js)

            raw = cell.read_kwr75_raw()
            ext = ft.process(raw, cell.get_ft_site_rot())
            for pub, vec in ((pub_ft, raw), (pub_ft_comp, ext)):
                ws = WrenchStamped()
                ws.header.stamp = stamp
                ws.header.frame_id = "ft_sensor"
                ws.wrench.force.x, ws.wrench.force.y, ws.wrench.force.z = (float(vec[0]), float(vec[1]), float(vec[2]))
                ws.wrench.torque.x, ws.wrench.torque.y, ws.wrench.torque.z = (float(vec[3]), float(vec[4]), float(vec[5]))
                pub.publish(ws)

            if duration_s > 0.0 and (time.monotonic() - t0) >= duration_s:
                break
            time.sleep(dt_wall)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        cell.close()
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Thin ROS 2 bridge for CS625 MuJoCo 4.1")
    ap.add_argument("--hz", type=float, default=100.0)
    ap.add_argument("--duration-s", type=float, default=0.0)
    args = ap.parse_args(argv)
    return run_bridge(hz=args.hz, duration_s=args.duration_s)


if __name__ == "__main__":
    raise SystemExit(main())
