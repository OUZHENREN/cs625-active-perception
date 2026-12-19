#!/usr/bin/env python3
"""Read-only CS625 diagnostics: TF, topic rate, bag summary, one-shot snapshot.

Everything here is observational: it subscribes, queries the ROS graph, or runs
`ros2 bag info`. It never publishes, never calls a controller service, never
launches anything and never writes to the repository.

Usage (source the environment first):
    source scripts/source_dev_env.sh --full
    python3 scripts/diagnose_robot.py snapshot [--json]
    python3 scripts/diagnose_robot.py tf base_link camera_depth_optical_frame [--timeout 3]
    python3 scripts/diagnose_robot.py hz /joint_states [--window 3]
    python3 scripts/diagnose_robot.py bag ~/cs625_experiment_archive/<id>/xxx.db3

The script exits non-zero only for usage/ROS-availability errors; a missing TF
or a silent topic is reported as data, not as a crash.
"""

from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
import time
from typing import Any

KEY_NODES = (
    "eli_ros2_control_node",
    "controller_manager",
    "move_group",
    "robot_state_publisher",
    "cs625_sensor_adapter",
)
KEY_TOPICS = (
    "/sensors/camera/points",
    "/sensors/camera/status",
    "/joint_states",
    "/tf",
    "/ft_sensor/wrench",
)


def quat_to_rpy(x: float, y: float, z: float, w: float) -> tuple[float, float, float]:
    """Quaternion (x, y, z, w) to roll/pitch/yaw in radians."""
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)
    sinp = 2.0 * (w * y - z * x)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.asin(sinp)
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)
    return roll, pitch, yaw


def fmt(value: float, digits: int = 4) -> str:
    return f"{value:.{digits}f}"


def _rclpy():
    try:
        import rclpy  # noqa: F401
        from rclpy.node import Node  # noqa: F401
    except Exception as exc:  # noqa: BLE001
        raise SystemExit(
            "ROS 2 Python 不可用：先执行 source scripts/source_dev_env.sh --full"
            f"（{type(exc).__name__}: {exc}）"
        )
    import rclpy
    return rclpy


def cmd_tf(args: argparse.Namespace) -> int:
    rclpy = _rclpy()
    from rclpy.duration import Duration
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener

    rclpy.init(args=None)
    node = rclpy.create_node("cs625_diag_tf")
    buffer = Buffer(cache_time=Duration(seconds=10.0))
    TransformListener(buffer, node)
    result: dict[str, Any] = {"parent": args.parent, "child": args.child, "ok": False}
    deadline = time.time() + max(0.5, args.timeout)
    try:
        while time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            try:
                transform = buffer.lookup_transform(args.parent, args.child, Time())
            except Exception:  # noqa: BLE001 - not there yet
                continue
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            roll, pitch, yaw = quat_to_rpy(rotation.x, rotation.y, rotation.z, rotation.w)
            result.update({
                "ok": True,
                "translation_m": [translation.x, translation.y, translation.z],
                "rotation_xyzw": [rotation.x, rotation.y, rotation.z, rotation.w],
                "rpy_rad": [roll, pitch, yaw],
                "rpy_deg": [math.degrees(value) for value in (roll, pitch, yaw)],
            })
            break
    finally:
        node.destroy_node()
        rclpy.shutdown()

    if args.json:
        print(json.dumps(result, ensure_ascii=False))
    elif result["ok"]:
        t = result["translation_m"]
        r = result["rpy_deg"]
        print(f"TF {args.parent} -> {args.child}: OK")
        print(f"  translation: [{t[0]:.4f}, {t[1]:.4f}, {t[2]:.4f}] m")
        print(f"  RPY(deg): [{r[0]:.2f}, {r[1]:.2f}, {r[2]:.2f}]")
    else:
        print(f"TF {args.parent} -> {args.child}: 不可用（{args.timeout:.1f}s 内无变换）")
    return 0


def cmd_hz(args: argparse.Namespace) -> int:
    rclpy = _rclpy()
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message

    types: dict[str, list[str]] = {}
    rclpy.init(args=None)
    node = rclpy.create_node("cs625_diag_hz")
    sample: dict[str, Any] = {"topic": args.topic, "ok": False}
    try:
        deadline = time.time() + 3.0
        msg_type = None
        while time.time() < deadline:
            types = dict(node.get_topic_names_and_types())
            if args.topic in types and types[args.topic]:
                msg_type = types[args.topic][0]
                break
            rclpy.spin_once(node, timeout_sec=0.1)
        if msg_type is None:
            sample["error"] = "话题不存在或尚未发布类型"
        else:
            message_class = get_message(msg_type)
            counter = {"count": 0, "last": None}

            def _on_message(_msg) -> None:
                counter["count"] += 1
                counter["last"] = time.time()

            node.create_subscription(message_class, args.topic, _on_message, qos_profile_sensor_data)
            window = max(0.5, args.window)
            start = time.time()
            while time.time() - start < window:
                rclpy.spin_once(node, timeout_sec=0.1)
            count = counter["count"]
            sample.update({
                "ok": count > 0,
                "type": msg_type,
                "window_s": window,
                "count": count,
                "hz": count / window if window > 0 else 0.0,
                "last_age_s": None if counter["last"] is None else time.time() - counter["last"],
                "publishers": len(node.get_publishers_info_by_topic(args.topic)),
            })
    finally:
        node.destroy_node()
        rclpy.shutdown()

    if args.json:
        print(json.dumps(sample, ensure_ascii=False))
    elif sample.get("ok"):
        print(f"{args.topic} ({sample['type']}): {sample['hz']:.2f} Hz, {sample['count']} msgs / {sample['window_s']:.1f}s, "
              f"publishers={sample['publishers']}, last_age={fmt(sample['last_age_s'], 3)}s")
    else:
        print(f"{args.topic}: 无数据（{sample.get('error', '窗口内未收到消息')}）")
    return 0


def cmd_bag(args: argparse.Namespace) -> int:
    result = subprocess.run(["ros2", "bag", "info", args.path], capture_output=True, text=True)
    if args.json:
        print(json.dumps({"path": args.path, "ok": result.returncode == 0,
                          "info": result.stdout, "error": result.stderr}, ensure_ascii=False))
    else:
        if result.returncode != 0:
            print(f"bag 读取失败：{result.stderr.strip()}")
            return 1
        print(result.stdout.rstrip())
    return 0


def cmd_snapshot(args: argparse.Namespace) -> int:
    rclpy = _rclpy()
    from sensor_msgs.msg import JointState
    from geometry_msgs.msg import WrenchStamped
    from rclpy.duration import Duration
    from rclpy.qos import qos_profile_sensor_data
    from tf2_ros import Buffer, TransformListener

    rclpy.init(args=None)
    node = rclpy.create_node("cs625_diag_snapshot")
    buffer = Buffer(cache_time=Duration(seconds=10.0))
    TransformListener(buffer, node)
    now = time.time
    counters = {"joint": {"count": 0, "last": None}, "ft": {"count": 0, "last": None}}
    latest_ft = {"value": None}

    def _on_joint(_msg) -> None:
        counters["joint"]["count"] += 1
        counters["joint"]["last"] = now()

    def _on_ft(msg) -> None:
        counters["ft"]["count"] += 1
        counters["ft"]["last"] = now()
        try:
            f = msg.wrench.force
            t = msg.wrench.torque
            latest_ft["value"] = {
                "fx": f.x, "fy": f.y, "fz": f.z,
                "tx": t.x, "ty": t.y, "tz": t.z,
                "force_n": math.sqrt(f.x * f.x + f.y * f.y + f.z * f.z),
                "torque_nm": math.sqrt(t.x * t.x + t.y * t.y + t.z * t.z),
            }
        except Exception:  # noqa: BLE001
            pass

    node.create_subscription(JointState, "/joint_states", _on_joint, qos_profile_sensor_data)
    node.create_subscription(WrenchStamped, "/ft_sensor/wrench", _on_ft, qos_profile_sensor_data)

    nodes = set()
    topics: dict[str, list[str]] = {}
    try:
        start = now()
        while now() - start < max(1.0, args.window):
            rclpy.spin_once(node, timeout_sec=0.1)
        nodes = {name.strip("/").split("/")[-1] for name in node.get_node_names()}
        topics = dict(node.get_topic_names_and_types())
        tf_result = None
        try:
            transform = buffer.lookup_transform("base_link", "camera_depth_optical_frame",
                                                rclpy.time.Time())
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            roll, pitch, yaw = quat_to_rpy(rotation.x, rotation.y, rotation.z, rotation.w)
            tf_result = {
                "ok": True,
                "translation_m": [translation.x, translation.y, translation.z],
                "rpy_deg": [math.degrees(roll), math.degrees(pitch), math.degrees(yaw)],
            }
        except Exception:  # noqa: BLE001
            tf_result = {"ok": False}

        window = max(1.0, args.window)
        snapshot = {
            "nodes": {name: name in nodes for name in KEY_NODES},
            "topics": {
                topic: {
                    "type": (topics.get(topic) or [None])[0],
                    "publishers": len(node.get_publishers_info_by_topic(topic)),
                }
                for topic in KEY_TOPICS
            },
            "joint_states": {
                "hz": counters["joint"]["count"] / window,
                "last_age_s": None if counters["joint"]["last"] is None else now() - counters["joint"]["last"],
            },
            "ft": {
                "hz": counters["ft"]["count"] / window,
                "last_age_s": None if counters["ft"]["last"] is None else now() - counters["ft"]["last"],
                "value": latest_ft["value"],
            },
            "tf_base_link_camera_depth_optical_frame": tf_result,
        }
    finally:
        node.destroy_node()
        rclpy.shutdown()

    if args.json:
        print(json.dumps(snapshot, ensure_ascii=False))
        return 0

    print("节点:")
    for name in KEY_NODES:
        print(f"  {name}: {'在' if snapshot['nodes'][name] else '缺'}")
    print("关键话题:")
    for topic in KEY_TOPICS:
        info = snapshot["topics"][topic]
        print(f"  {topic} [{info['type'] or '?'}] publishers={info['publishers']}")
    joint = snapshot["joint_states"]
    print(f"/joint_states: {joint['hz']:.2f} Hz, last_age={fmt(joint['last_age_s'], 3) if joint['last_age_s'] is not None else '—'}s")
    ft = snapshot["ft"]
    if ft["value"]:
        print(f"/ft_sensor/wrench: |F|={fmt(ft['value']['force_n'], 2)} N, |T|={fmt(ft['value']['torque_nm'], 2)} N·m, {ft['hz']:.1f} Hz")
    else:
        print(f"/ft_sensor/wrench: 无数据（{ft['hz']:.1f} Hz）")
    tf_result = snapshot["tf_base_link_camera_depth_optical_frame"]
    if tf_result["ok"]:
        t = tf_result["translation_m"]
        r = tf_result["rpy_deg"]
        print(f"TF base_link -> camera_depth_optical_frame: [{t[0]:.4f}, {t[1]:.4f}, {t[2]:.4f}] m, RPY [{r[0]:.1f}, {r[1]:.1f}, {r[2]:.1f}]°")
    else:
        print("TF base_link -> camera_depth_optical_frame: 不可用")
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--json", action="store_true", help="输出 JSON")
    sub = parser.add_subparsers(dest="command", required=True)

    p_tf = sub.add_parser("tf", help="查询两个坐标系之间的变换（只读）")
    p_tf.add_argument("parent")
    p_tf.add_argument("child")
    p_tf.add_argument("--timeout", type=float, default=3.0)
    p_tf.add_argument("--json", action="store_true")
    p_tf.set_defaults(func=cmd_tf)

    p_hz = sub.add_parser("hz", help="统计话题发布频率（只读订阅）")
    p_hz.add_argument("topic")
    p_hz.add_argument("--window", type=float, default=3.0)
    p_hz.add_argument("--json", action="store_true")
    p_hz.set_defaults(func=cmd_hz)

    p_bag = sub.add_parser("bag", help="只读查看 bag 摘要")
    p_bag.add_argument("path")
    p_bag.add_argument("--json", action="store_true")
    p_bag.set_defaults(func=cmd_bag)

    p_snap = sub.add_parser("snapshot", help="一次汇总：节点/话题/joint_states/FT/TF")
    p_snap.add_argument("--window", type=float, default=2.0)
    p_snap.add_argument("--json", action="store_true")
    p_snap.set_defaults(func=cmd_snapshot)
    return parser


def main() -> int:
    args = build_parser().parse_args()
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
