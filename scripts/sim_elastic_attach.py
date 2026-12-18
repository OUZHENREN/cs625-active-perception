#!/usr/bin/env python3
"""仿真"柔顺附着"（替代刚性焊接，2026-12-19）。

为什么：原来的 `DetachableJoint` 把工件**刚性焊在腕部**——零滑移、零微滑、每次附着位姿都一样，
于是仿真对"夹持重复性（0.2–0.5 mm / 0.2°）"和"夹持界面柔顺"完全没有体现，
SIL 的"找正"任务被系统性简化、成功率偏乐观（见 docs/reference/sim_fidelity_audit.md）。

本节点做的事（**只改仿真**，真机链路无关）：
1. 附着时刻记录相对位姿 `T_tool_workpiece`，并叠加**一次性随机散布**
   （`--scatter-mm` / `--scatter-deg`），模拟重复夹持的差异；
2. 之后按 100 Hz 用 `/world/<world>/set_pose` 把工件"跟"到工具位姿上，
   但目标位置走**一阶滞后**（时间常数 `--tau-ms`），等效于给附着加一个弹簧-阻尼，
   这样接触时工件会有可见的微滞后/微转，而不是瞬间刚性跟随。

**它不能做什么（必须说清）**：这不是摩擦夹持。工件不会被"夹不住而滑脱"，
因为位置仍由我们直接写入。它能模拟**柔顺与散布**，不能模拟**滑脱**。

用法：
    python3 scripts/sim_elastic_attach.py --dry-run            # 只算 T_rel 并打印
    python3 scripts/sim_elastic_attach.py --execute            # 真跑（需仿真在跑）
前置：仿真需用 CS625_SIM_CARRY_ATTACH=0 启动（避免刚性焊接与本节点打架）。
"""
from __future__ import annotations

import argparse
import json
import math
import random
import sys
import time
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
SCENE = REPO / "src" / "cs625_bringup" / "config" / "cs625_task_scene.yaml"


def home_pose(scene: Path = SCENE) -> list[float]:
    """读工件标称位姿。该 yaml 的根是 `cs625_task_scene: ros__parameters:`（ROS 参数文件），
    不是 `task:`——第一版按 `task.module` 取，直接 KeyError。"""
    data = yaml.safe_load(scene.read_text(encoding="utf-8"))
    section = data.get("cs625_task_scene") or {}
    params = section.get("ros__parameters") or section
    return [float(v) for v in params["module"]["home_pose_world"]]


def rpy_to_quat(rpy) -> list[float]:
    """场景文件里工件位姿是 (x,y,z,r,p,y) 弧度——不是四元数。

    第一版直接把 obj[3:] 当四元数传给 scipy，报 "Expected quat to have shape (4,), got (3,)"。
    """
    from scipy.spatial.transform import Rotation as R
    return [float(v) for v in R.from_euler("xyz", [float(a) for a in rpy]).as_quat()]


def compose(xyz, quat):
    from scipy.spatial.transform import Rotation as R
    matrix = R.from_quat(quat).as_matrix()
    return (list(xyz), matrix)


def inverse_relative(tool_xyz, tool_quat, obj_xyz, obj_quat):
    """T_tool_object = inv(T_tool) * T_object → (xyz, quat)。"""
    from scipy.spatial.transform import Rotation as R
    import numpy as np
    rot_tool = R.from_quat(tool_quat)
    rot_obj = R.from_quat(obj_quat)
    rel_rot = rot_tool.inv() * rot_obj
    rel_xyz = rot_tool.inv().apply(np.array(obj_xyz) - np.array(tool_xyz))
    return [float(v) for v in rel_xyz], [float(v) for v in rel_rot.as_quat()]


def apply_scatter(rel_xyz, rel_quat, scatter_mm: float, scatter_deg: float, seed=None):
    """附着时刻的一次性散布：位置 N(0,σ) 三项、姿态 N(0,σ) 三轴。"""
    from scipy.spatial.transform import Rotation as R
    rng = random.Random(seed)
    sigma_m = max(0.0, scatter_mm) / 1000.0
    xyz = [v + rng.gauss(0.0, sigma_m) for v in rel_xyz]
    if scatter_deg > 0:
        axes = R.from_quat(rel_quat).as_rotvec()
        jitter = [rng.gauss(0.0, math.radians(scatter_deg)) for _ in range(3)]
        rel_quat = list((R.from_rotvec([axes[i] + jitter[i] for i in range(3)])).as_quat())
    return xyz, rel_quat


def set_pose_gz(world: str, model: str, position, quaternion) -> bool:
    """用 gz 命令行把某个模型放到指定位姿（实测单次 ~600 ms）。"""
    import subprocess
    request = (f'name: "{model}", position: {{x: {position[0]:.6f}, y: {position[1]:.6f}, '
               f'z: {position[2]:.6f}}}, orientation: {{x: {quaternion[0]:.8f}, '
               f'y: {quaternion[1]:.8f}, z: {quaternion[2]:.8f}, w: {quaternion[3]:.8f}}}')
    try:
        done = subprocess.run(
            ["gz", "service", "-s", f"/world/{world}/set_pose",
             "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
             "--timeout", "1000", "--req", request],
            capture_output=True, text=True, timeout=3.0)
        return "true" in (done.stdout or "")
    except Exception:  # noqa: BLE001
        return False


def lag_step(current, target, tau_s: float, dt: float):
    """一阶滞后：current 向 target 逼近，时间常数 tau。返回 (新位置, 新四元数)。"""
    import numpy as np
    from scipy.spatial.transform import Rotation as R
    alpha = 1.0 if tau_s <= 1e-9 else 1.0 - math.exp(-dt / tau_s)
    pos = list(np.array(current[0]) + alpha * (np.array(target[0]) - np.array(current[0])))
    rot_c = R.from_quat(current[1])
    rot_t = R.from_quat(target[1])
    rot = rot_c * R.from_rotvec(alpha * (rot_t * rot_c.inv()).as_rotvec())
    return pos, [float(v) for v in rot.as_quat()]


def main() -> int:
    parser = argparse.ArgumentParser(description="仿真柔顺附着（替代刚性焊接）")
    parser.add_argument("--scatter-only", action="store_true",
                        help="只做**一次性**散布：把工件按附着散布挪一次，然后交给刚性附着。"
                             "这样每次抓取仍有 0.2–0.5 mm 级差异，但**不需要**高频 set_pose。")
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--world", default="cs625_real_cell")
    parser.add_argument("--model", default="shielding_module")
    parser.add_argument("--tool-frame", default="tool0")
    parser.add_argument("--transport", choices=["ros", "gz"], default="gz",
                        help="ros = 走 /world/<w>/set_pose 的 ROS 服务（需桥接）；"
                             "gz = 走 `gz service` 命令行（默认，因为 ROS 侧未桥接）")
    parser.add_argument("--rate", type=float, default=10.0,
                        help="跟随频率。gz CLI 每次调用约 50–200 ms，所以默认 10 Hz；"
                             "要 100 Hz 必须先把 set_pose 桥接成 ROS 服务")
    parser.add_argument("--tau-ms", type=float, default=15.0)
    parser.add_argument("--scatter-mm", type=float, default=0.3)
    parser.add_argument("--scatter-deg", type=float, default=0.15)
    parser.add_argument("--seed", type=int, default=None)
    parser.add_argument("--duration", type=float, default=0.0)
    args = parser.parse_args()

    obj = home_pose()
    obj_quat = rpy_to_quat(obj[3:])
    if args.scatter_only:
        # 一次性散布：把工件位姿按 σ 挪一下（单位：米/弧度），只需要 1 次 set_pose。
        # 为什么这样做：桥接 set_pose 无转换器、无 Python gz transport，高频跟随做不到（实测 1.5 Hz）；
        # 而"每次抓取位姿不同"这个对 SIL 影响最大的效应，只需一次扰动就能得到。
        rel_xyz, rel_quat = apply_scatter([0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0],
                                          args.scatter_mm, args.scatter_deg, args.seed)
        from scipy.spatial.transform import Rotation as R
        import numpy as np
        moved = list(np.array(obj[:3]) + R.from_quat(obj_quat).apply(np.array(rel_xyz)))
        print(f"[scatter-only] 工件 {[round(v, 4) for v in obj[:3]]} → {[round(v, 4) for v in moved]}"
              f"（Δ={[round(v * 1000, 2) for v in rel_xyz]} mm，σ={args.scatter_mm} mm / {args.scatter_deg}°）")
        if args.dry_run or not args.execute:
            return 0
        if not set_pose_gz(args.world, args.model, moved, obj_quat):
            print("散布写入失败")
            return 4
        print("散布已写入；随后用 --profile 的刚性附着即可（每次抓取前跑一次本命令）")
        return 0
    print(f"工件标称位姿（{SCENE.name}）: {[round(v, 4) for v in obj]}")
    if args.dry_run or not args.execute:
        print("dry-run：需要工具当前位姿才能算 T_tool_object；本模式只做参数自检。")
        print(f"  散布 σ = {args.scatter_mm} mm / {args.scatter_deg}°"
              f"｜滞后 τ = {args.tau_ms} ms｜频率 {args.rate:.0f} Hz")
        return 0

    import rclpy
    from rclpy.node import Node
    import numpy as np
    import tf2_ros

    rclpy.init(args=None)
    node = Node("sim_elastic_attach")
    buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buffer, node)

    client = None
    if args.transport == "ros":
        from ros_gz_interfaces.srv import SetEntityPose
        client = node.create_client(SetEntityPose, f"/world/{args.world}/set_pose")
        if not client.wait_for_service(timeout_sec=10.0):
            print(f"没有 /world/{args.world}/set_pose——ROS 侧未桥接服务；改用 --transport gz")
            return 2

    def set_pose(position, quaternion):
        """把工件放到指定位姿。gz 模式走命令行（实测单次 ~50–200 ms）。"""
        if args.transport == "ros":
            from geometry_msgs.msg import Pose
            request = SetEntityPose.Request()
            request.entity.name = args.model
            request.entity.type = request.entity.MODEL
            request.pose = Pose()
            request.pose.position.x = float(position[0])
            request.pose.position.y = float(position[1])
            request.pose.position.z = float(position[2])
            request.pose.orientation.x = float(quaternion[0])
            request.pose.orientation.y = float(quaternion[1])
            request.pose.orientation.z = float(quaternion[2])
            request.pose.orientation.w = float(quaternion[3])
            client.call_async(request)
            return True
        import subprocess
        request = (f'name: "{args.model}", position: {{x: {position[0]:.6f}, '
                   f'y: {position[1]:.6f}, z: {position[2]:.6f}}}, orientation: '
                   f'{{x: {quaternion[0]:.8f}, y: {quaternion[1]:.8f}, '
                   f'z: {quaternion[2]:.8f}, w: {quaternion[3]:.8f}}}')
        try:
            done = subprocess.run(
                ["gz", "service", "-s", f"/world/{args.world}/set_pose",
                 "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
                 "--timeout", "1000", "--req", request],
                capture_output=True, text=True, timeout=3.0)
            return "true" in (done.stdout or "")
        except Exception:  # noqa: BLE001
            return False

    def tool_pose():
        try:
            tf = buffer.lookup_transform("world", args.tool_frame, rclpy.time.Time())
        except Exception:  # noqa: BLE001
            return None
        p = tf.transform.translation
        q = tf.transform.rotation
        return [p.x, p.y, p.z], [q.x, q.y, q.z, q.w]

    deadline = time.time() + 8
    pose = None
    while time.time() < deadline and pose is None:
        rclpy.spin_once(node, timeout_sec=0.1)
        pose = tool_pose()
    if pose is None:
        print("拿不到工具位姿（TF 未发布）")
        return 3

    rel_xyz, rel_quat = inverse_relative(pose[0], pose[1], obj[:3], obj_quat)
    rel_xyz, rel_quat = apply_scatter(rel_xyz, rel_quat, args.scatter_mm,
                                      args.scatter_deg, args.seed)
    print(f"附着相对位姿 T_tool_object = {[round(v, 4) for v in rel_xyz]} m "
          f"（含散布 σ={args.scatter_mm} mm / {args.scatter_deg}°）")

    current = (obj[:3], obj_quat)
    dt = 1.0 / max(1.0, args.rate)
    sent = 0
    start = time.time()
    while True:
        rclpy.spin_once(node, timeout_sec=0.0)
        pose_now = tool_pose()
        if pose_now is None:
            time.sleep(dt)
            continue
        from scipy.spatial.transform import Rotation as R
        rot_tool = R.from_quat(pose_now[1])
        target_xyz = list(np.array(pose_now[0]) + rot_tool.apply(np.array(rel_xyz)))
        target_quat = list((rot_tool * R.from_quat(rel_quat)).as_quat())
        current = lag_step(current, (target_xyz, target_quat), args.tau_ms / 1000.0, dt)

        if set_pose(current[0], current[1]):
            sent += 1
        if args.duration and time.time() - start >= args.duration:
            break
        time.sleep(dt)
    print(f"完成：发送 {sent} 次 set_pose（{sent / max(1e-9, time.time() - start):.1f} Hz）")
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
