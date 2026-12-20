#!/usr/bin/env python3
"""核对"示教器里的 TCP 定义"与"仓库 URDF 的 TCP 定义"是否一致（只读，不动臂）。

为什么需要这个
--------------
控制器按**示教器里设的 TCP 偏移**把法兰位姿换算成 `/tcp_pose_broadcaster` 的 TCP，
而规划器按**仓库 URDF** 的 `flange_to_eef_joint` 算 TCP。两者不一致时：

  · 所有示教/记录的 TCP 坐标都会被写进错误的坐标系；
  · 工作空间分区（按 TCP 判定）会把正常姿态判成越界；
  · 2026-12-13 就因此把一个合法姿态记成了 z=−0.133。

本脚本反推出"示教器当前实际用的法兰→TCP 偏移"，并与 URDF 的对比。

用法：
    python3 scripts/check_tcp_definition.py
输出：法兰原点、URDF 新/旧 TCP、控制器 TCP、示教器等效偏移、结论。
"""
from __future__ import annotations

import pathlib
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation as R

K = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
     "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
URDF = pathlib.Path.home() / "cs625_underlay_jazzy/install/eli_cs_robot_description/share/eli_cs_robot_description/urdf/cs625_generated.urdf"
REPO = pathlib.Path(__file__).resolve().parents[1]


def read_robot():
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from geometry_msgs.msg import PoseStamped
    rclpy.init(args=None)
    node = Node("check_tcp_definition")
    box: dict = {}
    node.create_subscription(JointState, "/joint_states", lambda m: box.setdefault("j", m), 10)
    node.create_subscription(PoseStamped, "/tcp_pose_broadcaster/pose",
                             lambda m: box.setdefault("p", m), 10)
    import time
    deadline = time.time() + 6.0
    while ("j" not in box or "p" not in box) and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()
    d = dict(zip(box["j"].name, box["j"].position))
    q = [d[k] for k in K]
    p = box["p"].pose.position
    return q, np.array([p.x, p.y, p.z])


def fk_flange(q):
    root = ET.parse(URDF).getroot()
    js = {j.get("name"): j for j in root.findall("joint")}
    T = np.eye(4)
    for i, name in enumerate(K):
        j = js[name]
        o, a = j.find("origin"), j.find("axis")
        Tj = np.eye(4)
        Tj[:3, :3] = R.from_euler("xyz", [float(v) for v in (o.get("rpy") or "0 0 0").split()]).as_matrix()
        Tj[:3, 3] = [float(v) for v in (o.get("xyz") or "0 0 0").split()]
        ax = np.array([float(v) for v in a.get("xyz").split()])
        Rq = np.eye(4)
        Rq[:3, :3] = R.from_rotvec(ax * q[i]).as_matrix()
        T = T @ Tj @ Rq
    return T


def main() -> int:
    import yaml
    cfg = yaml.safe_load((REPO / "config/tasks/common.yaml").read_text(encoding="utf-8"))
    off_urdf = np.array(cfg["tool_tcp_in_flange_mm"], float) / 1000.0
    q, ctrl = read_robot()
    flange = fk_flange(q)
    Rf, pf = flange[:3, :3], flange[:3, 3]
    tcp_urdf = Rf @ off_urdf + pf
    off_ctrl = Rf.T @ (ctrl - pf)
    print("关节[deg]        :", [round(v * 57.2958, 1) for v in q])
    print(f"法兰原点          : {np.round(pf,4).tolist()}")
    print(f"URDF TCP (配置)   : {np.round(tcp_urdf,5).tolist()}   偏移(mm)={np.round(off_urdf*1000,1).tolist()}")
    print(f"控制器上报 TCP    : {np.round(ctrl,5).tolist()}")
    print(f"示教器等效偏移(mm): {np.round(off_ctrl*1000,1).tolist()}   ← 这就是示教器里当前填的值")
    print(f"差异              : {np.round((ctrl-tcp_urdf)*1000,1).tolist()} mm")
    d = np.linalg.norm(ctrl - tcp_urdf) * 1000
    # 分别看"示教器偏移与标称的差"和"整体残差"，两者应一致；
    # 若偏移本身接近标称、但整体仍有几毫米，那是仓库 URDF 与控制器运动学模型的系统差。
    off_err = (off_ctrl - off_urdf) * 1000
    print(f"示教器偏移 − 标称  : {np.round(off_err,1).tolist()} mm  (|{np.linalg.norm(off_err):.1f}| mm)")
    print()
    if d < 3.0:
        print(f"✅ 一致（差 {d:.1f} mm < 3 mm）")
    elif d < 50.0:
        print(f"⚠️ 定义已对上，但存在 {d:.1f} mm 系统残差。")
        print(f"   示教器偏移与标称只差 {np.linalg.norm(off_err):.1f} mm，说明 TCP 定义已改对；")
        print(f"   剩下的是**仓库 URDF 链与控制器运动学模型**之间的差异（法兰系分量 "
              f"{np.round(off_err,1).tolist()} mm）。")
        print("   2026-12-13 塞尺实测已定案：我们的 URDF 与物理差 <1 mm，")
        print("   因此这几毫米是**控制器 FK 读数**的误差（控制器用圆整 DH），不要改 URDF 去迁就它；")
        print("   也不要拿 /tcp_pose_broadcaster 当真值，规划与测量一律用 URDF 口径。")
    else:
        print(f"❌ 定义不一致（差 {d:.1f} mm）。示教器应填 "
              f"X={off_urdf[0]*1000:.1f}, Y={off_urdf[1]*1000:.1f}, Z={off_urdf[2]*1000:.1f} mm，RPY=(0,0,0)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
