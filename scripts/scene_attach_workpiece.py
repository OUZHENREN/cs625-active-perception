#!/usr/bin/env python3
"""把实测工件作为 **attached collision object** 挂到工具上（或摘下）。

为什么必须做：规划只校验机械臂与夹爪，工件（实测 454.6×131×465 mm、16.26 kg）
不在场景里，J4 转动扫过插槽时离线校验看不到 → 2026-12-15 剐蹭且不停机。

工件在 TCP 系的位姿来自 config/tasks/common.yaml:grasp_in_workpiece_frame 的逆
（grasp = T_工件 @ grasp_in_workpiece_frame → T_tcp_工件 = inv(grasp_in_workpiece_frame)）；
外形用 shielding_module.stl 的实测 bbox（盒体近似）。

用法：
    python3 scripts/scene_attach_workpiece.py --dry-run      # 只算位姿与尺寸
    python3 scripts/scene_attach_workpiece.py --attach       # 挂进规划场景
    python3 scripts/scene_attach_workpiece.py --detach       # 摘下
"""
from __future__ import annotations
import argparse, pathlib, struct, sys
import numpy as np
import yaml
from scipy.spatial.transform import Rotation as R

REPO = pathlib.Path(__file__).resolve().parents[1]
STL = REPO / "src/cs625_simulation/assets/cs625_task/shielding_module/meshes/shielding_module.stl"
COMMON = REPO / "config/tasks/common.yaml"
LINK = "tool0"
ID = "workpiece"
# 工件实际接触的连杆：只写 tool0 会让 MoveIt 把"工件擦到 ft_sensor/手指"判成自碰撞，
# 当前状态一进入碰撞，笛卡尔规划就瞬间返回空（2026-12-17 实测：lift 三次 0.05 s 失败）。
TOUCH_LINKS = ("tool0", "ft_sensor", "upper_adapter_link", "flange",
               "gripper_left_finger_link", "gripper_right_finger_link", "wrist_3_link")


def mesh_bbox(path: pathlib.Path) -> tuple[np.ndarray, np.ndarray]:
    data = path.read_bytes()
    n = struct.unpack("<I", data[80:84])[0]
    tris = np.frombuffer(data[84:84 + n * 50], dtype=np.uint8).reshape(n, 50)
    v = tris[:, 12:48].copy().view("<f4").reshape(-1, 3)
    return v.min(0), v.max(0)


def workpiece_in_tcp() -> tuple[np.ndarray, np.ndarray]:
    cfg = yaml.safe_load(COMMON.read_text(encoding="utf-8"))
    g = cfg["grasp_in_workpiece_frame"]
    t = np.array(g["translation"], float)
    q = np.array(g["quaternion"], float)      # xyzw
    rot = R.from_quat(q)
    return -(rot.inv().as_matrix() @ t), rot.inv().as_quat()   # inv(T)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--attach", action="store_true")
    ap.add_argument("--detach", action="store_true")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--link", default=LINK)
    a = ap.parse_args()
    lo, hi = mesh_bbox(STL)
    size = hi - lo
    centre_mesh = (lo + hi) / 2.0
    t_w, q_w = workpiece_in_tcp()                     # 工件原点在 TCP 系
    Rw = R.from_quat(q_w).as_matrix()
    centre_tcp = t_w + Rw @ centre_mesh
    print(f"工件外形 {np.round(size*1000,1).tolist()} mm，质量来自 common.yaml")
    print(f"工件原点(TCP系) {np.round(t_w*1000,1).tolist()} mm，中心 {np.round(centre_tcp*1000,1).tolist()} mm")
    if a.dry_run or not (a.attach or a.detach):
        print("（dry-run：不修改规划场景）"); return 0
    import rclpy
    from rclpy.node import Node
    from moveit_msgs.msg import PlanningScene, AttachedCollisionObject, CollisionObject
    from moveit_msgs.srv import ApplyPlanningScene
    from shape_msgs.msg import SolidPrimitive
    from geometry_msgs.msg import Pose
    rclpy.init(args=None)
    node = Node("scene_attach_workpiece")
    pub = node.create_publisher(PlanningScene, "/planning_scene", 10)
    obj = AttachedCollisionObject()
    obj.link_name = a.link
    obj.object.id = ID
    obj.object.header.frame_id = a.link
    if a.detach:
        obj.object.operation = CollisionObject.REMOVE
    else:
        obj.object.operation = CollisionObject.ADD
        box = SolidPrimitive(); box.type = SolidPrimitive.BOX
        box.dimensions = [float(size[0]), float(size[1]), float(size[2])]
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = [float(v) for v in centre_tcp]
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = [float(v) for v in q_w]
        obj.object.primitives = [box]; obj.object.primitive_poses = [pose]
        obj.touch_links = list(TOUCH_LINKS)
    scene = PlanningScene(is_diff=True)
    # 挂载对象属于**机器人状态**（RobotState.attached_collision_objects），不是 world
    scene.robot_state.is_diff = True
    scene.robot_state.attached_collision_objects = [obj]
    cli = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    if cli.wait_for_service(timeout_sec=8.0):
        req = ApplyPlanningScene.Request(); req.scene = scene
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
        ok = bool(fut.result() and fut.result().success)
        print(f"[apply_planning_scene] {'成功' if ok else '被拒绝'}")
    else:
        print("[apply_planning_scene] 服务不可用，退回发布 /planning_scene 话题")
        for _ in range(5):
            pub.publish(scene); rclpy.spin_once(node, timeout_sec=0.2)
    print(("已挂上" if a.attach else "已摘下") + f" attached object '{ID}' → link {a.link}")
    node.destroy_node(); rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
