#!/usr/bin/env python3
"""把实测工件作为 **attached collision object** 挂到工具上（或摘下）。

为什么必须做：规划只校验机械臂与夹爪，工件（实测 454.6×131×465 mm、9.85 kg）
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
# 2026-12-18：实测该工件（长 465 mm）被夹住时还贴着 forearm_link / wrist_2_link，
# 只写工具侧连杆会让"当前状态"一直判为碰撞，笛卡尔规划每次首点即失败。
TOUCH_LINKS = ("tool0", "ft_sensor", "upper_adapter_link", "flange",
               "gripper_left_finger_link", "gripper_right_finger_link",
               "wrist_1_link", "wrist_2_link", "wrist_3_link", "forearm_link")


def mesh_bbox(path: pathlib.Path) -> tuple[np.ndarray, np.ndarray]:
    data = path.read_bytes()
    n = struct.unpack("<I", data[80:84])[0]
    tris = np.frombuffer(data[84:84 + n * 50], dtype=np.uint8).reshape(n, 50)
    v = tris[:, 12:48].copy().view("<f4").reshape(-1, 3)
    return v.min(0), v.max(0)


def tcp_offset_in_link(link_name: str) -> np.ndarray:
    """返回 link_name -> my_end_effector_link (TCP) 的平移偏置（米）。

    2026-12-05 URDF 中 tool0 位于 flange + (0, 0, 45.0) mm，而 TCP(my_end_effector_link)
    位于 flange + tool_tcp_in_flange_mm = (-30.5, 0, 99.5) mm，两者相差 (-30.5, 0, +54.5) mm
    （62.5 mm 欧氏距离）。此前直接把 TCP 系坐标赋给 tool0 会产生 62.5 mm 碰撞体错位。
    """
    if link_name == "my_end_effector_link":
        return np.zeros(3, dtype=float)
    cfg = yaml.safe_load(COMMON.read_text(encoding="utf-8"))
    tcp_flange = np.array(cfg.get("tool_tcp_in_flange_mm", [-30.5, 0.0, 99.5]), float) / 1000.0
    if link_name == "flange":
        return tcp_flange
    # tool0 / ft_sensor 原点位于 flange + (0, 0, 45.0) mm，姿态与 flange/TCP 一致
    return tcp_flange - np.array([0.0, 0.0, 0.045], dtype=float)


def workpiece_in_tcp() -> tuple[np.ndarray, np.ndarray]:
    cfg = yaml.safe_load(COMMON.read_text(encoding="utf-8"))
    g = cfg["grasp_in_workpiece_frame"]
    t = np.array(g["translation"], float)
    q = np.array(g["quaternion"], float)      # xyzw
    rot = R.from_quat(q)
    return -(rot.inv().as_matrix() @ t), rot.inv().as_quat()   # inv(T)


def load_stl_mesh(path: pathlib.Path) -> tuple[list[tuple[float, float, float]], list[tuple[int, int, int]]]:
    """读二进制 STL → (顶点表, 三角索引)。用于把工件作为**网格**碰撞体（插入段必需）。"""
    data = pathlib.Path(path).read_bytes()
    count = struct.unpack("<I", data[80:84])[0]
    verts: list[tuple[float, float, float]] = []
    tris: list[tuple[int, int, int]] = []
    offset = 84
    for _ in range(count):
        values = struct.unpack("<12fH", data[offset:offset + 50])
        offset += 50
        base = len(verts)
        for i in range(3):
            verts.append((values[3 + i * 3], values[4 + i * 3], values[5 + i * 3]))
        tris.append((base, base + 1, base + 2))
    return verts, tris


def build_attached_workpiece_msg(
    *,
    detach: bool = False,
    link_name: str = LINK,
    use_mesh: bool = False,
):
    """构造与 `--attach/--detach` 完全一致的 MoveIt `AttachedCollisionObject`（供进程内并行预规划直接复用）。"""
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import AttachedCollisionObject, CollisionObject
    from shape_msgs.msg import SolidPrimitive

    lo, hi = mesh_bbox(STL)
    size = hi - lo
    centre_mesh = (lo + hi) / 2.0
    t_w_tcp, q_w = workpiece_in_tcp()
    link_to_tcp = tcp_offset_in_link(link_name)
    t_w = t_w_tcp + link_to_tcp
    Rw = R.from_quat(q_w).as_matrix()
    centre_link = t_w + Rw @ centre_mesh

    obj = AttachedCollisionObject()
    obj.link_name = link_name
    obj.object.id = ID
    obj.object.header.frame_id = link_name
    if detach:
        obj.object.operation = CollisionObject.REMOVE
    else:
        obj.object.operation = CollisionObject.ADD
        if use_mesh:
            from geometry_msgs.msg import Point
            from shape_msgs.msg import Mesh, MeshTriangle

            mesh = Mesh()
            verts, tris = load_stl_mesh(STL)
            mesh.vertices = [Point(x=float(v[0]), y=float(v[1]), z=float(v[2])) for v in verts]
            mesh.triangles = [MeshTriangle(vertex_indices=[int(i) for i in tri]) for tri in tris]
            pose_mesh = Pose()
            pose_mesh.position.x, pose_mesh.position.y, pose_mesh.position.z = [float(v) for v in t_w]
            (pose_mesh.orientation.x, pose_mesh.orientation.y,
             pose_mesh.orientation.z, pose_mesh.orientation.w) = [float(v) for v in q_w]
            obj.object.meshes = [mesh]
            obj.object.mesh_poses = [pose_mesh]
        else:
            box = SolidPrimitive()
            box.type = SolidPrimitive.BOX
            box.dimensions = [float(size[0]), float(size[1]), float(size[2])]
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = [float(v) for v in centre_link]
            (pose.orientation.x, pose.orientation.y,
             pose.orientation.z, pose.orientation.w) = [float(v) for v in q_w]
            obj.object.primitives = [box]
            obj.object.primitive_poses = [pose]
        obj.touch_links = list(TOUCH_LINKS)
    return obj


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--attach", action="store_true")
    ap.add_argument("--detach", action="store_true")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--link", default=LINK)
    # 2026-12-18：插入段用真实网格做碰撞体（盒子会把 465 mm 的包围体全算实心，
    # 插入时对槽壁产生大量假碰撞，straighten 直接被拒）。
    ap.add_argument("--mesh", action="store_true",
                    help="用 STL 网格作碰撞体（更准，12644 面），默认盒子")
    a = ap.parse_args()
    lo, hi = mesh_bbox(STL)
    size = hi - lo
    centre_mesh = (lo + hi) / 2.0
    t_w_tcp, q_w = workpiece_in_tcp()                 # 工件原点在 TCP 系
    link_to_tcp = tcp_offset_in_link(a.link)          # 修正 tool0 vs TCP 62.5 mm 偏移
    t_w = t_w_tcp + link_to_tcp                       # 工件原点在 a.link 系
    Rw = R.from_quat(q_w).as_matrix()
    centre_link = t_w + Rw @ centre_mesh
    print(f"工件外形 {np.round(size*1000,1).tolist()} mm，质量来自 common.yaml")
    print(f"挂载连杆 {a.link}（link→TCP 偏移 {np.round(link_to_tcp*1000,1).tolist()} mm）")
    print(f"工件原点({a.link}系) {np.round(t_w*1000,1).tolist()} mm，中心 {np.round(centre_link*1000,1).tolist()} mm")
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
        pose.position.x, pose.position.y, pose.position.z = [float(v) for v in centre_link]
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = [float(v) for v in q_w]
        if a.mesh:
            from shape_msgs.msg import Mesh, MeshTriangle
            from geometry_msgs.msg import Point
            mesh = Mesh()
            verts, tris = load_stl_mesh(STL)
            mesh.vertices = [Point(x=float(v[0]), y=float(v[1]), z=float(v[2])) for v in verts]
            mesh.triangles = [MeshTriangle(vertex_indices=[int(i) for i in tri]) for tri in tris]
            pose_mesh = Pose()
            pose_mesh.position.x, pose_mesh.position.y, pose_mesh.position.z = [float(v) for v in t_w]
            (pose_mesh.orientation.x, pose_mesh.orientation.y,
             pose_mesh.orientation.z, pose_mesh.orientation.w) = [float(v) for v in q_w]
            obj.object.meshes = [mesh]
            obj.object.mesh_poses = [pose_mesh]
        else:
            obj.object.primitives = [box]; obj.object.primitive_poses = [pose]
        obj.touch_links = list(TOUCH_LINKS)
    scene = PlanningScene(is_diff=True)
    # 2026-12-18：抓起来以后，世界里那份同名工件（apply_environment_collision 发布的）
    # 必须删掉，否则"爪上工件 + 世界工件"互相重叠 → 当前状态永远非法，
    # 抬升的避碰笛卡尔规划 100% 失败（实测 fraction 0.0，关闭避碰则 1.0）。
    if a.attach:
        world_remove = CollisionObject()
        world_remove.id = ID
        world_remove.header.frame_id = "world"
        world_remove.operation = CollisionObject.REMOVE
        scene.world.collision_objects = [world_remove]
    # 挂载对象属于**机器人状态**（RobotState.attached_collision_objects），不是 world
    scene.robot_state.is_diff = True
    scene.robot_state.attached_collision_objects = [obj]
    cli = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    if cli.wait_for_service(timeout_sec=8.0):
        # 一次只送"一件事"：世界删除与机器人挂载分开送，合并送会被 MoveIt 拒绝。
        steps = []
        wr_static = CollisionObject()
        wr_static.id = "real_cell_workpiece_static"
        wr_static.header.frame_id = "world"
        wr_static.operation = CollisionObject.REMOVE
        sc_rm_static = PlanningScene(is_diff=True)
        sc_rm_static.world.collision_objects = [wr_static]
        steps.append(("world_remove_static", sc_rm_static))
        if scene.world.collision_objects:
            steps.append(("world_remove", PlanningScene(is_diff=True)))
            steps[-1][1].world.collision_objects = scene.world.collision_objects
        steps.append(("attach" if a.attach else "detach", scene))
        if a.detach:
            # MoveIt moves a detached AttachedCollisionObject back into world at the current tool pose!
            # Remove it from world so it never floats on top of the gripper and blocks subsequent planning.
            wr = CollisionObject()
            wr.id = ID
            wr.header.frame_id = "world"
            wr.operation = CollisionObject.REMOVE
            sc_rm = PlanningScene(is_diff=True)
            sc_rm.world.collision_objects = [wr]
            steps.append(("world_remove_after_detach", sc_rm))
        for label, sc in steps:
            req = ApplyPlanningScene.Request(); req.scene = sc
            fut = cli.call_async(req)
            rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
            res = fut.result()
            if res is None:
                print(f"[apply_planning_scene:{label}] 服务无响应（超时）；稍后用读回校验")
            else:
                print(f"[apply_planning_scene:{label}] {'成功' if res.success else '被拒绝'}")
    else:
        print("[apply_planning_scene] 服务不可用，退回发布 /planning_scene 话题")
        for _ in range(5):
            pub.publish(scene); rclpy.spin_once(node, timeout_sec=0.2)
    print(("已挂上" if a.attach else "已摘下") + f" attached object '{ID}' → link {a.link}")
    try:
        from std_msgs.msg import Bool as _RosBool
        carry_pub = node.create_publisher(_RosBool, "/cs625/carrying_state", 10)
        for _ in range(3):
            carry_pub.publish(_RosBool(data=bool(a.attach)))
            rclpy.spin_once(node, timeout_sec=0.05)
    except Exception:  # noqa: BLE001
        pass
    # 读回校验：MoveIt 服务偶尔"超时但其实已应用"，只看返回值会误判。
    try:
        from moveit_msgs.srv import GetPlanningScene
        from moveit_msgs.msg import PlanningSceneComponents
        chk = node.create_client(GetPlanningScene, "/get_planning_scene")
        if chk.wait_for_service(timeout_sec=5.0):
            gr = GetPlanningScene.Request()
            gr.components.components = (PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
                                        | PlanningSceneComponents.WORLD_OBJECT_NAMES)
            gf = chk.call_async(gr)
            rclpy.spin_until_future_complete(node, gf, timeout_sec=15.0)
            sc = gf.result().scene if gf.result() else None
            if sc is not None:
                attached = [o.object.id for o in sc.robot_state.attached_collision_objects]
                world = [o.id for o in sc.world.collision_objects]
                print(f"[校验] attached={attached} 世界含 {ID}={ID in world} "
                      f"（期望 {'attached 有 / 世界无' if a.attach else 'attached 无'}）")
    except Exception as exc:  # noqa: BLE001
        print(f"[校验] 跳过（{type(exc).__name__}）")
    node.destroy_node(); rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
