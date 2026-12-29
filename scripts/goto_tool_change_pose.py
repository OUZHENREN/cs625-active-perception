#!/usr/bin/env python3
"""移到"易拆装位置"并记录（2026-12-02 所有者需求）。

用途：拆换夹爪 / 加装六维力传感器时，把末端摆到**工作高度、工具朝下、远离本体与夹具**的
位置，方便站到机器人前方拆装法兰螺栓。

默认目标（候选 D，2026-12-02 规划验证通过）：
    TCP = [0.80, 0.10, 0.60] m，工具 z 竖直向下（quat = [0,1,0,0]）
    关节行程：pan 13.7° / lift 19.9° / elbow 67.3° / w1 18.6° / w2 14.8° / w3 32.1°
    elbow 67.3° > 25° → 执行时自动分 3 段

安全：走 `plan_pose_ik`（工作空间 zone、碰撞、腕限全部生效），
执行用 `execute_assembly_chunks`（逐点区间检查 + 看门狗 + 到位复核）。

用法：
    python3 scripts/goto_tool_change_pose.py                 # 只规划（默认回已记录位）
    python3 scripts/goto_tool_change_pose.py --execute       # 真动臂并记录位姿
    python3 scripts/goto_tool_change_pose.py --execute --tcp 0.85,0.10,0.65
退出码：0 成功；2 规划失败；4 执行失败。
"""

from __future__ import annotations

import argparse
import json
import pathlib
import subprocess
import sys
import time

REPO = pathlib.Path(__file__).resolve().parents[1]
PLANNER = REPO / "scripts" / "plan_pose_ik.py"
EXECUTOR = REPO / "scripts" / "execute_assembly_chunks.py"
RECORD = REPO / "runtime" / "tool_change_pose.json"
DEFAULT_TCP = (0.80, 0.10, 0.60)

# 工具 z 竖直向下：绕 Y 轴 180°（R@[0,0,1] = [0,0,-1]）
TOOL_DOWN_QUAT = (0.0, 1.0, 0.0, 0.0)


JOINT_ORDER = ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
               "wrist_1_joint", "wrist_2_joint", "wrist_3_joint")


def read_tcp() -> tuple[list[float], list[float], list[float] | None] | None:
    """读当前 TCP 位姿与关节角（关节角是拆装位姿的物理真值）。"""
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import JointState
    rclpy.init(args=None)
    node = Node("read_tcp_for_tool_change")
    box: dict = {}
    node.create_subscription(PoseStamped, "/tcp_pose_broadcaster/pose",
                             lambda m: box.setdefault("p", m), 10)
    node.create_subscription(JointState, "/joint_states",
                             lambda m: box.setdefault("j", m), 10)
    deadline = time.time() + 5.0
    while ("p" not in box or "j" not in box) and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    if "p" not in box:
        return None
    p, q = box["p"].pose.position, box["p"].pose.orientation
    joints = None
    if "j" in box:
        d = dict(zip(box["j"].name, box["j"].position))
        if all(k in d for k in JOINT_ORDER):
            joints = [round(d[k] * 57.29577951308232, 2) for k in JOINT_ORDER]
    return [p.x, p.y, p.z], [q.x, q.y, q.z, q.w], joints


def read_joints() -> list[float] | None:
    """读当前六轴关节角（度）。"""
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    rclpy.init(args=None)
    node = Node("read_joints_for_tool_change")
    box: dict = {}
    node.create_subscription(JointState, "/joint_states",
                             lambda m: box.setdefault("j", m), 10)
    deadline = time.time() + 5.0
    while "j" not in box and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    if "j" not in box:
        return None
    d = dict(zip(box["j"].name, box["j"].position))
    if not all(k in d for k in JOINT_ORDER):
        return None
    return [d[k] * 57.29577951308232 for k in JOINT_ORDER]


def build_joint_plan(start_deg: list[float], goal_deg: list[float],
                     n_points: int = 25) -> dict:
    """当前关节 → 目标关节的关节空间直线插值计划。

    为什么用关节空间：末端未装工具时，"TCP 坐标"没有物理意义，只有关节角是
    真值。执行器会自己做碰撞校验、25° 分段与速度治理。
    """
    pts = []
    for i in range(n_points):
        s = i / (n_points - 1)
        q = [(a + (b - a) * s) * 3.141592653589793 / 180.0
             for a, b in zip(start_deg, goal_deg)]
        pts.append({"q": q, "t": float(i) * 0.25})
    return {"joint_names": list(JOINT_ORDER), "points": pts}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--execute", action="store_true", help="真正移动并记录")
    parser.add_argument("--tcp", help="覆盖目标 TCP，格式 x,y,z（m）")
    parser.add_argument("--payload-profile", default="empty", choices=["empty", "workpiece"],
                        help="负载工况：决定执行器的绝对力矩上限（读取 common.yaml：empty=30 N·m，workpiece=45 N·m）")
    parser.add_argument("--max-joint-speed", type=float, default=0.02,
                        help="关节速度上限（默认 0.02 rad/s，接近类慢速）")
    parser.add_argument("--pose-file", default=None,
                        help="位姿记录文件（默认 runtime/tool_change_pose.json；"
                             "装末端工具用 runtime/tool_install_pose.json）")
    parser.add_argument("--record", action="store_true",
                        help="只记录当前位置为易拆装位（不移动）")
    args = parser.parse_args()
    record_file = pathlib.Path(args.pose_file) if args.pose_file else RECORD

    if args.record:
        got = read_tcp()
        if got is None:
            print("读不到 TCP 位姿")
            return 2
        tcp, quat, joints = got
        record_file.write_text(json.dumps({
            "recorded_at": time.strftime("%Y-%m-%dT%H:%M"),
            "tcp": [round(v, 5) for v in tcp],
            "quat": [round(v, 6) for v in quat],
            "joints_deg": joints,
            "note": ("易拆装位置（所有者手动摆放）。joints_deg 是物理真值："
                     "换工具链后 TCP 会变，请按关节角重新折算，不要沿用 TCP 坐标。"),
        }, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"已记录当前位置：tcp={[round(v,4) for v in tcp]} 关节={joints} → {record_file}")
        return 0

    saved = json.loads(record_file.read_text(encoding="utf-8")) if record_file.exists() else {}
    joint_goal = saved.get("joints_deg") if isinstance(saved.get("joints_deg"), list) else None
    if joint_goal and not args.tcp:
        # 关节模式：物理真值，不依赖 TCP 定义（换工具链后依然有效）
        start = read_joints()
        if start is None:
            print("读不到当前关节角")
            return 2
        worst = max(abs(b - a) for a, b in zip(start, joint_goal))
        print("关节模式（物理真值，不依赖 TCP 定义）")
        print(f"  当前 [deg]: {[round(v, 1) for v in start]}")
        print(f"  目标 [deg]: {[round(v, 1) for v in joint_goal]}")
        print(f"  最大单轴行程 {worst:.1f}° → 预计分 {-(-worst // 25)} 段（每段 ≤25°）")
        plan = REPO / "runtime" / "plan_tool_change_joints.json"
        plan.write_text(json.dumps(build_joint_plan(start, joint_goal),
                                   ensure_ascii=False), encoding="utf-8")
        if not args.execute:
            print(f"  计划已写入 {plan}（未执行；确认后加 --execute）")
            return 0
        run = subprocess.run(
            [sys.executable, str(EXECUTOR), str(plan),
             "--max-joint-speed", str(args.max_joint_speed),
             "--payload-profile", str(args.payload_profile)],
            capture_output=True, text=True, timeout=3600)
        for line in (run.stdout or "").strip().splitlines()[-8:]:
            print("  " + line)
        if run.returncode != 0:
            print(f"执行失败 exit={run.returncode}")
            return 4
        after = read_joints()
        if after:
            err = [round(a - b, 2) for a, b in zip(after, joint_goal)]
            print(f"  到位关节 [deg]: {[round(v,1) for v in after]}")
            print(f"  与目标偏差 [deg]: {err}  max={max(abs(v) for v in err):.2f}°")
        return 0

    if args.tcp:
        tcp = tuple(float(v) for v in args.tcp.split(","))
        if len(tcp) != 3:
            print("--tcp 需要 3 个数：x,y,z")
            return 2
        quat = TOOL_DOWN_QUAT
    elif record_file.exists():
        # 2026-12-02 所有者：以他亲手摆放并记录的位姿为准，而不是脚本默认值
        saved = json.loads(record_file.read_text(encoding="utf-8"))
        tcp = tuple(float(v) for v in saved["tcp"])
        quat = tuple(float(v) for v in saved.get("quat") or TOOL_DOWN_QUAT)
        print("使用已记录的易拆装位（%s）" % saved.get("recorded_at", "?"))
    else:
        tcp = DEFAULT_TCP
        quat = TOOL_DOWN_QUAT

    print(f"目标易拆装位：TCP={list(tcp)}，工具 z 竖直向下")
    plan = REPO / "runtime" / "plan_tool_change_pose.json"
    built = subprocess.run(
        [sys.executable, str(PLANNER), *[f"{v:.6f}" for v in tcp],
         *[f"{v:.6f}" for v in quat], "--ik-seeds", "24", "--output", str(plan)],
        capture_output=True, text=True, timeout=300)
    for line in (built.stdout or "").strip().splitlines()[-5:]:
        print("  " + line)
    if built.returncode != 0:
        print(f"规划失败 exit={built.returncode}")
        return 2
    if not args.execute:
        print("  （未执行；确认后加 --execute）")
        return 0

    run = subprocess.run(
        [sys.executable, str(EXECUTOR), str(plan),
         "--max-joint-speed", str(args.max_joint_speed),
         "--goal-tolerance", "0.001"],
        capture_output=True, text=True, timeout=1800)
    for line in (run.stdout or "").strip().splitlines()[-6:]:
        print("  " + line)
    if run.returncode != 0:
        print(f"执行失败 exit={run.returncode}")
        return 4

    got = read_tcp()
    if got is None:
        print("已到位但读不到位姿，未记录")
        return 0
    actual, actual_q, actual_joints = got
    record_file.write_text(json.dumps({
        "recorded_at": time.strftime("%Y-%m-%dT%H:%M"),
        "tcp": [round(v, 5) for v in actual],
        "quat": [round(v, 6) for v in actual_q],
        "joints_deg": actual_joints,
        "target": [round(v, 5) for v in tcp],
        "note": "易拆装位置（工具 z 朝下、工作高度、远离本体与夹具），"
                "供拆换夹爪 / 加装 KWR75 用；由 goto_tool_change_pose.py 记录",
    }, ensure_ascii=False, indent=2), encoding="utf-8")
    err = [round((actual[i] - tcp[i]) * 1000, 2) for i in range(3)]
    print(f"  实际到位：{ [round(v,4) for v in actual] }  误差 {err} mm")
    print(f"  已记录 → {record_file}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
