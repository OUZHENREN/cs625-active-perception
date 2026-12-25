#!/usr/bin/env python3
"""一键回到"J4 停车位姿"（2026-11-20 所有者定）。

为什么需要它
------------
J4 抱闸失效（2026-11-13 碰撞导致线束磨损）。断电后 J4 会自由摆动，末端可能甩到桌面/
夹具上。所有者找到一个"停车位姿"：其余五轴保持粗观测位附近，只把 J4 转到 −80.5°，
此时 J4 的转轴与重力方向平行，断电后重力对 J4 不产生力矩 —— 不会摆动。

这个脚本做两件事：
  1. 把当前六轴位姿记录进 config/tasks/common.yaml 的 j4_park_pose（--record）；
  2. 一键回到记录的那个位姿（默认动作），用于"下次开工/收工"的快速归位。

安全
----
  · 只走关节空间直线，目标位姿来自已验证记录，不做位姿搜索；
  · 规划交给 scripts/teaching/plan_joint_locked.py（它会校验关节限位与行程）；
  · 执行交给 scripts/execute_assembly_chunks.py（自动分段 + 速度治理 + 逐段复核）；
  · 默认 **只规划不动臂**；要动臂必须显式加 --execute。

用法
----
    # 记录当前位姿为停车位姿（所有者确认位置后）
    python3 scripts/goto_park_pose.py --record

    # 查看会怎么动（只规划，不动臂）
    python3 scripts/goto_park_pose.py

    # 真正执行
    python3 scripts/goto_park_pose.py --execute
"""

from __future__ import annotations

import argparse
import json
import pathlib
import subprocess
import sys

import yaml

REPO = pathlib.Path(__file__).resolve().parents[1]
COMMON = REPO / "config" / "tasks" / "common.yaml"
PLANNER = REPO / "scripts" / "teaching" / "plan_joint_locked.py"
EXECUTOR = REPO / "scripts" / "execute_assembly_chunks.py"
PLAN_FILE = pathlib.Path("/tmp/j4_park_pose_plan.json")

JOINT_ORDER = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
               "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
sys.path.insert(0, str(REPO / "scripts"))
from safety_limits import load_joint_limits_deg as _load_joint_limits_deg  # noqa: E402

ABSOLUTE_LIMITS_DEG = _load_joint_limits_deg()


def read_joints_and_tcp(timeout: float = 15.0):
    """读当前六轴（度）与 TCP；读不到返回 (None, None)。"""
    try:
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
    except Exception:  # noqa: BLE001
        return None, None
    import time as _time
    try:
        rclpy.init()
    except Exception:  # noqa: BLE001 - 已初始化
        pass
    node = Node("goto_park_pose_reader")
    joints: dict = {}
    tcp: dict = {}
    node.create_subscription(JointState, "/joint_states",
                             lambda m: joints.update(dict(zip(m.name, m.position))), 10)
    node.create_subscription(PoseStamped, "/tcp_pose_broadcaster/pose",
                             lambda m: tcp.setdefault("m", m), 10)
    deadline = _time.time() + timeout
    while (len([k for k in JOINT_ORDER if k in joints]) < 6 or "m" not in tcp) \
            and _time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    try:
        rclpy.shutdown()
    except Exception:  # noqa: BLE001
        pass
    if len([k for k in JOINT_ORDER if k in joints]) < 6:
        return None, None
    degrees = {name: joints[name] * 180.0 / 3.141592653589793 for name in JOINT_ORDER}
    message = tcp.get("m")
    tcp_values = None
    if message is not None:
        p, q = message.pose.position, message.pose.orientation
        tcp_values = ([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])
    return degrees, tcp_values


def record_pose() -> int:
    """把当前位姿写进 config 的 j4_park_pose（保留其他配置与注释）。"""
    degrees, tcp_values = read_joints_and_tcp()
    if degrees is None:
        print("读不到 /joint_states，无法记录")
        return 2
    for name, (low, high) in ABSOLUTE_LIMITS_DEG.items():
        value = degrees[name]
        if not (low <= value <= high):
            print(f"拒绝记录：{name} = {value:.1f}° 不在安全区间 [{low}, {high}]")
            return 3

    values = [round(degrees[name], 2) for name in JOINT_ORDER]
    tcp_text = ""
    if tcp_values is not None:
        position, quaternion = tcp_values
        tcp_text = ("  tcp:\n" + "".join(f"  - {v:.5f}\n" for v in position)
                    + "  quat:\n" + "".join(f"  - {v:.6f}\n" for v in quaternion))

    text = COMMON.read_text(encoding="utf-8")
    if "j4_park_pose:" not in text:
        print("config 里没有 j4_park_pose 段，拒绝自动插入（请先手工加占位）")
        return 4
    start = text.index("j4_park_pose:")
    # 找到该段结束（下一个顶格 key）
    end = len(text)
    for index in range(start + len("j4_park_pose:"), len(text)):
        if text[index] == "\n" and index + 1 < len(text) and text[index + 1] not in " \n\t#":
            end = index + 1
            break
    block = ("j4_park_pose:\n"
             "  recorded_at: \"" + __import__("datetime").datetime.now().isoformat(
                 timespec="minutes") + "\"\n"
             f"  j4_deg: {values[3]}\n"
             "  joints_deg:\n"
             + "".join(f"  - {value}      # {name}\n"
                       for value, name in zip(values, JOINT_ORDER))
             + tcp_text
             + "  note: J4 停车位姿：J4 转轴与重力平行，断电后重力不会带动 J4；\n"
               "    一键回位见 scripts/goto_park_pose.py（VS Code 任务 ⑪）。\n\n")
    COMMON.write_text(text[:start] + block + text[end:], encoding="utf-8")

    reloaded = yaml.safe_load(COMMON.read_text(encoding="utf-8"))
    check = reloaded.get("j4_park_pose") or {}
    if check.get("joints_deg") != values:
        print("写入后回读校验失败")
        return 5
    print("已记录 j4_park_pose：")
    for name, value in zip(JOINT_ORDER, values):
        print(f"  {name:<22}{value:9.2f}°")
    if tcp_values is not None:
        print(f"  TCP {[round(v, 4) for v in tcp_values[0]]}")
    return 0


PROFILE_META = {
    "long_term": (
        "long_term_park_pose",
        "长期断电首选（开阔木桌 15 cm 异形海绵托盘竖直位：TCP Y=0.809 m 距木桌前缘 404 mm、距配重块 241 mm、KWR75 0°、默认工具底距木桌 155.7 mm；换垫块高度可加 --pad-height-cm）",
    ),
    "suspended": (
        "long_term_suspended_pose",
        "长期断电悬空折中位（免垫块：|τ_J4|=6.48 N·m、KWR75 弯矩 1.66 N·m、净空 94.7 mm）",
    ),
    "standby": (
        "observe.standby_dual_table",
        "日常双桌待命基准位（偏工件桌、不遮顶置 USB、适合通电作业间待机，严禁作为 1 个月断电停机位）",
    ),
    "j4_legacy": (
        "j4_park_pose",
        "旧版 J4 停车位（2026-11-20，|τ_J4|=3.55 N·m、KWR75 弯矩 2.47 N·m）",
    ),
}


def solve_vertical_pad_park_deg(
    pad_height_cm: float,
    *,
    clearance_margin_cm: float = 0.8,
    base_joints_deg: list[float] | None = None,
) -> tuple[list[float], float]:
    """Adjust wooden-table vertical long-term park joints for an arbitrary pad block height (5..22 cm).

    Preserves strictly vertical KWR75 orientation (J2 + J3 + J4 = -270 deg, J5 = 90 deg, J1 = J6 = 90 deg)
    directly above the open wooden `workpiece_table` (`top_z = -0.10472 m`) with >= 80 mm self-clearance.
    Returns (joints_deg, achieved_gap_mm).
    """
    import numpy as np
    import real_roller_admittance_insert as rrai

    if not (5.0 <= float(pad_height_cm) <= 22.0):
        raise SystemExit(f"REFUSED: --pad-height-cm={pad_height_cm} 超出合理范围 [5.0, 22.0] cm")
    # Load wooden table top_z from config/cell_tables.yaml (fallback -0.10472 m)
    table_z = -0.10472
    tables_yaml = REPO / "config" / "cell_tables.yaml"
    if tables_yaml.is_file():
        try:
            tb = yaml.safe_load(tables_yaml.read_text(encoding="utf-8")) or {}
            table_z = float((tb.get("workpiece_table") or {}).get("top_z", table_z))
        except Exception:  # noqa: BLE001
            pass
    # Empirical offset between cs625_fk TCP_z and MuJoCo lowest tool geom_z at vertical 0° is 130.0 mm
    target_gap_mm = float(pad_height_cm) * 10.0 + float(clearance_margin_cm) * 10.0
    target_tcp_z = table_z + (target_gap_mm + 130.0) / 1000.0
    seed = list(base_joints_deg or [78.0, -116.0, -117.0, -37.0, 90.0, 78.0])
    j1 = float(seed[0])
    best: tuple[float, list[float], float] | None = None
    for j2 in range(-125, -78):
        for j3 in range(-152, -98):
            j4 = -270 - j2 - j3
            if not (-120 <= j4 <= 120):
                continue
            qd = [j1, float(j2), float(j3), float(j4), 90.0, j1]
            if not all(ABSOLUTE_LIMITS_DEG[jn][0] <= v <= ABSOLUTE_LIMITS_DEG[jn][1] for jn, v in zip(JOINT_ORDER, qd)):
                continue
            tcp = rrai.cs625_fk(np.radians(qd))["T_tcp"][:3, 3]
            if not (0.76 <= float(tcp[1]) <= 0.96):
                continue
            err_mm = abs((float(tcp[2]) - target_tcp_z) * 1000.0)
            # Stay on open wooden table (Y ~0.81 m, far from rear counterweight) and close to target height
            cost = err_mm * 3.0 + abs(float(tcp[1]) - 0.81) * 15.0 + abs(j3 + 117) * 0.10
            gap_mm = (float(tcp[2]) - 0.130 - table_z) * 1000.0
            if best is None or cost < best[0]:
                best = (cost, qd, gap_mm)
    if best is None or abs(best[2] - target_gap_mm) > 15.0:
        raise SystemExit(f"REFUSED: 无法在安全区间内为 {pad_height_cm:.1f} cm 垫块求得竖直木桌停机位")
    return best[1], round(best[2], 1)


def load_profile_spec(profile: str = "long_term") -> tuple[list[float], str]:
    config = yaml.safe_load(COMMON.read_text(encoding="utf-8")) or {}
    key, desc = PROFILE_META.get(profile, PROFILE_META["long_term"])
    if key == "observe.standby_dual_table":
        pose = ((config.get("observe") or {}).get("standby_dual_table")) or {}
    else:
        pose = config.get(key) or {}
    values = pose.get("joints_deg")
    if not values or len(values) != 6:
        raise SystemExit(f"config 的 {key}.joints_deg 不是 6 个数，先检查 common.yaml 或用 --record 记录")
    return [float(v) for v in values], desc


def load_target_deg(profile: str = "long_term") -> list[float]:
    target, _ = load_profile_spec(profile)
    return target


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument(
        "--profile",
        choices=tuple(PROFILE_META.keys()),
        default="long_term",
        help="停机/待命档位：long_term(过年竖直软垫卸荷，默认) | suspended(免垫块悬空) | standby(日常基准位) | j4_legacy(旧J4位)",
    )
    parser.add_argument(
        "--pad-height-cm",
        type=float,
        default=0.0,
        help="仅 long_term 档有效：按现场实际垫块高度（cm，如 8.5 / 12.0）自动重算木桌上方竖直停机位（预留 +0.8 cm 塞入余量）",
    )
    parser.add_argument("--dry-run", action="store_true",
                        help="仅离线打印目标关节角、安全限位校验与物理建议（不依赖 ROS，不动臂）")
    parser.add_argument("--record", action="store_true",
                        help="把当前六轴位姿记录为 j4_park_pose（不改动机械臂）")
    parser.add_argument("--execute", action="store_true",
                        help="真正移动机械臂（默认只规划）")
    args = parser.parse_args(argv)

    if args.record:
        return record_pose()

    target, desc = load_profile_spec(args.profile)
    if args.profile == "long_term" and float(args.pad_height_cm) > 0.0:
        target, gap_mm = solve_vertical_pad_park_deg(float(args.pad_height_cm), base_joints_deg=target)
        desc = f"{desc} | 已按实测垫块 {args.pad_height_cm:.1f} cm 重算停机净距={gap_mm:.1f} mm"
    print(f"[park:{args.profile}] {desc}")
    for name, val in zip(JOINT_ORDER, target):
        lo, hi = ABSOLUTE_LIMITS_DEG[name]
        if not (lo <= val <= hi):
            print(f"REFUSED: 目标 {name}={val:.2f}° 超出绝对安全区间 [{lo}, {hi}]")
            return 3
    if args.dry_run:
        print("目标六轴关节角（全部通过绝对安全区间校验）：")
        for name, val in zip(JOINT_ORDER, target):
            print(f"  {name:<22}{val:9.2f}°")
        print("（dry-run 完成，未触发真机运动）")
        return 0

    current, _ = read_joints_and_tcp()
    if current is None:
        print("读不到 /joint_states，无法回位")
        return 2

    travel = {name: target[i] - current[name] for i, name in enumerate(JOINT_ORDER)}
    worst = max(travel.items(), key=lambda kv: abs(kv[1]))
    print("目标停机/待命位姿 vs 当前：")
    for name in JOINT_ORDER:
        print(f"  {name:<22}{current[name]:9.2f}° → {target[JOINT_ORDER.index(name)]:9.2f}°"
              f"  (Δ {travel[name]:+7.2f}°)")
    if max(abs(v) for v in travel.values()) < 0.5:
        print("\n当前已经在目标位姿附近（所有关节 <0.5°），无需移动。")
        return 0
    print(f"\n最大关节行程：{worst[0]} {worst[1]:+.1f}°"
          + ("（单段安全区间内直接平滑执行）" if abs(worst[1]) > 25 else ""))

    joints_arg = ",".join(f"{v:.3f}" for v in target)
    plan = subprocess.run(
        [sys.executable, str(PLANNER), "--joints", joints_arg,
         "--output", str(PLAN_FILE)],
        capture_output=True, text=True, timeout=300)
    for line in (plan.stdout or "").strip().splitlines():
        print("  " + line)
    if plan.returncode != 0:
        print(f"规划失败（exit {plan.returncode}）：不移动")
        return 4

    if not args.execute:
        print(f"\n计划已写出：{PLAN_FILE}")
        print("（未执行；确认后加 --execute）")
        return 0

    run = subprocess.run(
        [sys.executable, str(EXECUTOR), str(PLAN_FILE),
         "--time-scale", "1.0", "--goal-tolerance", "0.001",
         "--verify-final", "0.004", "--fault-poll", "0.1",
         "--phase", "goto_park_pose", "--max-joint-speed", "0.20"],
        capture_output=True, text=True, timeout=900)
    output = run.stdout or ""
    for line in output.strip().splitlines():
        if any(key in line for key in ("speed governor", "安全换位段", "status=",
                                       "ALL_ASSEMBLY", "REFUSED", "FAILED", "取消")):
            print("  " + line.strip())
    if run.returncode != 0 or "ALL_ASSEMBLY_CHUNKS_OK" not in output:
        print(f"执行失败（rc={run.returncode}）："
              + (output.strip().splitlines()[-1] if output.strip() else "?"))
        return 5
    print(f"\n已回到目标位姿 ({args.profile})。")
    if args.profile == "long_term":
        print("提示：夹爪当前正位于开阔木桌上方（TCP Y=0.81 m，距配重块 24 cm，默认底端距木桌 15.6 cm），断电前请在夹爪下方平放 15 cm 白色海绵托盘托底（更换垫块高度可用 --pad-height-cm 微调），再关闭电源。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
