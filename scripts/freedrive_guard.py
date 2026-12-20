#!/usr/bin/env python3
"""Safe wrapper for official CS625 freedrive_controller (unloaded hand-guiding).

Safety contract (never bypass):
  1. Defaults to --dry-run (prints exact controller switch + heartbeat plan without touching robot).
  2. Refuses to enable if carrying_workpiece=True or gripper span > 245 mm (9.85 kg drop guard!).
  3. Requires four-gate control_health check before activating --apply.
  4. Publishes >1 Hz dead-man heartbeat on /freedrive_controller/enable_freedrive (2 Hz default);
     monitors /joint_states against authoritative scripts/safety_limits.py joint limits and auto-exits
     back to arm_controller cleanly on SIGINT, timeout, or boundary breach.
"""

from __future__ import annotations

import argparse
import math
import pathlib
import signal
import subprocess
import sys
import time

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

import safety_limits as sl  # noqa: E402


def check_preconditions(*, carrying_workpiece: bool, gripper_span_mm: float) -> tuple[bool, str]:
    if carrying_workpiece:
        return False, "REFUSE: 空载限制——当前标记为携带 9.85 kg 工件，禁止开启自由拖拽"
    if gripper_span_mm > 245.0:
        return False, f"REFUSE: 夹爪跨距 {gripper_span_mm:.1f} mm > 245 mm（疑似夹持工件），禁止开启自由拖拽"
    return True, "OK: 空载校验通过"


def joint_within_freedrive_margin(joint_positions: dict[str, float], margin_deg: float = 5.0) -> tuple[bool, str]:
    margin_rad = math.radians(margin_deg)
    for name, lo, hi in sl.load_joint_limits_rad():
        if name not in joint_positions:
            continue
        q = float(joint_positions[name])
        if q < lo + margin_rad or q > hi - margin_rad:
            return (
                False,
                f"关节 {name}={math.degrees(q):.1f}deg 接近安全限位 [{math.degrees(lo):.0f},{math.degrees(hi):.0f}]deg",
            )
    return True, "OK"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Safe wrapper around official CS625 freedrive_controller")
    ap.add_argument("--apply", action="store_true", help="Actually switch to freedrive_controller on live stack")
    ap.add_argument("--dry-run", action="store_true", help="Print plan without touching controllers (default)")
    ap.add_argument("--carrying-workpiece", action="store_true", help="Explicit flag if workpiece is carried (will REFUSE)")
    ap.add_argument("--gripper-span-mm", type=float, default=240.0, help="Current gripper span in mm")
    ap.add_argument("--duration-s", type=float, default=30.0, help="Auto-stop safety timeout (s)")
    ap.add_argument("--heartbeat-hz", type=float, default=2.0, help="Dead-man heartbeat rate (>1 Hz required)")
    args = ap.parse_args(argv)

    ok, msg = check_preconditions(
        carrying_workpiece=args.carrying_workpiece,
        gripper_span_mm=args.gripper_span_mm,
    )
    print(f"[freedrive_guard] {msg}")
    if not ok:
        return 2

    if args.heartbeat_hz <= 1.0:
        print("[freedrive_guard] REFUSE: heartbeat-hz must be > 1.0 Hz")
        return 2

    if not args.apply or args.dry_run:
        print("[freedrive_guard] DRY-RUN（未操作真机控制器）：")
        print("  1. 校验四门健康检查: python3 scripts/control_health.py")
        print("  2. 切换控制器: ros2 control switch_controllers --deactivate scaled_joint_trajectory_controller --activate freedrive_controller")
        print(f"  3. 以 {args.heartbeat_hz:.1f} Hz 发送 /freedrive_controller/enable_freedrive (Bool=True)，最长 {args.duration_s:.1f} s")
        print("  4. 监控 /joint_states 与安全限位 (5 deg 裕度)，任一触发或 Ctrl-C 立即发 False 并切回轨迹控制器")
        return 0

    # Live --apply path: check control_health.py first
    health = subprocess.run([sys.executable, str(REPO_ROOT / "scripts" / "control_health.py")], check=False)
    if health.returncode != 0:
        print("[freedrive_guard] REFUSE: control_health.py 未通过四门检查，拒绝切入自由拖拽")
        return 3

    import rclpy
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Bool

    rclpy.init()
    node = rclpy.create_node("cs625_freedrive_guard")
    pub = node.create_publisher(Bool, "/freedrive_controller/enable_freedrive", 10)
    latest_joints: dict[str, float] = {}

    def _on_js(msg: JointState):
        for n, p in zip(msg.name, msg.position):
            latest_joints[n] = float(p)

    node.create_subscription(JointState, "/joint_states", _on_js, 10)
    stop_flag = False

    def _sig(_s, _f):
        nonlocal stop_flag
        stop_flag = True

    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)

    try:
        subprocess.run(
            [
                "ros2", "control", "switch_controllers",
                "--deactivate", "scaled_joint_trajectory_controller",
                "--activate", "freedrive_controller",
            ],
            check=True,
        )
        t0 = time.monotonic()
        period = 1.0 / args.heartbeat_hz
        while not stop_flag and (time.monotonic() - t0) < args.duration_s:
            rclpy.spin_once(node, timeout_sec=0.05)
            j_ok, j_msg = joint_within_freedrive_margin(latest_joints)
            if not j_ok:
                print(f"[freedrive_guard] SAFETY STOP: {j_msg}")
                break
            pub.publish(Bool(data=True))
            time.sleep(period)
    finally:
        for _ in range(3):
            pub.publish(Bool(data=False))
            time.sleep(0.05)
        subprocess.run(
            [
                "ros2", "control", "switch_controllers",
                "--deactivate", "freedrive_controller",
                "--activate", "scaled_joint_trajectory_controller",
            ],
            check=False,
        )
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
