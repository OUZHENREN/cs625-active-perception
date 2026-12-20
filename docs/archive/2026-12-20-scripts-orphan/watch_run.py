#!/usr/bin/env python3
"""只读的运行时哨兵：/rosout 的 WARN+ 与 safety/robot 模式变化，全部落盘。

为什么需要（2026-12-18 教训）：插入时机器人**真的**发生了 `safety_mode=9(FAULT)`
+ `robot_mode=3(POWER_OFF)`，而我当时的监听只写了 /rosout 的 WARN+，没有把
"安全/模式变化"单独告警，也没在每轮结束时主动汇报 → 所有者以为"没监测到"。
本脚本把这两类都记下来，并以 ALERT 标注，方便每轮结束前 grep 一遍。

用法：
    python3 scripts/watch_run.py            # 前台
    nohup python3 scripts/watch_run.py &    # 后台，日志在 runtime/watch_YYYYMMDD.log
"""
from __future__ import annotations
import datetime
import json
import pathlib
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rcl_interfaces.msg import Log
from eli_common_interface.msg import RobotMode, SafetyMode

REPO = pathlib.Path(__file__).resolve().parents[1]
LOG = REPO / "runtime" / f"watch_{time.strftime('%Y%m%d')}.log"
LEVELS = {10: "DEBUG", 20: "INFO", 30: "WARN", 40: "ERROR", 50: "FATAL"}
NOTE = ("empty JointState message", "planner_id field", "planning volume")
ALERT = ("estop", "e-stop", "emergency", "protective", "fault", "bus-off",
         "unable to find", "no valid plan", "aborted", "refused_contact",
         "force_guard", "effort_limit", "power off", "lost contact")


def rec(kind: str, text: str, extra: dict | None = None) -> None:
    line = {"t": datetime.datetime.now().strftime("%H:%M:%S"), "kind": kind,
            "msg": text[:400]}
    if extra:
        line.update(extra)
    LOG.parent.mkdir(parents=True, exist_ok=True)
    with LOG.open("a", encoding="utf-8") as handle:
        handle.write(json.dumps(line, ensure_ascii=False) + "\n")


def main() -> int:
    rclpy.init(args=None)
    node = Node("run_watch")
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    seen: dict[str, int] = {}

    def on_log(msg) -> None:
        text = str(msg.msg)
        level = LEVELS.get(int(msg.level), str(msg.level))
        low = text.lower()
        if any(k in low for k in NOTE):
            return
        kind = "ALERT" if any(k in low for k in ALERT) else ("WARN" if int(msg.level) >= 30 else "INFO")
        rec(kind, f"[{level}] {msg.name}: {text}")

    def on_state(name: str, names: dict) -> None:
        def cb(msg) -> None:
            value = int(msg.mode)
            if seen.get(name) == value:
                return
            seen[name] = value
            bad = (name == "safety" and value != 1) or (name == "robot" and value != 7)
            rec("ALERT" if bad else "INFO",
                f"{name}_mode = {value}({names.get(value, '?')})")
        return cb

    from execute_assembly_chunks import ROBOT_MODE_NAMES, SAFETY_MODE_NAMES
    node.create_subscription(Log, "/rosout", on_log, 100)
    node.create_subscription(SafetyMode, "/io_and_status_controller/safety_mode",
                             on_state("safety", SAFETY_MODE_NAMES), latched)
    node.create_subscription(RobotMode, "/io_and_status_controller/robot_mode",
                             on_state("robot", ROBOT_MODE_NAMES), latched)
    rec("INFO", f"哨兵启动 → {LOG}")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
