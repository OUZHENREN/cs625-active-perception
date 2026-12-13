#!/usr/bin/env python3
"""切换末端负载（空载 / 带工件）—— 抓取前后各调一次。

为什么需要
----------
控制器按"当前负载"做重力补偿。空载 6.409 kg、带工件 16.259 kg 相差近 10 kg，
用错值会让关节持续多出力（2026-12-13 实测：错设 23.58 kg 时抬升 effort 顶到看门狗门限）。

数据来源
--------
config/tasks/common.yaml:
    tool_payload_empty_kg / tool_payload_empty_cog_mm
    tool_payload_with_workpiece_kg / tool_payload_with_workpiece_cog_mm
坐标系：法兰（flange）系。服务收米，配置写毫米，本脚本做换算。

用法
----
    python3 scripts/set_payload.py --profile empty        # 释放工件后 / 空走
    python3 scripts/set_payload.py --profile workpiece    # 夹住工件后
    python3 scripts/set_payload.py --show                 # 只读当前（走 Dashboard）
退出码：0 成功；2 参数/服务不可用；4 控制器回报失败。
"""
from __future__ import annotations

import argparse
import pathlib
import socket

import yaml

REPO = pathlib.Path(__file__).resolve().parents[1]
CFG = REPO / "config" / "tasks" / "common.yaml"
def robot_ip() -> str:
    """控制器 IP 不硬编码：优先环境变量，其次 ~/.cs625_local.env 的 CS625_ROBOT_IP。"""
    import os
    ip = os.environ.get("CS625_ROBOT_IP")
    if ip:
        return ip
    env = pathlib.Path.home() / ".cs625_local.env"
    if env.exists():
        for line in env.read_text(encoding="utf-8").splitlines():
            line = line.strip()
            if line.startswith("CS625_ROBOT_IP="):
                return line.split("=", 1)[1].strip().strip('"\'')
    return ""


def profiles() -> dict:
    c = yaml.safe_load(CFG.read_text(encoding="utf-8"))
    return {
        "empty": (float(c["tool_payload_empty_kg"]), list(map(float, c["tool_payload_empty_cog_mm"]))),
        "workpiece": (float(c["tool_payload_with_workpiece_kg"]),
                      list(map(float, c["tool_payload_with_workpiece_cog_mm"]))),
    }


def dashboard_payload() -> str:
    try:
        ip = robot_ip()
        if not ip:
            return "(未配置 CS625_ROBOT_IP)"
        s = socket.create_connection((ip, 29999), timeout=4)
        s.settimeout(4)
        s.recv(2048)
        s.sendall(b"payload\n")
        import time
        time.sleep(0.4)
        out = s.recv(2048).decode(errors="replace").strip()
        s.close()
        return out
    except Exception as exc:                      # noqa: BLE001
        return f"(读取失败: {type(exc).__name__})"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--profile", choices=("empty", "workpiece"))
    ap.add_argument("--show", action="store_true")
    args = ap.parse_args()

    p = profiles()
    if args.show or not args.profile:
        print("控制器当前负载：", dashboard_payload())
        for k, (m, cog) in p.items():
            print(f"  {k:9s} {m:8.3f} kg  cog(法兰, mm) {cog}")
        return 0

    mass, cog_mm = p[args.profile]
    print(f"切换负载 → {args.profile}: {mass:.3f} kg, cog {cog_mm} mm")
    print("切换前：", dashboard_payload())

    import rclpy
    from rclpy.node import Node
    from eli_common_interface.srv import SetPayload

    rclpy.init(args=None)
    node = Node("set_payload_cli")
    cli = node.create_client(SetPayload, "/io_and_status_controller/set_payload")
    if not cli.wait_for_service(timeout_sec=8.0):
        print("服务不可用：/io_and_status_controller/set_payload")
        node.destroy_node()
        rclpy.shutdown()
        return 2
    req = SetPayload.Request()
    req.mass = mass
    req.center_of_gravity.x = cog_mm[0] / 1000.0
    req.center_of_gravity.y = cog_mm[1] / 1000.0
    req.center_of_gravity.z = cog_mm[2] / 1000.0
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=15.0)
    ok = bool(fut.result().success) if fut.result() is not None else False
    node.destroy_node()
    rclpy.shutdown()

    import time
    time.sleep(1.0)
    print("切换后：", dashboard_payload())
    if not ok:
        print("控制器回报失败")
        return 4
    print("完成")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
