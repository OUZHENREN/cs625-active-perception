#!/usr/bin/env python3
"""Lightweight ROS 2 client for C++17 persistent_planner_executor smooth multi-segment execution.

Shared by recovery scripts (`return_workpiece_to_table.py`, `release_on_table_and_exit.py`) so
recovery trajectories execute as a single continuous C++17 blended motion with zero intermediate
stops, automatically falling back to `execute_assembly_chunks.py` if the persistent node is offline.
"""

from __future__ import annotations

import json
import time
from typing import Any, Sequence


def _get_or_create_smooth_handles(node: Any) -> dict[str, Any]:
    """Cache ROS 2 health client, trajectory publisher, and result waiter map on a shared node."""
    cached = getattr(node, "_cs625_smooth_handles", None)
    if isinstance(cached, dict):
        return cached
    from std_msgs.msg import String as RosString
    from std_srvs.srv import Trigger

    waiters: dict[str, dict[str, Any]] = {}

    def _on_res(msg: RosString) -> None:
        try:
            data = json.loads(msg.data)
            rid = str(data.get("req_id") or "")
            if rid in waiters:
                waiters[rid]["res"] = data
        except Exception:  # noqa: BLE001
            pass

    handles = {
        "health_cli": node.create_client(Trigger, "/cs625/planner/health"),
        "pub": node.create_publisher(RosString, "/cs625/executor/execute_trajectory", 10),
        "sub": node.create_subscription(RosString, "/cs625/executor/result", _on_res, 10),
        "waiters": waiters,
    }
    setattr(node, "_cs625_smooth_handles", handles)
    return handles


def try_cpp_smooth_execute(
    segments: Sequence[Sequence[Sequence[float]]],
    *,
    phase: str,
    speed_rad_s: float,
    carrying: bool = False,
    safety_profile: str = "loaded",
    segment_speed_caps: Sequence[float] | None = None,
    junction_blend_radii: Sequence[float] | None = None,
    blend_radius_rad: float = 0.04,
    contact_guard: bool = False,
    skip_collision_check: bool = False,
    drop_guard_until_seg: int = -1,
    max_accel_rad_s2: float = 0.25,
    launch_hold_sec: float = 0.6,
    timeout_s: float = 180.0,
    node: Any = None,
) -> tuple[bool, bool, str]:
    """Dispatch a multi-segment trajectory to `/cs625/executor/execute_trajectory`.

    Returns `(used_cpp, ok, detail)`. When `used_cpp` is False, the persistent C++17 executor
    is unavailable and the caller should fall back to `execute_assembly_chunks.py`.
    Pass an existing `rclpy.Node` via `node=` to reuse DDS discovery across sequential recovery phases.
    """
    clean_segs = [
        [[float(v) for v in q[:6]] for q in seg if len(q) >= 6]
        for seg in segments
        if seg and len(seg) >= 2
    ]
    if not clean_segs:
        return False, False, "empty_segments"

    try:
        import rclpy
        from rclpy.node import Node
        from std_msgs.msg import String as RosString
        from std_srvs.srv import Trigger
    except Exception:  # noqa: BLE001
        return False, False, ""

    owns_node = node is None
    did_init = False
    if owns_node:
        if not rclpy.ok():
            rclpy.init()
            did_init = True
        work_node = Node(f"cs625_smooth_cli_{int(time.time() * 1000) % 100000}")
    else:
        work_node = node

    req_id = f"rec_{int(time.time() * 1000)}_{id(clean_segs) % 10000}"
    got: dict[str, Any] = {}
    waiters: dict[str, dict[str, Any]] | None = None
    try:
        handles = _get_or_create_smooth_handles(work_node)
        health_cli = handles["health_cli"]
        pub = handles["pub"]
        waiters = handles["waiters"]

        if not health_cli.wait_for_service(timeout_sec=0.8):
            return False, False, ""
        hf = health_cli.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(work_node, hf, timeout_sec=1.5)
        hres = hf.result()
        if not hres or not hres.success or "execute=true" not in (hres.message or ""):
            return False, False, ""

        waiters[req_id] = got
        t_match = time.time() + 0.4
        while pub.get_subscription_count() == 0 and time.time() < t_match:
            rclpy.spin_once(work_node, timeout_sec=0.02)

        payload: dict[str, Any] = {
            "req_id": req_id,
            "phase": str(phase),
            "speed_rad_s": float(speed_rad_s),
            "max_accel_rad_s2": float(min(max_accel_rad_s2, 0.20) if carrying else min(max_accel_rad_s2, 0.35)),
            "launch_hold_sec": float(launch_hold_sec),
            "carrying": bool(carrying),
            "safety_profile": str(safety_profile),
            "contact_guard": bool(contact_guard),
            "skip_collision_check": bool(skip_collision_check),
            "blend_radius_rad": float(blend_radius_rad),
            "segments": clean_segs,
        }
        if int(drop_guard_until_seg) >= 0:
            payload["drop_guard_until_seg"] = int(drop_guard_until_seg)
        if segment_speed_caps is not None and len(segment_speed_caps) == len(clean_segs):
            payload["segment_speed_caps"] = [float(c) for c in segment_speed_caps]
        if junction_blend_radii is not None and len(junction_blend_radii) == max(0, len(clean_segs) - 1):
            payload["junction_blend_radii"] = [float(r) for r in junction_blend_radii]

        msg_out = RosString()
        msg_out.data = json.dumps(payload, separators=(",", ":"))
        pub.publish(msg_out)

        deadline = time.time() + float(timeout_s)
        while "res" not in got and time.time() < deadline:
            rclpy.spin_once(work_node, timeout_sec=0.05)

        if "res" not in got:
            return True, False, f"TIMEOUT({timeout_s:.0f}s) waiting for /cs625/executor/result ({phase})"
        res = got["res"]
        ok = bool(res.get("ok", False))
        detail = str(res.get("detail") or res.get("message") or ("SMOOTH_EXEC_OK" if ok else "SMOOTH_EXEC_FAILED"))
        return True, ok, detail
    finally:
        if waiters is not None:
            waiters.pop(req_id, None)
        if owns_node:
            try:
                work_node.destroy_node()
            except Exception:  # noqa: BLE001
                pass
            if did_init:
                try:
                    rclpy.shutdown()
                except Exception:  # noqa: BLE001
                    pass
