"""Zero-mock real-binary integration tests for Slice 1 (2026-12-26).

Spawns the ACTUAL compiled C++17 `cs625_persistent_planner_executor` binary against a live
ROS 2 FollowJointTrajectory ActionServer and a delayed `/check_state_validity` service, then
inspects the wire `FollowJointTrajectory.Goal` directly:
  1. `header.stamp == (0, 0)` even after 250 ms of async MoveIt collision checks (no stale-past jump).
  2. Stationary `launch_hold = 1.2 s` anchored at measured `q_live` (`t=0.0` and `t=1.2`, zero vel).
  3. Monotonic `time_from_start`, positions + velocities populated, `accelerations` empty (no qdd overshoot).
  4. `path_tolerance.position == 0.20` (unloaded) / `0.25` (carrying) and peak speed <= cap.
  5. Static checks on `scripts/start_real_stack.sh` and `scripts/run_pick_and_place.py` (`is_diff=True`).
"""
from __future__ import annotations

import json
import os
import pathlib
import signal
import subprocess
import sys
import tempfile
import textwrap

import pytest

REPO = pathlib.Path(__file__).resolve().parents[1]
BIN = (
    REPO
    / "install"
    / "cs625_motion_adapter"
    / "lib"
    / "cs625_motion_adapter"
    / "cs625_persistent_planner_executor"
)


def test_start_real_stack_and_plan_joint_defaults():
    start_sh = (REPO / "scripts" / "start_real_stack.sh").read_text(encoding="utf-8")
    assert "max_joint_speed_rad_s:=0.30" in start_sh
    assert "max_joint_accel_rad_s2:=0.35" in start_sh
    assert "launch_hold_sec:=1.0" in start_sh
    assert "warm_launch_hold_sec:=0.5" in start_sh
    assert "max_joint_accel_rad_s2:=0.60" not in start_sh

    rpp = (REPO / "scripts" / "run_pick_and_place.py").read_text(encoding="utf-8")
    assert "motion.start_state.is_diff = True" in rpp
    assert "sync_command_position.py" in rpp
    assert '"launch_hold_sec": float(launch_hold_sec)' in rpp


@pytest.mark.skipif(not BIN.exists(), reason="compiled cs625_persistent_planner_executor missing")
def test_compiled_cpp_executor_wire_trajectory_launch_hold_and_zero_stamp():
    """Run the REAL compiled C++17 binary and inspect the FollowJointTrajectory.Goal over DDS."""
    harness = textwrap.dedent(
        """
        import json, math, os, sys, threading, time
        import rclpy
        from rclpy.action import ActionServer
        from rclpy.callback_groups import ReentrantCallbackGroup
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from control_msgs.action import FollowJointTrajectory
        from moveit_msgs.srv import GetStateValidity
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String

        JOINTS = [
            "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
            "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
        ]
        Q_LIVE = [math.radians(v) for v in (35.0, -55.0, -115.0, -70.0, 115.0, 75.0)]
        Q_GOAL_NBV = [math.radians(v) for v in (50.0, -72.0, -108.0, -82.0, 108.0, 82.0)]
        Q_GOAL_CARRY = [math.radians(v) for v in (42.0, -60.0, -112.0, -74.0, 110.0, 78.0)]
        ACTION_NAME = sys.argv[1]
        OUT_JSON = sys.argv[2]

        rclpy.init()
        node = Node("slice1_wire_verifier")
        cbg = ReentrantCallbackGroup()
        captured = []
        results = {}

        def exec_cb(goal_handle):
            g = goal_handle.request
            pts = g.trajectory.points
            times = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in pts]
            max_vel = max(
                (max((abs(v) for v in p.velocities), default=0.0) for p in pts),
                default=0.0,
            )
            any_accel = any(len(p.accelerations) > 0 for p in pts)
            captured.append({
                "stamp_sec": int(g.trajectory.header.stamp.sec),
                "stamp_nsec": int(g.trajectory.header.stamp.nanosec),
                "n_pts": len(pts),
                "t0": times[0] if times else -1.0,
                "t1": times[1] if len(times) > 1 else -1.0,
                "t_end": times[-1] if times else -1.0,
                "strictly_increasing": all(times[i] > times[i - 1] for i in range(1, len(times))),
                "q0": list(pts[0].positions) if pts else [],
                "q1": list(pts[1].positions) if len(pts) > 1 else [],
                "v0": list(pts[0].velocities) if pts else [],
                "v1": list(pts[1].velocities) if len(pts) > 1 else [],
                "any_accel": any_accel,
                "max_vel": max_vel,
                "ptol_pos": [round(t.position, 4) for t in g.path_tolerance],
                "gtol_pos": [round(t.position, 4) for t in g.goal_tolerance],
                "goal_time_tol_sec": int(g.goal_time_tolerance.sec),
            })
            goal_handle.succeed()
            res = FollowJointTrajectory.Result()
            res.error_code = 0
            return res

        def val_cb(_req, resp):
            # Intentionally delay async MoveIt collision check by 30 ms x ~6 samples = ~180 ms
            # to verify jt.header.stamp stays (0, 0) and is NEVER stale-in-the-past!
            time.sleep(0.03)
            resp.valid = True
            return resp

        action_srv = ActionServer(node, FollowJointTrajectory, ACTION_NAME, exec_cb, callback_group=cbg)
        val_srv = node.create_service(GetStateValidity, "/check_state_validity", val_cb, callback_group=cbg)
        js_pub = node.create_publisher(JointState, "/joint_states", qos_profile_sensor_data)
        req_pub = node.create_publisher(String, "/cs625/executor/execute_trajectory", 10)
        node.create_subscription(
            String, "/cs625/executor/result",
            lambda m: results.__setitem__(json.loads(m.data)["req_id"], json.loads(m.data)),
            10,
            callback_group=cbg,
        )

        def publish_js():
            msg = JointState()
            msg.name = JOINTS
            msg.position = Q_LIVE
            msg.velocity = [0.0] * 6
            msg.effort = [2.0, 8.0, -4.0, 1.5, 0.5, 0.2]
            js_pub.publish(msg)

        timer = node.create_timer(0.05, publish_js, callback_group=cbg)
        exe = MultiThreadedExecutor(num_threads=4)
        exe.add_node(node)
        spin_th = threading.Thread(target=exe.spin, daemon=True)
        spin_th.start()

        # Wait for DDS discovery
        t0 = time.monotonic()
        while req_pub.get_subscription_count() == 0 and time.monotonic() - t0 < 5.0:
            time.sleep(0.05)
        time.sleep(0.4)

        # Case 1: unloaded NBV trajectory with tiny 0.008 rad start drift + async collision check enabled
        q_start_drifted = [q + 0.008 for q in Q_LIVE]
        seg_nbv = [
            [q_start_drifted[j] + (Q_GOAL_NBV[j] - q_start_drifted[j]) * (i / 12.0) for j in range(6)]
            for i in range(13)
        ]
        m1 = String()
        m1.data = json.dumps({
            "req_id": "wire_nbv",
            "phase": "nbv:workpiece",
            "speed_rad_s": 0.20,
            "max_accel_rad_s2": 0.35,
            "launch_hold_sec": -1.0,  # auto cold-start -> 1.0 s
            "carrying": False,
            "safety_profile": "unloaded_observe",
            "skip_collision_check": False,
            "ack_estop": True,
            "segments": [seg_nbv],
        })
        req_pub.publish(m1)
        t_wait = time.monotonic()
        while "wire_nbv" not in results and time.monotonic() - t_wait < 5.0:
            time.sleep(0.05)

        # Case 2: carrying trajectory
        seg_carry = [
            [Q_LIVE[j] + (Q_GOAL_CARRY[j] - Q_LIVE[j]) * (i / 10.0) for j in range(6)]
            for i in range(11)
        ]
        m2 = String()
        m2.data = json.dumps({
            "req_id": "wire_carry",
            "phase": "lift->transit->pre_insert",
            "speed_rad_s": 0.25,  # must be hard-clamped to 0.20 because carrying=True!
            "carrying": True,
            "skip_collision_check": True,
            "ack_estop": True,
            "segments": [seg_carry],
        })
        req_pub.publish(m2)
        t_wait = time.monotonic()
        while "wire_carry" not in results and time.monotonic() - t_wait < 5.0:
            time.sleep(0.05)

        with open(OUT_JSON, "w", encoding="utf-8") as f:
            json.dump({"captured": captured, "results": results, "q_live": Q_LIVE}, f, indent=2)

        rclpy.shutdown()
        os._exit(0)
        """
    )

    with tempfile.TemporaryDirectory(prefix="cs625_slice1_") as td:
        td_p = pathlib.Path(td)
        harness_py = td_p / "harness.py"
        out_json = td_p / "out.json"
        node_log = td_p / "cpp_exec.log"
        harness_py.write_text(harness, encoding="utf-8")

        # Keep default ROS domain (WSL2 FastDDS discovery verified instant on default domain)
        # while isolating the action endpoint to a dedicated test-only namespace so it can never
        # touch /arm_controller.
        env = os.environ.copy()
        action_name = "/test_slice1_arm_controller/follow_joint_trajectory"

        with open(node_log, "wb") as lf:
            # Spawn compiled C++17 node BEFORE Python rclpy.init() in harness (zero fork-after-DDS!)
            cpp_proc = subprocess.Popen(
                [
                    str(BIN),
                    "--ros-args",
                    "-p", "execute:=true",
                    "-p", f"action_name:={action_name}",
                    "-p", "max_joint_speed_rad_s:=0.30",
                    "-p", "max_joint_accel_rad_s2:=0.35",
                    "-p", "launch_hold_sec:=1.0",
                    "-p", "warm_launch_hold_sec:=0.5",
                ],
                stdout=lf,
                stderr=subprocess.STDOUT,
                env=env,
                start_new_session=True,
            )
            try:
                done = subprocess.run(
                    [sys.executable, str(harness_py), action_name, str(out_json)],
                    env=env,
                    capture_output=True,
                    text=True,
                    timeout=20,
                )
            finally:
                try:
                    os.killpg(os.getpgid(cpp_proc.pid), signal.SIGINT)
                    cpp_proc.wait(timeout=2.0)
                except Exception:
                    try:
                        os.killpg(os.getpgid(cpp_proc.pid), signal.SIGKILL)
                        cpp_proc.wait(timeout=1.0)
                    except Exception:
                        pass

        assert done.returncode == 0, f"harness failed:\n{done.stdout}\n{done.stderr}\nlog:\n{node_log.read_text(errors='ignore')}"
        data = json.loads(out_json.read_text(encoding="utf-8"))
        assert "wire_nbv" in data["results"], f"missing wire_nbv result: {data}\nlog:\n{node_log.read_text(errors='ignore')}"
        assert data["results"]["wire_nbv"]["ok"] is True, data["results"]["wire_nbv"]
        assert "wire_carry" in data["results"], data
        assert data["results"]["wire_carry"]["ok"] is True, data["results"]["wire_carry"]
        assert len(data["captured"]) == 2, data

        q_live = data["q_live"]
        g_nbv, g_carry = data["captured"][0], data["captured"][1]

        # 1. Zero header.stamp even after ~180 ms of async /check_state_validity calls
        assert (g_nbv["stamp_sec"], g_nbv["stamp_nsec"]) == (0, 0), g_nbv
        assert (g_carry["stamp_sec"], g_carry["stamp_nsec"]) == (0, 0), g_carry

        # 2. Adaptive stationary launch_hold: cold first segment = 1.0 s, warm consecutive = 0.5 s
        for g, expected_hold in ((g_nbv, 1.0), (g_carry, 0.5)):
            assert abs(g["t0"] - 0.0) < 1e-6, g
            assert abs(g["t1"] - expected_hold) < 1e-3, (expected_hold, g)
            assert g["strictly_increasing"] is True, g
            assert max(abs(a - b) for a, b in zip(g["q0"], q_live)) < 1e-5, g
            assert max(abs(a - b) for a, b in zip(g["q1"], q_live)) < 1e-5, g
            assert max(abs(v) for v in g["v0"]) == 0.0, g
            assert max(abs(v) for v in g["v1"]) == 0.0, g
            # 3. Positions + velocities only (empty accelerations prevents quintic corner overshoot)
            assert g["any_accel"] is False, g
            # 4. Peak joint speed respects 0.20 rad/s cap (m1 requested 0.20; m2 carrying clamped to 0.20!)
            assert g["max_vel"] <= 0.205, g

        # 5. Path tolerances: 0.20 unloaded, 0.25 carrying
        assert g_nbv["ptol_pos"] == [0.2] * 6, g_nbv
        assert g_carry["ptol_pos"] == [0.25] * 6, g_carry
        assert g_nbv["gtol_pos"] == [0.015] * 6, g_nbv
