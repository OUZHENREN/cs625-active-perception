#!/usr/bin/env python3
"""Slice D 零 mock 验收：桌上 L 型逆退脱困、报错可读化、3D 预演自动收口与控制台接口/前端元素。"""

from __future__ import annotations

import json
import math
import pathlib
import subprocess
import sys
import time

import numpy as np
import pytest
from starlette.testclient import TestClient

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
SCRIPTS_DIR = REPO_ROOT / "scripts"
for _p in (str(REPO_ROOT), str(SCRIPTS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import execute_assembly_chunks as eac
import real_roller_admittance_insert as rrai
import release_on_table_and_exit as rote
from cs625_hmi.server import _extract_readable_phase_error, create_app
from cs625_hmi.sim_runtime import MuJoCoSimRuntime
from pipeline.carry_trace import write_executor_chunk_json


def test_on_table_exit_refuses_in_slot_and_hover_and_plans_exact_l_shaped_exit(tmp_path: pathlib.Path):
    """验证 release_on_table_and_exit.py 对槽内/悬空严格拒止 REFUSED_NOT_ON_TABLE，对木桌位生成精确三段 L 型规划且通过真实执行器解析。"""
    # 1. In-slot pose (Y < 0.45 m) -> MUST refuse REFUSED_NOT_ON_TABLE
    ok_slot, code_slot, _ = rote.check_on_table_preconditions([1.15, 0.05, 0.25])
    assert not ok_slot and code_slot == "REFUSED_NOT_ON_TABLE"

    # 2. Suspended mid-air pose (Z > 0.35 m) -> MUST refuse REFUSED_NOT_ON_TABLE
    ok_air, code_air, _ = rote.check_on_table_preconditions([0.85, 0.60, 0.52])
    assert not ok_air and code_air == "REFUSED_NOT_ON_TABLE"

    # CLI rejection check (standby pose has TCP Z=0.857 m, Y=0.186 m -> rc=12 REFUSED_NOT_ON_TABLE)
    proc_refuse = subprocess.run(
        [
            sys.executable,
            str(SCRIPTS_DIR / "release_on_table_and_exit.py"),
            "--dry-run",
            "--joints-deg",
            "35,-55,-115,-70,115,75",
            "--json",
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc_refuse.returncode == 12
    assert json.loads(proc_refuse.stdout)["code"] == "REFUSED_NOT_ON_TABLE"

    # 3. Seated wooden-table grasp pose (matching Slice A symmetric grasp: TCP Z≈0.218 m, Y≈0.600 m)
    q_grasp_deg = [43.4909, -123.3279, -98.2742, -48.2948, 90.5716, 55.2680]
    plan = rote.build_on_table_exit_plan(np.radians(q_grasp_deg))
    assert plan.ok is True, plan.reason
    assert plan.code == "PLAN_OK"
    assert len(plan.backoff_waypoints) >= 8
    assert len(plan.lift_waypoints) >= 20
    assert len(plan.standby_waypoints) >= 20

    # Verify exact +8.5 mm along +tool_X (zero tool_Y lateral scrape!)
    T0 = rrai.cs625_fk(np.radians(q_grasp_deg))["T_tcp"]
    p0 = T0[:3, 3]
    R0 = T0[:3, :3]
    p1 = rrai.cs625_fk(np.asarray(plan.backoff_waypoints[-1]))["T_tcp"][:3, 3]
    local_delta = R0.T @ (p1 - p0)
    assert local_delta[0] * 1000.0 == pytest.approx(8.5, abs=0.25), f"+tool_X backoff err: {local_delta * 1000}"
    assert abs(local_delta[1] * 1000.0) < 0.25, f"tool_Y lateral scrape detected: {local_delta * 1000}"
    assert abs(local_delta[2] * 1000.0) < 0.25

    # Verify exact +260 mm pure vertical +Z lift
    p2 = rrai.cs625_fk(np.asarray(plan.lift_waypoints[-1]))["T_tcp"][:3, 3]
    lift_delta = p2 - p1
    assert lift_delta[2] * 1000.0 == pytest.approx(260.0, abs=0.5)
    assert math.hypot(lift_delta[0], lift_delta[1]) * 1000.0 < 0.5

    # Verify Stage 3 ends at standby_dual_table
    sb_rad = rote.load_standby_joints_rad()
    assert np.allclose(plan.standby_waypoints[-1], sb_rad, atol=1e-4)

    # Zero-mock real consumer parser check: feed exported chunks directly into REAL execute_assembly_chunks.py!
    for seg_name, wps, spd in (
        ("backoff", plan.backoff_waypoints, rote.SPEED_BACKOFF_RAD_S),
        ("lift", plan.lift_waypoints, rote.SPEED_LIFT_RAD_S),
        ("standby", plan.standby_waypoints, rote.SPEED_STANDBY_RAD_S),
    ):
        cp = write_executor_chunk_json(tmp_path / f"{seg_name}.json", wps, spd)
        data = json.loads(cp.read_text(encoding="utf-8"))
        ok_lim, msg_lim = eac.trajectory_within_safe_limits(data)
        assert ok_lim, f"{seg_name} rejected by execute_assembly_chunks: {msg_lim}"
        times, _gov = eac.govern_timestamps(data, time_scale=1.0, speed_cap=spd)
        assert len(times) == len(wps)
        chunks = eac.split_plan(data, eac.MAX_JOINT_DELTA_RAD)
        assert len(chunks) >= 1

    # Safety contract: --confirm WITHOUT --allow-release MUST refuse (rc=10)
    proc_no_rel = subprocess.run(
        [
            sys.executable,
            str(SCRIPTS_DIR / "release_on_table_and_exit.py"),
            "--confirm",
            "--joints-deg",
            ",".join(str(v) for v in q_grasp_deg),
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc_no_rel.returncode == 10
    assert "--allow-release" in proc_no_rel.stderr


def test_extract_readable_phase_error_prefers_phase_log_over_raw_json_fragment(tmp_path: pathlib.Path):
    """验证 _extract_readable_phase_error 优先提取 phase_log 中真实 lift: ENVELOPE_REJECT，而非 raw JSON 行。"""
    t0 = time.time() - 0.5
    log_p = tmp_path / "phase_log_load.json"
    log_p.write_text(
        json.dumps([
            {"phase": "grip", "ok": True, "detail": "OK"},
            {
                "phase": "lift",
                "ok": False,
                "failure_mode": "EXEC_FAILED",
                "detail": "C++17 两锚点搬运执行失败: ENVELOPE_REJECT:CARRIED_WORKPIECE_SWEEP:obs_0 clr=4.78mm",
            },
        ], ensure_ascii=False),
        encoding="utf-8",
    )
    err = _extract_readable_phase_error(
        t0,
        fallback_hint='"failure_mode": "EXEC_FAILED",',
        runtime_dir=tmp_path,
    )
    assert err.startswith("lift: ")
    assert "ENVELOPE_REJECT" in err
    assert '"failure_mode"' not in err


def test_3d_plan_replay_auto_returns_to_live_twin_after_hold(tmp_path: pathlib.Path):
    """验证 3D 预演播完 100% 经过 DONE_AUTO_RETURN 停留后自动退出回放并触发 on_auto_return 恢复实时同步。"""
    rt = MuJoCoSimRuntime()
    try:
        q0 = np.radians([35.0, -55.0, -115.0, -70.0, 115.0, 75.0]).tolist()
        q1 = np.radians([38.0, -58.0, -112.0, -68.0, 112.0, 72.0]).tolist()
        plan = {
            "world": "real",
            "scope": "load",
            "total_duration_s": 0.4,
            "start_joints_rad": q0,
            "segments": [
                {
                    "phase": "observe:workpiece_coarse_efficient",
                    "carrying": False,
                    "safety_profile": "unloaded_observe",
                    "points": [{"t": 0.0, "q": q0}, {"t": 0.4, "q": q1}],
                }
            ],
        }
        p_plan = tmp_path / "short_plan.json"
        p_plan.write_text(json.dumps(plan), encoding="utf-8")

        finished_verdicts: list[str] = []
        auto_returned = []
        seen_done_hold = False

        res = rt.start_plan_replay(
            speed_mult=8.0,
            path=p_plan,
            auto_return_hold_s=0.35,
            on_finish=lambda info: finished_verdicts.append(str(info.get("verdict"))),
            on_auto_return=lambda: auto_returned.append(True),
        )
        assert res["ok"] is True

        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            ph = rt.plan_replay_info.get("phase")
            if ph == "DONE_AUTO_RETURN":
                seen_done_hold = True
            if auto_returned and not rt.plan_replay_running:
                break
            time.sleep(0.03)

        assert finished_verdicts == ["PASS"], finished_verdicts
        assert seen_done_hold is True, f"Never entered DONE_AUTO_RETURN: {rt.plan_replay_info}"
        assert len(auto_returned) == 1
        assert rt.plan_replay_running is False
        assert rt.plan_replay_info["running"] is False
        assert rt.plan_replay_info["phase"] == "IDLE"
    finally:
        rt.close()


def test_hmi_slice_d_endpoints_and_ui_elements():
    """验证控制台新增桌上脱困动作、一键采空桌背景、走廊避障开关与 UI DOM 完整挂载。"""
    app = create_app(source="sim")
    with TestClient(app) as client:
        html = client.get("/").text
        assert 'id="btnRecReleaseOnTable"' in html
        assert "桌上未离桌脱困" in html
        assert 'id="btnCaptureOverheadBg"' in html
        assert 'id="btnVisionCaptureOverheadBg"' in html
        assert 'id="chkCorridorObstacle"' in html
        assert 'id="overheadTintBadge"' in html

        cat = client.get("/api/catalog").json()
        assert "release_on_table_and_exit" in cat["maintenance"]
        assert cat["maintenance"]["release_on_table_and_exit"]["confirm_needed"] is True

        # Capture overhead bg rejects cleanly in sim mode (HTTP 400)
        r_bg_sim = client.post("/api/vision/capture_overhead_bg")
        assert r_bg_sim.status_code == 400

        # Corridor obstacle toggle updates telemetry
        r_co = client.post("/api/vision/corridor_obstacle", json={"enabled": False})
        assert r_co.status_code == 200 and r_co.json()["enabled"] is False
        assert client.get("/api/state").json()["corridor_obstacle_enabled"] is False
        assert client.post("/api/vision/corridor_obstacle", json={"enabled": True}).status_code == 200

        # Switch to ros2 -> offline capture_overhead_bg fails fast (HTTP 503, < 2.5 s)
        assert client.post("/api/mode", json={"source": "ros2"}).status_code == 200
        t0 = time.perf_counter()
        r_bg_ros = client.post("/api/vision/capture_overhead_bg")
        assert r_bg_ros.status_code == 503 and (time.perf_counter() - t0) < 2.5
        assert "顶置" in r_bg_ros.json()["error"]


def test_slice3_slot_retreat_15mm_threshold_and_single_node_recovery_contract(tmp_path: pathlib.Path):
    """Slice 3 零 Mock 核验：槽口退槽门槛收紧至 15 mm、单节点串联、严格先松爪/卸附着/切空载再动臂且恢复避碰校核。"""
    import return_workpiece_to_table as rwtt
    from pipeline.carry_trace import append_carry_trace_waypoints, build_reverse_table_plan, load_carry_trace, start_carry_trace

    # 1. Verify tightened 15 mm slot retreat threshold on a real insert trace schema
    q_pre = np.radians([2.0, -82.0, -100.0, -88.0, 90.0, 2.0])
    p_pre = rrai.cs625_fk(q_pre)["T_tcp"][:3, 3]
    trace_pts = []
    for k in range(21):
        d_m = 0.005 * k  # 0 .. 100 mm descending along -Z
        p = p_pre + np.array([0.0, 0.0, -d_m])
        trace_pts.append({"tcp_pos": p.tolist(), "depth_mm": d_m * 1000.0})
    ins_file = tmp_path / "compliant_insert_test.json"
    ins_file.write_text(json.dumps({"samples": trace_pts}), encoding="utf-8")

    # 8 mm depth -> allowed without retreat; 18 mm depth -> MUST block BLOCKED_IN_SLOT!
    needs_8, d_8, _, _ = rwtt.inspect_slot_retreat_needed(p_pre + np.array([0.0, 0.0, -0.008]), ins_file)
    assert needs_8 is False and d_8 == pytest.approx(8.0, abs=0.5)
    needs_18, d_18, _, msg_18 = rwtt.inspect_slot_retreat_needed(p_pre + np.array([0.0, 0.0, -0.018]), ins_file)
    assert needs_18 is True and d_18 == pytest.approx(18.0, abs=0.5)
    assert "BLOCKED_IN_SLOT" in msg_18

    # 2. Verify prepare_return_smooth_segments sets drop_guard_until_seg == 0 for both transit+descent and pure vertical descent
    tp = tmp_path / "carry.json"
    q_grasp = np.radians([38.0, -96.0, -118.0, -56.0, 90.0, 38.0])
    q_lift = np.radians([38.0, -84.0, -114.0, -72.0, 90.0, 38.0])
    q_tr = np.radians([18.0, -78.0, -104.0, -88.0, 90.0, 18.0])
    start_carry_trace(q_grasp, path=tp)
    append_carry_trace_waypoints("lift", [q_grasp + (q_lift - q_grasp) * (k / 10.0) for k in range(11)], path=tp)
    append_carry_trace_waypoints("transit", [q_lift + (q_tr - q_lift) * (k / 10.0) for k in range(11)], path=tp)
    tr = load_carry_trace(path=tp)

    plan_full = build_reverse_table_plan(q_tr, tr)
    segs_f, caps_f, dg_f = rwtt.prepare_return_smooth_segments(plan_full)
    assert len(segs_f) == 2 and len(caps_f) == 2 and dg_f == 0

    plan_vert = build_reverse_table_plan(q_lift, tr)
    segs_v, caps_v, dg_v = rwtt.prepare_return_smooth_segments(plan_vert)
    assert len(segs_v) == 2 and len(caps_v) == 2 and dg_v == 0

    # 3. Verify strict ordering and restored collision check in release_on_table_and_exit.py
    rote_src = (SCRIPTS_DIR / "release_on_table_and_exit.py").read_text(encoding="utf-8")
    assert "skip_collision_check=False" in rote_src
    assert "skip_collision_check=True" not in rote_src
    idx_det = rote_src.index("_detach_workpiece_scene_inproc(node)")
    idx_pay = rote_src.index("_set_payload_empty_inproc(node)")
    idx_mov = rote_src.index("try_cpp_smooth_execute(")
    assert idx_det < idx_mov and idx_pay < idx_mov

    rwtt_src = (SCRIPTS_DIR / "return_workpiece_to_table.py").read_text(encoding="utf-8")
    assert "rote.execute_on_table_release_and_exit(" in rwtt_src
    assert "drop_guard_until_seg=drop_until_seg" in rwtt_src


def test_slice3_compiled_cpp_executor_drop_guard_until_seg():
    """真实编译 C++17 `cs625_persistent_planner_executor` 集成验收：
    - Case A: `drop_guard_until_seg=0` 时，段 0 保持 155 N、进入段 1 垂直落桌卸重降至 55 N → 顺利完成且绝不写 `/tmp/teaching_estop_marker.json`；
    - Case B: `drop_guard_until_seg=0` 时，段 0 空中段力骤降至 55 N → 125 Hz 看门狗立即触发 `WATCHDOG_ABORT:DROP_DETECTED`。
    """
    import os
    import signal
    import tempfile
    import textwrap

    cpp_bin = (
        REPO_ROOT
        / "install"
        / "cs625_motion_adapter"
        / "lib"
        / "cs625_motion_adapter"
        / "cs625_persistent_planner_executor"
    )
    if not cpp_bin.exists():
        pytest.skip("compiled cs625_persistent_planner_executor missing")

    marker_path = pathlib.Path("/tmp/teaching_estop_marker.json")
    had_marker = marker_path.exists()
    old_marker_txt = marker_path.read_text(encoding="utf-8") if had_marker else None
    if had_marker:
        marker_path.unlink(missing_ok=True)

    harness = textwrap.dedent(
        """
        import json, math, os, pathlib, sys, threading, time
        import rclpy
        from rclpy.action import ActionServer, CancelResponse
        from rclpy.callback_groups import ReentrantCallbackGroup
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from control_msgs.action import FollowJointTrajectory
        from geometry_msgs.msg import WrenchStamped
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String

        JOINTS = [
            "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
            "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
        ]
        Q0 = [math.radians(v) for v in (35.0, -55.0, -115.0, -70.0, 115.0, 75.0)]
        Q1 = [math.radians(v) for v in (45.0, -60.0, -112.0, -74.0, 110.0, 78.0)]
        Q2 = [math.radians(v) for v in (45.0, -66.0, -114.0, -76.0, 110.0, 78.0)]
        ACTION_NAME = sys.argv[1]
        OUT_JSON = sys.argv[2]
        MARKER = pathlib.Path("/tmp/teaching_estop_marker.json")

        rclpy.init()
        node = Node("slice3_drop_guard_verifier")
        cbg = ReentrantCallbackGroup()
        results = {}
        ft_force_z = [155.0]
        active_goal_idx = [0]

        def exec_cb(goal_handle):
            pts = goal_handle.request.trajectory.points
            if len(pts) <= 2:
                # 50 ms watchdog preempt brake goal
                goal_handle.succeed()
                res = FollowJointTrajectory.Result()
                res.error_code = 0
                return res
            idx = active_goal_idx[0]
            active_goal_idx[0] += 1
            t_end = pts[-1].time_from_start.sec + pts[-1].time_from_start.nanosec * 1e-9
            t0 = time.monotonic()
            while time.monotonic() - t0 < min(t_end, 4.0):
                elapsed = time.monotonic() - t0
                if idx == 0:
                    # Case A: stay 155 N during launch_hold + seg0, drop to 55 N strictly inside seg1 touchdown
                    if elapsed > t_end * 0.72:
                        ft_force_z[0] = 55.0
                else:
                    # Case B: drop to 55 N immediately in seg0 (airborne transit!)
                    if elapsed > 0.25:
                        ft_force_z[0] = 55.0
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    res = FollowJointTrajectory.Result()
                    res.error_code = -1
                    return res
                time.sleep(0.02)
            goal_handle.succeed()
            res = FollowJointTrajectory.Result()
            res.error_code = 0
            return res

        ActionServer(
            node, FollowJointTrajectory, ACTION_NAME,
            execute_callback=exec_cb,
            cancel_callback=lambda _gh: CancelResponse.ACCEPT,
            callback_group=cbg,
        )
        js_pub = node.create_publisher(JointState, "/joint_states", qos_profile_sensor_data)
        ft_pub = node.create_publisher(WrenchStamped, "/ft_sensor/wrench", qos_profile_sensor_data)
        req_pub = node.create_publisher(String, "/cs625/executor/execute_trajectory", 10)
        res_sub = node.create_subscription(
            String, "/cs625/executor/result",
            lambda m: results.__setitem__(json.loads(m.data)["req_id"], json.loads(m.data)),
            10, callback_group=cbg,
        )

        def pub_sensors():
            js = JointState()
            js.name = JOINTS
            js.position = Q0
            js.velocity = [0.0] * 6
            js.effort = [2.0, 8.0, -4.0, 1.5, 0.5, 0.2]
            js_pub.publish(js)
            w = WrenchStamped()
            w.wrench.force.z = float(ft_force_z[0])
            ft_pub.publish(w)

        node.create_timer(0.02, pub_sensors, callback_group=cbg)
        exe = MultiThreadedExecutor(num_threads=4)
        exe.add_node(node)
        threading.Thread(target=exe.spin, daemon=True).start()

        t0 = time.monotonic()
        while (
            req_pub.get_subscription_count() == 0
            or res_sub.get_publisher_count() == 0
            or js_pub.get_subscription_count() == 0
        ) and time.monotonic() - t0 < 8.0:
            time.sleep(0.05)
        time.sleep(0.5)

        seg0 = [[Q0[j] + (Q1[j] - Q0[j]) * (i / 8.0) for j in range(6)] for i in range(9)]
        seg1 = [[Q1[j] + (Q2[j] - Q1[j]) * (i / 6.0) for j in range(6)] for i in range(7)]

        # Case A: drop happens ONLY in seg1 touchdown (after drop_guard_until_seg=0)
        MARKER.unlink(missing_ok=True)
        ft_force_z[0] = 155.0
        time.sleep(0.2)
        m_a = String()
        m_a.data = json.dumps({
            "req_id": "touchdown_ok",
            "phase": "return_to_table_smooth",
            "speed_rad_s": 0.20,
            "segment_speed_caps": [0.20, 0.12],
            "junction_blend_radii": [0.02],
            "launch_hold_sec": 0.2,
            "carrying": True,
            "drop_guard_until_seg": 0,
            "skip_collision_check": True,
            "ack_estop": True,
            "segments": [seg0, seg1],
        })
        req_pub.publish(m_a)
        tw = time.monotonic()
        while "touchdown_ok" not in results and time.monotonic() - tw < 8.0:
            time.sleep(0.05)
        marker_after_a = MARKER.exists()

        # Case B: mid-air drop inside seg0 MUST still trigger DROP_DETECTED!
        ft_force_z[0] = 155.0
        time.sleep(0.25)
        m_b = String()
        m_b.data = json.dumps({
            "req_id": "airborne_drop",
            "phase": "return_to_table_smooth",
            "speed_rad_s": 0.20,
            "segment_speed_caps": [0.10, 0.10],
            "junction_blend_radii": [0.02],
            "launch_hold_sec": 0.2,
            "carrying": True,
            "drop_guard_until_seg": 0,
            "skip_collision_check": True,
            "ack_estop": True,
            "segments": [seg0, seg1],
        })
        req_pub.publish(m_b)
        tw = time.monotonic()
        while "airborne_drop" not in results and time.monotonic() - tw < 8.0:
            time.sleep(0.05)
        marker_after_b = MARKER.exists()

        with open(OUT_JSON, "w", encoding="utf-8") as f:
            json.dump({
                "results": results,
                "marker_after_a": marker_after_a,
                "marker_after_b": marker_after_b,
            }, f, indent=2)
        rclpy.shutdown()
        os._exit(0)
        """
    )

    try:
        with tempfile.TemporaryDirectory(prefix="cs625_slice3_") as td:
            td_p = pathlib.Path(td)
            h_py = td_p / "harness.py"
            out_json = td_p / "out.json"
            nlog = td_p / "cpp.log"
            h_py.write_text(harness, encoding="utf-8")
            action_name = "/test_slice3_arm_controller/follow_joint_trajectory"
            with open(nlog, "wb") as lf:
                cpp_proc = subprocess.Popen(
                    [
                        str(cpp_bin),
                        "--ros-args",
                        "-p", "execute:=true",
                        "-p", f"action_name:={action_name}",
                        "-p", "max_joint_speed_rad_s:=0.20",
                        "-p", "launch_hold_sec:=0.2",
                    ],
                    stdout=lf,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                )
                try:
                    done = subprocess.run(
                        [sys.executable, str(h_py), action_name, str(out_json)],
                        capture_output=True, text=True, timeout=25,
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

            assert done.returncode == 0, f"{done.stdout}\n{done.stderr}\n{nlog.read_text(errors='ignore')}"
            res = json.loads(out_json.read_text(encoding="utf-8"))
            assert res["results"]["touchdown_ok"]["ok"] is True, res
            assert res["marker_after_a"] is False, f"Touchdown poisoned E-stop marker! {res}"
            assert res["results"]["airborne_drop"]["ok"] is False, res
            assert "DROP_DETECTED" in str(res["results"]["airborne_drop"].get("detail", "")), res
            assert res["marker_after_b"] is True, res
    finally:
        marker_path.unlink(missing_ok=True)
        if had_marker and old_marker_txt is not None:
            marker_path.write_text(old_marker_txt, encoding="utf-8")


def test_abnormal_exit_anti_hang_and_static_workpiece_cleanup():
    """真实 ROS 2 `/apply_planning_scene` + 退槽重力下垂防死等验收：
    1. `_detach_workpiece_scene_inproc` 必须同时移除附着 `shielding_module`、世界 `shielding_module`
       以及抓取前发布的 `real_cell_workpiece_static`，防止桌上异常脱困被 MoveIt Sample 0 误拦截卡壳；
    2. `retreat_from_insert_trace.should_advance_retreat_waypoint` 在 16.26 kg 重力下垂（0.018 rad）下
       0.35 s 稳定放行、绝不死等，同时对真实卡死（>0.040 rad 持续 3 s）安全中止。
    """
    import inspect
    import retreat_from_insert_trace as rfit
    from cs625_hmi.task_catalog import MAINTENANCE_ACTIONS

    # 0. Persisted retreat defaults: 25.0 N·m / 60.0 N in function signature, CLI parser, and HMI hint
    sig = inspect.signature(rfit.run_real_retreat)
    assert sig.parameters["max_m_raw_nm"].default == 25.0
    assert sig.parameters["max_delta_f_n"].default == 60.0
    src_rfit = (REPO_ROOT / "scripts" / "retreat_from_insert_trace.py").read_text(encoding="utf-8")
    assert '"--max-m-raw", type=float, default=25.0' in src_rfit
    assert '"--max-df", type=float, default=60.0' in src_rfit
    assert "25.0 N·m / 60 N" in MAINTENANCE_ACTIONS["retreat_from_insert_trace"]["hint"]

    # 1. Anti-hang waypoint advancement under 16.26 kg gravity droop
    assert rfit.should_advance_retreat_waypoint(0.010, 0.010, 0.0) == (False, False)  # cmd still moving
    assert rfit.should_advance_retreat_waypoint(0.001, 0.014, 0.0) == (True, False)   # arrived within 0.015 rad
    assert rfit.should_advance_retreat_waypoint(0.001, 0.018, 0.20, is_final=False) == (False, False)
    assert rfit.should_advance_retreat_waypoint(0.001, 0.018, 0.40, is_final=False) == (True, False)
    assert rfit.should_advance_retreat_waypoint(0.001, 0.018, 0.40, is_final=True) == (False, False)
    assert rfit.should_advance_retreat_waypoint(0.001, 0.018, 0.85, is_final=True) == (True, False)
    assert rfit.should_advance_retreat_waypoint(0.001, 0.055, 3.10, is_final=False) == (False, True)

    # 2. Real ROS 2 /apply_planning_scene service verifies BOTH shielding_module and real_cell_workpiece_static removal
    rclpy = pytest.importorskip("rclpy")
    from moveit_msgs.msg import CollisionObject
    from moveit_msgs.srv import ApplyPlanningScene
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node

    was_init = rclpy.ok()
    if not was_init:
        rclpy.init()
    srv_node = Node("test_detach_static_srv")
    cli_node = Node("test_detach_static_cli")
    seen_attached: list[tuple[str, int]] = []
    seen_world: list[tuple[str, int]] = []

    def _on_apply(req, resp):
        for a in req.scene.robot_state.attached_collision_objects:
            seen_attached.append((a.object.id, a.object.operation))
        for w in req.scene.world.collision_objects:
            seen_world.append((w.id, w.operation))
        resp.success = True
        return resp

    srv_node.create_service(ApplyPlanningScene, "/apply_planning_scene", _on_apply)
    exe = SingleThreadedExecutor()
    exe.add_node(srv_node)
    import threading

    stop_ev = threading.Event()

    def _spin_srv():
        while not stop_ev.is_set():
            exe.spin_once(timeout_sec=0.02)

    th = threading.Thread(target=_spin_srv, daemon=True)
    th.start()
    try:
        ok, detail = rote._detach_workpiece_scene_inproc(cli_node, timeout_s=4.0)
        assert ok is True, detail
        assert ("shielding_module", CollisionObject.REMOVE) in seen_attached, seen_attached
        assert ("shielding_module", CollisionObject.REMOVE) in seen_world, seen_world
        assert ("real_cell_workpiece_static", CollisionObject.REMOVE) in seen_world, seen_world
    finally:
        stop_ev.set()
        th.join(timeout=2.0)
        exe.shutdown()
        srv_node.destroy_node()
        cli_node.destroy_node()
        if not was_init and rclpy.ok():
            rclpy.shutdown()
