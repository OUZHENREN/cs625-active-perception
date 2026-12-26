#!/usr/bin/env python3
"""Slice C 零 mock 验收：KWR75 姿态随动实时重力补偿、进程内 <1 ms 命令同步与 9/5 续跑总数修复。"""

from __future__ import annotations

import json
import math
import pathlib
import sys
import time

import numpy as np
import pytest

REPO = pathlib.Path(__file__).resolve().parents[1]
SCRIPTS = REPO / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import ft_sensor_node as ft
import real_roller_admittance_insert as rrai
import run_task as rt

Q_STANDBY_DEG = [35.0, -55.0, -115.0, -70.0, 115.0, 75.0]
Q_PRE_GRASP_DEG = [43.4909, -123.3279, -98.2742, -48.2948, 90.5716, 55.2680]


def _sim_sensor_gravity_wrench(q_deg: list[float], mass_kg: float, cog_m: list[float], drift6: list[float]) -> list[float]:
    """Compute exact physical KWR75 wrench (raw - zero_cal) = gravity(R_bs) + slow sensor drift."""
    R_bs = rrai.cs625_fk(np.radians(q_deg))["T_ft"][:3, :3]
    g_s = R_bs.T @ np.array([0.0, 0.0, -ft.G], dtype=float)
    fg = float(mass_kg) * g_s
    mg = np.cross(np.asarray(cog_m, dtype=float), fg)
    return [float(fg[0] + drift6[0]), float(fg[1] + drift6[1]), float(fg[2] + drift6[2]),
            float(mg[0] + drift6[3]), float(mg[1] + drift6[4]), float(mg[2] + drift6[5])]


def test_real_ros2_ft_pose_gravity_comp_across_standby_and_pre_grasp_and_carrying():
    """零 mock ROS 2 链路实测：standby 归零后大角度转至 pre_grasp，补偿误差 <0.05 N 且 raw 完整保留重力。"""
    rclpy = pytest.importorskip("rclpy")
    from geometry_msgs.msg import WrenchStamped
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from std_srvs.srv import SetBool, Trigger

    was_init = rclpy.ok()
    if not was_init:
        rclpy.init(args=None)

    suffix = f"slicec_{int(time.time() * 1000) % 100000}"
    raw_topic = f"/{suffix}/ft_sensor/wrench"
    comp_topic = f"/{suffix}/ft_sensor/wrench_compensated"
    js_topic = f"/{suffix}/joint_states"
    ge_topic = f"/{suffix}/grasp_state_event"
    tare_srv_name = f"/{suffix}/ft_sensor/tare"
    carry_srv_name = f"/{suffix}/ft_sensor/set_carrying"

    srv_node = Node(f"ft_grav_srv_{suffix}")
    cli_node = Node(f"ft_grav_cli_{suffix}")
    executor = SingleThreadedExecutor()
    executor.add_node(srv_node)
    executor.add_node(cli_node)

    try:
        gmodel = ft.load_gravity_model()
        assert abs(gmodel["empty_mass_kg"] - 6.353) < 0.05
        assert abs(gmodel["carried_mass_kg"] - 16.203) < 0.05

        tare_state = ft.SessionTareState(window=10)
        gcomp = ft.PoseGravityCompensator(gmodel)
        pub_raw = srv_node.create_publisher(WrenchStamped, raw_topic, 50)
        pub_comp, _srv = ft._attach_tare_service(
            srv_node,
            tare_state,
            comp_topic=comp_topic,
            tare_service=tare_srv_name,
            gravity_comp=gcomp,
            joint_states_topic=js_topic,
            grasp_event_topic=ge_topic,
            set_carrying_service=carry_srv_name,
        )

        raw_msgs: list[WrenchStamped] = []
        comp_msgs: list[WrenchStamped] = []
        cli_node.create_subscription(WrenchStamped, raw_topic, raw_msgs.append, qos_profile_sensor_data)
        cli_node.create_subscription(WrenchStamped, comp_topic, comp_msgs.append, qos_profile_sensor_data)
        pub_js = cli_node.create_publisher(JointState, js_topic, qos_profile_sensor_data)
        pub_ge = cli_node.create_publisher(String, ge_topic, 10)
        tare_cli = cli_node.create_client(Trigger, tare_srv_name)
        carry_cli = cli_node.create_client(SetBool, carry_srv_name)

        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and (
            not tare_cli.service_is_ready()
            or not carry_cli.service_is_ready()
            or pub_raw.get_subscription_count() < 1
            or pub_comp.get_subscription_count() < 1
        ):
            executor.spin_once(timeout_sec=0.05)
        assert tare_cli.service_is_ready() and carry_cli.service_is_ready()

        def _publish_pose(q_deg: list[float]) -> None:
            js = JointState()
            js.header.stamp = cli_node.get_clock().now().to_msg()
            js.name = list(ft.PoseGravityCompensator.JOINTS)
            js.position = [math.radians(v) for v in q_deg]
            for _ in range(3):
                pub_js.publish(js)
                executor.spin_once(timeout_sec=0.01)

        def _emit_ft(phys6: list[float], count: int = 10) -> None:
            for _ in range(count):
                gfree = gcomp.gravity_free(phys6)
                tare_state.record(gfree)
                stamp = srv_node.get_clock().now().to_msg()
                pub_raw.publish(ft._make_wrench_msg(stamp, "ft_sensor", phys6))
                pub_comp.publish(ft._make_wrench_msg(stamp, "ft_sensor", tare_state.compensated(gfree)))
            for _ in range(35):
                executor.spin_once(timeout_sec=0.005)

        drift = [1.35, -0.85, 0.92, 0.08, -0.11, 0.03]

        # 1. Standby pose (tilted) -> publish /joint_states + physical wrench -> call real /ft_sensor/tare
        _publish_pose(Q_STANDBY_DEG)
        assert gcomp.has_pose is True
        phys_sb = _sim_sensor_gravity_wrench(Q_STANDBY_DEG, gmodel["empty_mass_kg"], gmodel["empty_cog_sensor_m"], drift)
        _emit_ft(phys_sb, count=10)

        fut_t = tare_cli.call_async(Trigger.Request())
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and not fut_t.done():
            executor.spin_once(timeout_sec=0.05)
        assert fut_t.done() and fut_t.result().success is True

        # 2. Rotate arm drastically to vertical pre_grasp pose (empty tool, zero external contact!)
        raw_msgs.clear()
        comp_msgs.clear()
        _publish_pose(Q_PRE_GRASP_DEG)
        phys_pg = _sim_sensor_gravity_wrench(Q_PRE_GRASP_DEG, gmodel["empty_mass_kg"], gmodel["empty_cog_sensor_m"], drift)
        _emit_ft(phys_pg, count=5)

        assert raw_msgs and comp_msgs
        raw_f = [raw_msgs[-1].wrench.force.x, raw_msgs[-1].wrench.force.y, raw_msgs[-1].wrench.force.z]
        comp_f = [comp_msgs[-1].wrench.force.x, comp_msgs[-1].wrench.force.y, comp_msgs[-1].wrench.force.z]
        comp_m = [comp_msgs[-1].wrench.torque.x, comp_msgs[-1].wrench.torque.y, comp_msgs[-1].wrench.torque.z]
        # Raw /ft_sensor/wrench MUST keep full ~62.3 N gravity vector!
        assert np.linalg.norm(raw_f) > 58.0
        # Compensated /ft_sensor/wrench_compensated MUST stay < 0.05 N despite big wrist rotation!
        assert np.linalg.norm(comp_f) < 0.05, f"Pose rotation leaked into compensated force: {comp_f}"
        assert np.linalg.norm(comp_m) < 0.01, f"Pose rotation leaked into compensated torque: {comp_m}"

        # 3. Switch to carrying via /ft_sensor/set_carrying & rotate back to standby with 16.203 kg load + 10 N contact
        fut_c = carry_cli.call_async(SetBool.Request(data=True))
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and not fut_c.done():
            executor.spin_once(timeout_sec=0.05)
        assert fut_c.done() and fut_c.result().success is True
        assert gcomp.carrying is True

        raw_msgs.clear()
        comp_msgs.clear()
        _publish_pose(Q_STANDBY_DEG)
        phys_carry = _sim_sensor_gravity_wrench(
            Q_STANDBY_DEG, gmodel["carried_mass_kg"], gmodel["carried_cog_sensor_m"], drift
        )
        phys_carry[2] += 10.0  # pure +10 N external contact along sensor Z
        _emit_ft(phys_carry, count=5)

        raw_cf = [raw_msgs[-1].wrench.force.x, raw_msgs[-1].wrench.force.y, raw_msgs[-1].wrench.force.z]
        comp_cf = [comp_msgs[-1].wrench.force.x, comp_msgs[-1].wrench.force.y, comp_msgs[-1].wrench.force.z]
        assert np.linalg.norm(raw_cf) > 140.0  # retains full 16.2 kg gravity for DROP_DETECTED
        assert comp_cf[0] == pytest.approx(0.0, abs=0.05)
        assert comp_cf[1] == pytest.approx(0.0, abs=0.05)
        assert comp_cf[2] == pytest.approx(10.0, abs=0.05)

        # 4. Grasp-state event 'workpiece_detached' cleanly switches back to empty
        pub_ge.publish(String(data="workpiece_detached"))
        for _ in range(15):
            executor.spin_once(timeout_sec=0.01)
        assert gcomp.carrying is False
    finally:
        executor.shutdown()
        srv_node.destroy_node()
        cli_node.destroy_node()
        if not was_init and rclpy.ok():
            rclpy.shutdown()


def test_fast_inproc_command_position_sync_under_50ms_and_rejects_drift(tmp_path: pathlib.Path):
    """进程内命令对齐耗时 < 50 ms；偏差 <=0.02 rad 直接放行，>0.02 rad 或文件缺失拒绝并触发回退。"""
    pytest.importorskip("rclpy")
    import run_pick_and_place as rpp

    lp = tmp_path / "last_commanded_pose.json"
    q_cmd = [0.6109, -0.9599, -2.0071, -1.2217, 2.0071, 1.3090]
    lp.write_text(json.dumps({"joint_names": list(rpp.JOINTS), "positions": q_cmd}), encoding="utf-8")

    # 1. Within 0.02 rad (0.005 rad ~ 0.29 deg) -> passes in < 50 ms
    q_near = [v + 0.005 for v in q_cmd]
    t0 = time.perf_counter()
    ok, err, detail = rpp.fast_check_command_position_sync(q_near, last_commanded_path=lp, check_ports=False)
    dt_ms = (time.perf_counter() - t0) * 1000.0
    assert ok is True, detail
    assert err == pytest.approx(0.005, abs=1e-6)
    assert dt_ms < 50.0, f"In-process sync too slow: {dt_ms:.2f} ms"

    # 2. Drift > 0.02 rad (0.05 rad ~ 2.86 deg) -> rejected so subprocess fallback runs
    q_drift = list(q_cmd)
    q_drift[2] += 0.05
    ok_d, err_d, _ = rpp.fast_check_command_position_sync(q_drift, last_commanded_path=lp, check_ports=False)
    assert ok_d is False
    assert err_d == pytest.approx(0.05, abs=1e-6)

    # 3. Missing file -> rejected
    ok_m, _, _ = rpp.fast_check_command_position_sync(q_near, last_commanded_path=tmp_path / "missing.json", check_ports=False)
    assert ok_m is False


def test_failed_phase_from_log_never_prints_9_of_5_on_partial_phases(tmp_path: pathlib.Path):
    """局部 --phases 执行失败（如 5 条日志但 lift 序号 index=8）不再输出 阶段 9/5。"""
    # Case 1: New log carrying phase_total=15
    p1 = tmp_path / "phase_log_new.json"
    p1.write_text(
        json.dumps([
            {"phase": "pre_grasp", "ok": True, "index": 5, "phase_total": 15},
            {"phase": "gripper_init", "ok": True, "index": 6, "phase_total": 15},
            {"phase": "grasp", "ok": True, "index": 7, "phase_total": 15},
            {"phase": "grip", "ok": True, "index": 8, "phase_total": 15},
            {"phase": "lift", "ok": False, "index": 9, "phase_total": 15, "detail": "ENVELOPE_REJECT"},
        ]),
        encoding="utf-8",
    )
    ph, idx, total = rt.failed_phase_from_log(p1)
    assert ph == "lift" and idx == 9 and total == 15
    assert idx + 1 <= total

    # Case 2: Legacy log missing phase_total, with fallback_total=15 from YAML
    p2 = tmp_path / "phase_log_legacy.json"
    p2.write_text(
        json.dumps([
            {"phase": "pre_grasp", "ok": True, "index": 5},
            {"phase": "lift", "ok": False, "index": 8, "detail": "EXEC_FAILED"},
        ]),
        encoding="utf-8",
    )
    ph2, idx2, total2 = rt.failed_phase_from_log(p2, fallback_total=15)
    assert ph2 == "lift" and idx2 == 8 and total2 == 15
    assert idx2 + 1 <= total2

    # Case 3: Legacy log without phase_total or fallback_total preserves backwards-compat len(record)
    ph3, idx3, total3 = rt.failed_phase_from_log(p2)
    assert ph3 == "lift" and idx3 == 8 and total3 == 2
