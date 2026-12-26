"""Slice 4 tests: KWR75 /ft_sensor/tare + /ft_sensor/wrench_compensated isolation and recorder failure status."""

from __future__ import annotations

import argparse
import json
import pathlib
import sys
import time

import pytest

REPO = pathlib.Path(__file__).resolve().parents[1]
SCRIPTS = REPO / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import experiment_recorder as er
import ft_sensor_node as ft


def test_session_tare_state_averages_latest_10_frames_and_keeps_physical_untouched() -> None:
    st = ft.SessionTareState(window=10)
    ok_empty, msg_empty = st.tare()
    assert not ok_empty
    assert "尚未收到" in msg_empty

    # Feed 15 frames: first 5 are old outliers, latest 10 settle around carrying load Fz=-159.5 N
    for _ in range(5):
        st.record([99.0, 99.0, -999.0, 5.0, 5.0, 5.0])
    for i in range(10):
        st.record([1.0 + 0.1 * i, -2.0, -159.5, 0.2, -0.3, 0.05])

    ok, msg = st.tare()
    assert ok, msg
    assert st.tared
    assert "近 10 帧" in msg
    assert "/ft_sensor/wrench_compensated" in msg

    # Latest 10 mean for Fx = 1.45, Fy = -2.0, Fz = -159.5
    off = st.offset
    assert off[0] == pytest.approx(1.45, abs=1e-6)
    assert off[1] == pytest.approx(-2.0, abs=1e-6)
    assert off[2] == pytest.approx(-159.5, abs=1e-6)

    # Physical wrench keeps full -159.5 N gravity; compensated isolates pure +12.0 N contact
    phys = [1.45, -2.0, -159.5 + 12.0, 0.2, -0.3, 0.05]
    comp = st.compensated(phys)
    assert phys[2] == pytest.approx(-147.5, abs=1e-6)
    assert comp[0] == pytest.approx(0.0, abs=1e-6)
    assert comp[1] == pytest.approx(0.0, abs=1e-6)
    assert comp[2] == pytest.approx(12.0, abs=1e-6)


def test_real_ros2_ft_tare_service_zeros_compensated_while_preserving_raw_gravity() -> None:
    """Zero-mock ROS 2 wire test of _attach_tare_service() + Trigger service + SensorDataQoS subscriber."""
    rclpy = pytest.importorskip("rclpy")
    from geometry_msgs.msg import WrenchStamped
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_srvs.srv import Trigger

    was_init = rclpy.ok()
    if not was_init:
        rclpy.init(args=None)

    suffix = f"slice4_{int(time.time() * 1000) % 100000}"
    raw_topic = f"/{suffix}/ft_sensor/wrench"
    comp_topic = f"/{suffix}/ft_sensor/wrench_compensated"
    tare_srv_name = f"/{suffix}/ft_sensor/tare"

    srv_node = Node(f"ft_srv_{suffix}")
    cli_node = Node(f"ft_cli_{suffix}")
    executor = SingleThreadedExecutor()
    executor.add_node(srv_node)
    executor.add_node(cli_node)

    try:
        tare_state = ft.SessionTareState(window=10)
        pub_raw = srv_node.create_publisher(WrenchStamped, raw_topic, 50)
        pub_comp, _srv = ft._attach_tare_service(
            srv_node, tare_state, comp_topic=comp_topic, tare_service=tare_srv_name,
        )

        raw_msgs: list[WrenchStamped] = []
        comp_msgs: list[WrenchStamped] = []
        cli_node.create_subscription(WrenchStamped, raw_topic, raw_msgs.append, qos_profile_sensor_data)
        cli_node.create_subscription(WrenchStamped, comp_topic, comp_msgs.append, qos_profile_sensor_data)
        tare_cli = cli_node.create_client(Trigger, tare_srv_name)

        # Wait until both topics have matched subscribers
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and (
            not tare_cli.service_is_ready()
            or pub_raw.get_subscription_count() < 1
            or pub_comp.get_subscription_count() < 1
        ):
            executor.spin_once(timeout_sec=0.05)
        assert tare_cli.service_is_ready(), "Tare Trigger service not discovered"

        def _drain() -> None:
            for _ in range(40):
                executor.spin_once(timeout_sec=0.005)

        # Publish empty-tool physical gravity (~ -62.8 N along Z)
        base_phys = [1.2, -0.8, -62.8, 0.15, -0.25, 0.02]
        for _ in range(10):
            tare_state.record(base_phys)
            stamp = srv_node.get_clock().now().to_msg()
            pub_raw.publish(ft._make_wrench_msg(stamp, "ft_sensor", base_phys))
            pub_comp.publish(ft._make_wrench_msg(stamp, "ft_sensor", tare_state.compensated(base_phys)))
        _drain()

        assert raw_msgs and comp_msgs
        assert raw_msgs[-1].wrench.force.z == pytest.approx(-62.8, abs=1e-4)
        assert comp_msgs[-1].wrench.force.z == pytest.approx(-62.8, abs=1e-4)

        # Call real /ft_sensor/tare Trigger service
        fut = tare_cli.call_async(Trigger.Request())
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and not fut.done():
            executor.spin_once(timeout_sec=0.05)
        assert fut.done() and fut.result() is not None
        assert fut.result().success is True

        # Publish post-tare frame with +15.0 N external contact force on Z
        raw_msgs.clear()
        comp_msgs.clear()
        contact_phys = [1.2, -0.8, -62.8 + 15.0, 0.15, -0.25, 0.02]
        for _ in range(5):
            tare_state.record(contact_phys)
            stamp = srv_node.get_clock().now().to_msg()
            pub_raw.publish(ft._make_wrench_msg(stamp, "ft_sensor", contact_phys))
            pub_comp.publish(ft._make_wrench_msg(stamp, "ft_sensor", tare_state.compensated(contact_phys)))
        _drain()

        assert raw_msgs and comp_msgs
        # Physical /ft_sensor/wrench MUST retain gravity (-47.8 N) for DROP_DETECTED & carrying detection
        assert raw_msgs[-1].wrench.force.z == pytest.approx(-47.8, abs=1e-4)
        # Compensated /ft_sensor/wrench_compensated isolates pure external contact (+15.0 N)
        assert comp_msgs[-1].wrench.force.x == pytest.approx(0.0, abs=1e-4)
        assert comp_msgs[-1].wrench.force.y == pytest.approx(0.0, abs=1e-4)
        assert comp_msgs[-1].wrench.force.z == pytest.approx(15.0, abs=1e-4)
    finally:
        executor.shutdown()
        srv_node.destroy_node()
        cli_node.destroy_node()
        if not was_init and rclpy.ok():
            rclpy.shutdown()


def test_recorder_cmd_stop_syncs_result_and_summary_on_failure(tmp_path: pathlib.Path, monkeypatch) -> None:
    run_dir = tmp_path / "20261226_152058_real_load_efficient"
    run_dir.mkdir()
    # Simulate worker finishing on `.stop` with initial result="ok", result_code=0 before cmd_stop overrides rc=1
    (run_dir / "run.json").write_text(
        json.dumps(
            {
                "id": run_dir.name,
                "world": "real",
                "scope": "load",
                "mode": "efficient",
                "source": "ros",
                "result": "ok",
                "result_code": 0,
                "rows": 339,
                "images": 3,
                "params": {"rate_hz": 20.0, "images": True},
            },
            indent=2,
            ensure_ascii=False,
        ) + "\n",
        encoding="utf-8",
    )
    (run_dir / "summary.md").write_text(
        "# 实验数据摘要\n\n- 结果：`ok`（结果码 0）\n- 图像数量：3\n",
        encoding="utf-8",
    )
    # Create exit_code only when `.stop` is touched? Even simpler: let cmd_stop see a live PID=0 + write exit_code via monkeypatch
    # Actually test the real cmd_stop path where worker writes exit_code after `.stop` appears.
    orig_write_text = pathlib.Path.write_text

    def _trigger_worker_exit(self: pathlib.Path, data: str, *a, **kw):
        res = orig_write_text(self, data, *a, **kw)
        if self.name == ".stop":
            orig_write_text(self.parent / "exit_code", "0\n", encoding="utf-8")
        return res

    monkeypatch.setattr(pathlib.Path, "write_text", _trigger_worker_exit)
    monkeypatch.setattr(er, "_read_state", lambda: {"run_dir": str(run_dir), "pid": 0})
    monkeypatch.setattr(er, "_cleanup_state", lambda _s: None)

    args = argparse.Namespace(run_dir=str(run_dir), timeout=2.0, result_code=1)
    rc = er.cmd_stop(args)
    assert rc == 0

    updated_json = json.loads((run_dir / "run.json").read_text(encoding="utf-8"))
    assert updated_json["result_code"] == 1
    assert updated_json["status"] == "FAIL"
    assert updated_json["result"] == "failed"

    updated_summary = (run_dir / "summary.md").read_text(encoding="utf-8")
    assert "- 结果：`failed`（结果码 1）" in updated_summary
    assert "结果：`ok`（结果码 1）" not in updated_summary

    # Also check defensive render_summary normalization if legacy run.json had result="ok" + result_code=1
    legacy_run = {
        "id": "legacy_run",
        "world": "real",
        "source": "ros",
        "scope": "load",
        "mode": "efficient",
        "result": "ok",
        "result_code": 1,
        "params": {"rate_hz": 20.0, "images": False},
    }
    rendered = er.render_summary(legacy_run, {"rows": 0}, [])
    assert "- 结果：`failed`（结果码 1）" in rendered
    assert "结果：`ok`（结果码 1）" not in rendered
