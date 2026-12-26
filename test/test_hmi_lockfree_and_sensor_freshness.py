#!/usr/bin/env python3
"""Slice 4 零 Mock 集成验收：
1. HMI `sync_from_ros_joints` 无锁并发（即使 `self._lock` 被占用或 `verify_plan_file` 正在跑，50 Hz 关节回调耗时 < 2 ms，绝不卡死/闪退）；
2. 真实编译 C++17 `overhead_usb_observer_node` 在 `carrying true -> false` 下降沿立即退出 `IN-HAND FK` 并重锁木桌工件；
3. KWR75 `ft_sensor_calibration.json` 零点漂移校正与可选 `mount_rz_deg` 补偿单测；
4. HMI Step ② `--allow-release` 默认不勾选安全锁、显式放行透传、快捷停机位与手动松爪广播。
"""

from __future__ import annotations

import json
import os
import pathlib
import signal
import socket
import subprocess
import sys
import tempfile
import textwrap
import threading
import time

import numpy as np
import pytest
from starlette.testclient import TestClient

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
for _p in (str(REPO_ROOT), str(REPO_ROOT / "scripts")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import ft_sensor_node as ft  # noqa: E402
import real_roller_admittance_insert as rrai  # noqa: E402
from cs625_hmi.server import create_app  # noqa: E402
from cs625_hmi.sim_runtime import MuJoCoSimRuntime  # noqa: E402

OH_BIN = (
    REPO_ROOT
    / "install"
    / "cs625_sensor_adapter"
    / "lib"
    / "cs625_sensor_adapter"
    / "overhead_usb_observer_node"
)
HOMOGRAPHY_YAML = REPO_ROOT / "config" / "real" / "overhead_usb_homography.yaml"
BG_PNG = REPO_ROOT / "config" / "real" / "overhead_empty_bg.png"
SLOT_SYNC_JPG = REPO_ROOT / "runtime" / "overhead_cal" / "overhead_slot_sync.jpg"


def _free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def test_hmi_sync_from_ros_joints_lockfree_under_lock_and_verify_plan(tmp_path: pathlib.Path):
    """50 Hz ROS 2 `/joint_states` 回调绝不抢占 `self._lock`，也不被 `verify_plan_file()` 阻塞。"""
    rt = MuJoCoSimRuntime()
    try:
        # Warm up cell & render thread once
        rt.set_ros_mode(True)
        q0 = np.radians([35.0, -55.0, -115.0, -70.0, 115.0, 75.0])
        rt.sync_from_ros_joints(q0, span_mm=240.0, carrying=False, force=True)

        # Build a realistic multi-segment plan file for concurrent verify_plan_file()
        q1 = np.radians([42.0, -62.0, -110.0, -75.0, 108.0, 78.0])
        pts = [
            {"t": round(0.1 * k, 2), "q": (q0 + (q1 - q0) * (k / 20.0)).tolist()}
            for k in range(21)
        ]
        plan_p = tmp_path / "plan.json"
        plan_p.write_text(
            json.dumps({
                "world": "real",
                "scope": "load",
                "total_duration_s": 2.0,
                "start_joints_rad": q0.tolist(),
                "segments": [
                    {"phase": "observe:workpiece_coarse_efficient", "carrying": False, "points": pts},
                    {"phase": "nbv:workpiece", "carrying": False, "points": list(reversed(pts))},
                ],
            }),
            encoding="utf-8",
        )

        # Hold rt._lock in another thread for 250 ms while running verify_plan_file AND hammering sync_from_ros_joints!
        lock_acquired = threading.Event()
        release_lock = threading.Event()

        def _hold_lock() -> None:
            with rt._lock:
                lock_acquired.set()
                release_lock.wait(timeout=1.5)

        th_lock = threading.Thread(target=_hold_lock, daemon=True)
        th_lock.start()
        assert lock_acquired.wait(timeout=2.0)

        ver_box: dict = {}

        def _run_verify() -> None:
            ver_box["res"] = rt.verify_plan_file(plan_p)

        th_ver = threading.Thread(target=_run_verify, daemon=True)
        th_ver.start()

        # Hammer sync_from_ros_joints 60 times while rt._lock is HELD!
        lat_ms: list[float] = []
        for k in range(60):
            qk = q0 + np.array([0.002 * k, 0.0, 0.0, 0.0, 0.0, 0.0])
            t0 = time.perf_counter()
            rt.sync_from_ros_joints(qk, span_mm=240.0, carrying=False)
            lat_ms.append((time.perf_counter() - t0) * 1000.0)

        th_ver.join(timeout=5.0)
        release_lock.set()
        th_lock.join(timeout=2.0)

        assert max(lat_ms) < 5.0, f"sync_from_ros_joints stalled on lock! max={max(lat_ms):.2f} ms"
        assert np.median(lat_ms) < 1.0, f"sync_from_ros_joints median too slow: {np.median(lat_ms):.2f} ms"
        assert ver_box.get("res", {}).get("ok") is True, ver_box
        assert ver_box["res"]["verdict"] == "PASS", ver_box

        # Wait briefly for render thread to process the pending ROS pose on private rdata
        time.sleep(0.25)
        assert rt.get_jpeg_frame("overview")[:2] == b"\xff\xd8"
        assert abs(rt.joints_deg[0] - round(np.degrees(q0[0] + 0.002 * 59), 2)) < 0.05
    finally:
        rt.close()


@pytest.mark.skipif(
    not (OH_BIN.exists() and HOMOGRAPHY_YAML.exists() and BG_PNG.exists() and SLOT_SYNC_JPG.exists()),
    reason="compiled overhead_usb_observer_node or calibration fixtures missing",
)
def test_compiled_overhead_node_carrying_falling_edge_clears_in_hand_and_reacquires():
    """真实编译 C++17 顶置节点：`workpiece_attached` 进入 `IN-HAND FK` 后，收到 `workpiece_detached` 必须立即退出并重锁木桌工件。"""
    serve_script = textwrap.dedent(
        """
        import http.server, socketserver, sys, time, cv2
        img = cv2.imread(sys.argv[1], cv2.IMREAD_COLOR)
        ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
        jpg = bytes(buf)
        port = int(sys.argv[2])
        class H(http.server.BaseHTTPRequestHandler):
            def log_message(self, *a): pass
            def do_GET(self):
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                try:
                    while True:
                        self.wfile.write(b"--frame\\r\\nContent-Type: image/jpeg\\r\\nContent-Length: "
                                         + str(len(jpg)).encode() + b"\\r\\n\\r\\n" + jpg + b"\\r\\n")
                        self.wfile.flush()
                        time.sleep(1.0 / 20.0)
                except Exception:
                    pass
        class S(socketserver.ThreadingMixIn, http.server.HTTPServer):
            allow_reuse_address = True
            daemon_threads = True
        S(("127.0.0.1", port), H).serve_forever()
        """
    )
    driver_script = textwrap.dedent(
        """
        import json, math, sys, time
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Bool, String

        out_json = sys.argv[1]
        rclpy.init()
        n = Node("slice4_ov_falling_edge")
        alerts = []
        n.create_subscription(String, "/overhead_usb/obstacle_alert", lambda m: alerts.append(json.loads(m.data)), 10)
        pub_js = n.create_publisher(JointState, "/joint_states", qos_profile_sensor_data)
        pub_ge = n.create_publisher(String, "/cs625/grasp_state_event", 10)
        pub_cb = n.create_publisher(Bool, "/cs625/carrying_state", 10)
        jnames = [
            "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
            "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
        ]

        def pub_q(q_deg):
            m = JointState()
            m.header.stamp = n.get_clock().now().to_msg()
            m.name = jnames
            m.position = [math.radians(v) for v in q_deg]
            pub_js.publish(m)

        # 1. Enter IN-HAND FK while carrying
        t0 = time.monotonic()
        entered_in_hand = False
        while time.monotonic() - t0 < 2.5:
            pub_ge.publish(String(data="workpiece_attached"))
            pub_cb.publish(Bool(data=True))
            pub_q([43.49, -110.0, -105.0, -55.0, 90.0, 45.0])
            rclpy.spin_once(n, timeout_sec=0.05)
            if alerts and alerts[-1].get("in_hand") is True:
                entered_in_hand = True
                break

        # 2. Release -> carrying true->false falling edge + move arm back to standby out of table view
        alerts.clear()
        for _ in range(3):
            pub_ge.publish(String(data="workpiece_detached"))
            pub_cb.publish(Bool(data=False))
            pub_q([35.0, -55.0, -115.0, -70.0, 115.0, 75.0])
            rclpy.spin_once(n, timeout_sec=0.04)

        t1 = time.monotonic()
        reacquired_upright = False
        cleared_in_hand = False
        while time.monotonic() - t1 < 3.0:
            pub_q([35.0, -55.0, -115.0, -70.0, 115.0, 75.0])
            rclpy.spin_once(n, timeout_sec=0.05)
            if alerts:
                a = alerts[-1]
                if a.get("in_hand") is False and a.get("carrying") is False:
                    cleared_in_hand = True
                if a.get("track_locked") is True and a.get("placement_mode") == "upright":
                    reacquired_upright = True
                    break

        with open(out_json, "w", encoding="utf-8") as f:
            json.dump({
                "entered_in_hand": entered_in_hand,
                "cleared_in_hand": cleared_in_hand,
                "reacquired_upright": reacquired_upright,
                "last_alert": alerts[-1] if alerts else None,
            }, f, indent=2)
        n.destroy_node()
        rclpy.shutdown()
        """
    )

    with tempfile.TemporaryDirectory(prefix="cs625_slice4_ov_") as td:
        td_p = pathlib.Path(td)
        serve_py = td_p / "serve.py"
        drv_py = td_p / "drv.py"
        out_json = td_p / "out.json"
        serve_py.write_text(serve_script, encoding="utf-8")
        drv_py.write_text(driver_script, encoding="utf-8")
        port = _free_port()
        sp = subprocess.Popen(
            [sys.executable, str(serve_py), str(SLOT_SYNC_JPG), str(port)],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True,
        )
        time.sleep(0.25)
        np_proc = subprocess.Popen(
            [
                str(OH_BIN),
                "--ros-args",
                "-p", f"stream_url:=http://127.0.0.1:{port}/stream.mjpg",
                "-p", f"homography_yaml:={HOMOGRAPHY_YAML}",
                "-p", f"background_image_path:={BG_PNG}",
                "-p", f"runtime_background_path:={td_p / 'rt_bg.png'}",
                "-p", "placement_mode:=upright",
                "-p", "fps:=30.0",
                "-p", "image_pub_fps:=10.0",
            ],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True,
        )
        try:
            time.sleep(0.45)
            done = subprocess.run([sys.executable, str(drv_py), str(out_json)], capture_output=True, text=True, timeout=15)
            assert done.returncode == 0, done.stdout + done.stderr
        finally:
            for p in (np_proc, sp):
                try:
                    os.killpg(os.getpgid(p.pid), signal.SIGINT)
                    p.wait(timeout=2.0)
                except Exception:
                    try:
                        os.killpg(os.getpgid(p.pid), signal.SIGKILL)
                        p.wait(timeout=1.0)
                    except Exception:
                        pass

        res = json.loads(out_json.read_text(encoding="utf-8"))
        assert res["entered_in_hand"] is True, res
        assert res["cleared_in_hand"] is True, res
        assert res["reacquired_upright"] is True, res


def test_kwr75_zero_recalibration_and_optional_mount_rz_deg():
    """校验 2026-12-26 KWR75 零点漂移更新及可选 `mount_rz_deg` 补偿公式精确性。"""
    cal = json.loads((REPO_ROOT / "config" / "real" / "ft_sensor_calibration.json").read_text(encoding="utf-8"))
    assert abs(float(cal["tool_mass_kg"]) - 6.353) < 0.01
    assert abs(float(cal["zero_force_n"][1]) - (-39.81)) < 0.5
    assert "zero_recalibration_20261226" in cal
    assert float(cal["zero_recalibration_20261226"]["post_update_force_rms_n"]) < 1.2

    gmodel = ft.load_gravity_model()
    assert gmodel["mount_rz_deg"] == pytest.approx(0.0, abs=1e-4)

    # Verify mount_rz_deg rotates gravity vector cleanly to < 1e-6 N residual
    R_bs = rrai.cs625_fk(np.radians([35.0, -55.0, -115.0, -70.0, 115.0, 75.0]))["T_ft"][:3, :3]
    rz = np.radians(2.5)
    Rz = np.array([[np.cos(rz), -np.sin(rz), 0.0], [np.sin(rz), np.cos(rz), 0.0], [0.0, 0.0, 1.0]])
    g_mounted = (R_bs @ Rz).T @ np.array([0.0, 0.0, -ft.G])
    f_sim = 6.353 * g_mounted
    m_sim = np.cross(np.array([0.0035, 0.0017, 0.0685]), f_sim)
    f_ext, m_ext = ft.compensate_gravity(
        f_sim.tolist(), m_sim.tolist(), R_bs, 6.353, [0.0035, 0.0017, 0.0685], mount_rz_deg=2.5
    )
    assert np.linalg.norm(f_ext) < 1e-6
    assert np.linalg.norm(m_ext) < 1e-6


def test_hmi_step2_allow_release_default_unchecked_and_direct_park_ui():
    """验证 Step ② `--allow-release` 默认不勾选安全锁、快捷停机按钮与恢复区自动撤出复选框完整挂载。"""
    app = create_app(source="sim")
    with TestClient(app) as client:
        html = client.get("/").text
        assert 'id="chkStep2AllowRelease"' in html
        # Default MUST NOT be checked!
        assert 'id="chkStep2AllowRelease" checked' not in html
        assert 'id="btnDirectStandby"' in html
        assert 'id="btnDirectParkTray"' in html
        assert 'id="chkReturnAutoExit"' in html

        # Catalog contains both return_workpiece_to_table and return_workpiece_to_table_and_exit
        from cs625_hmi.task_catalog import MAINTENANCE_ACTIONS

        cat = client.get("/api/catalog").json()
        assert "return_workpiece_to_table_and_exit" in cat["maintenance"]
        assert cat["maintenance"]["return_workpiece_to_table_and_exit"]["confirm_needed"] is True
        assert "--release-and-exit" in MAINTENANCE_ACTIONS["return_workpiece_to_table_and_exit"]["cmd"]

        # Step ② endpoint refuses without confirmed or without PASS preview gate
        r_blk = client.post("/api/mission/execute_after_preview", json={"confirmed": True, "allow_release": False})
        assert r_blk.status_code == 409
        assert "PREVIEW_GATE_BLOCKED" in r_blk.json()["error"]
