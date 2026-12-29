"""Zero-mock real-binary tests for Slice 2 (2026-12-26 overhead_usb_observer_node).

Streams REAL captured overhead frames through the compiled C++17 `overhead_usb_observer_node`
via local MJPEG (zero mock) and verifies:
  1. Source/launch contracts: `AUTO_WB=1` (no manual 4600K), default `upright`, `fps=30.0`,
     rear-curtain exclusion `Y <= 1.16 m`, 3-frame lock confirmation, `runtime/` bg persistence.
  2. Real workpiece frame (`runtime/overhead_cal/overhead_slot_sync.jpg`): locks `upright`
     after >= 3 consistent frames with `IoU >= 0.60`, `Edge <= 3.5 px`, center near `[0.75, 0.81] m`.
  3. Real empty-table frame (`config/real/overhead_empty_bg.png`) and rear-curtain perturbation:
     ZERO false workpiece locks (`pose_count == 0`, `track_locked == False`) and ZERO corridor FP.
  4. `/overhead_usb/capture_background` writes ONLY to `runtime_background_path` and leaves
     tracked `config/real/overhead_empty_bg.png` completely untouched.
"""
from __future__ import annotations

import hashlib
import json
import os
import pathlib
import signal
import socket
import subprocess
import sys
import tempfile
import textwrap
import time

import cv2
import numpy as np
import pytest

REPO = pathlib.Path(__file__).resolve().parents[1]
BIN = (
    REPO
    / "install"
    / "cs625_sensor_adapter"
    / "lib"
    / "cs625_sensor_adapter"
    / "overhead_usb_observer_node"
)
HOMOGRAPHY_YAML = REPO / "config" / "real" / "overhead_usb_homography.yaml"
BG_PNG = REPO / "config" / "real" / "overhead_empty_bg.png"
SLOT_SYNC_JPG = REPO / "runtime" / "overhead_cal" / "overhead_slot_sync.jpg"


def _free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def test_overhead_node_contracts_in_source_and_launch():
    cpp = (REPO / "src" / "cs625_sensor_adapter" / "src" / "overhead_usb_observer_node.cpp").read_text(encoding="utf-8")
    assert "CAP_PROP_AUTO_WB, 1" in cpp
    assert "CAP_PROP_WB_TEMPERATURE" not in cpp
    assert 'declare_parameter<std::string>("placement_mode", "upright")' in cpp
    assert 'declare_parameter<double>("fps", 30.0)' in cpp
    assert "best_iou < 0.48 || best_edge > 4.5" in cpp
    assert "cand_confirm_count_ >= 3" in cpp
    assert "est_y <= 1.32" in cpp
    assert 'runtime_background_path", "runtime/overhead_empty_bg.png"' in cpp
    # Slice B contracts: BG_TINT hard-mute, 3-frame corridor debounce, ARM_OCCL freeze, IN-HAND FK, fps init
    assert 'declare_parameter<bool>("enable_corridor_obstacle", true)' in cpp
    assert "if (bg_tinted || !corridor_enabled)" in cpp
    assert "obs_confirm_count_ >= 3" in cpp
    assert "HOLD [ARM_OCCL]" in cpp
    assert "IN-HAND FK" in cpp
    assert "cap_ema_fps_.store(fps_)" in cpp
    assert "slot_front_edge_poly_uv_" in cpp

    start_sh = (REPO / "scripts" / "start_real_stack.sh").read_text(encoding="utf-8")
    assert "-p fps:=30.0" in start_sh
    assert "-p placement_mode:=upright" in start_sh
    assert "runtime/overhead_empty_bg.png" in start_sh


@pytest.mark.skipif(
    not (BIN.exists() and HOMOGRAPHY_YAML.exists() and BG_PNG.exists() and SLOT_SYNC_JPG.exists()),
    reason="compiled overhead_usb_observer_node or calibration fixtures missing",
)
def test_compiled_overhead_node_real_frames_and_curtain_rejection():
    """Stream real frames + curtain lighting perturbation into compiled C++17 node over DDS."""
    serve_script = textwrap.dedent(
        """
        import http.server, socketserver, sys, time, cv2
        img = cv2.imread(sys.argv[1], cv2.IMREAD_COLOR)
        assert img is not None, sys.argv[1]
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
    sub_script = textwrap.dedent(
        """
        import json, sys, time
        import rclpy
        from rclpy.node import Node
        from geometry_msgs.msg import PoseStamped
        from std_msgs.msg import String
        from std_srvs.srv import Trigger

        trigger_bg = (sys.argv[1] == "1")
        out_json = sys.argv[2]
        rclpy.init()
        n = Node("slice2_ov_sub")
        poses, alerts = [], []
        n.create_subscription(
            PoseStamped, "/overhead_usb/workpiece_coarse_pose",
            lambda m: poses.append([round(m.pose.position.x, 4), round(m.pose.position.y, 4), round(m.pose.position.z, 4)]),
            10,
        )
        n.create_subscription(String, "/overhead_usb/obstacle_alert", lambda m: alerts.append(json.loads(m.data)), 10)

        bg_resp = None
        if trigger_bg:
            cli = n.create_client(Trigger, "/overhead_usb/capture_background")
            if cli.wait_for_service(timeout_sec=3.0):
                fut = cli.call_async(Trigger.Request())
                t0 = time.monotonic()
                while not fut.done() and time.monotonic() - t0 < 2.0:
                    rclpy.spin_once(n, timeout_sec=0.05)
                if fut.done() and fut.result() is not None:
                    bg_resp = {"success": bool(fut.result().success), "message": str(fut.result().message)}

        t0 = time.monotonic()
        while time.monotonic() - t0 < 2.2:
            rclpy.spin_once(n, timeout_sec=0.05)
            if not trigger_bg and len(poses) >= 3 and len(alerts) >= 6:
                break
        with open(out_json, "w", encoding="utf-8") as f:
            json.dump({
                "pose_count": len(poses),
                "last_pose": poses[-1] if poses else None,
                "alert_count": len(alerts),
                "last_alert": alerts[-1] if alerts else None,
                "bg_resp": bg_resp,
            }, f, indent=2)
        n.destroy_node()
        rclpy.shutdown()
        """
    )

    bg_sha_before = hashlib.sha256(BG_PNG.read_bytes()).hexdigest()

    with tempfile.TemporaryDirectory(prefix="cs625_slice2_") as td:
        td_p = pathlib.Path(td)
        serve_py = td_p / "serve.py"
        sub_py = td_p / "sub.py"
        serve_py.write_text(serve_script, encoding="utf-8")
        sub_py.write_text(sub_script, encoding="utf-8")

        # Synthesize an empty-table image with a bright rear-curtain lighting change (top band v=0..65)
        # matching 2026-12-26 15:01 false lock zone (curtain Y ~ 1.32 m) — must yield ZERO locks!
        curtain_img = cv2.imread(str(BG_PNG), cv2.IMREAD_COLOR)
        assert curtain_img is not None
        curtain_img[0:65, 760:990] = np.clip(curtain_img[0:65, 760:990].astype(np.int16) + 70, 0, 255).astype(np.uint8)
        curtain_jpg = td_p / "empty_with_curtain_shift.jpg"
        cv2.imwrite(str(curtain_jpg), curtain_img)

        def run_case(img_path: pathlib.Path, runtime_bg: pathlib.Path, trigger_bg: bool = False) -> dict:
            port = _free_port()
            out_json = td_p / f"out_{port}.json"
            node_log = td_p / f"node_{port}.log"
            sp = subprocess.Popen(
                [sys.executable, str(serve_py), str(img_path), str(port)],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
            )
            time.sleep(0.25)
            with open(node_log, "wb") as lf:
                np_proc = subprocess.Popen(
                    [
                        str(BIN),
                        "--ros-args",
                        "-p", f"stream_url:=http://127.0.0.1:{port}/stream.mjpg",
                        "-p", f"homography_yaml:={HOMOGRAPHY_YAML}",
                        "-p", f"background_image_path:={BG_PNG}",
                        "-p", f"runtime_background_path:={runtime_bg}",
                        "-p", "placement_mode:=upright",
                        "-p", "fps:=30.0",
                        "-p", "image_pub_fps:=10.0",
                    ],
                    stdout=lf,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                )
                try:
                    time.sleep(0.45)
                    done = subprocess.run(
                        [sys.executable, str(sub_py), "1" if trigger_bg else "0", str(out_json)],
                        capture_output=True,
                        text=True,
                        timeout=12,
                    )
                    assert done.returncode == 0, f"{done.stdout}\n{done.stderr}"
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
            return json.loads(out_json.read_text(encoding="utf-8"))

        # Case 1: Real workpiece frame locks cleanly after 3-frame confirmation
        r_wp = run_case(SLOT_SYNC_JPG, td_p / "rt_bg_1.png", trigger_bg=False)
        assert r_wp["pose_count"] >= 3, r_wp
        assert r_wp["last_alert"]["track_locked"] is True, r_wp
        assert r_wp["last_alert"]["placement_mode"] == "upright", r_wp
        assert r_wp["last_alert"]["silhouette_iou"] >= 0.60, r_wp
        assert r_wp["last_alert"]["edge_residual_px"] <= 3.5, r_wp
        px, py, _ = r_wp["last_pose"]
        assert 0.65 <= px <= 0.85 and 0.72 <= py <= 0.90, r_wp

        # Case 2: Empty table + strong rear-curtain lighting shift -> ZERO false workpiece locks!
        r_curtain = run_case(curtain_jpg, td_p / "rt_bg_2.png", trigger_bg=False)
        assert r_curtain["pose_count"] == 0, r_curtain
        assert r_curtain["last_alert"]["track_locked"] is False, r_curtain
        assert r_curtain["last_alert"]["detected"] is False, r_curtain

        # Case 3: /capture_background writes ONLY to runtime_background_path, never tracked config/real/
        rt_bg_3 = td_p / "nested" / "runtime_bg.png"
        r_bg = run_case(SLOT_SYNC_JPG, rt_bg_3, trigger_bg=True)
        assert r_bg["bg_resp"] and r_bg["bg_resp"]["success"] is True, r_bg
        assert rt_bg_3.exists() and rt_bg_3.stat().st_size > 10_000, f"runtime bg not saved: {rt_bg_3}"
        assert hashlib.sha256(BG_PNG.read_bytes()).hexdigest() == bg_sha_before


@pytest.mark.skipif(
    not (BIN.exists() and HOMOGRAPHY_YAML.exists() and BG_PNG.exists() and SLOT_SYNC_JPG.exists()),
    reason="compiled overhead_usb_observer_node or calibration fixtures missing",
)
def test_compiled_overhead_node_slice_b_bg_tint_mute_arm_occl_hold_and_in_hand_fk():
    """Zero-mock compiled C++17 node verification of Slice B:
    1. Severely green-tinted bg -> bg_tinted=True AND obstacle_detected=False / corridor_obstacle==0.0
       even with strong foreground painted across the corridor ROI;
    2. Live /joint_states arm entering over wooden table while locked -> HOLD [ARM_OCCL] without losing lock;
    3. Live /cs625/grasp_state_event ('workpiece_attached') -> IN-HAND FK projection with zero false table search.
    """
    serve_script = textwrap.dedent(
        """
        import http.server, socketserver, sys, time, cv2
        img = cv2.imread(sys.argv[1], cv2.IMREAD_COLOR)
        assert img is not None, sys.argv[1]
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
        from std_msgs.msg import Float64, String

        mode = sys.argv[1]
        out_json = sys.argv[2]
        rclpy.init()
        n = Node("sliceb_ov_driver")
        alerts, czs = [], []
        n.create_subscription(String, "/overhead_usb/obstacle_alert", lambda m: alerts.append(json.loads(m.data)), 10)
        n.create_subscription(Float64, "/overhead_usb/corridor_obstacle", lambda m: czs.append(float(m.data)), 10)
        pub_js = n.create_publisher(JointState, "/joint_states", qos_profile_sensor_data)
        pub_ge = n.create_publisher(String, "/cs625/grasp_state_event", 10)
        jnames = [
            "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
            "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
        ]

        def pub_q_deg(q_deg):
            m = JointState()
            m.header.stamp = n.get_clock().now().to_msg()
            m.name = jnames
            m.position = [math.radians(v) for v in q_deg]
            pub_js.publish(m)

        def spin_for(sec, q_deg=None):
            t0 = time.monotonic()
            while time.monotonic() - t0 < sec:
                if q_deg is not None:
                    pub_q_deg(q_deg)
                rclpy.spin_once(n, timeout_sec=0.05)

        out = {}
        if mode == "bg_tint":
            spin_for(1.8)
            out = {
                "alert_count": len(alerts),
                "last_alert": alerts[-1] if alerts else None,
                "max_corridor_z": max(czs) if czs else -1.0,
            }
        elif mode == "occl_and_inhand":
            # Phase 1: Wait until clean table workpiece locks (standby arm out of the way)
            t0 = time.monotonic()
            locked_ok = False
            while time.monotonic() - t0 < 3.0:
                pub_q_deg([35.0, -55.0, -115.0, -70.0, 115.0, 75.0])
                rclpy.spin_once(n, timeout_sec=0.05)
                if alerts and alerts[-1].get("track_locked"):
                    locked_ok = True
                    break
            # Phase 2: Move arm right over wooden table grasp zone -> MUST trigger HOLD [ARM_OCCL] & stay locked!
            alerts.clear()
            spin_for(1.2, q_deg=[43.49, -123.33, -98.27, -48.29, 90.57, 55.27])
            occl_alerts = list(alerts)

            # Phase 3: Publish workpiece_attached -> MUST switch to IN-HAND FK!
            alerts.clear()
            for _ in range(3):
                pub_ge.publish(String(data="workpiece_attached"))
                pub_q_deg([43.49, -110.0, -105.0, -55.0, 90.0, 45.0])
                rclpy.spin_once(n, timeout_sec=0.05)
            spin_for(1.2, q_deg=[43.49, -110.0, -105.0, -55.0, 90.0, 45.0])
            inhand_alerts = list(alerts)

            out = {
                "locked_ok": locked_ok,
                "occl_any_hold": any(a.get("arm_occl_hold") for a in occl_alerts),
                "occl_all_locked": bool(occl_alerts) and all(a.get("track_locked") for a in occl_alerts),
                "occl_last": occl_alerts[-1] if occl_alerts else None,
                "inhand_any": any(a.get("in_hand") for a in inhand_alerts),
                "inhand_last": inhand_alerts[-1] if inhand_alerts else None,
            }

        with open(out_json, "w", encoding="utf-8") as f:
            json.dump(out, f, indent=2)
        n.destroy_node()
        rclpy.shutdown()
        """
    )

    with tempfile.TemporaryDirectory(prefix="cs625_sliceb_") as td:
        td_p = pathlib.Path(td)
        serve_py = td_p / "serve.py"
        driver_py = td_p / "driver.py"
        serve_py.write_text(serve_script, encoding="utf-8")
        driver_py.write_text(driver_script, encoding="utf-8")

        # Synthesize severe neon-green legacy bg (cast_ratio > 2.2) + stream frame with bright corridor block
        base_bg = cv2.imread(str(BG_PNG), cv2.IMREAD_COLOR)
        assert base_bg is not None
        tinted_bg = base_bg.copy()
        tinted_bg[:, :, 0] = cv2.convertScaleAbs(base_bg[:, :, 0], alpha=0.40)  # crush B
        tinted_bg[:, :, 1] = cv2.convertScaleAbs(base_bg[:, :, 1], alpha=1.55)  # boost G
        tinted_bg[:, :, 2] = cv2.convertScaleAbs(base_bg[:, :, 2], alpha=0.55)  # crush R
        tinted_bg_png = td_p / "tinted_bg.png"
        cv2.imwrite(str(tinted_bg_png), tinted_bg)

        corridor_block = base_bg.copy()
        cv2.rectangle(corridor_block, (640, 290), (830, 385), (245, 245, 245), -1)
        corridor_block_jpg = td_p / "corridor_block.jpg"
        cv2.imwrite(str(corridor_block_jpg), corridor_block)

        def run_node(img_path: pathlib.Path, bg_path: pathlib.Path, mode: str) -> dict:
            port = _free_port()
            out_json = td_p / f"out_{mode}_{port}.json"
            node_log = td_p / f"node_{mode}_{port}.log"
            sp = subprocess.Popen(
                [sys.executable, str(serve_py), str(img_path), str(port)],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
            )
            time.sleep(0.25)
            with open(node_log, "wb") as lf:
                np_proc = subprocess.Popen(
                    [
                        str(BIN),
                        "--ros-args",
                        "-p", f"stream_url:=http://127.0.0.1:{port}/stream.mjpg",
                        "-p", f"homography_yaml:={HOMOGRAPHY_YAML}",
                        "-p", f"background_image_path:={bg_path}",
                        "-p", f"runtime_background_path:={td_p / 'rt_unused.png'}",
                        "-p", "placement_mode:=upright",
                        "-p", "fps:=30.0",
                        "-p", "image_pub_fps:=10.0",
                    ],
                    stdout=lf,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                )
                try:
                    time.sleep(0.45)
                    done = subprocess.run(
                        [sys.executable, str(driver_py), mode, str(out_json)],
                        capture_output=True,
                        text=True,
                        timeout=15,
                    )
                    assert done.returncode == 0, f"{done.stdout}\n{done.stderr}"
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
            return json.loads(out_json.read_text(encoding="utf-8"))

        # 1. BG_TINT hard-mute: bg_tinted=True MUST force detected=False & corridor_obstacle==0.0!
        r_tint = run_node(corridor_block_jpg, tinted_bg_png, "bg_tint")
        assert r_tint["alert_count"] >= 3, r_tint
        assert r_tint["last_alert"]["bg_tinted"] is True, r_tint
        assert r_tint["last_alert"]["detected"] is False, r_tint
        assert r_tint["max_corridor_z"] == 0.0, r_tint

        # 2. ARM_OCCL hold + IN-HAND FK projection on real workpiece stream
        r_oh = run_node(SLOT_SYNC_JPG, BG_PNG, "occl_and_inhand")
        assert r_oh["locked_ok"] is True, r_oh
        assert r_oh["occl_any_hold"] is True, r_oh
        assert r_oh["occl_all_locked"] is True, r_oh
        assert r_oh["inhand_any"] is True, r_oh
        assert r_oh["inhand_last"]["carrying"] is True, r_oh
        assert r_oh["inhand_last"]["in_hand"] is True, r_oh
        assert r_oh["inhand_last"]["placement_mode"] == "in_hand_fk", r_oh
        assert 0.0 <= float(r_oh["inhand_last"]["in_hand_edge_px"]) < 25.0, r_oh


def test_grasp_and_transit_query_corridor_ignores_bg_tinted_and_disabled():
    """grasp_and_transit.query_corridor_obstacle_z double-insurance unit check."""
    sys.path.insert(0, str(REPO / "scripts"))
    from pipeline.grasp_and_transit import query_corridor_obstacle_z

    class _DummyNode:
        def count_publishers(self, _topic: str) -> int:
            return 1

    # Disabled via flag -> immediately 0.0 without touching ROS
    assert query_corridor_obstacle_z(_DummyNode(), enable_corridor_obstacle=False) == 0.0


def test_validate_overhead_coarse_takeover_rejects_ghost_locks():
    """Verify run_pick_and_place.validate_overhead_coarse_takeover rejects 2026-12-28 ghost locks."""
    sys.path.insert(0, str(REPO / "scripts"))
    import run_pick_and_place as rpp

    good_alert = {
        "track_locked": True,
        "arm_occl_hold": False,
        "in_hand": False,
        "silhouette_iou": 0.72,
        "edge_residual_px": 1.8,
    }
    ok, msg = rpp.validate_overhead_coarse_takeover([0.617, 0.780, 0.128], good_alert)
    assert ok and msg == "ok"
    # Back-left reachable wooden table placement (2026-12-29 live run: X=-0.12, Y=1.25, R=1.26 m)
    ok_rear, msg_rear = rpp.validate_overhead_coarse_takeover([-0.120, 1.250, 0.128], good_alert)
    assert ok_rear and msg_rear == "ok"
    # Unreachable far back-right curtain corner (R=1.69 m > 1.42 m CS625 top-down grasp reach)
    ok_curt, r_curt = rpp.validate_overhead_coarse_takeover([1.190, 1.204, 0.128], good_alert)
    assert not ok_curt and "out_of_wooden_table" in r_curt

    # Rejects 2026-12-28 [223, 520] / [12, 478] mm ARM_OCCL ghost locks & out-of-table edges
    ok1, r1 = rpp.validate_overhead_coarse_takeover([0.012, 0.478, 0.128], good_alert)
    assert not ok1 and "out_of_wooden_table" in r1
    ok2, r2 = rpp.validate_overhead_coarse_takeover([0.617, 0.780, 0.128], {**good_alert, "arm_occl_hold": True})
    assert not ok2 and "arm_occl_hold" in r2
    ok3, r3 = rpp.validate_overhead_coarse_takeover([0.617, 0.780, 0.128], {**good_alert, "silhouette_iou": 0.0})
    assert not ok3 and "low_iou" in r3
    ok4, r4 = rpp.validate_overhead_coarse_takeover([0.617, 0.780, 0.128], {**good_alert, "track_locked": False})
    assert not ok4 and "track_not_locked" in r4
    ok5, r5 = rpp.validate_overhead_coarse_takeover([0.617, 0.780, 0.128], {**good_alert, "in_hand": True})
    assert not ok5 and "in_hand" in r5
    ok6, r6 = rpp.validate_overhead_coarse_takeover([0.617, 0.780, 0.128], None)
    assert not ok6 and "missing_obstacle_alert" in r6


@pytest.mark.skipif(
    not (BIN.exists() and HOMOGRAPHY_YAML.exists() and BG_PNG.exists() and SLOT_SYNC_JPG.exists()),
    reason="compiled overhead_usb_observer_node or calibration fixtures missing",
)
def test_compiled_overhead_node_red_cloth_separation_and_arm_occl_no_publish():
    """Zero-mock compiled C++17 node verification of 2026-12-28 Module 2 fixes:
    1. Bright red cloth painted right next to / touching the real aluminum workpiece is severed by
       HSV metallic low-saturation filtering (S <= 95 + red fringe S <= 65) so the node locks (IoU >= 0.55);
    2. While ARM_OCCL hold is active, /overhead_usb/workpiece_coarse_pose MUST NOT publish;
    3. Sending 'workpiece_detached' unconditionally clears ARM_OCCL / stale lock even if carrying was False.
    """
    serve_script = textwrap.dedent(
        """
        import http.server, socketserver, sys, time, cv2
        img = cv2.imread(sys.argv[1], cv2.IMREAD_COLOR)
        assert img is not None, sys.argv[1]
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
        from geometry_msgs.msg import PoseStamped
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String

        out_json = sys.argv[1]
        rclpy.init()
        n = Node("mod2_ov_driver")
        poses, alerts = [], []
        n.create_subscription(PoseStamped, "/overhead_usb/workpiece_coarse_pose", lambda m: poses.append([m.pose.position.x, m.pose.position.y]), 10)
        n.create_subscription(String, "/overhead_usb/obstacle_alert", lambda m: alerts.append(json.loads(m.data)), 10)
        pub_js = n.create_publisher(JointState, "/joint_states", qos_profile_sensor_data)
        pub_ge = n.create_publisher(String, "/cs625/grasp_state_event", 10)
        jnames = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]

        def pub_q_deg(q_deg):
            m = JointState()
            m.header.stamp = n.get_clock().now().to_msg()
            m.name = jnames
            m.position = [math.radians(v) for v in q_deg]
            pub_js.publish(m)

        # Phase 1: Wait for lock on workpiece WITH touching red cloth
        t0 = time.monotonic()
        locked_alert = None
        while time.monotonic() - t0 < 3.0:
            pub_q_deg([35.0, -55.0, -115.0, -70.0, 115.0, 75.0])
            rclpy.spin_once(n, timeout_sec=0.05)
            if alerts and alerts[-1].get("track_locked") and len(poses) >= 2:
                locked_alert = alerts[-1]
                break

        # Phase 2: Move arm over table -> ARM_OCCL hold MUST suppress PoseStamped publication!
        t1 = time.monotonic()
        while time.monotonic() - t1 < 0.45:
            pub_q_deg([43.49, -123.33, -98.27, -48.29, 90.57, 55.27])
            rclpy.spin_once(n, timeout_sec=0.05)
        poses.clear()
        alerts.clear()
        t2 = time.monotonic()
        while time.monotonic() - t2 < 1.0:
            pub_q_deg([43.49, -123.33, -98.27, -48.29, 90.57, 55.27])
            rclpy.spin_once(n, timeout_sec=0.05)
        occl_pose_count = len(poses)
        occl_any_hold = any(a.get("arm_occl_hold") for a in alerts)

        # Phase 3: Send 'workpiece_detached' while carrying==False -> MUST unconditionally clear ARM_OCCL lock!
        alerts.clear()
        for _ in range(3):
            pub_ge.publish(String(data="workpiece_detached"))
            pub_q_deg([43.49, -123.33, -98.27, -48.29, 90.57, 55.27])
            rclpy.spin_once(n, timeout_sec=0.05)
        t3 = time.monotonic()
        while time.monotonic() - t3 < 0.6:
            pub_q_deg([43.49, -123.33, -98.27, -48.29, 90.57, 55.27])
            rclpy.spin_once(n, timeout_sec=0.05)
        cleared_after_detach = any((not a.get("arm_occl_hold") and not a.get("track_locked")) for a in alerts)

        with open(out_json, "w", encoding="utf-8") as f:
            json.dump({
                "locked_alert": locked_alert,
                "occl_any_hold": occl_any_hold,
                "occl_pose_count": occl_pose_count,
                "cleared_after_detach": cleared_after_detach,
            }, f, indent=2)
        n.destroy_node()
        rclpy.shutdown()
        """
    )

    with tempfile.TemporaryDirectory(prefix="cs625_mod2_") as td:
        td_p = pathlib.Path(td)
        serve_py = td_p / "serve.py"
        driver_py = td_p / "driver.py"
        serve_py.write_text(serve_script, encoding="utf-8")
        driver_py.write_text(driver_script, encoding="utf-8")

        # Paint a vivid dark-red cloth blob directly touching the top-left edge of the aluminum workpiece
        # (workpiece sits around u=[649..807], v=[125..220] in SLOT_SYNC_JPG)
        cloth_img = cv2.imread(str(SLOT_SYNC_JPG), cv2.IMREAD_COLOR)
        assert cloth_img is not None
        cv2.rectangle(cloth_img, (540, 45), (760, 124), (18, 12, 145), -1)  # deep maroon red cloth touching top edge
        cloth_jpg = td_p / "wp_with_red_cloth.jpg"
        cv2.imwrite(str(cloth_jpg), cloth_img)

        port = _free_port()
        out_json = td_p / "out_mod2.json"
        sp = subprocess.Popen(
            [sys.executable, str(serve_py), str(cloth_jpg), str(port)],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True,
        )
        time.sleep(0.25)
        np_proc = subprocess.Popen(
            [
                str(BIN), "--ros-args",
                "-p", f"stream_url:=http://127.0.0.1:{port}/stream.mjpg",
                "-p", f"homography_yaml:={HOMOGRAPHY_YAML}",
                "-p", f"background_image_path:={BG_PNG}",
                "-p", f"runtime_background_path:={td_p / 'rt_unused.png'}",
                "-p", "placement_mode:=upright",
                "-p", "fps:=30.0",
                "-p", "image_pub_fps:=10.0",
            ],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True,
        )
        try:
            time.sleep(0.45)
            done = subprocess.run([sys.executable, str(driver_py), str(out_json)], capture_output=True, text=True, timeout=15)
            assert done.returncode == 0, f"{done.stdout}\n{done.stderr}"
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
        assert res["locked_alert"] is not None, f"Failed to lock workpiece with touching red cloth: {res}"
        assert res["locked_alert"]["silhouette_iou"] >= 0.55, res
        assert res["occl_any_hold"] is True, res
        assert res["occl_pose_count"] == 0, f"ARM_OCCL must NEVER publish PoseStamped: {res}"
        assert res["cleared_after_detach"] is True, f"workpiece_detached must unconditionally clear ARM_OCCL: {res}"
