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
    assert "est_y <= 1.16" in cpp
    assert 'runtime_background_path", "runtime/overhead_empty_bg.png"' in cpp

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
