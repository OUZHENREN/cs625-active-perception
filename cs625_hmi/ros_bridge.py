"""Live ROS 2 subscriber bridge for CS625 Unified Web HMI (`--source ros2`).

Subscribes cleanly in a background thread to:
  - /joint_states                   (real 6-DOF positions + real per-joint efforts for pre-E-stop warning!)
  - /ft_sensor/wrench_compensated   (real compensated KWR75 wrench)
  - /ft_sensor/wrench               (real raw KWR75 wrench)
  - /ft_sensor/diagnostics          (serial rate_hz, bad frames, resyncs)
  - /force_control/state            (8-state force monitor + 8 protection lamps)
  - /camera/color/image_raw         (live camera JPEG stream + fps/resolution)
  - /camera/color/camera_info       (fx/fy intrinsics)
  - /camera/depth/image_raw         (valid depth ratio + median depth)
"""

from __future__ import annotations

import json
import math
import threading
import time
from collections import deque
from typing import Any

import cv2
import numpy as np

JOINT_ORDER = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)


class Ros2TelemetryBridge:
    def __init__(self, on_joints_cb=None) -> None:
        self._lock = threading.RLock()
        self._on_joints_cb = on_joints_cb
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self.available: bool = False
        self.running: bool = False
        self.error: str = ""

        self.has_joint_states: bool = False
        self.last_js_ts: float = 0.0
        self.joints_deg: list[float] = [0.0] * 6
        self.joint_efforts_nm: list[float] = [0.0] * 6

        self.has_ft: bool = False
        self.last_ft_ts: float = 0.0
        self.wrench_n_nm: list[float] = [0.0] * 6
        self.ft_diag: dict[str, Any] = {"rate_hz": 0.0, "bad": 0, "resyncs": 0, "frames": 0}
        self.ft_buf: deque[list[float]] = deque(maxlen=200)

        self.force_state: dict[str, Any] | None = None
        self.camera_jpeg: bytes = b""
        self.camera_info: dict[str, Any] = {
            "color_ok": False,
            "depth_ok": False,
            "resolution": "—",
            "fps": 0.0,
            "depth_valid_pct": None,
            "depth_median_m": None,
            "fx_fy": "—",
            "last_stamp": "—",
        }
        self._cam_times: deque[float] = deque(maxlen=30)

    def start(self) -> bool:
        if self.running:
            return True
        try:
            import rclpy  # noqa: F401
        except Exception as exc:  # noqa: BLE001
            self.available = False
            self.error = f"rclpy 不可用: {exc}"
            return False

        self.available = True
        self._stop.clear()
        self.running = True
        self._thread = threading.Thread(target=self._spin_loop, daemon=True)
        self._thread.start()
        return True

    def stop(self) -> None:
        self._stop.set()
        self.running = False

    def _spin_loop(self) -> None:
        import rclpy
        from geometry_msgs.msg import WrenchStamped
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image, JointState
        from std_msgs.msg import String as RosString

        inited_here = False
        try:
            if not rclpy.ok():
                rclpy.init()
                inited_here = True
            node = rclpy.create_node("cs625_hmi_ros_bridge")

            def _on_js(msg: JointState) -> None:
                idx = {n: i for i, n in enumerate(msg.name)}
                q_rad = np.zeros(6, dtype=float)
                eff = [0.0] * 6
                found = 0
                for k, jn in enumerate(JOINT_ORDER):
                    if jn in idx and idx[jn] < len(msg.position):
                        q_rad[k] = float(msg.position[idx[jn]])
                        found += 1
                    if jn in idx and idx[jn] < len(msg.effort):
                        eff[k] = round(abs(float(msg.effort[idx[jn]])), 2)
                if found == 6:
                    with self._lock:
                        self.has_joint_states = True
                        self.last_js_ts = time.time()
                        self.joints_deg = [round(math.degrees(float(v)), 2) for v in q_rad]
                        self.joint_efforts_nm = eff
                    if self._on_joints_cb is not None:
                        self._on_joints_cb(q_rad)

            def _on_wrench(msg: WrenchStamped) -> None:
                w = [
                    round(float(msg.wrench.force.x), 3),
                    round(float(msg.wrench.force.y), 3),
                    round(float(msg.wrench.force.z), 3),
                    round(float(msg.wrench.torque.x), 3),
                    round(float(msg.wrench.torque.y), 3),
                    round(float(msg.wrench.torque.z), 3),
                ]
                with self._lock:
                    self.has_ft = True
                    self.last_ft_ts = time.time()
                    self.wrench_n_nm = w
                    self.ft_buf.append(w)

            def _on_diag(msg: RosString) -> None:
                try:
                    d = json.loads(msg.data)
                    with self._lock:
                        self.ft_diag.update(d)
                except Exception:
                    pass

            def _on_fc(msg: RosString) -> None:
                try:
                    d = json.loads(msg.data)
                    with self._lock:
                        self.force_state = d
                except Exception:
                    pass

            def _on_color(msg: Image) -> None:
                try:
                    h, w = int(msg.height), int(msg.width)
                    if h <= 0 or w <= 0:
                        return
                    arr = np.frombuffer(msg.data, dtype=np.uint8)
                    enc = (msg.encoding or "").lower()
                    if enc in ("rgb8", "bgr8") and arr.size >= h * w * 3:
                        img = arr[: h * w * 3].reshape((h, w, 3))
                        if enc == "rgb8":
                            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
                    elif arr.size >= h * w:
                        img = cv2.cvtColor(arr[: h * w].reshape((h, w)), cv2.COLOR_GRAY2BGR)
                    else:
                        return
                    if w > 640:
                        scale = 640.0 / w
                        img = cv2.resize(img, (640, int(h * scale)))
                    ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 78])
                    now = time.time()
                    with self._lock:
                        if ok:
                            self.camera_jpeg = buf.tobytes()
                        self._cam_times.append(now)
                        fps = 0.0
                        if len(self._cam_times) >= 2:
                            dt = self._cam_times[-1] - self._cam_times[0]
                            if dt > 1e-3:
                                fps = (len(self._cam_times) - 1) / dt
                        self.camera_info["color_ok"] = True
                        self.camera_info["resolution"] = f"{w}×{h}"
                        self.camera_info["fps"] = round(fps, 1)
                        self.camera_info["last_stamp"] = time.strftime("%H:%M:%S", time.localtime(now))
                except Exception:
                    pass

            def _on_cam_info(msg: CameraInfo) -> None:
                if len(msg.k) >= 5:
                    with self._lock:
                        self.camera_info["fx_fy"] = f"{msg.k[0]:.1f} / {msg.k[4]:.1f}"

            def _on_depth(msg: Image) -> None:
                try:
                    if msg.encoding in ("16UC1", "mono16"):
                        arr = np.frombuffer(msg.data, dtype=np.uint16).astype(np.float32) * 0.001
                    elif msg.encoding == "32FC1":
                        arr = np.frombuffer(msg.data, dtype=np.float32)
                    else:
                        return
                    valid = arr[np.isfinite(arr) & (arr > 0.05) & (arr < 4.0)]
                    pct = round(100.0 * valid.size / max(1, arr.size), 1)
                    med = round(float(np.median(valid)), 3) if valid.size > 0 else None
                    with self._lock:
                        self.camera_info["depth_ok"] = True
                        self.camera_info["depth_valid_pct"] = pct
                        self.camera_info["depth_median_m"] = med
                except Exception:
                    pass

            node.create_subscription(JointState, "/joint_states", _on_js, qos_profile_sensor_data)
            node.create_subscription(WrenchStamped, "/ft_sensor/wrench_compensated", _on_wrench, qos_profile_sensor_data)
            node.create_subscription(WrenchStamped, "/ft_sensor/wrench", _on_wrench, qos_profile_sensor_data)
            node.create_subscription(RosString, "/ft_sensor/diagnostics", _on_diag, 10)
            node.create_subscription(RosString, "/force_control/state", _on_fc, 10)
            node.create_subscription(Image, "/camera/color/image_raw", _on_color, qos_profile_sensor_data)
            node.create_subscription(CameraInfo, "/camera/color/camera_info", _on_cam_info, 10)
            node.create_subscription(Image, "/camera/depth/image_raw", _on_depth, qos_profile_sensor_data)

            while not self._stop.is_set() and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.05)
            node.destroy_node()
        except Exception as exc:  # noqa: BLE001
            self.error = str(exc)
        finally:
            self.running = False
            if inited_here:
                try:
                    import rclpy
                    if rclpy.ok():
                        rclpy.shutdown()
                except Exception:
                    pass

    def snapshot(self) -> dict[str, Any]:
        now = time.time()
        with self._lock:
            js_fresh = self.has_joint_states and (now - self.last_js_ts) < 3.0
            ft_fresh = self.has_ft and (now - self.last_ft_ts) < 3.0
            stats = None
            if self.ft_buf:
                arr = np.asarray(self.ft_buf, dtype=float)
                stats = {
                    "min": [round(float(v), 2) for v in arr.min(axis=0)],
                    "max": [round(float(v), 2) for v in arr.max(axis=0)],
                    "mean": [round(float(v), 2) for v in arr.mean(axis=0)],
                    "std": [round(float(v), 3) for v in arr.std(axis=0)],
                    "frames": int(self.ft_diag.get("frames", len(self.ft_buf))),
                }
            return {
                "available": self.available,
                "running": self.running,
                "error": self.error,
                "js_fresh": js_fresh,
                "ft_fresh": ft_fresh,
                "joints_deg": list(self.joints_deg),
                "joint_efforts_nm": list(self.joint_efforts_nm),
                "wrench_n_nm": list(self.wrench_n_nm),
                "ft_diag": dict(self.ft_diag),
                "ft_stats": stats,
                "force_state": dict(self.force_state) if self.force_state else None,
                "camera_info": dict(self.camera_info),
            }
