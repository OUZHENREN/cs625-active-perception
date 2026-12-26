"""Live ROS 2 subscriber bridge for CS625 Unified Web HMI (`--source ros2`).

Subscribes in a background thread to real CS625 hardware topics with strict freshness timeouts:
  - /joint_states                          (6-DOF positions + per-joint efforts)
  - /io_and_status_controller/safety_mode  (real safety_mode == 1 NORMAL)
  - /io_and_status_controller/robot_mode   (real robot_mode == 7 RUNNING)
  - /ft_sensor/wrench_compensated & /ft_sensor/wrench
  - /ft_sensor/diagnostics                 (serial rate_hz, bad frames, resyncs)
  - /force_control/state                   (8-state force monitor JSON)
  - /camera/color/image_raw                (wrist PS800-E1 color stream)
  - /camera/color/camera_info              (fx/fy intrinsics)
  - /camera/depth/image_raw                (wrist PS800-E1 depth valid % + median)
  - /overhead_usb/image_raw                (optional overhead 60 fps USB camera)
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

TOPIC_STALE_SEC = 2.5
FT_STALE_SEC = 1.2


def make_offline_status_jpeg(title: str, subtitle: str, width: int = 640, height: int = 360) -> bytes:
    """Render a crisp dark industrial status card JPEG when a real ROS 2 camera is offline."""
    img = np.full((height, width, 3), (18, 24, 34), dtype=np.uint8)
    # Subtle engineering grid
    for x in range(0, width, 40):
        cv2.line(img, (x, 0), (x, height), (28, 38, 52), 1)
    for y in range(0, height, 40):
        cv2.line(img, (0, y), (width, y), (28, 38, 52), 1)
    cv2.rectangle(img, (18, 18), (width - 18, height - 18), (62, 82, 108), 1)
    # Offline red dot
    cv2.circle(img, (44, 48), 7, (68, 68, 239), -1)
    cv2.putText(img, title, (64, 55), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (226, 234, 242), 2, cv2.LINE_AA)
    cv2.putText(img, subtitle, (44, height // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.54, (139, 158, 179), 1, cv2.LINE_AA)
    cv2.putText(
        img,
        "NO SIGNAL  |  Waiting for live ROS 2 image topic",
        (44, height // 2 + 34),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.48,
        (100, 122, 148),
        1,
        cv2.LINE_AA,
    )
    ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 88])
    return buf.tobytes() if ok else b""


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
        self.joint_velocities_rad_s: list[float] = [0.0] * 6
        self.joint_efforts_nm: list[float] = [0.0] * 6
        self._cancel_cli = None
        self._jt_action_cli = None
        self._ros_node = None
        self._grasp_evt_pub = None
        self._carrying_pub = None

        self.safety_mode: int | None = None
        self.last_safety_ts: float = 0.0
        self.robot_mode: int | None = None
        self.last_robot_ts: float = 0.0

        self.has_ft: bool = False
        self.last_ft_ts: float = 0.0
        self.last_ft_comp_ts: float = 0.0
        self.wrench_n_nm: list[float] = [0.0] * 6
        self.ft_diag: dict[str, Any] = {"rate_hz": 0.0, "bad": 0, "resyncs": 0, "frames": 0}
        self.ft_buf: deque[list[float]] = deque(maxlen=200)

        # Auto carrying-state inference (/cs625/grasp_state_event + raw KWR75 gravity hysteresis)
        self.grasp_event_carrying: bool | None = None
        self.last_grasp_event_ts: float = 0.0
        self._ft_carry_hi: int = 0
        self._ft_carry_lo: int = 0
        self._ft_inferred_carrying: bool | None = None

        self.force_state: dict[str, Any] | None = None
        self.last_fc_ts: float = 0.0

        self.camera_jpeg: bytes = b""
        self.last_color_ts: float = 0.0
        self.last_depth_ts: float = 0.0
        self.overhead_jpeg: bytes = b""
        self.last_overhead_ts: float = 0.0
        self.overhead_overlay_jpeg: bytes = b""
        self.last_overhead_overlay_ts: float = 0.0
        self.overhead_alert: dict[str, Any] = {}
        self.last_overhead_alert_ts: float = 0.0
        self._cam_resolution: str = "—"
        self._cam_fx_fy: str = "—"
        self._cam_depth_valid_pct: float | None = None
        self._cam_depth_median_m: float | None = None
        self._cam_times: deque[float] = deque(maxlen=30)

        self._offline_wrist_jpg = make_offline_status_jpeg(
            "WRIST CAMERA OFFLINE (PS800-E1)",
            "Topic: /camera/color/image_raw",
        )
        self._offline_overhead_jpg = make_offline_status_jpeg(
            "OVERHEAD USB CAMERA OFFLINE",
            "Topic: /overhead_usb/image_raw",
        )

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
        self._thread = threading.Thread(target=self._spin_loop, name="cs625-ros2-bridge", daemon=True)
        self._thread.start()
        return True

    def stop(self) -> None:
        self._stop.set()
        t = self._thread
        if t is not None and t.is_alive() and t is not threading.current_thread():
            t.join(timeout=3.0)
        self.running = False

    def is_moveit_available(self) -> tuple[bool, list[str]]:
        """Fast (<50 ms) non-blocking MoveIt service presence check on the warm ROS 2 bridge node."""
        required = ("/compute_ik", "/plan_kinematic_path", "/compute_cartesian_path")
        with self._lock:
            node = self._ros_node
        if node is None:
            return False, list(required)
        try:
            present = {name for name, _types in node.get_service_names_and_types()}
            missing = [s for s in required if s not in present]
            return len(missing) == 0, missing
        except Exception:  # noqa: BLE001
            return False, list(required)

    def call_ft_tare_service(self, timeout_s: float = 1.0) -> tuple[bool, str]:
        """Call C++17 kwr75_rt_driver_node `/ft_sensor/tare` (std_srvs/Trigger) if online."""
        return self._call_trigger_service("/ft_sensor/tare", timeout_s=timeout_s)

    def _call_trigger_service(self, service_name: str, timeout_s: float = 1.2) -> tuple[bool, str]:
        with self._lock:
            node = self._ros_node
        if node is None:
            return False, "ros_node_not_ready"
        try:
            from std_srvs.srv import Trigger as _Trig

            cli = node.create_client(_Trig, service_name)
            try:
                if not cli.wait_for_service(timeout_sec=min(0.45, timeout_s)):
                    return False, f"service_unavailable:{service_name}"
                fut = cli.call_async(_Trig.Request())
                deadline = time.monotonic() + timeout_s
                while not fut.done() and time.monotonic() < deadline:
                    time.sleep(0.02)
                if not fut.done():
                    return False, f"service_timeout:{service_name}"
                res = fut.result()
                return bool(getattr(res, "success", False)), str(getattr(res, "message", ""))
            finally:
                try:
                    node.destroy_client(cli)
                except Exception:
                    pass
        except Exception as exc:  # noqa: BLE001
            return False, str(exc)

    def publish_grasp_detached(self) -> bool:
        """Broadcast `/cs625/carrying_state=False` & `/cs625/grasp_state_event` immediately after manual release."""
        with self._lock:
            self.grasp_event_carrying = False
            self.last_grasp_event_ts = time.time()
            self._ft_inferred_carrying = False
            self._ft_carry_hi = 0
            pub_evt = self._grasp_evt_pub
            pub_carry = self._carrying_pub
        if pub_evt is None and pub_carry is None:
            return False
        try:
            from std_msgs.msg import Bool as _RosBool
            from std_msgs.msg import String as _RosString

            for _ in range(2):
                if pub_evt is not None:
                    pub_evt.publish(_RosString(data="workpiece_detached"))
                    pub_evt.publish(_RosString(data="release_confirmed"))
                if pub_carry is not None:
                    pub_carry.publish(_RosBool(data=False))
            return True
        except Exception:  # noqa: BLE001
            return False

    def call_overhead_capture_bg(self, timeout_s: float = 1.5) -> tuple[bool, str]:
        """Call `/overhead_usb/capture_background` (std_srvs/Trigger) to lock clean empty-table bg."""
        return self._call_trigger_service("/overhead_usb/capture_background", timeout_s=timeout_s)

    def call_overhead_set_corridor_enabled(self, enabled: bool, timeout_s: float = 1.0) -> tuple[bool, str]:
        """Call `/overhead_usb/set_corridor_obstacle_enabled` (std_srvs/SetBool) if overhead node is online."""
        with self._lock:
            node = self._ros_node
        if node is None:
            return False, "ros_node_not_ready"
        try:
            from std_srvs.srv import SetBool as _SetBool

            cli = node.create_client(_SetBool, "/overhead_usb/set_corridor_obstacle_enabled")
            try:
                if not cli.wait_for_service(timeout_sec=min(0.4, timeout_s)):
                    return False, "service_unavailable:/overhead_usb/set_corridor_obstacle_enabled"
                req = _SetBool.Request()
                req.data = bool(enabled)
                fut = cli.call_async(req)
                deadline = time.monotonic() + timeout_s
                while not fut.done() and time.monotonic() < deadline:
                    time.sleep(0.02)
                if not fut.done():
                    return False, "service_timeout:/overhead_usb/set_corridor_obstacle_enabled"
                res = fut.result()
                return bool(getattr(res, "success", False)), str(getattr(res, "message", ""))
            finally:
                try:
                    node.destroy_client(cli)
                except Exception:
                    pass
        except Exception as exc:  # noqa: BLE001
            return False, str(exc)

    def emergency_stop_robot(self) -> dict[str, Any]:
        """Millisecond-level physical robot stop directly from the warm ROS 2 bridge node (<15 ms).

        1. Fires /cs625/executor/cancel (C++17 50 ms preempting zero-velocity hold);
        2. Directly dispatches a 50 ms zero-velocity hold trajectory to /arm_controller/follow_joint_trajectory
           so even trajectories launched outside the C++ executor stop dead in ~50 ms with zero rocking;
        3. Schedules a 150 ms residual-velocity check that falls back to Elite Dashboard `pause` if needed.
        """
        t0 = time.monotonic()
        actions: list[str] = []
        with self._lock:
            node = self._ros_node
            cancel_cli = self._cancel_cli
            jt_cli = self._jt_action_cli
            js_ok = self.has_joint_states and (time.time() - self.last_js_ts) < 2.0
            q_rad = [math.radians(v) for v in self.joints_deg]
            dq_rad = list(self.joint_velocities_rad_s)

        if cancel_cli is not None:
            try:
                from std_srvs.srv import Trigger as _Trig
                if cancel_cli.service_is_ready():
                    cancel_cli.call_async(_Trig.Request())
                    actions.append("cpp_executor_cancel")
            except Exception as exc:  # noqa: BLE001
                actions.append(f"cpp_cancel_err:{exc}")

        if jt_cli is not None and js_ok:
            try:
                from builtin_interfaces.msg import Duration as _Dur
                from control_msgs.action import FollowJointTrajectory as _FJT
                from trajectory_msgs.msg import JointTrajectoryPoint as _JTP

                if jt_cli.server_is_ready():
                    k_brake = 0.05  # 50 ms dead-stop preempt
                    goal = _FJT.Goal()
                    goal.trajectory.joint_names = list(JOINT_ORDER)
                    p0 = _JTP()
                    p0.positions = list(q_rad)
                    p0.velocities = [max(-0.8, min(0.8, float(v))) for v in dq_rad]
                    p0.accelerations = [0.0] * 6
                    p0.time_from_start = _Dur(sec=0, nanosec=0)
                    p1 = _JTP()
                    p1.positions = [
                        q_rad[i] + 0.5 * max(-0.8, min(0.8, float(dq_rad[i]))) * k_brake
                        for i in range(6)
                    ]
                    p1.velocities = [0.0] * 6
                    p1.accelerations = [0.0] * 6
                    p1.time_from_start = _Dur(sec=0, nanosec=int(k_brake * 1e9))
                    goal.trajectory.points = [p0, p1]
                    jt_cli.send_goal_async(goal)
                    actions.append("jt_50ms_preempt_stop")
            except Exception as exc:  # noqa: BLE001
                actions.append(f"jt_stop_err:{exc}")

        # 150 ms residual velocity fallback -> Elite Dashboard pause (port 29999)
        def _dashboard_fallback() -> None:
            time.sleep(0.15)
            with self._lock:
                still_moving = self.has_joint_states and max((abs(v) for v in self.joint_velocities_rad_s), default=0.0) > 0.02
            if still_moving:
                try:
                    import os
                    import socket
                    ip = os.environ.get("CS625_ROBOT_IP", "").strip()
                    if ip:
                        with socket.create_connection((ip, 29999), timeout=0.4) as s:
                            s.sendall(b"pause\n")
                except Exception:
                    pass

        if node is not None:
            threading.Thread(target=_dashboard_fallback, name="cs625-estop-fallback", daemon=True).start()

        return {
            "ok": True,
            "latency_ms": round((time.monotonic() - t0) * 1000.0, 2),
            "actions": actions or ["sim_or_offline_only"],
        }

    def update_carrying_from_raw_wrench(self, w: list[float] | tuple[float, ...]) -> bool | None:
        """Pure hysteresis detector on gravity-included KWR75 raw force norm (empty ~63 N vs loaded ~159 N)."""
        f_norm = math.sqrt(float(w[0]) ** 2 + float(w[1]) ** 2 + float(w[2]) ** 2)
        with self._lock:
            if f_norm > 115.0:
                self._ft_carry_hi += 1
                self._ft_carry_lo = 0
                if self._ft_carry_hi >= 5:
                    self._ft_inferred_carrying = True
            elif f_norm < 90.0:
                self._ft_carry_lo += 1
                self._ft_carry_hi = 0
                if self._ft_carry_lo >= 5:
                    self._ft_inferred_carrying = False
            return self._ft_inferred_carrying

    def inferred_carrying(self, now: float | None = None) -> bool | None:
        t_now = time.time() if now is None else float(now)
        with self._lock:
            ft_fresh = self.has_ft and (t_now - self.last_ft_ts) < FT_STALE_SEC
            if ft_fresh and self._ft_inferred_carrying is not None:
                return bool(self._ft_inferred_carrying)
            if self.grasp_event_carrying is not None and (t_now - self.last_grasp_event_ts) < 600.0:
                return bool(self.grasp_event_carrying)
            return None

    def get_wrist_jpeg(self) -> tuple[bytes, bool]:
        now = time.time()
        with self._lock:
            fresh = bool(self.camera_jpeg) and (now - self.last_color_ts) < 6.0
            return (self.camera_jpeg if fresh else self._offline_wrist_jpg), fresh

    def get_overhead_jpeg(self) -> tuple[bytes, bool]:
        now = time.time()
        with self._lock:
            if self.overhead_overlay_jpeg and (now - self.last_overhead_overlay_ts) < 3.0:
                return self.overhead_overlay_jpeg, True
            fresh = bool(self.overhead_jpeg) and (now - self.last_overhead_ts) < 3.0
            return (self.overhead_jpeg if fresh else self._offline_overhead_jpg), fresh

    def _decode_image_jpeg(self, msg, max_w: int = 2560) -> tuple[bytes | None, int, int]:
        h, w = int(msg.height), int(msg.width)
        if h <= 0 or w <= 0:
            return None, 0, 0
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        enc = (msg.encoding or "").lower()
        if enc in ("rgb8", "bgr8") and arr.size >= h * w * 3:
            img = arr[: h * w * 3].reshape((h, w, 3))
            if enc == "rgb8":
                img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        elif arr.size >= h * w:
            img = cv2.cvtColor(arr[: h * w].reshape((h, w)), cv2.COLOR_GRAY2BGR)
        else:
            return None, w, h
        if w > max_w:
            scale = float(max_w) / w
            img = cv2.resize(img, (max_w, max(1, int(h * scale))))
        ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
        return (buf.tobytes() if ok else None), w, h

    def _spin_loop(self) -> None:
        import rclpy
        from geometry_msgs.msg import WrenchStamped
        from rclpy.callback_groups import ReentrantCallbackGroup
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, CompressedImage, Image, JointState
        from std_msgs.msg import String as RosString

        inited_here = False
        try:
            if not rclpy.ok():
                rclpy.init()
                inited_here = True
            node = rclpy.create_node("cs625_hmi_ros_bridge")
            cb_group = ReentrantCallbackGroup()
            from std_srvs.srv import Trigger as _Trig
            from std_msgs.msg import Bool as _RosBool
            from rclpy.action import ActionClient as _AC
            from control_msgs.action import FollowJointTrajectory as _FJT
            with self._lock:
                self._ros_node = node
                self._cancel_cli = node.create_client(_Trig, "/cs625/executor/cancel", callback_group=cb_group)
                self._jt_action_cli = _AC(node, _FJT, "/arm_controller/follow_joint_trajectory", callback_group=cb_group)
                self._grasp_evt_pub = node.create_publisher(RosString, "/cs625/grasp_state_event", 10)
                self._carrying_pub = node.create_publisher(_RosBool, "/cs625/carrying_state", 10)

            def _on_js(msg: JointState) -> None:
                idx = {n: i for i, n in enumerate(msg.name)}
                q_rad = np.zeros(6, dtype=float)
                vel = [0.0] * 6
                eff = [0.0] * 6
                found = 0
                for k, jn in enumerate(JOINT_ORDER):
                    if jn in idx and idx[jn] < len(msg.position):
                        q_rad[k] = float(msg.position[idx[jn]])
                        found += 1
                    if jn in idx and idx[jn] < len(msg.velocity):
                        vel[k] = float(msg.velocity[idx[jn]])
                    if jn in idx and idx[jn] < len(msg.effort):
                        eff[k] = round(abs(float(msg.effort[idx[jn]])), 2)
                if found == 6:
                    with self._lock:
                        self.has_joint_states = True
                        self.last_js_ts = time.time()
                        self.joints_deg = [round(math.degrees(float(v)), 2) for v in q_rad]
                        self.joint_velocities_rad_s = vel
                        self.joint_efforts_nm = eff
                    if self._on_joints_cb is not None:
                        self._on_joints_cb(q_rad)

            def _on_wrench_comp(msg: WrenchStamped) -> None:
                w = [
                    round(float(msg.wrench.force.x), 3),
                    round(float(msg.wrench.force.y), 3),
                    round(float(msg.wrench.force.z), 3),
                    round(float(msg.wrench.torque.x), 3),
                    round(float(msg.wrench.torque.y), 3),
                    round(float(msg.wrench.torque.z), 3),
                ]
                now = time.time()
                with self._lock:
                    self.has_ft = True
                    self.last_ft_ts = now
                    self.last_ft_comp_ts = now
                    self.wrench_n_nm = w
                    self.ft_buf.append(w)

            def _on_wrench_raw(msg: WrenchStamped) -> None:
                w = [
                    round(float(msg.wrench.force.x), 3),
                    round(float(msg.wrench.force.y), 3),
                    round(float(msg.wrench.force.z), 3),
                    round(float(msg.wrench.torque.x), 3),
                    round(float(msg.wrench.torque.y), 3),
                    round(float(msg.wrench.torque.z), 3),
                ]
                self.update_carrying_from_raw_wrench(w)
                now = time.time()
                with self._lock:
                    self.has_ft = True
                    self.last_ft_ts = now
                    # Prefer compensated wrench if actively publishing; otherwise display raw wrench
                    if (now - self.last_ft_comp_ts) > 1.0:
                        self.wrench_n_nm = w
                        self.ft_buf.append(w)

            def _on_grasp_event(msg: RosString) -> None:
                ev = (msg.data or "").strip().lower()
                now = time.time()
                with self._lock:
                    if ("release" in ev) or ("detach" in ev) or ("carrying:false" in ev):
                        self.grasp_event_carrying = False
                        self.last_grasp_event_ts = now
                    elif ("grasp" in ev) or ("attach" in ev) or ("carrying:true" in ev):
                        self.grasp_event_carrying = True
                        self.last_grasp_event_ts = now

            def _on_overhead_alert(msg: RosString) -> None:
                try:
                    d = json.loads(msg.data)
                    if isinstance(d, dict):
                        with self._lock:
                            self.overhead_alert = d
                            self.last_overhead_alert_ts = time.time()
                except Exception:
                    pass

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
                        self.last_fc_ts = time.time()
                except Exception:
                    pass

            def _on_color(msg: Image) -> None:
                try:
                    jpg, w, h = self._decode_image_jpeg(msg, max_w=2560)
                    if jpg is None:
                        return
                    now = time.time()
                    with self._lock:
                        self.camera_jpeg = jpg
                        self.last_color_ts = now
                        self._cam_times.append(now)
                        self._cam_resolution = f"{w}×{h}"
                except Exception:
                    pass

            def _on_overhead(msg: Image) -> None:
                try:
                    # Skip raw re-encode when C++17 CompressedImage JPEG passthrough is actively feeding
                    if (time.time() - self.last_overhead_ts) < 0.5 and self.overhead_jpeg:
                        return
                    jpg, _, _ = self._decode_image_jpeg(msg, max_w=2560)
                    if jpg is None:
                        return
                    with self._lock:
                        self.overhead_jpeg = jpg
                        self.last_overhead_ts = time.time()
                except Exception:
                    pass

            def _on_overhead_overlay(msg: Image) -> None:
                try:
                    if (time.time() - self.last_overhead_overlay_ts) < 0.5 and self.overhead_overlay_jpeg:
                        return
                    jpg, _, _ = self._decode_image_jpeg(msg, max_w=2560)
                    if jpg is None:
                        return
                    with self._lock:
                        self.overhead_overlay_jpeg = jpg
                        self.last_overhead_overlay_ts = time.time()
                except Exception:
                    pass

            def _on_overhead_jpg(msg: CompressedImage) -> None:
                raw_b = bytes(msg.data)
                if len(raw_b) > 200:
                    with self._lock:
                        self.overhead_jpeg = raw_b
                        self.last_overhead_ts = time.time()

            def _on_overhead_overlay_jpg(msg: CompressedImage) -> None:
                raw_b = bytes(msg.data)
                if len(raw_b) > 200:
                    with self._lock:
                        self.overhead_overlay_jpeg = raw_b
                        self.last_overhead_overlay_ts = time.time()

            def _on_cam_info(msg: CameraInfo) -> None:
                if len(msg.k) >= 5:
                    with self._lock:
                        self._cam_fx_fy = f"{msg.k[0]:.1f} / {msg.k[4]:.1f}"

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
                        self.last_depth_ts = time.time()
                        self._cam_depth_valid_pct = pct
                        self._cam_depth_median_m = med
                except Exception:
                    pass

            node.create_subscription(JointState, "/joint_states", _on_js, qos_profile_sensor_data, callback_group=cb_group)
            node.create_subscription(WrenchStamped, "/ft_sensor/wrench_compensated", _on_wrench_comp, qos_profile_sensor_data, callback_group=cb_group)
            node.create_subscription(WrenchStamped, "/ft_sensor/wrench", _on_wrench_raw, qos_profile_sensor_data, callback_group=cb_group)
            node.create_subscription(RosString, "/cs625/grasp_state_event", _on_grasp_event, 10, callback_group=cb_group)
            node.create_subscription(RosString, "/ft_sensor/diagnostics", _on_diag, 10, callback_group=cb_group)
            node.create_subscription(RosString, "/force_control/state", _on_fc, 10, callback_group=cb_group)
            wrist_img_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
            node.create_subscription(Image, "/camera/color/image_raw", _on_color, wrist_img_qos, callback_group=cb_group)
            node.create_subscription(CameraInfo, "/camera/color/camera_info", _on_cam_info, 10, callback_group=cb_group)
            node.create_subscription(Image, "/camera/depth/image_raw", _on_depth, wrist_img_qos, callback_group=cb_group)
            node.create_subscription(Image, "/overhead_usb/image_raw", _on_overhead, qos_profile_sensor_data, callback_group=cb_group)
            node.create_subscription(Image, "/overhead_usb/image_overlay", _on_overhead_overlay, qos_profile_sensor_data, callback_group=cb_group)
            node.create_subscription(CompressedImage, "/overhead_usb/image_raw/compressed", _on_overhead_jpg, qos_profile_sensor_data, callback_group=cb_group)
            node.create_subscription(CompressedImage, "/overhead_usb/image_overlay/compressed", _on_overhead_overlay_jpg, qos_profile_sensor_data, callback_group=cb_group)
            node.create_subscription(RosString, "/overhead_usb/obstacle_alert", _on_overhead_alert, 10, callback_group=cb_group)

            # Real Elite CS625 safety_mode & robot_mode (latched TRANSIENT_LOCAL)
            try:
                from eli_common_interface.msg import RobotMode, SafetyMode

                latched_qos = QoSProfile(
                    depth=1,
                    reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                )

                def _on_safety(msg) -> None:
                    with self._lock:
                        self.safety_mode = int(getattr(msg, "mode", -1))
                        self.last_safety_ts = time.time()

                def _on_robot(msg) -> None:
                    with self._lock:
                        self.robot_mode = int(getattr(msg, "mode", -1))
                        self.last_robot_ts = time.time()

                node.create_subscription(SafetyMode, "/io_and_status_controller/safety_mode", _on_safety, latched_qos, callback_group=cb_group)
                node.create_subscription(RobotMode, "/io_and_status_controller/robot_mode", _on_robot, latched_qos, callback_group=cb_group)
            except Exception:
                pass

            executor = MultiThreadedExecutor(num_threads=4)
            executor.add_node(node)
            try:
                while not self._stop.is_set() and rclpy.ok():
                    executor.spin_once(timeout_sec=0.05)
            finally:
                executor.remove_node(node)
                executor.shutdown()
            with self._lock:
                self._ros_node = None
                self._cancel_cli = None
                self._jt_action_cli = None
                self._grasp_evt_pub = None
                self._carrying_pub = None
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
            js_fresh = self.has_joint_states and (now - self.last_js_ts) < TOPIC_STALE_SEC
            ft_fresh = self.has_ft and (now - self.last_ft_ts) < FT_STALE_SEC
            fc_fresh = self.force_state is not None and (now - self.last_fc_ts) < 5.0
            fc_retained = None
            if self.force_state is not None and (now - self.last_fc_ts) < 600.0:
                fc_retained = dict(self.force_state)
                if not fc_fresh:
                    fc_retained["protect_alive"] = False
                    fc_retained["rate_hz"] = 0.0
            color_fresh = self.last_color_ts > 0.0 and (now - self.last_color_ts) < 6.0
            depth_fresh = self.last_depth_ts > 0.0 and (now - self.last_depth_ts) < 6.0
            overhead_fresh = self.last_overhead_ts > 0.0 and (now - self.last_overhead_ts) < 3.0

            fps = 0.0
            if color_fresh and len(self._cam_times) >= 2:
                dt = self._cam_times[-1] - self._cam_times[0]
                if dt > 1e-3:
                    fps = round((len(self._cam_times) - 1) / dt, 1)

            camera_info = {
                "source_label": "真机 ROS 2 相机",
                "color_ok": color_fresh,
                "depth_ok": depth_fresh,
                "overhead_ok": overhead_fresh,
                "resolution": self._cam_resolution if color_fresh else "未连接",
                "fps": fps if color_fresh else 0.0,
                "depth_valid_pct": self._cam_depth_valid_pct if depth_fresh else None,
                "depth_median_m": self._cam_depth_median_m if depth_fresh else None,
                "fx_fy": self._cam_fx_fy if color_fresh else "—",
                "last_stamp": time.strftime("%H:%M:%S", time.localtime(self.last_color_ts)) if color_fresh else "无信号",
            }

            stats = None
            if ft_fresh and self.ft_buf:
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
                "safety_mode": self.safety_mode if js_fresh else None,
                "robot_mode": self.robot_mode if js_fresh else None,
                "joints_deg": list(self.joints_deg) if js_fresh else [0.0] * 6,
                "joint_efforts_nm": list(self.joint_efforts_nm) if js_fresh else [0.0] * 6,
                "wrench_n_nm": list(self.wrench_n_nm) if ft_fresh else [0.0] * 6,
                "ft_diag": dict(self.ft_diag) if ft_fresh else {"rate_hz": 0.0, "bad": 0, "resyncs": 0, "frames": 0},
                "ft_stats": stats,
                "force_state": fc_retained,
                "inferred_carrying": self.inferred_carrying(now),
                "overhead_alert": dict(self.overhead_alert) if (now - self.last_overhead_alert_ts) < 4.0 else {},
                "camera_info": camera_info,
            }
