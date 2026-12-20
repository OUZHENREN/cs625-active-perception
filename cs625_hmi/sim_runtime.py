"""Live MuJoCo 4.1 physics runtime, dedicated single-thread OSMesa HD streamer, and Studio manager.

Architecture:
  - Forces MUJOCO_GL=osmesa so headless offscreen rendering never hits WSL2/EGL context errors.
  - All HMI offscreen rendering runs EXCLUSIVELY inside one dedicated `_render_thread` owning
    its own private `mujoco.MjData(model)` and `mujoco.Renderer` instances (overview 960x600 HD,
    wrist & overhead 512x320 HD, JPEG Q=90, hiding debug collision boxes).
  - Physics/demo threads only copy lightweight `(qpos, mocap_pos, mocap_quat)` snapshots (<5 us),
    eliminating all cross-thread OpenGL crashes and keeping live video streaming smoothly at
    15-20 fps during the entire full-pipeline demo.
"""

from __future__ import annotations

import math
import os
import pathlib
import subprocess
import sys
import threading
import time
import urllib.request
from collections import deque
from typing import Any

os.environ["MUJOCO_GL"] = "osmesa"

import cv2
import mujoco
import numpy as np

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from sim_mujoco.cell_env import CS625MuJoCoCell
from sim_mujoco.digital_twin_monitor import MuJoCoDigitalTwin
from sim_mujoco.force_control_core import AdmittanceHandGuide
from sim_mujoco.ik_trajectory import solve_site_ik
from sim_mujoco.run_full_pipeline_demo import run_full_thesis_pipeline


def _map_state_to_8(state_str: str) -> str:
    m = {
        "FREE": "APPROACH",
        "ENTRY_GUIDE": "ENTRY",
        "WEDGE_SLIDE": "SLIDE",
        "BOTTOM_CONTACT": "BOTTOM",
        "Y_RELIEF": "RELAX",
        "STRAIGHTEN": "STRAIGHTEN",
        "SEATED": "DONE",
        "JAM_ABORT": "ABORT",
    }
    return m.get(state_str, state_str)


class MuJoCoSimRuntime:
    """Thread-safe live MuJoCo cell + dedicated HD OSMesa render worker + demo & Studio manager."""

    def __init__(self, *, studio_port: int = 8766) -> None:
        self.studio_port = studio_port
        self._lock = threading.RLock()
        self._cell: CS625MuJoCoCell | None = None

        # Dedicated single-thread render pipeline (zero cross-thread GL calls!)
        self._state_lock = threading.Lock()
        self._render_snap: tuple[np.ndarray, np.ndarray, np.ndarray] | None = None
        self._state_version: int = 0
        self._rendered_version: int = -1
        self._frames: dict[str, bytes] = {}
        self._frames_ready = threading.Event()
        self._render_stop = threading.Event()
        self._render_thread: threading.Thread | None = None
        self._render_fps: float = 0.0

        self._overview_cam = mujoco.MjvCamera()
        mujoco.mjv_defaultCamera(self._overview_cam)
        self._overview_cam.lookat[:] = [0.78, 0.32, 0.30]
        self._overview_cam.distance = 1.92
        self._overview_cam.azimuth = 140.0
        self._overview_cam.elevation = -23.0

        # Live runtime state mirrored to HMI telemetry
        self.active_phase: str = "IDLE"
        self.carrying_workpiece: bool = False
        self.obstacle_visible: bool = False
        self.gripper_span_mm: float = 240.0
        self.gripper_history: deque[tuple[float, float]] = deque(maxlen=240)
        self.ft_tared: bool = False
        self.ft_tare_offset = np.zeros(6, dtype=float)
        self.ft_baseline_on: bool = False
        self.ft_baseline = np.zeros(6, dtype=float)
        self.ft_stats_buf: deque[list[float]] = deque(maxlen=200)
        self.ft_frames: int = 0

        self.joints_deg: list[float] = [25.0, -105.0, -100.0, -65.0, 90.0, 25.0]
        self.joint_efforts_nm: list[float] = [0.0] * 6
        self.sum_delta_tau_nm: float = 0.0
        self.tcp_xyz_m: list[float] = [0.8761, 0.2502, 0.4656]
        self.pivot_xyz_m: list[float] = [0.8761, 0.2657, 0.1896]
        self.raw_wrench = np.array([0.0, 0.0, -57.85, 0.0, 0.0, 0.0], dtype=float)
        self.ext_wrench = np.zeros(6, dtype=float)

        self.force_state: dict[str, Any] = {
            "state": "APPROACH",
            "state_since": time.time(),
            "depth_mm": 0.0,
            "depth_target": 444.6,
            "theta_deg": 0.0,
            "theta_max_deg": 10.0,
            "off_x_mm": 0.0,
            "off_y_mm": 0.0,
            "rate_hz": 50.0,
            "latency_ms": 20.0,
            "protect_alive": True,
            "contact_class": "FREE",
        }

        self._demo_thread: threading.Thread | None = None
        self._demo_stop = threading.Event()
        self.demo_running: bool = False
        self.demo_last_result: dict[str, Any] | None = None
        self._hand_guide = AdmittanceHandGuide()

        # Standalone MuJoCo Studio Web subprocess manager
        self._studio_proc: subprocess.Popen | None = None
        self._studio_probe_ts: float = 0.0
        self._studio_probe_ok: bool = False
        self._event_cb = None

    def set_event_callback(self, cb) -> None:
        self._event_cb = cb

    def _emit(self, level: str, msg: str) -> None:
        if self._event_cb is not None:
            self._event_cb(level, msg)

    def _ensure_cell(self) -> CS625MuJoCoCell:
        with self._lock:
            if self._cell is None:
                self._cell = CS625MuJoCoCell(add_dynamic_obstacle=True)
                self._sync_telemetry_locked(self._cell)
                self._start_render_thread_locked(self._cell.model)
            return self._cell

    def _publish_render_snapshot(self, cell: CS625MuJoCoCell) -> None:
        qpos = cell.data.qpos.copy()
        mpos = cell.data.mocap_pos.copy() if cell.model.nmocap > 0 else np.zeros((0, 3))
        mquat = cell.data.mocap_quat.copy() if cell.model.nmocap > 0 else np.zeros((0, 4))
        with self._state_lock:
            self._render_snap = (qpos, mpos, mquat)
            self._state_version += 1

    def _start_render_thread_locked(self, model: mujoco.MjModel) -> None:
        if self._render_thread is not None and self._render_thread.is_alive():
            return
        self._render_stop.clear()

        def _render_loop() -> None:
            r_main = None
            r_cam = None
            try:
                rdata = mujoco.MjData(model)
                r_main = mujoco.Renderer(model, height=800, width=1280)
                r_cam = mujoco.Renderer(model, height=720, width=960)
                opt = mujoco.MjvOption()
                opt.geomgroup[:] = 0
                opt.geomgroup[0] = 1  # floor / tables / dynamic obstacles
                opt.geomgroup[2] = 1  # crisp visual STL meshes (hide debug collision hulls)
                last_t = time.monotonic()

                while not self._render_stop.is_set():
                    with self._state_lock:
                        ver = self._state_version
                        snap = self._render_snap
                    if snap is None or ver == self._rendered_version:
                        time.sleep(0.025)
                        continue

                    qpos, mpos, mquat = snap
                    rdata.qpos[:] = qpos
                    if model.nmocap > 0 and mpos.shape[0] == model.nmocap:
                        rdata.mocap_pos[:] = mpos
                        rdata.mocap_quat[:] = mquat
                    mujoco.mj_forward(model, rdata)

                    # 1. Crisp 1280x800 HD overview 3D scene (4K HiDPI friendly)
                    r_main.update_scene(rdata, camera=self._overview_cam, scene_option=opt)
                    rgb_ov = r_main.render()
                    ok_ov, b_ov = cv2.imencode(
                        ".jpg", cv2.cvtColor(rgb_ov, cv2.COLOR_RGB2BGR), [int(cv2.IMWRITE_JPEG_QUALITY), 92]
                    )

                    # 2. Crisp 640x400 wrist PS800-E1 camera
                    r_cam.update_scene(rdata, camera="wrist_rgbd", scene_option=opt)
                    rgb_w = r_cam.render()
                    ok_w, b_w = cv2.imencode(
                        ".jpg", cv2.cvtColor(rgb_w, cv2.COLOR_RGB2BGR), [int(cv2.IMWRITE_JPEG_QUALITY), 90]
                    )

                    # 3. Crisp 640x400 overhead USB camera
                    r_cam.update_scene(rdata, camera="overhead_usb", scene_option=opt)
                    rgb_o = r_cam.render()
                    ok_o, b_o = cv2.imencode(
                        ".jpg", cv2.cvtColor(rgb_o, cv2.COLOR_RGB2BGR), [int(cv2.IMWRITE_JPEG_QUALITY), 90]
                    )

                    new_frames = dict(self._frames)
                    if ok_ov:
                        new_frames["overview"] = b_ov.tobytes()
                    if ok_w:
                        new_frames["wrist"] = b_w.tobytes()
                    if ok_o:
                        new_frames["overhead"] = b_o.tobytes()
                    self._frames = new_frames
                    self._rendered_version = ver
                    self._frames_ready.set()

                    now = time.monotonic()
                    dt = now - last_t
                    if dt > 1e-3:
                        self._render_fps = round(min(30.0, 1.0 / dt), 1)
                    last_t = now
                    # Cap render loop to ~18 fps to keep CPU cool while staying silky smooth
                    time.sleep(0.03)
            except Exception as exc:  # noqa: BLE001
                self._emit("WARN", f"MuJoCo 离屏渲染线程异常: {exc}")
            finally:
                for rr in (r_main, r_cam):
                    if rr is not None:
                        try:
                            rr.close()
                        except Exception:
                            pass

        self._render_thread = threading.Thread(target=_render_loop, name="mujoco-osmesa-render", daemon=True)
        self._render_thread.start()

    def _sync_telemetry_locked(self, cell: CS625MuJoCoCell, info: dict[str, Any] | None = None) -> None:
        q = cell.get_arm_joints()
        self.joints_deg = [round(math.degrees(float(v)), 2) for v in q]

        act_tau = cell.data.qfrc_actuator[cell.arm_dof_idx]
        bias_tau = cell.data.qfrc_bias[cell.arm_dof_idx]
        total_tau = np.maximum(np.abs(act_tau), np.abs(bias_tau))
        self.joint_efforts_nm = [round(float(v), 2) for v in total_tau]

        # Generalized contact/constraint disturbance torque (0 N·m at free-space rest)
        contact_tau = np.abs(cell.data.qfrc_constraint[cell.arm_dof_idx])
        self.sum_delta_tau_nm = round(float(np.sum(contact_tau)), 2)

        tcp_p, _ = cell.get_tcp_pose()
        piv_p, _ = cell.get_pivot_pose()
        self.tcp_xyz_m = [round(float(v), 4) for v in tcp_p]
        self.pivot_xyz_m = [round(float(v), 4) for v in piv_p]

        q_fl = float(cell.data.qpos[cell.j_fl])
        q_fr = float(cell.data.qpos[cell.j_fr])
        self.gripper_span_mm = round(240.0 + (q_fl + q_fr) * 1000.0, 2)
        self.gripper_history.append((round(time.time(), 2), self.gripper_span_mm))

        raw = cell.read_kwr75_raw()
        self.raw_wrench = raw.copy()
        self.ft_frames += 1

        if info and "ext_wrench" in info:
            w = np.array(info["ext_wrench"], dtype=float)
        else:
            w = raw.copy()
            if self.ft_tared:
                w = w - self.ft_tare_offset
            if self.ft_baseline_on:
                w = w - self.ft_baseline
        self.ext_wrench = w
        self.ft_stats_buf.append([round(float(v), 3) for v in w])

        if info:
            if "phase" in info and info["phase"]:
                self.active_phase = str(info["phase"])
            if "carrying" in info:
                self.carrying_workpiece = bool(info["carrying"])
            if "obstacle_detected" in info:
                self.obstacle_visible = bool(info["obstacle_detected"])
            if "contact_state" in info:
                st8 = _map_state_to_8(str(info["contact_state"]))
                if st8 != self.force_state["state"]:
                    self.force_state["state"] = st8
                    self.force_state["state_since"] = time.time()
            if "contact_class" in info:
                self.force_state["contact_class"] = str(info["contact_class"])
            if "insert_depth_mm" in info:
                d_mm = float(info["insert_depth_mm"])
                self.force_state["depth_mm"] = round(d_mm, 1)
                self.force_state["theta_max_deg"] = round(max(1.5, 10.0 * (1.0 - min(1.0, d_mm / 444.6))), 2)
            if "tilt_deg" in info:
                self.force_state["theta_deg"] = round(abs(float(info["tilt_deg"])), 2)
            if "corr_xyz_mm" in info and len(info["corr_xyz_mm"]) >= 2:
                self.force_state["off_x_mm"] = round(float(info["corr_xyz_mm"][0]), 2)
                self.force_state["off_y_mm"] = round(float(info["corr_xyz_mm"][1]), 2)

        self._publish_render_snapshot(cell)

    def get_jpeg_frame(self, cam: str = "overview") -> bytes:
        self._ensure_cell()
        if not self._frames_ready.is_set():
            self._frames_ready.wait(timeout=3.0)
        return self._frames.get(cam, self._frames.get("overview", b""))

    def sync_from_ros_joints(self, q_rad: np.ndarray, span_mm: float = 240.0) -> None:
        """Mirror live ROS 2 joint angles into the MuJoCo digital twin renderer."""
        cell = self._ensure_cell()
        with self._lock:
            q_f = float(np.clip((span_mm - 240.0) / 2000.0, 0.0, 0.030))
            cell.data.qpos[cell.arm_qpos_idx] = q_rad
            cell.data.qpos[cell.j_fl] = q_f
            cell.data.qpos[cell.j_fr] = q_f
            mujoco.mj_forward(cell.model, cell.data)
            self._publish_render_snapshot(cell)

    def tare_ft(self) -> list[float]:
        cell = self._ensure_cell()
        with self._lock:
            self.ft_tare_offset = cell.read_kwr75_raw().copy()
            self.ft_tared = True
            self._sync_telemetry_locked(cell)
            return [round(float(v), 3) for v in self.ft_tare_offset]

    def set_baseline(self, enable: bool) -> None:
        with self._lock:
            if enable:
                self.ft_baseline = self.raw_wrench - (self.ft_tare_offset if self.ft_tared else 0.0)
            self.ft_baseline_on = enable

    def set_obstacle(self, visible: bool) -> bool:
        cell = self._ensure_cell()
        with self._lock:
            if self.demo_running:
                return False
            mid = cell.model.body("dynamic_obstacle").mocapid[0]
            cell.data.mocap_pos[mid] = np.array([0.95, 0.28, 0.25 if visible else -5.0])
            cell.step_physics(2)
            self.obstacle_visible = visible
            self._sync_telemetry_locked(cell)
            return True

    def command_gripper(self, target_span_mm: float) -> float:
        cell = self._ensure_cell()
        with self._lock:
            if self.demo_running:
                return self.gripper_span_mm
            span = cell.command_gripper_span_mm(target_span_mm, duration_s=0.35)
            self._sync_telemetry_locked(cell)
            return round(span, 2)

    def push_hand_guide_sim(self, fx: float, fy: float, fz: float) -> dict[str, Any]:
        """Apply simulated human hand push in MuJoCo unloaded admittance mode."""
        cell = self._ensure_cell()
        with self._lock:
            if self.demo_running or self.carrying_workpiece or not self.ft_tared:
                return {"ok": False, "error": "仅限空载且归零后测试导纳拖拽"}
            tcp_p, tcp_r = cell.get_tcp_pose()
            self._hand_guide.arm(tcp_p, tcp_r, tared=True, carrying_workpiece=False)
            q_cur = cell.get_arm_joints()
            w_push = np.array([fx, fy, fz, 0.0, 0.0, 0.0], dtype=float)
            clamped_any = False
            t0 = time.monotonic()
            for k in range(25):
                now = t0 + k * 0.02
                self._hand_guide.heartbeat(now)
                out = self._hand_guide.step(w_push, cell.get_ft_site_rot(), now, 0.02)
                clamped_any = clamped_any or out.clamped_by_wall
                ik = solve_site_ik(cell.model, out.target_tcp_pos, out.target_tcp_rot, q_init=q_cur, max_iter=25)
                if ik.success:
                    cell.data.ctrl[cell.arm_act_idx] = ik.q
                    cell.step_physics(10)
                    q_cur = ik.q
            self._sync_telemetry_locked(cell, {"phase": "hand_guide", "ext_wrench": w_push.tolist()})
            return {"ok": True, "tcp_xyz_m": self.tcp_xyz_m, "virtual_wall_clamped": clamped_any}

    def start_full_demo(self, *, speed_rad_s: float = 0.50, inject_obstacle: bool = True) -> bool:
        with self._lock:
            if self.demo_running:
                return False
            self.demo_running = True
            self._demo_stop.clear()
            self.demo_last_result = None
            self.force_state.update({"state": "APPROACH", "depth_mm": 0.0, "theta_deg": 0.0, "state_since": time.time()})

        def _worker() -> None:
            cell = self._ensure_cell()
            self._emit("INFO", f"开始 MuJoCo 端到端可视化仿真演示（转运速度 {speed_rad_s:.2f} rad/s，动态障碍={inject_obstacle}）")

            def _on_step(c: CS625MuJoCoCell, info: dict[str, Any]) -> None:
                with self._lock:
                    self._sync_telemetry_locked(c, info)
                time.sleep(0.018)  # smooth visual pacing (~55 steps/s -> 18 fps live video)

            try:
                res = run_full_thesis_pipeline(
                    inject_obstacle=inject_obstacle,
                    inject_slot_perturbation=True,
                    transit_speed_rad_s=speed_rad_s,
                    existing_cell=cell,
                    on_step=_on_step,
                    stop_event=self._demo_stop,
                    save_report=True,
                )
                with self._lock:
                    self.demo_last_result = res
                    self.active_phase = "DONE" if res.get("passed") else "IDLE"
                    self._sync_telemetry_locked(cell)
                if res.get("passed"):
                    self._emit(
                        "INFO",
                        f"仿真全流程完成：周期 {res['total_sim_cycle_s']} s | NBV {res['nbv']['pos_err_mm']} mm / {res['nbv']['yaw_err_deg']}° | 深度 {res['insert_depth_mm']} mm | 峰值 Fz {res['insert_peak_fz_n']} N",
                    )
                else:
                    self._emit("WARN", f"仿真演示中止或未达标: {res.get('reason', res.get('insert_state'))}")
            except Exception as exc:  # noqa: BLE001
                self._emit("ALARM", f"仿真演示异常: {exc}")
            finally:
                with self._lock:
                    self.demo_running = False

        self._demo_thread = threading.Thread(target=_worker, name="mujoco-demo-worker", daemon=True)
        self._demo_thread.start()
        return True

    def stop_full_demo(self) -> None:
        self._demo_stop.set()

    def preview_trajectory(self, target_joints_deg: list[float], max_speed_rad_s: float) -> dict[str, Any]:
        twin = MuJoCoDigitalTwin()
        try:
            q0 = np.radians(self.joints_deg)
            q1 = np.radians(target_joints_deg)
            prev = twin.preview_trajectory(q0, q1, max_speed_rad_s=max_speed_rad_s)
            snap = twin.sync_state(q1, gripper_span_mm=self.gripper_span_mm)
            return {"preview": prev, "snapshot": snap.__dict__}
        finally:
            twin.close()

    def ft_statistics(self) -> dict[str, Any]:
        with self._lock:
            if not self.ft_stats_buf:
                z = [0.0] * 6
                return {"min": z, "max": z, "mean": z, "std": z, "frames": self.ft_frames}
            arr = np.asarray(self.ft_stats_buf, dtype=float)
            return {
                "min": [round(float(v), 2) for v in arr.min(axis=0)],
                "max": [round(float(v), 2) for v in arr.max(axis=0)],
                "mean": [round(float(v), 2) for v in arr.mean(axis=0)],
                "std": [round(float(v), 3) for v in arr.std(axis=0)],
                "frames": self.ft_frames,
            }

    # --- Standalone MuJoCo Studio Web (:8766) process management ---
    def _probe_studio_http(self) -> bool:
        try:
            r = urllib.request.urlopen(f"http://127.0.0.1:{self.studio_port}/", timeout=0.35)
            return r.status == 200
        except Exception:
            return False

    def is_studio_running(self) -> bool:
        now = time.monotonic()
        if (now - self._studio_probe_ts) < 2.0:
            if self._studio_proc is not None and self._studio_proc.poll() is not None:
                self._studio_probe_ok = False
            return self._studio_probe_ok
        self._studio_probe_ts = now
        self._studio_probe_ok = self._probe_studio_http()
        return self._studio_probe_ok

    def start_studio(self, use_ros2: bool = False) -> dict[str, Any]:
        if self._probe_studio_http():
            self._studio_probe_ok = True
            self._studio_probe_ts = time.monotonic()
            return {"ok": True, "running": True, "url": f"http://127.0.0.1:{self.studio_port}/"}
        cmd = [sys.executable, str(REPO_ROOT / "sim_mujoco" / "digital_twin_monitor.py"), "--port", str(self.studio_port)]
        if use_ros2:
            cmd.append("--ros2")
        self._studio_proc = subprocess.Popen(cmd, cwd=str(REPO_ROOT), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        for _ in range(32):
            time.sleep(0.25)
            if self._probe_studio_http():
                self._studio_probe_ok = True
                self._studio_probe_ts = time.monotonic()
                self._emit("INFO", f"独立 MuJoCo Studio 3D 窗口已就绪: http://127.0.0.1:{self.studio_port}/")
                return {"ok": True, "running": True, "url": f"http://127.0.0.1:{self.studio_port}/"}
            if self._studio_proc.poll() is not None:
                self._studio_probe_ok = False
                return {"ok": False, "running": False, "error": "MuJoCo Studio 进程提前退出"}
        self._studio_probe_ok = False
        return {"ok": False, "running": False, "error": "MuJoCo Studio 启动超时"}

    def stop_studio(self) -> dict[str, Any]:
        if self._studio_proc is not None and self._studio_proc.poll() is None:
            self._studio_proc.terminate()
            try:
                self._studio_proc.wait(timeout=3)
            except Exception:
                self._studio_proc.kill()
        self._studio_proc = None
        self._studio_probe_ok = False
        self._studio_probe_ts = time.monotonic()
        return {"ok": True, "running": False}

    def close(self) -> None:
        self.stop_full_demo()
        self.stop_studio()
        self._render_stop.set()
        if self._render_thread is not None and self._render_thread.is_alive():
            self._render_thread.join(timeout=2.0)
        with self._lock:
            if self._cell is not None:
                self._cell.close()
                self._cell = None
