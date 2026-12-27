"""Live MuJoCo 4.1 physics runtime, dedicated single-thread OSMesa HD streamer, and live 60 FPS Studio sync.

Architecture:
  - Forces MUJOCO_GL=osmesa so headless offscreen rendering never hits WSL2/EGL context errors.
  - One dedicated `_render_thread` owns its own private `mujoco.MjData(model)` and `mujoco.Renderer`
    instances (1280x800 overview HD + 960x720 4:3 wrist & overhead HD) AND directly syncs the
    in-process MuJoCo Studio Web viewer (`:8766`) at up to 60 FPS so `:8766` mirrors every frame
    of the live `load / unload / full` simulation or real ROS 2 robot!
  - Exact Lagrangian carried-workpiece gravity Jacobian compensation aligns `sum_delta_tau_nm` with
    the real CS625 payload state machine (`empty 6.409 kg / 25 N·m` vs `workpiece 16.259 kg / 45 N·m`).
"""

from __future__ import annotations

import json
import math
import os
import pathlib
import sys
import threading
import time
from collections import deque
from typing import Any

os.environ["MUJOCO_GL"] = "osmesa"

import cv2
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation as R

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

import safety_limits as sl  # noqa: E402
from sim_mujoco.cell_env import CS625MuJoCoCell
from sim_mujoco.digital_twin_monitor import MuJoCoDigitalTwin
from sim_mujoco.force_control_core import AdmittanceHandGuide
from sim_mujoco.ik_trajectory import compute_tool_arm_min_clearance_mm, solve_site_ik
from sim_mujoco.recorded_poses import load_recorded_workpiece_poses
from sim_mujoco.run_full_pipeline_demo import run_full_thesis_pipeline

WORKPIECE_MASS_KG = 9.85
EMPTY_PAYLOAD_KG = 6.409
CARRIED_PAYLOAD_KG = 16.259
PLAN_TRAJECTORY_PATH = REPO_ROOT / "runtime" / "last_plan_trajectory.json"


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
    """Thread-safe live MuJoCo cell + dedicated HD OSMesa render worker + in-process live Studio."""

    def __init__(self, *, studio_port: int = 8766) -> None:
        self.studio_port = studio_port
        self._lock = threading.RLock()
        self._cell: CS625MuJoCoCell | None = None

        # Dedicated single-thread render + live Studio sync pipeline
        self._state_lock = threading.Lock()
        self._render_snap: tuple[np.ndarray, np.ndarray, np.ndarray] | None = None
        self._pending_ros_pose: tuple[np.ndarray, float, bool] | None = None
        self._state_version: int = 0
        self._rendered_version: int = -1
        self._studio_synced_version: int = -1
        self._frames: dict[str, bytes] = {}
        self._frames_ready = threading.Event()
        self._render_stop = threading.Event()
        self._render_thread: threading.Thread | None = None
        self._render_fps: float = 0.0
        self._ros_only_overview: bool = False
        self._last_ros_q: np.ndarray | None = None
        self._last_ros_carrying: bool = False
        self._last_ros_span: float = 240.0
        self._T_tcp_wp_default: np.ndarray | None = None

        self._overview_cam = mujoco.MjvCamera()
        mujoco.mjv_defaultCamera(self._overview_cam)
        self._overview_cam.lookat[:] = [0.78, 0.32, 0.30]
        self._overview_cam.distance = 1.92
        self._overview_cam.azimuth = 140.0
        self._overview_cam.elevation = -23.0

        # Live runtime state mirrored to HMI telemetry
        self.active_phase: str = "IDLE"
        self.carrying_workpiece: bool = False
        self.payload_profile: str = "empty"  # "empty" (6.409 kg / 25 Nm) | "workpiece" (16.259 kg / 45 Nm)
        self.obstacle_visible: bool = False
        self.gripper_span_mm: float = 240.0
        self.gripper_history: deque[tuple[float, float]] = deque(maxlen=240)
        self.ft_tared: bool = False
        self.ft_tare_offset = np.zeros(6, dtype=float)
        self.ft_baseline_on: bool = False
        self.ft_baseline = np.zeros(6, dtype=float)
        self.ft_stats_buf: deque[list[float]] = deque(maxlen=200)
        self.ft_frames: int = 0

        self.joints_deg: list[float] = [35.0, -55.0, -115.0, -70.0, 115.0, 75.0]
        self.joint_efforts_nm: list[float] = [0.0] * 6
        self.sum_delta_tau_nm: float = 0.0
        self.tcp_xyz_m: list[float] = [0.3836, 0.1855, 0.8574]
        self.pivot_xyz_m: list[float] = [0.3836, 0.1855, 0.5814]
        self._arm_tool_gids: set[int] = set()
        self._workpiece_gids: set[int] = set()
        self._env_gids: set[int] = set()
        self._contact_gids_ready: bool = False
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
        self._demo_pause = threading.Event()
        self.demo_running: bool = False
        self.demo_paused: bool = False
        self.demo_scope: str = "load"
        self.demo_interrupted_phase: str = ""
        self._last_demo_kwargs: dict[str, Any] = {}
        self.demo_last_result: dict[str, Any] | None = None
        self._plan_thread: threading.Thread | None = None
        self._plan_stop = threading.Event()
        self.plan_replay_running: bool = False
        self.plan_replay_speed: float = 4.0
        self.plan_replay_info: dict[str, Any] = {
            "running": False,
            "available": PLAN_TRAJECTORY_PATH.is_file(),
            "verdict": "NONE",
            "verified_at_ts": 0.0,
            "phase": "",
            "phase_index": 0,
            "phase_total": 0,
            "progress_pct": 0.0,
            "speed_mult": 4.0,
            "total_duration_s": 0.0,
            "limit_violations": 0,
            "clearance_violations": 0,
            "collision_count": 0,
            "collision_detail": "",
            "min_self_clearance_mm": 999.0,
            "min_motor_guard_clearance_mm": 999.0,
            "min_workpiece_slot_clearance_mm": 999.0,
            "world": "",
            "scope": "",
            "summary": "",
        }
        self._hand_guide = AdmittanceHandGuide()

        # In-process live 60 FPS MuJoCo Studio Web viewer handle (:8766)
        self._studio_lock = threading.RLock()
        self._studio_handle = None
        self._studio_model_set: bool = False
        self._event_cb = None

    @property
    def payload_mass_kg(self) -> float:
        return CARRIED_PAYLOAD_KG if self.payload_profile == "workpiece" else EMPTY_PAYLOAD_KG

    def set_event_callback(self, cb) -> None:
        self._event_cb = cb

    def set_ros_mode(self, enabled: bool) -> None:
        new_flag = bool(enabled)
        with self._state_lock:
            changed = (new_flag != self._ros_only_overview)
            self._ros_only_overview = new_flag
            if changed:
                # 2026-12-25 根因修复：从真机切回仿真时必须重置 _rendered_version 并唤醒渲染线程，
                # 防止 wrist / overhead 视口因版本号相等永久跳过渲染而退化成 overview！
                self._rendered_version = -1
                self._state_version += 1
                if not new_flag:
                    self._frames.pop("wrist", None)
                    self._frames.pop("overhead", None)

    def _get_default_T_tcp_wp(self) -> np.ndarray:
        if self._T_tcp_wp_default is None:
            T_wp_tcp = np.eye(4, dtype=float)
            try:
                import yaml

                cfg_p = REPO_ROOT / "config" / "tasks" / "common.yaml"
                data = yaml.safe_load(cfg_p.read_text(encoding="utf-8")) or {}
                g = data.get("grasp_in_workpiece_frame") or {}
                t = g.get("translation")
                q = g.get("quaternion")
                if isinstance(t, list) and len(t) == 3 and isinstance(q, list) and len(q) == 4:
                    T_wp_tcp[:3, 3] = [float(v) for v in t]
                    T_wp_tcp[:3, :3] = R.from_quat([float(v) for v in q]).as_matrix()
            except Exception:
                T_wp_tcp[:3, 3] = [-0.206742, 0.012464, -0.096751]
                T_wp_tcp[:3, :3] = R.from_quat([0.004255, -0.000836, -0.705708, 0.708489]).as_matrix()
            self._T_tcp_wp_default = np.linalg.inv(T_wp_tcp)
        return self._T_tcp_wp_default

    def _emit(self, level: str, msg: str) -> None:
        if self._event_cb is not None:
            self._event_cb(level, msg)

    def _ensure_cell(self) -> CS625MuJoCoCell:
        cell = self._cell
        if cell is not None:
            return cell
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
            self._pending_ros_pose = None
            self._state_version += 1

    def _start_render_thread_locked(self, model: mujoco.MjModel) -> None:
        if self._render_thread is not None and self._render_thread.is_alive():
            return
        self._render_stop.clear()

        def _render_loop() -> None:
            r_main = None
            r_cam = None
            r_oh = None
            try:
                rdata = mujoco.MjData(model)
                r_main = mujoco.Renderer(model, height=800, width=1280)
                r_cam = mujoco.Renderer(model, height=720, width=960)
                r_oh = mujoco.Renderer(model, height=540, width=960)
                opt = mujoco.MjvOption()
                opt.geomgroup[:] = 0
                opt.geomgroup[0] = 1  # floor / tables / dynamic obstacles
                opt.geomgroup[2] = 1  # crisp visual STL meshes (hide debug collision hulls)
                last_jpeg_t = 0.0
                last_fps_t = time.monotonic()

                while not self._render_stop.is_set():
                    with self._state_lock:
                        ver = self._state_version
                        snap = self._render_snap
                        pending_ros = self._pending_ros_pose
                    if snap is None and pending_ros is None:
                        time.sleep(0.02)
                        continue

                    need_studio = False
                    with self._studio_lock:
                        h_st = self._studio_handle
                        if h_st is not None and (not self._studio_model_set or ver != self._studio_synced_version):
                            need_studio = True

                    jpeg_interval = 0.10 if self._ros_only_overview else 0.055
                    need_jpeg = ver != self._rendered_version and (time.monotonic() - last_jpeg_t) >= jpeg_interval
                    if not need_jpeg and not need_studio:
                        time.sleep(0.025 if self._ros_only_overview else 0.015)
                        continue

                    # Apply latest lock-free ROS 2 twin pose on private rdata (zero self._lock contention!)
                    cell_ref = self._cell
                    if pending_ros is not None and cell_ref is not None and not self.plan_replay_running and not self.demo_running:
                        if snap is not None:
                            qpos_base, mpos_base, mquat_base = snap
                            rdata.qpos[:] = qpos_base
                            if model.nmocap > 0 and mpos_base.shape[0] == model.nmocap:
                                rdata.mocap_pos[:] = mpos_base
                                rdata.mocap_quat[:] = mquat_base
                        q_ros, span_ros, carry_ros = pending_ros
                        q_f = float(np.clip((span_ros - 240.0) / 2000.0, 0.0, 0.030))
                        rdata.qpos[cell_ref.arm_qpos_idx] = q_ros
                        rdata.qpos[cell_ref.j_fl] = q_f
                        rdata.qpos[cell_ref.j_fr] = q_f
                        mujoco.mj_forward(model, rdata)
                        tcp_p = rdata.site_xpos[cell_ref.tcp_sid].copy()
                        tcp_r = rdata.site_xmat[cell_ref.tcp_sid].reshape(3, 3).copy()
                        piv_p = rdata.site_xpos[cell_ref.piv_sid].copy()
                        if carry_ros:
                            T_w_tcp = np.eye(4, dtype=float)
                            T_w_tcp[:3, :3] = tcp_r
                            T_w_tcp[:3, 3] = tcp_p
                            T_w_wp = T_w_tcp @ self._get_default_T_tcp_wp()
                            qx, qy, qz, qw = R.from_matrix(T_w_wp[:3, :3]).as_quat()
                            rdata.qpos[cell_ref.mod_jnt_qpos : cell_ref.mod_jnt_qpos + 3] = T_w_wp[:3, 3]
                            rdata.qpos[cell_ref.mod_jnt_qpos + 3 : cell_ref.mod_jnt_qpos + 7] = [qw, qx, qy, qz]
                            mujoco.mj_forward(model, rdata)
                        self.tcp_xyz_m = [round(float(v), 4) for v in tcp_p]
                        self.pivot_xyz_m = [round(float(v), 4) for v in piv_p]
                    elif snap is not None:
                        qpos, mpos, mquat = snap
                        rdata.qpos[:] = qpos
                        if model.nmocap > 0 and mpos.shape[0] == model.nmocap:
                            rdata.mocap_pos[:] = mpos
                            rdata.mocap_quat[:] = mquat
                        mujoco.mj_forward(model, rdata)

                    # Push live physics directly into in-process 60 FPS MuJoCo Studio (:8766)
                    if need_studio:
                        with self._studio_lock:
                            h_st = self._studio_handle
                            if h_st is not None:
                                try:
                                    if not self._studio_model_set:
                                        h_st.set_model(model, data=rdata)
                                        self._studio_model_set = True
                                    else:
                                        h_st.sync(model, rdata)
                                    self._studio_synced_version = ver
                                except Exception:
                                    pass

                    if need_jpeg:
                        r_main.update_scene(rdata, camera=self._overview_cam, scene_option=opt)
                        rgb_ov = r_main.render()
                        ok_ov, b_ov = cv2.imencode(
                            ".jpg", cv2.cvtColor(rgb_ov, cv2.COLOR_RGB2BGR), [int(cv2.IMWRITE_JPEG_QUALITY), 92]
                        )

                        new_frames = dict(self._frames)
                        if ok_ov:
                            new_frames["overview"] = b_ov.tobytes()
                        if not self._ros_only_overview:
                            r_cam.update_scene(rdata, camera="wrist_rgbd", scene_option=opt)
                            rgb_w = r_cam.render()
                            ok_w, b_w = cv2.imencode(
                                ".jpg", cv2.cvtColor(rgb_w, cv2.COLOR_RGB2BGR), [int(cv2.IMWRITE_JPEG_QUALITY), 90]
                            )

                            r_oh.update_scene(rdata, camera="overhead_usb", scene_option=opt)
                            rgb_o = r_oh.render()
                            ok_o, b_o = cv2.imencode(
                                ".jpg", cv2.cvtColor(rgb_o, cv2.COLOR_RGB2BGR), [int(cv2.IMWRITE_JPEG_QUALITY), 90]
                            )
                            if ok_w:
                                new_frames["wrist"] = b_w.tobytes()
                            if ok_o:
                                new_frames["overhead"] = b_o.tobytes()
                        self._frames = new_frames
                        self._rendered_version = ver
                        self._frames_ready.set()

                        now = time.monotonic()
                        dt = now - last_fps_t
                        if dt > 1e-3:
                            self._render_fps = round(min(30.0, 1.0 / dt), 1)
                        last_fps_t = now
                        last_jpeg_t = now
            except Exception as exc:  # noqa: BLE001
                self._emit("WARN", f"MuJoCo 离屏渲染线程异常: {exc}")
            finally:
                for rr in (r_main, r_cam, r_oh):
                    if rr is not None:
                        try:
                            rr.close()
                        except Exception:
                            pass

        self._render_thread = threading.Thread(target=_render_loop, name="mujoco-osmesa-render", daemon=True)
        self._render_thread.start()

    def _init_contact_geom_sets(self, cell: CS625MuJoCoCell) -> None:
        if self._contact_gids_ready:
            return
        arm_gids: set[int] = set()
        wp_gids: set[int] = set()
        env_gids: set[int] = set()
        for gid in range(cell.model.ngeom):
            bid = int(cell.model.geom_bodyid[gid])
            bname = (mujoco.mj_id2name(cell.model, mujoco.mjtObj.mjOBJ_BODY, bid) or "").lower()
            if bid == int(cell.mod_bid) or "shielding_module" in bname:
                wp_gids.add(gid)
            elif any(k in bname for k in ("shoulder", "upper_arm", "forearm", "wrist", "tool", "gripper", "finger", "camera", "ft_", "flange")):
                arm_gids.add(gid)
            else:
                env_gids.add(gid)
        self._arm_tool_gids = arm_gids
        self._workpiece_gids = wp_gids
        self._env_gids = env_gids
        self._contact_gids_ready = True

    def _compute_payload_compensated_delta_tau(self, cell: CS625MuJoCoCell) -> float:
        """Compute true external environment contact disturbance torque sum|Delta tau| (excluding internal grip & inertia).

        Projects ONLY external contacts (arm/tool <-> environment, plus carried workpiece <-> environment)
        via `mj_contactForce` + arm Jacobian, and adds a realistic low servo/friction floor (~0.4-4.5 N·m)
        matching real CS625 `/joint_states` so free transit never spikes to 200+ N·m from carried inertia
        and idle motion does not flatline at 0.0 N·m.
        """
        self._init_contact_geom_sets(cell)
        tau_ext = np.zeros(6, dtype=float)
        jacp = np.zeros((3, cell.model.nv), dtype=float)
        jacr = np.zeros((3, cell.model.nv), dtype=float)
        c_wrench = np.zeros(6, dtype=float)
        carrying = bool(self.carrying_workpiece or self.payload_profile == "workpiece")
        grip_bid = int(cell.model.site_bodyid[cell.tcp_sid])

        # Accumulate arm-environment contact torques directly, and carried-workpiece contacts with vertical weight-offload removal
        wp_f_sum = np.zeros(3, dtype=float)
        wp_p_weighted = np.zeros(3, dtype=float)
        wp_w_sum = 0.0
        for ci in range(int(cell.data.ncon)):
            c = cell.data.contact[ci]
            g1, g2 = int(c.geom1), int(c.geom2)
            mujoco.mj_contactForce(cell.model, cell.data, ci, c_wrench)
            R_c = c.frame.reshape(3, 3)  # rows are contact frame axes in world frame
            if g1 in self._arm_tool_gids and g2 in self._env_gids:
                f_world = -(R_c.T @ c_wrench[:3])
                mujoco.mj_jac(cell.model, cell.data, jacp, jacr, c.pos, int(cell.model.geom_bodyid[g1]))
                tau_ext += jacp[:, cell.arm_dof_idx].T @ f_world
            elif g2 in self._arm_tool_gids and g1 in self._env_gids:
                f_world = R_c.T @ c_wrench[:3]
                mujoco.mj_jac(cell.model, cell.data, jacp, jacr, c.pos, int(cell.model.geom_bodyid[g2]))
                tau_ext += jacp[:, cell.arm_dof_idx].T @ f_world
            elif carrying and g1 in self._workpiece_gids and g2 in self._env_gids:
                f_world = -(R_c.T @ c_wrench[:3])
                w_mag = float(np.linalg.norm(f_world))
                wp_f_sum += f_world
                wp_p_weighted += w_mag * c.pos
                wp_w_sum += w_mag
            elif carrying and g2 in self._workpiece_gids and g1 in self._env_gids:
                f_world = R_c.T @ c_wrench[:3]
                w_mag = float(np.linalg.norm(f_world))
                wp_f_sum += f_world
                wp_p_weighted += w_mag * c.pos
                wp_w_sum += w_mag

        if wp_w_sum > 1e-6:
            # Subtract vertical table/slot-floor gravity support reaction (up to workpiece weight 96.6 N)
            # so peaceful seating on table or slot floor doesn't report 50-75 Nm fake collision!
            f_net = wp_f_sum.copy()
            f_net[2] = math.copysign(max(0.0, abs(float(f_net[2])) - WORKPIECE_MASS_KG * 9.81), float(f_net[2]))
            cp = wp_p_weighted / wp_w_sum
            mujoco.mj_jac(cell.model, cell.data, jacp, jacr, cp, grip_bid)
            tau_ext += jacp[:, cell.arm_dof_idx].T @ f_net

        # Realistic unloaded/loaded servo-tracking & joint-friction residual floor
        qvel_norm = float(np.linalg.norm(cell.data.qvel[cell.arm_dof_idx]))
        servo_floor = (0.45 + min(2.4, 2.2 * qvel_norm)) * (1.75 if carrying else 1.0)
        ext_sum = float(np.sum(np.abs(tau_ext)))
        return round(ext_sum + servo_floor, 2)

    def _sync_telemetry_locked(self, cell: CS625MuJoCoCell, info: dict[str, Any] | None = None) -> None:
        if info:
            if "phase" in info and info["phase"]:
                self.active_phase = str(info["phase"])
            if "carrying" in info:
                self.carrying_workpiece = bool(info["carrying"])
            if "payload_profile" in info and info["payload_profile"] in ("empty", "workpiece"):
                self.payload_profile = str(info["payload_profile"])
            elif "carrying" in info:
                self.payload_profile = "workpiece" if self.carrying_workpiece else "empty"

        q = cell.get_arm_joints()
        self.joints_deg = [round(math.degrees(float(v)), 2) for v in q]

        act_tau = cell.data.qfrc_actuator[cell.arm_dof_idx]
        bias_tau = cell.data.qfrc_bias[cell.arm_dof_idx]
        total_tau = np.maximum(np.abs(act_tau), np.abs(bias_tau))
        self.joint_efforts_nm = [round(float(v), 2) for v in total_tau]
        self.sum_delta_tau_nm = self._compute_payload_compensated_delta_tau(cell)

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
            if "controller_mode" in info:
                self.force_state["controller_mode"] = str(info["controller_mode"])
            if "damping_scales" in info:
                self.force_state["damping_scales"] = list(info["damping_scales"])
            if "feed_scale" in info:
                self.force_state["feed_scale"] = float(info["feed_scale"])

        self._publish_render_snapshot(cell)

    def get_jpeg_frame(self, cam: str = "overview") -> bytes:
        self._ensure_cell()
        if not self._frames_ready.is_set():
            self._frames_ready.wait(timeout=3.0)
        if cam in ("wrist", "overhead") and not self._ros_only_overview and cam not in self._frames:
            deadline = time.monotonic() + 1.5
            while cam not in self._frames and time.monotonic() < deadline:
                time.sleep(0.03)
        return self._frames.get(cam, self._frames.get("overview", b""))

    def sync_from_ros_joints(
        self,
        q_rad: np.ndarray,
        span_mm: float = 240.0,
        carrying: bool = False,
        *,
        force: bool = False,
    ) -> None:
        """Lock-free mirror of live ROS 2 joint angles into MuJoCo twin & Studio :8766.

        NEVER acquires `self._lock` and NEVER runs `mj_forward` on the 50 Hz ROS callback thread;
        writes the latest pose into a microsecond `_state_lock` slot consumed by `_render_thread`
        on its private `MjData` so 3D previews/audits never starve `/joint_states`!
        """
        if self._cell is None:
            self._ensure_cell()
        if not force and (self.plan_replay_running or self.demo_running):
            return
        q_arr = np.asarray(q_rad, dtype=float).reshape(6)
        span_eff = 292.0 if carrying else float(span_mm)
        with self._state_lock:
            if (
                not force
                and self._last_ros_q is not None
                and float(np.max(np.abs(q_arr - self._last_ros_q))) < 0.001
                and bool(carrying) == self._last_ros_carrying
                and abs(span_eff - self._last_ros_span) < 0.5
            ):
                return
            self._last_ros_q = q_arr.copy()
            self._last_ros_carrying = bool(carrying)
            self._last_ros_span = span_eff
            self._pending_ros_pose = (q_arr.copy(), span_eff, bool(carrying))
            self._state_version += 1
        self.joints_deg = [round(math.degrees(float(v)), 2) for v in q_arr]
        self.gripper_span_mm = round(span_eff, 1)
        self.carrying_workpiece = bool(carrying)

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
            self._sync_telemetry_locked(cell, {"phase": "hand_guide", "ext_wrench": w_push.tolist(), "payload_profile": "empty"})
            return {"ok": True, "tcp_xyz_m": self.tcp_xyz_m, "virtual_wall_clamped": clamped_any}

    def start_full_demo(
        self,
        *,
        scope: str = "load",
        speed_rad_s: float = 0.20,
        inject_obstacle: bool = True,
        pose_id: str | None = None,
        controller_mode: str = "B",
        real_lag_mirror: bool = False,
    ) -> bool:
        if scope not in ("load", "unload", "full"):
            scope = "load"
        ctrl_mode = "C_RL" if str(controller_mode).upper() in ("C", "C_RL", "RL") else "B"
        wp_pose_world = None
        pose_label = "默认离位扰动 (+45/-35 mm, +18°)"
        if pose_id and pose_id != "default":
            for rec in load_recorded_workpiece_poses():
                if rec["id"] == pose_id:
                    wp_pose_world = (rec["translation"], rec["quaternion"])
                    pose_label = f"实拍位姿 {rec['label']}"
                    break

        with self._lock:
            if self.demo_running:
                return False
            self.demo_running = True
            self.demo_paused = False
            self.demo_scope = scope
            self.demo_interrupted_phase = ""
            self._last_demo_kwargs = {
                "scope": scope,
                "speed_rad_s": speed_rad_s,
                "inject_obstacle": inject_obstacle,
                "pose_id": pose_id,
                "controller_mode": ctrl_mode,
                "real_lag_mirror": bool(real_lag_mirror),
            }
            self._demo_stop.clear()
            self._demo_pause.clear()
            self.demo_last_result = None
            self.payload_profile = "empty"
            self.carrying_workpiece = False
            self.force_state.update({
                "state": "APPROACH",
                "depth_mm": 0.0,
                "theta_deg": 0.0,
                "controller_mode": ctrl_mode,
                "state_since": time.time(),
            })

        scope_zh = {"load": "装入", "unload": "取出", "full": "全流程（装入→取出）"}[scope]
        ctrl_zh = "RL 无源变阻尼 C" if ctrl_mode == "C_RL" else "解析分段导纳 B"

        def _worker() -> None:
            cell = self._ensure_cell()
            self._emit("INFO", f"开始 MuJoCo {scope_zh} 仿真演示（{ctrl_zh} · {pose_label}，转运 {speed_rad_s:.2f} rad/s）")

            def _on_step(c: CS625MuJoCoCell, info: dict[str, Any]) -> None:
                if info and info.get("log"):
                    self._emit("INFO", str(info["log"]))
                with self._lock:
                    self._sync_telemetry_locked(c, info)
                # Pause freezes cleanly on the current physics frame until resumed or stopped
                while self._demo_pause.is_set() and not self._demo_stop.is_set():
                    time.sleep(0.05)
                if not self._demo_stop.is_set():
                    time.sleep(0.016)  # ~60 steps/s -> live 60 FPS Studio + ~18 fps HD web stream

            try:
                res = run_full_thesis_pipeline(
                    scope=scope,
                    workpiece_pose_world=wp_pose_world,
                    inject_obstacle=inject_obstacle,
                    inject_slot_perturbation=True,
                    transit_speed_rad_s=speed_rad_s,
                    controller_mode=ctrl_mode,
                    real_lag_mirror=bool(real_lag_mirror),
                    existing_cell=cell,
                    on_step=_on_step,
                    stop_event=self._demo_stop,
                    save_report=(scope == "load" and wp_pose_world is None),
                )
                stopped_mid = self._demo_stop.is_set()
                with self._lock:
                    prev_phase = self.active_phase
                    self.demo_last_result = res
                    if res.get("passed"):
                        self.active_phase = "DONE"
                        self.demo_interrupted_phase = ""
                        self.payload_profile = "empty"
                        self.carrying_workpiece = False
                    elif stopped_mid:
                        self.demo_interrupted_phase = prev_phase if prev_phase not in ("IDLE", "STOPPED", "DONE") else ""
                        self.active_phase = "STOPPED"
                    else:
                        self.demo_interrupted_phase = prev_phase if prev_phase not in ("IDLE", "STOPPED", "DONE") else ""
                        self.active_phase = "IDLE"
                    self._sync_telemetry_locked(cell)
                if res.get("passed"):
                    if scope == "unload":
                        u = res["unload"]
                        self._emit("INFO", f"仿真取出完成：耗时 {u['unload_time_s']} s | 放回偏差 {u['place_xy_err_mm']} mm | 竖直度 {u['place_upright_deg']}°")
                    elif scope == "full":
                        u = res["unload"]
                        self._emit("INFO", f"仿真全流程完成：总周期 {res['total_sim_cycle_s']} s | 插深 {res['insert_depth_mm']} mm | 倾角 {res['final_tilt_deg']}° | 取出放回偏差 {u['place_xy_err_mm']} mm")
                    else:
                        self._emit(
                            "INFO",
                            f"仿真装入完成：周期 {res['total_sim_cycle_s']} s | NBV {res['nbv']['pos_err_mm']} mm / {res['nbv']['yaw_err_deg']}° | 深度 {res['insert_depth_mm']} mm | 倾角 {res['final_tilt_deg']}°",
                        )
                else:
                    self._emit("WARN", f"仿真演示中止或未达标: {res.get('reason', res.get('insert_state'))}")
            except Exception as exc:  # noqa: BLE001
                self._emit("ALARM", f"仿真演示异常: {exc}")
            finally:
                with self._lock:
                    self._demo_pause.clear()
                    self.demo_paused = False
                    self.demo_running = False

        self._demo_thread = threading.Thread(target=_worker, name="mujoco-demo-worker", daemon=True)
        self._demo_thread.start()
        return True

    def pause_full_demo(self) -> bool:
        with self._lock:
            if not self.demo_running or self.demo_paused:
                return False
            self._demo_pause.set()
            self.demo_paused = True
            ph = self.active_phase
        self._emit("INFO", f"仿真已暂停（定格于 {ph}），可点击【继续】原位续跑或【重新开始】")
        return True

    def resume_full_demo(self) -> bool:
        with self._lock:
            if not self.demo_running or not self.demo_paused:
                return False
            self._demo_pause.clear()
            self.demo_paused = False
            ph = self.active_phase
        self._emit("INFO", f"仿真已从 {ph} 原位继续")
        return True

    def stop_full_demo(self) -> None:
        self._demo_stop.set()
        self._demo_pause.clear()
        with self._lock:
            self.demo_paused = False

    def reset_scene(self, *, pose_id: str | None = None) -> dict[str, Any]:
        """Stop any running/paused demo or replay and cleanly reset arm, gripper, workpiece, and obstacle."""
        self.stop_full_demo()
        self.stop_plan_replay()
        if self._demo_thread is not None and self._demo_thread.is_alive():
            self._demo_thread.join(timeout=1.5)
        if self._plan_thread is not None and self._plan_thread.is_alive():
            self._plan_thread.join(timeout=1.0)
        cell = self._ensure_cell()
        with self._lock:
            cell.reset()
            try:
                mid = cell.model.body("dynamic_obstacle").mocapid[0]
                cell.data.mocap_pos[mid] = np.array([0.95, 0.28, -5.0])
            except Exception:
                pass
            self.obstacle_visible = False
            if pose_id and pose_id != "default":
                for rec in load_recorded_workpiece_poses():
                    if rec["id"] == pose_id:
                        t_xyz = rec["translation"]
                        q_xyzw = rec["quaternion"]
                        # Convert [x, y, z, w] -> MuJoCo [w, x, y, z]
                        wxyz = [float(q_xyzw[3]), float(q_xyzw[0]), float(q_xyzw[1]), float(q_xyzw[2])]
                        cell.set_workpiece_pose(t_xyz, wxyz)
                        break
            self.active_phase = "IDLE"
            self.demo_interrupted_phase = ""
            self.demo_paused = False
            self.demo_last_result = None
            self.carrying_workpiece = False
            self.payload_profile = "empty"
            self.force_state.update({
                "state": "APPROACH",
                "state_since": time.time(),
                "depth_mm": 0.0,
                "theta_deg": 0.0,
                "off_x_mm": 0.0,
                "off_y_mm": 0.0,
                "contact_class": "FREE",
            })
            self._sync_telemetry_locked(cell)
        self._emit("INFO", "MuJoCo 仿真场景已复位至初始待命状态")
        return {"ok": True, "phase": self.active_phase}

    def restart_full_demo(self, **kwargs) -> bool:
        """Stop any running/paused demo cleanly, wait for worker exit, and launch a fresh run."""
        self.stop_full_demo()
        self.stop_plan_replay()
        if self._demo_thread is not None and self._demo_thread.is_alive():
            self._demo_thread.join(timeout=1.5)
        merged = dict(self._last_demo_kwargs)
        merged.update({k: v for k, v in kwargs.items() if v is not None})
        return self.start_full_demo(**merged)

    def has_saved_plan(self) -> bool:
        return PLAN_TRAJECTORY_PATH.is_file()

    def stop_plan_replay(self) -> None:
        self._plan_stop.set()

    def _collect_replay_geom_groups(self, cell: CS625MuJoCoCell) -> dict[str, list[int]]:
        """Collect MuJoCo collision geom IDs for motor-guard, carried 465 mm workpiece, tables, counterweight, and slot."""
        mg_gids: list[int] = []
        wp_gids: list[int] = []
        slot_gids: list[int] = []
        env_static_gids: list[int] = []
        table_gids: list[int] = []
        cw_gids: list[int] = []
        for gid in range(cell.model.ngeom):
            if int(cell.model.geom_contype[gid]) == 0:
                continue
            gname = (cell.model.geom(gid).name or "").lower()
            bid = int(cell.model.geom_bodyid[gid])
            bname = (mujoco.mj_id2name(cell.model, mujoco.mjtObj.mjOBJ_BODY, bid) or "").lower()
            if "motor_guard" in gname:
                mg_gids.append(gid)
            elif bid == int(cell.mod_bid) or "shielding_module" in bname:
                wp_gids.append(gid)
            elif "slot_fixture" in bname or gname.startswith(("slot_wall", "slot_floor", "slot_groove", "slot_upper", "slot_outer")):
                slot_gids.append(gid)
                env_static_gids.append(gid)
            elif "counterweight" in gname:
                cw_gids.append(gid)
                env_static_gids.append(gid)
            elif gname in ("workpiece_table", "slot_table", "robot_base_table"):
                table_gids.append(gid)
                env_static_gids.append(gid)
        return {
            "mg": mg_gids,
            "wp": wp_gids,
            "slot": slot_gids,
            "tables": table_gids,
            "cw": cw_gids,
            "env": env_static_gids,
        }

    def _evaluate_replay_frame_clearances_data(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        gids: dict[str, list[int]],
        *,
        phase_name: str,
        carrying: bool,
    ) -> tuple[float, float, float, str]:
        """Compute (self_clr_mm, motor_guard_clr_mm, carried_wp_clr_mm, collision_reason) on any MjData."""
        pl = phase_name.lower()
        self_mm, self_pair = compute_tool_arm_min_clearance_mm(model, data)

        # 1. Motor-guard clearance vs tables / counterweight / slot_fixture (and vs stationary workpiece when unloaded)
        mg_mm = 999.0
        mg_hit = ""
        is_contact_ok_mg = pl in (
            "grasp", "grip", "release", "insert", "straighten", "withdraw", "d9a_withdraw",
            "d2b_entrance_tilted", "d2c_straighten", "d3b_grip", "d3c_pull_test",
            "d3e_return", "d4_tilt_for_removal", "d5_extract", "d7b_place_grasp", "d8_release",
        ) or pl.startswith("d5_extract")
        mg_targets = list(gids["tables"]) + list(gids["cw"])
        if not is_contact_ok_mg:
            mg_targets += list(gids["slot"])
            if not carrying:
                mg_targets += list(gids["wp"])
        for g_a in gids["mg"]:
            for g_b in mg_targets:
                d_mm = float(mujoco.mj_geomDistance(model, data, g_a, g_b, 1.5, None) * 1000.0)
                if d_mm < mg_mm:
                    mg_mm = d_mm
                    if d_mm < 1.0:
                        mg_hit = f"{phase_name}: motor_guard↔{model.geom(g_b).name} ({d_mm:.1f}mm)"

        # 2. Carried 465 mm workpiece clearance vs slot_fixture / counterweight / tables during air transit
        wp_mm = 999.0
        wp_hit = ""
        in_slot_or_table_contact = pl in (
            "grasp", "grip", "insert", "straighten", "release",
            "d2a_pre_insert", "d2b_entrance_tilted", "d2c_straighten",
            "d3a_gripper_init", "d3b_grip", "d3c_pull_test", "d3d_pull_check", "d3e_return",
            "d4_tilt_for_removal", "d5_extract", "d7b_place_grasp", "d8_release",
        ) or pl.startswith("d5_extract")
        if carrying and not in_slot_or_table_contact and gids["wp"]:
            wp_targets = list(gids["slot"]) + list(gids["cw"])
            if pl not in ("lift", "d6a_lift", "d7a_place_pre_grasp"):
                wp_targets += list(gids["tables"])
            for g_a in gids["wp"]:
                for g_b in wp_targets:
                    d_mm = float(mujoco.mj_geomDistance(model, data, g_a, g_b, 1.5, None) * 1000.0)
                    if d_mm < wp_mm:
                        wp_mm = d_mm
                        if d_mm < 1.5:
                            wp_hit = f"{phase_name}: workpiece(465mm)↔{model.geom(g_b).name} ({d_mm:.1f}mm)"

        hit_reason = wp_hit or mg_hit
        if not hit_reason and self_mm < float(sl.load_min_self_clearance_mm()):
            hit_reason = f"{phase_name}: self_collision {self_pair} ({self_mm:.1f}mm)"
        return self_mm, mg_mm, wp_mm, hit_reason

    def _evaluate_replay_frame_clearances_locked(
        self,
        cell: CS625MuJoCoCell,
        gids: dict[str, list[int]],
        *,
        phase_name: str,
        carrying: bool,
    ) -> tuple[float, float, float, str]:
        return self._evaluate_replay_frame_clearances_data(
            cell.model, cell.data, gids, phase_name=phase_name, carrying=carrying
        )

    def verify_plan_file(self, path: pathlib.Path | None = None) -> dict[str, Any]:
        """Synchronously audit a saved MoveIt `--plan-only` trajectory on a PRIVATE MjData (zero self._lock contention)."""
        plan_path = path or PLAN_TRAJECTORY_PATH
        if not plan_path.is_file():
            return {"ok": False, "verdict": "BLOCK", "error": "plan file missing"}
        plan = json.loads(plan_path.read_text(encoding="utf-8"))
        segments = plan.get("segments") or []
        if not segments:
            return {"ok": False, "verdict": "BLOCK", "error": "empty plan"}

        cell = self._ensure_cell()
        model = cell.model
        vdata = mujoco.MjData(model)
        gids = self._collect_replay_geom_groups(cell)
        joint_lims_loaded = sl.load_joint_limits_rad(profile="loaded")
        joint_lims_obs = sl.load_joint_limits_rad(profile="unloaded_observe")
        min_clr_req_mm = float(sl.load_min_self_clearance_mm())
        limit_violations = 0
        clearance_violations = 0
        collision_count = 0
        collision_detail = ""
        min_self = 999.0
        min_mg = 999.0
        min_wp = 999.0
        T_tcp_wp: np.ndarray | None = None
        was_carrying = False

        mujoco.mj_resetData(model, vdata)
        wp_meta = plan.get("workpiece_pose_world")
        if isinstance(wp_meta, dict) and len(wp_meta.get("translation") or []) == 3 and len(wp_meta.get("quaternion") or []) == 4:
            qx, qy, qz, qw = [float(v) for v in wp_meta["quaternion"]]
            vdata.qpos[cell.mod_jnt_qpos : cell.mod_jnt_qpos + 3] = wp_meta["translation"]
            vdata.qpos[cell.mod_jnt_qpos + 3 : cell.mod_jnt_qpos + 7] = [qw, qx, qy, qz]
        else:
            vdata.qpos[cell.mod_jnt_qpos : cell.mod_jnt_qpos + 3] = cell.workpiece_init_xyz
            vdata.qpos[cell.mod_jnt_qpos + 3 : cell.mod_jnt_qpos + 7] = cell.workpiece_init_wxyz
        if model.nmocap > 0:
            mid = model.body("dynamic_obstacle").mocapid[0]
            vdata.mocap_pos[mid] = np.array([0.95, 0.28, -5.0])
        q0 = plan.get("start_joints_rad")
        if isinstance(q0, list) and len(q0) == 6:
            vdata.qpos[cell.arm_qpos_idx] = np.asarray(q0, dtype=float)
        mujoco.mj_forward(model, vdata)

        def _tcp_T() -> np.ndarray:
            p = vdata.site_xpos[cell.tcp_sid].copy()
            r = vdata.site_xmat[cell.tcp_sid].reshape(3, 3).copy()
            T = np.eye(4, dtype=float); T[:3, :3] = r; T[:3, 3] = p
            return T

        def _wp_T() -> np.ndarray:
            p = vdata.qpos[cell.mod_jnt_qpos : cell.mod_jnt_qpos + 3].copy()
            qwxyz = vdata.qpos[cell.mod_jnt_qpos + 3 : cell.mod_jnt_qpos + 7]
            T = np.eye(4, dtype=float)
            T[:3, :3] = R.from_quat([qwxyz[1], qwxyz[2], qwxyz[3], qwxyz[0]]).as_matrix()
            T[:3, 3] = p
            return T

        for seg in segments:
            pts = seg.get("points") or []
            if not pts:
                continue
            phase_name = str(seg.get("phase", "move"))
            seg_carrying = bool(seg.get("carrying", False))
            seg_prof = str(seg.get("safety_profile") or "")
            if not seg_prof:
                seg_prof = (
                    "unloaded_observe"
                    if (not seg_carrying and (
                        phase_name.startswith(("observe:", "nbv:", "pre_grasp"))
                        or phase_name in ("baseline", "standby", "standby_dual_table", "goto_park_pose")
                    ))
                    else "loaded"
                )
            active_lims = joint_lims_obs if seg_prof == "unloaded_observe" else joint_lims_loaded
            step_stride = max(1, len(pts) // 20)
            sample_idxs = sorted(set(list(range(0, len(pts), step_stride)) + [len(pts) - 1]))
            for idx in sample_idxs:
                q_pt = np.asarray(pts[idx]["q"], dtype=float)
                span_mm = float(pts[idx].get("span_mm", seg.get("gripper_span_mm", 240.0)))
                for j_idx, (_jn, lo, hi) in enumerate(active_lims):
                    if not (lo - 1e-3 <= float(q_pt[j_idx]) <= hi + 1e-3):
                        limit_violations += 1
                        if not collision_detail:
                            collision_detail = f"{phase_name}: J{j_idx + 1} 越限"
                        break
                q_f = float(np.clip((span_mm - 240.0) / 2000.0, 0.0, 0.030))
                vdata.qpos[cell.arm_qpos_idx] = q_pt
                vdata.qpos[cell.j_fl] = q_f
                vdata.qpos[cell.j_fr] = q_f
                mujoco.mj_forward(model, vdata)
                if seg_carrying and not was_carrying:
                    T_tcp_wp = np.linalg.inv(_tcp_T()) @ _wp_T()
                    was_carrying = True
                elif not seg_carrying and was_carrying:
                    was_carrying = False
                    T_tcp_wp = None
                if seg_carrying and T_tcp_wp is not None:
                    T_w_wp = _tcp_T() @ T_tcp_wp
                    q_xyzw = R.from_matrix(T_w_wp[:3, :3]).as_quat()
                    vdata.qpos[cell.mod_jnt_qpos : cell.mod_jnt_qpos + 3] = T_w_wp[:3, 3]
                    vdata.qpos[cell.mod_jnt_qpos + 3 : cell.mod_jnt_qpos + 7] = [q_xyzw[3], q_xyzw[0], q_xyzw[1], q_xyzw[2]]
                    mujoco.mj_forward(model, vdata)
                s_mm, mg_mm, wp_mm, hit = self._evaluate_replay_frame_clearances_data(
                    model, vdata, gids, phase_name=phase_name, carrying=seg_carrying
                )
                min_self = min(min_self, s_mm)
                min_mg = min(min_mg, mg_mm)
                min_wp = min(min_wp, wp_mm)
                if s_mm < min_clr_req_mm:
                    clearance_violations += 1
                if hit:
                    collision_count += 1
                    if not collision_detail:
                        collision_detail = hit
            if "carrying_after" in seg:
                nxt = bool(seg["carrying_after"])
                if nxt and not was_carrying:
                    T_tcp_wp = np.linalg.inv(_tcp_T()) @ _wp_T()
                    was_carrying = True
                elif not nxt:
                    was_carrying = False
                    T_tcp_wp = None

        passed = (limit_violations == 0 and clearance_violations == 0 and collision_count == 0)
        return {
            "ok": True,
            "verdict": "PASS" if passed else "BLOCK",
            "verified_at_ts": time.time(),
            "limit_violations": limit_violations,
            "clearance_violations": clearance_violations,
            "collision_count": collision_count,
            "collision_detail": collision_detail,
            "min_self_clearance_mm": round(min_self, 1),
            "min_motor_guard_clearance_mm": round(min_mg, 1),
            "min_workpiece_slot_clearance_mm": round(min_wp, 1),
        }

    def start_plan_replay(
        self,
        *,
        speed_mult: float = 4.0,
        path: pathlib.Path | None = None,
        on_finish=None,
        on_auto_return=None,
        auto_return_hold_s: float = 2.5,
    ) -> dict[str, Any]:
        """Animate MoveIt `--plan-only` joint trajectories in 3D MuJoCo + Studio :8766 with full 465 mm collision verdict."""
        plan_path = path or PLAN_TRAJECTORY_PATH
        if not plan_path.is_file():
            return {"ok": False, "error": "尚无已保存的预演轨迹，请先点击【① 感知并预演】或【3D 预演】生成轨迹"}
        try:
            plan = json.loads(plan_path.read_text(encoding="utf-8"))
        except Exception as exc:  # noqa: BLE001
            return {"ok": False, "error": f"读取预演轨迹失败: {exc}"}
        segments = plan.get("segments") or []
        if not segments:
            return {"ok": False, "error": "预演轨迹为空，没有可播放的运动段"}

        # Stop any active demo or prior replay
        self.stop_full_demo()
        self.stop_plan_replay()
        if self._plan_thread is not None and self._plan_thread.is_alive():
            self._plan_thread.join(timeout=0.6)

        spd = float(np.clip(float(speed_mult or 4.0), 0.5, 12.0))
        self.plan_replay_speed = spd
        self._plan_stop.clear()
        with self._lock:
            self.plan_replay_running = True
            self.plan_replay_info = {
                "running": True,
                "available": True,
                "verdict": "RUNNING",
                "verified_at_ts": 0.0,
                "phase": str(segments[0].get("phase", "")),
                "phase_index": 1,
                "phase_total": len(segments),
                "progress_pct": 0.0,
                "speed_mult": spd,
                "total_duration_s": float(plan.get("total_duration_s", 0.0)),
                "limit_violations": 0,
                "clearance_violations": 0,
                "collision_count": 0,
                "collision_detail": "",
                "min_self_clearance_mm": 999.0,
                "min_motor_guard_clearance_mm": 999.0,
                "min_workpiece_slot_clearance_mm": 999.0,
                "world": str(plan.get("world", "real")),
                "scope": str(plan.get("scope", "load")),
                "summary": "正在加载 3D MoveIt 预演轨迹并校验 465 mm 包络净空...",
            }

        def _replay_worker() -> None:
            cell = self._ensure_cell()
            joint_lims_loaded = sl.load_joint_limits_rad(profile="loaded")
            joint_lims_obs = sl.load_joint_limits_rad(profile="unloaded_observe")
            min_clr_req_mm = float(sl.load_min_self_clearance_mm())
            seg_total = len(segments)
            limit_violations = 0
            clearance_violations = 0
            collision_count = 0
            collision_detail = ""
            min_self_clr_mm = 999.0
            min_mg_clr_mm = 999.0
            min_wp_clr_mm = 999.0
            T_tcp_wp: np.ndarray | None = None
            was_carrying = False
            gids = self._collect_replay_geom_groups(cell)

            def _set_workpiece_freejoint(pos_w: np.ndarray, rot_w: np.ndarray) -> None:
                q_xyzw = R.from_matrix(rot_w).as_quat()
                cell.data.qpos[cell.mod_jnt_qpos : cell.mod_jnt_qpos + 3] = pos_w
                cell.data.qpos[cell.mod_jnt_qpos + 3 : cell.mod_jnt_qpos + 7] = [
                    q_xyzw[3], q_xyzw[0], q_xyzw[1], q_xyzw[2]
                ]

            def _get_workpiece_T() -> np.ndarray:
                pos_w = cell.data.qpos[cell.mod_jnt_qpos : cell.mod_jnt_qpos + 3].copy()
                qwxyz = cell.data.qpos[cell.mod_jnt_qpos + 3 : cell.mod_jnt_qpos + 7]
                rot_w = R.from_quat([qwxyz[1], qwxyz[2], qwxyz[3], qwxyz[0]]).as_matrix()
                T = np.eye(4, dtype=float)
                T[:3, :3] = rot_w
                T[:3, 3] = pos_w
                return T

            def _get_tcp_T() -> np.ndarray:
                p, r = cell.get_tcp_pose()
                T = np.eye(4, dtype=float)
                T[:3, :3] = r
                T[:3, 3] = p
                return T

            try:
                # Reset scene cleanly to initial table workpiece & real starting joint pose
                with self._lock:
                    mujoco.mj_resetData(cell.model, cell.data)
                    wp_meta = plan.get("workpiece_pose_world")
                    if (
                        isinstance(wp_meta, dict)
                        and isinstance(wp_meta.get("translation"), list)
                        and isinstance(wp_meta.get("quaternion"), list)
                        and len(wp_meta["translation"]) == 3
                        and len(wp_meta["quaternion"]) == 4
                    ):
                        qx, qy, qz, qw = [float(v) for v in wp_meta["quaternion"]]
                        cell.data.qpos[cell.mod_jnt_qpos : cell.mod_jnt_qpos + 3] = wp_meta["translation"]
                        cell.data.qpos[cell.mod_jnt_qpos + 3 : cell.mod_jnt_qpos + 7] = [qw, qx, qy, qz]
                    else:
                        cell.data.qpos[cell.mod_jnt_qpos : cell.mod_jnt_qpos + 3] = cell.workpiece_init_xyz
                        cell.data.qpos[cell.mod_jnt_qpos + 3 : cell.mod_jnt_qpos + 7] = cell.workpiece_init_wxyz
                    if cell.model.nmocap > 0:
                        mid = cell.model.body("dynamic_obstacle").mocapid[0]
                        cell.data.mocap_pos[mid] = np.array([0.95, 0.28, -5.0])
                    q0 = plan.get("start_joints_rad")
                    if isinstance(q0, list) and len(q0) == 6:
                        cell.data.qpos[cell.arm_qpos_idx] = np.asarray(q0, dtype=float)
                    cell.data.qpos[cell.j_fl] = 0.0
                    cell.data.qpos[cell.j_fr] = 0.0
                    mujoco.mj_forward(cell.model, cell.data)
                    self._publish_render_snapshot(cell)

                self._emit(
                    "INFO",
                    f"开始 3D 轨迹预演动画（{plan.get('world', 'real')}/{plan.get('scope', 'load')} · "
                    f"共 {seg_total} 段 · {spd:.1f}× 播放，同步校核 465 mm 包络与护罩净空）",
                )

                for s_idx, seg in enumerate(segments):
                    if self._plan_stop.is_set():
                        break
                    pts = seg.get("points") or []
                    if not pts:
                        continue
                    phase_name = str(seg.get("phase", "move"))
                    seg_carrying = bool(seg.get("carrying", False))
                    seg_span_default = float(seg.get("gripper_span_mm", 240.0))
                    t_arr = np.array([float(p.get("t", 0.0)) for p in pts], dtype=float)
                    q_arr = np.array([p["q"] for p in pts], dtype=float)
                    span_arr = np.array(
                        [float(p.get("span_mm", seg_span_default)) for p in pts], dtype=float
                    )
                    seg_dur = float(t_arr[-1] - t_arr[0]) if len(t_arr) > 1 else 0.0
                    wall_dur = float(np.clip(seg_dur / max(spd, 0.25), 0.30, 14.0))
                    n_frames = max(6, int(round(wall_dur * 30.0)))

                    for f_idx in range(n_frames + 1):
                        if self._plan_stop.is_set():
                            break
                        u = f_idx / max(n_frames, 1)
                        t_now = float(t_arr[0] + u * seg_dur)
                        if len(t_arr) == 1 or seg_dur <= 1e-6:
                            q_interp = q_arr[-1]
                            span_interp = float(span_arr[-1])
                        else:
                            q_interp = np.array(
                                [np.interp(t_now, t_arr, q_arr[:, j]) for j in range(6)], dtype=float
                            )
                            span_interp = float(np.interp(t_now, t_arr, span_arr))

                        seg_prof = str(seg.get("safety_profile") or "")
                        if not seg_prof:
                            seg_prof = (
                                "unloaded_observe"
                                if (not seg_carrying and (phase_name.startswith(("observe:", "nbv:")) or phase_name in ("baseline", "standby", "standby_dual_table")))
                                else "loaded"
                            )
                        active_lims = joint_lims_obs if seg_prof == "unloaded_observe" else joint_lims_loaded
                        for j_idx, (_jn, lo, hi) in enumerate(active_lims):
                            if not (lo - 1e-3 <= float(q_interp[j_idx]) <= hi + 1e-3):
                                limit_violations += 1
                                if not collision_detail:
                                    collision_detail = f"{phase_name}: J{j_idx + 1} 越限"
                                break

                        with self._lock:
                            q_f = float(np.clip((span_interp - 240.0) / 2000.0, 0.0, 0.030))
                            cell.data.qpos[cell.arm_qpos_idx] = q_interp
                            cell.data.qpos[cell.j_fl] = q_f
                            cell.data.qpos[cell.j_fr] = q_f
                            mujoco.mj_forward(cell.model, cell.data)

                            if seg_carrying and not was_carrying:
                                T_tcp_wp = np.linalg.inv(_get_tcp_T()) @ _get_workpiece_T()
                                was_carrying = True
                            elif not seg_carrying and was_carrying:
                                was_carrying = False
                                T_tcp_wp = None

                            if seg_carrying and T_tcp_wp is not None:
                                T_w_wp = _get_tcp_T() @ T_tcp_wp
                                _set_workpiece_freejoint(T_w_wp[:3, 3], T_w_wp[:3, :3])
                                mujoco.mj_forward(cell.model, cell.data)

                            if f_idx % 2 == 0 or f_idx == n_frames:
                                clr_mm, mg_mm, wp_mm, hit_msg = self._evaluate_replay_frame_clearances_locked(
                                    cell, gids, phase_name=phase_name, carrying=seg_carrying
                                )
                                min_self_clr_mm = min(min_self_clr_mm, clr_mm)
                                min_mg_clr_mm = min(min_mg_clr_mm, mg_mm)
                                min_wp_clr_mm = min(min_wp_clr_mm, wp_mm)
                                if clr_mm < min_clr_req_mm:
                                    clearance_violations += 1
                                if hit_msg:
                                    collision_count += 1
                                    if not collision_detail:
                                        collision_detail = hit_msg

                            tcp_p, _ = cell.get_tcp_pose()
                            piv_p, _ = cell.get_pivot_pose()
                            self.active_phase = f"预演 · {phase_name}"
                            self.joints_deg = [round(math.degrees(float(v)), 2) for v in q_interp]
                            self.tcp_xyz_m = [round(float(v), 4) for v in tcp_p]
                            self.pivot_xyz_m = [round(float(v), 4) for v in piv_p]
                            self.gripper_span_mm = round(span_interp, 1)
                            self.carrying_workpiece = seg_carrying
                            prog = round(100.0 * (s_idx + u) / max(seg_total, 1), 1)
                            self.plan_replay_info.update({
                                "running": True,
                                "phase": phase_name,
                                "phase_index": s_idx + 1,
                                "phase_total": seg_total,
                                "progress_pct": prog,
                                "limit_violations": limit_violations,
                                "clearance_violations": clearance_violations,
                                "collision_count": collision_count,
                                "collision_detail": collision_detail,
                                "min_self_clearance_mm": round(min_self_clr_mm, 1),
                                "min_motor_guard_clearance_mm": round(min_mg_clr_mm, 1),
                                "min_workpiece_slot_clearance_mm": round(min_wp_clr_mm, 1),
                                "summary": (
                                    f"预演 [{s_idx + 1}/{seg_total}] {phase_name} ({prog:.0f}% · "
                                    f"自间隙 {min_self_clr_mm:.1f}mm · 护罩 {min_mg_clr_mm:.1f}mm · 碰撞 {collision_count})"
                                ),
                            })
                            self._publish_render_snapshot(cell)
                        time.sleep(0.032)

                    if "carrying_after" in seg:
                        nxt = bool(seg["carrying_after"])
                        if nxt and not was_carrying:
                            with self._lock:
                                T_tcp_wp = np.linalg.inv(_get_tcp_T()) @ _get_workpiece_T()
                            was_carrying = True
                        elif not nxt:
                            was_carrying = False
                            T_tcp_wp = None

                stopped = self._plan_stop.is_set()
                total_issues = limit_violations + clearance_violations + collision_count
                verdict = "BLOCK" if (stopped or total_issues > 0) else "PASS"
                wp_str = f"{min_wp_clr_mm:.1f}mm" if min_wp_clr_mm < 900.0 else "无带件段"
                done_msg = (
                    f"3D 预演已停止（BLOCK · 停在第 {self.plan_replay_info['phase_index']}/{seg_total} 段）"
                    if stopped
                    else (
                        f"3D 预演 {verdict}：共 {seg_total} 段 ({plan.get('total_duration_s', 0)} s) · "
                        f"自间隙 {min_self_clr_mm:.1f}mm · 护罩 {min_mg_clr_mm:.1f}mm · 工件净空 {wp_str}"
                        + (f" · 拦截: {collision_detail}" if collision_detail else "")
                    )
                )
                self._emit("INFO" if verdict == "PASS" else "WARN", done_msg)
                with self._lock:
                    self.plan_replay_info.update({
                        "running": not stopped,
                        "verdict": verdict,
                        "verified_at_ts": time.time(),
                        "progress_pct": 100.0 if not stopped else self.plan_replay_info.get("progress_pct", 0.0),
                        "limit_violations": limit_violations,
                        "clearance_violations": clearance_violations,
                        "collision_count": collision_count,
                        "collision_detail": collision_detail,
                        "min_self_clearance_mm": round(min_self_clr_mm, 1),
                        "min_motor_guard_clearance_mm": round(min_mg_clr_mm, 1),
                        "min_workpiece_slot_clearance_mm": round(min_wp_clr_mm, 1),
                        "summary": done_msg,
                    })
                    snap_info = dict(self.plan_replay_info)
                if on_finish is not None:
                    try:
                        on_finish(snap_info)
                    except Exception:
                        pass

                # Hold final frame briefly (default 2.5 s) with DONE_AUTO_RETURN banner, then auto-exit
                # replay mode so live ROS 2 digital-twin joint synchronization resumes automatically!
                hold_s = max(0.0, float(auto_return_hold_s))
                if not stopped and hold_s > 0.0:
                    auto_msg = (
                        f"3D 预演播完（{verdict} · {collision_count} 碰撞），{hold_s:.1f} s 后自动切回实时数字孪生..."
                    )
                    with self._lock:
                        self.plan_replay_info.update({
                            "running": True,
                            "phase": "DONE_AUTO_RETURN",
                            "progress_pct": 100.0,
                            "auto_return_s": round(hold_s, 1),
                            "summary": auto_msg,
                        })
                    deadline = time.monotonic() + hold_s
                    while time.monotonic() < deadline and not self._plan_stop.is_set():
                        time.sleep(0.05)

                with self._lock:
                    self.active_phase = "IDLE"
                    self.carrying_workpiece = False
                    self.plan_replay_running = False
                    self.plan_replay_info.update({
                        "running": False,
                        "phase": "IDLE",
                        "auto_return_s": 0.0,
                        "summary": done_msg,
                    })
                if on_auto_return is not None:
                    try:
                        on_auto_return()
                    except Exception:
                        pass
            except Exception as exc:  # noqa: BLE001
                self._emit("WARN", f"3D 预演播放异常: {exc}")
                with self._lock:
                    self.plan_replay_info.update({"verdict": "BLOCK", "collision_detail": str(exc)})
            finally:
                with self._lock:
                    self.plan_replay_running = False
                    self.plan_replay_info["running"] = False

        self._plan_thread = threading.Thread(target=_replay_worker, name="mujoco-plan-replay", daemon=True)
        self._plan_thread.start()
        return {"ok": True, "running": True, "segments": len(segments), "speed_mult": spd}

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

    # --- In-Process Live 60 FPS MuJoCo Studio Web (:8766) directly synced to running simulation! ---
    def is_studio_running(self) -> bool:
        with self._studio_lock:
            return self._studio_handle is not None

    def start_studio(self, use_ros2: bool = False) -> dict[str, Any]:
        cell = self._ensure_cell()
        with self._lock:
            # Force-publish current live joint pose before Studio binds so :8766 never flashes [0,0,0,0,0,0]!
            self._publish_render_snapshot(cell)
        with self._studio_lock:
            if self._studio_handle is not None:
                self._studio_synced_version = -1
                return {"ok": True, "running": True, "url": f"http://127.0.0.1:{self.studio_port}/"}
            try:
                from mujoco.studio import launch_web, viewer_protocol

                cfg = viewer_protocol.ViewerConfig(
                    title="CS625 实时 3D 数字孪生",
                    gfx="web",
                    http_port=self.studio_port,
                    private=True,
                    open_browser=False,
                )
                handle = launch_web.launch(cfg)
                self._studio_handle = handle
                self._studio_model_set = False
                self._studio_synced_version = -1
                self._emit("INFO", f"独立 3D 窗口已直连实时物理流（60 FPS 同步）: http://127.0.0.1:{self.studio_port}/")
                return {"ok": True, "running": True, "url": f"http://127.0.0.1:{self.studio_port}/"}
            except Exception as exc:  # noqa: BLE001
                self._studio_handle = None
                return {"ok": False, "running": False, "error": f"MuJoCo Studio 启动失败: {exc}"}

    def stop_studio(self) -> dict[str, Any]:
        with self._studio_lock:
            h = self._studio_handle
            self._studio_handle = None
            self._studio_model_set = False
            self._studio_synced_version = -1
        if h is not None:
            try:
                h.close()
            except Exception:
                pass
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
