#!/usr/bin/env python3
"""Unified CS625 Dual-Mode Industrial Web HMI Server (Starlette + Uvicorn + WebSockets, port 7800).

Single entry point for BOTH MuJoCo 4.1 simulation and live CS625 ROS 2 hardware:
  - Sim mode (`--source sim`, default): real MuJoCo physics telemetry (6-axis joint torques,
    KWR75 wrench, live multi-view offscreen JPEG/MJPEG streaming, interactive full-pipeline demo
    playback, unloaded admittance hand-guiding test, and one-click standalone MuJoCo Studio :8766).
  - Real mode (`--source ros2`): background rclpy bridge subscribing to /joint_states (positions +
    efforts), /ft_sensor/wrench_compensated, /force_control/state, /camera/color/image_raw, and
    syncing the MuJoCo digital twin viewport in real time.
  - Strict server-side safety interlocks:
      * Gripper close/retract/init blocked (HTTP 403) while carrying 9.85 kg workpiece unless allow_release=true.
      * Hand-guiding arm blocked (HTTP 409) while carrying workpiece or untared; dead-man >1 Hz required.
      * Real robot motion commands require explicit confirmation token.
"""

from __future__ import annotations

import os

# Force software OSMesa BEFORE any mujoco import so background demo threads never hit EGL context errors.
os.environ["MUJOCO_GL"] = "osmesa"

import argparse
import asyncio
from contextlib import asynccontextmanager
import csv
import io
import json
import math
import pathlib
import signal
import subprocess
import sys
import threading
import time
from collections import deque
from typing import Any

import numpy as np
from starlette.applications import Starlette
from starlette.requests import Request
from starlette.responses import FileResponse, JSONResponse, Response, StreamingResponse
from starlette.routing import Route, WebSocketRoute
from starlette.websockets import WebSocket, WebSocketDisconnect

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
STATIC_DIR = pathlib.Path(__file__).resolve().parent / "static"
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

import safety_limits as sl  # noqa: E402
from cs625_hmi.ros_bridge import Ros2TelemetryBridge  # noqa: E402
from cs625_hmi.sim_runtime import MuJoCoSimRuntime  # noqa: E402
from cs625_hmi.task_catalog import (  # noqa: E402
    JOINT_EFFORT_LIMITS_NM,
    MAINTENANCE_ACTIONS,
    detect_drive_channels,
    load_scope_phases,
    probe_cpp_nodes,
    read_environment_model,
    read_vision_measurements,
)
from sim_mujoco.recorded_poses import load_recorded_workpiece_poses  # noqa: E402

FAVICON_SVG = (
    '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 32 32">'
    '<rect width="32" height="32" rx="6" fill="#0f172a"/>'
    '<path d="M7 22V10h7a5 5 0 0 1 0 10h-4v2H7zm3-5h4a2 2 0 1 0 0-4h-4v4z" fill="#38bdf8"/>'
    '<circle cx="24" cy="21" r="3" fill="#22c55e"/></svg>'
)


def _extract_readable_phase_error(
    t_started: float,
    fallback_hint: str = "",
    *,
    runtime_dir: pathlib.Path | None = None,
) -> str:
    """Prefer latest failed phase detail (`phase: detail`) from runtime/phase_log_*.json over raw JSON stdout lines."""
    rdir = runtime_dir if runtime_dir is not None else (REPO_ROOT / "runtime")
    candidates: list[tuple[float, pathlib.Path]] = []
    for scope_name in ("load", "unload", "full"):
        p = rdir / f"phase_log_{scope_name}.json"
        try:
            if p.is_file():
                mt = p.stat().st_mtime
                if mt >= float(t_started) - 1.0:
                    candidates.append((mt, p))
        except OSError:
            continue
    candidates.sort(key=lambda it: it[0], reverse=True)
    for _mt, p in candidates:
        try:
            rec = json.loads(p.read_text(encoding="utf-8"))
            if not isinstance(rec, list):
                continue
            for entry in reversed(rec):
                if isinstance(entry, dict) and entry.get("ok") is False:
                    ph = str(entry.get("phase") or "?")
                    det = str(entry.get("detail") or entry.get("failure_mode") or "failed").strip()
                    return f"{ph}: {det}"[:220]
        except Exception:  # noqa: BLE001
            continue
    return str(fallback_hint or "").strip()[:220]


class HMIController:
    def __init__(self, source: str = "sim", studio_port: int = 8766) -> None:
        self.source = source if source in ("sim", "ros2") else "sim"
        self.studio_port = studio_port
        self.limits_deg = sl.load_joint_limits_deg()
        self.ft_limits = self._load_ft_limits_from_common()
        self.estop_active: bool = False
        self.speed_tier_rad_s: float = 0.30
        self.nbv_mode: str = "fisher_active"

        # Gripper & hand-guiding safety flags
        self.carrying_workpiece: bool = False
        self.hand_guide_armed: bool = False
        self.hand_guide_mode: str = "kwr75_admittance"
        self.hand_guide_last_hb: float = 0.0

        # CSV recording buffer for KWR75 & real-mode display tare/baseline state
        self.ft_recording: bool = False
        self.ft_record_rows: deque[list[float]] = deque(maxlen=20000)
        self.ros_ft_tared: bool = False
        self.ros_ft_tare_offset: list[float] = [0.0] * 6
        self.ros_ft_baseline_on: bool = False
        self.ros_ft_baseline: list[float] = [0.0] * 6
        self.corridor_obstacle_enabled: bool = True

        # Async subprocess runner for run_task.py and maintenance scripts
        self._server_started_ts: float = time.time()
        self._proc_lock = threading.RLock()
        self._proc: subprocess.Popen | None = None
        self._proc_label: str = ""
        self._proc_started_ts: float = 0.0
        self._proc_finished_elapsed: float = 0.0
        self._proc_last_exit: int | None = None
        self._proc_last_label: str = ""
        self._proc_last_err: str = ""
        self._proc_stopped_by_user: bool = False
        self._ros_recovery_pending: bool = False
        self._proc_seq: int = 0
        self.console_lines: deque[str] = deque(maxlen=300)
        self.events: deque[dict[str, Any]] = deque(maxlen=100)
        self._dirty_cache_ts: float = 0.0
        self._dirty_cache_files: list[str] = []
        self.real_preview_gate: dict[str, Any] = {
            "ready": False,
            "verdict": "NONE",
            "verified_at_ts": 0.0,
            "scope": "load",
            "controller_mode": "B",
            "speed_tier_rad_s": 0.30,
            "nbv_mode": "fisher_active",
            "reuse_slot_pose": False,
            "max_depth_mm": 0.0,
            "manip_phases": [],
            "min_self_clearance_mm": None,
            "min_motor_guard_clearance_mm": None,
            "min_workpiece_slot_clearance_mm": None,
            "limit_violations": 0,
            "collision_count": 0,
            "collision_detail": "",
            "summary": "尚未执行【① 感知并预演】",
        }

        self.sim = MuJoCoSimRuntime(studio_port=studio_port)
        self.sim.set_event_callback(self.log_event)
        self.sim.set_ros_mode(self.source == "ros2")
        self.ros = Ros2TelemetryBridge(on_joints_cb=self._on_ros_joints)
        if self.source == "ros2":
            self.ros.start()

        self.log_event("INFO", f"CS625 统一控制台已启动（模式={self.source}，安全默认不触动真机）")

    @staticmethod
    def _load_ft_limits_from_common() -> dict[str, float]:
        """Load authoritative KWR75 force/torque protection limits from config/tasks/common.yaml."""
        out = {
            "contact_warn_f_n": 25.0,
            "contact_hard_f_n": 55.0,
            "contact_warn_m_nm": 3.5,
            "contact_hard_m_nm": 13.5,
            "raw_warn_m_nm": 16.0,
            "raw_hard_m_nm": 17.5,
        }
        try:
            import yaml

            cfg = yaml.safe_load((REPO_ROOT / "config" / "tasks" / "common.yaml").read_text(encoding="utf-8")) or {}
            ig = cfg.get("insert_guard") or {}
            ia = cfg.get("insert_admittance") or {}
            out["contact_warn_f_n"] = float(ig.get("force_guard_n", out["contact_warn_f_n"]))
            out["contact_hard_f_n"] = float(ia.get("hard_delta_f_n", out["contact_hard_f_n"]))
            out["contact_warn_m_nm"] = float(ia.get("soft_relief_dm_nm", out["contact_warn_m_nm"]))
            out["contact_hard_m_nm"] = float(ia.get("hard_delta_m_nm", out["contact_hard_m_nm"]))
            out["raw_warn_m_nm"] = float(ia.get("soft_relief_m_raw_nm", out["raw_warn_m_nm"]))
            out["raw_hard_m_nm"] = float(ia.get("hard_m_raw_nm", out["raw_hard_m_nm"]))
        except Exception:  # noqa: BLE001
            pass
        return out

    def _on_ros_joints(self, q_rad: np.ndarray) -> None:
        if self.source == "ros2" and not self.sim.plan_replay_running:
            try:
                inferred = self.ros.inferred_carrying()
                carrying = self.carrying_workpiece if inferred is None else bool(inferred)
                span_mm = 292.0 if carrying else self.sim.gripper_span_mm
                self.sim.sync_from_ros_joints(q_rad, span_mm=span_mm, carrying=carrying)
            except Exception:
                pass

    def _run_real_gripper_bridge(
        self,
        command: str,
        value_mm: float | None = None,
        current: float | None = None,
        speed: float | None = None,
    ) -> dict[str, Any]:
        """Invoke physical HIBTOT gripper via fast TCP bridge :7500 -> PowerShell fallback (independent of robot E-stop)."""
        spd_val = float(speed) if speed is not None else (45.0 if (value_mm is not None and float(value_mm) <= 5.0) else 25.0)
        # Fast path: persistent TCP bridge on Windows host :7500 (<20 ms round-trip)
        try:
            import socket
            win_host = "127.0.0.1"
            try:
                for ln in pathlib.Path("/etc/resolv.conf").read_text(encoding="utf-8").splitlines():
                    if ln.strip().startswith("nameserver"):
                        win_host = ln.split()[1].strip()
                        break
            except Exception:
                pass
            if command == "grip" and value_mm is not None:
                cur_v = float(current) if current is not None else 0.1
                wire = f"grip {float(value_mm):.2f} {spd_val:.1f} {cur_v:.2f}\n"
            elif command in ("status", "init", "open", "close"):
                wire = f"{command}\n"
            else:
                wire = ""
            if wire:
                for host in ("127.0.0.1", win_host):
                    try:
                        with socket.create_connection((host, 7500), timeout=0.6) as sock:
                            sock.settimeout(8.0)
                            sock.sendall(wire.encode("ascii"))
                            raw = sock.recv(4096).decode("utf-8", "replace").strip()
                            if raw:
                                data = json.loads(raw.splitlines()[-1])
                                if isinstance(data, dict) and data.get("ok"):
                                    return data
                    except Exception:
                        continue
        except Exception:
            pass

        ps_exe = "powershell.exe"
        try:
            import sys as _sys
            if str(REPO_ROOT / "scripts") not in _sys.path:
                _sys.path.insert(0, str(REPO_ROOT / "scripts"))
            from wsl_win import powershell_path as _ps_path
            ps_exe = _ps_path() or "powershell.exe"
        except Exception:
            pass
        args = [
            ps_exe, "-NoProfile", "-ExecutionPolicy", "Bypass",
            "-File", r"C:\Users\Public\hitbot_cmd.ps1",
            "-Cmd", str(command),
        ]
        if value_mm is not None:
            args += ["-Value", f"{float(value_mm):.2f}"]
        if current is not None:
            args += ["-Current", f"{float(current):.2f}"]
        if command in ("grip", "close", "open"):
            args += ["-Speed", f"{spd_val:.1f}"]
        last_err = "no response from hitbot_cmd.ps1"
        for _ in range(2):
            try:
                out = subprocess.run(args, capture_output=True, timeout=20)
                stdout = (out.stdout or b"").decode("utf-8", "replace").strip()
                stderr = (out.stderr or b"").decode("utf-8", "replace").strip()
                lines = [ln.strip() for ln in stdout.splitlines() if ln.strip()]
                if lines:
                    data = json.loads(lines[-1])
                    if isinstance(data, dict) and data.get("ok"):
                        return data
                    last_err = str(data.get("error") if isinstance(data, dict) else lines[-1])
                else:
                    last_err = stderr or f"rc={out.returncode}"
            except Exception as exc:
                last_err = f"{type(exc).__name__}: {exc}"
            time.sleep(0.4)
        return {"ok": False, "error": f"HIBTOT 真机夹爪通信失败：{last_err}"}

    def log_event(self, level: str, msg: str) -> None:
        self.events.append({"ts": time.strftime("%H:%M:%S"), "level": level, "msg": msg})

    def append_console(self, line: str) -> None:
        self.console_lines.append(line.rstrip("\r\n"))

    def get_real_preview_gate_snapshot(self) -> dict[str, Any]:
        """Return live real-mode post-perception 3D preview gate status (15 min expiry, E-stop invalidation)."""
        g = dict(self.real_preview_gate)
        age_s = round(max(0.0, time.time() - float(g.get("verified_at_ts") or 0.0)), 1) if g.get("verified_at_ts") else None
        g["age_s"] = age_s
        if g.get("verdict") == "PASS":
            if self.estop_active:
                g["verdict"] = "BLOCK"
                g["ready"] = False
                g["summary"] = "急停已触发，预演校验已失效，请重新执行【① 感知并预演】"
            elif age_s is not None and age_s > 900.0:
                g["verdict"] = "STALE"
                g["ready"] = False
                g["summary"] = f"预演已过期（{age_s / 60.0:.1f} min > 15 min），请重新执行【① 感知并预演】"
            else:
                g["ready"] = True
        else:
            g["ready"] = False
        return g

    def _update_preview_gate_from_replay(self, info: dict[str, Any]) -> None:
        v = str(info.get("verdict") or "BLOCK")
        self.real_preview_gate.update({
            "ready": (v == "PASS" and not self.estop_active),
            "verdict": v,
            "verified_at_ts": float(info.get("verified_at_ts") or time.time()),
            "min_self_clearance_mm": info.get("min_self_clearance_mm"),
            "min_motor_guard_clearance_mm": info.get("min_motor_guard_clearance_mm"),
            "min_workpiece_slot_clearance_mm": info.get("min_workpiece_slot_clearance_mm"),
            "limit_violations": int(info.get("limit_violations") or 0),
            "collision_count": int(info.get("collision_count") or 0),
            "collision_detail": str(info.get("collision_detail") or ""),
            "summary": str(info.get("summary") or ""),
        })

    def _force_sync_ros_to_twin(self) -> bool:
        """Immediately push live ROS 2 joint angles into MuJoCo & Studio :8766 (eliminates zero-pose startup)."""
        if self.source != "ros2":
            return False
        snap = self.ros.snapshot()
        if not snap.get("js_fresh"):
            return False
        q_deg = snap.get("joints_deg")
        if not isinstance(q_deg, list) or len(q_deg) != 6:
            return False
        q_rad = np.radians(np.asarray(q_deg, dtype=float))
        inferred = snap.get("inferred_carrying")
        carrying = self.carrying_workpiece if inferred is None else bool(inferred)
        span_mm = 292.0 if carrying else self.sim.gripper_span_mm
        self.sim.sync_from_ros_joints(q_rad, span_mm=span_mm, carrying=carrying, force=True)
        return True

    def set_source(self, mode: str) -> dict[str, Any]:
        if mode not in ("sim", "ros2"):
            return {"ok": False, "error": "invalid source"}
        self.source = mode
        self.sim.set_ros_mode(mode == "ros2")
        if mode == "ros2":
            ok = self.ros.start()
            self._force_sync_ros_to_twin()
            self.log_event("INFO" if ok else "WARN", f"切换至真机 ROS 2 模式（rclpy={'在线' if ok else self.ros.error}）")
        else:
            self.log_event("INFO", "切换至 MuJoCo 仿真模式")
        return {"ok": True, "source": self.source, "ros_running": self.ros.running, "ros_error": self.ros.error}

    def start_subprocess(self, label: str, cmd: list[str], on_complete=None) -> tuple[bool, str]:
        with self._proc_lock:
            if self._proc is not None and self._proc.poll() is None:
                return False, f"已有命令正在运行：{self._proc_label}"
            self.append_console(f"$ {' '.join(cmd)}")
            try:
                env_sub = os.environ.copy()
                env_sub["CS625_ENABLE_CORRIDOR_OBSTACLE"] = "1" if self.corridor_obstacle_enabled else "0"
                proc = subprocess.Popen(
                    cmd,
                    cwd=str(REPO_ROOT),
                    env=env_sub,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    bufsize=1,
                    start_new_session=True,
                )
            except Exception as exc:  # noqa: BLE001
                self.append_console(f"[启动失败] {exc}")
                return False, str(exc)
            self._proc = proc
            self._proc_label = label
            self._proc_started_ts = time.time()
            self._proc_finished_elapsed = 0.0
            self._proc_last_err = ""
            self._proc_stopped_by_user = False
            self.log_event("INFO", f"启动命令：{label}")

            def _reader() -> None:
                t_started = time.time()
                assert proc.stdout is not None
                err_hint = ""
                for ln in proc.stdout:
                    self.append_console(ln)
                    s_ln = ln.strip()
                    # Skip raw pretty-printed JSON key-value lines such as `"failure_mode": "EXEC_FAILED",`
                    if s_ln.startswith('"') and '":' in s_ln:
                        continue
                    if any(
                        k in s_ln
                        for k in (
                            "MoveIt services are not available",
                            "ENVELOPE_REJECT",
                            "SAFETY_BLOCK",
                            "REFUSED",
                            "FAILED",
                            "ERROR",
                            "CONFLICT",
                            "ABORT:",
                        )
                    ):
                        err_hint = s_ln[:200]
                code = proc.wait()
                self._proc_finished_elapsed = round(max(0.0, time.time() - t_started), 1)
                self._proc_last_exit = int(code)
                self._proc_last_label = label
                self._proc_last_err = (
                    _extract_readable_phase_error(t_started, err_hint) if code != 0 else ""
                )
                if code != 0:
                    self._ros_recovery_pending = True
                elif self.source == "ros2" and not self.estop_active:
                    self._ros_recovery_pending = False
                self._proc_seq += 1
                # Append crisp end-of-run vision summary if measurement JSONs were updated during this run
                for tag_zh, fname in (("工件", "workpiece_latest.json"), ("插槽", "slot_latest.json")):
                    mp = REPO_ROOT / "runtime" / "measurements" / fname
                    try:
                        if mp.is_file() and mp.stat().st_mtime >= t_started - 1.0:
                            md = json.loads(mp.read_text(encoding="utf-8"))
                            rep = md.get("repeatability") or {}
                            c_mm = md.get("pose_base_centre_mm")
                            c_str = f"[{c_mm[0]:.1f}, {c_mm[1]:.1f}, {c_mm[2]:.1f}] mm" if isinstance(c_mm, list) and len(c_mm) == 3 else "—"
                            t_rep = rep.get("translation_mm", rep.get("translation_range_mm", "?"))
                            r_rep = rep.get("rotation_deg", rep.get("rotation_range_deg", "?"))
                            self.append_console(
                                f"[视觉汇总] {tag_zh}: verdict={md.get('verdict', '?')} "
                                f"覆盖率={float(md.get('coverage_median', 0.0)):.3f} "
                                f"重复性={t_rep}mm/{r_rep}° "
                                f"中心={c_str}"
                            )
                    except Exception:
                        pass
                self.append_console(f"[完成] {label} (exit={code})")
                self.log_event("INFO" if code == 0 else "WARN", f"命令结束：{label} (exit={code})")
                if on_complete is not None:
                    try:
                        on_complete(code, label)
                    except Exception as cb_exc:  # noqa: BLE001
                        self.log_event("WARN", f"预演后处理回调异常：{cb_exc}")

            threading.Thread(target=_reader, daemon=True).start()
            return True, "started"

    def stop_subprocess(self) -> bool:
        with self._proc_lock:
            if self._proc is not None and self._proc.poll() is None:
                self._proc_stopped_by_user = True
                self._ros_recovery_pending = True
                try:
                    os.killpg(os.getpgid(self._proc.pid), signal.SIGINT)
                except Exception:
                    self._proc.terminate()
                self.log_event("WARN", f"已发送 SIGINT 停止命令：{self._proc_label}")
                return True
            return False

    def is_proc_running(self) -> tuple[bool, str]:
        with self._proc_lock:
            running = self._proc is not None and self._proc.poll() is None
            return running, (self._proc_label if running else "")

    def _read_phase_timings(self) -> dict[str, dict[str, Any]]:
        """Read per-phase durations ONLY from logs produced during the current HMI session (no stale yesterday greens)."""
        if self.source != "ros2":
            return {}
        out: dict[str, dict[str, Any]] = {}
        for fname in ("phase_log_load.json", "phase_log_unload.json"):
            p = REPO_ROOT / "runtime" / fname
            if not p.is_file():
                continue
            try:
                if p.stat().st_mtime < self._server_started_ts:
                    continue
                rows = json.loads(p.read_text(encoding="utf-8"))
                if isinstance(rows, list):
                    for item in rows:
                        ph = str(item.get("phase") or "")
                        if not ph:
                            continue
                        out[ph] = {
                            "ok": bool(item.get("ok")),
                            "secs": round(float(item.get("secs") or 0.0), 1),
                            "plan_only": bool(item.get("plan_only", False)),
                        }
            except Exception:
                continue
        return out

    def sample_telemetry(self) -> dict[str, Any]:
        now_m = time.monotonic()
        hb_alive = (now_m - self.hand_guide_last_hb) <= 1.0

        ros_snap = self.ros.snapshot() if self.source == "ros2" else None
        drive_chans = detect_drive_channels()
        if self.source == "ros2" and ros_snap is not None:
            joints_deg = ros_snap["joints_deg"]
            efforts = ros_snap["joint_efforts_nm"]
            raw_ros_w = [float(v) for v in ros_snap["wrench_n_nm"]]
            wrench = [
                round(
                    raw_ros_w[i]
                    - (self.ros_ft_tare_offset[i] if self.ros_ft_tared else 0.0)
                    - (self.ros_ft_baseline[i] if self.ros_ft_baseline_on else 0.0),
                    3,
                )
                for i in range(6)
            ]
            zero6 = [0.0] * 6
            ft_stats = ros_snap["ft_stats"] or {"min": zero6, "max": zero6, "mean": zero6, "std": zero6, "frames": 0}
            ft_diag = ros_snap["ft_diag"]
            fc = ros_snap["force_state"] or {
                "state": "OFFLINE",
                "state_since": time.time(),
                "depth_mm": 0.0,
                "depth_target": 444.6,
                "theta_deg": 0.0,
                "theta_max_deg": 10.0,
                "off_x_mm": 0.0,
                "off_y_mm": 0.0,
                "rate_hz": 0.0,
                "latency_ms": 0.0,
                "protect_alive": False,
                "contact_class": "OFFLINE",
            }
            inferred_carry = ros_snap.get("inferred_carrying")
            if inferred_carry is not None:
                self.carrying_workpiece = bool(inferred_carry)
            carrying = self.carrying_workpiece
            # Strict real-hardware health: require live /joint_states + all 3 drive sockets + non-stale safety/robot mode!
            hw_online = bool(ros_snap["js_fresh"] and drive_chans >= 3 and not self.estop_active)
            s_mode = ros_snap.get("safety_mode")
            r_mode = ros_snap.get("robot_mode")
            safety_ok = hw_online and (s_mode in (None, 1))
            robot_ok = hw_online and (r_mode in (None, 7))
            ctrl_ok = hw_online
            ft_ok = bool(ros_snap["ft_fresh"])
            cam_info = ros_snap["camera_info"]
            tcp_xyz = list(self.sim.tcp_xyz_m) if ros_snap["js_fresh"] else [0.0, 0.0, 0.0]
            pivot_xyz = list(self.sim.pivot_xyz_m) if ros_snap["js_fresh"] else [0.0, 0.0, 0.0]
            sum_tau = round(sum(abs(float(v)) for v in efforts), 2) if ros_snap["js_fresh"] else 0.0
        else:
            # Ensure sim cell & dedicated OSMesa render thread initialized lazily
            if self.sim._cell is None:
                self.sim._ensure_cell()
            joints_deg = list(self.sim.joints_deg)
            efforts = list(self.sim.joint_efforts_nm)
            wrench = [round(float(v), 3) for v in self.sim.ext_wrench]
            ft_stats = self.sim.ft_statistics()
            ft_diag = {"rate_hz": 50.0, "bad": 0, "resyncs": 0, "frames": self.sim.ft_frames}
            fc = dict(self.sim.force_state)
            carrying = self.carrying_workpiece or self.sim.carrying_workpiece
            safety_ok = not self.estop_active
            robot_ok = not self.estop_active
            ctrl_ok = not self.estop_active
            ft_ok = True
            cam_info = {
                "source_label": "MuJoCo 仿真离屏相机（非真机）",
                "color_ok": True,
                "depth_ok": True,
                "overhead_ok": True,
                "resolution": "1280×800 / 960×720 (OSMesa HD)",
                "fps": self.sim._render_fps or 15.0,
                "depth_valid_pct": 98.5,
                "depth_median_m": 0.72,
                "fx_fy": "931.6 / 931.6 (仿真内参)",
                "last_stamp": time.strftime("%H:%M:%S"),
            }
            tcp_xyz = list(self.sim.tcp_xyz_m)
            pivot_xyz = list(self.sim.pivot_xyz_m)
            sum_tau = float(self.sim.sum_delta_tau_nm)

        if self.ft_recording:
            self.ft_record_rows.append([round(time.time(), 4)] + list(wrench))

        sum_tau_lim = 45.0 if carrying else 25.0
        payload_profile = "workpiece" if carrying else "empty"
        payload_mass_kg = 16.259 if carrying else 6.409
        j_limits_eff = list(JOINT_EFFORT_LIMITS_NM.values())
        effort_pcts = [round(abs(efforts[i]) / j_limits_eff[i] * 100.0, 1) for i in range(6)]
        f_norm = round(math.sqrt(sum(v * v for v in wrench[:3])), 2)
        m_norm = round(math.sqrt(sum(v * v for v in wrench[3:])), 3)
        rated = [500.0, 500.0, 700.0, 18.0, 18.0, 18.0]
        ft_pct_fs = [round(abs(wrench[i]) / rated[i] * 100.0, 2) for i in range(6)]

        hg_active = bool(self.hand_guide_armed and hb_alive and not self.estop_active and not carrying)
        proc_running, proc_label = self.is_proc_running()
        proc_elapsed = (
            round(max(0.0, time.time() - self._proc_started_ts), 1)
            if proc_running and self._proc_started_ts > 0.0
            else self._proc_finished_elapsed
        )
        phase_timings = self._read_phase_timings()
        if (now_m - self._dirty_cache_ts) >= 5.0:
            self._dirty_cache_ts = now_m
            try:
                from pipeline.safety_guards import check_dirty_safety_files
                self._dirty_cache_files = check_dirty_safety_files(REPO_ROOT)
            except Exception:  # noqa: BLE001
                self._dirty_cache_files = []

        return {
            "ts": round(time.time(), 3),
            "source": self.source,
            "dirty_safety_files": list(self._dirty_cache_files) if self.source == "ros2" else [],
            "four_gate": {
                "safety_normal": safety_ok,
                "robot_running": robot_ok,
                "arm_controller": ctrl_ok,
                "ft_connected": ft_ok,
                "safety_mode": ros_snap.get("safety_mode") if ros_snap else 1,
                "robot_mode": ros_snap.get("robot_mode") if ros_snap else 7,
            },
            "drive_channels": drive_chans,
            "env_model": read_environment_model(),
            "estop_active": self.estop_active,
            "carrying_workpiece": carrying,
            "payload_profile": payload_profile,
            "payload_mass_kg": payload_mass_kg,
            "ft_tared": self.ros_ft_tared if self.source == "ros2" else self.sim.ft_tared,
            "ft_baseline_on": self.ros_ft_baseline_on if self.source == "ros2" else self.sim.ft_baseline_on,
            "ft_recording": self.ft_recording,
            "ft_record_count": len(self.ft_record_rows),
            "hand_guide": {
                "armed": self.hand_guide_armed,
                "active": hg_active,
                "deadman_ok": hb_alive,
                "mode": self.hand_guide_mode,
                "speed_cap_m_s": 0.08,
            },
            "speed_tier_rad_s": self.speed_tier_rad_s,
            "corridor_obstacle_enabled": self.corridor_obstacle_enabled,
            "overhead_alert": dict((ros_snap or {}).get("overhead_alert") or {}) if self.source == "ros2" else {},
            "gripper_span_mm": self.sim.gripper_span_mm,
            "gripper_history": list(self.sim.gripper_history)[-80:],
            "obstacle_visible": self.sim.obstacle_visible,
            "demo_running": self.sim.demo_running,
            "demo_paused": self.sim.demo_paused,
            "demo_interrupted_phase": self.sim.demo_interrupted_phase,
            "demo_last_result": self.sim.demo_last_result,
            "plan_replay": dict(self.sim.plan_replay_info),
            "plan_available": self.sim.has_saved_plan(),
            "real_preview_gate": self.get_real_preview_gate_snapshot(),
            "proc_running": proc_running,
            "proc_label": proc_label,
            "proc_elapsed_s": proc_elapsed,
            "proc_seq": self._proc_seq,
            "proc_last_exit": self._proc_last_exit,
            "proc_last_label": self._proc_last_label,
            "proc_last_err": self._proc_last_err,
            "proc_stopped_by_user": self._proc_stopped_by_user,
            "ros_recovery_pending": self._ros_recovery_pending,
            "phase_timings": phase_timings,
            "mission_phase": self.sim.active_phase,
            "ft_limits": dict(self.ft_limits),
            "joints_deg": joints_deg,
            "joint_limits_deg": {k: list(v) for k, v in self.limits_deg.items()},
            "joint_efforts_nm": efforts,
            "joint_effort_limits_nm": j_limits_eff,
            "joint_effort_pcts": effort_pcts,
            "sum_tau_nm": sum_tau,
            "sum_tau_limit_nm": sum_tau_lim,
            "tcp_xyz_m": tcp_xyz,
            "pivot_xyz_m": pivot_xyz,
            "wrench_n_nm": wrench,
            "wrench_kg": [round(wrench[i] / 9.80665, 3) for i in range(3)],
            "ft_pct_fs": ft_pct_fs,
            "ft_stats": ft_stats,
            "ft_diag": ft_diag,
            "force_norm_n": f_norm,
            "torque_norm_nm": m_norm,
            "force_state": fc,
            "camera_info": cam_info,
            "studio_running": self.sim.is_studio_running(),
            "studio_url": f"http://127.0.0.1:{self.studio_port}/",
            "console_tail": list(self.console_lines)[-80:],
            "events": list(self.events)[-25:],
        }

    def close(self) -> None:
        self.stop_subprocess()
        self.ros.stop()
        self.sim.close()


def create_app(source: str = "sim", studio_port: int = 8766) -> Starlette:
    ctrl = HMIController(source=source, studio_port=studio_port)

    async def index(_req: Request):
        return FileResponse(STATIC_DIR / "index.html", headers={"Cache-Control": "no-store"})

    async def static_asset(req: Request):
        name = req.path_params.get("name", "")
        target = (STATIC_DIR / name).resolve()
        if not str(target).startswith(str(STATIC_DIR.resolve())) or not target.is_file():
            return Response("Not found", status_code=404)
        return FileResponse(target, headers={"Cache-Control": "no-store"})

    async def favicon(_req: Request):
        return Response(FAVICON_SVG, media_type="image/svg+xml")

    async def api_state(_req: Request):
        return JSONResponse(ctrl.sample_telemetry())

    async def api_catalog(req: Request):
        scope = req.query_params.get("scope", "load")
        return JSONResponse({
            "scope": scope,
            "phases": load_scope_phases(scope),
            "maintenance": {
                k: {kk: vv for kk, vv in v.items() if kk != "cmd"}
                for k, v in MAINTENANCE_ACTIONS.items()
            },
            "vision_measurements": read_vision_measurements(),
            "cpp_nodes": probe_cpp_nodes(),
            "recorded_poses": load_recorded_workpiece_poses(),
        })

    async def api_benchmarks(_req: Request):
        sim_dir = REPO_ROOT / "runtime" / "sim_mujoco"
        out: dict[str, Any] = {}
        for key, fname in (
            ("gate0", "gate0_report.json"),
            ("insertion", "insertion_benchmark_report.json"),
            ("nbv", "nbv_benchmark_report.json"),
            ("full_demo", "full_pipeline_demo_report.json"),
            ("hand_guide", "hand_guide_report.json"),
            ("digital_twin", "digital_twin_bench.json"),
            ("rl_ablation", "rl_variable_damping_report.json"),
            ("stress_rim_roll", "stress_rim_roll_20261225.json"),
            ("recorded_poses", "recorded_poses_report.json"),
        ):
            p = sim_dir / fname
            if not p.is_file() and key in ("rl_ablation", "stress_rim_roll"):
                for arch in (
                    "thesis_mujoco_benchmarks_20261225",
                    "thesis_mujoco_benchmarks_20261224",
                    "thesis_mujoco_benchmarks_20261222",
                    "thesis_mujoco_benchmarks_20261221",
                ):
                    for cand_name in (fname, "stress_rim_roll_20261224.json") if key == "stress_rim_roll" else (fname,):
                        cand = REPO_ROOT / "docs" / "evidence" / arch / cand_name
                        if cand.is_file():
                            p = cand
                            break
                    if p.is_file():
                        break
            if p.is_file():
                try:
                    data = json.loads(p.read_text(encoding="utf-8"))
                    if isinstance(data, dict):
                        data = {
                            k: v
                            for k, v in data.items()
                            if k not in ("trials", "nominal_trials", "free_trials") and not k.startswith("trials_")
                        }
                        # Trim bulky per-trial arrays inside nested RL report dicts for fast browser payload
                        for sub_k in (
                            "standard_rigid_al_n30",
                            "harsh_ood_unknown_floor_n30",
                            "wide_calib_error_n30",
                            "real_hardware_lag_n30",
                            "rim_collision_and_roll_n30",
                            "eccentric_y_binding_n30",
                        ):
                            if isinstance(data.get(sub_k), dict):
                                data[sub_k] = {
                                    sk: sv for sk, sv in data[sub_k].items() if not sk.startswith("trials_")
                                }
                    out[key] = data
                except Exception:  # noqa: BLE001
                    out[key] = None
            else:
                out[key] = None
        out["vision_measurements"] = read_vision_measurements()
        out["cpp_nodes"] = probe_cpp_nodes()
        return JSONResponse(out)

    async def api_mode(req: Request):
        body = await req.json()
        return JSONResponse(ctrl.set_source(str(body.get("source", "sim"))))

    async def api_stop(_req: Request):
        ctrl.estop_active = True
        if ctrl.source == "ros2":
            ctrl._ros_recovery_pending = True
        ctrl.hand_guide_armed = False
        ros_stop = ctrl.ros.emergency_stop_robot() if ctrl.source == "ros2" else {"ok": True, "actions": ["sim"]}
        ctrl.sim.stop_full_demo()
        ctrl.sim.stop_plan_replay()
        ctrl.stop_subprocess()
        ctrl.sim.active_phase = "STOPPED"
        ctrl.log_event(
            "ALARM",
            f"毫秒级全局急停触发 ({ros_stop.get('latency_ms', 0)} ms, {','.join(ros_stop.get('actions', []))})：已锁停实机轨迹并中止外部任务",
        )
        return JSONResponse({"ok": True, "estop_active": True, "ros_stop": ros_stop})

    async def api_reset_estop(_req: Request):
        ctrl.estop_active = False
        if ctrl.source == "sim" and ctrl.sim.active_phase == "STOPPED" and not ctrl.sim.demo_paused:
            ctrl.sim.active_phase = "IDLE"
        if ctrl.source == "ros2":
            ctrl.log_event("INFO", "已解除控制台软件急停；真机续跑前请核对四项健康状态或点击【重挂外部控制】")
        else:
            ctrl.log_event("INFO", "已解除软件急停（可选择【重新开始】或【复位场景】）")
        return JSONResponse({"ok": True, "estop_active": False})

    async def api_ft_tare(_req: Request):
        if ctrl.source == "ros2":
            rs = ctrl.ros.snapshot()
            if not rs.get("ft_fresh"):
                return JSONResponse({"ok": False, "error": "KWR75 传感器离线，无法归零"}, status_code=503)
            srv_ok, srv_msg = await asyncio.to_thread(ctrl.ros.call_ft_tare_service, 1.0)
            if srv_ok:
                ctrl.ros_ft_tared = True
                ctrl.ros_ft_tare_offset = [0.0] * 6
                ctrl.log_event("INFO", f"真机 KWR75 驱动已完成 TF 重力补偿归零（/ft_sensor/tare: {srv_msg}）")
                return JSONResponse({"ok": True, "ft_tared": True, "driver_tared": True, "offset": [0.0] * 6})
            off = [round(float(v), 3) for v in (rs.get("wrench_n_nm") or [0.0] * 6)]
            ctrl.ros_ft_tare_offset = off
            ctrl.ros_ft_tared = True
            ctrl.log_event("INFO", f"KWR75 已完成面板静止归零（Fz 偏置 {off[2]:.2f} N；未检出驱动 /ft_sensor/tare）")
            return JSONResponse({"ok": True, "ft_tared": True, "driver_tared": False, "offset": off})
        off = ctrl.sim.tare_ft()
        ctrl.log_event("INFO", f"KWR75 仿真已完成空载静止归零（Fz 偏置 {off[2]:.2f} N）")
        return JSONResponse({"ok": True, "ft_tared": True, "offset": off})

    async def api_ft_baseline(req: Request):
        body = await req.json()
        en = bool(body.get("enable", False))
        if ctrl.source == "ros2":
            rs = ctrl.ros.snapshot()
            if en and not rs.get("ft_fresh"):
                return JSONResponse({"ok": False, "error": "KWR75 传感器离线，无法采集基线"}, status_code=503)
            if en:
                rw = [float(v) for v in (rs.get("wrench_n_nm") or [0.0] * 6)]
                ctrl.ros_ft_baseline = [
                    round(rw[i] - (ctrl.ros_ft_tare_offset[i] if ctrl.ros_ft_tared else 0.0), 3) for i in range(6)
                ]
            ctrl.ros_ft_baseline_on = en
            ctrl.log_event("INFO", f"真机 KWR75 显示基线扣除已{'开启' if en else '关闭'}")
            return JSONResponse({"ok": True, "ft_baseline_on": en})
        ctrl.sim.set_baseline(en)
        ctrl.log_event("INFO", f"KWR75 自重基线扣除已{'开启' if en else '关闭'}")
        return JSONResponse({"ok": True, "ft_baseline_on": en})

    async def api_ft_record(req: Request):
        body = await req.json()
        action = str(body.get("action", "toggle"))
        if action == "start":
            ctrl.ft_record_rows.clear()
            ctrl.ft_recording = True
            ctrl.log_event("INFO", "开始录制 KWR75 六维力 CSV")
        elif action == "stop":
            ctrl.ft_recording = False
            ctrl.log_event("INFO", f"停止录制 KWR75 CSV（累计 {len(ctrl.ft_record_rows)} 帧）")
        return JSONResponse({"ok": True, "recording": ctrl.ft_recording, "rows": len(ctrl.ft_record_rows)})

    async def api_ft_csv(_req: Request):
        buf = io.StringIO()
        w = csv.writer(buf)
        w.writerow(["timestamp", "fx_n", "fy_n", "fz_n", "mx_nm", "my_nm", "mz_nm"])
        for row in list(ctrl.ft_record_rows):
            w.writerow(row)
        return Response(
            buf.getvalue(),
            media_type="text/csv",
            headers={"Content-Disposition": 'attachment; filename="kwr75_record.csv"'},
        )

    async def api_hand_guide_arm(req: Request):
        body = await req.json() if req.headers.get("content-type", "").startswith("application/json") else {}
        mode = str(body.get("mode", ctrl.hand_guide_mode))
        carrying = ctrl.carrying_workpiece or ctrl.sim.carrying_workpiece
        if ctrl.estop_active:
            return JSONResponse({"ok": False, "error": "急停激活中，拒绝启用柔顺拖拽"}, status_code=409)
        if carrying:
            ctrl.log_event("WARN", "拒绝柔顺拖拽：当前携带工件")
            return JSONResponse({"ok": False, "error": "空载硬锁：携带工件时严禁开启柔顺拖拽"}, status_code=409)
        is_tared = ctrl.ros_ft_tared if ctrl.source == "ros2" else ctrl.sim.ft_tared
        if not is_tared and mode == "kwr75_admittance":
            ctrl.log_event("WARN", "拒绝柔顺拖拽：KWR75 尚未静止归零")
            return JSONResponse({"ok": False, "error": "启用导纳拖拽前必须先执行空载归零（Tare）"}, status_code=409)
        ctrl.hand_guide_mode = mode
        ctrl.hand_guide_armed = True
        ctrl.log_event("INFO", f"柔顺拖拽已预备（{mode}），按住死人开关（>1 Hz）后方可拖动")
        return JSONResponse({"ok": True, "armed": True, "mode": mode})

    async def api_hand_guide_disarm(_req: Request):
        ctrl.hand_guide_armed = False
        ctrl.hand_guide_last_hb = 0.0
        ctrl.log_event("INFO", "柔顺拖拽已撤防")
        return JSONResponse({"ok": True, "armed": False})

    async def api_hand_guide_hb(_req: Request):
        if ctrl.hand_guide_armed and not ctrl.estop_active:
            ctrl.hand_guide_last_hb = time.monotonic()
            return JSONResponse({"ok": True, "active": True})
        return JSONResponse({"ok": False, "active": False}, status_code=409)

    async def api_hand_guide_push(req: Request):
        body = await req.json()
        if not ctrl.hand_guide_armed or ctrl.estop_active:
            return JSONResponse({"ok": False, "error": "请先预备拖拽并解除急停"}, status_code=409)
        ctrl.hand_guide_last_hb = time.monotonic()
        res = ctrl.sim.push_hand_guide_sim(
            float(body.get("fx", 0.0)), float(body.get("fy", 15.0)), float(body.get("fz", 0.0))
        )
        return JSONResponse(res, status_code=200 if res.get("ok") else 409)

    async def api_gripper_status(_req: Request):
        """Read live physical HIBTOT gripper span & init status (always operable during robot E-stop)."""
        if ctrl.source == "ros2":
            data = await asyncio.to_thread(ctrl._run_real_gripper_bridge, "status", None, None)
            if not data.get("ok"):
                return JSONResponse(
                    {"ok": False, "source": "ros2", "error": data.get("error", "夹爪离线")},
                    status_code=503,
                )
            motor_pos = float(data.get("position", data.get("position_mm", 0.0)) or 0.0)
            span_mm = round(240.0 + motor_pos, 2)
            ctrl.sim.gripper_span_mm = span_mm
            return JSONResponse({
                "ok": True,
                "source": "ros2",
                "gripper_span_mm": span_mm,
                "motor_mm": round(motor_pos, 2),
                "carrying_workpiece": ctrl.carrying_workpiece,
                "bridge_data": data,
            })
        return JSONResponse({
            "ok": True,
            "source": "sim",
            "gripper_span_mm": round(ctrl.sim.gripper_span_mm, 2),
            "motor_mm": round(max(0.0, ctrl.sim.gripper_span_mm - 240.0), 2),
            "carrying_workpiece": ctrl.carrying_workpiece or ctrl.sim.carrying_workpiece,
        })

    async def api_gripper_command(req: Request):
        """Gripper command handler: ALWAYS independent of robot E-stop/protective-stop!"""
        body = await req.json()
        cmd = str(body.get("cmd", "pos"))
        target_mm = float(body.get("span_mm", ctrl.sim.gripper_span_mm))
        allow_release = bool(body.get("allow_release", False))
        set_carrying = body.get("carrying_workpiece")
        if isinstance(set_carrying, bool):
            ctrl.carrying_workpiece = set_carrying
            ctrl.sim.carrying_workpiece = set_carrying

        carrying = ctrl.carrying_workpiece or ctrl.sim.carrying_workpiece
        if cmd == "init" and carrying:
            ctrl.log_event("ALARM", "已拦截工件在位时的夹爪初始化指令（防止全闭导致工件坠落）")
            return JSONResponse(
                {"ok": False, "error": "INTERLOCK_403: 工件在位时永久禁止夹爪初始化（init 会全闭导致坠落）"},
                status_code=403,
            )
        if not (240.0 <= target_mm <= 300.0):
            return JSONResponse({"ok": False, "error": "夹爪跨距需在 240.0–300.0 mm 范围内"}, status_code=400)
        # Single-source physical anti-drop guard (also checks live KWR75 |F| > 110 N in real mode)
        try:
            from pipeline.safety_guards import check_gripper_action_safe
            ft_live_n = None
            if ctrl.source == "ros2":
                rs = ctrl.ros.snapshot()
                if rs.get("ft_fresh"):
                    rw = rs.get("wrench_n_nm") or [0.0, 0.0, 0.0]
                    ft_live_n = math.sqrt(float(rw[0]) ** 2 + float(rw[1]) ** 2 + float(rw[2]) ** 2)
            act_token = "init" if cmd == "init" else f"pos:{max(0.0, target_mm - 240.0):.1f}"
            gv = check_gripper_action_safe(
                act_token,
                carrying=carrying,
                ft_force_n=ft_live_n,
                gripper_pos_mm=max(0.0, float(ctrl.sim.gripper_span_mm) - 240.0) if carrying else None,
                allow_release=allow_release,
            )
            if not gv.ok:
                ctrl.log_event("ALARM", gv.reason)
                return JSONResponse({"ok": False, "error": f"INTERLOCK_403: {gv.reason}"}, status_code=403)
        except Exception:  # noqa: BLE001
            pass
        if carrying and target_mm < 280.0 and not allow_release:
            ctrl.log_event("ALARM", f"已拦截带件不安全松爪指令（目标 {target_mm:.1f} mm）")
            return JSONResponse(
                {"ok": False, "error": "INTERLOCK_403: 携带工件时禁止松爪，请先确认托稳/落座并显式勾选防坠落解锁"},
                status_code=403,
            )

        if ctrl.source == "ros2":
            motor_mm = round(max(0.0, min(60.0, target_mm - 240.0)), 2)
            bridge_cmd = "init" if cmd == "init" else "grip"
            res = await asyncio.to_thread(
                ctrl._run_real_gripper_bridge,
                bridge_cmd,
                None if bridge_cmd == "init" else motor_mm,
                None if bridge_cmd == "init" else 0.1,
            )
            if not res.get("ok"):
                ctrl.log_event("ALARM", f"真机夹爪执行失败：{res.get('error')}")
                return JSONResponse(
                    {"ok": False, "real_bridge": True, "error": res.get("error", "真机夹爪失败")},
                    status_code=502,
                )
            reported_motor = res.get("position", res.get("position_mm"))
            actual = round(240.0 + float(reported_motor), 2) if reported_motor is not None else round(target_mm, 2)
            ctrl.sim.gripper_span_mm = actual
            if actual < 275.0:
                ctrl.carrying_workpiece = False
                ctrl.sim.carrying_workpiece = False
                ctrl.ros.publish_grasp_detached()
            ctrl.log_event("INFO", f"真机 HIBTOT 夹爪动作完成（独立于机械臂急停）：实测跨距 {actual:.1f} mm")
            return JSONResponse({
                "ok": True,
                "real_bridge": True,
                "gripper_span_mm": actual,
                "carrying_workpiece": ctrl.carrying_workpiece,
                "bridge_data": res,
            })

        actual = ctrl.sim.command_gripper(target_mm)
        if actual < 275.0:
            ctrl.carrying_workpiece = False
            ctrl.sim.carrying_workpiece = False
        ctrl.log_event("INFO", f"夹爪动作完成：当前跨距 {actual:.1f} mm")
        return JSONResponse({"ok": True, "real_bridge": False, "gripper_span_mm": actual, "carrying_workpiece": ctrl.carrying_workpiece})

    async def api_camera_action(req: Request):
        """Independent camera health/restart control (never blocked by robot E-stop)."""
        body = await req.json() if req.headers.get("content-type", "").startswith("application/json") else {}
        action = str(body.get("action", "health"))
        if action == "health":
            res = await asyncio.to_thread(
                subprocess.run,
                [sys.executable, str(REPO_ROOT / "scripts" / "camera_mode.py"), "health", "--expect", "modeling"],
                capture_output=True, text=True, cwd=str(REPO_ROOT), timeout=15,
            )
            out_txt = ((res.stdout or "") + (res.stderr or "")).strip()
            for ln in out_txt.splitlines()[-8:]:
                ctrl.append_console(ln)
            return JSONResponse({"ok": res.returncode == 0, "returncode": res.returncode, "output": out_txt[-1200:]})
        if action == "modeling":
            ok, msg = ctrl.start_subprocess(
                "启动腕部相机 modeling",
                [sys.executable, str(REPO_ROOT / "scripts" / "camera_mode.py"), "modeling"],
            )
            return JSONResponse({"ok": ok, "message": msg}, status_code=200 if ok else 409)
        return JSONResponse({"ok": False, "error": f"不支持的相机动作: {action}"}, status_code=400)

    async def api_storage_status(_req: Request):
        """Report runtime/experiments disk usage & active recorder status."""
        exp_root = REPO_ROOT / "runtime" / "experiments"
        total_mb = 0.0
        dir_count = 0
        if exp_root.is_dir():
            for p in exp_root.iterdir():
                if p.is_dir():
                    dir_count += 1
                    for root, _, files in os.walk(p):
                        for fn in files:
                            try:
                                total_mb += (pathlib.Path(root) / fn).stat().st_size / 1e6
                            except OSError:
                                pass
        rec_state = None
        st_path = REPO_ROOT / "runtime" / "recorder.state.json"
        if st_path.exists():
            try:
                rec_state = json.loads(st_path.read_text(encoding="utf-8"))
            except Exception:
                rec_state = None
        return JSONResponse({
            "ok": True,
            "experiments_dir_count": dir_count,
            "experiments_size_mb": round(total_mb, 1),
            "recorder_active": bool(rec_state),
            "recorder_state": rec_state,
        })

    # --- Live MuJoCo Demo (load / unload / full + real recorded poses), Obstacle, Preview & Live Studio :8766 ---
    async def api_sim_run_demo(req: Request):
        body = await req.json() if req.headers.get("content-type", "").startswith("application/json") else {}
        if ctrl.estop_active:
            return JSONResponse({"ok": False, "error": "急停激活中，请先解除急停"}, status_code=409)
        scope = str(body.get("scope", "load"))
        if scope not in ("load", "unload", "full"):
            scope = "load"
        vmax = float(np.clip(float(body.get("speed_tier_rad_s", ctrl.speed_tier_rad_s)), 0.05, 0.70))
        ctrl.speed_tier_rad_s = vmax
        obs = bool(body.get("inject_obstacle", True))
        pose_id = body.get("pose_id")
        ctrl_mode = str(body.get("controller_mode", "B"))
        if ctrl_mode not in ("B", "C_RL"):
            ctrl_mode = "B"
        real_lag = bool(body.get("real_lag_mirror", False))
        ok = ctrl.sim.start_full_demo(
            scope=scope,
            speed_rad_s=vmax,
            inject_obstacle=obs,
            pose_id=pose_id,
            controller_mode=ctrl_mode,
            real_lag_mirror=real_lag,
        )
        return JSONResponse(
            {"ok": ok, "running": ctrl.sim.demo_running, "scope": scope, "controller_mode": ctrl_mode},
            status_code=200 if ok else 409,
        )

    async def api_sim_stop_demo(_req: Request):
        ctrl.sim.stop_full_demo()
        ctrl.sim.stop_plan_replay()
        ctrl.log_event("WARN", "已停止仿真演示/3D 预演（可点击【重新开始】或【复位场景】）")
        return JSONResponse({"ok": True})

    async def api_sim_pause_demo(_req: Request):
        ok = ctrl.sim.pause_full_demo()
        return JSONResponse(
            {"ok": ok, "paused": ctrl.sim.demo_paused, "phase": ctrl.sim.active_phase},
            status_code=200 if ok else 409,
        )

    async def api_sim_resume_demo(_req: Request):
        if ctrl.estop_active:
            return JSONResponse({"ok": False, "error": "急停激活中，请先解除急停再继续"}, status_code=409)
        ok = ctrl.sim.resume_full_demo()
        return JSONResponse(
            {"ok": ok, "paused": ctrl.sim.demo_paused, "phase": ctrl.sim.active_phase},
            status_code=200 if ok else 409,
        )

    async def api_sim_reset_scene(req: Request):
        if ctrl.source != "sim":
            return JSONResponse({"ok": False, "error": "仅 MuJoCo 仿真模式支持场景复位"}, status_code=409)
        body = await req.json() if req.headers.get("content-type", "").startswith("application/json") else {}
        pose_id = body.get("pose_id")
        ctrl.estop_active = False
        res = await asyncio.to_thread(ctrl.sim.reset_scene, pose_id=pose_id)
        return JSONResponse({"ok": True, "estop_active": False, **res})

    async def api_sim_restart_demo(req: Request):
        if ctrl.source != "sim":
            return JSONResponse({"ok": False, "error": "仅 MuJoCo 仿真模式支持一键重新开始"}, status_code=409)
        body = await req.json() if req.headers.get("content-type", "").startswith("application/json") else {}
        scope = str(body.get("scope", ctrl.sim.demo_scope or "load"))
        if scope not in ("load", "unload", "full"):
            scope = "load"
        vmax = float(np.clip(float(body.get("speed_tier_rad_s", ctrl.speed_tier_rad_s)), 0.05, 0.70))
        ctrl.speed_tier_rad_s = vmax
        obs = bool(body.get("inject_obstacle", True))
        pose_id = body.get("pose_id")
        ctrl_mode = str(body.get("controller_mode", "B"))
        if ctrl_mode not in ("B", "C_RL"):
            ctrl_mode = "B"
        real_lag = bool(body.get("real_lag_mirror", False))
        ctrl.estop_active = False
        ok = await asyncio.to_thread(
            ctrl.sim.restart_full_demo,
            scope=scope,
            speed_rad_s=vmax,
            inject_obstacle=obs,
            pose_id=pose_id,
            controller_mode=ctrl_mode,
            real_lag_mirror=real_lag,
        )
        return JSONResponse(
            {"ok": ok, "running": ctrl.sim.demo_running, "scope": scope, "controller_mode": ctrl_mode},
            status_code=200 if ok else 409,
        )

    async def api_plan_replay(req: Request):
        body = await req.json() if req.headers.get("content-type", "").startswith("application/json") else {}
        spd = float(body.get("speed_mult", ctrl.sim.plan_replay_speed))
        res = ctrl.sim.start_plan_replay(speed_mult=spd, on_auto_return=ctrl._force_sync_ros_to_twin)
        return JSONResponse(res, status_code=200 if res.get("ok") else 404)

    async def api_plan_stop(_req: Request):
        ctrl.sim.stop_plan_replay()
        ctrl._force_sync_ros_to_twin()
        ctrl.log_event("INFO", "已停止 3D 预演动画，恢复实时姿态显示")
        return JSONResponse({"ok": True})

    async def api_sim_obstacle(req: Request):
        body = await req.json()
        vis = bool(body.get("visible", not ctrl.sim.obstacle_visible))
        ok = ctrl.sim.set_obstacle(vis)
        ctrl.log_event("INFO", f"跨桌走廊动态障碍已{'注入' if vis else '移除'}")
        return JSONResponse({"ok": ok, "obstacle_visible": ctrl.sim.obstacle_visible})

    async def api_studio_start(_req: Request):
        if ctrl.source == "ros2":
            ctrl._force_sync_ros_to_twin()
        res = await asyncio.to_thread(ctrl.sim.start_studio, ctrl.source == "ros2")
        if ctrl.source == "ros2":
            ctrl._force_sync_ros_to_twin()
        return JSONResponse(res, status_code=200 if res.get("ok") else 500)

    async def api_studio_stop(_req: Request):
        return JSONResponse(ctrl.sim.stop_studio())

    async def api_twin_preview(req: Request):
        body = await req.json() if req.headers.get("content-type", "").startswith("application/json") else {}
        vmax = float(np.clip(float(body.get("max_speed_rad_s", ctrl.speed_tier_rad_s)), 0.10, 0.70))
        target_q = body.get("target_joints_deg", [-15.0, -90.0, -110.0, -68.0, 90.0, -15.0])
        res = await asyncio.to_thread(ctrl.sim.preview_trajectory, target_q, vmax)
        prev = res["preview"]
        ctrl.log_event(
            "INFO" if prev["screen_passed"] else "WARN",
            f"运动前轨迹碰撞预演（{vmax:.2f} rad/s）：{'通过' if prev['screen_passed'] else '拒绝'}（耗时 {prev['duration_s']} s，碰撞步 {prev['collision_steps']}）",
        )
        return JSONResponse({"ok": prev["screen_passed"], **res})

    # --- Real / Sim run_task.py & Maintenance Runner ---
    async def api_mission_dry_run(req: Request):
        body = await req.json() if req.headers.get("content-type", "").startswith("application/json") else {}
        scope = str(body.get("scope", "load"))
        if scope not in ("load", "unload", "full"):
            scope = "load"
        world = str(body.get("world", "real" if ctrl.source == "ros2" else "sim"))
        if world not in ("sim", "real"):
            world = "sim"
        action = str(body.get("action", "dry-run"))
        if action not in ("dry-run", "plan-only", "confirm"):
            action = "dry-run"
        if action == "confirm" and world == "real" and not bool(body.get("confirmed", False)):
            return JSONResponse({"ok": False, "error": "真机确认执行必须勾选并提交显式二次确认"}, status_code=400)
        if action == "confirm" and world == "real" and scope in ("unload", "full"):
            msg = (
                "SAFETY_BLOCK_LEGACY_UNLOAD: 真机已禁止旧版开环 unload/full 取出流程（d2b_entrance_tilted 依赖静态 insert_tcp 易撞件）；"
                "带件取出请直接使用【一键退槽并放回桌面撤爪】。"
            )
            ctrl.log_event("WARN", msg)
            return JSONResponse({"ok": False, "error": msg}, status_code=400)

        # Fast (<100 ms) MoveIt availability check for real-mode plan-only / confirm (never hang 20 s!)
        if world == "real" and action in ("plan-only", "confirm"):
            if not ctrl.ros.running:
                ctrl.ros.start()
            mv_ok, mv_missing = await asyncio.to_thread(ctrl.ros.is_moveit_available)
            if not mv_ok:
                miss_txt = ", ".join(mv_missing[:3])
                msg = f"真机 MoveIt 服务未在线（缺少 {miss_txt}），请先运行 bash scripts/start_real_stack.sh 启动驱动与 MoveIt 后再执行"
                ctrl.log_event("WARN", msg)
                return JSONResponse({"ok": False, "error": msg, "missing_services": mv_missing}, status_code=503)

        speed_tier = float(body.get("speed_tier_rad_s", ctrl.speed_tier_rad_s))
        ctrl.speed_tier_rad_s = float(np.clip(speed_tier, 0.05, 0.70))
        ctrl_mode = str(body.get("controller_mode", "B"))
        if ctrl_mode not in ("B", "C_RL", "legacy"):
            ctrl_mode = "B"
        nbv_mode = str(body.get("nbv_mode", ctrl.nbv_mode or "fisher_active"))
        if nbv_mode not in ("fisher_active", "fisher_local", "station"):
            nbv_mode = "fisher_active"
        ctrl.nbv_mode = nbv_mode
        max_depth_mm = float(body.get("max_depth_mm", 0.0) or 0.0)
        reuse_slot_pose = bool(body.get("reuse_slot_pose", False))
        replay_speed = float(body.get("replay_speed_mult", ctrl.sim.plan_replay_speed))
        phases = body.get("phases")
        action_flag = "--dry-run" if action == "dry-run" else f"--{action}"
        cmd = [
            sys.executable, str(REPO_ROOT / "scripts" / "run_task.py"),
            "--scope", scope, "--mode", "efficient", "--world", world,
            "--nbv-mode", nbv_mode,
            "--force-controller", ctrl_mode, action_flag,
        ]
        if max_depth_mm > 0.0:
            cmd += ["--max-depth-mm", f"{max_depth_mm:.1f}"]
        if reuse_slot_pose:
            cmd.append("--reuse-slot-pose")
        if world == "real":
            real_cap = float(np.clip(speed_tier, 0.05, 0.30))
            if speed_tier > 0.30 + 1e-6:
                real_cap = 0.20
                ctrl.log_event("WARN", f"真机速度硬上限保护：所选 {speed_tier:.2f} rad/s 仅限仿真，已自动回落至默认安全档 0.20 rad/s")
            cmd += ["--max-joint-speed", f"{real_cap:.3f}"]
            if real_cap > 0.20 + 1e-6:
                # 所有者在控制台手动切到 0.30 档时显式放行空载 0.30（带件段仍硬锁 ≤ 0.20）
                cmd.append("--allow-fast-unloaded")
        if isinstance(phases, list) and phases:
            cmd += ["--phases", ",".join(str(p) for p in phases)]

        if action == "dry-run":
            res = subprocess.run(cmd, capture_output=True, text=True, cwd=str(REPO_ROOT), check=False)
            ok = res.returncode == 0
            for ln in (res.stdout or "").splitlines()[-40:]:
                ctrl.append_console(ln)
            ctrl.log_event("INFO" if ok else "WARN", f"配置检查 ({scope}/{world}/{ctrl_mode}): {'通过' if ok else '失败'}")
            return JSONResponse({
                "ok": ok,
                "speed_tier_rad_s": ctrl.speed_tier_rad_s,
                "command": " ".join(cmd),
                "output": res.stdout[-3000:],
                "stderr": res.stderr[-800:],
            })

        def _on_dry_plan_done(rc: int, _lbl: str) -> None:
            if rc != 0:
                return
            try:
                ver = ctrl.sim.verify_plan_file()
                if ver.get("ok"):
                    ctrl._update_preview_gate_from_replay(ver)
            except Exception:
                pass
            ctrl.sim.start_plan_replay(
                speed_mult=replay_speed,
                on_finish=ctrl._update_preview_gate_from_replay,
                on_auto_return=ctrl._force_sync_ros_to_twin,
            )

        on_done = _on_dry_plan_done if action == "plan-only" else None
        ok, msg = ctrl.start_subprocess(
            f"效率主线 ({scope}/{world}/{ctrl_mode}/{action})", cmd, on_complete=on_done
        )
        return JSONResponse({"ok": ok, "message": msg, "command": " ".join(cmd)}, status_code=200 if ok else 409)

    async def api_mission_plan_preview_only(req: Request):
        """Real-Mode Pure Offline 3D Preview: NEVER moves the physical arm (--plan-only only)."""
        body = await req.json() if req.headers.get("content-type", "").startswith("application/json") else {}
        if ctrl.estop_active:
            return JSONResponse({"ok": False, "error": "急停激活中，请先解除急停"}, status_code=409)
        if not ctrl.ros.running:
            ctrl.ros.start()
        mv_ok, mv_missing = await asyncio.to_thread(ctrl.ros.is_moveit_available)
        if not mv_ok:
            miss_txt = ", ".join(mv_missing[:3])
            msg = f"真机 MoveIt 服务未在线（缺少 {miss_txt}），纯离线 3D 预演也需要 MoveIt 规划服务；请先启动真机栈或切至 MuJoCo 仿真"
            ctrl.log_event("WARN", msg)
            return JSONResponse({"ok": False, "error": msg, "missing_services": mv_missing}, status_code=503)

        scope = str(body.get("scope", "load"))
        if scope not in ("load", "unload", "full"):
            scope = "load"
        speed_tier = float(body.get("speed_tier_rad_s", ctrl.speed_tier_rad_s))
        real_cap = float(np.clip(speed_tier, 0.05, 0.20 if scope == "unload" else 0.30))
        if speed_tier > 0.30 + 1e-6:
            real_cap = 0.20 if scope == "unload" else 0.30
        ctrl.speed_tier_rad_s = real_cap
        ctrl_mode = str(body.get("controller_mode", "B"))
        if ctrl_mode not in ("B", "C_RL", "legacy"):
            ctrl_mode = "B"
        nbv_mode = str(body.get("nbv_mode", ctrl.nbv_mode or "fisher_active"))
        if nbv_mode not in ("fisher_active", "fisher_local", "station"):
            nbv_mode = "fisher_active"
        ctrl.nbv_mode = nbv_mode
        max_depth_mm = float(body.get("max_depth_mm", 0.0) or 0.0)
        reuse_slot_pose = bool(body.get("reuse_slot_pose", False))
        replay_speed = float(body.get("replay_speed_mult", ctrl.sim.plan_replay_speed))

        all_phases = load_scope_phases(scope)
        manip_phases = [p["key"] for p in all_phases if p["group"] not in ("感知", "建模")]
        phases = body.get("phases")
        plan_phases = [str(p) for p in phases] if isinstance(phases, list) and phases else manip_phases

        cmd = [
            sys.executable, str(REPO_ROOT / "scripts" / "run_task.py"),
            "--scope", scope, "--mode", "efficient", "--world", "real",
            "--nbv-mode", nbv_mode, "--force-controller", ctrl_mode,
            "--plan-only", "--max-joint-speed", f"{real_cap:.3f}",
        ]
        if real_cap > 0.20 + 1e-6:
            cmd.append("--allow-fast-unloaded")
        if max_depth_mm > 0.0:
            cmd += ["--max-depth-mm", f"{max_depth_mm:.1f}"]
        if reuse_slot_pose:
            cmd.append("--reuse-slot-pose")
        if plan_phases:
            cmd += ["--phases", ",".join(plan_phases)]

        ctrl.real_preview_gate.update({
            "ready": False,
            "verdict": "RUNNING",
            "verified_at_ts": 0.0,
            "scope": scope,
            "controller_mode": ctrl_mode,
            "speed_tier_rad_s": real_cap,
            "nbv_mode": nbv_mode,
            "reuse_slot_pose": reuse_slot_pose,
            "max_depth_mm": max_depth_mm,
            "manip_phases": list(manip_phases),
            "collision_count": 0,
            "collision_detail": "",
            "summary": "纯离线 3D 预演规划中（不动真机，复用已有实测位姿）...",
        })

        def _on_plan_done(rc_p: int, _lbl_p: str) -> None:
            if rc_p != 0:
                ctrl.real_preview_gate.update({
                    "ready": False,
                    "verdict": "BLOCK",
                    "verified_at_ts": time.time(),
                    "summary": f"纯离线 3D 预演规划失败 (exit={rc_p})，若尚无实测位姿请先运行【① 动臂拍照并预演】",
                })
                return
            # Immediately audit the saved plan synchronously (~30 ms) so PASS unlocks Step ② right away!
            try:
                ver = ctrl.sim.verify_plan_file()
                if ver.get("ok"):
                    ctrl._update_preview_gate_from_replay(ver)
            except Exception:
                pass
            res_rp = ctrl.sim.start_plan_replay(
                speed_mult=replay_speed,
                on_finish=ctrl._update_preview_gate_from_replay,
                on_auto_return=ctrl._force_sync_ros_to_twin,
            )
            if not res_rp.get("ok"):
                ctrl.real_preview_gate.update({
                    "ready": False,
                    "verdict": "BLOCK",
                    "verified_at_ts": time.time(),
                    "summary": str(res_rp.get("error") or "3D 预演回放启动失败"),
                })

        ok, msg = ctrl.start_subprocess(
            f"纯离线 3D 预演（不动真机·{scope}/real/{ctrl_mode}）", cmd, on_complete=_on_plan_done
        )
        return JSONResponse(
            {"ok": ok, "message": msg, "command": " ".join(cmd), "moves_robot": False},
            status_code=200 if ok else 409,
        )

    async def api_mission_perceive_and_preview(req: Request):
        """Real-Mode Step ①: Perceive live workpiece/slot -> automatically plan-only manip -> 3D collision preview (PASS/BLOCK)."""
        body = await req.json() if req.headers.get("content-type", "").startswith("application/json") else {}
        if ctrl.estop_active:
            return JSONResponse({"ok": False, "error": "急停激活中，请先解除急停"}, status_code=409)
        scope = str(body.get("scope", "load"))
        if scope not in ("load", "unload", "full"):
            scope = "load"
        if scope in ("unload", "full"):
            msg = (
                "SAFETY_BLOCK_LEGACY_UNLOAD: 真机已禁止旧版开环 unload/full 取出流程；"
                "带件取出请直接使用【一键退槽并放回桌面撤爪】。"
            )
            ctrl.log_event("WARN", msg)
            return JSONResponse({"ok": False, "error": msg}, status_code=400)
        if not ctrl.ros.running:
            ctrl.ros.start()
        mv_ok, mv_missing = await asyncio.to_thread(ctrl.ros.is_moveit_available)
        if not mv_ok:
            miss_txt = ", ".join(mv_missing[:3])
            msg = f"真机 MoveIt 服务未在线（缺少 {miss_txt}），请先运行 bash scripts/start_real_stack.sh 启动驱动与 MoveIt"
            ctrl.log_event("WARN", msg)
            return JSONResponse({"ok": False, "error": msg, "missing_services": mv_missing}, status_code=503)
        speed_tier = float(body.get("speed_tier_rad_s", ctrl.speed_tier_rad_s))
        real_cap = float(np.clip(speed_tier, 0.05, 0.20 if scope == "unload" else 0.30))
        if speed_tier > 0.30 + 1e-6:
            real_cap = 0.20 if scope == "unload" else 0.30
        ctrl.speed_tier_rad_s = real_cap
        ctrl_mode = str(body.get("controller_mode", "B"))
        if ctrl_mode not in ("B", "C_RL", "legacy"):
            ctrl_mode = "B"
        nbv_mode = str(body.get("nbv_mode", ctrl.nbv_mode or "fisher_active"))
        if nbv_mode not in ("fisher_active", "fisher_local", "station"):
            nbv_mode = "fisher_active"
        ctrl.nbv_mode = nbv_mode
        max_depth_mm = float(body.get("max_depth_mm", 0.0) or 0.0)
        reuse_slot_pose = bool(body.get("reuse_slot_pose", False))
        replay_speed = float(body.get("replay_speed_mult", ctrl.sim.plan_replay_speed))

        all_phases = load_scope_phases(scope)
        percept_phases = [
            p["key"] for p in all_phases
            if p["group"] in ("感知", "建模") and not (reuse_slot_pose and p["key"] == "observe:slot_fine")
        ]
        manip_phases = [p["key"] for p in all_phases if p["group"] not in ("感知", "建模")]

        def _base_cmd(action_flag: str, ph_list: list[str]) -> list[str]:
            c = [
                sys.executable, str(REPO_ROOT / "scripts" / "run_task.py"),
                "--scope", scope, "--mode", "efficient", "--world", "real",
                "--nbv-mode", nbv_mode, "--force-controller", ctrl_mode,
                action_flag, "--max-joint-speed", f"{real_cap:.3f}",
            ]
            if real_cap > 0.20 + 1e-6:
                c.append("--allow-fast-unloaded")
            if max_depth_mm > 0.0:
                c += ["--max-depth-mm", f"{max_depth_mm:.1f}"]
            if reuse_slot_pose:
                c.append("--reuse-slot-pose")
            if ph_list:
                c += ["--phases", ",".join(ph_list)]
            return c

        ctrl.real_preview_gate.update({
            "ready": False,
            "verdict": "RUNNING",
            "verified_at_ts": 0.0,
            "scope": scope,
            "controller_mode": ctrl_mode,
            "speed_tier_rad_s": real_cap,
            "nbv_mode": nbv_mode,
            "reuse_slot_pose": reuse_slot_pose,
            "max_depth_mm": max_depth_mm,
            "manip_phases": list(manip_phases),
            "collision_count": 0,
            "collision_detail": "",
            "summary": "① 正在执行现场感知并在完成后自动生成 3D 抓插预演...",
        })

        plan_cmd = _base_cmd("--plan-only", manip_phases)

        def _launch_plan_and_replay() -> tuple[bool, str]:
            def _on_plan_done(rc_p: int, _lbl_p: str) -> None:
                if rc_p != 0:
                    ctrl.real_preview_gate.update({
                        "ready": False,
                        "verdict": "BLOCK",
                        "verified_at_ts": time.time(),
                        "summary": f"抓插规划失败 (exit={rc_p})，已锁定执行按钮",
                    })
                    return
                # Immediately audit saved plan synchronously so Step ② unlocks right away without waiting for animation
                try:
                    ver = ctrl.sim.verify_plan_file()
                    if ver.get("ok"):
                        ctrl._update_preview_gate_from_replay(ver)
                except Exception:
                    pass
                res_rp = ctrl.sim.start_plan_replay(
                    speed_mult=replay_speed,
                    on_finish=ctrl._update_preview_gate_from_replay,
                    on_auto_return=ctrl._force_sync_ros_to_twin,
                )
                if not res_rp.get("ok"):
                    ctrl.real_preview_gate.update({
                        "ready": False,
                        "verdict": "BLOCK",
                        "verified_at_ts": time.time(),
                        "summary": str(res_rp.get("error") or "3D 预演回放启动失败"),
                    })

            return ctrl.start_subprocess(
                f"① 抓插轨迹 3D 预演规划 ({scope}/real/{ctrl_mode})", plan_cmd, on_complete=_on_plan_done
            )

        if percept_phases:
            percept_cmd = _base_cmd("--confirm", percept_phases)

            def _on_percept_done(rc_obs: int, _lbl_obs: str) -> None:
                if rc_obs != 0:
                    ctrl.real_preview_gate.update({
                        "ready": False,
                        "verdict": "BLOCK",
                        "verified_at_ts": time.time(),
                        "summary": f"现场感知未通过 (exit={rc_obs})，已中止后续抓插预演",
                    })
                    return
                ctrl.log_event("INFO", "现场感知完成，自动衔接 MoveIt 抓插轨迹规划与 3D 碰撞预演...")
                _launch_plan_and_replay()

            ok, msg = ctrl.start_subprocess(
                f"① 感知并预演·视觉采集 ({scope}/real/{nbv_mode})", percept_cmd, on_complete=_on_percept_done
            )
            return JSONResponse(
                {"ok": ok, "message": msg, "percept_phases": percept_phases, "manip_phases": manip_phases},
                status_code=200 if ok else 409,
            )

        ok, msg = _launch_plan_and_replay()
        return JSONResponse(
            {"ok": ok, "message": msg, "percept_phases": [], "manip_phases": manip_phases},
            status_code=200 if ok else 409,
        )

    async def api_mission_execute_after_preview(req: Request):
        """Real-Mode Step ②: Execute ONLY manipulation phases after verified PASS 3D preview (409 hard interlock otherwise)."""
        body = await req.json() if req.headers.get("content-type", "").startswith("application/json") else {}
        if ctrl.estop_active:
            return JSONResponse({"ok": False, "error": "急停激活中，禁止执行抓插"}, status_code=409)
        if not bool(body.get("confirmed", False)):
            return JSONResponse({"ok": False, "error": "真机执行抓插必须提交显式二次确认"}, status_code=400)
        gate = ctrl.get_real_preview_gate_snapshot()
        if not gate.get("ready"):
            return JSONResponse(
                {
                    "ok": False,
                    "error": f"PREVIEW_GATE_BLOCKED ({gate.get('verdict')}): {gate.get('summary') or '请先完成【① 感知并预演】并确认 3D 碰撞检查 PASS'}",
                    "gate": gate,
                },
                status_code=409,
            )
        if not ctrl.ros.running:
            ctrl.ros.start()
        mv_ok, mv_missing = await asyncio.to_thread(ctrl.ros.is_moveit_available)
        if not mv_ok:
            miss_txt = ", ".join(mv_missing[:3])
            msg = f"真机 MoveIt 服务未在线（缺少 {miss_txt}），请先启动真机栈"
            ctrl.log_event("WARN", msg)
            return JSONResponse({"ok": False, "error": msg, "missing_services": mv_missing}, status_code=503)

        scope = str(gate.get("scope") or body.get("scope") or "load")
        if scope in ("unload", "full"):
            msg = (
                "SAFETY_BLOCK_LEGACY_UNLOAD: 真机已禁止旧版开环 unload/full 取出流程；"
                "带件取出请直接使用【一键退槽并放回桌面撤爪】。"
            )
            ctrl.log_event("WARN", msg)
            return JSONResponse({"ok": False, "error": msg}, status_code=400)
        ctrl_mode = str(gate.get("controller_mode") or body.get("controller_mode") or "B")
        nbv_mode = str(gate.get("nbv_mode") or ctrl.nbv_mode or "fisher_active")
        real_cap = float(np.clip(float(gate.get("speed_tier_rad_s") or 0.20), 0.05, 0.30))
        max_depth_mm = float(gate.get("max_depth_mm") or 0.0)
        allow_release = bool(body.get("allow_release", False))
        manip_phases = list(gate.get("manip_phases") or [])
        if not manip_phases:
            manip_phases = [p["key"] for p in load_scope_phases(scope) if p["group"] not in ("感知", "建模")]

        cmd = [
            sys.executable, str(REPO_ROOT / "scripts" / "run_task.py"),
            "--scope", scope, "--mode", "efficient", "--world", "real",
            "--nbv-mode", nbv_mode, "--force-controller", ctrl_mode,
            "--confirm", "--max-joint-speed", f"{real_cap:.3f}",
            "--phases", ",".join(manip_phases),
        ]
        if real_cap > 0.20 + 1e-6:
            cmd.append("--allow-fast-unloaded")
        if max_depth_mm > 0.0:
            cmd += ["--max-depth-mm", f"{max_depth_mm:.1f}"]
        if allow_release:
            cmd.append("--allow-release")

        ctrl.sim.stop_plan_replay()
        rel_tag = "+自动松爪" if allow_release else ""
        ok, msg = ctrl.start_subprocess(f"② 确认执行抓插{rel_tag} ({scope}/real/{ctrl_mode})", cmd)
        if ok:
            ctrl.real_preview_gate["ready"] = False
            ctrl.real_preview_gate["verdict"] = "CONSUMED"
            ctrl.real_preview_gate["summary"] = (
                "已按本次预演结果下发抓插执行（含 --allow-release 落座自动松爪撤回）"
                if allow_release
                else "已按本次预演结果下发抓插执行（落座默认保持夹持）"
            )
        return JSONResponse(
            {"ok": ok, "message": msg, "allow_release": allow_release, "command": " ".join(cmd)},
            status_code=200 if ok else 409,
        )

    async def api_task_stop(_req: Request):
        ros_stop = ctrl.ros.emergency_stop_robot() if ctrl.source == "ros2" else {"ok": True, "actions": ["sim"]}
        stopped = ctrl.stop_subprocess()
        return JSONResponse({"ok": True, "stopped": stopped, "ros_stop": ros_stop})

    async def api_vision_capture_overhead_bg(_req: Request):
        """Capture clean empty wooden-table background via `/overhead_usb/capture_background` (fail-fast when offline)."""
        if ctrl.source != "ros2":
            return JSONResponse(
                {"ok": False, "error": "当前为 MuJoCo 仿真模式，请先切换至【真机 ROS 2】后再采集顶置空桌背景"},
                status_code=400,
            )
        if not ctrl.ros.running:
            ctrl.ros.start()
        ok, msg = await asyncio.to_thread(ctrl.ros.call_overhead_capture_bg, 1.5)
        if not ok:
            err = f"顶置相机采背景失败（顶置节点未在线或超时：{msg}），请确认 overhead_usb_observer_node 已运行"
            ctrl.log_event("WARN", err)
            return JSONResponse({"ok": False, "error": err, "detail": msg}, status_code=503)
        ctrl.log_event("INFO", f"已触发顶置 USB 采空桌背景（{msg}）")
        return JSONResponse({"ok": True, "message": f"已触发采空桌背景，下一帧自动锁存并消除 BG_TINT（{msg}）"})

    async def api_vision_corridor_obstacle(req: Request):
        """Toggle corridor dynamic-obstacle avoidance in both overhead C++17 node and run_pick_and_place env."""
        body = await req.json() if req.headers.get("content-type", "").startswith("application/json") else {}
        enabled = bool(body.get("enabled", True))
        ctrl.corridor_obstacle_enabled = enabled
        ros_synced = False
        ros_msg = "sim_mode"
        if ctrl.source == "ros2":
            if not ctrl.ros.running:
                ctrl.ros.start()
            ros_synced, ros_msg = await asyncio.to_thread(ctrl.ros.call_overhead_set_corridor_enabled, enabled, 1.0)
        ctrl.log_event(
            "INFO",
            f"走廊障碍避让已{'开启' if enabled else '关闭'}（ROS节点同步={ros_synced}）",
        )
        return JSONResponse({
            "ok": True,
            "enabled": enabled,
            "ros_synced": ros_synced,
            "ros_message": ros_msg,
        })

    async def api_console_clear(_req: Request):
        ctrl.console_lines.clear()
        ctrl.events.clear()
        return JSONResponse({"ok": True})

    async def api_maintenance_run(req: Request):
        body = await req.json()
        key = str(body.get("action", ""))
        spec = MAINTENANCE_ACTIONS.get(key)
        if spec is None:
            return JSONResponse({"ok": False, "error": f"未知维护动作: {key}"}, status_code=400)
        if spec.get("confirm_needed") and not bool(body.get("confirmed", False)):
            return JSONResponse({"ok": False, "error": f"{spec['label']} 涉及真机或状态修改，需显式确认"}, status_code=400)
        ok, msg = ctrl.start_subprocess(spec["label"], list(spec["cmd"]))
        return JSONResponse({"ok": ok, "message": msg}, status_code=200 if ok else 409)

    # --- Live Multi-View JPEG Snapshot & MJPEG Streams ---
    async def snapshot_sim(req: Request):
        cam = req.path_params.get("cam", "overview")
        if cam not in ("overview", "wrist", "overhead"):
            cam = "overview"
        jpg = await asyncio.to_thread(ctrl.sim.get_jpeg_frame, cam)
        return Response(jpg, media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    async def stream_sim(req: Request):
        cam = req.path_params.get("cam", "overview")
        if cam not in ("overview", "wrist", "overhead"):
            cam = "overview"

        async def _gen():
            while True:
                jpg = await asyncio.to_thread(ctrl.sim.get_jpeg_frame, cam)
                if jpg:
                    yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n"
                await asyncio.sleep(0.08)

        return StreamingResponse(_gen(), media_type="multipart/x-mixed-replace; boundary=frame")

    async def snapshot_ros_cam(req: Request):
        which = req.path_params.get("cam", "wrist")
        if which == "overhead":
            jpg, _ = ctrl.ros.get_overhead_jpeg()
        else:
            jpg, _ = ctrl.ros.get_wrist_jpeg()
        return Response(jpg, media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    async def snapshot_vision_overlay(req: Request):
        target = req.path_params.get("target", "workpiece")
        if target not in ("workpiece", "slot"):
            target = "workpiece"
        ov_path = REPO_ROOT / "runtime" / "measurements" / f"{target}_overlay.jpg"
        if ov_path.is_file():
            return Response(ov_path.read_bytes(), media_type="image/jpeg", headers={"Cache-Control": "no-store"})
        from cs625_hmi.ros_bridge import make_offline_status_jpeg
        placeholder = make_offline_status_jpeg(
            f"6-DOF OVERLAY ({target.upper()})",
            f"Waiting for runtime/measurements/{target}_overlay.jpg",
        )
        return Response(placeholder, media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    async def ws_telemetry(ws: WebSocket):
        await ws.accept()
        try:
            while True:
                await ws.send_json(ctrl.sample_telemetry())
                await asyncio.sleep(0.06)  # ~16-20 Hz smooth stream
        except WebSocketDisconnect:
            pass

    @asynccontextmanager
    async def lifespan(_app):
        try:
            yield
        finally:
            ctrl.close()

    return Starlette(
        routes=[
            Route("/", index),
            Route("/favicon.ico", favicon),
            Route("/api/state", api_state),
            Route("/api/catalog", api_catalog),
            Route("/api/benchmarks", api_benchmarks),
            Route("/api/mode", api_mode, methods=["POST"]),
            Route("/api/stop", api_stop, methods=["POST"]),
            Route("/api/reset_estop", api_reset_estop, methods=["POST"]),
            Route("/api/ft/tare", api_ft_tare, methods=["POST"]),
            Route("/api/ft/baseline", api_ft_baseline, methods=["POST"]),
            Route("/api/ft/record", api_ft_record, methods=["POST"]),
            Route("/api/ft/csv", api_ft_csv),
            Route("/api/hand_guide/arm", api_hand_guide_arm, methods=["POST"]),
            Route("/api/hand_guide/disarm", api_hand_guide_disarm, methods=["POST"]),
            Route("/api/hand_guide/heartbeat", api_hand_guide_hb, methods=["POST"]),
            Route("/api/hand_guide/push", api_hand_guide_push, methods=["POST"]),
            Route("/api/gripper/status", api_gripper_status),
            Route("/api/gripper/command", api_gripper_command, methods=["POST"]),
            Route("/api/camera/action", api_camera_action, methods=["POST"]),
            Route("/api/vision/capture_overhead_bg", api_vision_capture_overhead_bg, methods=["POST"]),
            Route("/api/vision/corridor_obstacle", api_vision_corridor_obstacle, methods=["POST"]),
            Route("/api/storage/status", api_storage_status),
            Route("/api/sim/run_demo", api_sim_run_demo, methods=["POST"]),
            Route("/api/sim/stop_demo", api_sim_stop_demo, methods=["POST"]),
            Route("/api/sim/pause_demo", api_sim_pause_demo, methods=["POST"]),
            Route("/api/sim/resume_demo", api_sim_resume_demo, methods=["POST"]),
            Route("/api/sim/reset_scene", api_sim_reset_scene, methods=["POST"]),
            Route("/api/sim/restart_demo", api_sim_restart_demo, methods=["POST"]),
            Route("/api/plan/replay", api_plan_replay, methods=["POST"]),
            Route("/api/plan/stop", api_plan_stop, methods=["POST"]),
            Route("/api/sim/obstacle", api_sim_obstacle, methods=["POST"]),
            Route("/api/studio/start", api_studio_start, methods=["POST"]),
            Route("/api/studio/stop", api_studio_stop, methods=["POST"]),
            Route("/api/mission/dry_run", api_mission_dry_run, methods=["POST"]),
            Route("/api/mission/plan_preview_only", api_mission_plan_preview_only, methods=["POST"]),
            Route("/api/mission/perceive_and_preview", api_mission_perceive_and_preview, methods=["POST"]),
            Route("/api/mission/execute_after_preview", api_mission_execute_after_preview, methods=["POST"]),
            Route("/api/task/stop", api_task_stop, methods=["POST"]),
            Route("/api/console/clear", api_console_clear, methods=["POST"]),
            Route("/api/maintenance/run", api_maintenance_run, methods=["POST"]),
            Route("/api/twin/preview", api_twin_preview, methods=["POST"]),
            Route("/snapshot/sim/{cam}", snapshot_sim),
            Route("/stream/sim/{cam}", stream_sim),
            Route("/snapshot/ros/camera", snapshot_ros_cam),
            Route("/snapshot/ros/{cam}", snapshot_ros_cam),
            Route("/snapshot/vision/overlay/{target}", snapshot_vision_overlay),
            WebSocketRoute("/ws/telemetry", ws_telemetry),
            Route("/static/{name:path}", static_asset),
        ],
        lifespan=lifespan,
    )


def main(argv: list[str] | None = None) -> int:
    import uvicorn

    ap = argparse.ArgumentParser(description="CS625 Unified Dual-Mode Industrial Web HMI (port 7800)")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=7800)
    ap.add_argument("--source", choices=("sim", "ros2"), default="sim")
    ap.add_argument("--studio-port", type=int, default=8766)
    args = ap.parse_args(argv)

    app = create_app(source=args.source, studio_port=args.studio_port)
    uvicorn.run(app, host=args.host, port=args.port, log_level="info")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
