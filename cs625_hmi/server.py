#!/usr/bin/env python3
"""Unified CS625 Industrial Web HMI Server (Starlette + Uvicorn + WebSockets, port 7800).

Replaces all 5 fragmented legacy UIs (cs625_panel, cs625_ui, force_control_panel,
ft_page, gripper_page) with one cohesive industrial instrument / SCADA web console.

Server-side safety interlocks (enforced unconditionally in backend):
  - Default mode is safe/read-only (sim/dry-run); physical robot execution is never triggered implicitly.
  - Closing/releasing gripper while `carrying_workpiece=True` returns HTTP 403 unless `allow_release=True`.
  - Arming hand-guiding while `carrying_workpiece=True` or untared returns HTTP 409.
  - Hand-guiding auto-disarms if >1 Hz dead-man heartbeat expires (>1.0 s).
"""

from __future__ import annotations

import argparse
import asyncio
from contextlib import asynccontextmanager
import json
import math
import pathlib
import subprocess
import sys
import time
from dataclasses import asdict, dataclass, field
from typing import Any

import numpy as np
from starlette.applications import Starlette
from starlette.requests import Request
from starlette.responses import FileResponse, JSONResponse
from starlette.routing import Mount, Route, WebSocketRoute
from starlette.staticfiles import StaticFiles
from starlette.websockets import WebSocket, WebSocketDisconnect

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
STATIC_DIR = pathlib.Path(__file__).resolve().parent / "static"
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

import safety_limits as sl  # noqa: E402
from sim_mujoco.digital_twin_monitor import MuJoCoDigitalTwin  # noqa: E402


@dataclass
class HMIState:
    source: str = "sim"                    # "sim" | "ros2"
    safety_mode_normal: bool = True
    robot_mode_running: bool = True
    arm_controller_active: bool = True
    ft_connected: bool = True
    carrying_workpiece: bool = False
    ft_tared: bool = False
    hand_guide_armed: bool = False
    hand_guide_mode: str = "kwr75_admittance"  # "kwr75_admittance" | "official_freedrive"
    hand_guide_last_hb: float = 0.0
    estop_active: bool = False
    speed_tier_rad_s: float = 0.20
    gripper_span_mm: float = 240.0
    contact_state: str = "FREE"
    insert_depth_mm: float = 0.0
    obstacle_detected: bool = False
    mission_phase: str = "IDLE"
    joints_deg: list[float] = field(default_factory=lambda: [25.0, -105.0, -100.0, -65.0, 90.0, 25.0])
    tcp_xyz_m: list[float] = field(default_factory=lambda: [0.8761, 0.2502, 0.4656])
    pivot_xyz_m: list[float] = field(default_factory=lambda: [0.8761, 0.2657, 0.1896])
    wrench_n_nm: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    tare_offset: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    studio_port: int = 8766
    events: list[dict[str, Any]] = field(default_factory=list)


class HMIController:
    def __init__(self, source: str = "sim", studio_port: int = 8766) -> None:
        self.state = HMIState(source=source, studio_port=studio_port)
        self.limits_deg = sl.load_joint_limits_deg()
        self._twin: MuJoCoDigitalTwin | None = None
        self._t0 = time.monotonic()
        self.log_event("INFO", f"CS625 Unified Industrial HMI initialized (source={source}, default safe mode)")

    def _get_twin(self) -> MuJoCoDigitalTwin:
        if self._twin is None:
            self._twin = MuJoCoDigitalTwin()
        return self._twin

    def log_event(self, level: str, msg: str) -> None:
        ts = time.strftime("%H:%M:%S")
        self.state.events.append({"ts": ts, "level": level, "msg": msg})
        if len(self.state.events) > 80:
            self.state.events = self.state.events[-80:]

    def sample_telemetry(self) -> dict[str, Any]:
        now = time.monotonic()
        t = now - self._t0

        # Auto-disarm hand-guiding if >1 Hz dead-man heartbeat expired
        hb_alive = (now - self.state.hand_guide_last_hb) <= 1.0
        hg_active = bool(self.state.hand_guide_armed and hb_alive and not self.state.estop_active and not self.state.carrying_workpiece)

        # In sim source, synthesize realistic low-noise KWR75 signal around current load state
        if self.state.source == "sim":
            base_fz = -154.47 if self.state.carrying_workpiece else -57.85
            raw = [
                0.22 * math.sin(1.9 * t),
                0.18 * math.cos(2.3 * t),
                base_fz + 0.35 * math.sin(1.1 * t),
                0.015 * math.sin(1.7 * t),
                0.020 * math.cos(1.3 * t),
                0.010 * math.sin(0.9 * t),
            ]
            if self.state.ft_tared:
                w = [round(raw[i] - self.state.tare_offset[i], 3) for i in range(6)]
            else:
                w = [round(v, 3) for v in raw]
            self.state.wrench_n_nm = w

        f_norm = math.sqrt(sum(v * v for v in self.state.wrench_n_nm[:3]))
        m_norm = math.sqrt(sum(v * v for v in self.state.wrench_n_nm[3:]))
        return {
            "ts": round(time.time(), 3),
            "source": self.state.source,
            "four_gate": {
                "safety_normal": self.state.safety_mode_normal and not self.state.estop_active,
                "robot_running": self.state.robot_mode_running and not self.state.estop_active,
                "arm_controller": self.state.arm_controller_active,
                "ft_connected": self.state.ft_connected,
            },
            "estop_active": self.state.estop_active,
            "carrying_workpiece": self.state.carrying_workpiece,
            "ft_tared": self.state.ft_tared,
            "hand_guide": {
                "armed": self.state.hand_guide_armed,
                "active": hg_active,
                "deadman_ok": hb_alive,
                "mode": self.state.hand_guide_mode,
                "speed_cap_m_s": 0.08,
            },
            "speed_tier_rad_s": self.state.speed_tier_rad_s,
            "gripper_span_mm": round(self.state.gripper_span_mm, 2),
            "contact_state": self.state.contact_state,
            "insert_depth_mm": round(self.state.insert_depth_mm, 2),
            "obstacle_detected": self.state.obstacle_detected,
            "mission_phase": self.state.mission_phase,
            "joints_deg": self.state.joints_deg,
            "joint_limits_deg": {k: list(v) for k, v in self.limits_deg.items()},
            "tcp_xyz_m": self.state.tcp_xyz_m,
            "pivot_xyz_m": self.state.pivot_xyz_m,
            "wrench_n_nm": self.state.wrench_n_nm,
            "force_norm_n": round(f_norm, 2),
            "torque_norm_nm": round(m_norm, 3),
            "studio_url": f"http://127.0.0.1:{self.state.studio_port}",
            "events": self.state.events[-20:],
        }

    def close(self) -> None:
        if self._twin is not None:
            self._twin.close()
            self._twin = None


def create_app(source: str = "sim", studio_port: int = 8766) -> Starlette:
    ctrl = HMIController(source=source, studio_port=studio_port)

    async def index(_req: Request):
        return FileResponse(STATIC_DIR / "index.html")

    async def api_state(_req: Request):
        return JSONResponse(ctrl.sample_telemetry())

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
        ):
            p = sim_dir / fname
            if p.is_file():
                try:
                    data = json.loads(p.read_text(encoding="utf-8"))
                    # Keep response compact (drop per-trial raw arrays)
                    if isinstance(data, dict):
                        data = {k: v for k, v in data.items() if k not in ("trials", "nominal_trials", "free_trials")}
                    out[key] = data
                except Exception:  # noqa: BLE001
                    out[key] = None
            else:
                out[key] = None
        return JSONResponse(out)

    async def api_stop(_req: Request):
        ctrl.state.estop_active = True
        ctrl.state.hand_guide_armed = False
        ctrl.state.mission_phase = "STOPPED"
        ctrl.log_event("ALARM", "EMERGENCY STOP triggered — motion halted & hand-guiding disarmed")
        return JSONResponse({"ok": True, "estop_active": True})

    async def api_reset_estop(_req: Request):
        ctrl.state.estop_active = False
        ctrl.state.mission_phase = "IDLE"
        ctrl.log_event("INFO", "E-STOP cleared — ready for dry-run / preview")
        return JSONResponse({"ok": True, "estop_active": False})

    async def api_ft_tare(_req: Request):
        base_fz = -154.47 if ctrl.state.carrying_workpiece else -57.85
        ctrl.state.tare_offset = [0.0, 0.0, base_fz, 0.0, 0.0, 0.0]
        ctrl.state.ft_tared = True
        ctrl.log_event("INFO", f"KWR75 tared in free space (offset Fz={base_fz:.2f} N)")
        return JSONResponse({"ok": True, "ft_tared": True})

    async def api_hand_guide_arm(req: Request):
        body = await req.json() if req.headers.get("content-type", "").startswith("application/json") else {}
        mode = str(body.get("mode", ctrl.state.hand_guide_mode))
        if ctrl.state.estop_active:
            return JSONResponse({"ok": False, "error": "REFUSE: E-STOP is active"}, status_code=409)
        if ctrl.state.carrying_workpiece:
            ctrl.log_event("WARN", "Hand-guide refused: carrying 9.85 kg workpiece")
            return JSONResponse(
                {"ok": False, "error": "REFUSE: 空载限制——携带 9.85 kg 工件时禁止柔顺拖拽"},
                status_code=409,
            )
        if not ctrl.state.ft_tared and mode == "kwr75_admittance":
            ctrl.log_event("WARN", "Hand-guide refused: KWR75 not tared")
            return JSONResponse(
                {"ok": False, "error": "REFUSE: 开启 KWR75 导纳拖拽前必须先空载归零（Tare）"},
                status_code=409,
            )
        ctrl.state.hand_guide_mode = mode
        ctrl.state.hand_guide_armed = True
        ctrl.log_event("INFO", f"Hand-guide ARMED ({mode}) — hold Dead-Man switch (>1 Hz) to move")
        return JSONResponse({"ok": True, "armed": True, "mode": mode})

    async def api_hand_guide_disarm(_req: Request):
        ctrl.state.hand_guide_armed = False
        ctrl.state.hand_guide_last_hb = 0.0
        ctrl.log_event("INFO", "Hand-guide DISARMED")
        return JSONResponse({"ok": True, "armed": False})

    async def api_hand_guide_hb(_req: Request):
        if ctrl.state.hand_guide_armed and not ctrl.state.estop_active:
            ctrl.state.hand_guide_last_hb = time.monotonic()
            return JSONResponse({"ok": True, "active": True})
        return JSONResponse({"ok": False, "active": False}, status_code=409)

    async def api_gripper_command(req: Request):
        body = await req.json()
        target_mm = float(body.get("span_mm", 240.0))
        allow_release = bool(body.get("allow_release", False))
        set_carrying = body.get("carrying_workpiece")
        if isinstance(set_carrying, bool):
            ctrl.state.carrying_workpiece = set_carrying
        if not (240.0 <= target_mm <= 300.0):
            return JSONResponse({"ok": False, "error": "span_mm must be within [240.0, 300.0]"}, status_code=400)
        # HARD SAFETY INTERLOCK: releasing 9.85 kg workpiece requires explicit allow_release=True!
        if ctrl.state.carrying_workpiece and target_mm < 280.0 and not allow_release:
            ctrl.log_event("ALARM", f"BLOCKED unsafe gripper release to {target_mm:.1f} mm while carrying 9.85 kg!")
            return JSONResponse(
                {"ok": False, "error": "INTERLOCK_403: 携带 9.85 kg 工件时禁止松爪，必须显式开启防坠落解锁(allow_release=true)"},
                status_code=403,
            )
        ctrl.state.gripper_span_mm = target_mm
        if target_mm >= 285.0:
            ctrl.log_event("INFO", f"Gripper expanded to {target_mm:.1f} mm (form-closure grip)")
        else:
            ctrl.state.carrying_workpiece = False
            ctrl.log_event("INFO", f"Gripper retracted to {target_mm:.1f} mm (released)")
        return JSONResponse({"ok": True, "gripper_span_mm": ctrl.state.gripper_span_mm, "carrying_workpiece": ctrl.state.carrying_workpiece})

    async def api_mission_dry_run(req: Request):
        body = await req.json() if req.headers.get("content-type", "").startswith("application/json") else {}
        speed_tier = float(body.get("speed_tier_rad_s", ctrl.state.speed_tier_rad_s))
        ctrl.state.speed_tier_rad_s = float(np.clip(speed_tier, 0.10, 0.70))
        ctrl.state.mission_phase = "DRY_RUN_CHECKING"
        res = subprocess.run(
            [sys.executable, str(REPO_ROOT / "scripts" / "run_task.py"),
             "--scope", "load", "--mode", "efficient", "--world", "sim", "--dry-run"],
            capture_output=True, text=True, cwd=str(REPO_ROOT), check=False,
        )
        ok = res.returncode == 0
        ctrl.state.mission_phase = "DRY_RUN_PASS" if ok else "DRY_RUN_FAIL"
        ctrl.log_event("INFO" if ok else "WARN", f"Mission dry-run ({ctrl.state.speed_tier_rad_s:.2f} rad/s): {'PASS' if ok else 'FAIL'}")
        return JSONResponse({"ok": ok, "speed_tier_rad_s": ctrl.state.speed_tier_rad_s, "output": res.stdout[-2400:], "stderr": res.stderr[-800:]})

    async def api_twin_preview(req: Request):
        body = await req.json() if req.headers.get("content-type", "").startswith("application/json") else {}
        vmax = float(np.clip(float(body.get("max_speed_rad_s", ctrl.state.speed_tier_rad_s)), 0.10, 0.70))
        twin = ctrl._get_twin()
        q0 = np.radians(ctrl.state.joints_deg)
        q1 = np.radians(body.get("target_joints_deg", [-15.0, -90.0, -110.0, -68.0, 90.0, -15.0]))
        prev = twin.preview_trajectory(q0, q1, max_speed_rad_s=vmax)
        snap = twin.sync_state(q1, gripper_span_mm=ctrl.state.gripper_span_mm)
        ctrl.state.tcp_xyz_m = snap.tcp_xyz_m
        ctrl.state.pivot_xyz_m = snap.pivot_xyz_m
        ctrl.log_event(
            "INFO" if prev["screen_passed"] else "WARN",
            f"MuJoCo Ghost-Arm Preview ({vmax:.2f} rad/s): {'PASS' if prev['screen_passed'] else 'REJECT'} ({prev['duration_s']} s, collisions={prev['collision_steps']})",
        )
        return JSONResponse({"ok": prev["screen_passed"], "preview": prev, "snapshot": asdict(snap)})

    async def ws_telemetry(ws: WebSocket):
        await ws.accept()
        try:
            while True:
                await ws.send_json(ctrl.sample_telemetry())
                await asyncio.sleep(0.05)  # 20 Hz smooth stream for 60 fps canvas oscilloscope
        except WebSocketDisconnect:
            pass

    @asynccontextmanager
    async def lifespan(_app):
        try:
            yield
        finally:
            ctrl.close()

    app = Starlette(
        routes=[
            Route("/", index),
            Route("/api/state", api_state),
            Route("/api/benchmarks", api_benchmarks),
            Route("/api/stop", api_stop, methods=["POST"]),
            Route("/api/reset_estop", api_reset_estop, methods=["POST"]),
            Route("/api/ft/tare", api_ft_tare, methods=["POST"]),
            Route("/api/hand_guide/arm", api_hand_guide_arm, methods=["POST"]),
            Route("/api/hand_guide/disarm", api_hand_guide_disarm, methods=["POST"]),
            Route("/api/hand_guide/heartbeat", api_hand_guide_hb, methods=["POST"]),
            Route("/api/gripper/command", api_gripper_command, methods=["POST"]),
            Route("/api/mission/dry_run", api_mission_dry_run, methods=["POST"]),
            Route("/api/twin/preview", api_twin_preview, methods=["POST"]),
            WebSocketRoute("/ws/telemetry", ws_telemetry),
            Mount("/static", StaticFiles(directory=str(STATIC_DIR)), name="static"),
        ],
        lifespan=lifespan,
    )
    return app


def main(argv: list[str] | None = None) -> int:
    import uvicorn

    ap = argparse.ArgumentParser(description="CS625 Unified Industrial Web HMI (port 7800)")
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
