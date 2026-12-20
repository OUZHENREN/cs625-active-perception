#!/usr/bin/env python3
"""Comprehensive automated tests for Unified Web Industrial HMI (cs625_hmi, port 7800)."""

from __future__ import annotations

import pathlib
import sys

from starlette.testclient import TestClient

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from cs625_hmi.server import create_app


def test_hmi_index_assets_and_api_state():
    app = create_app(source="sim")
    with TestClient(app) as client:
        r_idx = client.get("/")
        assert r_idx.status_code == 200
        assert "CS625 · Optical Assembly Industrial HMI" in r_idx.text
        assert 'data-theme="light"' in r_idx.text

        r_css = client.get("/static/styles.css")
        assert r_css.status_code == 200
        assert "tabular-nums" in r_css.text
        assert '[data-theme="dark"]' in r_css.text

        r_js = client.get("/static/app.js")
        assert r_js.status_code == 200
        assert "animateOscilloscopes" in r_js.text

        r_state = client.get("/api/state")
        assert r_state.status_code == 200
        data = r_state.json()
        assert data["source"] == "sim"
        assert data["four_gate"]["safety_normal"] is True
        assert data["gripper_span_mm"] == 240.0
        assert len(data["joints_deg"]) == 6


def test_hmi_safety_interlocks_gripper_and_hand_guide():
    app = create_app(source="sim")
    with TestClient(app) as client:
        # 1. Expand to 292 mm & mark carrying 9.85 kg workpiece
        r_open = client.post("/api/gripper/command", json={"span_mm": 292.0, "carrying_workpiece": True})
        assert r_open.status_code == 200
        assert r_open.json()["carrying_workpiece"] is True

        # 2. Attempting to release while carrying WITHOUT allow_release=True MUST fail 403!
        r_block = client.post("/api/gripper/command", json={"span_mm": 240.0, "allow_release": False})
        assert r_block.status_code == 403
        assert "INTERLOCK_403" in r_block.json()["error"]

        # 3. Attempting to arm hand-guiding while carrying MUST fail 409!
        r_hg_loaded = client.post("/api/hand_guide/arm", json={"mode": "kwr75_admittance"})
        assert r_hg_loaded.status_code == 409

        # 4. Explicit allow_release=True succeeds & clears carrying flag
        r_rel = client.post("/api/gripper/command", json={"span_mm": 240.0, "allow_release": True})
        assert r_rel.status_code == 200
        assert r_rel.json()["carrying_workpiece"] is False

        # 5. Untared hand-guide MUST fail 409; after tare it arms cleanly & activates on dead-man heartbeat!
        r_hg_untared = client.post("/api/hand_guide/arm", json={"mode": "kwr75_admittance"})
        assert r_hg_untared.status_code == 409

        assert client.post("/api/ft/tare").status_code == 200
        r_arm = client.post("/api/hand_guide/arm", json={"mode": "kwr75_admittance"})
        assert r_arm.status_code == 200
        assert client.post("/api/hand_guide/heartbeat").status_code == 200
        assert client.get("/api/state").json()["hand_guide"]["active"] is True

        # 6. E-STOP immediately disarms hand-guiding & drops four-gate safety LED!
        assert client.post("/api/stop").status_code == 200
        st = client.get("/api/state").json()
        assert st["estop_active"] is True
        assert st["four_gate"]["safety_normal"] is False
        assert st["hand_guide"]["active"] is False
        assert client.post("/api/reset_estop").status_code == 200


def test_hmi_websocket_and_mujoco_ghost_arm_preview():
    app = create_app(source="sim")
    with TestClient(app) as client:
        with client.websocket_connect("/ws/telemetry") as ws:
            msg = ws.receive_json()
            assert "wrench_n_nm" in msg and len(msg["wrench_n_nm"]) == 6
            assert "joints_deg" in msg and len(msg["joints_deg"]) == 6

        r_prev = client.post("/api/twin/preview", json={"max_speed_rad_s": 0.35})
        assert r_prev.status_code == 200
        body = r_prev.json()
        assert body["ok"] is True
        assert body["preview"]["screen_passed"] is True
        assert body["preview"]["collision_steps"] == 0

        r_bench = client.get("/api/benchmarks")
        assert r_bench.status_code == 200
