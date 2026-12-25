#!/usr/bin/env python3
"""Comprehensive automated tests for Unified Dual-Mode Industrial Web HMI (cs625_hmi, port 7800)."""

from __future__ import annotations

import pathlib
import sys

from starlette.testclient import TestClient

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from cs625_hmi.server import create_app


def test_hmi_index_assets_catalog_and_jpeg_snapshot():
    app = create_app(source="sim")
    with TestClient(app) as client:
        r_idx = client.get("/")
        assert r_idx.status_code == 200
        assert "CS625 光学元件装配控制台" in r_idx.text
        assert 'data-theme="dark"' in r_idx.text
        assert 'data-ctrl="C_RL"' in r_idx.text
        for forbidden in ("幽灵臂", "292mm 形锁抓", "444.6mm 枢轴插", "连续高速转运"):
            assert forbidden not in r_idx.text

        r_fav = client.get("/favicon.ico")
        assert r_fav.status_code == 200
        assert "<svg" in r_fav.text

        r_css = client.get("/static/styles.css")
        assert r_css.status_code == 200
        assert "tabular-nums" in r_css.text
        assert '[data-theme="dark"]' in r_css.text
        assert '[data-theme="light"]' in r_css.text

        r_js = client.get("/static/app.js")
        assert r_js.status_code == 200
        assert "drawEffortMini" in r_js.text
        assert "幽灵臂" not in r_js.text

        r_cat = client.get("/api/catalog?scope=load")
        assert r_cat.status_code == 200
        cat = r_cat.json()
        phase_keys = [p["key"] for p in cat["phases"]]
        assert "observe:workpiece_coarse_efficient" in phase_keys
        assert "measure:workpiece_coarse" not in phase_keys
        assert len(cat["cpp_nodes"]) == 6
        assert any(n["executable"] == "fast_cad_icp_cli" and n["compiled"] for n in cat["cpp_nodes"])
        assert len(cat["recorded_poses"]) >= 10

        r_state = client.get("/api/state")
        assert r_state.status_code == 200
        data = r_state.json()
        assert data["source"] == "sim"
        assert data["four_gate"]["safety_normal"] is True
        assert abs(data["gripper_span_mm"] - 240.0) < 1.0
        assert len(data["joints_deg"]) == 6
        assert len(data["joint_efforts_nm"]) == 6
        assert len(data["joint_effort_pcts"]) == 6
        assert data["sum_tau_limit_nm"] == 25.0
        assert data["payload_profile"] == "empty"
        assert abs(data["payload_mass_kg"] - 6.409) < 0.01
        assert data["sum_tau_nm"] < 5.0  # disturbance torque at free-space rest must be near zero
        assert "state" in data["force_state"]

        # Real OSMesa JPEG snapshot check
        r_jpg = client.get("/snapshot/sim/overview")
        assert r_jpg.status_code == 200
        assert r_jpg.content[:2] == b"\xff\xd8"
        assert len(r_jpg.content) > 2000


def test_hmi_safety_interlocks_gripper_init_and_hand_guide():
    app = create_app(source="sim")
    with TestClient(app) as client:
        # 1. Expand to 292 mm & mark carrying 9.85 kg workpiece
        r_open = client.post("/api/gripper/command", json={"span_mm": 292.0, "carrying_workpiece": True})
        assert r_open.status_code == 200
        assert r_open.json()["carrying_workpiece"] is True

        # 2a. Attempting to release while carrying WITHOUT allow_release=True MUST fail 403!
        r_block = client.post("/api/gripper/command", json={"span_mm": 240.0, "allow_release": False})
        assert r_block.status_code == 403
        assert "INTERLOCK_403" in r_block.json()["error"]

        # 2b. Attempting gripper init while carrying MUST fail 403 (prevents drop!)
        r_init = client.post("/api/gripper/command", json={"cmd": "init", "span_mm": 240.0, "allow_release": True})
        assert r_init.status_code == 403
        assert "INTERLOCK_403" in r_init.json()["error"]

        # 3. Attempting to arm hand-guiding while carrying MUST fail 409!
        r_hg_loaded = client.post("/api/hand_guide/arm", json={"mode": "kwr75_admittance"})
        assert r_hg_loaded.status_code == 409

        # 4. Explicit allow_release=True succeeds & clears carrying flag
        r_rel = client.post("/api/gripper/command", json={"span_mm": 240.0, "allow_release": True})
        assert r_rel.status_code == 200
        assert r_rel.json()["carrying_workpiece"] is False

        # 5. Untared hand-guide MUST fail 409; after tare it arms cleanly & responds to sim push!
        r_hg_untared = client.post("/api/hand_guide/arm", json={"mode": "kwr75_admittance"})
        assert r_hg_untared.status_code == 409

        assert client.post("/api/ft/tare").status_code == 200
        r_arm = client.post("/api/hand_guide/arm", json={"mode": "kwr75_admittance"})
        assert r_arm.status_code == 200
        assert client.post("/api/hand_guide/heartbeat").status_code == 200
        assert client.get("/api/state").json()["hand_guide"]["active"] is True

        r_push = client.post("/api/hand_guide/push", json={"fx": 0.0, "fy": 15.0, "fz": 0.0})
        assert r_push.status_code == 200
        assert r_push.json()["ok"] is True

        # 6. E-STOP immediately disarms hand-guiding & drops four-gate safety LED!
        assert client.post("/api/stop").status_code == 200
        st = client.get("/api/state").json()
        assert st["estop_active"] is True
        assert st["four_gate"]["safety_normal"] is False
        assert st["hand_guide"]["active"] is False
        assert client.post("/api/reset_estop").status_code == 200


def test_hmi_websocket_preview_mode_and_dry_run():
    app = create_app(source="sim")
    with TestClient(app) as client:
        with client.websocket_connect("/ws/telemetry") as ws:
            msg = ws.receive_json()
            assert "wrench_n_nm" in msg and len(msg["wrench_n_nm"]) == 6
            assert "joints_deg" in msg and len(msg["joints_deg"]) == 6
            assert "joint_efforts_nm" in msg and len(msg["joint_efforts_nm"]) == 6

        r_prev = client.post("/api/twin/preview", json={"max_speed_rad_s": 0.35})
        assert r_prev.status_code == 200
        body = r_prev.json()
        assert body["ok"] is True
        assert body["preview"]["screen_passed"] is True
        assert body["preview"]["collision_steps"] == 0

        r_dry = client.post(
            "/api/mission/dry_run",
            json={"scope": "load", "world": "sim", "action": "dry-run", "speed_tier_rad_s": 0.20},
        )
        assert r_dry.status_code == 200
        assert r_dry.json()["ok"] is True

        r_bench = client.get("/api/benchmarks")
        assert r_bench.status_code == 200


def test_hmi_ros2_offline_isolation_and_live_demo_frame_motion():
    import time

    app = create_app(source="sim")
    with TestClient(app) as client:
        # 1. Initial sim overview & dual-cam HD JPEGs render cleanly
        f_before = client.get("/snapshot/sim/overview").content
        f_wrist = client.get("/snapshot/sim/wrist").content
        f_over = client.get("/snapshot/sim/overhead").content
        assert f_before[:2] == b"\xff\xd8" and len(f_before) > 10000
        assert f_wrist[:2] == b"\xff\xd8" and len(f_wrist) > 3000
        assert f_over[:2] == b"\xff\xd8" and len(f_over) > 3000

        # 2. Start live MuJoCo demo (with controller_mode=C_RL) in background thread -> verify rendered frame ACTUALLY CHANGES!
        r_start = client.post(
            "/api/sim/run_demo",
            json={"speed_tier_rad_s": 0.50, "inject_obstacle": True, "controller_mode": "C_RL"},
        )
        assert r_start.status_code == 200
        assert r_start.json()["controller_mode"] == "C_RL"
        moved = False
        for _ in range(30):
            time.sleep(0.15)
            f_now = client.get("/snapshot/sim/overview").content
            if f_now != f_before and len(f_now) > 10000:
                moved = True
                break
        client.post("/api/sim/stop_demo")
        assert moved, "Overview JPEG frame froze during live MuJoCo demo!"
        st_events = " ".join(e["msg"] for e in client.get("/api/state").json()["events"])
        assert "EGL" not in st_events and "渲染线程异常" not in st_events

        # 3. Switching to ros2 mode when no physical robot/camera is connected MUST mark gates & cameras OFFLINE!
        r_mode = client.post("/api/mode", json={"source": "ros2"})
        assert r_mode.status_code == 200
        st_ros = client.get("/api/state").json()
        assert st_ros["source"] == "ros2"
        assert st_ros["four_gate"]["safety_normal"] is False
        assert st_ros["four_gate"]["robot_running"] is False
        assert st_ros["four_gate"]["arm_controller"] is False
        assert st_ros["four_gate"]["ft_connected"] is False
        assert st_ros["camera_info"]["color_ok"] is False
        assert st_ros["camera_info"]["depth_ok"] is False
        assert st_ros["camera_info"]["overhead_ok"] is False
        assert st_ros["force_state"]["state"] == "OFFLINE"
        r_ros_w = client.get("/snapshot/ros/wrist")
        r_ros_o = client.get("/snapshot/ros/overhead")
        assert r_ros_w.status_code == 200 and r_ros_w.content[:2] == b"\xff\xd8"
        assert r_ros_o.status_code == 200 and r_ros_o.content[:2] == b"\xff\xd8"
        # Must NOT leak simulated wrist frame into offline ROS2 camera!
        assert r_ros_w.content != f_wrist


def test_hmi_sim_pause_resume_reset_and_ft_limits_from_common():
    import time

    app = create_app(source="sim")
    with TestClient(app) as client:
        st0 = client.get("/api/state").json()
        # Authoritative KWR75 thresholds from config/tasks/common.yaml (no hardcoded 35/60/12/18 mismatch)
        fl = st0["ft_limits"]
        assert fl["contact_warn_f_n"] == 25.0
        assert fl["contact_hard_f_n"] == 55.0
        assert fl["contact_warn_m_nm"] == 3.5
        assert fl["contact_hard_m_nm"] == 13.5
        assert fl["raw_warn_m_nm"] == 16.0
        assert fl["raw_hard_m_nm"] == 17.5

        # Pause when idle should return 409
        assert client.post("/api/sim/pause_demo").status_code == 409

        # Start demo -> pause -> verify frozen -> resume -> stop -> verify STOPPED -> reset_scene -> verify IDLE
        assert client.post("/api/sim/run_demo", json={"scope": "load", "speed_tier_rad_s": 0.50}).status_code == 200
        time.sleep(0.5)
        r_pause = client.post("/api/sim/pause_demo")
        assert r_pause.status_code == 200 and r_pause.json()["paused"] is True
        st_p1 = client.get("/api/state").json()
        assert st_p1["demo_running"] is True and st_p1["demo_paused"] is True
        q_frozen = list(st_p1["joints_deg"])
        time.sleep(0.35)
        st_p2 = client.get("/api/state").json()
        assert st_p2["joints_deg"] == q_frozen, "Joints kept moving while paused!"

        # Resume from exact paused frame
        r_res = client.post("/api/sim/resume_demo")
        assert r_res.status_code == 200 and r_res.json()["paused"] is False
        time.sleep(0.3)

        # Stop mid-way -> reset_scene returns cleanly to IDLE & nominal ready pose
        assert client.post("/api/sim/stop_demo").status_code == 200
        for _ in range(30):
            if not client.get("/api/state").json()["demo_running"]:
                break
            time.sleep(0.1)
        st_stopped = client.get("/api/state").json()
        assert st_stopped["demo_running"] is False
        assert st_stopped["mission_phase"] == "STOPPED"

        r_rst = client.post("/api/sim/reset_scene", json={"pose_id": "default"})
        assert r_rst.status_code == 200 and r_rst.json()["phase"] == "IDLE"
        st_idle = client.get("/api/state").json()
        assert st_idle["mission_phase"] == "IDLE"
        assert st_idle["estop_active"] is False
        assert st_idle["demo_interrupted_phase"] == ""

        # Reset scene and offline FT tare must be blocked cleanly in ros2 mode
        assert client.post("/api/mode", json={"source": "ros2"}).status_code == 200
        assert client.post("/api/sim/reset_scene").status_code == 409
        assert client.post("/api/sim/restart_demo").status_code == 409
        assert client.post("/api/ft/tare").status_code == 503
        assert client.post("/api/ft/baseline", json={"enable": True}).status_code == 503


