#!/usr/bin/env python3
"""Slice D 零 mock 验收：桌上 L 型逆退脱困、报错可读化、3D 预演自动收口与控制台接口/前端元素。"""

from __future__ import annotations

import json
import math
import pathlib
import subprocess
import sys
import time

import numpy as np
import pytest
from starlette.testclient import TestClient

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
SCRIPTS_DIR = REPO_ROOT / "scripts"
for _p in (str(REPO_ROOT), str(SCRIPTS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import execute_assembly_chunks as eac
import real_roller_admittance_insert as rrai
import release_on_table_and_exit as rote
from cs625_hmi.server import _extract_readable_phase_error, create_app
from cs625_hmi.sim_runtime import MuJoCoSimRuntime
from pipeline.carry_trace import write_executor_chunk_json


def test_on_table_exit_refuses_in_slot_and_hover_and_plans_exact_l_shaped_exit(tmp_path: pathlib.Path):
    """验证 release_on_table_and_exit.py 对槽内/悬空严格拒止 REFUSED_NOT_ON_TABLE，对木桌位生成精确三段 L 型规划且通过真实执行器解析。"""
    # 1. In-slot pose (Y < 0.45 m) -> MUST refuse REFUSED_NOT_ON_TABLE
    ok_slot, code_slot, _ = rote.check_on_table_preconditions([1.15, 0.05, 0.25])
    assert not ok_slot and code_slot == "REFUSED_NOT_ON_TABLE"

    # 2. Suspended mid-air pose (Z > 0.35 m) -> MUST refuse REFUSED_NOT_ON_TABLE
    ok_air, code_air, _ = rote.check_on_table_preconditions([0.85, 0.60, 0.52])
    assert not ok_air and code_air == "REFUSED_NOT_ON_TABLE"

    # CLI rejection check (standby pose has TCP Z=0.857 m, Y=0.186 m -> rc=12 REFUSED_NOT_ON_TABLE)
    proc_refuse = subprocess.run(
        [
            sys.executable,
            str(SCRIPTS_DIR / "release_on_table_and_exit.py"),
            "--dry-run",
            "--joints-deg",
            "35,-55,-115,-70,115,75",
            "--json",
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc_refuse.returncode == 12
    assert json.loads(proc_refuse.stdout)["code"] == "REFUSED_NOT_ON_TABLE"

    # 3. Seated wooden-table grasp pose (matching Slice A symmetric grasp: TCP Z≈0.218 m, Y≈0.600 m)
    q_grasp_deg = [43.4909, -123.3279, -98.2742, -48.2948, 90.5716, 55.2680]
    plan = rote.build_on_table_exit_plan(np.radians(q_grasp_deg))
    assert plan.ok is True, plan.reason
    assert plan.code == "PLAN_OK"
    assert len(plan.backoff_waypoints) >= 8
    assert len(plan.lift_waypoints) >= 20
    assert len(plan.standby_waypoints) >= 20

    # Verify exact +8.5 mm along +tool_X (zero tool_Y lateral scrape!)
    T0 = rrai.cs625_fk(np.radians(q_grasp_deg))["T_tcp"]
    p0 = T0[:3, 3]
    R0 = T0[:3, :3]
    p1 = rrai.cs625_fk(np.asarray(plan.backoff_waypoints[-1]))["T_tcp"][:3, 3]
    local_delta = R0.T @ (p1 - p0)
    assert local_delta[0] * 1000.0 == pytest.approx(8.5, abs=0.25), f"+tool_X backoff err: {local_delta * 1000}"
    assert abs(local_delta[1] * 1000.0) < 0.25, f"tool_Y lateral scrape detected: {local_delta * 1000}"
    assert abs(local_delta[2] * 1000.0) < 0.25

    # Verify exact +260 mm pure vertical +Z lift
    p2 = rrai.cs625_fk(np.asarray(plan.lift_waypoints[-1]))["T_tcp"][:3, 3]
    lift_delta = p2 - p1
    assert lift_delta[2] * 1000.0 == pytest.approx(260.0, abs=0.5)
    assert math.hypot(lift_delta[0], lift_delta[1]) * 1000.0 < 0.5

    # Verify Stage 3 ends at standby_dual_table
    sb_rad = rote.load_standby_joints_rad()
    assert np.allclose(plan.standby_waypoints[-1], sb_rad, atol=1e-4)

    # Zero-mock real consumer parser check: feed exported chunks directly into REAL execute_assembly_chunks.py!
    for seg_name, wps, spd in (
        ("backoff", plan.backoff_waypoints, rote.SPEED_BACKOFF_RAD_S),
        ("lift", plan.lift_waypoints, rote.SPEED_LIFT_RAD_S),
        ("standby", plan.standby_waypoints, rote.SPEED_STANDBY_RAD_S),
    ):
        cp = write_executor_chunk_json(tmp_path / f"{seg_name}.json", wps, spd)
        data = json.loads(cp.read_text(encoding="utf-8"))
        ok_lim, msg_lim = eac.trajectory_within_safe_limits(data)
        assert ok_lim, f"{seg_name} rejected by execute_assembly_chunks: {msg_lim}"
        times, _gov = eac.govern_timestamps(data, time_scale=1.0, speed_cap=spd)
        assert len(times) == len(wps)
        chunks = eac.split_plan(data, eac.MAX_JOINT_DELTA_RAD)
        assert len(chunks) >= 1

    # Safety contract: --confirm WITHOUT --allow-release MUST refuse (rc=10)
    proc_no_rel = subprocess.run(
        [
            sys.executable,
            str(SCRIPTS_DIR / "release_on_table_and_exit.py"),
            "--confirm",
            "--joints-deg",
            ",".join(str(v) for v in q_grasp_deg),
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc_no_rel.returncode == 10
    assert "--allow-release" in proc_no_rel.stderr


def test_extract_readable_phase_error_prefers_phase_log_over_raw_json_fragment(tmp_path: pathlib.Path):
    """验证 _extract_readable_phase_error 优先提取 phase_log 中真实 lift: ENVELOPE_REJECT，而非 raw JSON 行。"""
    t0 = time.time() - 0.5
    log_p = tmp_path / "phase_log_load.json"
    log_p.write_text(
        json.dumps([
            {"phase": "grip", "ok": True, "detail": "OK"},
            {
                "phase": "lift",
                "ok": False,
                "failure_mode": "EXEC_FAILED",
                "detail": "C++17 两锚点搬运执行失败: ENVELOPE_REJECT:CARRIED_WORKPIECE_SWEEP:obs_0 clr=4.78mm",
            },
        ], ensure_ascii=False),
        encoding="utf-8",
    )
    err = _extract_readable_phase_error(
        t0,
        fallback_hint='"failure_mode": "EXEC_FAILED",',
        runtime_dir=tmp_path,
    )
    assert err.startswith("lift: ")
    assert "ENVELOPE_REJECT" in err
    assert '"failure_mode"' not in err


def test_3d_plan_replay_auto_returns_to_live_twin_after_hold(tmp_path: pathlib.Path):
    """验证 3D 预演播完 100% 经过 DONE_AUTO_RETURN 停留后自动退出回放并触发 on_auto_return 恢复实时同步。"""
    rt = MuJoCoSimRuntime()
    try:
        q0 = np.radians([35.0, -55.0, -115.0, -70.0, 115.0, 75.0]).tolist()
        q1 = np.radians([38.0, -58.0, -112.0, -68.0, 112.0, 72.0]).tolist()
        plan = {
            "world": "real",
            "scope": "load",
            "total_duration_s": 0.4,
            "start_joints_rad": q0,
            "segments": [
                {
                    "phase": "observe:workpiece_coarse_efficient",
                    "carrying": False,
                    "safety_profile": "unloaded_observe",
                    "points": [{"t": 0.0, "q": q0}, {"t": 0.4, "q": q1}],
                }
            ],
        }
        p_plan = tmp_path / "short_plan.json"
        p_plan.write_text(json.dumps(plan), encoding="utf-8")

        finished_verdicts: list[str] = []
        auto_returned = []
        seen_done_hold = False

        res = rt.start_plan_replay(
            speed_mult=8.0,
            path=p_plan,
            auto_return_hold_s=0.35,
            on_finish=lambda info: finished_verdicts.append(str(info.get("verdict"))),
            on_auto_return=lambda: auto_returned.append(True),
        )
        assert res["ok"] is True

        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            ph = rt.plan_replay_info.get("phase")
            if ph == "DONE_AUTO_RETURN":
                seen_done_hold = True
            if auto_returned and not rt.plan_replay_running:
                break
            time.sleep(0.03)

        assert finished_verdicts == ["PASS"], finished_verdicts
        assert seen_done_hold is True, f"Never entered DONE_AUTO_RETURN: {rt.plan_replay_info}"
        assert len(auto_returned) == 1
        assert rt.plan_replay_running is False
        assert rt.plan_replay_info["running"] is False
        assert rt.plan_replay_info["phase"] == "IDLE"
    finally:
        rt.close()


def test_hmi_slice_d_endpoints_and_ui_elements():
    """验证控制台新增桌上脱困动作、一键采空桌背景、走廊避障开关与 UI DOM 完整挂载。"""
    app = create_app(source="sim")
    with TestClient(app) as client:
        html = client.get("/").text
        assert 'id="btnRecReleaseOnTable"' in html
        assert "桌上未离桌脱困" in html
        assert 'id="btnCaptureOverheadBg"' in html
        assert 'id="btnVisionCaptureOverheadBg"' in html
        assert 'id="chkCorridorObstacle"' in html
        assert 'id="overheadTintBadge"' in html

        cat = client.get("/api/catalog").json()
        assert "release_on_table_and_exit" in cat["maintenance"]
        assert cat["maintenance"]["release_on_table_and_exit"]["confirm_needed"] is True

        # Capture overhead bg rejects cleanly in sim mode (HTTP 400)
        r_bg_sim = client.post("/api/vision/capture_overhead_bg")
        assert r_bg_sim.status_code == 400

        # Corridor obstacle toggle updates telemetry
        r_co = client.post("/api/vision/corridor_obstacle", json={"enabled": False})
        assert r_co.status_code == 200 and r_co.json()["enabled"] is False
        assert client.get("/api/state").json()["corridor_obstacle_enabled"] is False
        assert client.post("/api/vision/corridor_obstacle", json={"enabled": True}).status_code == 200

        # Switch to ros2 -> offline capture_overhead_bg fails fast (HTTP 503, < 2.5 s)
        assert client.post("/api/mode", json={"source": "ros2"}).status_code == 200
        t0 = time.perf_counter()
        r_bg_ros = client.post("/api/vision/capture_overhead_bg")
        assert r_bg_ros.status_code == 503 and (time.perf_counter() - t0) < 2.5
        assert "顶置" in r_bg_ros.json()["error"]
