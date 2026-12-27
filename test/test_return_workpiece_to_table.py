#!/usr/bin/env python3
"""Offline unit & SIL verification for carrying-trace recording and reverse return-to-table recovery."""

from __future__ import annotations

import json
import math
import pathlib
import sys
import time

import numpy as np
from starlette.testclient import TestClient

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
SCRIPTS_DIR = REPO_ROOT / "scripts"
for _p in (str(REPO_ROOT), str(SCRIPTS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import real_roller_admittance_insert as rrai  # noqa: E402
import return_workpiece_to_table as rwtt  # noqa: E402
from cs625_hmi.server import create_app  # noqa: E402
from cs625_hmi.task_catalog import MAINTENANCE_ACTIONS  # noqa: E402
from pipeline.carry_trace import (  # noqa: E402
    append_carry_trace_waypoints,
    build_reverse_table_plan,
    is_load_carry_phase,
    load_carry_trace,
    mark_carry_trace_released,
    start_carry_trace,
    write_executor_chunk_json,
)


def _sample_trace(tmp_path: pathlib.Path) -> tuple[pathlib.Path, dict[str, np.ndarray]]:
    tp = tmp_path / "last_carry_trace.json"
    poses = {
        "grasp": np.radians([38.0, -96.0, -118.0, -56.0, 90.0, 38.0]),
        "lift": np.radians([38.0, -84.0, -114.0, -72.0, 90.0, 38.0]),
        "transit": np.radians([18.0, -78.0, -104.0, -88.0, 90.0, 18.0]),
        "pre_insert": np.radians([2.0, -82.0, -100.0, -88.0, 90.0, 2.0]),
    }
    start_carry_trace(poses["grasp"], path=tp)
    for ph, qa, qb in (
        ("lift", poses["grasp"], poses["lift"]),
        ("transit", poses["lift"], poses["transit"]),
        ("pre_insert", poses["transit"], poses["pre_insert"]),
    ):
        seg = [qa + (qb - qa) * (k / 15.0) for k in range(16)]
        append_carry_trace_waypoints(ph, seg, path=tp)
    return tp, poses


def test_carry_trace_phase_filter():
    assert is_load_carry_phase("lift")
    assert is_load_carry_phase("transit")
    assert is_load_carry_phase("lift_transit_staging_pre_insert")
    assert is_load_carry_phase("pre_insert")
    assert not is_load_carry_phase("observe:workpiece_fine")
    assert not is_load_carry_phase("nbv:workpiece")
    assert not is_load_carry_phase("withdraw")
    assert not is_load_carry_phase("d6b_transit")


def test_reverse_table_plan_mid_transit_and_chunk_export(tmp_path):
    tp, poses = _sample_trace(tmp_path)
    trace = load_carry_trace(path=tp)
    assert trace is not None and trace["active"] is True

    # Mid-transit stop with small 1.2° offset
    q_stop = poses["transit"] + np.radians([1.0, -0.6, 0.5, 0.3, 0.0, -0.4])
    plan = build_reverse_table_plan(q_stop, trace)
    assert plan.ok, plan.reason
    assert len(plan.transit_waypoints) >= 2
    assert len(plan.descent_waypoints) >= 2
    assert plan.transit_speed_rad_s <= 0.20
    assert plan.descent_speed_rad_s <= 0.04
    # Exact start = live q_stop, exact end = tabletop grasp
    assert np.allclose(plan.transit_waypoints[0], q_stop, atol=1e-5)
    assert np.allclose(plan.descent_waypoints[-1], poses["grasp"], atol=1e-5)

    # Export executor-compatible JSON chunk and verify monotonic timestamps
    chunk_p = write_executor_chunk_json(tmp_path / "chunk.json", plan.descent_waypoints, plan.descent_speed_rad_s)
    chunk_d = json.loads(chunk_p.read_text(encoding="utf-8"))
    assert len(chunk_d["name"]) == 6
    ts = [pt["time_from_start"] for pt in chunk_d["points"]]
    assert ts[0] == 0.0 and all(ts[i + 1] > ts[i] for i in range(len(ts) - 1))


def test_reverse_table_plan_refuses_stale_far_and_released(tmp_path):
    tp, poses = _sample_trace(tmp_path)
    trace = load_carry_trace(path=tp)

    # 1. Far pose (> 0.12 rad) must be refused
    q_far = poses["transit"] + np.radians([22.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    p_far = build_reverse_table_plan(q_far, trace)
    assert not p_far.ok and "偏离记录的搬运轨迹" in p_far.reason

    # 2. Stale trace (> 6 h) must be refused
    stale = dict(trace)
    stale["updated_ts"] = time.time() - 7.0 * 3600.0
    p_stale = build_reverse_table_plan(poses["transit"], stale)
    assert not p_stale.ok and "已过期" in p_stale.reason

    # 3. Released trace (active=False) must be refused by default
    mark_carry_trace_released(path=tp)
    trace_rel = load_carry_trace(path=tp)
    assert trace_rel is not None and trace_rel["active"] is False
    p_rel = build_reverse_table_plan(poses["transit"], trace_rel)
    assert not p_rel.ok and "active=False" in p_rel.reason


def test_slot_retreat_detection_and_sil(tmp_path):
    # Synthetic compliant_insert trace inside slot
    ins_p = tmp_path / "compliant_insert_test.json"
    p_pre = np.array([1.15, -0.04, 0.75], dtype=float)
    samples = [
        {"depth_mm": float(k * 20.0), "tilt_deg": -10.5, "state": "SLIDE", "tcp_pos": (p_pre - np.array([0.0, 0.0, k * 0.02])).tolist()}
        for k in range(11)
    ]
    ins_p.write_text(json.dumps({"controller": "B", "final_state": "SLIDE", "samples": samples}), encoding="utf-8")

    # Near depth 160 mm -> must require slot retreat first!
    needs, depth_mm, dist_mm, _ = rwtt.inspect_slot_retreat_needed(p_pre - np.array([0.0, 0.0, 0.162]), ins_p)
    assert needs is True and abs(depth_mm - 160.0) <= 25.0 and dist_mm <= 5.0

    # At pre_insert (depth 0 mm) -> no slot retreat needed
    needs0, _, _, _ = rwtt.inspect_slot_retreat_needed(p_pre, ins_p)
    assert needs0 is False

    # Full offline SIL script passes cleanly
    assert rwtt.run_sil() == 0


def test_hmi_registers_return_workpiece_to_table_safely():
    spec = MAINTENANCE_ACTIONS["return_workpiece_to_table"]
    assert spec["moves_robot"] is True
    assert spec["confirm_needed"] is True
    assert "--execute" in spec["cmd"]
    # Safety redline: HMI button MUST NOT pass --allow-release silently!
    assert "--allow-release" not in spec["cmd"]

    app = create_app(source="sim")
    with TestClient(app) as client:
        # Unconfirmed call must be rejected with HTTP 400
        r_unconf = client.post("/api/maintenance/run", json={"action": "return_workpiece_to_table", "confirmed": False})
        assert r_unconf.status_code == 400
        # Catalog exposes both execute & dry-run actions
        cat = client.get("/api/catalog?scope=load").json()
        assert "return_workpiece_to_table" in cat["maintenance"]
        assert "return_workpiece_to_table_dry" in cat["maintenance"]
        # After ros2 E-stop + clear E-stop, ros_recovery_pending stays True so user can click return-to-table!
        assert client.post("/api/mode", json={"source": "ros2"}).status_code == 200
        assert client.post("/api/stop").status_code == 200
        assert client.post("/api/reset_estop").status_code == 200
        st = client.get("/api/state").json()
        assert st["estop_active"] is False and st["ros_recovery_pending"] is True


def test_continuous_segment_projection_mid_sparse_transit(tmp_path):
    """E-stop right in the middle of two sparse MoveIt waypoints (> 80 mm apart) must still match cleanly."""
    tp = tmp_path / "sparse_carry.json"
    q0 = np.radians([40.0, -96.0, -118.0, -56.0, 90.0, 40.0])
    q1 = np.radians([22.0, -82.0, -108.0, -80.0, 90.0, 22.0])  # ~18 deg / >200 mm away in a single segment!
    start_carry_trace(q0, path=tp)
    append_carry_trace_waypoints("transit", [q0, q1], path=tp)
    trace = load_carry_trace(path=tp)

    q_mid = 0.5 * (q0 + q1)
    plan = build_reverse_table_plan(q_mid, trace)
    assert plan.ok, f"sparse midpoint falsely refused: {plan.reason}"
    assert plan.joint_continuity_rad < 1e-4
    assert plan.tcp_continuity_mm < 0.5


def test_strict_two_stage_interlocks_and_joint_space_retreat(tmp_path):
    """Verify carrying interlock, strict BLOCKED_IN_SLOT refusal, and exact 6-DOF joint retreat SIL."""
    import retreat_from_insert_trace as rfit

    # 1. Empty gripper / unloaded force (< 90 N) MUST block tilted retreat and carrying return
    ok_f, msg_f = rfit.verify_carrying_workpiece_for_retreat(np.array([0.0, 0.0, -58.0, 0.0, 0.0, 0.0]))
    assert not ok_f and "EMPTY_LOAD_BLOCK" in msg_f
    ok_g, msg_g = rfit.verify_carrying_workpiece_for_retreat(np.array([0.0, 0.0, -155.0, 0.0, 0.0, 0.0]), gripper_pos_mm=5.0)
    assert not ok_g and "EMPTY_GRIPPER_BLOCK" in msg_g
    ok_c, _ = rfit.verify_carrying_workpiece_for_retreat(np.array([0.0, 0.0, -155.0, 0.0, 0.0, 0.0]), gripper_pos_mm=50.0)
    assert ok_c is True
    ok_rf, msg_rf = rwtt.verify_carrying_for_return(np.array([0.0, 0.0, -58.0, 0.0, 0.0, 0.0]))
    assert not ok_rf and "EMPTY_LOAD_BLOCK" in msg_rf

    # 2. Exact 6-DOF joint-space insert trace (including STRAIGHTEN) -> continuous projection + SIL PASS
    q_pre = np.radians([2.0, -82.0, -100.0, -88.0, 90.0, 2.0])
    q_bot = np.radians([2.0, -108.0, -96.0, -66.0, 90.0, 2.0])
    q_str = np.radians([2.0, -110.0, -92.0, -58.0, 90.0, 2.0])
    samples = []
    for k in range(11):
        qk = q_pre + (q_bot - q_pre) * (k / 10.0)
        pk = rrai.cs625_fk(qk)["T_tcp"][:3, 3]
        samples.append({
            "depth_mm": float(k * 44.0),
            "tilt_deg": -10.0,
            "state": "SLIDE",
            "tcp_pos": [round(float(v), 5) for v in pk],
            "q": [round(float(v), 6) for v in qk],
        })
    for k in range(1, 6):
        qk = q_bot + (q_str - q_bot) * (k / 5.0)
        pk = rrai.cs625_fk(qk)["T_tcp"][:3, 3]
        samples.append({
            "depth_mm": 444.6,
            "tilt_deg": -10.0 + 2.0 * k,
            "state": "STRAIGHTEN",
            "tcp_pos": [round(float(v), 5) for v in pk],
            "q": [round(float(v), 6) for v in qk],
        })
    ins_p = tmp_path / "compliant_insert_B_test.json"
    ins_p.write_text(json.dumps({"controller": "B", "final_state": "STRAIGHTEN", "samples": samples}), encoding="utf-8")

    wps = rfit.extract_reverse_waypoints(json.loads(ins_p.read_text(encoding="utf-8")))
    q_mid_str = 0.5 * (q_bot + q_str)
    m = rfit.project_onto_reverse_trace(wps, q_live=q_mid_str)
    assert m["mode"] == "joint" and m["joint_err_rad"] < 1e-4 and m["depth_mm"] > 400.0
    assert rfit.run_dry_or_sil(ins_p, sil=True) == 0

    # 3. Strict 2-stage: return_workpiece_to_table MUST return BLOCKED_IN_SLOT when inside slot
    needs, depth_mm, _, ret_msg = rwtt.inspect_slot_retreat_needed(rrai.cs625_fk(q_mid_str)["T_tcp"][:3, 3], ins_p)
    assert needs is True and "BLOCKED_IN_SLOT" in ret_msg and depth_mm > 400.0
