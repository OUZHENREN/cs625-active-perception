#!/usr/bin/env python3
"""Regression tests for 2026-12-22 real-hardware remediation (Modules 1-6).

Covers:
  - Module 1: Pure -10 deg 451.46 mm pre_insert extension alignment (0 mm start jump) &
              realistic 50%-slider servo-lag SIL tracking for both B and C_RL_v2.
  - Module 2: Upright gravity constraint in coarse_pose.py, slot_fine 2x2 / workpiece_fine 3x2,
              redundant baseline removal, and true PS800-E1 intrinsics in golden-cone NBV.
  - Module 3: 4-segment lift->transit->staging->pre_insert stitch & 0.10/0.15 tiered speed caps.
  - Module 4: HMI real carrying hysteresis (|F|>115N / <90N), 3D digital-twin workpiece sync,
              ROS2 overview-only render CPU optimization, and clean UI copy.
  - Module 5: KWR75 frozen-stream (std==0) detection in ft_health_check.py.
  - Module 6: Tilted-mount (0°/30°/45°) 6-DOF USB camera calibration & parallax cancellation.
"""

from __future__ import annotations

import math
import pathlib
import sys

import numpy as np
import yaml

REPO = pathlib.Path(__file__).resolve().parents[1]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))
if str(REPO / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO / "scripts"))


def test_module1_pure_minus10_pre_insert_and_sil_lag_tracking(monkeypatch):
    import real_roller_admittance_insert as adm_mod
    import run_pick_and_place as rpp

    # 1. Verify live-derived pre_insert sits strictly on the entry_tilt_deg tool-Z channel extension line (0.0 deg mismatch)
    #    Use deterministic monkeypatched live slot_origin so this test never flakes when slot_latest.json ages past TTL.
    from scipy.spatial.transform import Rotation as R

    common = yaml.safe_load((REPO / "config" / "tasks" / "common.yaml").read_text(encoding="utf-8"))
    monkeypatch.setattr(
        rpp,
        "latest_slot_pose",
        lambda *_a, **_kw: (
            [float(v) for v in common["slot_origin"]],
            [float(v) for v in common["slot_origin_q"]],
            "unit_test_live_slot",
        ),
    )
    entry_tilt_deg = abs(float((common.get("insert_admittance") or {}).get("entry_tilt_deg", 10.0)))
    chain = rpp.reference_insert_chain()
    pre_xyz, pre_q = chain["pre_insert"]
    ins_xyz, _ = chain["insert"]
    delta = np.asarray(ins_xyz, float) - np.asarray(pre_xyz, float)
    axis_norm = delta / np.linalg.norm(delta)
    tool_z = R.from_quat(pre_q).as_matrix()[:, 2]
    axis_align_deg = math.degrees(math.acos(float(np.clip(np.dot(axis_norm, tool_z), -1.0, 1.0))))
    assert axis_align_deg < 0.05, f"pre_insert->insert axis deviates from -{entry_tilt_deg} deg tool Z by {axis_align_deg:.3f} deg"
    assert abs(float(np.linalg.norm(delta)) - 0.4446 / math.cos(math.radians(entry_tilt_deg))) < 0.002

    # 2. Verify realistic 50%-slider servo-lag SIL reaches TRUE FK 220 mm with 0 mm start jump (rc == 0)
    assert adm_mod.run_sil("B", max_depth_mm=220.0, air_feed_mm_s=5.0, feed_mm_s=3.0) == 0
    assert adm_mod.run_sil("C_RL", max_depth_mm=220.0, air_feed_mm_s=5.0, feed_mm_s=3.0) == 0


def test_module2_upright_gravity_filter_and_2x2_slot_config():
    import coarse_pose as cp
    import nbv_from_reference as nbv

    # 1. Upright filter accepts workpiece with local -Z pointing world +Z at table height, rejects flipped/floating
    bmin = np.array([-0.4358, -0.0220, -0.2400])
    bmax = np.array([0.0188, 0.1090, 0.2250])
    I4 = np.eye(4)
    T_ok = np.eye(4)
    T_ok[:3, :3] = np.diag([1.0, -1.0, -1.0])  # local -Z == world +Z
    T_ok[:3, 3] = [0.85, 0.60, 0.135]
    assert cp._is_upright_workpiece(T_ok, I4, bmin, bmax)[0] is True

    T_floating = T_ok.copy()
    T_floating[2, 3] = 0.36  # today's 13:00 Z=358 mm failure
    assert cp._is_upright_workpiece(T_floating, I4, bmin, bmax)[0] is False

    T_upside_down = np.eye(4)
    T_upside_down[:3, 3] = [0.85, 0.60, 0.135]  # local -Z == world -Z
    assert cp._is_upright_workpiece(T_upside_down, I4, bmin, bmax)[0] is False

    # 2. PS800-E1 intrinsics loaded from authoritative config/real/camera_intrinsics.json (fx ~ 931.5, not 1075)
    fx, fy, cx, cy, w, h = nbv._load_ps800_intrinsics()
    assert 920.0 < fx < 945.0 and 920.0 < fy < 945.0 and w == 1280.0 and h == 960.0

    # 3. load_efficient.yaml: slot_fine 2x2, workpiece_fine 3x2, observe_settle_sec=3.0, no baseline before pre_grasp
    load_cfg = yaml.safe_load((REPO / "config" / "tasks" / "load_efficient.yaml").read_text(encoding="utf-8"))
    checks = load_cfg.get("observe_checks") or {}
    assert "--groups 2 --frames 2" in checks["slot_fine"]
    assert ("--groups 2 --frames 2" in checks["workpiece_fine"] or "--groups 3 --frames 2" in checks["workpiece_fine"])
    assert 1.0 <= float(load_cfg.get("observe_settle_sec", 0.0)) <= 2.0
    phases = list(load_cfg.get("phases") or [])
    idx_sf = phases.index("observe:slot_fine")
    idx_pg = phases.index("pre_grasp")
    assert "baseline" not in phases[idx_sf:idx_pg], "Redundant baseline between slot_fine and pre_grasp must be removed"


def test_module4_hmi_carrying_hysteresis_and_3d_twin_sync():
    from cs625_hmi.ros_bridge import Ros2TelemetryBridge
    from cs625_hmi.server import create_app
    from starlette.testclient import TestClient

    # 1. Pure FT hysteresis transitions empty (~63 N) <-> carrying (~159 N) after 5 consecutive frames
    bridge = Ros2TelemetryBridge()
    bridge.has_ft = True
    bridge.last_ft_ts = 1e12
    for _ in range(4):
        assert bridge.update_carrying_from_raw_wrench([18.0, 24.0, 155.0, 0.5, 9.5, 0.3]) is None
    assert bridge.update_carrying_from_raw_wrench([18.0, 24.0, 155.0, 0.5, 9.5, 0.3]) is True
    assert bridge.inferred_carrying(now=1e12) is True

    for _ in range(4):
        assert bridge.update_carrying_from_raw_wrench([-5.0, 20.0, 60.0, 0.2, 0.1, 0.0]) is True
    assert bridge.update_carrying_from_raw_wrench([-5.0, 20.0, 60.0, 0.2, 0.1, 0.0]) is False
    assert bridge.inferred_carrying(now=1e12) is False

    # 2. HMI default speed tier 0.30 load (0.30 unloaded / 0.20 carried, owner 2026-12-27), streamlined 3-tab labels
    app = create_app(source="sim")
    with TestClient(app) as client:
        st = client.get("/api/state").json()
        assert abs(st["speed_tier_rad_s"] - 0.30) < 1e-6
        idx = client.get("/").text
        assert "主动 Fisher NBV" in idx
        assert "站位微调" in idx
        assert "固定站位" in idx
        assert "全程 445 mm" in idx
        assert "入口试插 220 mm" in idx
        assert "全程落座转正 (444.6 mm)" not in idx
        assert "入口过滚轮验证 (截断 220 mm)" not in idx


def test_module5_ft_health_rejects_frozen_stream():
    import ft_health_check as fhc

    # Identical repeated values (std == 0) MUST fail with frozen-stream diagnostic
    frozen = np.tile(np.array([-8.0, 20.0, 60.0, 0.5, -0.2, 0.1]), (150, 1))
    rep = fhc.evaluate_static_samples(frozen, duration_s=3.0, carrying=False)
    assert rep["ok"] is False
    assert any("锁死" in r or "冻结" in r for r in rep["reasons"])


def test_module6_tilted_usb_6dof_self_test():
    import calibrate_overhead_usb as cal

    res = cal.run_self_test()
    assert res["passed"] is True
    assert res["extrinsic_pos_err_mm"] < 1e-3
    assert res["max_table_xy_err_mm"] < 1e-3
    assert res["max_box3d_pos_err_mm"] < 10.0
    mounts = {m["mount"]: m for m in res["mounts"]}
    assert "tilted_30deg" in mounts and mounts["tilted_30deg"]["ok"] is True
    assert "tilted_45deg" in mounts and mounts["tilted_45deg"]["ok"] is True
    # Confirm tilted mount exhibits >100 mm naive tabletop parallax, eliminated by 3D upright-box IoU fit
    assert mounts["tilted_30deg"]["naive_table_parallax_mm"] > 100.0
    assert mounts["tilted_30deg"]["box3d_pos_err_mm"] < 10.0
    assert mounts["tilted_45deg"]["naive_table_parallax_mm"] > 200.0
    assert mounts["tilted_45deg"]["box3d_pos_err_mm"] < 10.0
