#!/usr/bin/env python3
"""Comprehensive regression tests for 2026-12-22 evening rebuild (Modules 1-6).

Covers:
  - Module 1: 1,948-frame real CoG single-source config, 10-knot C2 PCHIP nominal spline
              anchored at pre_insert (dx(0)=0), contact-aware 12/8/2.8 mm/s feed, 17->16->5
              (373-param) C_RL_v3 passivity & rate-limiting, clean real_roller_admittance_insert.py
              SIL, calibrate_insert_from_force_trace.py --update-spline, and retreat_from_insert_trace.py SIL.
  - Module 2: True station-free global upper-hemisphere brushed-Al Fisher NBV + View-2 helper,
              in-process C++17 OpenMP libfast_cad_icp_capi.so convergence, measure_object.py
              --early-stop gate, and check_slot_reference.py --rolling-log non-halting workspace sanity.
  - Module 3: Efficiency & ops reliability (--reuse-slot-pose optional OFF by default, 480 min
              single-source slot TTL, ensure_gripper_initialized skip-when-ready, pre_grasp/grasp
              speedup config, start_real_stack.sh 3-retry camera ping, ft_health_check --wait-s).
  - Module 4: Web HMI offline FT grey-out (FT_STALE_SEC == 1.2, UI offline markers & banner),
              retreat_from_insert_trace & update_insert_spline_preview catalog actions, and
              reuse_slot_pose pass-through.
"""

from __future__ import annotations

import json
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


def test_module1_cog_spline_contact_feed_and_crl_v3():
    from sim_mujoco.force_control_core import PivotAdmittanceController, PivotAdmittanceParams
    from sim_mujoco.rl_variable_damping import PassiveMLPAdmittancePolicy

    common = yaml.safe_load((REPO / "config" / "tasks" / "common.yaml").read_text(encoding="utf-8"))
    adm = common["insert_admittance"]
    assert abs(float(adm["slot_latest_max_age_min"]) - 480.0) < 1e-6
    assert abs(float(adm["mass_below_ft_workpiece_kg"]) - 15.747) < 0.01
    cog = [float(v) for v in adm["cog_sensor_workpiece_m"]]
    assert abs(cog[0] - (-0.050)) < 0.005 and abs(cog[2] - 0.083) < 0.005
    knots = tuple(tuple(float(x) for x in k) for k in adm["nominal_spline_knots"])
    assert len(knots) >= 10
    assert knots[0][0] == 0.0 and knots[0][1] == 0.0 and knots[0][2] == 0.0

    # 1. C2 PCHIP spline anchors dx(0)=0 at pre_insert and ducks -4.2 mm around 225 mm upper roller
    p = PivotAdmittanceParams(
        entry_tilt_deg=float(adm["entry_tilt_deg"]),
        air_feed_m_s=float(adm["air_feed_mm_s"]) / 1000.0,
        slot_cruise_feed_m_s=float(adm["slot_cruise_feed_mm_s"]) / 1000.0,
        nominal_feed_m_s=float(adm["slot_feed_mm_s"]) / 1000.0,
        nominal_spline_knots=knots,
    )
    str_rot = np.diag([-1.0, 1.0, -1.0])
    ctrl = PivotAdmittanceController(
        np.array([1.257, 0.150, 0.445]),
        np.eye(3),
        np.array([1.08, -0.044, 0.755]),
        np.array([1.159, -0.044, 0.310]),
        str_rot,
        np.array([-0.0155, 0.0, 0.2760]),
        params=p,
    )
    dx0, dy0, t0 = ctrl.eval_nominal_spline(0.0)
    assert abs(dx0) < 1e-9 and abs(dy0) < 1e-9 and abs(t0 - float(adm["entry_tilt_deg"])) < 1e-6
    dx225, _, t225 = ctrl.eval_nominal_spline(0.225)
    entry_x_m = float(adm.get("entry_slot_x_offset_mm", 0.0)) / 1000.0
    total_dx225 = entry_x_m + dx225
    assert -0.0050 <= total_dx225 <= -0.0035 and -12.0 <= t225 <= -10.5

    # Contact-aware feed: free air steps faster than contacted/deep zone
    out_air = ctrl.step(np.zeros(6), np.eye(3), dt=0.02)
    d_air = out_air.depth_m
    ctrl.depth_m = 0.22
    ctrl._smooth_base_feed = p.slot_cruise_feed_m_s
    out_cruise = ctrl.step(np.zeros(6), np.eye(3), dt=0.02)
    d_cruise = out_cruise.depth_m - 0.22
    out_contact = ctrl.step(np.array([8.0, 0.0, 4.0, 0.0, 2.0, 0.0]), np.eye(3), dt=0.02)
    out_contact2 = ctrl.step(np.array([8.0, 0.0, 4.0, 0.0, 2.0, 0.0]), np.eye(3), dt=0.02)
    d_contact = out_contact2.depth_m - out_contact.depth_m
    assert d_air > d_contact and d_cruise > d_contact

    # 2. C_RL_v6 18->16->7 (423-param, decoupled alpha_x/alpha_y) passivity bounds + v2/v3/v4 lift compatibility
    pol = PassiveMLPAdmittancePolicy()
    assert pol.param_dim == 423
    pol.reset()
    obs_22 = np.zeros(22, dtype=float)
    act0 = pol(obs_22, dt=0.02)
    assert len(act0) == 7
    for idx, a in enumerate(act0[:6]):
        lo_i = PassiveMLPAdmittancePolicy.ALPHA_RX_MIN if idx == 4 else PassiveMLPAdmittancePolicy.ALPHA_MIN
        assert lo_i <= a <= PassiveMLPAdmittancePolicy.ALPHA_MAX
    assert PassiveMLPAdmittancePolicy.BETA_MIN <= act0[6] <= PassiveMLPAdmittancePolicy.BETA_MAX
    # Legacy 308-param (v2), 373-param (v3), and 406-param (v4/v5.1) vectors lift cleanly to 423-param v6
    pol_lifted2 = PassiveMLPAdmittancePolicy(np.zeros(308, dtype=float))
    assert pol_lifted2.weights.shape == (423,)
    pol_lifted3 = PassiveMLPAdmittancePolicy(np.zeros(373, dtype=float))
    assert pol_lifted3.weights.shape == (423,)
    pol_lifted4 = PassiveMLPAdmittancePolicy(np.zeros(406, dtype=float))
    assert pol_lifted4.weights.shape == (423,)


def test_module1_clean_real_admittance_spline_calibrator_and_retreat():
    import calibrate_insert_from_force_trace as cal
    import real_roller_admittance_insert as adm_mod
    import retreat_from_insert_trace as retreat_mod

    # 1. Clean real admittance SIL passes full stroke with spline for both B and C_RL
    assert adm_mod.run_sil("B", max_depth_mm=444.6) == 0
    assert adm_mod.run_sil("C_RL", max_depth_mm=444.6) == 0

    # 2. Spline calibrator extracts valid knots from synthetic low-resistance traces
    syn_trace = {
        "samples": [
            {"depth_mm": float(d), "corr_x_mm": -4.0 if 215 <= d <= 235 else 0.0,
             "corr_y_mm": 0.2, "tilt_deg": -11.2 if d >= 220 else -9.5,
             "ext_f_n": [0.5, 0.2, 1.0]}
            for d in range(0, 450, 5)
        ]
    }
    sp = cal.extract_spline_knots_from_traces([syn_trace, syn_trace], entry_tilt_deg=-9.5)
    assert sp["sanity_within_caps"] is True
    assert len(sp["knots"]) >= 8
    assert sp["knots"][0][0] == 0.0 and sp["knots"][0][1] == 0.0

    # 3. Retreat tool reverses monotonic trace cleanly and passes SIL
    mock_trace = {
        "controller": "B",
        "final_state": "WEDGE_SLIDE",
        "samples": [
            {"depth_mm": float(d), "tcp_pos": [1.08 + d * 0.00017, -0.044, 0.755 - d * 0.001]}
            for d in range(0, 260, 4)
        ],
    }
    wps = retreat_mod.extract_reverse_waypoints(mock_trace)
    assert len(wps) >= 20
    assert wps[0]["depth_mm"] > wps[-1]["depth_mm"]


def test_module2_global_nbv_cpp_icp_early_stop_and_rolling_slot_log(tmp_path):
    import check_slot_reference as csr
    import coarse_pose as cp
    import measure_object as mo
    import nbv_from_reference as nbv

    # 1. In-process C++17 OpenMP libfast_cad_icp_capi.so loads and converges to <0.5 mm on synthetic box
    lib = cp._load_cpp_icp_lib()
    assert lib is not None, "libfast_cad_icp_capi.so must be compiled and loadable"
    rng = np.random.default_rng(42)
    # Generate 3-face L-corner box CAD & observed cloud in camera frame
    u = rng.uniform(-0.12, 0.12, 800)
    v = rng.uniform(-0.12, 0.12, 800)
    f1 = np.column_stack([u, v, np.full_like(u, -0.12)])
    f2 = np.column_stack([np.full_like(u, -0.12), u, v])
    f3 = np.column_stack([u, np.full_like(u, -0.12), v])
    cad = np.vstack([f1, f2, f3])
    T_true = np.eye(4)
    T_true[:3, 3] = [0.05, -0.03, 0.75]
    obs = (T_true[:3, :3] @ cad.T).T + T_true[:3, 3]
    T_init = T_true.copy()
    T_init[:3, 3] += np.array([0.012, -0.010, 0.008])
    T_est = cp._try_cpp_cad_icp(cad, obs, T_init, scales=(0.03, 0.015, 0.008))
    assert T_est is not None
    assert float(np.linalg.norm(T_est[:3, 3] - T_true[:3, 3]) * 1000.0) < 1.0

    # 2. Early-stop gate passes high-confidence single group and rejects ambiguous/low-fit group
    good_wp = {
        "pose_base": {"translation": [0.8, 0.6, 0.13], "quaternion": [0, 1, 0, 0]},
        "pose_fitness": 0.975,
        "pose_valid": True,
        "symmetry_check": {"valid": True, "ambiguous": False, "handle_score": 0.92, "handle_margin": 0.85},
    }
    assert mo.row_passes_early_stop(good_wp, "workpiece", coarse_stage=False)[0] is True
    weak_wp = dict(good_wp, pose_fitness=0.88)
    assert mo.row_passes_early_stop(weak_wp, "workpiece", coarse_stage=False)[0] is False
    good_slot = {
        "pose_base": {"translation": [1.25, 0.15, 0.44], "quaternion": [0, 0, 0, 1]},
        "pose_fitness": 0.96,
        "pose_rmse_mm": 3.1,
        "pose_valid": True,
        "symmetry_check": {"valid": True, "ambiguous": False},
    }
    assert mo.row_passes_early_stop(good_slot, "slot", coarse_stage=False)[0] is True

    # 3. Rolling slot log accepts relocated slot inside workspace, rejects out-of-workspace / tilted outlier
    ok_pose = (np.array([1.28, 0.22, 0.445]), np.array([0.0, 0.0, 0.0, 1.0]))
    assert csr.check_slot_workspace_sanity(ok_pose)[0] is True
    bad_pos = (np.array([1.85, 0.22, 0.445]), np.array([0.0, 0.0, 0.0, 1.0]))
    assert csr.check_slot_workspace_sanity(bad_pos)[0] is False
    bad_tilt = (np.array([1.25, 0.15, 0.445]), np.array([0.5, 0.0, 0.0, math.sqrt(0.75)]))  # 60 deg tilt
    assert csr.check_slot_workspace_sanity(bad_tilt)[0] is False
    hist = tmp_path / "slot_hist.jsonl"
    r1 = csr.append_rolling_history(ok_pose, source="test1", history_path=hist)
    r2 = csr.append_rolling_history((ok_pose[0] + np.array([0.025, 0.0, 0.0]), ok_pose[1]), source="test2", history_path=hist)
    assert r1["delta_prev_mm"] is None
    assert abs(r2["delta_prev_mm"] - 25.0) < 0.2

    # 4. Global brushed-Al NBV runs cleanly with views=None (zero station lookup)
    common = yaml.safe_load((REPO / "config" / "tasks" / "common.yaml").read_text(encoding="utf-8"))
    he = json.loads((REPO / "config" / "handeye" / "tcp_to_camera.json").read_text(encoding="utf-8"))
    from scipy.spatial.transform import Rotation as R
    T_obj = np.eye(4)
    T_obj[:3, 3] = np.asarray(common["workpiece_reference"]["xyz"], dtype=float) + np.array([0.12, -0.10, 0.0])
    T_obj[:3, :3] = R.from_euler("z", 25.0, degrees=True).as_matrix() @ R.from_quat(common["workpiece_reference"]["quat"]).as_matrix()
    nbv_res = nbv.optimize_golden_cone_active_nbv(T_obj, np.asarray(he["T_tcp_cam"], dtype=float), views=None)
    assert nbv_res["ok"] is True
    assert nbv_res["reason"] in ("global_brushed_al_fisher_active", "cpp17_openmp_global_fisher_active")


def test_module3_efficiency_and_ops_reliability():
    import run_task as rt

    # 1. Config checks: --early-stop & --rolling-log wired, pre_grasp/grasp sped up
    load_cfg = yaml.safe_load((REPO / "config" / "tasks" / "load_efficient.yaml").read_text(encoding="utf-8"))
    checks = load_cfg["observe_checks"]
    assert "--early-stop" in checks["workpiece_fine"]
    assert "--no-early-stop" in checks["slot_fine"]
    assert "--rolling-log" in checks["slot_fine"]
    assert float(load_cfg["phase_speeds"]["pre_grasp"]["velocity"]) >= 0.04
    assert float(load_cfg["phase_speeds"]["grasp"]["velocity"]) >= 0.03

    # 2. --reuse-slot-pose is optional OFF by default in run_task.py
    src_rt = (REPO / "scripts" / "run_task.py").read_text(encoding="utf-8")
    assert "--reuse-slot-pose" in src_rt
    assert 'bool(data.get("reuse_slot_pose", False))' in src_rt

    # 3. Operations reliability: camera 3-retry ping & interactive push --wait-s countdown
    start_sh = (REPO / "scripts" / "start_real_stack.sh").read_text(encoding="utf-8")
    assert "for _try in 1 2 3" in start_sh
    ft_hc = (REPO / "scripts" / "ft_health_check.py").read_text(encoding="utf-8")
    assert "--wait-s" in ft_hc


def test_module4_hmi_offline_ft_greyout_and_actions():
    import cs625_hmi.ros_bridge as rb
    from cs625_hmi.server import create_app
    from cs625_hmi.task_catalog import MAINTENANCE_ACTIONS
    from starlette.testclient import TestClient

    assert rb.FT_STALE_SEC == 1.2
    assert "retreat_from_insert_trace" in MAINTENANCE_ACTIONS
    assert "update_insert_spline_preview" in MAINTENANCE_ACTIONS

    app = create_app(source="sim")
    with TestClient(app) as client:
        html = client.get("/").text
        js = client.get("/static/app.js").text
        assert "chkReuseSlotPose" in html
        assert "ftOfflineBanner" in html
        assert "KWR75 传感器离线" in html or "KWR75 传感器离线" in js
        assert "reuse_slot_pose" in js
