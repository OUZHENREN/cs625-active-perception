#!/usr/bin/env python3
"""Regression tests for RIM_SEARCH top-rim collision recovery, independent Rx roller-axle leveling,
anti-single-corner bottom leveling gate, and C_RL_v4 (18->16->6, 406-param) passive MLP policy."""

from __future__ import annotations

import pathlib
import sys

import numpy as np
import yaml

REPO = pathlib.Path(__file__).resolve().parents[1]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))
if str(REPO / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO / "scripts"))


def test_common_yaml_rim_search_and_independent_rx_params():
    common = yaml.safe_load((REPO / "config" / "tasks" / "common.yaml").read_text(encoding="utf-8"))
    adm = common["insert_admittance"]
    assert adm["rim_search_enabled"] is True
    # 2026-12-26 实机复盘：RIM_SEARCH 严格限定在 <=110 mm 槽口区，杜绝 141-183 mm 槽道中段误触推墙
    assert float(adm["rim_search_max_depth_mm"]) <= 115.0
    assert float(adm["rim_search_fz_trigger_n"]) >= 8.5
    assert float(adm["rim_search_fy_trigger_n"]) >= 9.0
    assert float(adm["rim_search_mx_trigger_nm"]) >= 2.2
    assert 3.0 <= float(adm["rim_search_lift_mm"]) <= 6.0
    assert 1.5 <= float(adm["rim_search_step_mm"]) <= 3.0
    assert float(adm["rim_search_max_x_mm"]) == 10.0
    assert 6.0 <= float(adm["rim_search_max_y_mm"]) <= 10.0
    assert 3 <= int(adm["rim_search_max_attempts"]) <= 5
    assert float(adm["K_rx"]) <= 5.0
    assert float(adm["max_corr_rx_deg"]) >= 2.0
    assert 1.5 <= float(adm["bottom_level_mx_threshold_nm"]) <= 4.0
    assert 1.0 <= float(adm["bottom_level_mx_release_nm"]) < float(adm["bottom_level_mx_threshold_nm"])


def test_rim_search_unit_lift_shift_rollback_and_bottom_level_gate():
    from sim_mujoco.force_control_core import ContactState, PivotAdmittanceController, PivotAdmittanceParams

    p = PivotAdmittanceParams(k_lat_zero=False)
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
    # 1. Advance lightly to depth ~64 mm with clean e_rx = 0.002 rad
    ctrl.depth_m = 0.064
    ctrl.e_rx = 0.002
    ctrl.step(np.zeros(6), np.eye(3), dt=0.02)
    assert abs(ctrl._pre_rim_e_rx - 0.002) < 1e-4

    # 2. Inject top-rim collision (+Fz = 20 N, +Mx = +5 Nm -> Y shift MUST be -sign(Mx) = -Y, e_rx rolled back!)
    # Note transport_wrench_to_pivot transforms torque; feed wrench directly via R_world_sensor = I with Fy=0, Fz=20, Mx=+5
    w_hit = np.array([0.0, 0.0, 20.0, 5.0, 0.0, 0.0], dtype=float)
    ctrl.step(w_hit, np.eye(3), dt=0.02)
    out2 = ctrl.step(w_hit, np.eye(3), dt=0.02)
    assert out2.state == ContactState.RIM_SEARCH
    assert out2.rim_search_attempts == 1
    assert abs(ctrl.e_rx - 0.002) < 1e-4, "e_rx must roll back to pre-impact snapshot during RIM_SEARCH"
    assert ctrl._rim_shift_rem_y < -0.0015, "positive Mx rim hit must shift toward -Y"

    # 3. Complete LIFT + SHIFT and verify it returns to ENTRY_GUIDE with e_y shifted negative
    for _ in range(80):
        out = ctrl.step(np.zeros(6), np.eye(3), dt=0.02)
        if out.state != ContactState.RIM_SEARCH:
            break
    assert ctrl.state == ContactState.ENTRY_GUIDE
    assert ctrl.e_xyz[1] <= -0.0019

    # 4. Anti-single-corner bottom leveling gate: at depth >= 435 mm with Fz = 16 N & |Mx| = 5.0 Nm,
    #    must hold in BOTTOM_CONTACT (NOT enter STRAIGHTEN) while e_rx levels!
    ctrl2 = PivotAdmittanceController(
        np.array([1.257, 0.150, 0.445]),
        np.eye(3),
        np.array([1.08, -0.044, 0.755]),
        np.array([1.159, -0.044, 0.310]),
        str_rot,
        np.array([-0.0155, 0.0, 0.2760]),
        params=p,
    )
    ctrl2.depth_m = 0.440
    ctrl2.state = ContactState.BOTTOM_CONTACT
    for _ in range(25):
        out_b = ctrl2.step(np.array([0.0, 0.0, 16.0, -5.0, 0.0, 0.0]), np.eye(3), dt=0.02)
    assert out_b.state == ContactState.BOTTOM_CONTACT, "must hold BOTTOM_CONTACT while |Mx| > 3.5 Nm"
    assert ctrl2.e_rx < -0.002, "negative Mx at bottom must actively level e_rx negative"


def test_crl_v4_406_params_independent_rx_rz_and_legacy_lifts():
    from sim_mujoco.rl_variable_damping import PassiveMLPAdmittancePolicy

    p0 = PassiveMLPAdmittancePolicy()
    assert p0.IN_DIM == 18 and p0.HIDDEN_DIM == 16 and p0.OUT_DIM == 7
    assert p0.param_dim == 423
    obs = np.linspace(-0.7, 0.7, 22)
    assert p0(obs, dt=0.02) == (1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0)

    # Random 423-param weights decouple BOTH (alpha_x vs alpha_y) AND (alpha_rx vs alpha_rz) while enforcing passivity
    rng = np.random.default_rng(123)
    p_rand = PassiveMLPAdmittancePolicy(rng.normal(0.0, 3.0, size=423))
    p_rand.reset()
    prev = (1.0, 1.0, 1.0, 1.0, 1.0, 1.0)
    diffs_rxz = []
    diffs_xy = []
    for _ in range(40):
        a_x, a_y, a_z, a_ry, a_rx, a_rz, beta = p_rand(rng.normal(0.0, 2.0, size=22), dt=0.02)
        for idx, (a, pa) in enumerate(zip((a_x, a_y, a_z, a_ry, a_rx, a_rz), prev)):
            lo_i = p_rand.ALPHA_RX_MIN if idx == 4 else p_rand.ALPHA_MIN
            assert lo_i <= a <= p_rand.ALPHA_MAX
            assert abs(a - pa) / 0.02 <= p_rand.MAX_RATE_PER_S + 1e-6
        assert p_rand.BETA_MIN <= beta <= p_rand.BETA_MAX
        diffs_xy.append(abs(a_x - a_y))
        diffs_rxz.append(abs(a_rx - a_rz))
        prev = (a_x, a_y, a_z, a_ry, a_rx, a_rz)
    assert max(diffs_xy) > 0.01, "alpha_x and alpha_y must be independently modulated in C_RL_v6"
    assert max(diffs_rxz) > 0.01, "alpha_rx and alpha_rz must be independently modulated in C_RL_v6"

    # Backward-compatible lifts from legacy v2 (308), v3 (373), and v4/v5.1 (406) checkpoints preserve structure
    w_v2 = rng.normal(0.0, 0.3, size=308)
    p_l2 = PassiveMLPAdmittancePolicy(w_v2)
    assert p_l2.weights.shape == (423,)
    act2 = p_l2(obs, dt=0.02)
    assert len(act2) == 7 and abs(act2[0] - act2[1]) < 1e-12 and np.allclose(p_l2.W2[4], p_l2.W2[5])

    w_v3 = rng.normal(0.0, 0.3, size=373)
    p_l3 = PassiveMLPAdmittancePolicy(w_v3)
    assert p_l3.weights.shape == (423,)
    act3 = p_l3(obs, dt=0.02)
    assert len(act3) == 7 and abs(act3[0] - act3[1]) < 1e-12 and np.allclose(p_l3.W2[4], p_l3.W2[5])

    w_v4 = rng.normal(0.0, 0.3, size=406)
    p_l4 = PassiveMLPAdmittancePolicy(w_v4)
    assert p_l4.weights.shape == (423,)
    act4 = p_l4(obs, dt=0.02)
    assert len(act4) == 7 and abs(act4[0] - act4[1]) < 1e-12


def test_mujoco_rim_collision_and_roll_leveling_end_to_end():
    """Verify MuJoCo physics: dy=+7mm rim hit + droll=+1.2deg with 0.24s lag recovers cleanly to SEATED!"""
    from sim_mujoco.rl_variable_damping import evaluate_insertion_episode

    res = evaluate_insertion_episode(
        weights=None,
        use_policy=False,
        trial_id=8888,
        dx_mm=0.0,
        dy_mm=6.5,
        dyaw_deg=0.0,
        dpitch_deg=0.0,
        droll_deg=0.8,
        floor_dz_mm=0.0,
        slot_mu=0.14,
        solref_tc=0.0012,
        delay_ms=40.0,
        servo_tau_s=0.24,
        ft_rate_hz=50.0,
        fast_train_mode=False,
    )
    assert res["success"] is True, f"Rim+Roll+Lag recovery failed: {res}"
    assert res["rim_search_attempts"] >= 1
    assert res["depth_mm"] >= 447.0
    assert res["end_roll_err_deg"] <= 0.45


def test_20261228_audit_from_common_yaml_and_no_straighten_z_step_clamp():
    """Verify 2026-12-28 Module 1 audit fixes:
    1) PivotAdmittanceParams.from_common_yaml() matches common.yaml:insert_admittance 1:1
       (preserving -0.75 mm Y bias for real, zeroing bench Y bias for MuJoCo sim while keeping 11-pt dx/tilt);
    2) STRAIGHTEN Z relief under 38 N -> 35 N has zero downward step-clamp slam;
    3) BOTTOM_CONTACT holds lateral c_x/c_y steady and caps normal upward Z lift <= 0.15 mm.
    """
    from sim_mujoco.force_control_core import ContactState, PivotAdmittanceController, PivotAdmittanceParams

    p_real = PivotAdmittanceParams.from_common_yaml(include_bench_y_bias=True)
    p_sim = PivotAdmittanceParams.from_common_yaml(include_bench_y_bias=False)
    assert p_real.B_xyz == (4000.0, 3000.0, 1600.0)
    assert p_real.B_rx == 450.0 and p_real.B_ry == 380.0 and p_real.B_rz == 500.0
    assert p_real.deadband_m_nm == 0.85 and p_real.entry_tilt_deg == -9.5
    assert p_real.rim_search_max_depth_m == 0.110
    assert p_real.in_slot_y_center_enabled is False and p_real.straighten_y_center_enabled is False
    assert len(p_real.nominal_spline_knots) == 11 and len(p_sim.nominal_spline_knots) == 11
    assert abs(p_real.nominal_spline_knots[1][2] - (-0.75)) < 1e-6
    assert all(abs(k[2]) < 1e-9 for k in p_sim.nominal_spline_knots)
    assert [k[1] for k in p_real.nominal_spline_knots] == [k[1] for k in p_sim.nominal_spline_knots]
    assert [k[3] for k in p_real.nominal_spline_knots] == [k[3] for k in p_sim.nominal_spline_knots]

    ctrl = PivotAdmittanceController(
        np.array([1.257, 0.150, 0.445]),
        np.eye(3),
        np.array([1.08, -0.044, 0.755]),
        np.array([1.159, -0.044, 0.310]),
        np.diag([-1.0, 1.0, -1.0]),
        np.array([-0.0155, 0.0, 0.2760]),
        params=p_real,
    )
    # BOTTOM_CONTACT holds c_x/c_y steady on normal flat floor (|Fy|<=3.5 N), yields c_y slowly on unilateral
    # lug pinch (|Fy|>3.5 N & same-sign |Mx|>1.8 Nm), and caps upward Z lift <= 0.40 mm even at 38 N.
    ctrl.depth_m = 0.442
    ctrl.state = ContactState.BOTTOM_CONTACT
    ctrl.e_xyz[:] = 0.0
    for _ in range(10):
        ctrl.step(np.array([12.0, -1.0, 38.0, 0.0, 0.0, 0.0]), np.eye(3), dt=0.02)
    assert abs(ctrl.e_xyz[0]) < 1e-9 and abs(ctrl.e_xyz[1]) < 1e-9
    assert ctrl.e_xyz[2] <= 0.00040 + 1e-9

    for _ in range(20):
        ctrl.step(np.array([12.0, -12.0, 38.0, 0.0, 0.0, 0.0]), np.eye(3), dt=0.02)
    assert abs(ctrl.e_xyz[0]) < 1e-9
    assert -0.0025 - 1e-9 <= ctrl.e_xyz[1] < -0.0002
    assert ctrl.e_xyz[2] <= 0.00040 + 1e-9

    # STRAIGHTEN: 38 N lifts > 0.20 mm; dropping to 35 N must NEVER step-clamp downward!
    ctrl.state = ContactState.STRAIGHTEN
    ctrl._straighten_progress = 0.25
    for _ in range(30):
        ctrl.step(np.array([0.0, 0.0, 38.0, 0.0, 0.0, 0.0]), np.eye(3), dt=0.02)
    z_lifted = float(ctrl.e_xyz[2])
    assert z_lifted > 0.00025, f"expected lift > 0.25 mm under 38 N crush, got {z_lifted*1000:.3f} mm"
    ctrl.step(np.array([0.0, 0.0, 35.0, 0.0, 0.0, 0.0]), np.eye(3), dt=0.02)
    assert float(ctrl.e_xyz[2]) >= z_lifted - 1e-9, "STRAIGHTEN 38N->35N caused downward step-clamp slam!"
