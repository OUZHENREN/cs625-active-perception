#!/usr/bin/env python3
"""Slice 4 integration & parity tests:
1. Single-source common.yaml B_y=1400 & in-slot / straighten Y micro-centering parameters.
2. Mechanism 1 (in-slot Y micro-centering within +-2.0 mm cap) & Mechanism 2 (unfrozen STRAIGHTEN Y + no false back_wall_flush).
3. Zero-mock bit-for-bit Python vs compiled C++17 PassiveMlpPolicy v6 (423-param) JSON inference parity.
4. End-to-end MuJoCo eccentric-Y tight-slot physics verification + real_roller_admittance_insert.py --sil (B & C_RL).
"""

from __future__ import annotations

import math
import pathlib
import subprocess
import sys

import numpy as np
import yaml

REPO = pathlib.Path(__file__).resolve().parents[1]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))
if str(REPO / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO / "scripts"))


def test_common_yaml_slice4_y_centering_single_source():
    common = yaml.safe_load((REPO / "config" / "tasks" / "common.yaml").read_text(encoding="utf-8"))
    adm = common["insert_admittance"]
    # 2026-12-26 真机延迟稳定性回归：刚性铝槽侧壁 K_env≈20000 N/m + τ=0.22 s 要求 B_y > 2800 N·s/m，
    # 且真机默认关闭未校验延迟裕度的离散 Y 拨动（机制代码保留供仿真/消融测试）。
    assert float(adm["B_xyz"][0]) >= 2800.0
    assert float(adm["B_xyz"][1]) >= 2800.0
    assert float(adm["B_xyz"][2]) >= 1000.0
    assert adm["in_slot_y_center_enabled"] is False
    assert float(adm["in_slot_y_center_step_mm"]) == 0.5
    assert float(adm["in_slot_y_center_max_mm"]) == 2.0
    assert float(adm["in_slot_y_center_min_depth_mm"]) == 140.0
    assert adm["straighten_y_center_enabled"] is False
    assert float(adm["straighten_y_center_max_mm"]) == 2.0
    assert float(adm["straighten_y_center_m_trigger_nm"]) == 2.0


def test_mechanism1_in_slot_y_centering_and_mechanism2_straighten_y_unfrozen():
    from sim_mujoco.force_control_core import ContactState, PivotAdmittanceController, PivotAdmittanceParams

    p = PivotAdmittanceParams(k_lat_zero=False, in_slot_y_center_enabled=True, straighten_y_center_enabled=True)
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
    # Mechanism 1: mid-slot unilateral +Fy=5.0 N + Fz=11.0 N binding shifts +Y within +-2.0 mm budget
    ctrl.depth_m = 0.220
    ctrl.state = ContactState.WEDGE_SLIDE
    w_bind = np.array([0.0, 5.0, 11.0, 0.0, 2.5, 0.0], dtype=float)
    for _ in range(18):
        out = ctrl.step(w_bind, np.eye(3), dt=0.02)
    assert out.corr_xyz_mm[1] > 0.4, f"Mechanism 1 did not shift +Y under +Fy binding: {out.corr_xyz_mm}"
    assert abs(ctrl._inslot_y_cum_m) <= p.in_slot_y_center_max_m + 1e-6
    assert ctrl._inslot_y_steps_count > 0

    # Mechanism 2: STRAIGHTEN must NOT freeze Y and must NOT trigger false back_wall_flush when Fx=0
    ctrl2 = PivotAdmittanceController(
        np.array([1.257, 0.150, 0.445]),
        np.eye(3),
        np.array([1.08, -0.044, 0.755]),
        np.array([1.159, -0.044, 0.310]),
        str_rot,
        np.array([-0.0155, 0.0, 0.2760]),
        params=p,
    )
    ctrl2.depth_m = 0.442
    ctrl2.state = ContactState.STRAIGHTEN
    ctrl2._straighten_progress = 0.25
    y0_mm = float(ctrl2.e_xyz[1] * 1000.0)
    w_pinch = np.array([0.0, 5.0, 10.0, 0.0, -3.2, 0.0], dtype=float)
    for _ in range(15):
        out2 = ctrl2.step(w_pinch, np.eye(3), dt=0.02)
    assert out2.state == ContactState.STRAIGHTEN, "Side-wall pinch with Fx=0 must NOT falsely halt straightening"
    assert out2.corr_xyz_mm[1] > y0_mm + 0.3, f"STRAIGHTEN failed to yield +Y under pinch: {y0_mm} -> {out2.corr_xyz_mm[1]}"
    assert abs(float(ctrl2.e_xyz[1]) - ctrl2._str_y_anchor_m) <= p.straighten_y_center_max_m + 1e-6
    assert ctrl2._str_y_steps_count > 0


def test_zero_mock_cpp17_vs_python_crl_v6_json_parity():
    """Run the real compiled C++17 test_admittance_cpp binary on archived 2026-12-28 220ms-lag
    423-param C_RL_v6 JSON and verify < 1e-8 parity against Python PassiveMLPAdmittancePolicy."""
    from sim_mujoco.rl_variable_damping import PassiveMLPAdmittancePolicy

    json_path = REPO / "docs" / "evidence" / "thesis_mujoco_benchmarks_20261228" / "rl_passive_mlp_policy.json"
    npz_path = REPO / "docs" / "evidence" / "thesis_mujoco_benchmarks_20261228" / "rl_passive_mlp_policy.npz"
    cpp_bin = REPO / "build" / "cs625_motion_adapter" / "test_admittance_cpp"

    assert json_path.is_file(), f"Missing archived 2026-12-28 C_RL_v6 JSON: {json_path}"
    assert npz_path.is_file(), f"Missing archived 2026-12-28 C_RL_v6 NPZ: {npz_path}"
    assert cpp_bin.is_file(), f"Missing compiled C++17 binary: {cpp_bin}"

    proc = subprocess.run(
        [str(cpp_bin), "--eval-json", str(json_path)],
        capture_output=True,
        text=True,
        timeout=10,
        check=True,
    )
    cpp_rows = [
        [float(x) for x in line.strip().split(",")]
        for line in proc.stdout.strip().splitlines()
        if line.strip()
    ]
    assert len(cpp_rows) == 3 and all(len(r) == 7 for r in cpp_rows)

    py_pol = PassiveMLPAdmittancePolicy.load(npz_path)
    py_pol.reset()
    assert py_pol.ALPHA_MIN == 0.85 and py_pol.ALPHA_RX_MIN == 0.70 and py_pol.ALPHA_MAX == 2.50
    assert py_pol.param_dim == 423 and py_pol.weights.shape == (423,)
    for step in range(3):
        obs = np.array(
            [math.sin(0.37 * (i + 1) + 0.91 * (step + 1)) * 0.85 for i in range(22)],
            dtype=float,
        )
        py_out = py_pol(obs, dt=0.02)
        max_diff = max(abs(float(a) - float(b)) for a, b in zip(py_out, cpp_rows[step]))
        assert max_diff < 1e-8, f"Step {step} C++17 vs Python mismatch {max_diff}: py={py_out} cpp={cpp_rows[step]}"


def test_mujoco_eccentric_y_binding_and_real_insert_sil():
    from sim_mujoco.rl_variable_damping import PassiveMLPAdmittancePolicy, evaluate_insertion_episode

    npz_path = REPO / "docs" / "evidence" / "thesis_mujoco_benchmarks_20261228" / "rl_passive_mlp_policy.npz"
    pol = PassiveMLPAdmittancePolicy.load(npz_path)

    res = evaluate_insertion_episode(
        weights=pol.weights,
        use_policy=True,
        trial_id=6002,
        dx_mm=-0.32,
        dy_mm=2.04,
        dyaw_deg=0.78,
        dpitch_deg=-0.62,
        droll_deg=-0.90,
        floor_dz_mm=-2.21,
        slot_mu=0.37,
        solref_tc=0.0012,
        narrow_y_mm=1.28,
        delay_ms=60.0,
        servo_tau_s=0.24,
        ft_rate_hz=32.0,
    )
    assert res["success"], f"2026-12-28 C_RL_v6 failed tight eccentric-Y MuJoCo stress test: {res}"
    assert res["depth_mm"] >= 449.0 and res["tilt_deg"] <= 1.0
    assert res["alpha_min"] >= PassiveMLPAdmittancePolicy.ALPHA_RX_MIN - 1e-6 and res["alpha_max"] <= 2.50 + 1e-6

    for ctrl_mode in ("B", "C_RL"):
        p = subprocess.run(
            [sys.executable, str(REPO / "scripts" / "real_roller_admittance_insert.py"), "--sil", "--controller", ctrl_mode],
            cwd=str(REPO),
            capture_output=True,
            text=True,
            timeout=30,
        )
        assert p.returncode == 0, f"real_roller_admittance_insert --sil --controller {ctrl_mode} failed:\n{p.stdout}\n{p.stderr}"
