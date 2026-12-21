#!/usr/bin/env python3
"""Phase 2 offline unit & physics regression tests for MuJoCo 4.1 stack and freedrive_guard."""

from __future__ import annotations

import pathlib
import sys

import numpy as np
import pytest

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

import freedrive_guard as fg
from sim_mujoco.force_control_core import (
    AdmittanceHandGuide,
    ContactState,
    HandGuideParams,
    KWR75WrenchProcessor,
    PivotAdmittanceController,
    PivotAdmittanceParams,
)
from sim_mujoco.gate0_grasp_spike import run_single_gate0_trial, verify_arm_fk_matches_ros
from sim_mujoco.test_hand_guide import run_hand_guide_verification


def test_cs625_mujoco_fk_matches_ros_under_half_mm():
    fk = verify_arm_fk_matches_ros()
    assert fk["passed"], f"FK mismatch: {fk}"
    assert fk["pos_err_mm"] < 0.5
    assert fk["rot_err_deg"] < 0.1


def test_gate0_form_closure_and_negative_control():
    nom = run_single_gate0_trial("pytest_nom", friction_mu=0.10, expand_mm_per_side=26.0, lift_mm=155.0)
    assert nom.passed and nom.post_seat_slip_mm < 1.0 and nom.max_tilt_deg < 0.5
    neg = run_single_gate0_trial("pytest_neg", friction_mu=0.10, expand_mm_per_side=0.0, lift_mm=155.0)
    assert neg.passed and abs(neg.workpiece_lift_mm) < 2.0
    low_mu = run_single_gate0_trial("pytest_low_mu", friction_mu=0.02, expand_mm_per_side=26.0, lift_mm=155.0)
    assert low_mu.passed and low_mu.post_seat_slip_mm < 1.0


def test_hand_guide_safety_and_mujoco_verification():
    res = run_hand_guide_verification()
    assert res["passed"], f"Hand-guide failed: {res}"
    assert res["idle_drift_mm"] < 1.0
    assert res["max_cartesian_speed_m_s"] <= 0.0801
    assert res["virtual_wall_clamped"] is True
    assert res["deadman_stopped"] is True


def test_freedrive_guard_interlocks():
    ok_l, msg_l = fg.check_preconditions(carrying_workpiece=True, gripper_span_mm=240.0)
    assert not ok_l and "REFUSE" in msg_l
    ok_s, msg_s = fg.check_preconditions(carrying_workpiece=False, gripper_span_mm=292.0)
    assert not ok_s and "REFUSE" in msg_s
    ok_e, _ = fg.check_preconditions(carrying_workpiece=False, gripper_span_mm=240.0)
    assert ok_e
    assert fg.main(["--dry-run"]) == 0


def test_pivot_admittance_kz_zero_and_damping_hook():
    p = PivotAdmittanceParams()
    assert p.K_xyz[2] == 0.0
    called = []

    def hook(obs):
        called.append(len(obs))
        return 1.5

    ctrl = PivotAdmittanceController(
        slot_origin_pos=np.array([1.257, 0.150, 0.445]),
        slot_origin_rot=np.eye(3),
        pre_insert_tcp_pos=np.array([1.05, -0.04, 0.74]),
        straighten_tcp_pos=np.array([1.15, -0.04, 0.30]),
        straighten_tcp_rot=np.diag([-1.0, 1.0, -1.0]),
        tcp_to_pivot_m=np.array([-0.0155, 0.0, 0.276]),
        params=p,
        damping_scale_fn=hook,
    )
    out = ctrl.step(np.zeros(6), np.eye(3), 0.02)
    assert not out.aborted
    assert out.damping_scale == 1.5
    assert called == [18]


def test_motor_guard_collision_and_payload_sag_under_half_mm():
    import mujoco
    from sim_mujoco.cell_env import CS625MuJoCoCell
    from sim_mujoco.geometry_extract import pose_to_mat
    from sim_mujoco.ik_trajectory import solve_site_ik

    cell = CS625MuJoCoCell()
    try:
        wp_p0, wp_r0 = cell.get_workpiece_pose()
        giw = cell.cfgs["common"]["grasp_in_workpiece_frame"]
        T_w_m0 = np.eye(4); T_w_m0[:3, :3] = wp_r0; T_w_m0[:3, 3] = wp_p0
        T_w_g = T_w_m0 @ pose_to_mat(giw["translation"], giw["quaternion"])
        g_rot = T_w_g[:3, :3]

        # Negative control: -5 mm along tool +X MUST collide motor guard against workpiece front plate
        p_bad = T_w_g[:3, 3] + g_rot @ np.array([-0.005, 0.0, 0.0])
        ik_bad = solve_site_ik(cell.model, p_bad, g_rot, q_init=cell.get_arm_joints(), mode="sim_relaxed")
        cell.set_arm_joints_immediate(ik_bad.q, finger_q_m=0.0)
        mujoco.mj_forward(cell.model, cell.data)
        assert cell.check_motor_guard_collision() is True
        assert cell.get_motor_guard_clearance_mm() < 0.0

        # Positive control: +10 mm backoff & +1.5 mm safe grasp MUST be collision-free
        p_backoff = T_w_g[:3, 3] + g_rot @ np.array([0.010, 0.0, 0.0])
        ik_b = solve_site_ik(cell.model, p_backoff, g_rot, q_init=cell.get_arm_joints(), mode="sim_relaxed")
        cell.set_arm_joints_immediate(ik_b.q, finger_q_m=0.0)
        mujoco.mj_forward(cell.model, cell.data)
        assert cell.check_motor_guard_collision() is False
        assert cell.get_motor_guard_clearance_mm() >= 9.5

        p_safe = T_w_g[:3, 3] + g_rot @ np.array([0.0015, 0.0, 0.0])
        ik_s = solve_site_ik(cell.model, p_safe, g_rot, q_init=ik_b.q, mode="sim_relaxed")
        cell.set_arm_joints_immediate(ik_s.q, finger_q_m=0.0)
        mujoco.mj_forward(cell.model, cell.data)
        assert cell.check_motor_guard_collision() is False
        assert cell.get_motor_guard_clearance_mm() >= 1.8

        # Payload feedforward check: lifting 9.85 kg workpiece has TCP vertical sag < 0.5 mm
        cell.command_gripper_span_mm(292.0, duration_s=0.35)
        cell.set_payload_compensation(True)
        p_lift = p_safe + np.array([0.0, 0.0, 0.080])
        cell.move_to_pose_cartesian(p_lift, g_rot, linear_speed_m_s=0.06, settle_s=0.25)
        tcp_p, _ = cell.get_tcp_pose()
        assert abs((tcp_p[2] - p_lift[2]) * 1000.0) < 0.5
    finally:
        cell.close()


def test_passive_mlp_policy_identity_bounds_and_rate_limit():
    from sim_mujoco.rl_variable_damping import PassiveMLPAdmittancePolicy

    # Zero-initialized policy outputs exact [1, 1, 1, 1] (= analytical baseline B)
    p0 = PassiveMLPAdmittancePolicy()
    assert p0.param_dim == 308
    out0 = p0(np.ones(18), dt=0.02)
    assert out0 == (1.0, 1.0, 1.0, 1.0)

    # Large random weights still strictly respect passivity bounds [0.35, 3.00] & |d(alpha)/dt| <= 4.0/s
    rng = np.random.default_rng(42)
    p_rand = PassiveMLPAdmittancePolicy(rng.normal(0.0, 5.0, size=p0.param_dim))
    p_rand.reset()
    prev = (1.0, 1.0, 1.0)
    for k in range(50):
        obs = rng.normal(0.0, 3.0, size=18)
        a_xy, a_z, a_ry, beta = p_rand(obs, dt=0.02)
        for a, pa in zip((a_xy, a_z, a_ry), prev):
            assert PassiveMLPAdmittancePolicy.ALPHA_MIN <= a <= PassiveMLPAdmittancePolicy.ALPHA_MAX
            assert abs(a - pa) / 0.02 <= PassiveMLPAdmittancePolicy.MAX_RATE_PER_S + 1e-6
        assert PassiveMLPAdmittancePolicy.BETA_MIN <= beta <= PassiveMLPAdmittancePolicy.BETA_MAX
        prev = (a_xy, a_z, a_ry)
