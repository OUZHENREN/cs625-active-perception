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
    assert called == [22]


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

    # Zero-initialized v6 policy (18->16->7, 423 params, decoupled alpha_x/alpha_y) outputs exact identity (= analytical B)
    p0 = PassiveMLPAdmittancePolicy()
    assert p0.param_dim == 423
    out0 = p0(np.ones(22), dt=0.02)
    assert out0 == (1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0)

    # Large random weights still strictly respect passivity bounds [0.35, 3.00] & |d(alpha)/dt| <= 4.0/s
    rng = np.random.default_rng(42)
    p_rand = PassiveMLPAdmittancePolicy(rng.normal(0.0, 5.0, size=p0.param_dim))
    p_rand.reset()
    prev = (1.0, 1.0, 1.0, 1.0, 1.0, 1.0)
    for k in range(50):
        obs = rng.normal(0.0, 3.0, size=22)
        a_x, a_y, a_z, a_ry, a_rx, a_rz, beta = p_rand(obs, dt=0.02)
        for idx, (a, pa) in enumerate(zip((a_x, a_y, a_z, a_ry, a_rx, a_rz), prev)):
            lo_i = PassiveMLPAdmittancePolicy.ALPHA_RX_MIN if idx == 4 else PassiveMLPAdmittancePolicy.ALPHA_MIN
            assert lo_i <= a <= PassiveMLPAdmittancePolicy.ALPHA_MAX
            assert abs(a - pa) / 0.02 <= PassiveMLPAdmittancePolicy.MAX_RATE_PER_S + 1e-6
        assert PassiveMLPAdmittancePolicy.BETA_MIN <= beta <= PassiveMLPAdmittancePolicy.BETA_MAX
        prev = (a_x, a_y, a_z, a_ry, a_rx, a_rz)


def test_four_mechanism_roller_lug_wedge_and_manual72_lock():
    """Verify all 4 CAD-exact roller/lug/wedge interlocks + perturbed seating + Manual #72 0-deg pull-out lock."""
    import math
    import mujoco
    from scipy.spatial.transform import Rotation as R
    from sim_mujoco.cell_env import CS625MuJoCoCell
    from sim_mujoco.geometry_extract import pose_to_mat, xyzw_to_wxyz
    from sim_mujoco.ik_trajectory import solve_site_ik
    from sim_mujoco.run_full_pipeline_demo import derive_live_insertion_chain

    cell = CS625MuJoCoCell()
    try:
        # 1. Verify all 4 mechanical interlock geoms + Y entry chamfers exist in compiled MJCF
        required_geoms = [
            "mod_roller_left", "mod_roller_right",
            "mod_mid_lug_left", "mod_mid_lug_right",
            "mod_lower_side_left", "mod_lower_side_right",
            "slot_groove_left_front", "slot_groove_left_back", "slot_groove_left_seat",
            "slot_groove_right_front", "slot_groove_right_back", "slot_groove_right_seat",
            "slot_upper_roller_left", "slot_upper_roller_right",
            "slot_outer_ramp_left", "slot_outer_ramp_right",
            "slot_wall_y_neg_chamfer", "slot_wall_y_pos_chamfer",
        ]
        for gname in required_geoms:
            assert mujoco.mj_name2id(cell.model, mujoco.mjtObj.mjOBJ_GEOM, gname) >= 0, f"missing geom {gname}"

        # 2. Positive control: perturbed -10 deg descent + locked-pivot +10 deg straighten seats cleanly
        s_pos_true = cell.slot_origin_xyz.copy()
        s_rot_true = R.from_quat(cell.slot_origin_xyzw).as_matrix()
        dR = R.from_euler("zyx", [0.5, -0.4, 0.0], degrees=True).as_matrix()
        s_pos_est = s_pos_true + s_rot_true @ np.array([0.0018, -0.0015, 0.0])
        s_rot_est = s_rot_true @ dR
        setup = cell.setup_grasped_at_pre_insert(slot_pos_est=s_pos_est, slot_rot_est=s_rot_est, entry_tilt_deg=-10.0)
        ft = KWR75WrenchProcessor(carrying_workpiece=True, latency_steps=2, noise_force_std_n=0.25, noise_torque_std_nm=0.015)
        ft.tare(cell.read_kwr75_raw(), cell.get_ft_site_rot())
        ctrl = PivotAdmittanceController(
            slot_origin_pos=setup["slot_pos_est"], slot_origin_rot=setup["slot_rot_est"],
            pre_insert_tcp_pos=setup["start_tcp_pos"], straighten_tcp_pos=setup["straighten_tcp_pos"],
            straighten_tcp_rot=setup["straighten_tcp_rot"], tcp_to_pivot_m=setup["tcp_to_pivot_m"],
            params=PivotAdmittanceParams(),
        )
        q_cur = cell.get_arm_joints()
        peak_fz = 0.0
        for _ in range(1500):
            R_ft = cell.get_ft_site_rot()
            w_ext = ft.process(cell.read_kwr75_raw(), R_ft)
            f_slot = s_rot_true.T @ (R_ft @ w_ext[:3])
            peak_fz = max(peak_fz, abs(float(f_slot[2])))
            out = ctrl.step(w_ext, R_ft, 0.02)
            if out.aborted or out.done:
                break
            ik = solve_site_ik(cell.model, out.target_tcp_pos, out.target_tcp_rot, q_init=q_cur, mode="sim_relaxed", max_iter=25)
            if ik.success:
                for sub in range(10):
                    a = (sub + 1) / 10.0
                    cell.data.ctrl[cell.arm_act_idx] = (1.0 - a) * q_cur + a * ik.q
                    cell.step_physics(1)
                q_cur = ik.q
            else:
                cell.step_physics(10)
        assert ctrl.state == ContactState.SEATED and not out.aborted
        assert peak_fz < 40.0
        # Release fingers & withdraw slightly -> verify physical self-supported upright seating!
        cell.set_payload_compensation(False)
        cell.command_gripper_span_mm(240.0, duration_s=0.30)
        cur_p, cur_r = cell.get_tcp_pose()
        cell.move_to_pose_cartesian(cur_p + np.array([0.0, 0.0, 0.05]), cur_r, linear_speed_m_s=0.08, settle_s=0.25)
        mp, mr = cell.get_workpiece_pose()
        mod_up = mr @ np.array([0.0, 0.0, -1.0])
        slot_up = s_rot_true @ np.array([0.0, 0.0, 1.0])
        tilt_err = math.degrees(math.acos(np.clip(float(np.dot(mod_up, slot_up)), -1.0, 1.0)))
        assert tilt_err < 0.6

        # 3. Negative control (Real-Machine Manual #72): straight-up 0-deg pull from seated MUST lock on slot_upper_roller!
        cell.reset()
        chain = derive_live_insertion_chain(s_pos_true, cell.slot_origin_xyzw, entry_tilt_deg=-10.0)
        str_pos, str_rot = chain["straighten"]
        giw = cell.cfgs["common"]["grasp_in_workpiece_frame"]
        T_w_str = np.eye(4); T_w_str[:3, :3] = str_rot; T_w_str[:3, 3] = str_pos
        T_w_mod = T_w_str @ np.linalg.inv(pose_to_mat(giw["translation"], giw["quaternion"]))
        cell.set_workpiece_pose(T_w_mod[:3, 3], xyzw_to_wxyz(R.from_matrix(T_w_mod[:3, :3]).as_quat()))
        ik0 = solve_site_ik(cell.model, str_pos, str_rot, q_init=cell.get_arm_joints(), mode="sim_relaxed", max_iter=60)
        assert ik0.success
        cell.set_arm_joints_immediate(ik0.q, finger_q_m=0.0)
        cell.command_gripper_span_mm(292.0, duration_s=0.30)
        cell.set_payload_compensation(True)
        cell.step_hold(0.10)
        mod0, _ = cell.get_workpiece_pose()
        p0, r0 = cell.get_tcp_pose()
        raw_base_z = float(cell.read_kwr75_raw()[2])
        peak_pull_fz = 0.0
        upper_roller_hits: set[tuple[str, str]] = set()
        for k in range(35):
            cell.move_to_pose_cartesian(p0 + np.array([0.0, 0.0, 0.001 * (k + 1)]), r0, linear_speed_m_s=0.05, settle_s=0.01)
            peak_pull_fz = max(peak_pull_fz, abs(float(cell.read_kwr75_raw()[2]) - raw_base_z))
            for ci in range(cell.data.ncon):
                c = cell.data.contact[ci]
                g1 = mujoco.mj_id2name(cell.model, mujoco.mjtObj.mjOBJ_GEOM, c.geom1) or ""
                g2 = mujoco.mj_id2name(cell.model, mujoco.mjtObj.mjOBJ_GEOM, c.geom2) or ""
                if "upper_roller" in g1 or "upper_roller" in g2:
                    upper_roller_hits.add(tuple(sorted((g1, g2))))
        mod1, _ = cell.get_workpiece_pose()
        actual_lift_mm = (mod1[2] - mod0[2]) * 1000.0
        assert actual_lift_mm < 12.0, f"Manual #72 interlock failed: lifted {actual_lift_mm:.1f} mm!"
        assert peak_pull_fz > 150.0, f"Manual #72 interlock reaction too weak: {peak_pull_fz:.1f} N"
        assert any("mod_mid_lug" in a or "mod_mid_lug" in b for a, b in upper_roller_hits), (
            f"Expected mod_mid_lug <-> slot_upper_roller contact, got {upper_roller_hits}"
        )
    finally:
        cell.close()
