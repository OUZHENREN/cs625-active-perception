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
