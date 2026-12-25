#!/usr/bin/env python3
"""Regression tests for 2026-12-24 P0 4-gate release interlock, gravity-comp retreat,
aluminum-noise early-stop, active-spline minimum-friction calibration, and 3-tab HMI timers."""

from __future__ import annotations

import pathlib
import sys
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest
from scipy.spatial.transform import Rotation as R

REPO = pathlib.Path(__file__).resolve().parents[1]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))
if str(REPO / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO / "scripts"))


class _FakeReleaseNode:
    """Minimal stub exercising all 4 safety gates of safe_release_workpiece_verified()."""

    def __init__(self, *, close_ok: bool = True, pos_mm: float = 0.0, state: int = 0) -> None:
        self.world = "real"
        self.close_ok = close_ok
        self.pos_mm = pos_mm
        self.state = state
        self.calls: list[tuple[str, Any]] = []
        self._grasp_event = None

    def ensure_control_ready(self) -> bool:
        return True

    def grip_and_wait(self, pos: float, current: float, *, timeout_sec: float = 12.0, speed_mm_s: float = 15.0) -> bool:
        self.calls.append(("grip_and_wait", (pos, speed_mm_s)))
        return self.close_ok

    def gripper(self, cmd: str):
        self.calls.append(("gripper", cmd))
        return {"ok": True, "position_mm": self.pos_mm, "state": self.state}


def test_p0_four_gate_release_interlock_blocks_and_passes():
    import run_pick_and_place as rpp

    cfg = SimpleNamespace(world="real")

    # Gate 1: refuses when allow_release=False (zero gripper commands sent)
    n1 = _FakeReleaseNode()
    ok1, msg1 = rpp.safe_release_workpiece_verified(n1, cfg, "d8_release", allow_release=False)
    assert ok1 is False and "allow-release" in msg1
    assert n1.calls == []

    # Gate 2: refuses when gripper fails to reach <=1 mm closed (never calls payload switch or detach!)
    n2 = _FakeReleaseNode(close_ok=False, pos_mm=28.5, state=1)
    sw_called = []
    ok2, msg2 = rpp.safe_release_workpiece_verified(
        n2, cfg, "d8_release", allow_release=True,
        ft_peek_fn=lambda _n, timeout_sec=0.35: 62.0,
        payload_switch_fn=lambda prof: (sw_called.append(prof) or True),
        detach_fn=lambda st: sw_called.append(("detach", st)),
    )
    assert ok2 is False and "RELEASE_INTERLOCK_BLOCK" in msg2
    assert sw_called == []

    # Gate 3: refuses when KWR75 reads >=90 N (workpiece hooked / hanging!)
    n3 = _FakeReleaseNode(close_ok=True, pos_mm=0.0, state=0)
    ok3, msg3 = rpp.safe_release_workpiece_verified(
        n3, cfg, "d8_release", allow_release=True,
        ft_peek_fn=lambda _n, timeout_sec=0.35: 155.0,
        payload_switch_fn=lambda prof: (sw_called.append(prof) or True),
        detach_fn=lambda st: sw_called.append(("detach", st)),
    )
    assert ok3 is False and "hooked" in msg3
    assert sw_called == []

    # Gate 4: refuses when switch_payload("empty") fails
    n4 = _FakeReleaseNode(close_ok=True, pos_mm=0.0, state=0)
    ok4, msg4 = rpp.safe_release_workpiece_verified(
        n4, cfg, "release", allow_release=True,
        ft_peek_fn=lambda _n, timeout_sec=0.35: 63.0,
        payload_switch_fn=lambda _prof: False,
        detach_fn=lambda st: sw_called.append(("detach", st)),
    )
    assert ok4 is False and "switch_payload" in msg4
    assert sw_called == []

    # Happy path: closes at 45 mm/s -> FT empty (<90 N) -> payload empty -> scene empty
    n5 = _FakeReleaseNode(close_ok=True, pos_mm=0.2, state=0)
    events = []
    ok5, msg5 = rpp.safe_release_workpiece_verified(
        n5, cfg, "d8_release", allow_release=True,
        ft_peek_fn=lambda _n, timeout_sec=0.35: 63.2,
        payload_switch_fn=lambda prof: (events.append(("payload", prof)) or True),
        detach_fn=lambda st: events.append(("detach", st)),
    )
    assert ok5 is True and "4-gate verified" in msg5
    assert n5.calls[0] == ("grip_and_wait", (0.0, 45.0))
    assert events == [("payload", "empty"), ("detach", "empty")]


def test_retreat_differential_gravity_compensation_zero_false_alarm_and_jam_catch():
    import retreat_from_insert_trace as rit

    R0 = np.diag([-1.0, 1.0, -1.0])
    R_tilt = R0 @ R.from_euler("y", -10.8, degrees=True).as_matrix()
    w_start = rit.compute_gravity_wrench_sensor(R0)

    # Pure gravity rotation by 10.8 deg (raw shifts >25 N in X, but compensated |F_ext| MUST be ~0 N!)
    raw_pure_grav = rit.compute_gravity_wrench_sensor(R_tilt)
    df_ext, df_raw = rit.compute_retreat_external_force(raw_pure_grav, w_start, R_tilt, R0)
    assert df_raw > 25.0, "sanity check: uncompensated 10.8 deg tilt causes >25 N raw gravity shift"
    assert df_ext < 0.05

    # Real 52 N jam on top of gravity MUST be caught immediately
    raw_jam = raw_pure_grav + np.array([52.0, 0.0, 0.0, 0.0, 2.5, 0.0])
    df_ext_jam, _ = rit.compute_retreat_external_force(raw_jam, w_start, R_tilt, R0)
    assert df_ext_jam == pytest.approx(52.0, abs=0.2)


def test_workpiece_early_stop_calibrated_to_aluminum_noise_and_planes():
    import measure_object as mo

    # Real 4-plane brushed-aluminum capture (rmse=3.76 mm, cov=0.978) MUST early-stop on group 1
    good_al = {
        "pose_base": {"translation": [0.80, 0.58, 0.13], "quaternion": [0, 1, 0, 0]},
        "pose_fitness": 0.978,
        "pose_rmse_mm": 3.76,
        "planes": 4,
        "pose_valid": True,
        "symmetry_check": {"valid": True, "ambiguous": False, "handle_score": 0.94, "handle_margin": 0.88},
    }
    assert mo.row_passes_early_stop(good_al, "workpiece", coarse_stage=False)[0] is True

    # Only 2 planes or rmse > 4.2 mm MUST NOT early-stop (forces full 3-group median)
    two_planes = {**good_al, "planes": 2}
    assert mo.row_passes_early_stop(two_planes, "workpiece", coarse_stage=False)[0] is False
    noisy_rmse = {**good_al, "pose_rmse_mm": 4.6}
    assert mo.row_passes_early_stop(noisy_rmse, "workpiece", coarse_stage=False)[0] is False


def test_calibrate_spline_preserves_active_spline_and_weights_min_friction():
    import calibrate_insert_from_force_trace as cal

    active = [
        [0.0, 0.0, 0.0, -9.5],
        [225.0, -4.0, -0.3, -11.5],
        [445.0, 2.0, 0.2, -11.0],
    ]
    samples_low = [
        {
            "depth_mm": float(d), "state": "WEDGE_SLIDE", "corr_x_mm": 0.0, "corr_y_mm": 0.0,
            "tilt_deg": -9.5 - 2.0 * min(d, 225.0) / 225.0 + 0.5 * max(0.0, d - 225.0) / 220.0,
            "ext_f_n": [0.5, 0.5, 0.5], "ext_m_nm": [0.05, 0.05, 0.05],
        }
        for d in range(5, 446, 5)
    ]
    samples_high = [
        {
            "depth_mm": float(d), "state": "WEDGE_SLIDE", "corr_x_mm": 4.0, "corr_y_mm": 0.0,
            "tilt_deg": -13.0, "ext_f_n": [6.5, 6.5, 6.5], "ext_m_nm": [1.5, 1.5, 1.5],
        }
        for d in range(5, 446, 5)
    ]
    tr_low = {"active_spline_knots": active, "samples": samples_low}
    tr_high = {"active_spline_knots": active, "samples": samples_high}

    res = cal.extract_spline_knots_from_traces([tr_low, tr_high], prior_spline_knots=active)
    k_by_d = {round(k[0]): k for k in res["knots"]}
    # At 225 mm, low-friction trace (total dx = -4.0 mm) must strongly dominate high-friction trace (0.0 mm, unweighted avg -2.0)!
    assert -4.1 <= k_by_d[225][1] <= -3.4
    assert 1.5 <= k_by_d[445][1] <= 2.2


def test_hmi_three_tabs_instrument_legends_and_live_phase_timers():
    from cs625_hmi.server import create_app
    from starlette.testclient import TestClient

    app = create_app(source="sim")
    with TestClient(app) as client:
        html = client.get("/").text
        assert html.count('class="rail-item') == 3
        for token in (
            "01", "运行总控", "力控与夹爪", "视觉与孪生",
            "legFx", "legMx", "legGripCur",
            "estTotalText", "elapsedTotalText", "etaRemainText", 'class="drawer"',
        ):
            assert token in html, f"missing expected UI element: {token}"

        cat = client.get("/api/catalog?scope=load").json()
        assert len(cat["phases"]) >= 12
        assert all("est_sec" in p for p in cat["phases"])
        total_est = sum(float(p["est_sec"]) for p in cat["phases"] if p.get("default_checked", True))
        assert 55.0 <= total_est <= 120.0

        st = client.get("/api/state").json()
        assert "proc_elapsed_s" in st
        assert isinstance(st.get("phase_timings"), dict)
