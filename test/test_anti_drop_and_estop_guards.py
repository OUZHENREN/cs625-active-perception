"""Regression suite for 2026-12-24 real-hardware safety interlocks, anti-drop guards,
unload phase filtering, dual-gate bottom seating, and HMI millisecond stop."""

from __future__ import annotations

import inspect
import pathlib
import sys
import types

import numpy as np
import pytest

REPO = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "scripts"))
sys.path.insert(0, str(REPO))


def _load_rpp():
    import run_pick_and_place as rpp
    return rpp


class _FakeLogger:
    def info(self, *_a, **_kw):
        pass

    def warn(self, *_a, **_kw):
        pass

    def error(self, *_a, **_kw):
        pass


class _FakeRealRunner:
    def __init__(self, *, bridge_calls: list[str] | None = None, pos_mm: float = 52.0):
        self.world = "real"
        self.plan_only = False
        self._bridge_calls = bridge_calls if bridge_calls is not None else []
        self._pos_mm = pos_mm
        self._logger = _FakeLogger()

    def get_logger(self):
        return self._logger

    def _gripper_bridge_call(self, cmd: str):
        self._bridge_calls.append(cmd)
        if cmd == "status":
            return {"ok": True, "init": 5, "position_mm": self._pos_mm, "state": 0}
        return {"ok": True, "init": 5, "position_mm": 0.0 if "0.00" in cmd or cmd == "close" else 52.0, "state": 0}


def test_carrying_close_and_init_hard_blocked(monkeypatch):
    rpp = _load_rpp()
    calls: list[str] = []
    fake = _FakeRealRunner(bridge_calls=calls, pos_mm=52.0)

    # Case 1: payload == workpiece -> ALL unverified close/init/grip(<30) MUST raise CARRYING_CLOSE_BLOCKED
    monkeypatch.setitem(rpp._PAYLOAD, "profile", "workpiece")
    monkeypatch.setattr(rpp, "_peek_kwr75_force_norm", lambda *_a, **_kw: 158.0)

    for cmd, val in (("close", None), ("init", None), ("grip", 0.0), ("pos", 10.0)):
        with pytest.raises(RuntimeError, match="CARRYING_CLOSE_BLOCKED"):
            rpp.Runner.gripper(fake, cmd, val)
    with pytest.raises(RuntimeError, match="CARRYING_CLOSE_BLOCKED"):
        rpp.Runner.ensure_gripper_initialized(fake)
    assert calls == [], f"no command may reach gripper bridge when carrying, got {calls}"

    # Case 2: even if payload was wrongly set to empty, KWR75 |F| = 158 N > 95 N STILL blocks close!
    monkeypatch.setitem(rpp._PAYLOAD, "profile", "empty")
    with pytest.raises(RuntimeError, match="CARRYING_CLOSE_BLOCKED"):
        rpp.Runner.gripper(fake, "close")
    with pytest.raises(RuntimeError, match="CARRYING_CLOSE_BLOCKED"):
        rpp.Runner.ensure_gripper_initialized(fake)
    assert calls == []

    # Case 3: explicit verified_seated_release=True (used ONLY by safe_release_workpiece_verified) is allowed
    res = rpp.Runner.gripper(fake, "grip", 0.0, 0.2, 45.0, verified_seated_release=True)
    assert res["ok"] is True
    assert len(calls) == 1 and calls[0].startswith("grip 0.00")


def test_verify_payload_consistency_catches_drop_without_table_false_positive(monkeypatch):
    rpp = _load_rpp()
    fake = _FakeRealRunner(pos_mm=52.0)

    # Suspended transit with workpiece dropped (KWR75 63.7 N < 90 N) -> DROP_DETECTED
    monkeypatch.setitem(rpp._PAYLOAD, "profile", "workpiece")
    ok, why = rpp.verify_payload_consistency(
        fake, "transit", ft_peek_fn=lambda *_a, **_kw: 63.7,
        gripper_status_fn=lambda: {"position_mm": 52.0},
    )
    assert not ok and "DROP_DETECTED" in why

    # Payload workpiece + closed gripper (0 mm) -> DROP_DETECTED even on supported phases like lift!
    ok, why = rpp.verify_payload_consistency(
        fake, "lift", ft_peek_fn=lambda *_a, **_kw: 64.0,
        gripper_status_fn=lambda: {"position_mm": 0.0},
    )
    assert not ok and "DROP_DETECTED" in why

    # Supported phase (lift) right after grip (table supports weight, KWR75 64 N, gripper 52 mm) -> PASS!
    ok, why = rpp.verify_payload_consistency(
        fake, "lift", ft_peek_fn=lambda *_a, **_kw: 64.0,
        gripper_status_fn=lambda: {"position_mm": 52.0},
    )
    assert ok, f"supported lift must not false-abort: {why}"

    # Unexpected load: payload=empty while KWR75=158 N -> PAYLOAD_MISMATCH
    monkeypatch.setitem(rpp._PAYLOAD, "profile", "empty")
    ok, why = rpp.verify_payload_consistency(
        fake, "observe:slot_fine", ft_peek_fn=lambda *_a, **_kw: 158.0,
        gripper_status_fn=lambda: {"position_mm": 52.0},
    )
    assert not ok and "PAYLOAD_MISMATCH" in why


def test_run_unload_enforces_phases_filter_and_has_no_auto_recover_retry():
    rpp = _load_rpp()
    src = inspect.getsource(rpp.run_unload)
    assert "should_skip(" in src
    assert 'getattr(args, "phases"' in src
    assert "RECOVER_SH" not in src, "run_unload must never auto-call recover_control.sh after abort/failure"
    assert "for attempt in range(3)" not in src, "run_unload must never auto-retry motion 3 times after failure"


def test_admittance_no_midair_rim_search_and_no_premature_straighten():
    from sim_mujoco.force_control_core import ContactState, PivotAdmittanceController, PivotAdmittanceParams

    params = PivotAdmittanceParams()
    ctrl = PivotAdmittanceController(
        slot_origin_pos=np.array([1.257, 0.150, 0.445]),
        slot_origin_rot=np.eye(3),
        pre_insert_tcp_pos=np.array([1.045, -0.043, 0.742]),
        straighten_tcp_pos=np.array([1.159, -0.043, 0.310]),
        straighten_tcp_rot=np.eye(3),
        tcp_to_pivot_m=np.array([-0.0155, 0.0, 0.276]),
        params=params,
    )
    # 1) Open-air startup inertia at 1.1 mm with 10 N spike must NEVER trigger RIM_SEARCH
    for _ in range(10):
        out = ctrl.step(np.array([0.0, 0.0, -10.0, 0.0, 0.0, 0.0]), np.eye(3), dt=0.02)
        assert out.state != ContactState.RIM_SEARCH, f"false mid-air RIM_SEARCH at depth={out.depth_m*1000:.1f}mm"

    # 2) Brief transient 14.7 N bump at 435 mm (< bottom_depth_min_m=438 mm) must NOT enter BOTTOM_CONTACT/STRAIGHTEN
    ctrl.depth_m = 0.435
    ctrl.state = ContactState.WEDGE_SLIDE
    for _ in range(10):
        out = ctrl.step(np.array([-5.0, 0.0, -14.7, 0.0, 0.0, 0.0]), np.eye(3), dt=0.02)
        assert out.state not in (ContactState.BOTTOM_CONTACT, ContactState.STRAIGHTEN)

    # 3) False bump entering BOTTOM_CONTACT at 441 mm whose upward force drops to 2 N must return to WEDGE_SLIDE
    ctrl.depth_m = 0.441
    ctrl.state = ContactState.BOTTOM_CONTACT
    ctrl._bottom_settle_steps = 0
    for _ in range(6):
        out = ctrl.step(np.array([0.0, 0.0, -2.0, 0.0, 0.0, 0.0]), np.eye(3), dt=0.02)
    assert out.state == ContactState.WEDGE_SLIDE, f"expected false bump to resume WEDGE_SLIDE, got {out.state}"


def test_hmi_oversized_estop_ui_and_millisecond_stop_route():
    from starlette.testclient import TestClient
    from cs625_hmi.server import create_app

    html = (REPO / "cs625_hmi" / "static" / "index.html").read_text(encoding="utf-8")
    css = (REPO / "cs625_hmi" / "static" / "styles.css").read_text(encoding="utf-8")
    assert "紧急中止机械臂 (Esc)" in html
    assert 'id="btnEstop"' in html
    assert 'id="btnStopProc"' not in html
    assert "min-width: 176px" in css

    app = create_app(source="sim")
    with TestClient(app) as client:
        r1 = client.post("/api/stop")
        assert r1.status_code == 200 and r1.json()["ok"] is True and "ros_stop" in r1.json()
        r2 = client.post("/api/task/stop")
        assert r2.status_code == 200 and r2.json()["ok"] is True and "ros_stop" in r2.json()
