"""流式力控的纯逻辑（2026-12-18）。

重点覆盖两次真机教训：
  ① 驱动 /joint_states 的 name 顺序不是规范顺序，直接 zip 过滤会把肘角塞进 J1
     （实测被控制器以 "velocity 207 rad/s 超限" 拒绝）；
  ② 任何单周期关节增量过大都必须中止，不能流式下发。
"""
from __future__ import annotations
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import force_admittance_stream as fs  # noqa: E402


def test_canonical_reorders_the_driver_order():
    names = ["elbow_joint", "shoulder_lift_joint", "shoulder_pan_joint",
             "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
    positions = [-1.53, -1.95, 0.128, -1.06, -1.55, 1.71]
    got = fs.canonical_positions(names, positions)
    assert got == [0.128, -1.95, -1.53, -1.06, -1.55, 1.71]


def test_canonical_raises_when_a_joint_is_missing():
    try:
        fs.canonical_positions(["elbow_joint"], [-1.0])
    except ValueError as error:
        assert "缺少关节" in str(error)
    else:
        raise AssertionError("缺关节时必须报错，不能静默")


def test_too_far_detects_a_permutation_sized_jump():
    current = [0.128, -1.95, -1.53, -1.06, -1.55, 1.71]
    bad = [-1.53, -1.95, 0.128, -1.06, -1.55, 1.71]      # J1/J3 互换
    far, worst = fs.too_far(current, bad)
    assert far is True and worst > 1.0


def test_too_far_accepts_a_normal_streaming_step():
    current = [0.0] * 6
    nxt = [1e-4, -2e-4, 0.0, 0.0, 0.0, 0.0]
    far, worst = fs.too_far(current, nxt)
    assert far is False and worst < 0.001


def test_axis_admittance_converges_and_respects_speed_cap():
    cfg = fs.StreamConfig(target_n=5.0, damping=8.0, max_speed_mm_s=5.0, rate_hz=125.0)
    ctrl = fs.AxisAdmittance(cfg)
    force = 0.0
    steps = 0
    while steps < 500:
        dz, state = ctrl.step(force)
        assert abs(dz) <= 5.0 * cfg.dt + 1e-12, "单周期位移超过速度上限"
        force = max(0.0, force + 97.0 * dz)
        steps += 1
        if abs(force - cfg.target_n) <= cfg.deadband_n:
            break
    assert abs(force - 5.0) <= 0.5


def test_axis_admittance_aborts_on_over_force():
    cfg = fs.StreamConfig(over_force_n=25.0)
    ctrl = fs.AxisAdmittance(cfg)
    dz, state = ctrl.step(30.0)
    assert dz == 0.0 and state == "ABORT_FORCE"


def test_sil_reports_settling_for_three_stiffnesses():
    cfg = fs.StreamConfig(rate_hz=125.0)
    for k in (20.0, 97.0, 300.0):
        r = fs.simulate(k, cfg)
        assert r["state"] == "RUN"
        assert abs(r["final_force_n"] - 5.0) < 0.6
        assert r["settle_ms"] is not None and r["settle_ms"] < 2000
