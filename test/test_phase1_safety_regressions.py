"""阶段一重构与高危安全漏洞回归锁（2026-12-20）。"""
from __future__ import annotations

import math
import pathlib
import struct
import subprocess
import sys

import numpy as np
import yaml

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

import analyze_ft_latency as afl  # noqa: E402
import force_control_admittance as fca  # noqa: E402
import force_control_rules as fcr  # noqa: E402
import ft_sensor_node as ftn  # noqa: E402
import safety_limits as sl  # noqa: E402
import scene_attach_workpiece as saw  # noqa: E402


def test_single_source_joint_limits_match_all_motion_scripts():
    expected_deg = sl.load_joint_limits_deg()
    assert expected_deg["shoulder_pan_joint"] == (-110.0, 150.0)
    assert expected_deg["shoulder_lift_joint"] == (-135.0, 15.0)
    assert expected_deg["elbow_joint"] == (-160.0, -45.0)
    assert expected_deg["wrist_1_joint"] == (-160.0, 160.0)

    import execute_assembly_chunks as ex
    import force_admittance_stream as fas
    import goto_park_pose as gpp
    import record_insert_poses as rip

    assert gpp.ABSOLUTE_LIMITS_DEG == expected_deg
    assert rip.LIMITS_DEG == expected_deg
    for name, lo, hi in ex.SAFE_JOINT_LIMITS:
        assert math.isclose(math.degrees(lo), expected_deg[name][0], abs_tol=1e-6)
        assert math.isclose(math.degrees(hi), expected_deg[name][1], abs_tol=1e-6)
        assert math.isclose(fas.SAFE_JOINT_LIMITS[name][0], lo, abs_tol=1e-6)
        assert math.isclose(fas.SAFE_JOINT_LIMITS[name][1], hi, abs_tol=1e-6)


def test_scene_attach_tool0_offset_corrects_62_5mm_bias():
    off_tool0 = saw.tcp_offset_in_link("tool0")
    off_tcp = saw.tcp_offset_in_link("my_end_effector_link")
    assert np.allclose(off_tcp, [0.0, 0.0, 0.0], atol=1e-9)
    assert np.allclose(off_tool0, [-0.0305, 0.0, 0.0545], atol=1e-6)
    assert math.isclose(float(np.linalg.norm(off_tool0)) * 1000.0, 62.454, abs_tol=0.1)


def test_ft_parser_preserves_raw_unit_and_gravity_compensation():
    vals = [1.0, 2.0, 3.0, 0.1, 0.2, 0.3]
    frame = bytes([0x48, 0xAA]) + struct.pack("<6f", *vals) + bytes([0x0D, 0x0A])
    p_n = ftn.FrameParser(raw_unit="N")
    p_kg = ftn.FrameParser(raw_unit="kg")
    out_n = p_n.feed(frame)[0]
    out_kg = p_kg.feed(frame)[0]
    assert math.isclose(out_n["force"][0], 1.0, abs_tol=1e-5)
    assert math.isclose(out_kg["force"][0], ftn.G, abs_tol=1e-4)

    # 重力补偿：竖直朝下（R_bs = diag(1, -1, -1) 使传感器 +Z 指向世界 -Z，g_s = [0, 0, +g]）
    R_down = np.diag([1.0, -1.0, -1.0])
    mass = 6.353
    cog = [0.0035, 0.0017, 0.0685]
    fg = np.array([0.0, 0.0, mass * ftn.G])
    mg = np.cross(cog, fg)
    f_ext, m_ext = ftn.compensate_gravity(fg.tolist(), mg.tolist(), R_down, mass, cog)
    assert np.allclose(f_ext, [0.0, 0.0, 0.0], atol=1e-6)
    assert np.allclose(m_ext, [0.0, 0.0, 0.0], atol=1e-6)


def test_ft_latency_probe_dry_run_and_negative_correlation():
    res = subprocess.run(
        [sys.executable, str(ROOT / "scripts" / "ft_latency_probe.py"), "--dry-run"],
        capture_output=True, text=True, timeout=15,
    )
    assert res.returncode == 0, res.stderr
    assert "99.5 mm" in res.stdout

    # 下压 -Z 与 +Fz 呈负相关时，延迟估计仍须准确检出 20 ms
    t = [i * 0.002 for i in range(400)]
    fz = [math.sin(2.0 * math.pi * 2.0 * x) for x in t]
    pz = [-math.sin(2.0 * math.pi * 2.0 * (x - 0.020)) for x in t]
    est = afl.estimate_delay(t, fz, t, pz, max_lag_ms=100.0, sample_hz=500.0)
    assert abs(est["lag_ms"] - 20.0) <= 2.5
    assert est["corr"] < -0.9


def test_admittance_default_init_and_rotated_tcp_box():
    ctrl = fca.AdmittanceController()
    assert ctrl._step_mm == ctrl.p.step_max_mm
    # 旋转 90° 参考系校验：世界 +Y 偏 10 mm 经绕 Z +90° 转入局部系为 +X 10 mm
    q_z90 = [0.0, 0.0, math.sin(math.pi / 4.0), math.cos(math.pi / 4.0)]
    msg = fcr.tcp_box_violation([0.0, 0.010, 0.0], [0.0, 0.0, 0.0],
                                {"dx_mm": 6.0, "dy_mm": 20.0, "up_mm": 40.0, "down_mm": 35.0},
                                ref_quat=q_z90)
    assert msg is not None and "X" in msg


def test_cs625_task_scene_has_no_stale_span_keys():
    raw = yaml.safe_load(
        (ROOT / "src" / "cs625_bringup" / "config" / "cs625_task_scene.yaml").read_text(encoding="utf-8")
    )
    params = raw["cs625_task_scene"]["ros__parameters"]
    grasp = params["grasp"]
    for stale in ("arm_retracted_span_m", "arm_closed_span_m", "arm_span_open_m", "arm_span_at_contact_m"):
        assert stale not in grasp, f"残留旧键 {stale}"
    assert grasp["arm_span_closed_m"] == 0.240
    assert grasp["arm_span_contact_m"] == 0.292
    assert grasp["arm_travel_per_side_m"] == 0.026
    assert params["payload"]["total_kg"] == 16.259
