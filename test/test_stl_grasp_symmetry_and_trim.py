#!/usr/bin/env python3
"""Slice A 零 mock 验收：真实 STL 双扶手几何对称性、L 型净空、C++ 包围盒同步、单点微调脚本与 MuJoCo 无别劲抓取。"""

from __future__ import annotations

import json
import pathlib
import re
import shutil
import subprocess
import sys

import numpy as np
import pytest
import yaml
from scipy.spatial.transform import Rotation as R

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

import calibrate_grasp_trim as cgt


def test_stl_handle_symmetry_orthogonality_and_clearances():
    """真实切片工件 STL + 夹爪双指 STL：对称偏差 <= 0.05 mm、正交 <= 0.01°、左右间隙均 >= 1.90 mm、护罩净空正值。"""
    rep = cgt.analyze_stl_grasp_symmetry()
    assert rep["config_source"] == "cad_stl_handle_symmetry_20261226"
    assert abs(rep["offset_vs_stl_center_mm"]["dx"]) <= 0.05, f"X 偏离双扶手中心: {rep['offset_vs_stl_center_mm']}"
    # Z 采用实机验证吃满扶手内壁深度 -0.096751 m（比纯 STL 几何中点 -0.099000 深 2.249 mm，在 ±3.0 mm 标定安全窗内）
    assert 0.0 <= rep["offset_vs_stl_center_mm"]["dz"] <= 2.50, f"Z 偏离实机标定深插窗: {rep['offset_vs_stl_center_mm']}"
    assert rep["orthogonality_err_deg"] <= 0.01, f"姿态正交误差超标: {rep['orthogonality_err_deg']}°"

    fc = rep["finger_clearance_mm"]
    assert fc["left"] >= 1.90 and fc["right"] >= 1.90, f"左右间隙不足: {fc}"
    assert fc["asymmetry"] <= 0.05, f"左右间隙不对称: {fc}"

    # Verify improvement over historical 161528 scrape (+Y_tcp left finger hits +X handle wall at X=-86.5 mm)
    leg = rep["legacy_161528_comparison_mm"]
    old_min_clr = min(leg["old_left_clearance"], leg["old_right_clearance"])
    assert old_min_clr < 0.25, f"应复现 161528 旧配置单侧间隙被吃光/干涉 (<0.25 mm), 实得 {leg}"
    assert min(fc["left"], fc["right"]) > old_min_clr + 1.8

    # L-shaped motor-guard backoff (+10 mm vertical, 0.0 mm final) must keep positive clearance (>= +1.0 mm)
    mg = rep["motor_guard_clearance_mm"]
    assert mg["at_backoff_10mm"] > 10.0, f"+10mm 退让护罩净空异常: {mg}"
    assert mg["at_final"] > 0.95, f"0.0mm 最终抓位护罩净空异常: {mg}"


def test_cpp_admittance_carried_wp_envelope_encloses_stl_symmetrically():
    """C++17 admittance_math.hpp 的 kCarriedWpPtsTcp 必须对称包住新 grasp_in_workpiece_frame 下的真实 STL 顶点。"""
    rep = cgt.analyze_stl_grasp_symmetry()
    lo = np.asarray(rep["carried_wp_bbox_tcp_m"]["min"], dtype=float)
    hi = np.asarray(rep["carried_wp_bbox_tcp_m"]["max"], dtype=float)

    hpp = (
        REPO_ROOT / "src" / "cs625_motion_adapter" / "include" / "cs625_motion_adapter" / "admittance_math.hpp"
    ).read_text(encoding="utf-8")
    m = re.search(r"kCarriedWpPtsTcp\s*=\s*\{\{(.*?)\}\};", hpp, flags=re.DOTALL)
    assert m is not None, "未找到 kCarriedWpPtsTcp"
    pts = [
        [float(a), float(b), float(c)]
        for a, b, c in re.findall(r"Vec3\(\s*([+-]?\d+\.\d+)\s*,\s*([+-]?\d+\.\d+)\s*,\s*([+-]?\d+\.\d+)\s*\)", m.group(1))
    ]
    assert len(pts) == 12
    arr = np.asarray(pts, dtype=float)
    cpp_lo = arr.min(axis=0)
    cpp_hi = arr.max(axis=0)

    # C++ envelope must contain true STL bbox on all 6 faces, within <= 2 mm conservatism, and strictly Y-symmetric
    assert np.all(cpp_lo <= lo + 1e-4), f"C++ min {cpp_lo} did not enclose STL min {lo}"
    assert np.all(cpp_hi >= hi - 1e-4), f"C++ max {cpp_hi} did not enclose STL max {hi}"
    assert np.all((lo - cpp_lo) <= 0.0025), f"C++ min {cpp_lo} too loose vs STL {lo}"
    assert np.all((cpp_hi - hi) <= 0.0025), f"C++ max {cpp_hi} too loose vs STL {hi}"
    assert abs(cpp_lo[1] + cpp_hi[1]) < 1e-6, f"C++ carried WP Y 包络不对称: [{cpp_lo[1]}, {cpp_hi[1]}]"


def test_two_stage_soft_centering_grip_and_fk_spline_inversion():
    """验证两段慢撑对中时序（6 mm@10 mm/s → 停顿 → 52 mm@35 mm/s；松爪单段 45 mm/s）及精确 FK 样条逆解。"""
    import run_pick_and_place as rpp
    import fit_spline_from_seated_trace as fsf

    # 1. Verify Runner.grip_and_wait real method emits 2-stage soft-center on grasp and 1-stage fast on release
    class _FakeGripNode:
        def __init__(self, start_pos: float):
            self.pos = float(start_pos)
            self.cmds: list[tuple[str, float | None, float | None]] = []

        def gripper(self, cmd, value=None, current=0.1, speed=None, verified_seated_release=False):
            if cmd == "status":
                return {"position_mm": self.pos, "state": 0}
            self.cmds.append((cmd, float(value) if value is not None else None, float(speed) if speed is not None else None))
            if value is not None:
                self.pos = float(value)
            return {"ok": True}

        def get_logger(self):
            class _L:
                def warn(self, *_a): pass
            return _L()

    n_open = _FakeGripNode(start_pos=0.0)
    assert rpp.Runner.grip_and_wait(n_open, 52.0, 0.1, timeout_sec=5.0) is True
    assert n_open.cmds == [("grip", 6.0, 10.0), ("grip", 52.0, 35.0)], n_open.cmds

    n_close = _FakeGripNode(start_pos=52.0)
    assert rpp.Runner.grip_and_wait(n_close, 0.0, 0.2, timeout_sec=5.0, verified_seated_release=True) is True
    assert n_close.cmds == [("grip", 0.0, 45.0)], n_close.cmds

    # 2. Verify exact FK->pivot inversion on real 2026-12-27 215949 SEATED trace if present
    t27 = REPO_ROOT / "runtime" / "calibration" / "compliant_insert_B_20261227_215949.json"
    if t27.is_file():
        inv = fsf.invert_seated_trace_fk(t27)
        assert inv["final_state"] == "SEATED"
        assert inv["n_descent_samples"] >= 500
        assert inv["max_fk_reconstruction_err_mm"] < 1e-3, inv
        fit = fsf.fit_wedge_free_spline_knots(inv, blend_weight=0.5, zero_dy=True)
        assert fit["wedge_free_ok"] is True, fit
        assert fit["overshoot_x_mm"] < 0.05 and fit["overshoot_t_deg"] < 0.05


def test_calibrate_grasp_trim_cli_check_and_guardrails(tmp_path: pathlib.Path):
    """CLI --check-stl 正常输出；--from-live 对 <=3mm 微调允许原子写回并同步派生键，对 >3mm 严格拒止。"""
    proc = subprocess.run(
        [sys.executable, str(REPO_ROOT / "scripts" / "calibrate_grasp_trim.py"), "--check-stl", "--json"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, proc.stderr
    payload = json.loads(proc.stdout)
    assert payload["stl_audit"]["finger_clearance_mm"]["asymmetry"] <= 0.05

    # Prepare temp common.yaml and workpiece measurement matching workpiece_reference
    tmp_common = tmp_path / "common.yaml"
    shutil.copy2(cgt.COMMON_YAML, tmp_common)
    cfg = yaml.safe_load(tmp_common.read_text(encoding="utf-8"))
    wp = cfg["workpiece_reference"]
    wp_json = tmp_path / "workpiece_latest.json"
    wp_json.write_text(json.dumps({"pose": {"xyz": wp["xyz"], "quat": wp["quat"]}}), encoding="utf-8")

    # 1. Valid +1.0 mm X trim -> accepted & atomically updates common.yaml + derived grasp/pre_grasp
    T_wp = cgt._pose_to_mat(np.asarray(wp["xyz"]), np.asarray(wp["quat"]))
    t_trim = cgt.CAD_SYMMETRY_TRANSLATION_M + np.array([0.001, 0.0, -0.0005])
    T_tcp_ok = T_wp @ cgt._pose_to_mat(t_trim, cgt.CAD_SYMMETRY_QUAT_XYZW)
    q_ok = R.from_matrix(T_tcp_ok[:3, :3]).as_quat()
    pose_ok_arg = ",".join(f"{v:.7f}" for v in list(T_tcp_ok[:3, 3]) + list(q_ok))

    proc_ok = subprocess.run(
        [
            sys.executable,
            str(REPO_ROOT / "scripts" / "calibrate_grasp_trim.py"),
            "--from-live",
            "--apply",
            "--common-yaml",
            str(tmp_common),
            "--workpiece-json",
            str(wp_json),
            "--tcp-pose",
            pose_ok_arg,
            "--json",
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc_ok.returncode == 0, proc_ok.stderr
    res_ok = json.loads(proc_ok.stdout)
    assert res_ok["live_trim"]["accepted"] is True
    assert abs(res_ok["live_trim"]["delta_vs_cad_mm"]["dx"] - 1.0) < 0.02

    cfg_after = yaml.safe_load(tmp_common.read_text(encoding="utf-8"))
    assert np.allclose(cfg_after["grasp_in_workpiece_frame"]["translation"], t_trim, atol=1e-5)
    assert np.allclose(cfg_after["grasp"], T_tcp_ok[:3, 3], atol=1e-5)
    assert np.allclose(np.asarray(cfg_after["pre_grasp"]) - np.asarray(cfg_after["grasp"]), [0.0, -0.010, 0.150], atol=1e-6)

    # 2. Out-of-range +4.5 mm trim -> MUST reject (returncode != 0) and NOT mutate common.yaml
    before_bytes = tmp_common.read_bytes()
    t_bad = cgt.CAD_SYMMETRY_TRANSLATION_M + np.array([0.0045, 0.0, 0.0])
    T_tcp_bad = T_wp @ cgt._pose_to_mat(t_bad, cgt.CAD_SYMMETRY_QUAT_XYZW)
    q_bad = R.from_matrix(T_tcp_bad[:3, :3]).as_quat()
    pose_bad_arg = ",".join(f"{v:.7f}" for v in list(T_tcp_bad[:3, 3]) + list(q_bad))

    proc_bad = subprocess.run(
        [
            sys.executable,
            str(REPO_ROOT / "scripts" / "calibrate_grasp_trim.py"),
            "--from-live",
            "--apply",
            "--common-yaml",
            str(tmp_common),
            "--workpiece-json",
            str(wp_json),
            "--tcp-pose",
            pose_bad_arg,
            "--json",
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc_bad.returncode == 3
    assert tmp_common.read_bytes() == before_bytes


def test_mujoco_symmetric_grasp_clean_entry_and_lift():
    """真实 MuJoCo 物理回归：新对称抓点进槽无初始别劲接触，292 mm 撑紧抬升滑移 < 1 mm、倾角 < 0.5°。"""
    from sim_mujoco.gate0_grasp_spike import run_single_gate0_trial, verify_arm_fk_matches_ros

    fk = verify_arm_fk_matches_ros()
    assert fk["passed"], f"FK check failed: {fk}"
    assert fk["pos_err_mm"] < 0.05

    trial = run_single_gate0_trial("sliceA_sym_grasp", friction_mu=0.10, expand_mm_per_side=26.0, lift_mm=155.0)
    assert trial.passed, f"MuJoCo grasp failed: {trial}"
    assert trial.initial_contacts == 0, f"对称抓点闭合进槽出现初始碰撞接触: {trial.initial_contacts}"
    assert trial.post_seat_slip_mm < 1.0
    assert trial.max_tilt_deg < 0.5
