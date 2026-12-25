"""Unit & regression tests for placement-agnostic 6-DOF C++17 perception, pure slot body mesh,
KWR75D static bending-moment hardware guard, 6-DOF grasp derivation, and tilted USB calibration.
"""

from __future__ import annotations

import json
import math
import pathlib
import sys

import cv2
import numpy as np
import open3d as o3d
import pytest
import yaml
from scipy.spatial.transform import Rotation as R

REPO = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "scripts"))

import calibrate_overhead_usb as cal_usb
import check_slot_reference as csr
import coarse_pose as cp
import measure_object as mo
import perception_6dof as p6
import safety_limits as sl

WP_STL = pathlib.Path.home() / "cs625_rvs_archive/models_20261023/弹仓_装配导出.STL"
SLOT_BODY_STL = REPO / "src/cs625_simulation/assets/cs625_real_cell/slot_fixture/meshes/slot_body_only.stl"


def _synth_visible_cloud(cad_pts: np.ndarray, T_cam_obj: np.ndarray, *, view_dir_keep: float = 0.0, noise_m: float = 0.001):
    """Simulate a 2-face partial camera point cloud from the front-facing hemisphere."""
    rng = np.random.default_rng(123)
    pts_c = (T_cam_obj[:3, :3] @ cad_pts.T).T + T_cam_obj[:3, 3]
    # Keep front half of Z in camera frame (simulates realistic single-view partial self-occlusion)
    z_med = float(np.median(pts_c[:, 2])) + view_dir_keep
    front = pts_c[pts_c[:, 2] <= z_med + 0.06]
    if len(front) > 8000:
        idx = rng.choice(len(front), size=8000, replace=False)
        front = front[idx]
    return front + rng.normal(0.0, noise_m, size=front.shape)


def _pose_err(T_est: np.ndarray, T_gt: np.ndarray, centre_local: np.ndarray) -> tuple[float, float]:
    c_est = T_est[:3, :3] @ centre_local + T_est[:3, 3]
    c_gt = T_gt[:3, :3] @ centre_local + T_gt[:3, 3]
    d_mm = float(np.linalg.norm(c_est - c_gt) * 1000.0)
    d_deg = float(math.degrees((R.from_matrix(T_est[:3, :3]) * R.from_matrix(T_gt[:3, :3]).inv()).magnitude()))
    return d_mm, d_deg


def test_slot_body_only_mesh_excludes_pedestals_and_bolts():
    assert SLOT_BODY_STL.is_file(), "slot_body_only.stl must exist (run scripts/build_slot_body_mesh.py)"
    m = o3d.io.read_triangle_mesh(str(SLOT_BODY_STL))
    v = np.asarray(m.vertices)
    b0, b1 = v.min(axis=0), v.max(axis=0)
    # Strictly inside middle slot frame Y in [-0.430, +0.044] m (zero side clamps/pedestals/bolts!)
    assert b0[1] >= -0.431
    assert b1[1] <= 0.045
    assert 0.470 <= (b1[1] - b0[1]) <= 0.478
    assert b1[2] <= 0.002  # slot_origin top corner preserved at Z=0


@pytest.mark.skipif(not WP_STL.is_file() or p6.load_cpp_batch_lib() is None, reason="CAD or C++17 lib missing")
def test_6dof_workpiece_upright_non_golden_and_lying_flat(tmp_path):
    sess = p6.FastPerceptionSession()
    bbox, cad = sess.get_cad(WP_STL)
    c_local = 0.5 * (bbox[0] + bbox[1])
    table_z = -0.105

    # Camera looking from (0.40, 0.25, 0.72) toward (0.85, 0.65, 0.12)
    cam_pos = np.array([0.40, 0.25, 0.72])
    target = np.array([0.85, 0.65, 0.12])
    z_ax = (target - cam_pos) / np.linalg.norm(target - cam_pos)
    x_ax = np.cross(np.array([0.0, 0.0, -1.0]), z_ax)
    x_ax /= np.linalg.norm(x_ax)
    y_ax = np.cross(z_ax, x_ax)
    T_base_cam = np.eye(4)
    T_base_cam[:3, 0], T_base_cam[:3, 1], T_base_cam[:3, 2], T_base_cam[:3, 3] = x_ax, y_ax, z_ax, cam_pos
    T_cb = np.linalg.inv(T_base_cam)

    # Case A: Upright workpiece rotated to arbitrary +135 deg yaw (non-golden angle!)
    R_up = R.from_euler("z", 135.0, degrees=True).as_matrix() @ np.diag([1.0, -1.0, -1.0])
    corners = p6.bbox_corners(bbox[0], bbox[1])
    z_low = float(np.min((R_up @ corners.T)[2]))
    T_bo_up = np.eye(4)
    T_bo_up[:3, :3] = R_up
    T_bo_up[:3, 3] = np.array([0.85, 0.65, table_z - z_low]) - np.array([
        float((R_up @ c_local)[0]), float((R_up @ c_local)[1]), 0.0
    ])
    T_co_up = T_cb @ T_bo_up
    obs_up = _synth_visible_cloud(cad, T_co_up)
    res_up = p6.solve_pose_6dof_fast(
        obs_up, cad, bbox[0], bbox[1],
        T_base_cam=T_base_cam, table_height_m=table_z, use_feature=True,
    )
    assert res_up["valid"] is True
    assert res_up["placement_mode"] == "upright"
    d_mm, d_deg = _pose_err(T_base_cam @ res_up["matrix"], T_bo_up, c_local)
    assert d_mm < 5.0 and d_deg < 1.5, f"upright 135deg err too high: {d_mm:.2f}mm / {d_deg:.2f}deg"

    # Case B: Lying-flat workpiece (flat_xy: local +Y facing +Z, 30 deg yaw on table)
    R_flat = R.from_euler("z", 30.0, degrees=True).as_matrix() @ np.array(
        [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]]
    )
    z_low_f = float(np.min((R_flat @ corners.T)[2]))
    T_bo_flat = np.eye(4)
    T_bo_flat[:3, :3] = R_flat
    T_bo_flat[:3, 3] = np.array([0.85, 0.65, table_z - z_low_f]) - np.array([
        float((R_flat @ c_local)[0]), float((R_flat @ c_local)[1]), 0.0
    ])
    T_co_flat = T_cb @ T_bo_flat
    obs_flat = _synth_visible_cloud(cad, T_co_flat)
    res_flat = p6.solve_pose_6dof_fast(
        obs_flat, cad, bbox[0], bbox[1],
        T_base_cam=T_base_cam, table_height_m=table_z, use_feature=True,
    )
    assert res_flat["valid"] is True
    assert res_flat["placement_mode"] == "flat_xy"
    d_mm_f, d_deg_f = _pose_err(T_base_cam @ res_flat["matrix"], T_bo_flat, c_local)
    assert d_mm_f < 6.0 and d_deg_f < 2.0, f"flat_xy err too high: {d_mm_f:.2f}mm / {d_deg_f:.2f}deg"

    # Verify RGB overlay renderer runs cleanly on a synthetic image
    img = np.full((480, 640, 3), 30, dtype=np.uint8)
    k_flat = [600.0, 0.0, 320.0, 0.0, 600.0, 240.0, 0.0, 0.0, 1.0]
    ov_p = tmp_path / "overlay_test.jpg"
    p6.render_pose_overlay(
        img, k_flat, res_flat["matrix"], bbox[0], bbox[1],
        {"placement_mode": "flat_xy", "coverage": 0.98, "rmse_mm": 2.1, "feature_score": 0.91, "edge_residual_px": 1.8, "solve_ms": 50.0},
        out_path=ov_p, cad_points=cad,
    )
    assert ov_p.is_file() and ov_p.stat().st_size > 1000


@pytest.mark.skipif(not SLOT_BODY_STL.is_file() or p6.load_cpp_batch_lib() is None, reason="slot mesh or C++17 lib missing")
def test_6dof_slot_tilted_and_90deg_horizontal():
    sess = p6.FastPerceptionSession()
    bbox, cad = sess.get_cad(SLOT_BODY_STL)
    c_local = 0.5 * (bbox[0] + bbox[1])

    cam_pos = np.array([0.60, -0.05, 0.78])
    target = np.array([1.18, -0.04, 0.25])
    z_ax = (target - cam_pos) / np.linalg.norm(target - cam_pos)
    x_ax = np.cross(np.array([0.0, 0.0, -1.0]), z_ax)
    x_ax /= np.linalg.norm(x_ax)
    y_ax = np.cross(z_ax, x_ax)
    T_base_cam = np.eye(4)
    T_base_cam[:3, 0], T_base_cam[:3, 1], T_base_cam[:3, 2], T_base_cam[:3, 3] = x_ax, y_ax, z_ax, cam_pos
    T_cb = np.linalg.inv(T_base_cam)

    # 35-deg tilted slot, 90-deg horizontal-opening wide-slit slot, AND 90-deg vertical-slit (short-edge-down) slot
    slot_cases = [
        ("tilted_35", R.from_euler("xyz", (0.0, -35.0, 10.0), degrees=True).as_matrix()),
        # 开口横着面对机械臂: local +Z (opening) -> world -X, long slit Y -> world +Y
        ("horiz_90_wide_slit", np.array([[0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]])),
        # 开口竖着面对机械臂 (短边朝下): local +Z (opening) -> world -X, long slit Y -> world +Z, local +X -> world -Y (det=+1)
        ("horiz_90_vert_slit", np.array([[0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])),
    ]
    for label, R_bo in slot_cases:
        T_bo = np.eye(4)
        T_bo[:3, :3] = R_bo
        T_bo[:3, 3] = target - R_bo @ c_local
        obs = _synth_visible_cloud(cad, T_cb @ T_bo)
        res = p6.solve_pose_6dof_fast(
            obs, cad, bbox[0], bbox[1],
            T_base_cam=T_base_cam, table_height_m=None, use_feature=False,
        )
        assert res["valid"] is True, f"{label} failed to solve"
        d_mm, d_deg = _pose_err(T_base_cam @ res["matrix"], T_bo, c_local)
        assert d_mm < 6.0 and d_deg < 2.0, f"{label} err too high: {d_mm:.2f}mm / {d_deg:.2f}deg"


def test_compute_grasp_and_pre_pose_is_full_6dof():
    # Load compute_grasp_and_pre_pose directly from run_pick_and_place source without triggering ROS init
    import ast
    src = (REPO / "scripts/run_pick_and_place.py").read_text(encoding="utf-8")
    tree = ast.parse(src)
    fn_node = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "compute_grasp_and_pre_pose")
    ns = {"np": np}
    exec(compile(ast.Module(body=[fn_node], type_ignores=[]), "rpp", "exec"), ns)  # noqa: S102
    fn = ns["compute_grasp_and_pre_pose"]

    cfg = yaml.safe_load((REPO / "config/tasks/common.yaml").read_text())
    ref = cfg["workpiece_reference"]
    rel = cfg["grasp_in_workpiece_frame"]
    T_ref = np.eye(4)
    T_ref[:3, :3] = R.from_quat(ref["quat"]).as_matrix()
    T_ref[:3, 3] = ref["xyz"]

    # 1. Exact upright reference: 0.000 mm difference from calibrated grasp & pre_grasp
    g0, q0, p0, used0 = fn(T_ref, cfg["grasp"], cfg["grasp_q"], cfg["pre_grasp"], rel)
    assert used0 is True
    assert np.linalg.norm(g0 - np.array(cfg["grasp"])) < 1e-6
    assert np.linalg.norm(p0 - np.array(cfg["pre_grasp"])) < 1e-6

    # 2. Workpiece laid flat (rotated +90 deg around world X): approach vector rotates 90 deg too!
    T_rot90 = np.eye(4)
    T_rot90[:3, :3] = R.from_euler("x", 90.0, degrees=True).as_matrix()
    T_flat = T_rot90 @ T_ref
    gf, _qf, pf, usedf = fn(T_flat, cfg["grasp"], cfg["grasp_q"], cfg["pre_grasp"], rel)
    assert usedf is True
    delta_upright = np.array(cfg["pre_grasp"]) - np.array(cfg["grasp"])
    expected_delta = T_rot90[:3, :3] @ delta_upright
    assert np.linalg.norm((pf - gf) - expected_delta) < 1e-6


def test_kwr75_static_moment_hardware_guard():
    cfg = yaml.safe_load((REPO / "config/tasks/common.yaml").read_text())
    # Standard upright / -10 deg pre_insert loaded 9.85 kg -> SAFE (< 14.5 Nm)
    ok_up, m_up, t_up, _ = sl.check_kwr75_static_moment_guard(cfg["straighten_q"], carrying=True)
    assert ok_up is True and m_up < 6.0 and t_up < 2.0

    ok_10, m_10, t_10, _ = sl.check_kwr75_static_moment_guard(cfg["pre_insert_q"], carrying=True)
    assert ok_10 is True and m_10 < 12.0 and 8.0 <= t_10 <= 12.0

    # 90 deg horizontal loaded 9.85 kg -> HARD BLOCKED (~36 Nm >> 14.5 Nm!)
    q_90 = R.from_euler("y", 90.0, degrees=True).as_quat()
    ok_90, m_90, t_90, _ = sl.check_kwr75_static_moment_guard(q_90, carrying=True, workpiece_mass_kg=9.85)
    assert ok_90 is False and m_90 > 30.0 and abs(t_90 - 90.0) < 1.0

    # Empty tool at 90 deg (~4 Nm) and lightweight 2.5 kg mock workpiece at 90 deg (~12 Nm) -> SAFE!
    ok_empty, m_empty, _, _ = sl.check_kwr75_static_moment_guard(q_90, carrying=False)
    assert ok_empty is True and m_empty < 6.0

    ok_light, m_light, _, _ = sl.check_kwr75_static_moment_guard(q_90, carrying=True, workpiece_mass_kg=2.5)
    assert ok_light is True and m_light < 14.5


def test_fast_6dof_early_stop_without_three_planes_and_slot_sanity():
    fast_row = {
        "source": "fast_6dof",
        "planes": None,
        "placement_mode": "flat_xy",
        "pose_fitness": 0.975,
        "pose_rmse_mm": 3.4,
        "penetration_mm": 0.0,
        "pose_base": {"translation": [0.8, 0.6, 0.1], "quaternion": [0, 0, 0, 1], "centre_mm": [800, 600, 100]},
        "symmetry_check": {"valid": True, "ambiguous": False, "handle_score": 0.88, "handle_margin": 0.52},
    }
    ok, _ = mo.row_passes_early_stop(fast_row, "workpiece", coarse_stage=False)
    assert ok is True

    # check_slot_workspace_sanity blocks >15 deg by default (KWR75 9.85kg guard), allows with allow_large_tilt=True
    q_tilted = R.from_euler("y", 45.0, degrees=True).as_quat()
    pose_t = (np.array([1.20, 0.10, 0.44]), q_tilted)
    assert csr.check_slot_workspace_sanity(pose_t, allow_large_tilt=False)[0] is False
    assert csr.check_slot_workspace_sanity(pose_t, allow_large_tilt=True)[0] is True


def test_overhead_usb_tilted_calibration_self_test():
    res = cal_usb.run_self_test()
    assert res["passed"] is True
    assert res["max_box3d_pos_err_mm"] < 10.0
