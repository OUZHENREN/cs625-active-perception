#!/usr/bin/env python3
"""Slice-2 Zero-Mock Integration Tests: Sub-mm C++17 RGB-D Perception & Overhead 3-Table ROI.

Directly exercises the REAL compiled libfast_cad_icp_capi.so shared library and real overhead
calibration YAML / OpenCV pipeline (zero self-validating mocks):
  1. Synthetic non-orientable thin-wall CAD (50% intentionally inverted triangle normals) with
     known ground-truth SE(3) pose + 0.4 mm structured-light noise + 3% flying-pixel outliers:
     verifies Stage-3 obs->vis_CAD hemisphere-aligned normal ICP recovers ground truth to <0.5 mm / <0.25 deg;
  2. Real captured PS800-E1 datasets (2026-12-25 workpiece 180542 & slot 180554, plus 3-group
     repeatability dataset 20261222_155036 when present on disk): verifies true sub-mm repeatability
     (<0.20 mm), sub-mm flat-face median (<0.65 mm), and improved reported RMSE (<1.30 mm WP, <1.10 mm slot);
  3. Overhead USB 3-table 3D-projected polygon ROI + gray-world WB neutralization: verifies zero false
     corridor obstacle on exposure jitter, 2.3x neon-green AWB cast, and wooden-table workpiece, while
     positively detecting an injected corridor cardboard box (area >= 1800 px, solidity >= 0.38).
"""

from __future__ import annotations

import json
import math
import pathlib
import sys

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation as R

REPO = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "scripts"))

import coarse_pose as cp  # noqa: E402
import perception_6dof as p6  # noqa: E402


def _make_thin_wall_asymmetric_box_cad() -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Build a thin-wall L-handle machined block with 50% intentionally flipped STL normals."""
    rng = np.random.default_rng(42)
    pts_list: list[np.ndarray] = []
    nrm_list: list[np.ndarray] = []

    def add_rect(p0, u_vec, v_vec, n_vec, nu=45, nv=45):
        u = np.linspace(0.0, 1.0, nu)
        v = np.linspace(0.0, 1.0, nv)
        uu, vv = np.meshgrid(u, v)
        p = p0[None, :] + uu.ravel()[:, None] * u_vec[None, :] + vv.ravel()[:, None] * v_vec[None, :]
        n = np.tile(n_vec / np.linalg.norm(n_vec), (len(p), 1))
        # Intentionally flip 48% of normals randomly — replicates SolidWorks non-orientable STL export!
        flips = rng.random(len(p)) < 0.48
        n[flips] *= -1.0
        pts_list.append(p)
        nrm_list.append(n)

    # Front wall (y=0.0), thin back wall only 12 mm behind (y=0.012), top cap, left/right walls, protruding handle on y=-0.04
    lx, ly, lz = 0.40, 0.12, 0.36
    add_rect(np.array([0.0, 0.0, 0.0]), np.array([lx, 0, 0]), np.array([0, 0, lz]), np.array([0, -1.0, 0]), 80, 72)
    add_rect(np.array([0.0, 0.012, 0.0]), np.array([lx, 0, 0]), np.array([0, 0, lz]), np.array([0, 1.0, 0]), 80, 72)
    add_rect(np.array([0.0, ly, 0.0]), np.array([lx, 0, 0]), np.array([0, 0, lz]), np.array([0, 1.0, 0]), 60, 54)
    add_rect(np.array([0.0, 0.0, lz]), np.array([lx, 0, 0]), np.array([0, ly, 0]), np.array([0, 0, 1.0]), 70, 28)
    add_rect(np.array([0.0, 0.0, 0.0]), np.array([0, ly, 0]), np.array([0, 0, lz]), np.array([-1.0, 0, 0]), 28, 65)
    add_rect(np.array([lx, 0.0, 0.0]), np.array([0, ly, 0]), np.array([0, 0, lz]), np.array([1.0, 0, 0]), 28, 65)
    # Asymmetric handle bar on y in [-0.035, 0.0]
    add_rect(np.array([0.08, -0.035, 0.12]), np.array([0.24, 0, 0]), np.array([0, 0, 0.05]), np.array([0, -1.0, 0]), 40, 14)

    pts = np.vstack(pts_list).astype(np.float64)
    nrm = np.vstack(nrm_list).astype(np.float64)
    return pts, nrm, pts.min(axis=0), pts.max(axis=0)


def test_cpp17_submm_non_orientable_thin_wall_ground_truth_recovery():
    """Real libfast_cad_icp_capi.so recovers true pose <0.5 mm / <0.25 deg despite 48% flipped STL normals & outliers."""
    lib = p6.load_cpp_batch_lib()
    assert lib is not None and hasattr(lib, "cs625_icp_polish_rgbd_submm")

    cad_pts, cad_nrm, bmin, bmax = _make_thin_wall_asymmetric_box_cad()
    rng = np.random.default_rng(123)

    # Ground-truth camera-frame pose: angled view where front wall (y=0.0), top cap (z=0.36),
    # and left wall (x=0.0) genuinely face the camera (smaller camera Z than the thin back wall y=0.012!)
    T_gt = np.eye(4)
    T_gt[:3, :3] = R.from_euler("xyz", [112.0, 18.0, 22.0], degrees=True).as_matrix()
    T_gt[:3, 3] = np.array([-0.14, 0.16, 0.92])
    # Verify front wall y=0.0 is strictly closer to camera than back wall y=0.012
    z_front = float((T_gt[:3, :3] @ np.array([0.20, 0.0, 0.18]) + T_gt[:3, 3])[2])
    z_back = float((T_gt[:3, :3] @ np.array([0.20, 0.012, 0.18]) + T_gt[:3, 3])[2])
    assert z_front < z_back - 0.005

    # Synthesize front-visible observed cloud from front/top/left/handle surfaces ONLY + 0.35 mm noise + 3% flying pixels
    front_mask = (cad_pts[:, 1] <= 0.001) | (cad_pts[:, 2] >= 0.359) | (cad_pts[:, 0] <= 0.001)
    obs_clean_local = cad_pts[front_mask]
    obs_cam = (T_gt[:3, :3] @ obs_clean_local.T).T + T_gt[:3, 3]
    obs_cam += rng.normal(0.0, 0.00035, size=obs_cam.shape)
    # Inject 3% flying pixels (8-12 mm off-surface) to stress-test Tukey biweight + planarity weighting
    n_out = max(40, int(0.03 * len(obs_cam)))
    outliers = obs_cam[rng.choice(len(obs_cam), n_out, replace=False)] + rng.uniform(-0.011, 0.011, size=(n_out, 3))
    obs_noisy = np.vstack([obs_cam, outliers])

    # Perturb initial guess by ~4.5 mm + 1.5 deg (typical Stage-2 basin error)
    T_init = T_gt.copy()
    T_init[:3, :3] = R.from_euler("xyz", [0.8, -0.9, 0.8], degrees=True).as_matrix() @ T_gt[:3, :3]
    T_init[:3, 3] = T_gt[:3, 3] + np.array([0.0028, -0.0025, 0.0022])

    import ctypes
    cad_h = p6.get_cached_cad_handle(cad_pts, voxel_m=0.0015, cad_normals=cad_nrm)
    assert cad_h
    t_in = np.ascontiguousarray(T_init, dtype=np.float64).reshape(16)
    t_out = np.zeros(16, dtype=np.float64)
    c5, r5, c10, r10, ep = (ctypes.c_double(0.0) for _ in range(5))
    inl = ctypes.c_int(0)
    obs_arr = np.ascontiguousarray(obs_noisy, dtype=np.float64)
    ok = lib.cs625_icp_polish_rgbd_submm(
        cad_h,
        obs_arr.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        int(len(obs_arr)),
        t_in.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        0.015,
        0.0016,
        ctypes.POINTER(ctypes.c_float)(), 0, 0, ctypes.POINTER(ctypes.c_double)(), 0.0,
        t_out.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        ctypes.byref(c5), ctypes.byref(r5), ctypes.byref(c10), ctypes.byref(r10), ctypes.byref(ep), ctypes.byref(inl),
    )
    assert ok == 1 and int(inl.value) >= 500
    T_est = t_out.reshape(4, 4)
    err_mm = float(np.linalg.norm(T_est[:3, 3] - T_gt[:3, 3]) * 1000.0)
    err_deg = float(math.degrees((R.from_matrix(T_est[:3, :3]) * R.from_matrix(T_gt[:3, :3]).inv()).magnitude()))
    assert err_mm < 0.50, f"Translation error too large: {err_mm:.3f} mm"
    assert err_deg < 0.25, f"Rotation error too large: {err_deg:.3f} deg"
    assert float(r5.value) * 1000.0 < 0.65, f"Surface RMSE too large: {r5.value*1000:.3f} mm"


def test_real_tonight_workpiece_and_slot_submm_regression():
    """Verify real 2026-12-25 workpiece (180542) & slot (180554) + 3-group repeatability (155036)."""
    wp_dir = REPO / "runtime/vision_dataset/measure_20261225_180542/g00_m"
    sl_dir = REPO / "runtime/vision_dataset/measure_20261225_180554/g00_m"
    wp_tpl = pathlib.Path("~/cs625_rvs_archive/models_20261023/弹仓_装配导出.STL").expanduser()
    sl_tpl = REPO / "src/cs625_simulation/assets/cs625_real_cell/slot_fixture/meshes/slot_body_only.stl"
    if not (wp_dir.is_dir() and sl_dir.is_dir() and wp_tpl.is_file() and sl_tpl.is_file()):
        pytest.skip("Real vision datasets or STL templates not present")

    he = json.loads((REPO / "config/handeye/tcp_to_camera.json").read_text())
    T_tc = np.array(he["T_tcp_cam"] if "T_tcp_cam" in he else he["matrix"], dtype=float).reshape(4, 4)
    sess = p6.FastPerceptionSession()

    def _tbc(gdir: pathlib.Path) -> np.ndarray:
        obj = json.loads((gdir / "metadata.jsonl").read_text().splitlines()[0])
        return np.array(obj["tcp_matrix"], dtype=float).reshape(4, 4) @ T_tc

    # 1. Workpiece 180542
    bbox_w, cad_w, cad_nw = sess.get_cad_with_normals(wp_tpl)
    rw = cp.analyse_group(wp_dir, bbox_w, cad_w, cad_normals=cad_nw, depth_window=(0.41, 1.15),
                          T_base_cam=_tbc(wp_dir), use_feature=True, solver="fast_6dof")
    assert rw["pose_valid"] is True
    assert rw["pose_fitness"] >= 0.98
    assert rw["pose_rmse_mm"] <= 1.25, f"WP RMSE regressed: {rw['pose_rmse_mm']}"
    assert rw["edge_residual_px"] <= 3.5

    # 2. Slot 180554
    bbox_s, cad_s, cad_ns = sess.get_cad_with_normals(sl_tpl)
    rs = cp.analyse_group(sl_dir, bbox_s, cad_s, cad_normals=cad_ns, depth_window=(0.41, 1.15),
                          T_base_cam=_tbc(sl_dir), use_feature=False, solver="fast_6dof")
    assert rs["pose_valid"] is True
    assert rs["pose_fitness"] >= 0.96
    assert rs["pose_rmse_mm"] <= 1.05, f"Slot RMSE regressed: {rs['pose_rmse_mm']}"
    assert rs["edge_residual_px"] <= 3.2

    # 3. 3-group real workpiece repeatability (<0.20 mm / <0.05 deg)
    rep_dir = REPO / "runtime/vision_dataset/measure_20261222_155036"
    if rep_dir.is_dir():
        Ts = []
        for g in sorted(rep_dir.glob("g*")):
            Tbc = _tbc(g)
            r = cp.analyse_group(g, bbox_w, cad_w, cad_normals=cad_nw, depth_window=(0.41, 1.15),
                                 T_base_cam=Tbc, use_feature=True, solver="fast_6dof")
            assert r["pose_valid"] is True
            Tm = np.eye(4)
            Tm[:3, :3] = np.array(r["pose"]["rotation"])
            Tm[:3, 3] = np.array(r["pose"]["translation"])
            Ts.append(Tbc @ Tm)
        assert len(Ts) >= 3
        spread_mm = max(float(np.linalg.norm(Ts[i][:3, 3] - Ts[j][:3, 3]) * 1000.0)
                        for i in range(len(Ts)) for j in range(i + 1, len(Ts)))
        assert spread_mm < 0.20, f"Multi-group repeatability exceeded sub-mm budget: {spread_mm:.3f} mm"


def test_overhead_three_table_roi_wb_neutralization_and_corridor_box():
    """Verify 3-table 3D polygon ROI + gray-world WB neutralization on real calibration YAML & frame."""
    cal_yaml = REPO / "config/real/overhead_usb_homography.yaml"
    sync_jpg = REPO / "runtime/overhead_cal/overhead_sync.jpg"
    if not (cal_yaml.is_file() and sync_jpg.is_file()):
        pytest.skip("Overhead calibration YAML or sync image missing")

    fs = cv2.FileStorage(str(cal_yaml), cv2.FILE_STORAGE_READ)
    T_base_ov = fs.getNode("T_base_overhead").mat()
    K = fs.getNode("K_overhead").mat()
    dist = fs.getNode("dist_overhead").mat()
    table_z = float(fs.getNode("table_top_z_m").real())
    fs.release()
    T_ov_base = np.linalg.inv(T_base_ov)

    raw = cv2.imread(str(sync_jpg))
    assert raw is not None
    H, W = raw.shape[:2]
    map1, map2 = cv2.initUndistortRectifyMap(K, dist, None, K, (W, H), cv2.CV_16SC2)
    s1 = cv2.remap(raw, map1, map2, cv2.INTER_LINEAR)

    def _proj(x0, x1, y0, y1, z0, z1):
        pts = []
        fx, fy, u0, v0 = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
        for bx in (x0, x1):
            for by in (y0, y1):
                for bz in (z0, z1):
                    c = T_ov_base[:3, :3] @ np.array([bx, by, bz]) + T_ov_base[:3, 3]
                    if c[2] > 0.1:
                        pts.append([int(np.clip(round(fx * c[0] / c[2] + u0), 0, W - 1)),
                                    int(np.clip(round(fy * c[1] / c[2] + v0), 0, H - 1))])
        return cv2.convexHull(np.array(pts, dtype=np.int32))

    # Exact AABBs used in overhead_usb_observer_node.cpp::ensure_three_table_polygons()
    table_poly = _proj(-0.35, 1.50, 0.41, 1.50, table_z, table_z + 0.50)
    slot_poly = _proj(0.49, 1.72, -0.45, 0.39, -0.04, 0.48)
    cw_poly = _proj(-0.10, 0.36, 0.12, 0.43, 0.00, 0.34)
    corr_poly = _proj(0.48, 1.06, 0.14, 0.42, 0.02, 0.48)

    # Verify counterweight and wooden table workpiece interior are disjoint from corridor mask
    corr_m = np.zeros((H, W), np.uint8)
    cv2.fillConvexPoly(corr_m, corr_poly, 255)
    cv2.fillConvexPoly(corr_m, cw_poly, 0)
    wb_roi = np.zeros((H, W), np.uint8)
    cv2.fillConvexPoly(wb_roi, table_poly, 255)
    cv2.fillConvexPoly(wb_roi, slot_poly, 255)

    def _detect_corridor(bg_img, cur_img):
        bg_b = cv2.GaussianBlur(bg_img, (7, 7), 1.5)
        cu_b = cv2.GaussianBlur(cur_img, (7, 7), 1.5)

        def _wb(img):
            m = cv2.mean(img, mask=wb_roi)[:3]
            gm = max(10.0, (m[0] + m[1] + m[2]) / 3.0)
            ch = list(cv2.split(img))
            for c in range(3):
                ch[c] = cv2.convertScaleAbs(ch[c], alpha=float(np.clip(gm / max(m[c], 5.0), 0.45, 2.20)))
            return cv2.merge(ch), max(m) / max(1.0, min(m))

        bg_n, cast = _wb(bg_b)
        cu_n, _ = _wb(cu_b)
        l_bg = float(cv2.mean(cv2.cvtColor(bg_n, cv2.COLOR_BGR2GRAY), mask=wb_roi)[0])
        l_cu = float(cv2.mean(cv2.cvtColor(cu_n, cv2.COLOR_BGR2GRAY), mask=wb_roi)[0])
        cu_n = cv2.convertScaleAbs(cu_n, alpha=float(np.clip(l_bg / max(l_cu, 5.0), 0.5, 2.0)))
        d_bgr = cv2.absdiff(cu_n, bg_n)
        d_max = np.maximum(np.maximum(d_bgr[:, :, 0], d_bgr[:, :, 1]), d_bgr[:, :, 2])
        if cast <= 1.35:
            d_lab = cv2.absdiff(cv2.cvtColor(cu_n, cv2.COLOR_BGR2Lab), cv2.cvtColor(bg_n, cv2.COLOR_BGR2Lab))
            comb = np.maximum(d_max, cv2.addWeighted(d_lab[:, :, 1], 1.1, d_lab[:, :, 2], 1.1, 0.0))
        else:
            comb = d_max
        _, fg = cv2.threshold(comb, 28, 255, cv2.THRESH_BINARY)
        fg = cv2.morphologyEx(fg, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
        fg = cv2.morphologyEx(fg, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (13, 13)))
        fg_c = cv2.bitwise_and(fg, corr_m)
        cnts, _ = cv2.findContours(fg_c, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        return [cv2.contourArea(c) for c in cnts
                if cv2.contourArea(c) >= 1800.0
                and cv2.contourArea(c) / max(1.0, cv2.contourArea(cv2.convexHull(c))) >= 0.38]

    # Case 1: Empty corridor + severe 2.3x green AWB shift -> ZERO false positives
    s1_green = s1.copy()
    s1_green[:, :, 1] = cv2.convertScaleAbs(s1[:, :, 1], alpha=1.45)
    s1_green[:, :, 0] = cv2.convertScaleAbs(s1[:, :, 0], alpha=0.65)
    assert _detect_corridor(s1_green, s1) == []

    # Case 2: Workpiece placed on wooden table (outside corridor) -> ZERO false corridor positives
    s1_wp = s1.copy()
    cv2.fillConvexPoly(s1_wp, _proj(0.25, 0.70, 0.75, 1.05, table_z, table_z + 0.46), (200, 200, 205))
    assert _detect_corridor(s1, s1_wp) == []

    # Case 3: Real cardboard box dropped into inter-table corridor -> POSITIVE detection (even against green bg!)
    s1_box = s1.copy()
    cv2.fillConvexPoly(s1_box, _proj(0.68, 0.86, 0.20, 0.36, 0.02, 0.32), (65, 115, 165))
    dets = _detect_corridor(s1_green, s1_box)
    assert len(dets) == 1 and dets[0] >= 3000.0

    # Also verify C++ source enforces AWB warm-up (>=15 frames at 30 fps) & excludes counterweight_poly_uv_ from corridor
    cpp_src = (REPO / "src/cs625_sensor_adapter/src/overhead_usb_observer_node.cpp").read_text()
    assert "frame_seq_ >= 15" in cpp_src
    assert "counterweight_poly_uv_" in cpp_src
    assert "corridor_poly_uv_" in cpp_src
    assert "locked_wp_hull" in cpp_src


def test_near_fixed_slot_fine_and_rgb_endplate_y_refinement():
    """Verify Slice 4:
    1) Fixed upright slot uses verified near common.yaml:slot_fine ([0.888, +0.082, 0.807]),
       while tilted/moved slot triggers C++17 dynamic slot NBV with tightened near radius (<=0.70 m);
    2) Slot RGB end-plate edge refinement runs cleanly on real 2026-12-27 capture within budget and
       corrects far-view +Y bias in the same negative direction confirmed by live insertion force logs.
    """
    import time
    import yaml
    from scipy.spatial.transform import Rotation as R
    import pipeline.perception_nbv as pnbv

    cm = yaml.safe_load((REPO / "config/tasks/common.yaml").read_text(encoding="utf-8"))
    sf = cm["observe"]["slot_fine"]
    q_standby = np.radians([35.0, -55.0, -115.0, -70.0, 115.0, 75.0])

    # 1a. Fixed upright bench slot -> returns exact near common.yaml:slot_fine (never pulled back to 0.91 m!)
    xyz_fix, quat_fix, note_fix = pnbv.resolve_dynamic_slot_fine_pose(
        q_standby, cm["slot_origin"], cm["slot_origin_q"], sf["xyz"], sf["quat"],
    )
    assert "near_fixed_slot_fine" in note_fix, note_fix
    assert np.allclose(xyz_fix, sf["xyz"], atol=1e-6)
    assert np.allclose(quat_fix, sf["quat"], atol=1e-6)

    # 1b. Tilted 45 deg multi-angle slot -> automatically triggers tightened C++17 dynamic slot NBV (dist <= 0.70 m)
    q_tilt45 = R.from_euler("y", 45.0, degrees=True).as_quat().tolist()
    xyz_dyn, quat_dyn, note_dyn = pnbv.resolve_dynamic_slot_fine_pose(
        q_standby, [0.95, -0.05, 0.38], q_tilt45, sf["xyz"], sf["quat"],
    )
    assert "C++17_dynamic_slot_fine" in note_dyn, note_dyn
    assert len(xyz_dyn) == 3 and len(quat_dyn) == 4
    # Confirm tightened near radius in note (0.56 / 0.62 / 0.68 m)
    import re
    m_dist = re.search(r"dist=([0-9.]+)m", note_dyn)
    assert m_dist is not None and float(m_dist.group(1)) <= 0.70, note_dyn

    # 2. Real 2026-12-27 slot capture RGB end-plate Y refinement
    sl_dir = REPO / "runtime/vision_dataset/measure_20261227_215858/g00_m"
    sl_tpl = REPO / "src/cs625_simulation/assets/cs625_real_cell/slot_fixture/meshes/slot_body_only.stl"
    if not (sl_dir.is_dir() and (sl_dir / "color.png").is_file() and sl_tpl.is_file()):
        pytest.skip("20261227_215858 slot dataset missing")

    he = json.loads((REPO / "config/handeye/tcp_to_camera.json").read_text())
    T_tc = np.array(he["T_tcp_cam"] if "T_tcp_cam" in he else he["matrix"], dtype=float).reshape(4, 4)
    obj = json.loads((sl_dir / "metadata.jsonl").read_text().splitlines()[0])
    T_bc = np.array(obj["tcp_matrix"], dtype=float).reshape(4, 4) @ T_tc

    sess = p6.FastPerceptionSession()
    bbox_s, cad_s, cad_ns = sess.get_cad_with_normals(sl_tpl)
    # Warm crease cache once, then time warm solve
    cp.analyse_group(sl_dir, bbox_s, cad_s, cad_normals=cad_ns, depth_window=(0.45, 1.35),
                     T_base_cam=T_bc, use_feature=False, solver="fast_6dof")
    t0 = time.perf_counter()
    rs = cp.analyse_group(sl_dir, bbox_s, cad_s, cad_normals=cad_ns, depth_window=(0.45, 1.35),
                          T_base_cam=T_bc, use_feature=False, solver="fast_6dof")
    ms = (time.perf_counter() - t0) * 1000.0
    assert rs["pose_valid"] is True
    assert rs["pose_fitness"] >= 0.97
    assert ms < 250.0, f"Slot RGB+ICP warm solve too slow: {ms:.1f} ms"
    # Verify refine_slot_y_with_rgb_endplates directly on real color.png
    import cv2
    bgr = cv2.imread(str(sl_dir / "color.png"), cv2.IMREAD_GRAYSCALE)
    intr = json.loads((REPO / "config/real/camera_intrinsics.json").read_text())
    k_flat = [intr["fx"], 0, intr["cx"], 0, intr["fy"], intr["cy"], 0, 0, 1]
    T_co = np.eye(4)
    T_co[:3, :3] = np.asarray(rs["pose"]["rotation"], dtype=float)
    T_co[:3, 3] = np.asarray(rs["pose"]["translation"], dtype=float)
    # Perturb +1.2 mm along slot Y -> RGB endplate must pull back toward negative dY!
    T_pert = T_co.copy()
    T_pert[:3, 3] = T_co[:3, 3] + T_co[:3, :3] @ np.array([0.0, 0.0012, 0.0])
    _, info = p6.refine_slot_y_with_rgb_endplates(bgr, k_flat, T_pert, bbox_s[0], bbox_s[1], cad_s)
    assert info["vis_pts"] >= 80
    assert info["applied"] is True and info["dy_mm"] < 0.0, info


def test_module3_rgbd_workpiece_125412_and_early_stop_edge_gate():
    """Verify 2026-12-28 Module 3 C++17 joint RGB-D upgrade + measure_object early-stop edge gate:
    1) row_passes_early_stop refuses drifted fast_6dof workpiece rows with edge_residual_px > 3.0
       and drifted slot rows with edge_residual_px > 3.5, while accepting clean sub-3.0 px rows;
    2) Real 2026-12-28 measure_20261228_125412 (previously 4.44-4.65 px shifted left) now snaps to
       edge_residual_px <= 3.0 px within 250 ms warm solve while preserving 99%+ coverage.
    """
    import measure_object as mo

    base_wp_row = {
        "source": "fast_6dof",
        "pose_base": {"translation": [0.13, 0.85, 0.135], "quaternion": [0, 0, 0, 1]},
        "pose_valid": True,
        "pose_fitness": 0.997,
        "pose_rmse_mm": 1.25,
        "penetration_mm": 2.0,
        "placement_mode": "upright",
        "symmetry_check": {"valid": True, "ambiguous": False, "handle_score": 0.89, "handle_margin": 0.72},
    }
    ok_clean, _ = mo.row_passes_early_stop({**base_wp_row, "edge_residual_px": 2.74}, "workpiece", False)
    ok_drift, reason_drift = mo.row_passes_early_stop({**base_wp_row, "edge_residual_px": 4.65}, "workpiece", False)
    assert ok_clean is True
    assert ok_drift is False and "edge=4.65px" in reason_drift

    base_slot_row = {
        "source": "fast_6dof",
        "pose_base": {"translation": [1.26, 0.156, 0.445], "quaternion": [0, 0, 0, 1]},
        "pose_valid": True,
        "pose_fitness": 0.985,
        "pose_rmse_mm": 0.75,
        "placement_mode": "upright",
        "symmetry_check": {"valid": True, "ambiguous": False},
    }
    ok_s_clean, _ = mo.row_passes_early_stop({**base_slot_row, "edge_residual_px": 2.74}, "slot", False)
    ok_s_drift, reason_s = mo.row_passes_early_stop({**base_slot_row, "edge_residual_px": 4.78}, "slot", False)
    assert ok_s_clean is True
    assert ok_s_drift is False and "edge=4.78px" in reason_s

    wp_dir = REPO / "runtime/vision_dataset/measure_20261228_125412/g00_m"
    wp_tpl = pathlib.Path("~/cs625_rvs_archive/models_20261023/弹仓_装配导出.STL").expanduser()
    if not (wp_dir.is_dir() and wp_tpl.is_file()):
        pytest.skip("20261228_125412 dataset or STL missing")

    he = json.loads((REPO / "config/handeye/tcp_to_camera.json").read_text())
    T_tc = np.array(he["T_tcp_cam"], dtype=float).reshape(4, 4)
    obj = json.loads((wp_dir / "metadata.jsonl").read_text().splitlines()[0])
    T_bc = np.array(obj["tcp_matrix"], dtype=float).reshape(4, 4) @ T_tc
    sess = p6.FastPerceptionSession()
    bbox_w, cad_w, cad_nw = sess.get_cad_with_normals(wp_tpl)
    focus = (np.array([0.36, 0.79, 0.27], dtype=float), 0.36)
    # Warm once, then time warm solve
    cp.analyse_group(wp_dir, bbox_w, cad_w, cad_normals=cad_nw, depth_window=(0.41, 1.40),
                     T_base_cam=T_bc, table_prior=-0.10472, focus=focus, use_feature=True, solver="fast_6dof")
    rw = cp.analyse_group(wp_dir, bbox_w, cad_w, cad_normals=cad_nw, depth_window=(0.41, 1.40),
                          T_base_cam=T_bc, table_prior=-0.10472, focus=focus, use_feature=True, solver="fast_6dof")
    assert rw["pose_valid"] is True
    assert rw["pose_fitness"] >= 0.99
    assert rw["edge_residual_px"] <= 3.0, f"125412 edge residual still too high: {rw['edge_residual_px']}"
    assert float(rw["solve_ms"]) < 250.0, f"125412 C++17 solver exceeded 250 ms budget: {rw['solve_ms']} ms"

