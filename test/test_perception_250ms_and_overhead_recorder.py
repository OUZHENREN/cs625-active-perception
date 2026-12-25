"""Zero-mock integration tests for:
1. C++17 end-to-end sub-mm perception (<250 ms cold / <150 ms prior fast-path / bad-prior fallback)
   using the real compiled libfast_cad_icp_capi.so on real captured datasets (180542, 180554, 155036).
2. Overhead USB compressed dual-stream archiving in scripts/experiment_recorder.py & archive_experiment.py
   using the real RecorderSession (phase-edge forced capture, 1 Hz intra-phase throttle, budget pause).
"""

from __future__ import annotations

import json
import pathlib
import sys
import time

import numpy as np
import pytest
from scipy.spatial.transform import Rotation as R

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "scripts"))

import archive_experiment as ax  # noqa: E402
import coarse_pose as cp  # noqa: E402
import experiment_recorder as er  # noqa: E402
import perception_6dof as p6  # noqa: E402

WP_STL = pathlib.Path.home() / "cs625_rvs_archive/models_20261023/弹仓_装配导出.STL"
SL_STL = REPO_ROOT / "src/cs625_simulation/assets/cs625_real_cell/slot_fixture/meshes/slot_body_only.stl"
HANDEYE_JSON = REPO_ROOT / "config/handeye/tcp_to_camera.json"
WP_180542 = REPO_ROOT / "runtime/vision_dataset/measure_20261225_180542/g00_m"
SL_180554 = REPO_ROOT / "runtime/vision_dataset/measure_20261225_180554/g00_m"
WP_155036 = REPO_ROOT / "runtime/vision_dataset/measure_20261222_155036"


def _load_t_base_cam(gdir: pathlib.Path) -> np.ndarray:
    he = json.loads(HANDEYE_JSON.read_text(encoding="utf-8"))
    T_tc = np.array(he.get("T_tcp_cam") or he.get("matrix"), dtype=float).reshape(4, 4)
    meta = json.loads((gdir / "metadata.jsonl").read_text(encoding="utf-8").splitlines()[0])
    return np.array(meta["tcp_matrix"], dtype=float).reshape(4, 4) @ T_tc


def _centre_diff_mm(r1: dict, r2: dict) -> float:
    return float(np.linalg.norm(
        np.array(r1["pose_base"]["centre_mm"], dtype=float)
        - np.array(r2["pose_base"]["centre_mm"], dtype=float)
    ))


def _pose_base_mat(res: dict) -> np.ndarray:
    T = np.eye(4)
    T[:3, 3] = res["pose_base"]["translation"]
    T[:3, :3] = R.from_quat(res["pose_base"]["quaternion"]).as_matrix()
    return T


@pytest.fixture(scope="module")
def perception_session():
    if p6.load_cpp_batch_lib() is None:
        pytest.skip("libfast_cad_icp_capi.so not built")
    if not WP_STL.is_file() or not SL_STL.is_file() or not HANDEYE_JSON.is_file():
        pytest.skip("CAD templates or hand-eye JSON unavailable")
    sess = p6.FastPerceptionSession()
    wp = sess.get_cad_with_normals(WP_STL)
    sl = sess.get_cad_with_normals(SL_STL)
    return sess, wp, sl


def test_cpp17_preprocess_cloud_on_real_capture(perception_session) -> None:
    if not WP_180542.is_dir():
        pytest.skip("real capture 20261225_180542 not present")
    _, (wp_bbox, _, _), _ = perception_session
    T_bc = _load_t_base_cam(WP_180542)
    depth, k = cp.load_group(WP_180542)
    expected = np.asarray(wp_bbox[1]) - np.asarray(wp_bbox[0])
    pts, _ = cp.extract_workpiece(depth, k, 0.41, 1.15, expected_extent=expected)

    # Warm once then time
    p6.preprocess_cloud_cpp(pts, T_bc)
    t0 = time.perf_counter()
    res = p6.preprocess_cloud_cpp(pts, T_bc)
    dt_ms = (time.perf_counter() - t0) * 1000.0
    assert res is not None
    pts_out, table_z, n_tr, n_dr = res
    assert table_z is not None and -0.14 < table_z < -0.05
    assert n_tr > 200_000
    assert len(pts_out) > 150_000
    assert dt_ms < 60.0, f"C++17 preprocess took {dt_ms:.1f} ms (expected < 60 ms)"


def test_wp_180542_cold_prior_and_bad_prior_fallback(perception_session) -> None:
    if not WP_180542.is_dir():
        pytest.skip("real capture 20261225_180542 not present")
    _, (wp_bbox, wp_cad, wp_n), _ = perception_session
    T_bc = _load_t_base_cam(WP_180542)

    # Warm disk cache
    cp.analyse_group(WP_180542, wp_bbox, wp_cad, cad_normals=wp_n,
                     depth_window=(0.41, 1.15), T_base_cam=T_bc,
                     use_feature=True, solver="fast_6dof")

    cold_times = []
    r_cold = None
    for _ in range(3):
        t0 = time.perf_counter()
        r_cold = cp.analyse_group(WP_180542, wp_bbox, wp_cad, cad_normals=wp_n,
                                  depth_window=(0.41, 1.15), T_base_cam=T_bc,
                                  use_feature=True, solver="fast_6dof")
        cold_times.append((time.perf_counter() - t0) * 1000.0)
    cold_med = float(np.median(cold_times))
    assert r_cold is not None and r_cold["pose_valid"] is True
    assert r_cold["pose_fitness"] >= 0.99
    assert r_cold["pose_rmse_mm"] <= 1.25
    assert r_cold["edge_residual_px"] is not None and r_cold["edge_residual_px"] <= 3.5
    assert cold_med < 250.0, f"WP cold median {cold_med:.1f} ms >= 250 ms ({cold_times})"

    # Good prior (+15/-12/+4 mm, +8 deg Z) -> prior fast-path must be faster & accurate
    T_ref = _pose_base_mat(r_cold)
    T_good = T_ref.copy()
    T_good[:3, 3] += np.array([0.015, -0.012, 0.004])
    T_good[:3, :3] = R.from_euler("z", 8.0, degrees=True).as_matrix() @ T_good[:3, :3]

    fast_times = []
    r_fast = None
    for _ in range(3):
        t1 = time.perf_counter()
        r_fast = cp.analyse_group(WP_180542, wp_bbox, wp_cad, cad_normals=wp_n,
                                  depth_window=(0.41, 1.15), T_base_cam=T_bc,
                                  prior_pose_base=T_good, use_feature=True, solver="fast_6dof")
        fast_times.append((time.perf_counter() - t1) * 1000.0)
    fast_med = float(np.median(fast_times))
    assert r_fast is not None and r_fast["pose_valid"] is True
    assert _centre_diff_mm(r_cold, r_fast) <= 0.5
    assert fast_med < 160.0 and fast_med < cold_med, f"WP fast={fast_med:.1f} ms vs cold={cold_med:.1f} ms"

    # Bad prior (+220/-150 mm + 180 deg Z flip) -> must reject fast path & recover exact global pose
    T_bad = T_ref.copy()
    T_bad[:3, 3] += np.array([0.220, -0.150, 0.0])
    T_bad[:3, :3] = R.from_euler("z", 180.0, degrees=True).as_matrix() @ T_bad[:3, :3]
    r_bad = cp.analyse_group(WP_180542, wp_bbox, wp_cad, cad_normals=wp_n,
                             depth_window=(0.41, 1.15), T_base_cam=T_bc,
                             prior_pose_base=T_bad, use_feature=True, solver="fast_6dof")
    assert r_bad["pose_valid"] is True
    assert _centre_diff_mm(r_cold, r_bad) <= 0.5


def test_slot_180554_cold_prior_and_bad_prior_fallback(perception_session) -> None:
    if not SL_180554.is_dir():
        pytest.skip("real capture 20261225_180554 not present")
    _, _, (sl_bbox, sl_cad, sl_n) = perception_session
    T_bc = _load_t_base_cam(SL_180554)

    cp.analyse_group(SL_180554, sl_bbox, sl_cad, cad_normals=sl_n,
                     depth_window=(0.41, 1.15), T_base_cam=T_bc,
                     use_feature=False, solver="fast_6dof")

    cold_times = []
    r_cold = None
    for _ in range(3):
        t0 = time.perf_counter()
        r_cold = cp.analyse_group(SL_180554, sl_bbox, sl_cad, cad_normals=sl_n,
                                  depth_window=(0.41, 1.15), T_base_cam=T_bc,
                                  use_feature=False, solver="fast_6dof")
        cold_times.append((time.perf_counter() - t0) * 1000.0)
    cold_med = float(np.median(cold_times))
    assert r_cold is not None and r_cold["pose_valid"] is True
    assert r_cold["pose_fitness"] >= 0.97
    assert r_cold["pose_rmse_mm"] <= 1.05
    assert cold_med < 250.0, f"Slot cold median {cold_med:.1f} ms >= 250 ms ({cold_times})"

    T_ref = _pose_base_mat(r_cold)
    T_good = T_ref.copy()
    T_good[:3, 3] += np.array([0.015, -0.010, 0.003])
    T_good[:3, :3] = R.from_euler("z", 8.0, degrees=True).as_matrix() @ T_good[:3, :3]
    fast_times = []
    r_fast = None
    for _ in range(3):
        t1 = time.perf_counter()
        r_fast = cp.analyse_group(SL_180554, sl_bbox, sl_cad, cad_normals=sl_n,
                                  depth_window=(0.41, 1.15), T_base_cam=T_bc,
                                  prior_pose_base=T_good, use_feature=False, solver="fast_6dof")
        fast_times.append((time.perf_counter() - t1) * 1000.0)
    fast_med = float(np.median(fast_times))
    assert r_fast is not None and r_fast["pose_valid"] is True
    assert _centre_diff_mm(r_cold, r_fast) <= 0.5
    assert fast_med < 140.0

    T_bad = T_ref.copy()
    T_bad[:3, 3] += np.array([0.220, -0.150, 0.0])
    T_bad[:3, :3] = R.from_euler("z", 180.0, degrees=True).as_matrix() @ T_bad[:3, :3]
    r_bad = cp.analyse_group(SL_180554, sl_bbox, sl_cad, cad_normals=sl_n,
                             depth_window=(0.41, 1.15), T_base_cam=T_bc,
                             prior_pose_base=T_bad, use_feature=False, solver="fast_6dof")
    assert r_bad["pose_valid"] is True
    assert _centre_diff_mm(r_cold, r_bad) <= 0.5


def test_155036_three_group_repeatability_submm(perception_session) -> None:
    if not WP_155036.is_dir():
        pytest.skip("real capture 20261222_155036 not present")
    gdirs = sorted([p for p in WP_155036.iterdir() if p.is_dir() and (p / "depth.npy").is_file()])
    if len(gdirs) < 2:
        pytest.skip("fewer than 2 groups in 20261222_155036")
    _, (wp_bbox, wp_cad, wp_n), _ = perception_session
    bbox_c = 0.5 * (np.asarray(wp_bbox[0], dtype=float) + np.asarray(wp_bbox[1], dtype=float))
    centres = []
    for gd in gdirs:
        T_bc = _load_t_base_cam(gd)
        t0 = time.perf_counter()
        res = cp.analyse_group(gd, wp_bbox, wp_cad, cad_normals=wp_n,
                               depth_window=(0.41, 1.15), T_base_cam=T_bc,
                               use_feature=True, solver="fast_6dof")
        dt_ms = (time.perf_counter() - t0) * 1000.0
        assert res["pose_valid"] is True
        assert dt_ms < 250.0, f"{gd.name} took {dt_ms:.1f} ms"
        T_bo = _pose_base_mat(res)
        centres.append((T_bo[:3, :3] @ bbox_c + T_bo[:3, 3]) * 1000.0)
    spread = max(
        float(np.linalg.norm(centres[i] - centres[j]))
        for i in range(len(centres))
        for j in range(i + 1, len(centres))
    )
    assert spread < 0.20, f"155036 repeatability spread {spread:.3f} mm >= 0.20 mm"


def test_overhead_dual_stream_phase_throttle_budget_and_archive(tmp_path) -> None:
    """Real RecorderSession + archive_experiment.select_images verification for overhead dual-stream JPEGs."""
    t0 = 1_798_200_000.0
    sess = er.RecorderSession(
        run_dir=tmp_path,
        experiment_id="20261225_test_overhead",
        rate_hz=20.0,
        want_images=True,
        image_period=2.0,
        overhead_period=1.0,
        t_start=t0,
    )
    sess.open()
    raw_jpg = b"\xff\xd8\xff\xe0RAW_JPEG_PAYLOAD\xff\xd9"
    ov_jpg = b"\xff\xd8\xff\xe0OVERLAY_JPEG_PAYLOAD\xff\xd9"

    # 1. Phase transition forces immediate dual-stream capture
    sess.set_phase("observe:enter", t0 + 0.1, 0.1)
    assert sess.overhead_due(t0 + 0.1) is True
    saved1 = sess.maybe_save_overhead_pair(t0 + 0.1, raw_jpeg=raw_jpg, overlay_jpeg=ov_jpg)
    assert len(saved1) == 2
    assert saved1[0].name.startswith("overhead_raw_") and saved1[0].read_bytes() == raw_jpg
    assert saved1[1].name.startswith("overhead_overlay_") and saved1[1].read_bytes() == ov_jpg
    assert sess.overhead_images == 2
    assert sess.image_entries[-2]["camera"] == "overhead_raw"
    assert sess.image_entries[-2]["trigger"] == "phase"
    assert sess.image_entries[-1]["camera"] == "overhead_overlay"
    assert sess.image_entries[-1]["trigger"] == "phase"

    # 2. Intra-phase call at +0.3 s is throttled (< 1.0 s)
    assert sess.overhead_due(t0 + 0.4) is False
    assert sess.maybe_save_overhead_pair(t0 + 0.4, raw_jpeg=raw_jpg, overlay_jpeg=ov_jpg) == []

    # 3. Intra-phase call at >= 1.0 s saves periodic pair
    assert sess.overhead_due(t0 + 1.15) is True
    saved2 = sess.maybe_save_overhead_pair(t0 + 1.15, raw_jpeg=raw_jpg, overlay_jpeg=ov_jpg)
    assert len(saved2) == 2
    assert sess.image_entries[-1]["trigger"] == "periodic"
    assert sess.overhead_images == 4

    # 4. Immediate new phase edge bypasses 1.0 s throttle (0.2 s later!)
    sess.set_phase("grasp:enter", t0 + 1.35, 1.35)
    assert sess.overhead_due(t0 + 1.35) is True
    saved3 = sess.maybe_save_overhead_pair(t0 + 1.35, raw_jpeg=raw_jpg, overlay_jpeg=ov_jpg)
    assert len(saved3) == 2
    assert sess.image_entries[-1]["trigger"] == "phase"
    assert sess.overhead_images == 6

    # 5. Disk-budget pause blocks overhead saving even across new phase transition
    sess.images_paused_by_budget = True
    sess.set_phase("insert:enter", t0 + 2.5, 2.5)
    assert sess.overhead_due(t0 + 2.5) is False
    assert sess.maybe_save_overhead_pair(t0 + 2.5, raw_jpeg=raw_jpg, overlay_jpeg=ov_jpg) == []
    assert sess.overhead_images == 6

    # 6. Also add a wrist frame (temporarily unpaused) and verify summary + archive stream preservation
    sess.images_paused_by_budget = False
    wrist_rgb = bytes([120, 140, 160] * (8 * 8))
    w_path = sess.maybe_save_image(t0 + 2.6, encoding="bgr8", width=8, height=8, data=wrist_rgb)
    assert w_path is not None
    assert sess.image_entries[-1]["camera"] == "wrist"
    sess.close()

    # Check archive filename parser & per-stream selection preserve all 3 cameras
    for p in saved1 + saved2 + saved3:
        assert ax.parse_image_stamp(p.name) is not None, f"unparsed overhead filename {p.name}"
    kept, _ = ax.select_images(
        sess.image_entries,
        sess.phase_entries,
        t_start=t0,
        t_end=t0 + 3.0,
        keep_every_s=30.0,
        tolerance_s=2.5,
    )
    kept_cams = {e.get("camera") for e in kept}
    assert kept_cams == {"wrist", "overhead_raw", "overhead_overlay"}

    # Check summary includes overhead count
    payload = er.build_run_json(
        experiment_id="20261225_test_overhead",
        run_dir=tmp_path,
        world="real",
        scope="load",
        mode="efficient",
        source="ros",
        started_at=t0,
        ended_at=t0 + 3.0,
        rows=60,
        images=sess.images,
        phases=len(sess.phase_entries),
        result="ok",
        result_code=0,
        params={"rate_hz": 20.0, "images": True},
        extra={"overhead_images": sess.overhead_images},
    )
    summary = er.render_summary(payload, {"rows": 60, "duration_s": 3.0}, sess.phase_entries)
    assert "含顶置 USB 双流 6 张" in summary
