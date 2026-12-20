#!/usr/bin/env python3
"""Phase 3 tests: MuJoCo dual-camera closed-loop NBV + all 10 ROS 2 NBV bug fixes."""

from __future__ import annotations

import os
import pathlib
import sys

os.environ.setdefault("MUJOCO_GL", "osmesa")

import numpy as np
import yaml

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))
for pkg in ("cs625_view_evaluation", "cs625_motion_adapter", "cs625_sensor_adapter"):
    p = REPO_ROOT / "src" / pkg
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from cs625_view_evaluation import nbv_algorithm as nbv
from sim_mujoco.cell_env import CS625MuJoCoCell
from sim_mujoco.nbv_perception import (
    compute_point_to_plane_fisher_6x6,
    load_workpiece_cad_template,
    run_nbv_episode,
)
from sim_mujoco.overhead_vision import OverheadMuJoCoObserver


def test_ros_nbv_10_bug_fixes_static_and_unit():
    # Bug 1 & 6: tf2_geometry_msgs imported, camera_color_optical_frame default, empirical floor, points sub
    lqe_src = (
        REPO_ROOT / "src" / "cs625_view_evaluation" / "cs625_view_evaluation" / "localization_quality_estimator.py"
    ).read_text(encoding="utf-8")
    assert "import tf2_geometry_msgs" in lqe_src
    assert "camera_color_optical_frame" in lqe_src
    assert "floor_var = 1e-8" in lqe_src
    assert "PointCloud2" in lqe_src

    # Bug 3: true online per-step selection in nbv_algorithm & sim_episode_coordinator
    views = [
        nbv.ViewPoint("v_front", (0.5, 0.0, 0.7)),
        nbv.ViewPoint("v_side", (0.0, 0.5, 0.7)),
    ]
    prior = nbv.isotropic_covariance(0.01)
    v1, g1, post1 = nbv.select_next_view_online(
        target=(0.5, 0.5, 0.2),
        prior_covariance=prior,
        available_views=views,
        sensor=nbv.SensorModel(),
        glare_normal=(0.0, -1.0, 0.0),
    )
    assert v1 is not None and g1 > 0.0 and nbv.trace(post1) < nbv.trace(prior)

    # Bug 5 & 10: TRANSIENT_LOCAL QoS on status & raw_candidates, /scene/fused_cloud publisher exists
    pcr_src = (
        REPO_ROOT / "src" / "cs625_sensor_adapter" / "cs625_sensor_adapter" / "point_cloud_relay.py"
    ).read_text(encoding="utf-8")
    assert "/scene/fused_cloud" in pcr_src
    assert "TRANSIENT_LOCAL" in pcr_src

    rf_src = (
        REPO_ROOT / "src" / "cs625_motion_adapter" / "cs625_motion_adapter" / "reachability_filter.py"
    ).read_text(encoding="utf-8")
    assert "_solution_within_safe_limits" in rf_src
    assert "JOINT_LIMIT_OR_WRIST_FLIP" in rf_src

    # Bug 6, 7, 8, 9: view_planning_sim.yaml & p4_sim_loop.yaml frames, use_sim_time, real limits
    vp = yaml.safe_load((REPO_ROOT / "src" / "cs625_bringup" / "config" / "view_planning_sim.yaml").read_text())
    rf_p = vp["/cs625_reachability_filter"]["ros__parameters"]
    assert rf_p["camera_frame"] == "camera_color_optical_frame"
    assert rf_p["tool_frame"] == "my_end_effector_link"
    assert rf_p["use_sim_time"] is True
    assert rf_p["joint_limit_max"][2] < 0.0  # elbow <= -45 deg

    p4 = yaml.safe_load((REPO_ROOT / "src" / "cs625_bringup" / "config" / "p4_sim_loop.yaml").read_text())
    assert p4["/cs625_sim_episode_coordinator"]["ros__parameters"]["use_sim_time"] is True
    assert p4["/cs625_sim_view_executor"]["ros__parameters"]["tool_frame"] == "my_end_effector_link"


def test_6dof_fisher_non_degenerate_and_overhead_obstacle():
    pts, nrms = load_workpiece_cad_template(1000)
    H, cov, pos_mm, yaw_deg, lmin = compute_point_to_plane_fisher_6x6(pts, nrms, pts.mean(axis=0))
    assert H.shape == (6, 6) and cov.shape == (6, 6)
    assert pos_mm > 0.0 and yaw_deg > 0.0 and lmin > 100.0

    cell = CS625MuJoCoCell(add_dynamic_obstacle=True)
    try:
        cell.step_hold(0.1)
        oh = OverheadMuJoCoObserver(cell)
        _ = oh.estimate_workpiece_coarse()  # warm up OSMesa OpenGL context
        est = oh.estimate_workpiece_coarse()
        assert est.found and est.latency_ms < 250.0
        assert oh.detect_dynamic_obstacle().detected is False
        obs_mid = cell.model.body("dynamic_obstacle").mocapid[0]
        cell.data.mocap_pos[obs_mid] = np.array([0.95, 0.28, 0.25])
        cell.step_physics(1)
        det = oh.detect_dynamic_obstacle()
        assert det.detected is True and det.center_world_m is not None
    finally:
        cell.close()


def test_mujoco_dual_cam_closed_loop_nbv_converges():
    cell = CS625MuJoCoCell()
    try:
        cell.step_hold(0.1)
        res = run_nbv_episode(cell, "dual_cam_free_nbv", trial_id=0, max_views=3)
        assert res.views_taken >= 2
        assert res.pos_err_mm < 5.0
        assert res.yaw_err_deg < 1.0
        assert res.final_yaw_sigma_deg > 0.0
        assert res.fused_points > 100
    finally:
        cell.close()
