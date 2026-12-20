#!/usr/bin/env python3
"""True Occlusion-Aware 6-DOF Closed-Loop NBV + Open3D Multi-View Fusion + Point-to-Plane CAD ICP.

Implements the finalized Ch. 4 thesis NBV pipeline inside MuJoCo 4.1:
  1. Realistic Percipio PS800-E1 wrist RGB-D capture from exact calibrated `camera_color_optical_frame`
     with natural Z-buffer occlusion, distance/incidence noise, and 12-deg coaxial metallic glare dropouts;
  2. Multi-view point cloud fusion (`/scene/fused_cloud` equivalent) + Open3D point-to-plane CAD ICP
     against the real `shielding_module.stl` mesh;
  3. Exact 6x6 regularized point-to-plane ICP Fisher information matrix H = sum_i w_i J_i^T J_i + lambda I_6
     yielding true 6-DOF covariance, real `yaw_sigma_deg`, and smallest eigenvalue lambda_min;
  4. True online per-step closed-loop view selection across all 5 comparison arms:
     - fixed_station        (real baseline table)
     - visible_area_nbv     (geometric visible area / coverage only)
     - global_nbv_reachable (occlusion + glare + 6-DOF Fisher + IK reachability + motion cost)
     - station_local_nbv    (station-seeded local 6-DOF Fisher optimization within real_strict bounds)
     - dual_cam_free_nbv    (overhead 60 fps USB coarse localization + wrist 6-DOF Fisher NBV on arbitrary poses)
"""

from __future__ import annotations

import math
import pathlib
import sys
import time
from dataclasses import dataclass, field
from typing import Any

import mujoco
import numpy as np
import open3d as o3d
from scipy.spatial.transform import Rotation as R

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from sim_mujoco.geometry_extract import TASK_MESH_DIR, load_cell_configs, pose_to_mat
from sim_mujoco.ik_trajectory import (
    check_real_joint_limits,
    minimum_jerk_trajectory,
    screen_trajectory_for_real,
    solve_site_ik,
)
from sim_mujoco.overhead_vision import OverheadMuJoCoObserver, backproject_mujoco_depth


# ---------------------------------------------------------------------------
# CAD template loader & 6x6 Point-to-Plane Fisher information math
# ---------------------------------------------------------------------------

_CACHED_TEMPLATE: tuple[np.ndarray, np.ndarray] | None = None


def load_workpiece_cad_template(n_points: int = 24000) -> tuple[np.ndarray, np.ndarray]:
    """Uniformly sample points + unit outward normals from real shielding_module.stl."""
    global _CACHED_TEMPLATE
    if _CACHED_TEMPLATE is not None and len(_CACHED_TEMPLATE[0]) == n_points:
        return _CACHED_TEMPLATE
    mesh = o3d.io.read_triangle_mesh(str(TASK_MESH_DIR / "shielding_module.stl"))
    mesh.compute_vertex_normals()
    pcd = mesh.sample_points_uniformly(number_of_points=n_points, use_triangle_normal=True)
    pts = np.asarray(pcd.points, dtype=float)
    nrms = np.asarray(pcd.normals, dtype=float)
    norms = np.linalg.norm(nrms, axis=1, keepdims=True)
    nrms = np.divide(nrms, np.maximum(norms, 1e-9))
    _CACHED_TEMPLATE = (pts, nrms)
    return pts, nrms


def compute_point_to_plane_fisher_6x6(
    points_world: np.ndarray,
    normals_world: np.ndarray,
    center_world: np.ndarray,
    *,
    sigma_m: float = 0.003,
    weights: np.ndarray | None = None,
    reg_pos: float = 1e2,
    reg_rot: float = 1e1,
) -> tuple[np.ndarray, np.ndarray, float, float, float]:
    """Compute exact 6x6 point-to-plane ICP Fisher matrix H and covariance Sigma = H^-1.

    State vector delta_xi = [dt_x, dt_y, dt_z, dw_x, dw_y, dw_z] (world translation m, world rotation rad).
    Residual r_i = n_i^T (p_i - q_i) has Jacobian J_i = [n_i^T, ((p_i - c) x n_i)^T].
    Returns (H_6x6, cov_6x6, pos_sigma_mm, yaw_sigma_deg, lambda_min).
    """
    H = np.diag([reg_pos, reg_pos, reg_pos, reg_rot, reg_rot, reg_rot]).astype(float)
    if len(points_world) > 0:
        rel = points_world - center_world[None, :]
        cross = np.cross(rel, normals_world)
        J = np.hstack([normals_world, cross])  # (N, 6)
        inv_var = 1.0 / (max(sigma_m, 1e-4) ** 2)
        if weights is not None:
            w = np.asarray(weights, dtype=float)[:, None]
            H = H + inv_var * (J.T @ (w * J))
        else:
            H = H + inv_var * (J.T @ J)

    cov = np.linalg.inv(H)
    pos_sigma_mm = float(math.sqrt(max(0.0, float(np.trace(cov[:3, :3])))) * 1000.0)
    yaw_sigma_deg = float(math.degrees(math.sqrt(max(0.0, float(cov[5, 5])))))
    eigvals = np.linalg.eigvalsh(H)
    lambda_min = float(eigvals[0])
    return H, cov, pos_sigma_mm, yaw_sigma_deg, lambda_min


def predict_view_visibility_and_fisher(
    cam_pos: np.ndarray,
    cam_rot_ros: np.ndarray,
    est_mod_pos: np.ndarray,
    est_mod_rot: np.ndarray,
    template_pts: np.ndarray,
    template_nrms: np.ndarray,
    *,
    fov_h_deg: float = 68.98,
    fov_v_deg: float = 54.0,
    min_range_m: float = 0.25,
    max_range_m: float = 1.45,
    glare_angle_deg: float = 12.0,
    max_incidence_deg: float = 72.0,
    sigma_depth_m: float = 0.003,
) -> tuple[np.ndarray, float, np.ndarray]:
    """Predict visible CAD template indices, glare-attenuated visible area score, and 6x6 Fisher increment."""
    pts_w = (est_mod_rot @ template_pts.T).T + est_mod_pos
    nrms_w = (est_mod_rot @ template_nrms.T).T
    center_w = pts_w.mean(axis=0)

    # Transform to ROS camera optical frame (+Z forward, +X right, +Y down)
    p_cam = (cam_rot_ros.T @ (pts_w - cam_pos).T).T
    z = p_cam[:, 2]
    in_range = (z >= min_range_m) & (z <= max_range_m)
    tan_h = math.tan(math.radians(0.5 * fov_h_deg))
    tan_v = math.tan(math.radians(0.5 * fov_v_deg))
    in_fov = in_range & (np.abs(p_cam[:, 0]) <= z * tan_h) & (np.abs(p_cam[:, 1]) <= z * tan_v)

    # Viewing ray from surface point toward camera
    to_cam = cam_pos[None, :] - pts_w
    dist = np.linalg.norm(to_cam, axis=1)
    ray_dir = to_cam / np.maximum(dist[:, None], 1e-9)
    cos_inc = np.sum(nrms_w * ray_dir, axis=1)

    cos_max_inc = math.cos(math.radians(max_incidence_deg))
    cos_glare = math.cos(math.radians(glare_angle_deg))

    # Front-facing & within valid incidence angle
    vis_mask = in_fov & (cos_inc >= cos_max_inc)
    # Coaxial metallic glare dropout model: within 12 deg of normal, weight drops to 0.20 (80% glare dropout!)
    glare_weight = np.where(cos_inc >= cos_glare, 0.20, 1.0)
    # Distance + oblique incidence precision weighting (mirrors real structured-light PS800-E1)
    geom_weight = np.clip(cos_inc, 0.1, 1.0) / np.maximum(dist, 0.30) ** 2
    weights = glare_weight * geom_weight

    vis_idx = np.nonzero(vis_mask)[0]
    area_score = float(np.sum(glare_weight[vis_idx] * np.clip(cos_inc[vis_idx], 0.0, 1.0)))

    if len(vis_idx) < 10:
        return vis_idx, 0.0, np.zeros((6, 6), dtype=float)

    # Subsample slightly for fast candidate evaluation (<1.5 ms per candidate)
    sub = vis_idx[::3]
    rel = pts_w[sub] - center_w[None, :]
    n_sub = nrms_w[sub]
    J = np.hstack([n_sub, np.cross(rel, n_sub)])
    w_sub = weights[sub][:, None] * 3.0  # compensate stride=3
    inv_var = 1.0 / (sigma_depth_m ** 2)
    dH = inv_var * (J.T @ (w_sub * J))
    return vis_idx, area_score, dH


# ---------------------------------------------------------------------------
# Camera look-at + TCP pose computation via calibrated hand-eye T_tcp_cam
# ---------------------------------------------------------------------------

def look_at_optical_rot(cam_pos: np.ndarray, target_pos: np.ndarray) -> np.ndarray:
    """Build ROS optical-frame rotation matrix (+Z toward target, +Y down, +X right)."""
    fwd = target_pos - cam_pos
    fwd = fwd / max(float(np.linalg.norm(fwd)), 1e-9)
    world_up = np.array([0.0, 0.0, 1.0])
    if abs(float(np.dot(fwd, world_up))) > 0.96:
        world_up = np.array([1.0, 0.0, 0.0])
    right = np.cross(fwd, world_up)
    right /= max(float(np.linalg.norm(right)), 1e-9)
    down = np.cross(fwd, right)
    return np.column_stack([right, down, fwd])


@dataclass
class ViewCandidate6D:
    label: str
    cam_pos: np.ndarray
    cam_rot_ros: np.ndarray
    tcp_pos: np.ndarray
    tcp_rot: np.ndarray
    q_ik: np.ndarray
    in_real_limits: bool
    azimuth_deg: float
    elevation_deg: float
    radius_m: float


def generate_reachable_view_pool(
    cell,
    target_center: np.ndarray,
    q_seed: np.ndarray,
    *,
    mode: str = "sim_relaxed",
    azimuths_deg: tuple[float, ...] = (-150, -120, -90, -60, -30, 0, 30, 60, 90, 120, 150, 180),
    elevations_deg: tuple[float, ...] = (25.0, 42.0, 60.0),
    radii_m: tuple[float, ...] = (0.55, 0.72),
    max_candidates: int = 36,
) -> list[ViewCandidate6D]:
    """Generate target-centered hemisphere views and filter via continuous MuJoCo IK."""
    handeye = cell.cfgs["handeye"]
    T_tcp_cam = np.array(handeye["T_tcp_cam"], dtype=float)
    T_cam_tcp = np.linalg.inv(T_tcp_cam)

    pool: list[ViewCandidate6D] = []
    idx = 0
    for rad in radii_m:
        for elev in elevations_deg:
            el_r = math.radians(elev)
            for az in azimuths_deg:
                az_r = math.radians(az)
                cam_pos = target_center + np.array([
                    rad * math.cos(el_r) * math.cos(az_r),
                    rad * math.cos(el_r) * math.sin(az_r),
                    rad * math.sin(el_r),
                ])
                if cam_pos[2] < 0.25 or cam_pos[2] > 1.25:
                    continue
                cam_rot = look_at_optical_rot(cam_pos, target_center)
                T_w_cam = np.eye(4)
                T_w_cam[:3, :3] = cam_rot
                T_w_cam[:3, 3] = cam_pos
                T_w_tcp = T_w_cam @ T_cam_tcp
                ik = solve_site_ik(cell.model, T_w_tcp[:3, 3], T_w_tcp[:3, :3], q_init=q_seed, mode=mode, max_iter=45)
                if not ik.success or ik.wrist_flipped:
                    continue
                pool.append(
                    ViewCandidate6D(
                        label=f"v_{idx:02d}_r{int(rad*100)}_e{int(elev)}_a{int(az)}",
                        cam_pos=cam_pos,
                        cam_rot_ros=cam_rot,
                        tcp_pos=T_w_tcp[:3, 3].copy(),
                        tcp_rot=T_w_tcp[:3, :3].copy(),
                        q_ik=ik.q.copy(),
                        in_real_limits=ik.in_real_limits,
                        azimuth_deg=float(az),
                        elevation_deg=float(elev),
                        radius_m=float(rad),
                    )
                )
                idx += 1
                if len(pool) >= max_candidates:
                    return pool
    return pool


# ---------------------------------------------------------------------------
# Realistic Wrist RGB-D Capture + Open3D Multi-View Fusion + Point-to-Plane ICP
# ---------------------------------------------------------------------------

def capture_workpiece_cloud_wrist(
    cell,
    *,
    width: int = 320,
    height: int = 240,
    glare_angle_deg: float = 12.0,
    depth_noise_m: float = 0.0025,
    rng: np.random.Generator | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    """Capture occluded wrist RGB-D point cloud of shielding_module with coaxial metallic glare dropouts."""
    rng = rng or np.random.default_rng(0)
    frame = cell.render_camera("wrist_rgbd", width=width, height=height, return_depth=True, return_seg=True)
    depth = frame["depth"].copy()
    seg = frame["seg"]  # (H, W, 2): [:,:,0] = obj_id, [:,:,1] = obj_type

    # Identify pixels belonging to shielding_module geom (clean equivalent of YOLO-seg workpiece mask!)
    mod_gid = cell.model.geom("shielding_module_visual").id
    mask = (seg[:, :, 0] == mod_gid) & (seg[:, :, 1] == int(mujoco.mjtObj.mjOBJ_GEOM))

    if depth_noise_m > 0.0:
        depth = depth + rng.normal(0.0, depth_noise_m, size=depth.shape)

    pts_w, u_v, v_v = backproject_mujoco_depth(cell.model, cell.data, "wrist_rgbd", depth, stride=1)
    pix_mask = mask[v_v.astype(int), u_v.astype(int)]
    mod_pts = pts_w[pix_mask]
    if len(mod_pts) < 30:
        return np.zeros((0, 3)), np.zeros((0, 3))

    # Estimate surface normals via Open3D and orient toward camera to simulate 12-deg coaxial metallic glare!
    cam_pos, _ = cell.get_camera_optical_pose()
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(mod_pts)
    pcd = pcd.voxel_down_sample(voxel_size=0.005)
    if len(pcd.points) < 25:
        return np.zeros((0, 3)), np.zeros((0, 3))
    pcd.estimate_normals(search_param=o3d.geometry.KDTreeSearchParamHybrid(radius=0.03, max_nn=20))
    pcd.orient_normals_towards_camera_location(camera_location=cam_pos)

    pts = np.asarray(pcd.points, dtype=float)
    nrms = np.asarray(pcd.normals, dtype=float)

    # Apply coaxial metallic glare dropouts (when viewing ray is within 12 deg of normal, drop 70% of pixels!)
    to_cam = cam_pos[None, :] - pts
    to_cam /= np.maximum(np.linalg.norm(to_cam, axis=1, keepdims=True), 1e-9)
    cos_inc = np.sum(nrms * to_cam, axis=1)
    in_glare = cos_inc >= math.cos(math.radians(glare_angle_deg))
    keep = (~in_glare) | (rng.random(len(pts)) > 0.70)
    return pts[keep], nrms[keep]


def run_open3d_cad_icp(
    fused_pts: np.ndarray,
    fused_nrms: np.ndarray,
    init_pos: np.ndarray,
    init_rot: np.ndarray,
    template_pts: np.ndarray,
    template_nrms: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, float, float, float, np.ndarray]:
    """Run Open3D point-to-plane CAD ICP and compute exact 6x6 Fisher uncertainty metrics."""
    if len(fused_pts) < 30:
        H, _, pos_sig, yaw_sig, lmin = compute_point_to_plane_fisher_6x6(
            np.zeros((0, 3)), np.zeros((0, 3)), init_pos
        )
        return init_pos.copy(), init_rot.copy(), pos_sig, yaw_sig, lmin, H

    src = o3d.geometry.PointCloud()
    src.points = o3d.utility.Vector3dVector(fused_pts)
    src.normals = o3d.utility.Vector3dVector(fused_nrms)

    tgt = o3d.geometry.PointCloud()
    tgt.points = o3d.utility.Vector3dVector(template_pts)
    tgt.normals = o3d.utility.Vector3dVector(template_nrms)

    # IMPORTANT: Register observed partial cloud (source) -> complete CAD template (target)
    # so unseen back faces of the CAD never pull the estimate off the observed surface!
    # If p_world = T_w_mod @ p_cad, then p_cad = inv(T_w_mod) @ p_world.
    T_w_mod_init = np.eye(4)
    T_w_mod_init[:3, :3] = init_rot
    T_w_mod_init[:3, 3] = init_pos
    T_mod_w_init = np.linalg.inv(T_w_mod_init)

    # Multi-hypothesis coarse-to-fine point-to-plane ICP with normal-consistency scoring:
    # Because the shielding module is a thin plate (~76 mm thick along local Y), a wide L2 radius
    # without normal sign gating can snap front-face observations onto the opposite back face.
    # Testing 3 local-Y hypotheses (0, ±45 mm) and scoring by normal-consistent inliers (dot(n_s, n_t) > 0.35)
    # eliminates front/back thin-plate local minima while preserving wide-basin convergence.
    loss_mid = o3d.pipelines.registration.HuberLoss(k=0.015)
    loss_fine = o3d.pipelines.registration.TukeyLoss(k=0.005)
    tgt_tree = o3d.geometry.KDTreeFlann(tgt)
    src_pts_np = np.asarray(src.points, dtype=float)
    src_nrms_np = np.asarray(src.normals, dtype=float)
    tgt_pts_np = np.asarray(tgt.points, dtype=float)
    tgt_nrms_np = np.asarray(tgt.normals, dtype=float)
    eval_stride = max(1, len(src_pts_np) // 350)
    sp_sub = src_pts_np[::eval_stride]
    sn_sub = src_nrms_np[::eval_stride]

    def _run_three_stage(T_init: np.ndarray, r1: float) -> np.ndarray:
        r_1 = o3d.pipelines.registration.registration_icp(
            src, tgt, max_correspondence_distance=r1, init=T_init,
            estimation_method=o3d.pipelines.registration.TransformationEstimationPointToPlane(),
            criteria=o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=35),
        )
        r_2 = o3d.pipelines.registration.registration_icp(
            src, tgt, max_correspondence_distance=0.035, init=r_1.transformation,
            estimation_method=o3d.pipelines.registration.TransformationEstimationPointToPlane(loss_mid),
            criteria=o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=40),
        )
        r_3 = o3d.pipelines.registration.registration_icp(
            src, tgt, max_correspondence_distance=0.012, init=r_2.transformation,
            estimation_method=o3d.pipelines.registration.TransformationEstimationPointToPlane(loss_fine),
            criteria=o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=50),
        )
        return r_3.transformation

    def _score_normal_consistent(T_mod_w: np.ndarray) -> float:
        R = T_mod_w[:3, :3]
        t = T_mod_w[:3, 3]
        pts_m = sp_sub @ R.T + t[None, :]
        nrm_m = sn_sub @ R.T
        good = 0
        dist_sum = 0.0
        for p, n in zip(pts_m, nrm_m):
            k, idx, d2 = tgt_tree.search_knn_vector_3d(p, 1)
            if k > 0 and d2[0] < 0.010 * 0.010:
                if float(np.dot(n, tgt_nrms_np[idx[0]])) > 0.35:
                    good += 1
                    dist_sum += math.sqrt(d2[0])
        if good == 0:
            return -1e6
        return float(good) - 120.0 * (dist_sum / good)

    best_T = None
    best_score = -1e9
    for dy, r1 in ((0.0, 0.08), (0.0, 0.14), (0.045, 0.08), (-0.045, 0.08)):
        T_try = T_mod_w_init.copy()
        T_try[1, 3] += dy
        T_sol = _run_three_stage(T_try, r1)
        sc = _score_normal_consistent(T_sol)
        if sc > best_score:
            best_score = sc
            best_T = T_sol

    T_w_mod_est = np.linalg.inv(best_T)
    est_pos = T_w_mod_est[:3, 3].copy()
    est_rot = T_w_mod_est[:3, :3].copy()

    # Effective per-voxel sigma accounts for local spatial correlation (~4x single-pixel sigma)
    center_w = fused_pts.mean(axis=0)
    H, _, pos_sig_mm, yaw_sig_deg, lmin = compute_point_to_plane_fisher_6x6(
        fused_pts, fused_nrms, center_w, sigma_m=0.012
    )
    return est_pos, est_rot, pos_sig_mm, yaw_sig_deg, lmin, H


# ---------------------------------------------------------------------------
# Online Closed-Loop NBV Episode Runner (All 5 Arms)
# ---------------------------------------------------------------------------

@dataclass
class NBVEpisodeResult:
    arm: str
    trial_id: int
    views_taken: int
    pos_err_mm: float
    rot_err_deg: float
    yaw_err_deg: float
    final_pos_sigma_mm: float
    final_yaw_sigma_deg: float
    final_lambda_min: float
    fused_points: int
    sim_motion_time_s: float
    real_strict_all_views: bool
    termination_reason: str
    est_pos: list[float]
    est_quat_xyzw: list[float]


def run_nbv_episode(
    cell,
    arm: str,
    trial_id: int,
    *,
    max_views: int = 3,
    target_pos_sigma_mm: float = 0.8,
    target_yaw_sigma_deg: float = 0.25,
    transit_vmax_rad_s: float = 0.60,
    rng_seed: int = 2026,
    animate_views: bool = False,
    on_view_step=None,
) -> NBVEpisodeResult:
    """Execute one complete online closed-loop perception episode in MuJoCo 4.1."""
    rng = np.random.default_rng(rng_seed + trial_id * 37)
    tpl_pts, tpl_nrms = load_workpiece_cad_template(24000)
    true_pos, true_rot = cell.get_workpiece_pose()

    # Step 0: Initial coarse pose prior
    # - dual_cam_free_nbv uses the 60 fps overhead USB camera (works for arbitrary placement/yaw!)
    # - single-camera arms start from nominal table reference pose + coarse prior uncertainty
    if arm == "dual_cam_free_nbv":
        oh = OverheadMuJoCoObserver(cell)
        coarse = oh.estimate_workpiece_coarse()
        if coarse.found:
            est_pos = coarse.origin_world_m.copy()
            est_rot = coarse.rot_world_mod.copy()
        else:
            est_pos = cell.workpiece_init_xyz.copy()
            est_rot = R.from_euler("xyz", [math.pi, 0.0, 2.936]).as_matrix()
    else:
        est_pos = cell.workpiece_init_xyz.copy()
        est_rot = R.from_euler("xyz", [math.pi, 0.0, 2.936]).as_matrix()

    est_center = (est_rot @ np.array([-0.2085, 0.0634, -0.0184])) + est_pos
    q_cur = cell.get_arm_joints()

    # Build reachable view pool around current coarse target estimate
    ik_mode = "real_strict" if arm in ("fixed_station", "station_local_nbv") else "sim_relaxed"
    if arm == "fixed_station":
        # Real-baseline discrete station candidates (narrow fixed elevation & front azimuths)
        pool = generate_reachable_view_pool(
            cell, est_center, q_cur, mode="real_strict",
            azimuths_deg=(-120.0, -90.0, -60.0),
            elevations_deg=(45.0,),
            radii_m=(0.68,),
            max_candidates=6,
        )
    elif arm == "station_local_nbv":
        # Station-seeded constrained local 6-DOF search pool within real_strict bounds
        pool = generate_reachable_view_pool(
            cell, est_center, q_cur, mode="real_strict",
            azimuths_deg=(-145.0, -120.0, -95.0, -70.0, -45.0, -20.0),
            elevations_deg=(30.0, 48.0, 62.0),
            radii_m=(0.56, 0.70),
            max_candidates=28,
        )
    else:
        pool = generate_reachable_view_pool(
            cell, est_center, q_cur, mode="sim_relaxed",
            azimuths_deg=(-155.0, -125.0, -95.0, -65.0, -35.0, -5.0, 25.0, 55.0),
            elevations_deg=(28.0, 45.0, 62.0),
            radii_m=(0.54, 0.70),
            max_candidates=36,
        )

    fused_pts = np.zeros((0, 3), dtype=float)
    fused_nrms = np.zeros((0, 3), dtype=float)
    H_cur = np.diag([1e2, 1e2, 1e2, 1e1, 1e1, 1e1]).astype(float)
    visited: set[str] = set()
    covered_tpl = np.zeros(len(tpl_pts), dtype=bool)
    total_motion_s = 0.0
    all_real_strict = True
    term_reason = "MAX_VIEWS"
    pos_sig_mm = 99.0
    yaw_sig_deg = 99.0
    lmin = 0.0

    for view_i in range(max_views):
        # Online per-step view selection using CURRENT est_pos/est_rot & H_cur!
        best_cand: ViewCandidate6D | None = None
        best_score = -1e18
        best_vis = np.zeros(0, dtype=int)

        if arm == "fixed_station":
            rem = [c for c in pool if c.label not in visited]
            if rem:
                best_cand = rem[0]
        else:
            logdet_cur = float(np.linalg.slogdet(H_cur)[1])
            for cand in pool:
                if cand.label in visited:
                    continue
                vis_idx, area_score, dH = predict_view_visibility_and_fisher(
                    cand.cam_pos, cand.cam_rot_ros, est_pos, est_rot, tpl_pts, tpl_nrms
                )
                motion_cost = float(np.linalg.norm(cand.q_ik - q_cur))
                if arm == "visible_area_nbv":
                    # Pure geometric new visible area (ignores 6-DOF Fisher / yaw conditioning)
                    new_area = float(np.sum(~covered_tpl[vis_idx])) if len(vis_idx) else 0.0
                    score = new_area - 15.0 * motion_cost
                else:
                    # True occlusion/glare-aware 6-DOF D-optimal Fisher information gain - motion cost
                    H_post = H_cur + dH
                    logdet_post = float(np.linalg.slogdet(H_post)[1])
                    info_gain = logdet_post - logdet_cur
                    # Bonus for raising smallest Fisher eigenvalue (prevents yaw degeneracy!)
                    lmin_gain = math.log(max(float(np.linalg.eigvalsh(H_post)[0]), 1.0))
                    score = info_gain + 0.35 * lmin_gain - 0.15 * motion_cost
                if score > best_score:
                    best_score = score
                    best_cand = cand
                    best_vis = vis_idx

        if best_cand is None:
            term_reason = "NO_CANDIDATES"
            break

        visited.add(best_cand.label)
        if len(best_vis):
            covered_tpl[best_vis] = True

        # Execute fast smooth S-curve joint motion to selected view (screen against real_strict!)
        traj, dur = minimum_jerk_trajectory(q_cur, best_cand.q_ik, max_joint_speed_rad_s=transit_vmax_rad_s, dt=cell.dt)
        scr = screen_trajectory_for_real(cell.model, traj, cell.dt, speed_cap_rad_s=max(transit_vmax_rad_s, 0.65))
        if not scr.passed or not best_cand.in_real_limits:
            all_real_strict = False
        if animate_views and on_view_step is not None:
            stride = max(1, len(traj) // 24)
            for k in range(0, len(traj), stride):
                cell.set_arm_joints_immediate(traj[k], finger_q_m=0.0)
                on_view_step(cell, {"phase": "nbv:workpiece", "view_idx": view_i + 1, "label": best_cand.label})
            cell.set_arm_joints_immediate(best_cand.q_ik, finger_q_m=0.0)
            on_view_step(cell, {"phase": "measure:workpiece_fine", "view_idx": view_i + 1, "label": best_cand.label})
        else:
            cell.set_arm_joints_immediate(best_cand.q_ik, finger_q_m=0.0)
        q_cur = best_cand.q_ik.copy()
        total_motion_s += dur + 0.25  # +0.25 s camera settle + capture

        # Capture occluded wrist RGB-D cloud with 12-deg glare dropouts & fuse!
        pts_v, nrms_v = capture_workpiece_cloud_wrist(cell, rng=rng)
        if len(pts_v) > 0:
            fused_pts = np.vstack([fused_pts, pts_v]) if len(fused_pts) else pts_v
            fused_nrms = np.vstack([fused_nrms, nrms_v]) if len(fused_nrms) else nrms_v
            # Voxel fuse multi-view cloud
            pcd_f = o3d.geometry.PointCloud()
            pcd_f.points = o3d.utility.Vector3dVector(fused_pts)
            pcd_f.normals = o3d.utility.Vector3dVector(fused_nrms)
            pcd_f = pcd_f.voxel_down_sample(voxel_size=0.005)
            fused_pts = np.asarray(pcd_f.points, dtype=float)
            fused_nrms = np.asarray(pcd_f.normals, dtype=float)

        # Online Open3D Point-to-Plane CAD ICP update -> updates est_pos, est_rot, and 6x6 Fisher H_cur!
        est_pos, est_rot, pos_sig_mm, yaw_sig_deg, lmin, H_cur = run_open3d_cad_icp(
            fused_pts, fused_nrms, est_pos, est_rot, tpl_pts, tpl_nrms
        )

        # Online convergence stopping criterion: require >=2 distinct orthogonal-informative views
        # AND tight 6-DOF Fisher conditioning (both pos_sigma and yaw_sigma and lambda_min!)
        if (
            arm != "fixed_station"
            and view_i >= 1
            and pos_sig_mm <= target_pos_sigma_mm
            and yaw_sig_deg <= target_yaw_sigma_deg
            and lmin >= 8000.0
        ):
            term_reason = "CONVERGED_6DOF_SIGMA"
            break

    # Ground-truth localization error vs actual MuJoCo shielding_module pose!
    pos_err_mm = float(np.linalg.norm(est_pos - true_pos) * 1000.0)
    R_err = true_rot.T @ est_rot
    rot_err_deg = float(math.degrees(R.from_matrix(R_err).magnitude()))
    # Yaw error around world Z axis
    e_true = R.from_matrix(true_rot).as_euler("zyx", degrees=True)[0]
    e_est = R.from_matrix(est_rot).as_euler("zyx", degrees=True)[0]
    yaw_err_deg = abs(((e_est - e_true + 180.0) % 360.0) - 180.0)

    return NBVEpisodeResult(
        arm=arm,
        trial_id=trial_id,
        views_taken=len(visited),
        pos_err_mm=round(pos_err_mm, 3),
        rot_err_deg=round(rot_err_deg, 3),
        yaw_err_deg=round(yaw_err_deg, 3),
        final_pos_sigma_mm=round(pos_sig_mm, 3),
        final_yaw_sigma_deg=round(yaw_sig_deg, 4),
        final_lambda_min=round(lmin, 1),
        fused_points=int(len(fused_pts)),
        sim_motion_time_s=round(total_motion_s, 2),
        real_strict_all_views=all_real_strict,
        termination_reason=term_reason,
        est_pos=[round(float(v), 6) for v in est_pos],
        est_quat_xyzw=[round(float(v), 6) for v in R.from_matrix(est_rot).as_quat()],
    )
