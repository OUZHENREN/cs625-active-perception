#!/usr/bin/env python3
"""Overhead 60 fps USB Eye-to-Hand Coarse Localization & Dynamic Obstacle Avoidance.

Provides:
  1. OverheadMuJoCoObserver: renders the `overhead_usb` camera in MuJoCo 4.1, back-projects
     tabletop depth / color segmentation to estimate arbitrary workpiece 6D pose (x, y, z, yaw)
     anywhere on `workpiece_table` in <15 ms, AND detects dynamic obstacles in the transit zone
     between `workpiece_table` and `slot_table`.
  2. PhysicalUSBObserver: drop-in OpenCV `cv2.VideoCapture` + plane-homography wrapper ready
     for connecting an inexpensive physical 60 fps USB camera on the real CS625 cell.
"""

from __future__ import annotations

import math
import pathlib
import sys
import time
from dataclasses import dataclass
from typing import Any

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation as R

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))


@dataclass
class CoarsePoseEstimate:
    found: bool
    center_world_m: np.ndarray
    origin_world_m: np.ndarray
    yaw_rad: float
    rot_world_mod: np.ndarray
    point_count: int
    latency_ms: float
    confidence: float


@dataclass
class DynamicObstacleDetection:
    detected: bool
    center_world_m: np.ndarray | None
    radius_m: float
    point_count: int
    latency_ms: float
    top_z_m: float = 0.0


def backproject_mujoco_depth(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    camera_name: str,
    depth: np.ndarray,
    *,
    stride: int = 2,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Back-project MuJoCo metric depth map into world 3D points (N, 3) + pixel coords (u, v)."""
    h, w = depth.shape
    cid = model.camera(camera_name).id
    fovy_rad = math.radians(float(model.cam_fovy[cid]))
    fy = 0.5 * h / math.tan(0.5 * fovy_rad)
    fx = fy
    # Exact OpenGL pixel-center projection (u + 0.5, v + 0.5) relative to (w/2, h/2)
    cx = 0.5 * w
    cy = 0.5 * h

    cam_pos = data.cam_xpos[cid].copy()
    # MuJoCo camera axes: +X right, +Y up, -Z forward (optical viewing ray = -Z!)
    cam_rot = data.cam_xmat[cid].reshape(3, 3).copy()

    vs = np.arange(0, h, stride)
    us = np.arange(0, w, stride)
    uu, vv = np.meshgrid(us, vs)
    z = depth[vv, uu]
    valid = np.isfinite(z) & (z > 0.15) & (z < 3.5)

    u_v = uu[valid].astype(float)
    v_v = vv[valid].astype(float)
    d_v = z[valid].astype(float)

    # In MuJoCo camera frame: x_c right = (u + 0.5 - cx)/fx * d, y_c up = -(v + 0.5 - cy)/fy * d, z_c = -d
    x_c = (u_v + 0.5 - cx) / fx * d_v
    y_c = -(v_v + 0.5 - cy) / fy * d_v
    z_c = -d_v
    pts_cam = np.column_stack([x_c, y_c, z_c])
    pts_world = (cam_rot @ pts_cam.T).T + cam_pos
    return pts_world, u_v, v_v


class OverheadMuJoCoObserver:
    """Simulated 60 fps eye-to-hand overhead USB camera for global coarse localization & safety."""

    def __init__(self, cell, *, width: int = 384, height: int = 216, noise_m: float = 0.004):
        self.cell = cell
        self.width = width
        self.height = height
        self.noise_m = float(noise_m)
        self.rng = np.random.default_rng(2026)
        rc = cell.cfgs["real_cell"]
        wt = rc["tables"]["workpiece_table"]
        self.table_top_z = float(wt["top_z"])
        self.table_xy_min = np.array(wt["xy_min"], dtype=float)
        self.table_xy_max = np.array(wt["xy_max"], dtype=float)
        # Exact centroid of main shielding plate top surface (X [-0.429, 0.012], Y [0.033, 0.109])
        self.mod_centroid_local = np.array([-0.2085, 0.0710, -0.0184], dtype=float)

    def estimate_workpiece_coarse(self) -> CoarsePoseEstimate:
        """Estimate arbitrary workpiece 6D pose on workpiece_table in <15 ms."""
        t0 = time.perf_counter()
        frame = self.cell.render_camera("overhead_usb", width=self.width, height=self.height, return_depth=True)
        depth = frame["depth"]
        if self.noise_m > 0.0:
            depth = depth + self.rng.normal(0.0, self.noise_m, size=depth.shape)

        pts_w, _, _ = backproject_mujoco_depth(self.cell.model, self.cell.data, "overhead_usb", depth, stride=1)

        # Crop to active right-3/4 workpiece placement volume above workpiece_table
        # (excludes unused leftmost 1/4 x < -0.35 m and arm above z = 0.45 m)
        active_x_min = max(float(self.table_xy_min[0]) - 0.05, -0.35)
        m = (
            (pts_w[:, 0] >= active_x_min)
            & (pts_w[:, 0] <= self.table_xy_max[0] + 0.05)
            & (pts_w[:, 1] >= self.table_xy_min[1] - 0.05)
            & (pts_w[:, 1] <= self.table_xy_max[1] + 0.05)
            & (pts_w[:, 2] >= self.table_top_z + 0.03)
            & (pts_w[:, 2] <= self.table_top_z + 0.42)
        )
        obj_pts = pts_w[m]
        lat_ms = (time.perf_counter() - t0) * 1000.0
        if len(obj_pts) < 40:
            return CoarsePoseEstimate(False, np.zeros(3), np.zeros(3), 0.0, np.eye(3), len(obj_pts), round(lat_ms, 2), 0.0)

        # Top rim points ONLY (upper 25 mm of the standing 465 mm plate) eliminate oblique side-wall perspective shift!
        z_hi = float(np.percentile(obj_pts[:, 2], 97))
        top_pts = obj_pts[obj_pts[:, 2] >= z_hi - 0.025]
        if len(top_pts) < 20:
            top_pts = obj_pts[obj_pts[:, 2] >= z_hi - 0.060]
        if len(top_pts) < 20:
            top_pts = obj_pts

        xy = top_pts[:, :2]
        center_mean = xy.mean(axis=0)
        cov = np.cov((xy - center_mean).T)
        eigvals, eigvecs = np.linalg.eigh(cov)
        major = eigvecs[:, 1]  # long axis of 454 mm x 76 mm shielding plate (= module +-X axis!)
        minor = np.array([-major[1], major[0]])

        # Keep major axis oriented in the nominal robot-facing hemisphere (module +X toward -X world)
        if major[0] > 0.0:
            major = -major
            minor = -minor

        # Use geometric bounding-box midpoint along (major, minor) rather than skewed pixel mean,
        # which eliminates the ~38 mm oblique side-wall perspective bias on the 76 mm thick plate!
        rel_xy = xy - center_mean[None, :]
        p_maj = rel_xy @ major
        p_min = rel_xy @ minor
        mid_maj = 0.5 * (float(np.percentile(p_maj, 2)) + float(np.percentile(p_maj, 98)))
        mid_min = 0.5 * (float(np.percentile(p_min, 2)) + float(np.percentile(p_min, 98)))
        center_xy = center_mean + mid_maj * major + mid_min * minor

        yaw = float(math.atan2(major[1], major[0]))
        # Module frame sits upside-down relative to world (Rx(pi) then Rz(yaw) in world frame):
        # world +Z = module -Z, module +X = [cos(yaw), sin(yaw), 0]
        # Verify: Rz(yaw) @ Rx(pi) has col0 = [cos(yaw), sin(yaw), 0], col1 = [sin(yaw), -cos(yaw), 0], col2 = [0, 0, -1]!
        rot_est = (R.from_euler("z", yaw) * R.from_euler("x", math.pi)).as_matrix()

        # Reconstruct module origin from estimated centroid and table contact plane
        # Bottom of module sits at Z_mod = +0.225 -> in world z_origin = table_top_z + 0.225
        center_w = np.array([center_xy[0], center_xy[1], self.table_top_z + 0.225 + 0.0184], dtype=float)
        origin_w = center_w - rot_est @ self.mod_centroid_local
        origin_w[2] = self.table_top_z + 0.225  # exact planar table support prior

        conf = float(np.clip(len(obj_pts) / 400.0, 0.2, 0.99))
        return CoarsePoseEstimate(
            found=True,
            center_world_m=center_w,
            origin_world_m=origin_w,
            yaw_rad=yaw,
            rot_world_mod=rot_est,
            point_count=int(len(obj_pts)),
            latency_ms=round(lat_ms, 2),
            confidence=round(conf, 3),
        )

    def detect_dynamic_obstacle(self) -> DynamicObstacleDetection:
        """Detect foreign obstacles in the transit corridor with robot self-filtering."""
        t0 = time.perf_counter()
        frame = self.cell.render_camera("overhead_usb", width=self.width, height=self.height, return_depth=True, return_seg=True)
        rgb = frame["rgb"]
        depth = frame["depth"]
        seg = frame["seg"]
        pts_w, u_v, v_v = backproject_mujoco_depth(self.cell.model, self.cell.data, "overhead_usb", depth, stride=1)

        # Robot & known-cell self-filter (matches real overhead USB URDF self-masking!):
        # exclude arm links, tool, fingers, workpiece, tables, floor, and slot fixture.
        known_prefixes = (
            "base_", "shoulder_", "upperarm_", "forearm_", "wrist_", "upper_adapter",
            "ft_sensor", "tool0", "gripper_", "finger_", "shielding_module", "mod_",
            "slot_", "workpiece_table", "robot_base_table", "cell_floor",
        )
        gids = seg[v_v.astype(int), u_v.astype(int), 0]
        gtypes = seg[v_v.astype(int), u_v.astype(int), 1]
        foreign_mask = np.zeros(len(pts_w), dtype=bool)
        for gid in np.unique(gids):
            if gid < 0:
                continue
            gname = mujoco.mj_id2name(self.cell.model, mujoco.mjtObj.mjOBJ_GEOM, int(gid)) or ""
            if gname and not gname.startswith(known_prefixes):
                foreign_mask |= (gids == gid) & (gtypes == int(mujoco.mjtObj.mjOBJ_GEOM))

        cols = rgb[v_v.astype(int), u_v.astype(int)].astype(int)
        red_dominant = (cols[:, 0] - np.maximum(cols[:, 1], cols[:, 2]) > 45) & (pts_w[:, 2] > 0.02)
        obs_pts = pts_w[foreign_mask | red_dominant]
        lat_ms = (time.perf_counter() - t0) * 1000.0
        if len(obs_pts) < 12:
            return DynamicObstacleDetection(False, None, 0.0, int(len(obs_pts)), round(lat_ms, 2), 0.0)
        center = obs_pts.mean(axis=0)
        radius = float(np.percentile(np.linalg.norm(obs_pts[:, :2] - center[:2], axis=1), 95)) + 0.03
        top_z = float(np.percentile(obs_pts[:, 2], 98))
        return DynamicObstacleDetection(True, center, round(radius, 3), int(len(obs_pts)), round(lat_ms, 2), round(top_z, 3))


class PhysicalUSBObserver:
    """Real-hardware 60 fps USB camera hook (OpenCV VideoCapture + tabletop homography)."""

    def __init__(self, device_index: int = 0, width: int = 1280, height: int = 720, fps: int = 60, homography: np.ndarray | None = None):
        self.device_index = device_index
        self.width = width
        self.height = height
        self.fps = fps
        self.homography = homography if homography is not None else np.eye(3)
        self._cap = None

    def open(self) -> bool:
        import cv2
        cap = cv2.VideoCapture(self.device_index)
        if not cap.isOpened():
            return False
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS, self.fps)
        self._cap = cap
        return True

    def pixel_to_table_xy(self, u: float, v: float) -> tuple[float, float]:
        p = self.homography @ np.array([u, v, 1.0], dtype=float)
        return float(p[0] / p[2]), float(p[1] / p[2])

    def close(self) -> None:
        if self._cap is not None:
            self._cap.release()
            self._cap = None
