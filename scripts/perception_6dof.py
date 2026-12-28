#!/usr/bin/env python3
"""Unified Placement-Agnostic Full 6-DOF Fast Perception Engine (C++17 OpenMP Batch ICP + RGB Edge Residual).

Replaces the fragile 3-plane RANSAC + upright-only assumption with a single SE(3) solver that handles:
  - Upright workpieces at ANY 360° yaw (including 2-face non-golden views),
  - Lying-flat / side-resting workpieces on the table,
  - Arbitrarily tilted or short-edge-down slots in 3D space.

Pipeline (<60 ms compute on 24 cores):
  1. Generate full 6-DOF candidates: 24 octahedral rotations aligned to 3D PCA principal axes of the
     segmented cloud + support-plane multi-resting seeds + optional soft prior seeds (additive only);
  2. Run C++17 OpenMP `cs625_icp_eval_batch()` in parallel across all candidates (multiscale point-to-plane
     LM-ICP + obs->CAD coverage + RMSE + object-local asymmetric feature coverage);
  3. Score top distinct basins jointly by point-cloud coverage, object-local feature margin (handle/rails),
     physical table non-penetration (never rejecting flat/tilted poses!), and optional RGB Canny
     distance-transform edge residual (px) + silhouette IoU;
  4. Render cyan 3D CAD wireframe overlay + HUD for HMI `03 视觉与孪生` verification.
"""

from __future__ import annotations

import ctypes
import hashlib
import math
import pathlib
import time
from typing import Any

import cv2
import numpy as np
from scipy.spatial.transform import Rotation as R

REPO = pathlib.Path(__file__).resolve().parents[1]
CPP_ICP_LIB_PATH = REPO / "install" / "cs625_target_perception" / "lib" / "libfast_cad_icp_capi.so"

# 12 edges of an axis-aligned 3D bounding box (corner index = sx*4 + sy*2 + sz)
BOX_EDGES = (
    (0, 1), (2, 3), (4, 5), (6, 7),
    (0, 2), (1, 3), (4, 6), (5, 7),
    (0, 4), (1, 5), (2, 6), (3, 7),
)

_LIB = None
_LIB_TRIED = False
_CAD_HANDLE_CACHE: dict[tuple[str, float], int] = {}
_OCTAHEDRAL_24: list[np.ndarray] | None = None


def _octahedral_rotations() -> list[np.ndarray]:
    """All 24 proper signed-axis permutation matrices in SO(3)."""
    global _OCTAHEDRAL_24
    if _OCTAHEDRAL_24 is not None:
        return _OCTAHEDRAL_24
    from itertools import permutations, product
    rots: list[np.ndarray] = []
    eye = np.eye(3)
    for perm in permutations((0, 1, 2)):
        P = eye[:, list(perm)]
        for signs in product((-1.0, 1.0), repeat=3):
            M = P * np.array(signs)[None, :]
            if np.linalg.det(M) > 0.5:
                rots.append(M.copy())
    _OCTAHEDRAL_24 = rots
    return rots


def load_cpp_batch_lib():
    """Load libfast_cad_icp_capi.so with cs625_icp_eval_batch ABI."""
    global _LIB, _LIB_TRIED
    if _LIB_TRIED:
        return _LIB
    _LIB_TRIED = True
    if not CPP_ICP_LIB_PATH.is_file():
        return None
    try:
        lib = ctypes.CDLL(str(CPP_ICP_LIB_PATH))
        c_dbl_p = ctypes.POINTER(ctypes.c_double)
        c_int_p = ctypes.POINTER(ctypes.c_int)
        lib.cs625_icp_create_cad.argtypes = [c_dbl_p, ctypes.c_int, ctypes.c_double]
        lib.cs625_icp_create_cad.restype = ctypes.c_void_p
        if hasattr(lib, "cs625_icp_create_cad_with_normals"):
            lib.cs625_icp_create_cad_with_normals.argtypes = [c_dbl_p, c_dbl_p, ctypes.c_int, ctypes.c_double]
            lib.cs625_icp_create_cad_with_normals.restype = ctypes.c_void_p
        lib.cs625_icp_destroy_cad.argtypes = [ctypes.c_void_p]
        lib.cs625_icp_destroy_cad.restype = None
        lib.cs625_icp_prepare_obs.argtypes = [c_dbl_p, ctypes.c_int, ctypes.c_double, ctypes.c_int]
        lib.cs625_icp_prepare_obs.restype = ctypes.c_void_p
        lib.cs625_icp_destroy_obs.argtypes = [ctypes.c_void_p]
        lib.cs625_icp_destroy_obs.restype = None
        lib.cs625_icp_eval_batch.argtypes = [
            ctypes.c_void_p, ctypes.c_void_p,
            c_dbl_p, ctypes.c_int,
            c_dbl_p, ctypes.c_int,
            ctypes.c_double, ctypes.c_double,
            c_dbl_p, ctypes.c_double,
            c_dbl_p, c_dbl_p, c_dbl_p, c_dbl_p, c_int_p,
        ]
        lib.cs625_icp_eval_batch.restype = ctypes.c_int
        if hasattr(lib, "cs625_icp_polish_rgbd_submm"):
            c_flt_p = ctypes.POINTER(ctypes.c_float)
            lib.cs625_icp_polish_rgbd_submm.argtypes = [
                ctypes.c_void_p,
                c_dbl_p, ctypes.c_int,
                c_dbl_p,
                ctypes.c_double, ctypes.c_double,
                c_flt_p, ctypes.c_int, ctypes.c_int, c_dbl_p, ctypes.c_double,
                c_dbl_p, c_dbl_p, c_dbl_p, c_dbl_p, c_dbl_p, c_dbl_p, c_int_p,
            ]
            lib.cs625_icp_polish_rgbd_submm.restype = ctypes.c_int
        if hasattr(lib, "cs625_icp_remove_table_and_pca"):
            lib.cs625_icp_remove_table_and_pca.argtypes = [
                c_dbl_p, ctypes.c_int, ctypes.c_double, ctypes.c_int,
                c_dbl_p, ctypes.c_int, c_dbl_p, c_dbl_p, c_dbl_p,
            ]
            lib.cs625_icp_remove_table_and_pca.restype = ctypes.c_int
        if hasattr(lib, "cs625_icp_preprocess_cloud"):
            lib.cs625_icp_preprocess_cloud.argtypes = [
                c_dbl_p, ctypes.c_int,
                c_dbl_p,
                ctypes.c_int, ctypes.c_double,
                ctypes.c_double, ctypes.c_double,
                ctypes.c_double, ctypes.c_double, ctypes.c_int,
                c_dbl_p, ctypes.c_int,
                c_dbl_p, c_int_p, c_int_p,
            ]
            lib.cs625_icp_preprocess_cloud.restype = ctypes.c_int
        _LIB = lib
    except Exception:  # noqa: BLE001
        _LIB = None
    return _LIB


def fast_remove_table_and_pca_cpp(
    pts_xyz: np.ndarray,
    *,
    plane_dist_m: float = 0.012,
    ransac_iters: int = 80,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray] | None:
    """C++17 table-plane RANSAC removal + 3D PCA principal axes (<5 ms on 20k pts)."""
    lib = load_cpp_batch_lib()
    if lib is None or not hasattr(lib, "cs625_icp_remove_table_and_pca"):
        return None
    arr = np.ascontiguousarray(pts_xyz, dtype=np.float64).reshape(-1, 3)
    n = int(len(arr))
    if n < 30:
        return None
    c_dbl_p = ctypes.POINTER(ctypes.c_double)
    out_fg = np.empty((n, 3), dtype=np.float64)
    centroid = np.zeros(3, dtype=np.float64)
    pca_rot = np.zeros((3, 3), dtype=np.float64)
    plane = np.zeros(4, dtype=np.float64)
    written = int(lib.cs625_icp_remove_table_and_pca(
        arr.ctypes.data_as(c_dbl_p),
        n,
        float(plane_dist_m),
        int(ransac_iters),
        out_fg.ctypes.data_as(c_dbl_p),
        n,
        centroid.ctypes.data_as(c_dbl_p),
        pca_rot.ctypes.data_as(c_dbl_p),
        plane.ctypes.data_as(c_dbl_p),
    ))
    if written < 20:
        return None
    return out_fg[:written].copy(), centroid.copy(), pca_rot.copy(), plane.copy()


def preprocess_cloud_cpp(
    pts_cam: np.ndarray,
    T_base_cam: np.ndarray,
    *,
    height_prior: float | None = None,
    plane_dist_m: float = 0.010,
    clearance_m: float = 0.020,
    cluster_voxel_m: float = 0.008,
    cluster_eps_m: float = 0.025,
    min_cluster_pts: int = 30,
) -> tuple[np.ndarray, float | None, int, int] | None:
    """Fast C++17 OpenMP table removal + height crop + voxel-hash main-cluster denoise (~12 ms vs 2,170 ms Python)."""
    lib = load_cpp_batch_lib()
    if lib is None or not hasattr(lib, "cs625_icp_preprocess_cloud"):
        return None
    pts = np.ascontiguousarray(pts_cam, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] != 3 or len(pts) < 50:
        return None
    tbc = np.ascontiguousarray(np.asarray(T_base_cam, dtype=np.float64).reshape(16))
    out_buf = np.empty_like(pts)
    out_tz = ctypes.c_double(float("nan"))
    out_tr = ctypes.c_int(0)
    out_dr = ctypes.c_int(0)
    n_out = int(lib.cs625_icp_preprocess_cloud(
        pts.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        int(len(pts)),
        tbc.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        1 if height_prior is not None else 0,
        float(height_prior) if height_prior is not None else 0.0,
        float(plane_dist_m),
        float(clearance_m),
        float(cluster_voxel_m),
        float(cluster_eps_m),
        int(min_cluster_pts),
        out_buf.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        int(len(out_buf)),
        ctypes.byref(out_tz),
        ctypes.byref(out_tr),
        ctypes.byref(out_dr),
    ))
    if n_out <= 0:
        return None
    tz_val = float(out_tz.value)
    table_z = tz_val if math.isfinite(tz_val) else None
    return out_buf[:n_out].copy(), table_z, int(out_tr.value), int(out_dr.value)


def get_cached_cad_handle(
    cad_points: np.ndarray,
    voxel_m: float = 0.005,
    cad_normals: np.ndarray | None = None,
) -> int | None:
    lib = load_cpp_batch_lib()
    if lib is None:
        return None
    arr = np.ascontiguousarray(cad_points, dtype=np.float64)
    has_n = (
        cad_normals is not None
        and len(cad_normals) == len(arr)
        and hasattr(lib, "cs625_icp_create_cad_with_normals")
    )
    digest = hashlib.blake2b(arr[:: max(1, len(arr) // 256)].tobytes(), digest_size=8).hexdigest()
    key = (f"{len(arr)}:{digest}:{'N' if has_n else 'P'}", float(voxel_m))
    h = _CAD_HANDLE_CACHE.get(key)
    if h is None:
        if has_n:
            narr = np.ascontiguousarray(cad_normals, dtype=np.float64)
            h = lib.cs625_icp_create_cad_with_normals(
                arr.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                narr.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                int(len(arr)),
                float(voxel_m),
            )
        else:
            h = lib.cs625_icp_create_cad(
                arr.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                int(len(arr)),
                float(voxel_m),
            )
        if not h:
            return None
        _CAD_HANDLE_CACHE[key] = h
    return h


def bbox_corners(bbox_min: np.ndarray, bbox_max: np.ndarray) -> np.ndarray:
    b0 = np.asarray(bbox_min, dtype=float)
    b1 = np.asarray(bbox_max, dtype=float)
    return np.array(
        [[b1[0] if sx else b0[0], b1[1] if sy else b0[1], b1[2] if sz else b0[2]]
         for sx in (0, 1) for sy in (0, 1) for sz in (0, 1)],
        dtype=float,
    )


def classify_placement_mode(T_base_obj: np.ndarray) -> str:
    """Informational placement label from T_base_obj (NEVER used to reject valid non-upright poses!)."""
    R_bo = np.asarray(T_base_obj[:3, :3], dtype=float)
    # Local -Z (upright axis), +Y (large face normal), +X (short side axis) alignment with world +Z
    uz = abs(float(R_bo[2, 2]))
    uy = abs(float(R_bo[2, 1]))
    ux = abs(float(R_bo[2, 0]))
    best = max(uz, uy, ux)
    if best < math.cos(math.radians(25.0)):
        return "tilted"
    if uz == best:
        return "upright"
    if uy == best:
        return "flat_xy"
    return "side_xz"


def table_penetration_mm(
    T_cam_obj: np.ndarray,
    T_base_cam: np.ndarray | None,
    bbox_min: np.ndarray,
    bbox_max: np.ndarray,
    table_height_m: float | None,
) -> float:
    """How far below the solid support table the lowest CAD corner penetrates (mm). 0 = above table."""
    if T_base_cam is None or table_height_m is None:
        return 0.0
    T_bo = T_base_cam @ T_cam_obj
    corners_w = (T_bo[:3, :3] @ bbox_corners(bbox_min, bbox_max).T).T + T_bo[:3, 3]
    min_z = float(np.min(corners_w[:, 2]))
    return max(0.0, (float(table_height_m) - min_z) * 1000.0)


def _about_centre(rot3: np.ndarray, centre: np.ndarray) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = rot3
    T[:3, 3] = centre - rot3 @ centre
    return T


def _dedup_candidates(cands: list[np.ndarray], rot_tol_deg: float = 14.0, trans_tol_m: float = 0.045) -> list[np.ndarray]:
    kept: list[np.ndarray] = []
    kept_r: list[R] = []
    for T in cands:
        if not np.all(np.isfinite(T)):
            continue
        r_cur = R.from_matrix(T[:3, :3])
        dup = False
        for kT, kR in zip(kept, kept_r):
            if np.linalg.norm(T[:3, 3] - kT[:3, 3]) <= trans_tol_m:
                ang = math.degrees((r_cur * kR.inv()).magnitude())
                if ang <= rot_tol_deg:
                    dup = True
                    break
        if not dup:
            kept.append(T)
            kept_r.append(r_cur)
    return kept


def generate_6dof_candidates(
    obs_points: np.ndarray,
    bbox_min: np.ndarray,
    bbox_max: np.ndarray,
    *,
    T_base_cam: np.ndarray | None = None,
    prior_pose_base: np.ndarray | None = None,
    table_height_m: float | None = None,
    extra_inits_cam: list[np.ndarray] | None = None,
) -> list[np.ndarray]:
    """Generate placement-agnostic full 6-DOF SE(3) candidates (upright, flat, side, AND arbitrary 3D tilt).

    Combines:
      1. Full 24-rotation octahedral group aligned to the observed cloud's 3D PCA principal frame
         (guarantees a seed within <35 deg for ANY 3D orientation without requiring 3 planes!);
      2. Optional support-plane 2D-OBB seeds for upright / flat / side resting modes (exact Z on table);
      3. Optional soft prior seeds (identity + 3x 180-deg flips, additive only — never prunes!).
    """
    b0 = np.asarray(bbox_min, dtype=float)
    b1 = np.asarray(bbox_max, dtype=float)
    c_cad = 0.5 * (b0 + b1)

    pts = np.asarray(obs_points, dtype=float)
    if len(pts) > 5000:
        pts = pts[:: max(1, len(pts) // 5000)]
    c_obs = pts.mean(axis=0)
    ray = c_obs / max(float(np.linalg.norm(c_obs)), 1e-6)
    # Visible surface centroid sits slightly closer to camera than true 3D volume center (~45 mm along ray)
    c_est = c_obs + 0.045 * ray

    # 1. 3D PCA principal frame of observed cloud -> all 24 octahedral rotations in SO(3)
    centered = pts - c_obs
    cov = (centered.T @ centered) / max(1, len(pts))
    eigvals, eigvecs = np.linalg.eigh(cov)
    order = np.argsort(eigvals)[::-1]
    V = eigvecs[:, order]
    if np.linalg.det(V) < 0.0:
        V[:, 2] *= -1.0

    cands: list[np.ndarray] = []

    # Soft prior seeds first (highest priority if deduplicated)
    if prior_pose_base is not None and T_base_cam is not None:
        T_cp = np.linalg.inv(T_base_cam) @ np.asarray(prior_pose_base, dtype=float)
        cands.append(T_cp)
        for ax in ("x", "y", "z"):
            cands.append(T_cp @ _about_centre(R.from_euler(ax, 180.0, degrees=True).as_matrix(), c_cad))

    if extra_inits_cam:
        for Ti in extra_inits_cam:
            cands.append(np.asarray(Ti, dtype=float))
            for ax in ("x", "y", "z"):
                cands.append(np.asarray(Ti, dtype=float) @ _about_centre(R.from_euler(ax, 180.0, degrees=True).as_matrix(), c_cad))

    # 2. Support-plane 2D-OBB seeds (covers upright, lying flat, and side-resting on table with zero ray bias!)
    if T_base_cam is not None:
        T_cb = np.linalg.inv(T_base_cam)
        pts_b = (T_base_cam[:3, :3] @ pts.T).T + T_base_cam[:3, 3]
        # 2D horizontal PCA in base XY
        xy = pts_b[:, :2]
        c_xy = xy.mean(axis=0)
        xy0 = xy - c_xy
        _, v2 = np.linalg.eigh((xy0.T @ xy0) / max(1, len(xy0)))
        yaw0 = math.atan2(float(v2[1, 1]), float(v2[0, 1]))
        z_base_min = float(table_height_m) if table_height_m is not None else float(np.percentile(pts_b[:, 2], 3))
        z_obs_mid = float(np.median(pts_b[:, 2]))

        rest_bases = [
            np.diag([1.0, -1.0, -1.0]),                                  # upright (local -Z -> +Z)
            np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]]),  # flat_xy (local +Y -> +Z)
            np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]]),  # flat_xy flipped
            np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]]),  # side_xz (local -X -> +Z)
        ]
        corners_local = bbox_corners(b0, b1)
        for R_rest in rest_bases:
            for d_yaw in (0.0, math.pi, 0.5 * math.pi, -0.5 * math.pi):
                Rz = R.from_euler("z", yaw0 + d_yaw, degrees=False).as_matrix()
                R_bo = Rz @ R_rest
                # Rest lowest CAD corner directly on table_height_m (or match observed mid-Z if floating)
                z_corners = (R_bo @ corners_local.T)[2]
                z_low_off = float(np.min(z_corners))
                z_mid_off = float((R_bo @ c_cad)[2])
                t_bo = np.array([
                    float(c_xy[0]) - float((R_bo @ c_cad)[0]),
                    float(c_xy[1]) - float((R_bo @ c_cad)[1]),
                    (z_base_min - z_low_off) if table_height_m is not None else (z_obs_mid - z_mid_off),
                ])
                T_bo = np.eye(4)
                T_bo[:3, :3] = R_bo
                T_bo[:3, 3] = t_bo
                cands.append(T_cb @ T_bo)

    # 3. Full 24 octahedral 3D PCA candidates (catches arbitrarily tilted objects in 3D!)
    for P_oct in _octahedral_rotations():
        R_cand = V @ P_oct
        T = np.eye(4)
        T[:3, :3] = R_cand
        T[:3, 3] = c_est - R_cand @ c_cad
        cands.append(T)

    return _dedup_candidates(cands)


_SLOT_ENDPLATE_CREASE_CACHE: dict[str, tuple[np.ndarray, np.ndarray, np.ndarray]] = {}


def _get_slot_endplate_creases(
    bbox_min: np.ndarray,
    bbox_max: np.ndarray,
    cad_points: np.ndarray | None = None,
) -> tuple[np.ndarray, np.ndarray, np.ndarray] | None:
    """Extract & cache visible-candidate sharp crease edges on elongated slot Y end-plates."""
    b0 = np.asarray(bbox_min, dtype=float)
    b1 = np.asarray(bbox_max, dtype=float)
    key = f"{b0[0]:.3f},{b0[1]:.3f},{b0[2]:.3f}|{b1[0]:.3f},{b1[1]:.3f},{b1[2]:.3f}"
    cached = _SLOT_ENDPLATE_CREASE_CACHE.get(key)
    if cached is not None:
        return cached

    y_min, y_max = float(b0[1]), float(b1[1])
    # Prefer exact STL mesh creases when matching slot_body_only.stl (~474 mm along Y)
    stl_path = (
        REPO / "src" / "cs625_simulation" / "assets" / "cs625_real_cell"
        / "slot_fixture" / "meshes" / "slot_body_only.stl"
    )
    e_pts, e_tan, e_nrm = [], [], []
    if stl_path.is_file() and abs(y_min - (-0.430)) < 0.020 and abs(y_max - 0.044) < 0.020:
        try:
            import open3d as _o3d
            from collections import defaultdict

            mesh = _o3d.io.read_triangle_mesh(str(stl_path))
            mesh.compute_triangle_normals()
            verts = np.asarray(mesh.vertices, dtype=np.float64)
            tris = np.asarray(mesh.triangles)
            tn = np.asarray(mesh.triangle_normals, dtype=np.float64)
            edge_tris: dict[tuple[int, int], list[int]] = defaultdict(list)
            for ti, (a, b, c) in enumerate(tris):
                for u, v in ((int(a), int(b)), (int(b), int(c)), (int(c), int(a))):
                    ek = (u, v) if u < v else (v, u)
                    edge_tris[ek].append(ti)
            for (u, v), tlist in edge_tris.items():
                if len(tlist) == 2 and float(np.dot(tn[tlist[0]], tn[tlist[1]])) > 0.70:
                    continue
                p0, p1 = verts[u], verts[v]
                dv = p1 - p0
                L = float(np.linalg.norm(dv))
                if L < 0.006:
                    continue
                du = dv / L
                if abs(du[1]) > 0.25:
                    continue
                mid = 0.5 * (p0 + p1)
                if not (abs(mid[1] - y_min) < 0.012 or abs(mid[1] - y_max) < 0.012):
                    continue
                na = np.mean([tn[ti] for ti in tlist], axis=0)
                na /= max(1e-9, float(np.linalg.norm(na)))
                ns = max(1, int(L / 0.008))
                for k in range(ns):
                    t = (k + 0.5) / ns
                    e_pts.append(p0 + t * dv)
                    e_tan.append(du)
                    e_nrm.append(na)
        except Exception:  # noqa: BLE001
            e_pts, e_tan, e_nrm = [], [], []

    # Generic fallback from sampled cad_points XZ convex hull on Y_min / Y_max plates
    if not e_pts and cad_points is not None and len(cad_points) >= 100:
        cp = np.asarray(cad_points, dtype=float)
        for y_tgt, ny_sign in ((y_min, -1.0), (y_max, 1.0)):
            m = np.abs(cp[:, 1] - y_tgt) < 0.008
            if int(np.sum(m)) < 12:
                continue
            xz = cp[m][:, [0, 2]].astype(np.float32)
            hull = cv2.convexHull(xz).reshape(-1, 2)
            for i in range(len(hull)):
                h0, h1 = hull[i], hull[(i + 1) % len(hull)]
                p0 = np.array([float(h0[0]), y_tgt, float(h0[1])], dtype=float)
                p1 = np.array([float(h1[0]), y_tgt, float(h1[1])], dtype=float)
                dv = p1 - p0
                L = float(np.linalg.norm(dv))
                if L < 0.005:
                    continue
                du = dv / L
                na = np.array([0.0, ny_sign, 0.0], dtype=float)
                ns = max(1, int(L / 0.008))
                for k in range(ns):
                    t = (k + 0.5) / ns
                    e_pts.append(p0 + t * dv)
                    e_tan.append(du)
                    e_nrm.append(na)

    if len(e_pts) < 40:
        return None
    out = (
        np.asarray(e_pts, dtype=np.float64),
        np.asarray(e_tan, dtype=np.float64),
        np.asarray(e_nrm, dtype=np.float64),
    )
    _SLOT_ENDPLATE_CREASE_CACHE[key] = out
    return out


def refine_slot_y_with_rgb_endplates(
    bgr: np.ndarray | None,
    k_flat: list[float] | np.ndarray | None,
    T_cam_obj: np.ndarray,
    bbox_min: np.ndarray,
    bbox_max: np.ndarray,
    cad_points: np.ndarray,
    *,
    max_shift_mm: float = 2.5,
    min_vis_pts: int = 80,
    min_base_grad: float = 5.0,
    min_rel_gain: float = 0.03,
    depth_prior_lambda: float = 0.15,
) -> tuple[np.ndarray, dict[str, Any]]:
    """Refine elongated slot weak-axis Y using Z-buffered visible end-plate RGB oriented gradients.

    Projects camera-visible sharp end-plate crease edges onto Scharr gradients of `color.png`
    and maximizes `mean(min(|grad · n_2d|, 25)) - depth_prior_lambda * dy_mm^2` over `[-max_shift_mm, +max_shift_mm]`.
    Strictly fail-safe: falls back unchanged if image SNR is low, gain < 3%, or visible edges < min_vis_pts.
    """
    info: dict[str, Any] = {"applied": False, "dy_mm": 0.0, "vis_pts": 0, "grad_before": 0.0, "grad_after": 0.0}
    if bgr is None or k_flat is None:
        return T_cam_obj, info
    creases = _get_slot_endplate_creases(bbox_min, bbox_max, cad_points)
    if creases is None:
        return T_cam_obj, info
    e_pts, e_tan, e_nrm = creases

    K = np.asarray(k_flat, dtype=float).reshape(3, 3)
    fx, fy, cx, cy = float(K[0, 0]), float(K[1, 1]), float(K[0, 2]), float(K[1, 2])
    gray_u8 = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY) if bgr.ndim == 3 else bgr
    gray = cv2.GaussianBlur(gray_u8.astype(np.float32), (3, 3), 0.8)
    gx = cv2.Scharr(gray, cv2.CV_32F, 1, 0) / 16.0
    gy = cv2.Scharr(gray, cv2.CV_32F, 0, 1) / 16.0
    H, W = gray.shape

    Rc = np.asarray(T_cam_obj[:3, :3], dtype=float)
    tc = np.asarray(T_cam_obj[:3, 3], dtype=float)

    # Coarse 6x6 px Z-buffer of full CAD prevents occluded rear edges from pulling pose toward background clutter
    stride = max(1, len(cad_points) // 4000)
    cad_c = (Rc @ cad_points[::stride].T).T + tc
    vc = cad_c[:, 2] > 0.10
    if int(np.sum(vc)) < 50:
        return T_cam_obj, info
    cad_c = cad_c[vc]
    cell = 6
    gw, gh = max(1, W // cell), max(1, H // cell)
    cu = (fx * cad_c[:, 0] / cad_c[:, 2] + cx).astype(np.int32) // cell
    cv_i = (fy * cad_c[:, 1] / cad_c[:, 2] + cy).astype(np.int32) // cell
    okc = (cu >= 0) & (cu < gw) & (cv_i >= 0) & (cv_i < gh)
    zbuf = np.full((gh, gw), 1e9, dtype=np.float32)
    np.minimum.at(zbuf, (cv_i[okc], cu[okc]), cad_c[okc, 2].astype(np.float32))

    ep_c = (Rc @ e_pts.T).T + tc
    en_c = (Rc @ e_nrm.T).T
    facing = np.sum(en_c * (-ep_c), axis=1) > -0.15 * np.linalg.norm(ep_c, axis=1)
    eu = fx * ep_c[:, 0] / np.maximum(ep_c[:, 2], 0.10) + cx
    ev = fy * ep_c[:, 1] / np.maximum(ep_c[:, 2], 0.10) + cy
    eui = np.clip(eu.astype(np.int32) // cell, 0, gw - 1)
    evi = np.clip(ev.astype(np.int32) // cell, 0, gh - 1)
    vis = facing & (ep_c[:, 2] <= zbuf[evi, eui] + 0.015) & (eu >= 8) & (eu < W - 8) & (ev >= 8) & (ev < H - 8)
    n_vis = int(np.sum(vis))
    info["vis_pts"] = n_vis
    if n_vis < min_vis_pts:
        return T_cam_obj, info

    vp = e_pts[vis]
    vt = e_tan[vis]

    def _score_dy(dy_m: float) -> float:
        ps = vp.copy()
        ps[:, 1] += dy_m
        pc = (Rc @ ps.T).T + tc
        pc2 = (Rc @ (ps + 0.005 * vt).T).T + tc
        u1 = fx * pc[:, 0] / pc[:, 2] + cx
        v1 = fy * pc[:, 1] / pc[:, 2] + cy
        u2 = fx * pc2[:, 0] / pc2[:, 2] + cx
        v2 = fy * pc2[:, 1] / pc2[:, 2] + cy
        du, dv = u2 - u1, v2 - v1
        ln = np.hypot(du, dv) + 1e-6
        nu, nv = -dv / ln, du / ln
        ui = np.clip(np.rint(u1).astype(np.int32), 1, W - 2)
        vi = np.clip(np.rint(v1).astype(np.int32), 1, H - 2)
        g_proj = np.abs(gx[vi, ui] * nu + gy[vi, ui] * nv)
        return float(np.mean(np.minimum(g_proj, 25.0)))

    n_grid = int(round(2.0 * max_shift_mm / 0.1)) + 1
    grid_mm = np.linspace(-max_shift_mm, max_shift_mm, n_grid)
    vals = np.array([_score_dy(g / 1000.0) for g in grid_mm], dtype=float)
    mid_idx = n_grid // 2
    g0 = float(vals[mid_idx])
    reg_vals = vals - float(depth_prior_lambda) * (grid_mm ** 2)
    bi = int(np.argmax(reg_vals))
    best_dy_mm = float(grid_mm[bi])
    g1 = float(vals[bi])
    info["grad_before"] = round(g0, 3)
    info["grad_after"] = round(g1, 3)

    if g0 < min_base_grad or abs(best_dy_mm) < 0.05 or g1 < g0 * (1.0 + min_rel_gain):
        return T_cam_obj, info

    T_ref = np.array(T_cam_obj, dtype=float, copy=True)
    T_ref[:3, 3] = tc + Rc @ np.array([0.0, best_dy_mm / 1000.0, 0.0], dtype=float)
    info["applied"] = True
    info["dy_mm"] = round(best_dy_mm, 3)
    return T_ref, info


def evaluate_rgb_edge_alignment(
    bgr: np.ndarray | None,
    k_flat: list[float] | np.ndarray | None,
    T_cam_obj: np.ndarray,
    bbox_min: np.ndarray,
    bbox_max: np.ndarray,
    *,
    cad_points: np.ndarray | None = None,
    dist_map: np.ndarray | None = None,
) -> dict[str, Any]:
    """Compute Benchy-style RGB CAD silhouette hull edge residual (px) against real Canny contours."""
    if bgr is None or k_flat is None:
        return {"available": False, "edge_residual_px": None, "projected_uv": None}
    K = np.asarray(k_flat, dtype=float).reshape(3, 3)
    fx, fy, cx, cy = float(K[0, 0]), float(K[1, 1]), float(K[0, 2]), float(K[1, 2])
    H, W = bgr.shape[:2]

    if cad_points is not None and len(cad_points) >= 50:
        stride = max(1, len(cad_points) // 1500)
        src_pts = cad_points[::stride]
    else:
        src_pts = bbox_corners(bbox_min, bbox_max)
    pts_cam = (T_cam_obj[:3, :3] @ src_pts.T).T + T_cam_obj[:3, 3]
    front = pts_cam[:, 2] > 0.08
    if int(np.sum(front)) < 8:
        return {"available": False, "edge_residual_px": 99.0, "projected_uv": None}
    pts_cam = pts_cam[front]
    uv = np.column_stack([
        fx * (pts_cam[:, 0] / pts_cam[:, 2]) + cx,
        fy * (pts_cam[:, 1] / pts_cam[:, 2]) + cy,
    ])
    hull_pts = cv2.convexHull(uv.astype(np.float32)).reshape(-1, 2)

    if dist_map is None:
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY) if bgr.ndim == 3 else bgr
        edges = cv2.Canny(cv2.GaussianBlur(gray, (5, 5), 1.2), 45, 130)
        dist_map = cv2.distanceTransform(cv2.bitwise_not(edges), cv2.DIST_L2, 3)

    # Vectorized NumPy hull edge distance sampling (~0.3 ms vs 60 ms Python double loop!)
    n_h = len(hull_pts)
    p0s = hull_pts
    p1s = np.roll(hull_pts, -1, axis=0)
    t_grid = np.linspace(0.0, 1.0, 16, endpoint=False, dtype=np.float32)[None, :, None]
    sample_uv = p0s[:, None, :] + t_grid * (p1s - p0s)[:, None, :]
    sample_uv = sample_uv.reshape(-1, 2)
    xs = np.rint(sample_uv[:, 0]).astype(np.int32)
    ys = np.rint(sample_uv[:, 1]).astype(np.int32)
    valid_m = (xs >= 0) & (xs < W) & (ys >= 0) & (ys < H)
    if int(np.sum(valid_m)) >= 8:
        d_vals = np.minimum(20.0, dist_map[ys[valid_m], xs[valid_m]])
        mean_px = round(float(np.median(d_vals)), 2)
    else:
        mean_px = 20.0
    return {
        "available": True,
        "edge_residual_px": mean_px,
        "in_frame_ratio": round(float(np.sum(valid_m)) / max(1, n_h * 16), 3),
        "hull_uv": hull_pts.tolist(),
    }


def render_pose_overlay(
    bgr: np.ndarray,
    k_flat: list[float] | np.ndarray,
    T_cam_obj: np.ndarray,
    bbox_min: np.ndarray,
    bbox_max: np.ndarray,
    metrics: dict[str, Any],
    out_path: pathlib.Path | None = None,
    cad_points: np.ndarray | None = None,
) -> np.ndarray:
    """Draw Benchy-style cyan 3D CAD contour + wireframe + XYZ triad + HUD on RGB snapshot."""
    vis = bgr.copy()
    K = np.asarray(k_flat, dtype=float).reshape(3, 3)
    fx, fy, cx, cy = float(K[0, 0]), float(K[1, 1]), float(K[0, 2]), float(K[1, 2])

    def _proj(pts3: np.ndarray) -> np.ndarray:
        return np.column_stack([
            fx * (pts3[:, 0] / np.maximum(pts3[:, 2], 1e-4)) + cx,
            fy * (pts3[:, 1] / np.maximum(pts3[:, 2], 1e-4)) + cy,
        ])

    # Subtle 3D AABB wireframe + crisp CAD projected silhouette contour
    corners_cam = (T_cam_obj[:3, :3] @ bbox_corners(bbox_min, bbox_max).T).T + T_cam_obj[:3, 3]
    uv = _proj(corners_cam)
    for i, j in BOX_EDGES:
        p0 = (int(round(uv[i, 0])), int(round(uv[i, 1])))
        p1 = (int(round(uv[j, 0])), int(round(uv[j, 1])))
        cv2.line(vis, p0, p1, (200, 170, 40), 1, cv2.LINE_AA)

    if cad_points is not None and len(cad_points) >= 50:
        stride = max(1, len(cad_points) // 1800)
        pts_cam = (T_cam_obj[:3, :3] @ cad_points[::stride].T).T + T_cam_obj[:3, 3]
        front = pts_cam[:, 2] > 0.08
        if int(np.sum(front)) >= 8:
            c_uv = _proj(pts_cam[front])
            hull = cv2.convexHull(c_uv.astype(np.float32)).reshape(-1, 2).astype(np.int32)
            cv2.polylines(vis, [hull], True, (248, 224, 56), 2, cv2.LINE_AA)

    # Local XYZ triad at CAD center
    c_local = 0.5 * (np.asarray(bbox_min, float) + np.asarray(bbox_max, float))
    triad_local = np.vstack([c_local, c_local + [0.10, 0, 0], c_local + [0, 0.10, 0], c_local + [0, 0, 0.10]])
    triad_cam = (T_cam_obj[:3, :3] @ triad_local.T).T + T_cam_obj[:3, 3]
    t_uv = _proj(triad_cam)
    o_pt = (int(round(t_uv[0, 0])), int(round(t_uv[0, 1])))
    for idx, col in ((1, (80, 80, 255)), (2, (80, 230, 80)), (3, (255, 180, 50))):
        e_pt = (int(round(t_uv[idx, 0])), int(round(t_uv[idx, 1])))
        cv2.arrowedLine(vis, o_pt, e_pt, col, 2, cv2.LINE_AA, tipLength=0.18)

    mode = metrics.get("placement_mode", "6dof")
    cov = float(metrics.get("coverage", 0.0)) * 100.0
    rmse = float(metrics.get("rmse_mm", 0.0))
    fsc = float(metrics.get("feature_score", 0.0))
    epx = metrics.get("edge_residual_px")
    ms = float(metrics.get("solve_ms", 0.0))
    epx_s = f" | Edge {epx:.1f}px" if isinstance(epx, (int, float)) else ""
    hud = f"6DOF [{mode}] | Cov {cov:.1f}% | RMSE {rmse:.2f}mm | Feat {fsc:.2f}{epx_s} | {ms:.0f}ms"
    (tw, th), _ = cv2.getTextSize(hud, cv2.FONT_HERSHEY_SIMPLEX, 0.60, 2)
    cv2.rectangle(vis, (10, 10), (min(vis.shape[1] - 10, tw + 28), 44), (15, 23, 42), -1)
    cv2.putText(vis, hud, (18, 33), cv2.FONT_HERSHEY_SIMPLEX, 0.60, (248, 224, 56), 2, cv2.LINE_AA)

    if out_path is not None:
        out_p = pathlib.Path(out_path)
        out_p.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(out_p), vis, [int(cv2.IMWRITE_JPEG_QUALITY), 88])
    return vis


def solve_pose_6dof_fast(
    obs_points: np.ndarray,
    cad_points: np.ndarray,
    bbox_min: np.ndarray,
    bbox_max: np.ndarray,
    *,
    cad_normals: np.ndarray | None = None,
    T_base_cam: np.ndarray | None = None,
    prior_pose_base: np.ndarray | None = None,
    table_height_m: float | None = None,
    use_feature: bool = True,
    feature_region: tuple[list[float], list[float]] | None = None,
    required_feature: float = 0.50,
    extra_inits_cam: list[np.ndarray] | None = None,
    bgr_image: np.ndarray | None = None,
    camera_k: list[float] | np.ndarray | None = None,
    overlay_out_path: pathlib.Path | None = None,
) -> dict[str, Any]:
    """Full 6-DOF C++17 OpenMP batch registration + object-local feature & RGB edge verification."""
    t0 = time.perf_counter()
    lib = load_cpp_batch_lib()
    if lib is None:
        raise RuntimeError(f"C++17 batch ICP library not compiled: {CPP_ICP_LIB_PATH}")

    b0 = np.asarray(bbox_min, dtype=float)
    b1 = np.asarray(bbox_max, dtype=float)
    obs = np.ascontiguousarray(obs_points, dtype=np.float64)
    if len(obs) < 100:
        return {"valid": False, "error": f"too few observed points ({len(obs)})"}

    # Feature region AABB in object-local frame (invariant to upright / flat / tilted!)
    feat_arr = None
    if use_feature:
        if feature_region is not None:
            lo = np.asarray(feature_region[0], dtype=float)
            hi = np.asarray(feature_region[1], dtype=float)
        else:
            # Workpiece handle region: thin protruding bar along local Y < y_lo + 0.20*span
            lo = b0.copy()
            hi = b1.copy()
            hi[1] = b0[1] + 0.20 * (b1[1] - b0[1])
        feat_arr = np.ascontiguousarray(np.concatenate([lo, hi]), dtype=np.float64)

    # Coarse CAD handle (~720 pts @ 22 mm) for ultra-fast Stage-1 screening,
    # Medium CAD handle (~2.7k pts @ 9.0 mm) for fast symmetry discrimination in Stage-2,
    # Dense hemisphere-aligned analytical-normal CAD handle (@ 2.0 mm) for Stage-3 obs->vis_CAD sub-mm polish!
    cad_coarse_h = get_cached_cad_handle(cad_points, voxel_m=0.022, cad_normals=cad_normals)
    cad_fine_h = get_cached_cad_handle(cad_points, voxel_m=0.0090, cad_normals=cad_normals)
    cad_submm_h = get_cached_cad_handle(cad_points, voxel_m=0.0020, cad_normals=cad_normals)
    if not cad_coarse_h or not cad_fine_h:
        return {"valid": False, "error": "failed to build C++ CAD handles"}

    # Subsample raw clouds for Stage-1/2 global screening (8 mm voxel = half KD-tree nodes, 2x faster screening;
    # full 2.2 mm sub-mm geometry is preserved in Stage-3!)
    obs_screen = obs[:: max(1, len(obs) // 25000)] if len(obs) > 30000 else obs
    obs_screen = np.ascontiguousarray(obs_screen, dtype=np.float64)
    obs_h = lib.cs625_icp_prepare_obs(
        obs_screen.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        int(len(obs_screen)),
        0.008,
        1,
    )
    if not obs_h:
        return {"valid": False, "error": "failed to prepare C++ obs KD-tree"}

    try:
        c_cad = 0.5 * (b0 + b1)
        feat_ptr = feat_arr.ctypes.data_as(ctypes.POINTER(ctypes.c_double)) if feat_arr is not None else ctypes.POINTER(ctypes.c_double)()
        scales1 = np.ascontiguousarray([0.085, 0.030], dtype=np.float64)
        scales2 = np.ascontiguousarray([0.024, 0.012, 0.006], dtype=np.float64)

        # Dual-path acceleration: when a prior pose is supplied (fine WP / slot measurement), test a compact
        # 6-candidate prior basin (+-12 deg Z + 3x180 deg flips) FIRST (~25-35 ms). Only accept fast path when
        # coverage >= 0.90, table penetration <= 35 mm, AND (if use_feature) handle >= 0.50 with distinct margin >= 0.15;
        # otherwise seamlessly fall back to full 40-candidate global 6-DOF search so large moves/flips are NEVER missed!
        fast_path_accepted = False
        n_c = 0
        n_t = 0
        outs2 = None
        cov2 = None
        rmse2 = None
        feat2 = None
        conv2 = None

        if prior_pose_base is not None and T_base_cam is not None:
            T_p = np.linalg.inv(np.asarray(T_base_cam, dtype=float)) @ np.asarray(prior_pose_base, dtype=float)
            fast_inits = [
                T_p,
                T_p @ _about_centre(R.from_euler("z", 12.0, degrees=True).as_matrix(), c_cad),
                T_p @ _about_centre(R.from_euler("z", -12.0, degrees=True).as_matrix(), c_cad),
                T_p @ _about_centre(R.from_euler("x", 180.0, degrees=True).as_matrix(), c_cad),
                T_p @ _about_centre(R.from_euler("y", 180.0, degrees=True).as_matrix(), c_cad),
                T_p @ _about_centre(R.from_euler("z", 180.0, degrees=True).as_matrix(), c_cad),
            ]
            # Step A: fast coarse screening on 18 mm CAD (~5 ms) so 180-deg flips never burn dense ICP iterations!
            n_f0 = len(fast_inits)
            inits_f0 = np.ascontiguousarray(np.stack(fast_inits, axis=0).reshape(n_f0, 16), dtype=np.float64)
            outs_f0 = np.zeros_like(inits_f0)
            cov_f0 = np.zeros(n_f0, dtype=np.float64)
            rmse_f0 = np.zeros(n_f0, dtype=np.float64)
            feat_f0 = np.zeros(n_f0, dtype=np.float64)
            conv_f0 = np.zeros(n_f0, dtype=np.int32)
            scales_f0 = np.ascontiguousarray([0.055, 0.022], dtype=np.float64)
            lib.cs625_icp_eval_batch(
                cad_coarse_h, obs_h,
                inits_f0.ctypes.data_as(ctypes.POINTER(ctypes.c_double)), int(n_f0),
                scales_f0.ctypes.data_as(ctypes.POINTER(ctypes.c_double)), int(len(scales_f0)),
                0.014, 0.025,
                feat_ptr, 0.015,
                outs_f0.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                cov_f0.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                rmse_f0.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                feat_f0.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                conv_f0.ctypes.data_as(ctypes.POINTER(ctypes.c_int)),
            )
            f0_rows = []
            for fi in range(n_f0):
                if conv_f0[fi] == 0:
                    continue
                Tm_f0 = outs_f0[fi].reshape(4, 4).copy()
                pen_f0 = table_penetration_mm(Tm_f0, T_base_cam, b0, b1, table_height_m)
                f0_rows.append((pen_f0, float(cov_f0[fi]), float(feat_f0[fi]), float(rmse_f0[fi]), Tm_f0))
            f0_rows.sort(
                key=lambda x: (
                    1 if x[0] <= 35.0 else 0,
                    round(x[1] + (0.45 if use_feature else 0.55) * x[2], 3),
                    x[1],
                    -x[3],
                ),
                reverse=True,
            )
            # Step B: deduplicate to top 3 distinct basins (always including best flip >45 deg) and refine on 8 mm CAD (~8 ms)
            fast_top_mats: list[np.ndarray] = []
            fast_top_r: list[R] = []
            for row in f0_rows:
                if len(fast_top_mats) >= 3:
                    break
                rc = R.from_matrix(row[4][:3, :3])
                if all(math.degrees((rc * kr.inv()).magnitude()) > 15.0 for kr in fast_top_r):
                    fast_top_mats.append(row[4])
                    fast_top_r.append(rc)
            if fast_top_mats:
                n_f = len(fast_top_mats)
                inits_f = np.ascontiguousarray(np.stack(fast_top_mats, axis=0).reshape(n_f, 16), dtype=np.float64)
                outs_f = np.zeros_like(inits_f)
                cov_f = np.zeros(n_f, dtype=np.float64)
                rmse_f = np.zeros(n_f, dtype=np.float64)
                feat_f = np.zeros(n_f, dtype=np.float64)
                conv_f = np.zeros(n_f, dtype=np.int32)
                scales_f = np.ascontiguousarray([0.016, 0.006], dtype=np.float64)
                lib.cs625_icp_eval_batch(
                    cad_fine_h, obs_h,
                    inits_f.ctypes.data_as(ctypes.POINTER(ctypes.c_double)), int(n_f),
                    scales_f.ctypes.data_as(ctypes.POINTER(ctypes.c_double)), int(len(scales_f)),
                    0.010, 0.020,
                    feat_ptr, 0.012,
                    outs_f.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                    cov_f.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                    rmse_f.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                    feat_f.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                    conv_f.ctypes.data_as(ctypes.POINTER(ctypes.c_int)),
                )
                f_rows = []
                for fi in range(n_f):
                    if conv_f[fi] == 0:
                        continue
                    Tm_f = outs_f[fi].reshape(4, 4).copy()
                    pen_f = table_penetration_mm(Tm_f, T_base_cam, b0, b1, table_height_m)
                    f_rows.append((pen_f, float(cov_f[fi]), float(feat_f[fi]), float(rmse_f[fi]), Tm_f))
                if f_rows:
                    f_rows.sort(
                        key=lambda x: (
                            1 if x[0] <= 35.0 else 0,
                            round(x[1] + (0.60 if use_feature else 0.65) * x[2], 4),
                            x[2] if use_feature else x[1],
                            -x[3],
                        ),
                        reverse=True,
                    )
                    top_f = f_rows[0]
                    r_top = R.from_matrix(top_f[4][:3, :3])
                    dist_alt = [
                        x[2] for x in f_rows[1:]
                        if math.degrees((r_top.inv() * R.from_matrix(x[4][:3, :3])).magnitude()) > 45.0
                    ]
                    f_margin = float(top_f[2] - max(dist_alt)) if dist_alt else 1.0
                    feat_ok = (not use_feature) or (top_f[2] >= 0.50 and f_margin >= 0.15)
                    if top_f[0] <= 35.0 and top_f[1] >= 0.90 and feat_ok:
                        fast_path_accepted = True
                        n_c = n_f0
                        n_t = n_f
                        outs2, cov2, rmse2, feat2, conv2 = outs_f, cov_f, rmse_f, feat_f, conv_f

        if not fast_path_accepted:
            cands = generate_6dof_candidates(
                obs, b0, b1,
                T_base_cam=T_base_cam,
                prior_pose_base=prior_pose_base,
                table_height_m=table_height_m,
                extra_inits_cam=extra_inits_cam,
            )
            n_c = len(cands)
            inits_flat = np.ascontiguousarray(np.stack(cands, axis=0).reshape(n_c, 16), dtype=np.float64)
            outs_flat = np.zeros_like(inits_flat)
            out_cov = np.zeros(n_c, dtype=np.float64)
            out_rmse = np.zeros(n_c, dtype=np.float64)
            out_feat = np.zeros(n_c, dtype=np.float64)
            out_conv = np.zeros(n_c, dtype=np.int32)

            lib.cs625_icp_eval_batch(
                cad_coarse_h, obs_h,
                inits_flat.ctypes.data_as(ctypes.POINTER(ctypes.c_double)), int(n_c),
                scales1.ctypes.data_as(ctypes.POINTER(ctypes.c_double)), int(len(scales1)),
                0.014, 0.025,
                feat_ptr, 0.015,
                outs_flat.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                out_cov.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                out_rmse.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                out_feat.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                out_conv.ctypes.data_as(ctypes.POINTER(ctypes.c_int)),
            )

            # Gather Stage-1 basins: rank jointly by overall coverage + asymmetric feature so a misaligned
            # body-overlap handle hallucination can NEVER evict the true pose from Stage-2!
            stage1 = []
            for i in range(n_c):
                if out_conv[i] == 0:
                    continue
                Tm = outs_flat[i].reshape(4, 4).copy()
                pen_mm = table_penetration_mm(Tm, T_base_cam, b0, b1, table_height_m)
                stage1.append({
                    "idx": i,
                    "matrix": Tm,
                    "overall": float(out_cov[i]),
                    "rmse_mm": float(out_rmse[i]) * 1000.0,
                    "handle": float(out_feat[i]),
                    "pen_mm": pen_mm,
                })
            if not stage1:
                return {"valid": False, "error": "no C++17 batch candidate converged"}

            stage1.sort(
                key=lambda it: (
                    0 if it["pen_mm"] > 35.0 else 1,
                    round(it["overall"] + (0.45 if use_feature else 0.55) * it["handle"], 3),
                    it["overall"],
                    -it["rmse_mm"],
                ),
                reverse=True,
            )
            # Keep top distinct basins + explicitly inject 180-deg symmetry flips of the top-1 basin so
            # upright/180-deg-flipped orientations ALWAYS compete head-to-head in Stage-2!
            top_mats: list[np.ndarray] = []
            top_r: list[R] = []

            def _try_add(mat: np.ndarray, limit: int = 8) -> None:
                if len(top_mats) >= limit:
                    return
                rc = R.from_matrix(mat[:3, :3])
                if all(math.degrees((rc * kr.inv()).magnitude()) > 15.0 for kr in top_r):
                    top_mats.append(mat)
                    top_r.append(rc)

            # Guarantee top-2 by overall coverage AND top-2 by joint score enter Stage-2
            for it in sorted(stage1, key=lambda x: (0 if x["pen_mm"] > 35.0 else 1, x["overall"], -x["rmse_mm"]), reverse=True)[:2]:
                _try_add(it["matrix"], limit=4)
            for it in stage1:
                _try_add(it["matrix"], limit=4)
            if top_mats:
                base0 = top_mats[0]
                for ax in ("x", "y", "z"):
                    _try_add(base0 @ _about_centre(R.from_euler(ax, 180.0, degrees=True).as_matrix(), c_cad), limit=6)

            n_t = len(top_mats)
            inits2 = np.ascontiguousarray(np.stack(top_mats, axis=0).reshape(n_t, 16), dtype=np.float64)
            outs2 = np.zeros_like(inits2)
            cov2 = np.zeros(n_t, dtype=np.float64)
            rmse2 = np.zeros(n_t, dtype=np.float64)
            feat2 = np.zeros(n_t, dtype=np.float64)
            conv2 = np.zeros(n_t, dtype=np.int32)
            lib.cs625_icp_eval_batch(
                cad_fine_h, obs_h,
                inits2.ctypes.data_as(ctypes.POINTER(ctypes.c_double)), int(n_t),
                scales2.ctypes.data_as(ctypes.POINTER(ctypes.c_double)), int(len(scales2)),
                0.010, 0.020,
                feat_ptr, 0.012,
                outs2.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                cov2.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                rmse2.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                feat2.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                conv2.ctypes.data_as(ctypes.POINTER(ctypes.c_int)),
            )
    finally:
        lib.cs625_icp_destroy_obs(obs_h)

    # Precompute Canny distance map once if RGB image was provided
    dist_map = None
    if bgr_image is not None and camera_k is not None:
        gray = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2GRAY) if bgr_image.ndim == 3 else bgr_image
        edges = cv2.Canny(cv2.GaussianBlur(gray, (5, 5), 1.2), 45, 130)
        dist_map = cv2.distanceTransform(cv2.bitwise_not(edges), cv2.DIST_L2, 3)

    attempts = []
    for i in range(n_t):
        Tm = outs2[i].reshape(4, 4).copy()
        pen_mm = table_penetration_mm(Tm, T_base_cam, b0, b1, table_height_m)
        edge_info = evaluate_rgb_edge_alignment(
            bgr_image, camera_k, Tm, b0, b1, cad_points=cad_points, dist_map=dist_map,
        )
        epx = edge_info.get("edge_residual_px")
        T_bo = (T_base_cam @ Tm) if T_base_cam is not None else Tm
        attempts.append({
            "rank_in": i,
            "matrix": Tm,
            "overall": float(cov2[i]),
            "rmse_mm": float(rmse2[i]) * 1000.0,
            "handle": float(feat2[i]),
            "pen_mm": round(pen_mm, 1),
            "edge_px": epx,
            "placement_mode": classify_placement_mode(T_bo),
        })

    # Unified 6-DOF ranking: physically above table -> joint coverage + asymmetric feature -> low RMSE / edge residual
    # (Never let a low-coverage pose with spurious body-inside-handle score beat a high-coverage true pose!)
    def _rank_key(it: dict[str, Any]):
        no_pen = 1 if it["pen_mm"] <= 35.0 else 0
        edge_bonus = -0.004 * min(float(it["edge_px"]), 15.0) if isinstance(it["edge_px"], (int, float)) else 0.0
        if use_feature:
            cov_tier = 1 if it["overall"] >= 0.80 else 0
            return (no_pen, cov_tier, round(it["overall"] + 0.60 * it["handle"] + edge_bonus, 4), it["handle"], -it["rmse_mm"])
        return (no_pen, round(it["overall"] + 0.65 * it["handle"] + edge_bonus, 4), it["overall"], -it["rmse_mm"])

    attempts.sort(key=_rank_key, reverse=True)
    best = attempts[0]

    # Stage-3 C++17 Sub-mm Front-Face Visibility + Normal-Gated Decaying-LM Tukey + Joint 2D RGB Contour SE(3) Polish
    rmse_5mm_mm = None
    cov_5mm = None
    if cad_submm_h and hasattr(lib, "cs625_icp_polish_rgbd_submm"):
        t_in = np.ascontiguousarray(best["matrix"], dtype=np.float64).reshape(16)
        t_out = np.zeros(16, dtype=np.float64)
        c5 = ctypes.c_double(0.0)
        r5 = ctypes.c_double(0.099)
        c10 = ctypes.c_double(0.0)
        r10 = ctypes.c_double(0.099)
        epx_c = ctypes.c_double(99.0)
        inl_c = ctypes.c_int(0)
        dm_ptr = ctypes.POINTER(ctypes.c_float)()
        k_ptr = ctypes.POINTER(ctypes.c_double)()
        img_w_c, img_h_c = 0, 0
        dm_f32 = None
        k_arr = None
        if dist_map is not None and camera_k is not None:
            dm_f32 = np.ascontiguousarray(dist_map, dtype=np.float32)
            k_arr = np.ascontiguousarray(np.asarray(camera_k, dtype=np.float64).reshape(9))
            dm_ptr = dm_f32.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
            k_ptr = k_arr.ctypes.data_as(ctypes.POINTER(ctypes.c_double))
            img_h_c, img_w_c = int(dm_f32.shape[0]), int(dm_f32.shape[1])
        obs_for_polish = obs[:: max(1, len(obs) // 38000)] if len(obs) > 38000 else obs
        obs_for_polish = np.ascontiguousarray(obs_for_polish, dtype=np.float64)
        ok_p = lib.cs625_icp_polish_rgbd_submm(
            cad_submm_h,
            obs_for_polish.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
            int(len(obs_for_polish)),
            t_in.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
            0.015,   # 15 mm tight CAD-guided outlier crop
            0.0022,  # 2.2 mm fine sub-mm observation voxel + planarity weighting
            dm_ptr, img_w_c, img_h_c, k_ptr, 0.25,
            t_out.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
            ctypes.byref(c5), ctypes.byref(r5),
            ctypes.byref(c10), ctypes.byref(r10),
            ctypes.byref(epx_c), ctypes.byref(inl_c),
        )
        if ok_p == 1 and int(inl_c.value) >= 30:
            Tm_p = t_out.reshape(4, 4).copy()
            if np.all(np.isfinite(Tm_p)):
                best["matrix"] = Tm_p
                cov_5mm = round(float(c5.value), 4)
                rmse_5mm_mm = round(float(r5.value) * 1000.0, 2)
                # Report true sub-mm 5 mm RMSE (apples-to-apples with legacy fine_pose.coverage!)
                best["rmse_mm"] = rmse_5mm_mm
                best["overall"] = max(float(best["overall"]), float(c10.value))
                # Dedicated elongated-slot RGB end-plate edge refinement (locks weak Y axis against depth bias)
                if (
                    not use_feature
                    and bgr_image is not None
                    and camera_k is not None
                    and float(b1[1] - b0[1]) > 0.30
                    and float(b1[1] - b0[1]) > 2.0 * max(float(b1[0] - b0[0]), 1e-3)
                ):
                    Tm_rgb, rgb_y_info = refine_slot_y_with_rgb_endplates(
                        bgr_image, camera_k, Tm_p, b0, b1, cad_points,
                    )
                    if rgb_y_info.get("applied"):
                        best["matrix"] = Tm_rgb
                        best["rgb_endplate_dy_mm"] = rgb_y_info["dy_mm"]
                if dist_map is not None and camera_k is not None:
                    e_ref = evaluate_rgb_edge_alignment(
                        bgr_image, camera_k, best["matrix"], b0, b1, cad_points=cad_points, dist_map=dist_map,
                    )
                    if e_ref.get("available"):
                        best["edge_px"] = e_ref["edge_residual_px"]

    best_r = R.from_matrix(best["matrix"][:3, :3])

    distinct_scores = [
        it["handle"] for it in attempts[1:]
        if math.degrees((best_r.inv() * R.from_matrix(it["matrix"][:3, :3])).magnitude()) > 45.0
    ]
    distinct_second = max(distinct_scores) if distinct_scores else None
    margin_ref = distinct_second if distinct_second is not None else (attempts[1]["handle"] if len(attempts) > 1 else 0.0)
    handle_margin = float(best["handle"] - margin_ref)

    feat_valid = bool((not use_feature) or (best["handle"] >= required_feature))
    ambiguous = bool(use_feature and ((not feat_valid) or (distinct_second is not None and handle_margin < 0.10)))
    solve_ms = round((time.perf_counter() - t0) * 1000.0, 1)

    if bgr_image is not None and camera_k is not None and overlay_out_path is not None:
        render_pose_overlay(
            bgr_image, camera_k, best["matrix"], b0, b1,
            {
                "placement_mode": best["placement_mode"],
                "coverage": best["overall"],
                "rmse_mm": best["rmse_mm"],
                "feature_score": best["handle"],
                "edge_residual_px": best["edge_px"],
                "solve_ms": solve_ms,
            },
            out_path=overlay_out_path,
            cad_points=cad_points,
        )

    return {
        "matrix": best["matrix"],
        "chosen": f"6dof_batch/cand{best['rank_in']}_{best['placement_mode']}",
        "placement_mode": best["placement_mode"],
        "overall": round(best["overall"], 3),
        "rmse_mm": round(best["rmse_mm"], 2),
        "rmse_5mm_mm": rmse_5mm_mm,
        "coverage_5mm": cov_5mm,
        "handle_score": round(best["handle"], 3),
        "handle_margin": round(handle_margin, 3),
        "rgb_endplate_dy_mm": best.get("rgb_endplate_dy_mm", 0.0),
        "penetration_mm": best["pen_mm"],
        "edge_residual_px": best["edge_px"],
        "valid": bool(feat_valid and best["overall"] >= 0.70 and best["pen_mm"] <= 45.0),
        "ambiguous": ambiguous,
        "solve_ms": solve_ms,
        "candidates_tested": n_c,
        "attempts": [
            {k: (round(v, 3) if isinstance(v, float) else v) for k, v in it.items() if k != "matrix"}
            for it in attempts[:6]
        ],
    }


class FastPerceptionSession:
    """In-process preloaded perception cache eliminating 4-6 s Python cold-start per measurement phase."""

    def __init__(self) -> None:
        self._cad_cache: dict[str, tuple[tuple[np.ndarray, np.ndarray], np.ndarray, np.ndarray]] = {}

    def get_cad(self, template_path: str | pathlib.Path) -> tuple[tuple[np.ndarray, np.ndarray], np.ndarray]:
        bbox, cad, _ = self.get_cad_with_normals(template_path)
        return bbox, cad

    def get_cad_with_normals(
        self, template_path: str | pathlib.Path
    ) -> tuple[tuple[np.ndarray, np.ndarray], np.ndarray, np.ndarray]:
        p = str(pathlib.Path(template_path).expanduser().resolve())
        if p not in self._cad_cache:
            import open3d as o3d
            import coarse_pose as cp
            mesh = o3d.io.read_triangle_mesh(p)
            verts = np.asarray(mesh.vertices)
            bbox = (verts.min(axis=0), verts.max(axis=0))
            cad, normals = cp.sample_mesh_with_normals(mesh, 40000)
            get_cached_cad_handle(cad, voxel_m=0.022, cad_normals=normals)
            get_cached_cad_handle(cad, voxel_m=0.0090, cad_normals=normals)
            get_cached_cad_handle(cad, voxel_m=0.0020, cad_normals=normals)
            self._cad_cache[p] = (bbox, cad, normals)
        return self._cad_cache[p]
