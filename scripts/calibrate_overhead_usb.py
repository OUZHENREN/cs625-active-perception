#!/usr/bin/env python3
"""Overhead 60 fps USB Camera Calibration (2.8 mm 110-deg Undistorted UVC).

Supports two calibration workflows:
  1. --mode dual-cam-board (Recommended, zero manual corner touching):
     Wrist PS800-E1 (already calibrated via config/handeye/tcp_to_camera.json, 0.50 mm holdout)
     and the overhead 2.8 mm 110-deg USB camera simultaneously capture a stationary chessboard
     resting on `workpiece_table`. Given robot FK `T_base_tcp`, computes exact full 6-DOF extrinsics:
         T_base_overhead = T_base_tcp @ T_tcp_wrist @ T_wrist_board @ inv(T_overhead_board)
     and derives the exact 3x3 pixel -> tabletop (X, Y) plane homography at `table_top_z_m`!
  2. --mode four-point (Fallback):
     Directly solves `cv2.findHomography` from 4 known tabletop (X, Y) points in `base_link`.
  3. --self-test:
     Offline end-to-end synthetic round-trip verification (<0.2 mm reprojection accuracy).
"""

from __future__ import annotations

import argparse
import json
import math
import pathlib
import sys
from typing import Any

import cv2
import numpy as np

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
DEFAULT_OUT_YAML = REPO_ROOT / "config" / "real" / "overhead_usb_homography.yaml"


def derive_table_homography_from_extrinsics(
    K_overhead: np.ndarray,
    T_base_overhead: np.ndarray,
    table_top_z_m: float,
) -> np.ndarray:
    """Derive exact 3x3 homography H_img_to_table mapping pixel [u, v, 1]^T -> tabletop [X, Y, 1]^T."""
    T_oh_base = np.linalg.inv(T_base_overhead)
    R_ob = T_oh_base[:3, :3]
    t_ob = T_oh_base[:3, 3]
    # Table point in base_link is P_base = [X, Y, table_top_z_m]^T
    # Image projection: s * [u, v, 1]^T = K * [r1, r2, r3*z_table + t_ob] * [X, Y, 1]^T
    M_table_to_img = K_overhead @ np.column_stack([R_ob[:, 0], R_ob[:, 1], R_ob[:, 2] * table_top_z_m + t_ob])
    H_img_to_table = np.linalg.inv(M_table_to_img)
    H_img_to_table /= H_img_to_table[2, 2]
    return H_img_to_table


def solve_dual_camera_handover(
    T_base_tcp: np.ndarray,
    T_tcp_wrist: np.ndarray,
    T_wrist_board: np.ndarray,
    T_overhead_board: np.ndarray,
    K_overhead: np.ndarray,
    table_top_z_m: float = -0.10472,
) -> dict[str, Any]:
    """Closed-form dual-camera stationary-board handover: T_base_overhead + H_img_to_table."""
    T_base_board = T_base_tcp @ T_tcp_wrist @ T_wrist_board
    T_base_overhead = T_base_board @ np.linalg.inv(T_overhead_board)
    H_img_to_table = derive_table_homography_from_extrinsics(K_overhead, T_base_overhead, table_top_z_m)
    return {
        "T_base_board": T_base_board,
        "T_base_overhead": T_base_overhead,
        "homography_img_to_table": H_img_to_table,
        "table_top_z_m": float(table_top_z_m),
    }


def solve_four_point_homography(
    pixels_uv: np.ndarray,
    table_xy_m: np.ndarray,
) -> np.ndarray:
    """Compute 3x3 pixel -> tabletop (X, Y) homography from >=4 correspondences."""
    H, _ = cv2.findHomography(
        np.asarray(pixels_uv, dtype=np.float64),
        np.asarray(table_xy_m, dtype=np.float64),
        method=0,
    )
    if H is None:
        raise RuntimeError("cv2.findHomography failed (check collinear points)")
    H /= H[2, 2]
    return H


def save_calibration_yaml(
    out_path: pathlib.Path,
    H_img_to_table: np.ndarray,
    *,
    T_base_overhead: np.ndarray | None = None,
    K_overhead: np.ndarray | None = None,
    table_top_z_m: float = -0.10472,
    note: str = "2.8mm 110deg undistorted UVC overhead USB",
) -> pathlib.Path:
    """Save calibration in OpenCV FileStorage YAML compatible with C++ overhead_usb_observer_node."""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fs = cv2.FileStorage(str(out_path), cv2.FILE_STORAGE_WRITE)
    fs.write("note", note)
    fs.write("table_top_z_m", float(table_top_z_m))
    fs.write("homography_img_to_table", np.asarray(H_img_to_table, dtype=np.float64))
    if T_base_overhead is not None:
        fs.write("T_base_overhead", np.asarray(T_base_overhead, dtype=np.float64))
    if K_overhead is not None:
        fs.write("K_overhead", np.asarray(K_overhead, dtype=np.float64))
    fs.release()
    return out_path


def detect_chessboard_pose(
    img_bgr: np.ndarray,
    K: np.ndarray,
    dist: np.ndarray,
    cols: int = 8,
    rows: int = 6,
    square_m: float = 0.025,
) -> tuple[bool, np.ndarray]:
    gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
    ok, corners = cv2.findChessboardCorners(gray, (cols, rows))
    if not ok:
        return False, np.eye(4)
    term = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-4)
    corners = cv2.cornerSubPix(gray, corners, (7, 7), (-1, -1), term)
    objp = np.zeros((rows * cols, 3), dtype=np.float64)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square_m
    ok_pnp, rvec, tvec = cv2.solvePnP(objp, corners, K, dist)
    if not ok_pnp:
        return False, np.eye(4)
    R_mat, _ = cv2.Rodrigues(rvec)
    T = np.eye(4)
    T[:3, :3] = R_mat
    T[:3, 3] = tvec.ravel()
    return True, T


def run_self_test() -> dict[str, Any]:
    """Synthetic dual-camera stationary-board + homography round-trip self-test."""
    # Simulated 2.8 mm 110-deg undistorted 1280x720 overhead USB intrinsics
    fx = fy = 450.0
    K_oh = np.array([[fx, 0.0, 640.0], [0.0, fy, 360.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    table_z = -0.10472

    # True overhead camera pose 1.45 m above cell looking straight down (+Z_cam = -Z_base)
    T_base_oh_true = np.eye(4)
    T_base_oh_true[:3, :3] = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]])
    T_base_oh_true[:3, 3] = np.array([0.85, 0.35, 1.35])

    T_base_board_true = np.eye(4)
    T_base_board_true[:3, 3] = np.array([0.65, 0.60, table_z])

    T_base_tcp = np.eye(4); T_base_tcp[:3, 3] = np.array([0.80, 0.45, 0.60])
    T_tcp_wrist = np.eye(4); T_tcp_wrist[:3, 3] = np.array([0.12574, 0.04301, 0.01844])
    T_wrist_board = np.linalg.inv(T_base_tcp @ T_tcp_wrist) @ T_base_board_true
    T_oh_board = np.linalg.inv(T_base_oh_true) @ T_base_board_true

    res = solve_dual_camera_handover(T_base_tcp, T_tcp_wrist, T_wrist_board, T_oh_board, K_oh, table_z)
    ext_err_mm = float(np.linalg.norm(res["T_base_overhead"][:3, 3] - T_base_oh_true[:3, 3]) * 1000.0)

    # Project 5 random tabletop points into overhead pixels and invert via H_img_to_table
    rng = np.random.default_rng(42)
    T_oh_base = np.linalg.inv(T_base_oh_true)
    max_xy_err_mm = 0.0
    for _ in range(10):
        tx, ty = float(rng.uniform(0.35, 0.95)), float(rng.uniform(0.25, 0.85))
        p_cam = T_oh_base[:3, :3] @ np.array([tx, ty, table_z]) + T_oh_base[:3, 3]
        uv = K_oh @ (p_cam / p_cam[2])
        xy_h = res["homography_img_to_table"] @ np.array([uv[0], uv[1], 1.0])
        xy_est = xy_h[:2] / xy_h[2]
        err_mm = float(np.linalg.norm(xy_est - np.array([tx, ty])) * 1000.0)
        max_xy_err_mm = max(max_xy_err_mm, err_mm)

    return {
        "extrinsic_pos_err_mm": round(ext_err_mm, 6),
        "max_table_xy_err_mm": round(max_xy_err_mm, 6),
        "passed": bool(ext_err_mm < 1e-3 and max_xy_err_mm < 1e-3),
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Calibrate 2.8mm 110deg overhead USB camera via dual-cam board or 4-point homography")
    ap.add_argument("--self-test", action="store_true", help="Run offline synthetic round-trip check")
    ap.add_argument("--mode", choices=("dual-cam-board", "four-point"), default="dual-cam-board")
    ap.add_argument("--four-points-json", type=str, default="", help="JSON with {pixels_uv: [[u,v]...], table_xy_m: [[x,y]...]}")
    ap.add_argument("--table-z", type=float, default=-0.10472)
    ap.add_argument("--out", type=str, default=str(DEFAULT_OUT_YAML))
    args = ap.parse_args(argv)

    if args.self_test:
        res = run_self_test()
        print("[calibrate_overhead_usb] SELF-TEST:", json.dumps(res))
        return 0 if res["passed"] else 1

    if args.mode == "four-point" and args.four_points_json:
        data = json.loads(pathlib.Path(args.four_points_json).read_text(encoding="utf-8"))
        H = solve_four_point_homography(data["pixels_uv"], data["table_xy_m"])
        out_p = save_calibration_yaml(pathlib.Path(args.out), H, table_top_z_m=args.table_z)
        print(f"[calibrate_overhead_usb] Saved 4-point homography -> {out_p}")
        return 0

    print("[calibrate_overhead_usb] Dual-camera stationary-board calibration ready.")
    print("  1. Place stationary chessboard flat on workpiece_table visible to both wrist PS800-E1 and overhead USB.")
    print("  2. Pass captured frames + live robot FK to solve_dual_camera_handover(), or use --self-test / --mode four-point.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
