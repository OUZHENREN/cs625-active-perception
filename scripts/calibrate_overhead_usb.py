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
HAND_EYE_JSON = REPO_ROOT / "config" / "handeye" / "tcp_to_camera.json"
WRIST_INTRINSICS_JSON = REPO_ROOT / "config" / "real" / "camera_intrinsics.json"
WORKPIECE_DIMS_M = (0.455, 0.131, 0.465)  # L (X), W (Y), H (Z) upright on workpiece_table


def derive_plane_homography_from_extrinsics(
    K_overhead: np.ndarray,
    T_base_overhead: np.ndarray,
    plane_z_m: float,
) -> np.ndarray:
    """Derive exact 3x3 homography H_img_to_plane mapping pixel [u, v, 1]^T -> [X, Y, 1]^T at z=plane_z_m."""
    T_oh_base = np.linalg.inv(T_base_overhead)
    R_ob = T_oh_base[:3, :3]
    t_ob = T_oh_base[:3, 3]
    M_plane_to_img = K_overhead @ np.column_stack([R_ob[:, 0], R_ob[:, 1], R_ob[:, 2] * plane_z_m + t_ob])
    H_img_to_plane = np.linalg.inv(M_plane_to_img)
    H_img_to_plane /= H_img_to_plane[2, 2]
    return H_img_to_plane


def derive_table_homography_from_extrinsics(
    K_overhead: np.ndarray,
    T_base_overhead: np.ndarray,
    table_top_z_m: float,
) -> np.ndarray:
    """Derive exact 3x3 homography H_img_to_table mapping pixel [u, v, 1]^T -> tabletop [X, Y, 1]^T."""
    return derive_plane_homography_from_extrinsics(K_overhead, T_base_overhead, table_top_z_m)


def solve_dual_camera_handover(
    T_base_tcp: np.ndarray,
    T_tcp_wrist: np.ndarray,
    T_wrist_board: np.ndarray,
    T_overhead_board: np.ndarray,
    K_overhead: np.ndarray,
    table_top_z_m: float = -0.10472,
    workpiece_height_m: float = WORKPIECE_DIMS_M[2],
) -> dict[str, Any]:
    """Closed-form dual-camera stationary-board handover for arbitrary nadir OR tilted (15°-50°) USB mount."""
    T_base_board = T_base_tcp @ T_tcp_wrist @ T_wrist_board
    T_base_overhead = T_base_board @ np.linalg.inv(T_overhead_board)
    H_img_to_table = derive_plane_homography_from_extrinsics(K_overhead, T_base_overhead, table_top_z_m)
    H_img_to_mid = derive_plane_homography_from_extrinsics(
        K_overhead, T_base_overhead, table_top_z_m + 0.5 * workpiece_height_m
    )
    H_img_to_top = derive_plane_homography_from_extrinsics(
        K_overhead, T_base_overhead, table_top_z_m + workpiece_height_m
    )
    # Camera optical axis tilt angle from vertical nadir (-Z_base)
    opt_z_base = T_base_overhead[:3, 2]
    tilt_deg = math.degrees(math.acos(float(np.clip(-opt_z_base[2], -1.0, 1.0))))
    return {
        "T_base_board": T_base_board,
        "T_base_overhead": T_base_overhead,
        "homography_img_to_table": H_img_to_table,
        "homography_img_to_mid": H_img_to_mid,
        "homography_img_to_top": H_img_to_top,
        "table_top_z_m": float(table_top_z_m),
        "workpiece_height_m": float(workpiece_height_m),
        "camera_tilt_deg": round(tilt_deg, 2),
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
    dist_overhead: np.ndarray | None = None,
    H_img_to_mid: np.ndarray | None = None,
    H_img_to_top: np.ndarray | None = None,
    table_top_z_m: float = -0.10472,
    workpiece_height_m: float = WORKPIECE_DIMS_M[2],
    note: str = "60fps UVC overhead/tilted USB 6-DOF extrinsics + multi-plane homographies",
) -> pathlib.Path:
    """Save calibration in OpenCV FileStorage YAML compatible with C++ overhead_usb_observer_node."""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fs = cv2.FileStorage(str(out_path), cv2.FILE_STORAGE_WRITE)
    fs.write("note", note)
    fs.write("table_top_z_m", float(table_top_z_m))
    fs.write("workpiece_height_m", float(workpiece_height_m))
    fs.write("homography_img_to_table", np.asarray(H_img_to_table, dtype=np.float64))
    if H_img_to_mid is not None:
        fs.write("homography_img_to_mid", np.asarray(H_img_to_mid, dtype=np.float64))
    if H_img_to_top is not None:
        fs.write("homography_img_to_top", np.asarray(H_img_to_top, dtype=np.float64))
    if T_base_overhead is not None:
        fs.write("T_base_overhead", np.asarray(T_base_overhead, dtype=np.float64))
    if K_overhead is not None:
        fs.write("K_overhead", np.asarray(K_overhead, dtype=np.float64))
    if dist_overhead is not None:
        fs.write("dist_overhead", np.asarray(dist_overhead, dtype=np.float64).reshape(1, -1))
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


def _project_upright_box_hull(
    K: np.ndarray,
    T_oh_base: np.ndarray,
    cx: float,
    cy: float,
    yaw_rad: float,
    table_z: float,
    dims: tuple[float, float, float] = WORKPIECE_DIMS_M,
) -> np.ndarray:
    """Project the 8 corners of an upright 3D box sitting on table_z and return its 2D convex hull."""
    hx, hy, h = 0.5 * dims[0], 0.5 * dims[1], dims[2]
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    R_z = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    corners_local = np.array(
        [[sx * hx, sy * hy, sz * h] for sx in (-1, 1) for sy in (-1, 1) for sz in (0, 1)],
        dtype=np.float64,
    )
    pts_base = (R_z @ corners_local.T).T + np.array([cx, cy, table_z], dtype=np.float64)
    pts_cam = (T_oh_base[:3, :3] @ pts_base.T).T + T_oh_base[:3, 3]
    uv = (K @ (pts_cam / pts_cam[:, 2:3]).T).T[:, :2]
    hull = cv2.convexHull(uv.astype(np.float32))
    return hull.reshape(-1, 2)


def _look_at_pose(cam_pos: np.ndarray, target: np.ndarray) -> np.ndarray:
    z_axis = target - cam_pos
    z_axis = z_axis / np.linalg.norm(z_axis)
    up_ref = np.array([0.0, 1.0, 0.0]) if abs(z_axis[1]) < 0.9 else np.array([1.0, 0.0, 0.0])
    x_axis = np.cross(up_ref, z_axis)
    x_axis = x_axis / np.linalg.norm(x_axis)
    y_axis = np.cross(z_axis, x_axis)
    T = np.eye(4, dtype=np.float64)
    T[:3, 0] = x_axis
    T[:3, 1] = y_axis
    T[:3, 2] = z_axis
    T[:3, 3] = cam_pos
    return T


def run_self_test() -> dict[str, Any]:
    """Synthetic dual-camera stationary-board + tilted-mount (0° / 30° / 45°) parallax self-test."""
    fx = fy = 620.0
    W, H_img = 1280, 720
    K_oh = np.array([[fx, 0.0, W * 0.5], [0.0, fy, H_img * 0.5], [0.0, 0.0, 1.0]], dtype=np.float64)
    table_z = -0.10472
    look_target = np.array([0.85, 0.35, table_z + 0.15])

    T_base_board_true = np.eye(4)
    T_base_board_true[:3, 3] = np.array([0.65, 0.60, table_z])
    T_base_tcp = np.eye(4)
    T_base_tcp[:3, 3] = np.array([0.80, 0.45, 0.60])
    T_tcp_wrist = np.eye(4)
    T_tcp_wrist[:3, 3] = np.array([0.12574, 0.04301, 0.01844])
    T_wrist_board = np.linalg.inv(T_base_tcp @ T_tcp_wrist) @ T_base_board_true

    mount_cases = [
        ("nadir_0deg", np.array([0.85, 0.35, 1.35]), True),
        ("tilted_30deg", look_target + np.array([0.0, 1.45 * math.sin(math.radians(30)), 1.45 * math.cos(math.radians(30))]), False),
        ("tilted_45deg", look_target + np.array([-0.55, 1.30 * math.sin(math.radians(42)), 1.30 * math.cos(math.radians(42))]), False),
    ]

    rng = np.random.default_rng(42)
    per_mount: list[dict[str, Any]] = []
    max_ext_err = 0.0
    max_xy_err = 0.0
    max_mid_err = 0.0
    all_ok = True

    for label, cam_pos, is_nadir in mount_cases:
        if is_nadir:
            T_base_oh_true = np.eye(4)
            T_base_oh_true[:3, :3] = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]])
            T_base_oh_true[:3, 3] = cam_pos
        else:
            T_base_oh_true = _look_at_pose(cam_pos, look_target)

        T_oh_board = np.linalg.inv(T_base_oh_true) @ T_base_board_true
        res = solve_dual_camera_handover(T_base_tcp, T_tcp_wrist, T_wrist_board, T_oh_board, K_oh, table_z)
        ext_err_mm = float(np.linalg.norm(res["T_base_overhead"][:3, 3] - T_base_oh_true[:3, 3]) * 1000.0)
        max_ext_err = max(max_ext_err, ext_err_mm)

        T_oh_base = np.linalg.inv(T_base_oh_true)
        xy_err = 0.0
        for _ in range(10):
            tx, ty = float(rng.uniform(0.45, 1.05)), float(rng.uniform(0.25, 0.85))
            p_cam = T_oh_base[:3, :3] @ np.array([tx, ty, table_z]) + T_oh_base[:3, 3]
            uv = K_oh @ (p_cam / p_cam[2])
            xy_h = res["homography_img_to_table"] @ np.array([uv[0], uv[1], 1.0])
            xy_est = xy_h[:2] / xy_h[2]
            xy_err = max(xy_err, float(np.linalg.norm(xy_est - np.array([tx, ty])) * 1000.0))
        max_xy_err = max(max_xy_err, xy_err)

        # Parallax test on upright 465 mm workpiece:
        #   1) Naive H_table centroid: up to 269 mm parallax error at 47° tilt!
        #   2) Midplane H_mid seed: cuts parallax by ~80-85% (to ~30-42 mm, small bias from closer top face)
        #   3) 3D upright-box convex-hull IoU refinement (matches C++17 overhead_usb_observer_node): < 10 mm / < 3°!
        wx, wy, wyaw = 0.82, 0.58, math.radians(22.0)
        hull = _project_upright_box_hull(K_oh, T_oh_base, wx, wy, wyaw, table_z)
        mask = np.zeros((H_img, W), dtype=np.uint8)
        cv2.fillConvexPoly(mask, np.round(hull).astype(np.int32), 255)
        m = cv2.moments(mask)
        cu, cv_p = m["m10"] / max(m["m00"], 1.0), m["m01"] / max(m["m00"], 1.0)
        p_naive = res["homography_img_to_table"] @ np.array([cu, cv_p, 1.0])
        naive_err_mm = float(np.linalg.norm((p_naive[:2] / p_naive[2]) - np.array([wx, wy])) * 1000.0)
        p_mid = res["homography_img_to_mid"] @ np.array([cu, cv_p, 1.0])
        seed_xy = p_mid[:2] / p_mid[2]
        mid_err_mm = float(np.linalg.norm(seed_xy - np.array([wx, wy])) * 1000.0)
        max_mid_err = max(max_mid_err, mid_err_mm)

        # 3D box silhouette IoU refinement (coarse yaw -> local x,y,yaw)
        scale = 0.25
        fg_small = cv2.resize(mask, (int(W * scale), int(H_img * scale)), interpolation=cv2.INTER_NEAREST)

        def _iou_at(cx: float, cy: float, yaw_r: float) -> float:
            h2 = _project_upright_box_hull(K_oh, T_oh_base, cx, cy, yaw_r, table_z)
            pr = np.zeros_like(fg_small)
            cv2.fillConvexPoly(pr, np.round(h2 * scale).astype(np.int32), 255)
            inter = int(np.count_nonzero(cv2.bitwise_and(pr, fg_small)))
            uni = int(np.count_nonzero(cv2.bitwise_or(pr, fg_small)))
            return float(inter) / float(max(uni, 1))

        best_iou, best_pose = -1.0, (float(seed_xy[0]), float(seed_xy[1]), 0.0)
        for deg in range(-90, 90, 15):
            sc = _iou_at(float(seed_xy[0]), float(seed_xy[1]), math.radians(deg))
            if sc > best_iou:
                best_iou, best_pose = sc, (float(seed_xy[0]), float(seed_xy[1]), math.radians(deg))
        for step_xy, step_deg in ((0.025, 6.0), (0.010, 2.5), (0.004, 1.0)):
            bx, by, byaw = best_pose
            for dx in (-step_xy, 0.0, step_xy):
                for dy in (-step_xy, 0.0, step_xy):
                    for dd in (-step_deg, 0.0, step_deg):
                        sc = _iou_at(bx + dx, by + dy, byaw + math.radians(dd))
                        if sc > best_iou:
                            best_iou, best_pose = sc, (bx + dx, by + dy, byaw + math.radians(dd))
        box3d_err_mm = float(np.linalg.norm(np.array(best_pose[:2]) - np.array([wx, wy])) * 1000.0)
        yaw_diff = abs((math.degrees(best_pose[2] - wyaw) + 90.0) % 180.0 - 90.0)

        ok_case = (ext_err_mm < 1e-3) and (xy_err < 1e-3) and (box3d_err_mm < 10.0) and (yaw_diff < 3.0)
        all_ok = all_ok and ok_case
        per_mount.append({
            "mount": label,
            "tilt_deg": res["camera_tilt_deg"],
            "extrinsic_pos_err_mm": round(ext_err_mm, 6),
            "max_table_xy_err_mm": round(xy_err, 6),
            "naive_table_parallax_mm": round(naive_err_mm, 1),
            "midplane_seed_err_mm": round(mid_err_mm, 1),
            "box3d_iou": round(best_iou, 3),
            "box3d_pos_err_mm": round(box3d_err_mm, 2),
            "box3d_yaw_err_deg": round(yaw_diff, 2),
            "ok": ok_case,
        })

    return {
        "extrinsic_pos_err_mm": round(max_ext_err, 6),
        "max_table_xy_err_mm": round(max_xy_err, 6),
        "max_midplane_err_mm": round(max_mid_err, 2),
        "max_box3d_pos_err_mm": round(max(m["box3d_pos_err_mm"] for m in per_mount), 2),
        "mounts": per_mount,
        "passed": bool(all_ok),
    }


def _load_matrix4_from_handeye(path: pathlib.Path = HAND_EYE_JSON) -> np.ndarray:
    d = json.loads(path.read_text(encoding="utf-8"))
    M = np.asarray(d["T_tcp_cam"], dtype=np.float64)
    if M.shape == (4, 4):
        return M
    raise ValueError(f"Invalid T_tcp_cam in {path}")


def _load_K_dist_json(path: pathlib.Path) -> tuple[np.ndarray, np.ndarray]:
    d = json.loads(path.read_text(encoding="utf-8"))
    K = np.array(
        [[float(d["fx"]), 0.0, float(d["cx"])], [0.0, float(d["fy"]), float(d["cy"])], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    dist = np.asarray(d.get("dist", [0.0, 0.0, 0.0, 0.0, 0.0]), dtype=np.float64).reshape(-1)
    return K, dist


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        description="Calibrate nadir or tilted (15°-50°) 60 fps USB camera via dual-cam chessboard or 4-point homography"
    )
    ap.add_argument("--self-test", action="store_true", help="Run offline synthetic round-trip check (0°/30°/45° tilt)")
    ap.add_argument("--mode", choices=("dual-cam-board", "four-point"), default="dual-cam-board")
    ap.add_argument("--four-points-json", type=str, default="", help="JSON with {pixels_uv: [[u,v]...], table_xy_m: [[x,y]...]}")
    ap.add_argument("--wrist-image", type=str, default="", help="Captured wrist PS800-E1 chessboard image")
    ap.add_argument("--overhead-image", type=str, default="", help="Captured overhead/tilted USB chessboard image")
    ap.add_argument("--stream-url", type=str, default="", help="Live Windows MJPEG/snapshot HTTP URL (e.g. http://<WIN_IP>:8090/snapshot or /stream)")
    ap.add_argument("--device", type=int, default=-1, help="Direct V4L2 /dev/video<N> index (when USB passed via usbipd)")
    ap.add_argument("--robot-tcp-json", type=str, default="", help="JSON with {translation:[x,y,z], quaternion:[x,y,z,w]} for T_base_tcp")
    ap.add_argument("--overhead-intrinsics", type=str, default="", help="JSON with {fx,fy,cx,cy,dist} for USB camera")
    ap.add_argument("--board-cols", type=int, default=8)
    ap.add_argument("--board-rows", type=int, default=6)
    ap.add_argument("--square-mm", type=float, default=25.0)
    ap.add_argument("--table-z", type=float, default=-0.10472)
    ap.add_argument("--out", type=str, default=str(DEFAULT_OUT_YAML))
    args = ap.parse_args(argv)

    if args.self_test:
        res = run_self_test()
        print("[calibrate_overhead_usb] SELF-TEST:", json.dumps(res, ensure_ascii=False))
        return 0 if res["passed"] else 1

    if args.mode == "four-point" and args.four_points_json:
        data = json.loads(pathlib.Path(args.four_points_json).read_text(encoding="utf-8"))
        H = solve_four_point_homography(data["pixels_uv"], data["table_xy_m"])
        out_p = save_calibration_yaml(pathlib.Path(args.out), H, table_top_z_m=args.table_z)
        print(f"[calibrate_overhead_usb] Saved 4-point homography -> {out_p}")
        return 0

    if args.mode == "dual-cam-board" and args.wrist_image and (args.overhead_image or args.stream_url or args.device >= 0) and args.robot_tcp_json:
        from scipy.spatial.transform import Rotation as R

        w_img = cv2.imread(args.wrist_image)
        o_img = None
        if args.overhead_image:
            o_img = cv2.imread(args.overhead_image)
        elif args.stream_url:
            if args.stream_url.rstrip("/").endswith("/snapshot"):
                import urllib.request
                with urllib.request.urlopen(args.stream_url, timeout=5.0) as resp:
                    arr = np.frombuffer(resp.read(), dtype=np.uint8)
                o_img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
            else:
                cap = cv2.VideoCapture(args.stream_url)
                ok_f, frm = cap.read()
                cap.release()
                o_img = frm if ok_f else None
        elif args.device >= 0:
            cap = cv2.VideoCapture(args.device)
            ok_f, frm = cap.read()
            cap.release()
            o_img = frm if ok_f else None
        if w_img is None or o_img is None:
            print("[calibrate_overhead_usb] ERROR: cannot read wrist or overhead chessboard image", file=sys.stderr)
            return 2
        K_w, dist_w = _load_K_dist_json(WRIST_INTRINSICS_JSON)
        if args.overhead_intrinsics:
            K_o, dist_o = _load_K_dist_json(pathlib.Path(args.overhead_intrinsics))
        else:
            h_o, w_o = o_img.shape[:2]
            f_est = 0.55 * float(w_o)
            K_o = np.array([[f_est, 0.0, w_o * 0.5], [0.0, f_est, h_o * 0.5], [0.0, 0.0, 1.0]], dtype=np.float64)
            dist_o = np.zeros(5, dtype=np.float64)
        ok_w, T_wb = detect_chessboard_pose(w_img, K_w, dist_w, args.board_cols, args.board_rows, args.square_mm / 1000.0)
        ok_o, T_ob = detect_chessboard_pose(o_img, K_o, dist_o, args.board_cols, args.board_rows, args.square_mm / 1000.0)
        if not ok_w or not ok_o:
            print(f"[calibrate_overhead_usb] ERROR: chessboard detection failed (wrist={ok_w}, overhead={ok_o})", file=sys.stderr)
            return 3
        tcp_d = json.loads(pathlib.Path(args.robot_tcp_json).read_text(encoding="utf-8"))
        T_base_tcp = np.eye(4, dtype=np.float64)
        T_base_tcp[:3, 3] = np.asarray(tcp_d["translation"], dtype=np.float64)
        T_base_tcp[:3, :3] = R.from_quat(np.asarray(tcp_d["quaternion"], dtype=np.float64)).as_matrix()
        T_tcp_wrist = _load_matrix4_from_handeye(HAND_EYE_JSON)
        res = solve_dual_camera_handover(T_base_tcp, T_tcp_wrist, T_wb, T_ob, K_o, table_top_z_m=args.table_z)
        out_p = save_calibration_yaml(
            pathlib.Path(args.out),
            res["homography_img_to_table"],
            T_base_overhead=res["T_base_overhead"],
            K_overhead=K_o,
            dist_overhead=dist_o,
            H_img_to_mid=res["homography_img_to_mid"],
            H_img_to_top=res["homography_img_to_top"],
            table_top_z_m=args.table_z,
        )
        print(f"[calibrate_overhead_usb] Saved 6-DOF tilted calibration (tilt={res['camera_tilt_deg']}°) -> {out_p}")
        return 0

    print("[calibrate_overhead_usb] Dual-camera stationary-board 6-DOF calibration ready (supports 0°-50° tilt).")
    print("  1. Place stationary chessboard on workpiece_table visible to both wrist PS800-E1 and tilted USB camera.")
    print("  2. Run --mode dual-cam-board --wrist-image ... --overhead-image ... --robot-tcp-json ... (or --self-test).")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
