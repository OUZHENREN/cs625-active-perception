#!/usr/bin/env python3
"""Live 15-frame intrinsics & distortion calibration for the overhead 2.8mm 110-deg USB camera.

Subscribes to `/overhead_usb/image_raw` (no need to stop overhead_usb_observer_node or Web HMI!),
automatically captures 15 spatially & angularly diverse views of the Q12-340-25 (11x8, 25 mm)
chessboard, computes exact `K_overhead` & `dist_overhead` via `cv2.calibrateCamera`, and writes
`config/real/overhead_usb_intrinsics.json`.
"""

from __future__ import annotations

import argparse
import json
import pathlib
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

REPO = pathlib.Path(__file__).resolve().parents[1]
DEFAULT_OUT = REPO / "config" / "real" / "overhead_usb_intrinsics.json"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--cols", type=int, default=11)
    ap.add_argument("--rows", type=int, default=8)
    ap.add_argument("--square-mm", type=float, default=25.0)
    ap.add_argument("--target-frames", type=int, default=15)
    ap.add_argument("--timeout", type=float, default=120.0)
    ap.add_argument("--out", type=pathlib.Path, default=DEFAULT_OUT)
    args = ap.parse_args()

    objp = np.zeros((args.rows * args.cols, 3), dtype=np.float32)
    objp[:, :2] = np.mgrid[0 : args.cols, 0 : args.rows].T.reshape(-1, 2) * (args.square_mm / 1000.0)

    objpoints: list[np.ndarray] = []
    imgpoints: list[np.ndarray] = []
    accepted_sigs: list[tuple[np.ndarray, float, float]] = []
    img_size: tuple[int, int] | None = None
    last_accept_t = 0.0
    latest: dict = {"img": None, "seq": 0}

    rclpy.init()
    node = rclpy.create_node("overhead_usb_intrinsics_cal")

    def _on_img(msg: Image) -> None:
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        if msg.encoding.lower() == "rgb8":
            arr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
        latest["img"] = arr.copy()
        latest["seq"] += 1

    node.create_subscription(Image, "/overhead_usb/image_raw", _on_img, qos_profile_sensor_data)

    print(
        f"[内参采集] 已启动：目标 {args.target_frames} 帧（棋盘格 {args.cols}x{args.rows}, {args.square_mm:.0f} mm），"
        f"限时 {args.timeout:.0f} s，请开始移动并微倾棋盘格...",
        flush=True,
    )
    t_start = time.time()
    last_seq = 0
    save_dir = REPO / "runtime" / "overhead_cal" / "intrinsics_frames"
    save_dir.mkdir(parents=True, exist_ok=True)

    try:
        while len(imgpoints) < args.target_frames and (time.time() - t_start) < args.timeout:
            rclpy.spin_once(node, timeout_sec=0.1)
            if latest["seq"] == last_seq or latest["img"] is None:
                continue
            last_seq = latest["seq"]
            now = time.time()
            if now - last_accept_t < 1.2:
                continue

            bgr = latest["img"]
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            img_size = (gray.shape[1], gray.shape[0])
            ok, corners = cv2.findChessboardCornersSB(gray, (args.cols, args.rows))
            if not ok or corners is None:
                continue

            pts2 = corners.reshape(-1, 2)
            # Motion-blur sharpness check inside board ROI
            x0, y0 = np.maximum(0, np.floor(pts2.min(axis=0)).astype(int) - 4)
            x1, y1 = np.minimum([gray.shape[1], gray.shape[0]], np.ceil(pts2.max(axis=0)).astype(int) + 4)
            roi = gray[y0:y1, x0:x1]
            sharp = float(cv2.Laplacian(roi, cv2.CV_64F).var()) if roi.size > 100 else 0.0
            if sharp < 80.0:
                continue

            ctr = pts2.mean(axis=0)
            v_x = pts2[args.cols - 1] - pts2[0]
            v_y = pts2[(args.rows - 1) * args.cols] - pts2[0]
            scale_px = float(np.linalg.norm(v_x) + np.linalg.norm(v_y))
            ang_deg = float(np.degrees(np.arctan2(v_x[1], v_x[0])))

            # Require spatial or angular diversity from previously accepted frames
            diverse = True
            for p_ctr, p_scale, p_ang in accepted_sigs:
                d_px = float(np.linalg.norm(ctr - p_ctr))
                d_ang = abs(((ang_deg - p_ang + 180.0) % 360.0) - 180.0)
                d_sc = abs(scale_px - p_scale) / max(p_scale, 1.0)
                if d_px < 48.0 and d_ang < 10.0 and d_sc < 0.08:
                    diverse = False
                    break
            if not diverse:
                continue

            objpoints.append(objp)
            imgpoints.append(corners.astype(np.float32))
            accepted_sigs.append((ctr, scale_px, ang_deg))
            last_accept_t = now
            idx = len(imgpoints)
            cv2.imwrite(str(save_dir / f"f{idx:02d}.jpg"), bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 88])
            print(
                f"[内参采集] 已收 {idx:2d}/{args.target_frames} 帧 | 中心=({ctr[0]:.0f},{ctr[1]:.0f})px "
                f"| 角度={ang_deg:+.1f}° | 锐度={sharp:.0f} | 已用 {now - t_start:.1f}s",
                flush=True,
            )
    finally:
        node.destroy_node()
        rclpy.shutdown()

    n_got = len(imgpoints)
    if n_got < 6 or img_size is None:
        print(f"[内参采集] 失败：仅收到 {n_got} 帧（至少需要 6 帧）", flush=True)
        return 2

    rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(objpoints, imgpoints, img_size, None, None)
    per_view_err = []
    for i in range(n_got):
        proj, _ = cv2.projectPoints(objpoints[i], rvecs[i], tvecs[i], K, dist)
        err = float(np.sqrt(np.mean(np.sum((imgpoints[i].reshape(-1, 2) - proj.reshape(-1, 2)) ** 2, axis=1))))
        per_view_err.append(round(err, 3))

    payload = {
        "source": f"live 15-frame Q12-340-25 ({args.cols}x{args.rows}, {args.square_mm}mm) calibration",
        "stamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "camera": "LRCP 1080P-60fps (2.8mm 110deg UVC)",
        "width": int(img_size[0]),
        "height": int(img_size[1]),
        "frames_used": int(n_got),
        "rms_reproj_px": round(float(rms), 4),
        "per_view_rms_px": per_view_err,
        "fx": round(float(K[0, 0]), 3),
        "fy": round(float(K[1, 1]), 3),
        "cx": round(float(K[0, 2]), 3),
        "cy": round(float(K[1, 2]), 3),
        "K": [[round(float(v), 4) for v in row] for row in K],
        "dist": [round(float(v), 6) for v in dist.ravel().tolist()],
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(
        f"[内参完成] {n_got} 帧标定完成！RMS 重投影误差 = {rms:.3f} px | "
        f"fx={payload['fx']}, fy={payload['fy']}, cx={payload['cx']}, cy={payload['cy']} | "
        f"dist={payload['dist']} -> {args.out}",
        flush=True,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
