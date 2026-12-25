#!/usr/bin/env python3
"""Windows Host 60 fps USB Camera MJPEG HTTP Bridge for WSL2 CS625 Overhead Observer.

Run on Windows (zero usbipd needed — works immediately once the 2.8 mm 110-deg USB camera is plugged in):
    python win_usb_cam_bridge.py --device 0 --width 1280 --height 720 --fps 60 --port 8090

Then in WSL2, pass `--ros-args -p stream_url:=http://<WIN_HOST_IP>:8090/stream` to
`overhead_usb_observer_node` (or `--stream-url http://<WIN_HOST_IP>:8090/stream` to
`scripts/calibrate_overhead_usb.py`).

Endpoints:
    GET /stream     - multipart/x-mixed-replace 60 fps MJPEG stream
    GET /snapshot   - single latest JPEG frame (for 1-minute dual-camera chessboard calibration)
    GET /health     - JSON camera fps / resolution / frame count
"""

from __future__ import annotations

import argparse
import json
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2


class CameraGrabber:
    def __init__(self, device: int, width: int, height: int, fps: int, quality: int = 85) -> None:
        self.device = device
        self.width = width
        self.height = height
        self.fps = fps
        self.quality = quality
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._jpeg: bytes = b""
        self._seq: int = 0
        self._actual_res: tuple[int, int] = (0, 0)
        self._measured_fps: float = 0.0
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        backend = cv2.CAP_DSHOW if sys.platform.startswith("win") else cv2.CAP_V4L2
        cap = cv2.VideoCapture(self.device, backend)
        if not cap.isOpened():
            cap = cv2.VideoCapture(self.device)
        if not cap.isOpened():
            raise RuntimeError(f"Cannot open USB camera device {self.device}")
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS, self.fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self._cap = cap
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self) -> None:
        t_win = time.perf_counter()
        n_win = 0
        params = [int(cv2.IMWRITE_JPEG_QUALITY), int(self.quality)]
        while not self._stop.is_set():
            ok, frame = self._cap.read()
            if not ok or frame is None:
                time.sleep(0.01)
                continue
            ok_enc, buf = cv2.imencode(".jpg", frame, params)
            if not ok_enc:
                continue
            data = buf.tobytes()
            n_win += 1
            now = time.perf_counter()
            if now - t_win >= 1.0:
                fps_est = n_win / (now - t_win)
                t_win = now
                n_win = 0
            else:
                fps_est = None
            with self._cond:
                self._jpeg = data
                self._seq += 1
                self._actual_res = (frame.shape[1], frame.shape[0])
                if fps_est is not None:
                    self._measured_fps = round(fps_est, 1)
                self._cond.notify_all()

    def get_frame(self, last_seq: int = -1, timeout: float = 1.0) -> tuple[bytes, int]:
        with self._cond:
            if self._seq == last_seq:
                self._cond.wait(timeout=timeout)
            return self._jpeg, self._seq

    def stats(self) -> dict:
        with self._lock:
            return {
                "ok": self._seq > 0,
                "device": self.device,
                "resolution": [self._actual_res[0], self._actual_res[1]],
                "fps": self._measured_fps,
                "frames": self._seq,
            }

    def stop(self) -> None:
        self._stop.set()
        if hasattr(self, "_cap"):
            self._cap.release()


def make_handler(grabber: CameraGrabber):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):  # noqa: ARG002
            return

        def do_GET(self):
            if self.path.startswith("/health"):
                body = json.dumps(grabber.stats()).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            if self.path.startswith("/snapshot"):
                jpg, _ = grabber.get_frame(timeout=2.0)
                if not jpg:
                    self.send_error(503, "Camera warming up")
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(jpg)))
                self.end_headers()
                self.wfile.write(jpg)
                return

            if self.path.startswith("/stream"):
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                seq = -1
                try:
                    while True:
                        jpg, seq = grabber.get_frame(last_seq=seq, timeout=1.0)
                        if not jpg:
                            continue
                        header = (
                            b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                            + str(len(jpg)).encode("ascii")
                            + b"\r\n\r\n"
                        )
                        self.wfile.write(header + jpg + b"\r\n")
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return

            self.send_error(404, "Use /stream, /snapshot, or /health")

    return Handler


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--device", type=int, default=0)
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--fps", type=int, default=60)
    ap.add_argument("--quality", type=int, default=85)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8090)
    args = ap.parse_args(argv)

    grabber = CameraGrabber(args.device, args.width, args.height, args.fps, args.quality)
    grabber.start()
    server = ThreadingHTTPServer((args.host, args.port), make_handler(grabber))
    print(
        f"[win_usb_cam_bridge] Streaming USB device {args.device} ({args.width}x{args.height}@{args.fps}fps) "
        f"-> http://{args.host}:{args.port}/stream  |  /snapshot  |  /health",
        flush=True,
    )
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        grabber.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
