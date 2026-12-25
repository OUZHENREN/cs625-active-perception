#!/usr/bin/env python3
"""D1 数据入口：在固定观测位按组采集工件 RGB-D，落盘并给出重复性统计。

为什么单独一个脚本
------------------
D0 普查已经确定了默认档（modeling，1280×960，深度 0.8 fps、有效点约 76%）。
这一步只做一件事：把"相机给的数据"按固定格式、可复现地存下来，并当场算出
重复性——后面粗测量/精配准的每一个结论都建立在这批数据上。

它不动机械臂、不碰夹爪：机械臂停在观测位，人负责转动/摆放工件，脚本只管采。

落盘格式（每个组一个目录）
--------------------------
    runtime/vision_dataset/<时间戳>/
        summary.md          人读的结论表
        metrics.csv         机读的指标
        g00/color.png       一组里的第一帧彩色
        g00/depth.npy       N 帧的中位深度（float32，米）
        g00/cloud.npy       由中位深度反投影的点云（N×3，相机光学系，米）
        g00/meta.json       内参、帧数、逐帧统计、时间戳
        g01/ … gNN/

重复性怎么算
------------
同一组内 N 帧逐像素比较：只在"每帧都有效"的像素上求时间方向的标准差，取中位数。
这个数就是"相机停着不动时，深度读数抖多少毫米"——D1 的验收线是 ≤ 2 mm。
"""

from __future__ import annotations

import argparse
import csv
import json
import pathlib
import sys
import time

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import polarizer_ab as pab                    # 复用反投影/点距/空洞率，避免两套口径

REPO = pathlib.Path(__file__).resolve().parents[1]
DEFAULT_OUT = REPO / "runtime" / "vision_dataset"


def grab_frames(count: int, timeout: float, *, _shared=None) -> dict:
    """采 count 帧（彩色 + 深度 + 内参）；只收新帧，按 header 时间去重。

    2026-12-22 修复：
      1) 等待条件必须同时满足 `len(depth) >= count` 且 `info is not None`（此前深度先到即退出导致误报缺内参）；
      2) 支持复用同一 ROS 2 节点连续采多组，避免每组重复 DDS 发现耗时。
    """
    import rclpy
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CameraInfo, Image

    owns_node = _shared is None
    if owns_node:
        rclpy.init(args=None)
        node = rclpy.create_node("vision_capture")
        qos = QoSProfile(depth=3, history=HistoryPolicy.KEEP_LAST)
        qos.reliability = ReliabilityPolicy.RELIABLE
        shared = {"node": node, "info": None, "seen": set(), "cur": None}

        def on_info(message):
            if shared["info"] is None:
                shared["info"] = {"k": list(message.k), "width": message.width, "height": message.height}

        def on_depth(message):
            cur = shared["cur"]
            if cur is None or len(cur["depth"]) >= cur["want"]:
                return
            key = int(message.header.stamp.sec) * 1_000_000_000 + int(message.header.stamp.nanosec)
            if key in shared["seen"]:
                return
            shared["seen"].add(key)
            cur["encoding"] = message.encoding
            if message.encoding == "16UC1":
                depth = np.frombuffer(bytes(message.data), dtype=np.uint16).reshape(
                    message.height, message.width).astype(np.float32) / 1000.0
            elif message.encoding == "32FC1":
                depth = np.frombuffer(bytes(message.data), dtype=np.float32).reshape(
                    message.height, message.width).copy()
            else:
                return
            cur["depth"].append(depth)
            cur["stamps"].append(float(message.header.stamp.sec)
                                 + float(message.header.stamp.nanosec) * 1e-9)

        def on_colour(message):
            cur = shared["cur"]
            if cur is None or len(cur["colour"]) >= 1:
                return
            try:
                cur["colour"].append(np.frombuffer(bytes(message.data), dtype=np.uint8).reshape(
                    message.height, message.width, 3).copy())
            except ValueError:
                pass

        node.create_subscription(Image, "/camera/depth/image_raw", on_depth, qos)
        node.create_subscription(Image, "/camera/color/image_raw", on_colour, qos)
        node.create_subscription(CameraInfo, "/camera/color/camera_info", on_info, qos)
    else:
        shared = _shared
        node = shared["node"]

    cur = {"depth": [], "colour": [], "stamps": [], "encoding": "", "want": int(count)}
    shared["cur"] = cur
    deadline = time.time() + max(float(timeout), max(20.0, float(count) * 8.0))
    while time.time() < deadline and (len(cur["depth"]) < count or shared["info"] is None):
        rclpy.spin_once(node, timeout_sec=0.15)
    shared["cur"] = None
    state = {
        "depth": cur["depth"],
        "colour": cur["colour"],
        "stamps": cur["stamps"],
        "info": shared["info"],
        "encoding": cur["encoding"],
    }
    if owns_node:
        node.destroy_node()
        rclpy.shutdown()
    return state


def _open_shared_capture(external_node=None):
    import rclpy
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CameraInfo, Image

    owns_node = external_node is None
    owns_rclpy = False
    if owns_node:
        if not rclpy.ok():
            rclpy.init(args=None)
            owns_rclpy = True
        node = rclpy.create_node("vision_capture")
    else:
        node = external_node
    qos = QoSProfile(depth=3, history=HistoryPolicy.KEEP_LAST)
    qos.reliability = ReliabilityPolicy.RELIABLE
    shared = {
        "node": node, "info": None, "seen": set(), "cur": None,
        "owns_rclpy": owns_rclpy, "owns_node": owns_node, "subs": [],
    }

    def on_info(message):
        if shared["info"] is None:
            shared["info"] = {"k": list(message.k), "width": message.width, "height": message.height}

    def on_depth(message):
        cur = shared["cur"]
        if cur is None or len(cur["depth"]) >= cur["want"]:
            return
        key = int(message.header.stamp.sec) * 1_000_000_000 + int(message.header.stamp.nanosec)
        if key in shared["seen"]:
            return
        shared["seen"].add(key)
        cur["encoding"] = message.encoding
        if message.encoding == "16UC1":
            depth = np.frombuffer(bytes(message.data), dtype=np.uint16).reshape(
                message.height, message.width).astype(np.float32) / 1000.0
        elif message.encoding == "32FC1":
            depth = np.frombuffer(bytes(message.data), dtype=np.float32).reshape(
                message.height, message.width).copy()
        else:
            return
        cur["depth"].append(depth)
        cur["stamps"].append(float(message.header.stamp.sec)
                             + float(message.header.stamp.nanosec) * 1e-9)

    def on_colour(message):
        cur = shared["cur"]
        if cur is None or len(cur["colour"]) >= 1:
            return
        try:
            cur["colour"].append(np.frombuffer(bytes(message.data), dtype=np.uint8).reshape(
                message.height, message.width, 3).copy())
        except ValueError:
            pass

    shared["subs"].append(node.create_subscription(Image, "/camera/depth/image_raw", on_depth, qos))
    shared["subs"].append(node.create_subscription(Image, "/camera/color/image_raw", on_colour, qos))
    shared["subs"].append(node.create_subscription(CameraInfo, "/camera/color/camera_info", on_info, qos))
    return shared


def _close_shared_capture(shared) -> None:
    import rclpy
    node = shared["node"]
    for sub in shared.get("subs") or []:
        try:
            node.destroy_subscription(sub)
        except Exception:  # noqa: BLE001
            pass
    if shared.get("owns_node", True):
        try:
            node.destroy_node()
        finally:
            if shared.get("owns_rclpy", True) and rclpy.ok():
                rclpy.shutdown()


def capture_single_group(
    root: pathlib.Path,
    index: int,
    frames: int,
    *,
    tag: str = "m",
    timeout: float = 90.0,
    shared=None,
) -> tuple[pathlib.Path | None, dict | None]:
    """Capture and persist a single group `g{index:02d}_{tag}` under `root` (supports streaming early-stop)."""
    root.mkdir(parents=True, exist_ok=True)
    state = grab_frames(frames, timeout, _shared=shared)
    if not state["depth"] or state["info"] is None:
        return None, None
    metrics = group_metrics(state["depth"], state["info"]["k"])
    directory = root / f"g{index:02d}_{tag}"
    directory.mkdir(exist_ok=True)
    reference = np.median(np.stack(state["depth"]), axis=0).astype(np.float32)
    np.save(directory / "depth.npy", reference)
    points = pab.back_project(reference, state["info"]["k"])
    np.save(directory / "cloud.npy", points.astype(np.float32))
    if state["colour"]:
        import cv2
        cv2.imwrite(str(directory / "color.png"), state["colour"][0])
    meta = dict(metrics)
    meta.update(
        camera_info=state["info"],
        encoding=state["encoding"],
        stamps=state["stamps"],
        captured_at=time.strftime("%Y-%m-%dT%H:%M:%S%z"),
    )
    (directory / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
    return directory, {"group": directory.name, **metrics}


def group_metrics(frames: list[np.ndarray], k: list[float]) -> dict:
    """一组的统计：有效点、中位深度、点距、空洞率，以及逐像素时间重复性。"""
    stack = np.stack(frames)
    valid = stack > 0
    always = valid.all(axis=0)
    reference = np.median(stack, axis=0)
    result = {
        "frames": len(frames),
        "valid_ratio": round(float(valid.mean()), 4),
        "median_m": round(float(np.median(reference[reference > 0])), 4) if (reference > 0).any() else None,
    }
    if always.any():
        spread = stack[:, always].std(axis=0)          # 逐像素时间标准差（米）
        result["repeatability_mm"] = round(float(np.median(spread) * 1000.0), 3)
        result["repeat_p95_mm"] = round(float(np.percentile(spread, 95) * 1000.0), 3)
    points = pab.back_project(reference, k)
    if len(points) > 1000:
        result["spacing_mm"] = round(pab.spacing_mm(points), 3)
        result["flying"] = round(pab.flying_stats(points)[0], 4)
    result["hole_ratio"] = round(pab.hole_ratio(reference, k, None), 4)
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--groups", type=int, default=20)
    parser.add_argument("--frames", type=int, default=5, help="每组采几帧（用于组内重复性）")
    parser.add_argument("--tag", default="workpiece", help="组名前缀，例如朝向标签")
    parser.add_argument("--out", default=None)
    parser.add_argument("--delay", type=float, default=2.0, help="组间停顿，留给人摆放工件")
    parser.add_argument("--timeout", type=float, default=90.0)
    args = parser.parse_args()

    stamp = time.strftime("%Y%m%d_%H%M%S")
    root = pathlib.Path(args.out) if args.out else DEFAULT_OUT / stamp
    root.mkdir(parents=True, exist_ok=True)

    rows: list[dict] = []
    shared = _open_shared_capture()
    try:
        for index in range(args.groups):
            state = grab_frames(args.frames, args.timeout, _shared=shared)
            if not state["depth"] or state["info"] is None:
                print(f"[{index:02d}] 没收到深度或内参（depth={len(state['depth'])}, has_info={state['info'] is not None}），停止")
                break
            metrics = group_metrics(state["depth"], state["info"]["k"])
            directory = root / f"g{index:02d}_{args.tag}"
            directory.mkdir(exist_ok=True)
            reference = np.median(np.stack(state["depth"]), axis=0).astype(np.float32)
            np.save(directory / "depth.npy", reference)
            points = pab.back_project(reference, state["info"]["k"])
            np.save(directory / "cloud.npy", points.astype(np.float32))
            if state["colour"]:
                import cv2
                cv2.imwrite(str(directory / "color.png"), state["colour"][0])
            meta = dict(metrics)
            meta.update(camera_info=state["info"], encoding=state["encoding"],
                        stamps=state["stamps"], captured_at=time.strftime("%Y-%m-%dT%H:%M:%S%z"))
            (directory / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2))
            row = {"group": directory.name, **metrics}
            rows.append(row)
            print(f"[{index:02d}] 有效 {metrics['valid_ratio'] * 100:5.1f}%  "
                  f"中位 {metrics['median_m']} m  点距 {metrics.get('spacing_mm')} mm  "
                  f"重复性 {metrics.get('repeatability_mm')} mm", flush=True)
            if index + 1 < args.groups and args.delay > 0:
                time.sleep(args.delay)
    finally:
        _close_shared_capture(shared)

    if not rows:
        return 1
    with (root / f"metrics_{args.tag}.csv").open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()), extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)

    repeats = [row.get("repeatability_mm") for row in rows if row.get("repeatability_mm")]
    lines = ["# 视觉数据集采集（D1）", "",
             f"采集时间：{time.strftime('%Y-%m-%d %H:%M:%S')}",
             f"组数：{len(rows)}，每组 {args.frames} 帧，标签：{args.tag}", "",
             "| 组 | 有效点 | 中位深度 | 点距 | 重复性(中位) | 重复性(p95) |",
             "|---|---|---|---|---|---|"]
    for row in rows:
        lines.append(f"| {row['group']} | {row['valid_ratio'] * 100:.1f}% | {row['median_m']} m | "
                     f"{row.get('spacing_mm')} mm | {row.get('repeatability_mm')} mm | "
                     f"{row.get('repeat_p95_mm')} mm |")
    if repeats:
        lines += ["", f"组内重复性中位数：**{np.median(repeats):.3f} mm**（验收线 ≤ 2 mm）"]
    lines.append("")
    (root / f"summary_{args.tag}.md").write_text("\n".join(lines))
    print(f"\n产物：{root}")
    if repeats:
        print(f"组内重复性中位数 {np.median(repeats):.3f} mm（验收 ≤ 2 mm）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
