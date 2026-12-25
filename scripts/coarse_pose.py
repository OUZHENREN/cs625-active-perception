#!/usr/bin/env python3
"""D2 粗测量：RANSAC 三平面 + 正交校验 + 三平面求交（相机系）。

做什么
------
输入一组采集（`depth.npy` + `meta.json` 里的内参），输出工件的一个**粗位姿**：
可见三个面的法向（正交化后）与它们的交点（角点）。
所有计算都在相机光学系里，不需要手眼标定。

为什么是这三步
--------------
1. RANSAC 平面分割：金属工件的面是平面，比"整块点云配准"稳得多；
2. 法向统一朝向相机 + 正交校验：工件是长方体，三个可见面必然互相垂直——
   这条几何先验能直接把"被镀膜噪声带偏的平面"筛掉；
3. 三平面求交：三个面交于一个角点，比"取质心"稳定（质心会被缺失面拉偏）。

用法
----
    # 模板只用来给出工件尺寸（可选）
    python3 scripts/coarse_pose.py --dataset runtime/vision_dataset/<stamp> \
        --template ~/cs625_rvs_archive/models_20261023/弹仓_装配导出.STL

    # 只看一组
    python3 scripts/coarse_pose.py --group runtime/vision_dataset/<stamp>/g00_rot0

输出：每组一行（三个面的内点数/内点率/RMS、正交误差、角点坐标），
末尾按"同一朝向的 4 次重复"给出角点重复性与法向重复性。
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import pathlib
import subprocess
import sys
import tempfile
import time

import numpy as np
import open3d as o3d
from scipy.spatial.transform import Rotation as R
from scipy.spatial.transform import Rotation as _Rotation

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import polarizer_ab as pab

PLANE_DIST_M = 0.003          # RANSAC 内点阈值 3 mm
MIN_POINTS = 800              # 一个面至少这么多点才算数
POSE_MIN_COVERAGE = 0.70      # 位姿置信门槛：观测点落在 CAD 附近的比例（低于它标"不可信"）
CORNER_ANCHOR_MIN_INLIERS = 5000  # 最弱面少于这么多点时不拿交点锚定位置（交点会抖 10+ mm）
MIN_DEPTH_M = 0.55            # 工件所在深度窗（背景幕布 1.35 m，桌面 ~1.0 m）
MAX_DEPTH_M = 1.05


def load_group(directory: pathlib.Path) -> tuple[np.ndarray, list[float]]:
    meta = json.loads((directory / "meta.json").read_text())
    depth = np.load(directory / "depth.npy").astype(np.float32)
    return depth, meta["camera_info"]["k"]


def segment_planes(points: np.ndarray, max_planes: int = 8) -> list[dict]:
    """逐个 RANSAC 平面分割，每次剔除内点。"""
    cloud = o3d.geometry.PointCloud()
    cloud.points = o3d.utility.Vector3dVector(points)
    planes: list[dict] = []
    working = cloud
    for _ in range(max_planes):
        if len(working.points) < MIN_POINTS:
            break
        o3d.utility.random.seed(7 + len(planes))   # 每轮固定种子 → 同一份数据结果可复现
        model, inliers = working.segment_plane(PLANE_DIST_M, 3, 2000)
        if len(inliers) < MIN_POINTS:
            break
        a, b, c, d = (float(v) for v in model)
        normal = np.array([a, b, c], dtype=float)
        norm = np.linalg.norm(normal)
        if norm < 1e-9:
            break
        normal /= norm
        d /= norm
        index = np.asarray(inliers, dtype=int)
        sel = working.select_by_index(index)
        pts = np.asarray(sel.points)
        centroid = pts.mean(axis=0)
        # 统一朝向相机：相机原点在 (0,0,0)
        if float(np.dot(normal, centroid)) > 0:
            normal = -normal
            d = -d
        residual = np.abs(pts @ normal + d)
        planes.append({
            "normal": normal,
            "d": float(d),
            "centroid": centroid,
            "inliers": int(len(index)),
            "ratio": float(len(index) / max(1, len(cloud.points))),
            "rms_mm": float(np.sqrt(np.mean(residual ** 2)) * 1000.0),
            "extent_mm": float(np.linalg.norm(pts.max(axis=0) - pts.min(axis=0)) * 1000.0),
        })
        working = working.select_by_index(index, invert=True)
    return planes


def dedup_planes(planes: list[dict], similarity: float = 0.92) -> list[dict]:
    """去掉"同一个面的碎片"：法向几乎相同的平面只保留内点最多的那个。

    RANSAC 每次剔除内点后，同一块大面常被再抓一次（被凹槽/边缘切成若干块），
    不去重的话三个"面"可能是同一个面，三平面求交会退化成病态。
    """
    ordered = sorted(planes, key=lambda item: item["inliers"], reverse=True)
    kept: list[dict] = []
    for plane in ordered:
        if all(abs(float(np.dot(plane["normal"], other["normal"]))) < similarity
               for other in kept):
            kept.append(plane)
    return kept


def focus_crop(points: np.ndarray, T_base_cam: np.ndarray,
               centre: np.ndarray, radius: float = 0.35) -> np.ndarray:
    """只保留"已知工件中心附近"的点（base 系球裁）。

    近距观测时深度窗里会同时出现桌面、墙、夹具，连通域和平面剔除都分不干净；
    但我们其实知道工件大致在哪（上一帧的测量结果），按球裁最省事、最可靠。
    """
    base_points = (T_base_cam[:3, :3] @ points.T).T + T_base_cam[:3, 3]
    keep = np.linalg.norm(base_points - np.asarray(centre), axis=1) < radius
    if keep.sum() >= MIN_POINTS:
        print(f"   [focus] 球裁 {np.round(centre,2)} r={radius} m：保留 {int(keep.sum())} 点", flush=True)
        return points[keep]
    print("   [focus] 球内点太少，跳过", flush=True)
    return points


def _about_centre(rotation: np.ndarray, centre: np.ndarray) -> np.ndarray:
    move = np.eye(4)
    move[:3, 3] = centre
    back = np.eye(4)
    back[:3, 3] = -centre
    body = np.eye(4)
    body[:3, :3] = rotation
    return move @ body @ back


def _handle_mask(cad_points: np.ndarray, bbox_min: np.ndarray, bbox_max: np.ndarray) -> np.ndarray:
    """工件（弹仓）的扶手区域：CAD 厚度轴上"凸出主体"的那一小撮点（占表面点 1.4%）。

    只对弹仓有意义；插槽夹具（200×745×508）本身强非对称，不需要这类局部判据。
    """
    y_lo, y_hi = bbox_min[1], bbox_max[1]
    span = y_hi - y_lo
    return cad_points[:, 1] < (y_lo + 0.2 * span)


def handle_coverage(points: np.ndarray, cad_points: np.ndarray, transformation: np.ndarray,
                    bbox_min: np.ndarray, bbox_max: np.ndarray,
                    threshold_m: float = 0.012, feature_region=None) -> float:
    """CAD 扶手点有多少落在观测点云附近——判断"是不是正解"的硬指标。"""
    from scipy.spatial import cKDTree
    if feature_region is None:
        handle = _handle_mask(cad_points, bbox_min, bbox_max)
    else:
        lo, hi = np.asarray(feature_region[0], float), np.asarray(feature_region[1], float)
        handle = np.all((cad_points >= lo) & (cad_points <= hi), axis=1)
    if handle.sum() < 50:
        return 0.0
    tree = cKDTree(points)
    moved = (transformation[:3, :3] @ cad_points[handle].T).T + transformation[:3, 3]
    distance, _ = tree.query(moved, k=1)
    return float((distance < threshold_m).mean())


def prior_register(points: np.ndarray, cad_points: np.ndarray, init: np.ndarray,
                   iterations: int = 2, reject_m: float = 0.03) -> dict:
    """先验引导配准：用已知位姿初始化 → 剔点 → 精配准，迭代两轮。

    为什么插槽需要它：夹具 745 mm 长、旁边就是桌面，深度窗内最大连通域是桌面，
    三平面指派在那种云上不可靠；但夹具位置已知（标定点 slot_origin + slot_origin_q），
    拿它当初值再按"点到 CAD 的距离"剔掉桌面，就能收敛（实测覆盖率 0.20 → 0.92）。
    """
    transformation = multiscale_icp(cad_points, points, init)
    kept = points
    for _ in range(iterations):
        filtered = reject_with_pose(kept, transformation, cad_points, threshold_m=reject_m)
        if len(filtered) < MIN_POINTS:
            break
        kept = filtered
        transformation = multiscale_icp(cad_points, kept, transformation)
    coverage = _coverage(kept, cad_points, transformation)
    return {"matrix": transformation, "coverage": coverage, "points": kept,
            "valid": bool(coverage >= POSE_MIN_COVERAGE)}


def _is_upright_workpiece(
    T_cam_obj: np.ndarray,
    T_base_cam: np.ndarray,
    bbox_min: np.ndarray,
    bbox_max: np.ndarray,
    *,
    max_tilt_deg: float = 22.0,
    z_min_m: float = 0.04,
    z_max_m: float = 0.24,
) -> tuple[bool, float, float]:
    """物理重力与桌面高度约束：弹仓立放于桌面，局部 -Z 对齐世界 +Z，中心 Z ≈ 0.128 m。"""
    T_base_obj = T_base_cam @ T_cam_obj
    # workpiece_zero_quat 下对象 +Z 指向世界 -Z，因此对象 -Z 在世界系 Z 分量应接近 +1.0
    up_dot = float(-T_base_obj[2, 2])
    tilt_deg = float(np.degrees(np.arccos(np.clip(up_dot, -1.0, 1.0))))
    centre_local = (np.asarray(bbox_min, float) + np.asarray(bbox_max, float)) / 2.0
    z_centre = float((T_base_obj[:3, :3] @ centre_local + T_base_obj[:3, 3])[2])
    ok = (tilt_deg <= max_tilt_deg) and (z_min_m <= z_centre <= z_max_m)
    return ok, tilt_deg, z_centre


def solve_pose_multistart(points: np.ndarray, cad_points: np.ndarray,
                          inits: list[np.ndarray], bbox_min: np.ndarray, bbox_max: np.ndarray,
                          required_handle: float = 0.5, feature_region=None,
                          use_feature: bool = True,
                          T_base_cam: np.ndarray | None = None,
                          upright_prior: bool = False) -> dict:
    """多起点求解：每个初值 × 四个对称候选各配准一次，**用扶手覆盖率选解**。

    为什么要多起点：实测 4 组里只有 1 组从单一初值收敛到正解，其余都掉进了错误盆地，
    而它们的整体覆盖率仍有 0.88–0.94（光看整体覆盖率发现不了）。
    扶手是工件唯一的非对称特征，覆盖率在正解约 0.92、错解 0.06–0.10，判别力最强。
    """
    centre = (bbox_min + bbox_max) / 2.0
    variants = [("identity", np.eye(4))]
    for axis, name in ((0, "flip_x"), (1, "flip_y"), (2, "flip_z")):
        variants.append((name, _about_centre(
            R.from_euler("xyz"[axis], 180, degrees=True).as_matrix(), centre)))

    attempts = []
    for index, init in enumerate(inits):
        for name, relative in variants:
            cand_init = init @ relative
            if upright_prior and T_base_cam is not None:
                ok_up, _, _ = _is_upright_workpiece(cand_init, T_base_cam, bbox_min, bbox_max, max_tilt_deg=30.0, z_min_m=-0.02, z_max_m=0.32)
                if not ok_up:
                    continue
            refined = multiscale_icp(cad_points, points, cand_init)
            overall = _coverage(points, cad_points, refined)
            feature = (handle_coverage(points, cad_points, refined, bbox_min, bbox_max,
                                       feature_region=feature_region) if use_feature else overall)
            up_ok = True
            if upright_prior and T_base_cam is not None:
                up_ok, _, _ = _is_upright_workpiece(refined, T_base_cam, bbox_min, bbox_max)
            attempts.append({
                "start": index,
                "variant": name,
                "upright": up_ok,
                "handle": feature,
                "overall": overall,
                "matrix": refined,
            })
    if not attempts:
        # Fallback without upright filter only if all inits were tilted
        for index, init in enumerate(inits):
            for name, relative in variants:
                refined = multiscale_icp(cad_points, points, init @ relative)
                overall = _coverage(points, cad_points, refined)
                feature = (handle_coverage(points, cad_points, refined, bbox_min, bbox_max,
                                           feature_region=feature_region) if use_feature else overall)
                attempts.append({
                    "start": index, "variant": name, "upright": False,
                    "handle": feature, "overall": overall, "matrix": refined,
                })
    attempts.sort(key=lambda item: (1 if item.get("upright", True) else 0, item["handle"], item["overall"]), reverse=True)
    # 前几名再做一次"更细"的精修，缩小姿态的随机差异
    for item in attempts[:3]:
        item["matrix"] = multiscale_icp(cad_points, points, item["matrix"],
                                        scales=(0.006, 0.003, 0.002))
        item["overall"] = _coverage(points, cad_points, item["matrix"])
        item["handle"] = (handle_coverage(points, cad_points, item["matrix"], bbox_min, bbox_max,
                                          feature_region=feature_region) if use_feature else item["overall"])
        if upright_prior and T_base_cam is not None:
            item["upright"], _, _ = _is_upright_workpiece(item["matrix"], T_base_cam, bbox_min, bbox_max)
    attempts.sort(key=lambda item: (1 if item.get("upright", True) else 0, item["handle"], item["overall"]), reverse=True)
    best = attempts[0]
    valid = bool(best["handle"] >= required_handle)
    best_r = R.from_matrix(np.array(best["matrix"][:3, :3], dtype=float, copy=True))
    distinct_scores = [
        item["handle"] for item in attempts[1:]
        if np.degrees((best_r.inv() * R.from_matrix(
            np.array(item["matrix"][:3, :3], dtype=float, copy=True))).magnitude()) > 45.0
    ]
    distinct_second = max(distinct_scores) if distinct_scores else None
    margin_ref = distinct_second if distinct_second is not None else (
        attempts[1]["handle"] if len(attempts) > 1 else 0.0
    )
    ambiguous = bool(use_feature and (
        (not valid) or (distinct_second is not None and (best["handle"] - distinct_second) < 0.10)
    ))
    return {
        "matrix": best["matrix"],
        "chosen": f"start{best['start']}/{best['variant']}",
        "handle_score": round(best["handle"], 3),
        "handle_margin": round(best["handle"] - margin_ref, 3),
        "overall": round(best["overall"], 3),
        "valid": valid,
        "ambiguous": ambiguous,
        "attempts": [{k: (round(v, 3) if isinstance(v, float) else v)
                      for k, v in item.items() if k != "matrix"} for item in attempts],
    }


def choose_symmetry(points: np.ndarray, cad_points: np.ndarray, transformation: np.ndarray,
                    bbox_min: np.ndarray, bbox_max: np.ndarray,
                    margin: float = 0.10) -> dict:
    """在"长方体的对称解"里选一个：用【扶手区域覆盖率】当判别量。

    为什么不能用整体覆盖率：工件 455×131×465，换一个对称解整体贴合度几乎一样
    （实测覆盖率都在 0.98 以上），只有扶手/侧板这种非对称特征才能分开。
    候选：原解、绕 x/y/z 各转 180°（都保持"工件站着"），各自做一次多尺度 ICP，
    然后看"CAD 扶手点有多少落在观测点云附近"。
    """
    centre = (bbox_min + bbox_max) / 2.0
    handle = _handle_mask(cad_points, bbox_min, bbox_max)
    handle_points = cad_points[handle]
    from scipy.spatial import cKDTree
    tree = cKDTree(points)

    candidates = {"identity": np.eye(4)}
    for axis, name in ((0, "flip_x"), (1, "flip_y"), (2, "flip_z")):
        candidates[name] = _about_centre(R.from_euler("xyz"[axis], 180, degrees=True).as_matrix(),
                                         centre)
    best = None
    scores = {}
    for name, relative in candidates.items():
        refined = multiscale_icp(cad_points, points, transformation @ relative)
        moved = (refined[:3, :3] @ handle_points.T).T + refined[:3, 3]
        distance, _ = tree.query(moved, k=1)
        handle_score = float((distance < 0.012).mean())
        overall = _coverage(points, cad_points, refined)
        scores[name] = {"handle": round(handle_score, 3), "overall": round(overall, 3)}
        if best is None or handle_score > best[0]:
            best = (handle_score, name, refined, overall)
    handle_score, name, matrix, overall = best
    ordered = sorted(scores.values(), key=lambda item: item["handle"], reverse=True)
    second = ordered[1]["handle"] if len(ordered) > 1 else 0.0
    # 硬判据：正解的扶手覆盖率实测约 0.92；错解只有 0.06–0.10。
    # 所以"扶手覆盖率 <0.5"说明这组数据根本没收敛到正解，位姿不可用。
    valid = handle_score >= 0.5
    return {
        "chosen": name,
        "handle_score": round(handle_score, 3),
        "handle_margin": round(handle_score - second, 3),
        "overall": round(overall, 3),
        "scores": scores,
        "valid": bool(valid),
        "ambiguous": bool((handle_score - second < margin) or not valid),
        "matrix": matrix,
    }


def guided_extract(depth: np.ndarray, k: list[float], T_cam_object: np.ndarray,
                   cad_points: np.ndarray, tolerance_m: float = 0.06,
                   dilate_px: int = 5) -> tuple[np.ndarray, dict]:
    """模型引导分割：把 CAD 按已知位姿投影到深度图，只在投影附近取点。

    为什么需要它：近距离观测时工件和桌面/墙在深度图里连成一片，
    "最大连通域""剔桌面""球裁"都只能救回一部分；但工件的位置是已知的
    （上一帧在 base 系里测出来过），把模型投上去就能直接划出它的像素范围。
    """
    import cv2
    from scipy.spatial import cKDTree

    fx, fy = float(k[0]), float(k[4])
    cx, cy = float(k[2]), float(k[5])
    height, width = depth.shape
    points_cam = (T_cam_object[:3, :3] @ cad_points.T).T + T_cam_object[:3, 3]
    z = points_cam[:, 2]
    front = z > 0.05
    u = np.full(len(z), -1, dtype=int)
    v = np.full(len(z), -1, dtype=int)
    u[front] = np.round(fx * points_cam[front, 0] / z[front] + cx).astype(int)
    v[front] = np.round(fy * points_cam[front, 1] / z[front] + cy).astype(int)
    inside = front & (u >= 0) & (u < width) & (v >= 0) & (v < height)

    expected = np.full((height, width), np.inf, dtype=np.float32)
    np.minimum.at(expected, (v[inside], u[inside]), z[inside].astype(np.float32))
    mask = np.zeros((height, width), dtype=np.uint8)
    valid = np.isfinite(expected) & (depth > 0)
    close = valid & (np.abs(depth.astype(np.float32) - expected) < tolerance_m)
    mask[close] = 1
    if dilate_px:
        mask = cv2.dilate(mask, np.ones((dilate_px, dilate_px), np.uint8))
    points = pab.back_project(np.where(mask.astype(bool), depth, 0.0).astype(np.float32), k)
    info = {"guided_px": int(mask.sum()), "guided_points": int(len(points))}
    return points, info


# 最近一次剔桌面找到的桌面高度（base z，米）。height_crop 用它把"躺在桌面上的薄物体"
# （例如桌面上多出来的圆盘/垫片）一并裁掉——它们和工件连在同一个连通域里。
LAST_TABLE_HEIGHT: list = [None]


def height_crop(points: np.ndarray, T_base_cam: np.ndarray, clearance_m: float = 0.03) -> np.ndarray:
    """只保留"高于桌面 clearance 以上"的点：桌上平放的薄件会被剔掉，站立的工件保留。"""
    height = LAST_TABLE_HEIGHT[0]
    if height is None:
        return points
    base_z = (T_base_cam[:3, :3] @ points.T).T[:, 2] + T_base_cam[2, 3]
    keep = base_z > height + clearance_m
    if keep.sum() >= MIN_POINTS:
        print(f"   [height] 桌面以上 {clearance_m*1000:.0f} mm 过滤：保留 {int(keep.sum())} 点",
              flush=True)
        return points[keep]
    return points


def remove_table(points: np.ndarray, T_base_cam: np.ndarray,
                 max_angle_deg: float = 15.0, thickness_m: float = 0.015,
                 attempts: int = 6, height_prior: float | None = None,
                 prior_band_m: float = 0.05) -> np.ndarray:
    """在 base 系里剔掉桌面：找法向接近竖直的大平面，删掉它附近的点。

    为什么必须在 base 系做：相机是斜着装的，"桌面"在相机系里没有简单的法向特征；
    但在 base 系里桌面法向就是 ±z。这一步依赖已经验明的手眼（2026-11-10）。

    注意：RANSAC 第一次通常抓到的是墙/幕布（竖直大平面），不能一看到"不是桌面"就退出，
    要继续往下找（实测：面0 是墙 34 万点，面1 才是桌面 15.7 万点、高度 −0.110 m）。
    """
    if len(points) < MIN_POINTS:
        return points
    base_points = (T_base_cam[:3, :3] @ points.T).T + T_base_cam[:3, 3]
    remaining = base_points.copy()
    if height_prior is not None:
        # 已知桌面高度（来自同批其他组的共识）时，只在 ±prior_band 的高度带里拟合平面。
        # 这一步专门治"个别组把夹具顶面/其他水平面当成桌面"（实测把 −0.109 拟成 −0.052）。
        band = np.abs(base_points[:, 2] - height_prior) <= prior_band_m
        if int(band.sum()) >= MIN_POINTS:
            remaining = base_points[band]
    for attempt in range(attempts):
        if len(remaining) < MIN_POINTS:
            break
        cloud = o3d.geometry.PointCloud()
        cloud.points = o3d.utility.Vector3dVector(remaining)
        o3d.utility.random.seed(101 + attempt)     # 固定种子：否则每次剔掉的点不一样
        model, inliers = cloud.segment_plane(distance_threshold=0.010,
                                             ransac_n=3, num_iterations=600)
        normal = np.array(model[:3])
        normal /= np.linalg.norm(normal)
        plane_points = remaining[inliers]
        if abs(normal[2]) >= np.cos(np.radians(max_angle_deg)) and len(inliers) >= 20000:
            height = float(np.mean(plane_points[:, 2]))
            distance = np.abs(base_points[:, 2] - height)
            keep = distance > thickness_m
            print(f"   [table] 桌面在 base z={height:.3f} m"
                  f"{'（先验带内）' if height_prior is not None else ''}，"
                  f"剔除 {int((~keep).sum())} 点"
                  f"（剩 {int(keep.sum())}）", flush=True)
            LAST_TABLE_HEIGHT[0] = height
            return points[keep]
        remaining = np.delete(remaining, inliers, axis=0)
    print("   [table] 没找到近水平的大平面，跳过剔除", flush=True)
    return points


def filter_planes(planes: list[dict], centre: np.ndarray, max_distance_m: float = 0.40,
                  min_inliers: int = 1500, max_rms_mm: float = 3.0) -> list[dict]:
    """只留下"像工件外表面"的面。

    rotp60 的失败原因：加工件和夹具在深度图里连成一片，夹具的大平面也被当成候选面，
    于是两平面定向搜索选了一个错误的组合。判据很朴素——面要够大、够平、且离工件
    中心足够近（工件最大边长 455 mm，半对角线约 0.33 m）。
    """
    kept = []
    for plane in planes:
        if plane["inliers"] < min_inliers:
            continue
        if plane["rms_mm"] > max_rms_mm:
            continue
        if float(np.linalg.norm(plane["centroid"] - centre)) > max_distance_m:
            continue
        kept.append(plane)
    return kept


def _quality(points: np.ndarray, cad_points: np.ndarray, transformation: np.ndarray,
             threshold_m: float = 0.010) -> tuple[float, float]:
    """返回 (覆盖率, RMSE mm)——与 evaluate_registration 同口径，供两条路径共用。"""
    observed = _prepared_cloud(points, 0.006)
    template = o3d.geometry.PointCloud()
    template.points = o3d.utility.Vector3dVector(cad_points)
    evaluation = o3d.pipelines.registration.evaluate_registration(
        observed, template, threshold_m, np.linalg.inv(transformation))
    return float(evaluation.fitness), float(evaluation.inlier_rmse) * 1000.0


def _coverage(points: np.ndarray, cad_points: np.ndarray, transformation: np.ndarray,
              threshold_m: float = 0.010) -> float:
    observed = _prepared_cloud(points, 0.003)
    template = o3d.geometry.PointCloud()
    template.points = o3d.utility.Vector3dVector(cad_points)
    # 覆盖率 = "观测点里有多少落在模型附近"，但【先剔掉远离模型的点】。
    # 直接用全部裁剪点会把背景/桌面残留算成覆盖率（实测同一位姿：全部 0.306、近模型 0.961）；
    # 反过来用"模型点被覆到多少"又永远到不了 1（背面本来就看不到，实测只有 0.90）。
    # 所以取两者的折中：先变换到物体坐标系，按 20 mm 剔背景，再算观测→模型的命中率。
    observed_obj = o3d.geometry.PointCloud(observed)
    observed_obj.transform(np.linalg.inv(transformation))
    keep = np.asarray(observed_obj.compute_point_cloud_distance(template)) <= max(0.02, threshold_m * 2)
    if keep.sum() >= 1000:
        observed = observed.select_by_index(np.flatnonzero(keep))
    evaluation = o3d.pipelines.registration.evaluate_registration(
        observed, template, threshold_m, np.linalg.inv(transformation))
    return float(evaluation.fitness)


def anchor_on_corner(transformation: np.ndarray, planes: list[dict],
                    corner_cam: np.ndarray, bbox_min: np.ndarray,
                    bbox_max: np.ndarray) -> tuple[np.ndarray, int]:
    """用三平面角点锚定位置，ICP 只保留姿态。

    为什么：ICP 在近立方体上会把平移推进不同的浅局部极小（实测 rot0/rotp30 重复性 11/25 mm），
    而三平面交点的重复性是 2–7 mm。所以姿态用 ICP 的，平移用角点反解。
    返回 (新的 4×4, 所用角点在 bbox 里的编号)。
    """
    from itertools import permutations, product
    rotation = transformation[:3, :3]
    best = None
    for order in permutations(range(3)):
        for signs in product((1, -1), repeat=3):
            columns = [planes[order[i]]["normal"] * signs[i] for i in range(3)]
            candidate_rotation = np.column_stack(columns)
            if np.linalg.det(candidate_rotation) < 0:
                continue
            trace = float(np.trace(rotation.T @ candidate_rotation))
            corner_obj = np.array([bbox_max[i] if signs[i] > 0 else bbox_min[i]
                                   for i in range(3)])
            if best is None or trace > best[0]:
                best = (trace, corner_obj, signs)
    if best is None:
        return transformation, -1
    _, corner_obj, signs = best
    result = transformation.copy()
    result[:3, 3] = corner_cam - rotation @ corner_obj
    index = int(np.sum([1 << i for i in range(3) if signs[i] > 0]))
    return result, index


def refine_rotation(transformation: np.ndarray, planes: list[dict],
                    bbox_min: np.ndarray, bbox_max: np.ndarray) -> np.ndarray:
    """用三个面的法向把姿态"拧正"：把观测法向对齐到对象轴上。

    ICP 会让姿态在浅局部极小里差几度；平面法向是更硬的约束（三面互orthogonal），
    所以最后用它做一次小角度修正。
    """
    rotation = transformation[:3, :3].copy()
    corrections = []
    for plane in planes:
        normal_obj = rotation.T @ plane["normal"]
        axis = int(np.argmax(np.abs(normal_obj)))
        target = np.zeros(3)
        target[axis] = np.sign(normal_obj[axis]) or 1.0
        # 观测法向 -> 目标轴 的最小旋转
        current = normal_obj / np.linalg.norm(normal_obj)
        cross = np.cross(current, target)
        dot = float(np.clip(np.dot(current, target), -1.0, 1.0))
        angle = np.arctan2(np.linalg.norm(cross), dot)
        if np.linalg.norm(cross) > 1e-9:
            axis_cam = rotation @ (cross / np.linalg.norm(cross))
            corrections.append(R.from_rotvec(axis_cam * angle).as_matrix())
    if not corrections:
        return transformation
    average = np.mean(corrections, axis=0)
    # 重新正交化
    u, _, vt = np.linalg.svd(average @ rotation)
    fixed = u @ vt
    result = transformation.copy()
    result[:3, :3] = fixed
    return result


def choose_triple(planes: list[dict]) -> tuple[list[dict], float] | None:
    """挑一组"互相近似正交、内点最多"的三个面。"""
    best = None
    count = len(planes)
    for i in range(count):
        for j in range(i + 1, count):
            for k in range(j + 1, count):
                normals = [planes[i]["normal"], planes[j]["normal"], planes[k]["normal"]]
                dots = [abs(float(np.dot(normals[a], normals[b])))
                        for a, b in ((0, 1), (0, 2), (1, 2))]
                worst = max(dots)
                if worst > 0.20:                    # 约 11.5°，超出就不是同一个长方体的面
                    continue
                score = sum(planes[m]["inliers"] for m in (i, j, k)) * (1.0 - 2.0 * worst)
                if best is None or score > best[0]:
                    best = (score, [planes[i], planes[j], planes[k]], worst)
    if best is None:
        return None
    return best[1], best[2]


def orthonormalise(normals: list[np.ndarray]) -> np.ndarray:
    """Gram-Schmidt，返回列向量为 x/y/z 的旋转矩阵（右手系）。"""
    e1 = normals[0] / np.linalg.norm(normals[0])
    e2 = normals[1] - np.dot(e1, normals[1]) * e1
    e2 /= np.linalg.norm(e2)
    e3 = np.cross(e1, e2)
    return np.column_stack([e1, e2, e3])


def intersect(planes: list[dict]) -> tuple[np.ndarray, float]:
    """三平面求交：n_i·x + d_i = 0，用 SVD 解，返回解与条件数。"""
    matrix = np.stack([p["normal"] for p in planes])
    rhs = -np.array([p["d"] for p in planes])
    solution, *_ = np.linalg.lstsq(matrix, rhs, rcond=None)
    singular = np.linalg.svd(matrix, compute_uv=False)
    condition = float(singular[0] / max(singular[-1], 1e-12))
    return solution, condition


def extract_workpiece(depth: np.ndarray, k: list[float],
                      min_depth: float = MIN_DEPTH_M,
                      max_depth: float = MAX_DEPTH_M,
                      expected_extent=None) -> tuple[np.ndarray, dict]:
    """先在图像空间把工件抠出来：深度窗 + 最大连通域。

    为什么不直接全图分割平面：桌面、幕布、墙面都是大平面，RANSAC 会先抓它们。
    工件在当前观测位是"深度窗内最大的连通块"，这一步之后平面分割才轮到工件的面。
    """
    import cv2
    mask = np.isfinite(depth) & (depth > min_depth) & (depth < max_depth)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), 8)
    info: dict = {"components": int(max(0, count - 1))}
    if count <= 1:
        return np.zeros((0, 3)), info
    areas = stats[1:, cv2.CC_STAT_AREA]
    best = 1 + int(np.argmax(areas))       # 用最大连通域，再由 --remove-table 剔除桌面
    selected = labels == best
    info["area_px"] = int(stats[best, cv2.CC_STAT_AREA])
    info["area_ratio"] = round(float(stats[best, cv2.CC_STAT_AREA] / mask.size), 4)
    points = pab.back_project(np.where(selected, depth, 0.0).astype(np.float32), k)
    return points, info


def refine_rotation_with_planes(matrix: np.ndarray, planes: list[dict],
                               bbox_min: np.ndarray, bbox_max: np.ndarray,
                               max_deg: float = 10.0) -> tuple[np.ndarray, float]:
    """用三平面法向把姿态的偏航"拧正"（Kabsch），绕工件几何中心旋转。

    工件近正方形（455×465），大面几乎无纹理，ICP 的偏航约束很弱：
    实测同一批 5 组中心差 4.5 mm、偏航散布却达 5°；
    平面法向由几千点拟合（RMS ~1.5 mm），方向精度比 ICP 偏航高得多。
    """
    rotation = np.asarray(matrix[:3, :3], dtype=float)
    observed, model = [], []
    for plane in planes:
        normal = np.asarray(plane["normal"], dtype=float)
        local = rotation.T @ normal
        axis = int(np.argmax(np.abs(local)))
        sign = 1.0 if local[axis] >= 0 else -1.0
        target = np.zeros(3)
        target[axis] = sign
        observed.append(normal / np.linalg.norm(normal))
        model.append(rotation @ target)
    if len(observed) < 2:
        return matrix, 0.0
    a = np.column_stack(observed)
    b = np.column_stack(model)
    u, _s, vt = np.linalg.svd(a @ b.T)
    correction = u @ np.diag([1.0, 1.0, float(np.sign(np.linalg.det(u @ vt)))]) @ vt
    angle = float(np.degrees(np.linalg.norm(R.from_matrix(correction).as_rotvec())))
    if angle > max_deg:
        return matrix, angle
    new_rotation = np.asarray(correction @ rotation, dtype=float)
    centre = (np.asarray(bbox_min) + np.asarray(bbox_max)) / 2.0
    centre_world = rotation @ centre + matrix[:3, 3]
    result = matrix.copy()
    result[:3, :3] = new_rotation
    result[:3, 3] = centre_world - new_rotation @ centre
    return result, angle


def reject_with_pose(points: np.ndarray, transformation: np.ndarray,
                     cad_points: np.ndarray, threshold_m: float = 0.025) -> np.ndarray:
    """用当前位姿把"不像工件"的点剔掉：点到 CAD 的最近距离超过阈值的丢掉。

    rotp90 那类朝向里，深度窗内的最大连通域会和桌面/夹具连成一片（extent 917 mm，
    而工件只有 455 mm）。用 CAD 反过来筛点，比继续调深度窗更稳。
    """
    from scipy.spatial import cKDTree
    tree = cKDTree(cad_points)
    points_obj = (points - transformation[:3, 3]) @ transformation[:3, :3]
    distance, _ = tree.query(points_obj, k=1)
    return points[distance < threshold_m]


def keep_main_cluster(points: np.ndarray, voxel_m: float = 0.008,
                      eps_m: float = 0.025, min_pts: int = 30) -> np.ndarray:
    """剔除结构光飞点与零星杂散噪点：体素 DBSCAN 保留最大连通主体簇，再映射回原分辨率点云。"""
    if len(points) < MIN_POINTS * 2:
        return points
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)
    pcd_d = pcd.voxel_down_sample(voxel_m)
    if len(pcd_d.points) < min_pts * 2:
        return points
    labels = np.asarray(pcd_d.cluster_dbscan(eps=eps_m, min_points=min_pts))
    valid_labels = labels[labels >= 0]
    if len(valid_labels) == 0:
        return points
    vals, cnts = np.unique(valid_labels, return_counts=True)
    main_lbl = int(vals[int(np.argmax(cnts))])
    main_vox = np.asarray(pcd_d.points)[labels == main_lbl]
    from scipy.spatial import cKDTree
    dist, _ = cKDTree(main_vox).query(points, k=1)
    kept = points[dist <= eps_m]
    if len(kept) < MIN_POINTS or len(kept) < int(0.45 * len(points)):
        return points
    if len(kept) < len(points):
        print(f"   [denoise] 主连通簇去飞点：{len(points)} → {len(kept)} 点（剔除 {len(points) - len(kept)} 飞点）")
    return kept


def analyse_group(directory: pathlib.Path, template: tuple | None = None,
                  cad_points: np.ndarray | None = None,
                  depth_window: tuple[float, float] | None = None,
                  T_base_cam: np.ndarray | None = None,
                  focus: tuple[np.ndarray, float] | None = None,
                  T_base_object: np.ndarray | None = None,
                  cad_points_for_guide: np.ndarray | None = None,
                  use_feature: bool = True,
                  feature_region=None,
                  prior_pose_base: np.ndarray | None = None,
                  progress=None, table_prior: float | None = None,
                  solver: str = "fast_6dof",
                  overlay_out: pathlib.Path | None = None,
                  cad_normals: np.ndarray | None = None) -> dict:
    o3d.utility.random.seed(7)          # RANSAC 可复现：不加这句同一组数据两次跑出不同结果
    depth, k = load_group(directory)
    expected = None
    if template is not None:
        expected = np.asarray(template[1]) - np.asarray(template[0])
    points, info = extract_workpiece(depth, k, *(depth_window or (MIN_DEPTH_M, MAX_DEPTH_M)),
                                     expected_extent=expected)
    if T_base_cam is not None and T_base_object is not None and cad_points_for_guide is not None:
        T_cam_object = np.linalg.inv(T_base_cam) @ T_base_object
        points, guided = guided_extract(depth, k, T_cam_object, cad_points_for_guide)
        info.update(guided)
    if T_base_cam is not None:
        LAST_TABLE_HEIGHT[0] = None
        clearance_m = 0.02 if solver == "fast_6dof" else 0.03
        used_cpp_prep = False
        if solver == "fast_6dof" and focus is None:
            try:
                import perception_6dof as _p6_prep
                prep = _p6_prep.preprocess_cloud_cpp(
                    points,
                    T_base_cam,
                    height_prior=table_prior,
                    plane_dist_m=0.010,
                    clearance_m=clearance_m,
                    cluster_voxel_m=0.008,
                    cluster_eps_m=0.025,
                    min_cluster_pts=30,
                )
                if prep is not None:
                    pts_cpp, tz_cpp, n_tr, n_dr = prep
                    if tz_cpp is not None:
                        LAST_TABLE_HEIGHT[0] = tz_cpp
                        print(f"   [table-cpp] 桌面在 base z={tz_cpp:.3f} m，剔除 {n_tr} 点，去飞点 {n_dr} 点（剩 {len(pts_cpp)}）", flush=True)
                    else:
                        print(f"   [table-cpp] 未检出水平桌面，去飞点 {n_dr} 点（剩 {len(pts_cpp)}）", flush=True)
                    points = pts_cpp
                    used_cpp_prep = True
            except Exception:  # noqa: BLE001
                used_cpp_prep = False
        if not used_cpp_prep:
            points = remove_table(points, T_base_cam, height_prior=table_prior)
            points = height_crop(points, T_base_cam, clearance_m=clearance_m)
            if focus is not None:
                points = focus_crop(points, T_base_cam, focus[0], focus[1])
            points = keep_main_cluster(points)
    if len(points) < MIN_POINTS:
        return {"group": directory.name, "error": f"工件区域太小（{len(points)} 点）"}
    if progress:
        progress("segment", {"group": directory.name,
                             "points": int(len(points)),
                             "extent_mm": [int(v) for v in
                                           (points.max(axis=0) - points.min(axis=0)) * 1000]})

    # === 统一全 6-DOF C++17 批量配准主路径（不依赖三平面/不假设立放，兼容平放/斜置/360°）===
    if solver == "fast_6dof" and cad_points is not None and template is not None:
        import perception_6dof as _p6
        if _p6.load_cpp_batch_lib() is not None:
            bgr = None
            for _cname in ("color.png", "rgb.png", "color.jpg"):
                _cp = directory / _cname
                if _cp.is_file():
                    import cv2 as _cv2
                    _flag = _cv2.IMREAD_COLOR if overlay_out is not None else _cv2.IMREAD_GRAYSCALE
                    bgr = _cv2.imread(str(_cp), _flag)
                    break
            solved = _p6.solve_pose_6dof_fast(
                points, cad_points, template[0], template[1],
                cad_normals=cad_normals,
                T_base_cam=T_base_cam,
                prior_pose_base=prior_pose_base,
                table_height_m=LAST_TABLE_HEIGHT[0],
                use_feature=use_feature,
                feature_region=feature_region,
                bgr_image=bgr,
                camera_k=k,
                overlay_out_path=overlay_out if bgr is not None else None,
            )
            if solved.get("matrix") is not None:
                matrix = solved["matrix"]
                result = {
                    "group": directory.name,
                    "planes": None,
                    "source": "fast_6dof",
                    "placement_mode": solved.get("placement_mode", "6dof"),
                    "solve_ms": solved.get("solve_ms"),
                    "edge_residual_px": solved.get("edge_residual_px"),
                    "penetration_mm": solved.get("penetration_mm"),
                    "points_kept": int(len(points)),
                    **info,
                }
                result["pose"] = {
                    "rotation": np.asarray(matrix[:3, :3]).round(6).tolist(),
                    "translation": [round(float(v), 5) for v in matrix[:3, 3]],
                    "source": "fast_6dof",
                }
                result["pose_fitness"] = round(float(solved["overall"]), 3)
                result["pose_rmse_mm"] = round(float(solved["rmse_mm"]), 2)
                result["pose_valid"] = bool(solved["valid"])
                result["symmetry_check"] = {
                    "chosen": solved["chosen"],
                    "handle_score": solved["handle_score"],
                    "handle_margin": solved["handle_margin"],
                    "overall": solved["overall"],
                    "valid": bool(solved["valid"]),
                    "ambiguous": bool(solved["ambiguous"]),
                    "attempts": solved.get("attempts", [])[:6],
                }
                result["view_quality"] = {
                    "planes": None,
                    "weakest_inliers": None,
                    "unconstrained_axis": None,
                    "verdict": "OK" if solved["valid"] else "NEED_ANOTHER_VIEW",
                }
                result["position_note"] = (
                    f"全 6-DOF C++17 批量配准 ({solved.get('placement_mode')}, "
                    f"{solved.get('solve_ms')} ms, cov={solved['overall']:.3f}, "
                    f"rmse={solved['rmse_mm']:.2f} mm, feat={solved['handle_score']:.3f})"
                )
                if T_base_cam is not None:
                    T_bo = T_base_cam @ matrix
                    bbox_centre = (template[0] + template[1]) / 2
                    result["pose_base"] = {
                        "translation": [round(float(v), 5) for v in T_bo[:3, 3]],
                        "quaternion": [round(float(v), 6) for v in _Rotation.from_matrix(
                            np.array(T_bo[:3, :3])).as_quat()],
                        "centre_mm": [round(float(v) * 1000, 1) for v in
                                      (T_bo[:3, :3] @ bbox_centre + T_bo[:3, 3])],
                    }
                if progress:
                    progress("planes", {"group": directory.name, "planes": 0,
                                        "inliers": [], "orthogonal_triple": False,
                                        "solver": "fast_6dof"})
                    progress("register", {"group": directory.name,
                                          "chosen": solved["chosen"],
                                          "handle_score": solved["handle_score"],
                                          "overall": solved["overall"],
                                          "edge_residual_px": solved.get("edge_residual_px"),
                                          "solve_ms": solved.get("solve_ms"),
                                          "valid": bool(solved["valid"])})
                return result
    if prior_pose_base is not None and T_base_cam is not None and cad_points is not None:
        # 先验引导路径：目标位置已知、但场景里有更大的干扰物（插槽夹具）
        solved = prior_register(points, cad_points,
                                np.linalg.inv(T_base_cam) @ prior_pose_base)
        result = {"group": directory.name, "planes": 0, "source": "prior+icp", **info}
        matrix = solved["matrix"]
        result["pose"] = {"rotation": np.asarray(matrix[:3, :3]).round(6).tolist(),
                          "translation": [round(float(v), 5) for v in matrix[:3, 3]],
                          "source": "prior+icp"}
        result["pose_fitness"] = round(float(solved["coverage"]), 3)
        result["pose_valid"] = bool(solved["valid"])
        T_base_object = T_base_cam @ matrix
        bbox_centre = (template[0] + template[1]) / 2
        result["pose_base"] = {
            "translation": [round(float(v), 5) for v in T_base_object[:3, 3]],
            "quaternion": [round(float(v), 6) for v in _Rotation.from_matrix(
                np.array(T_base_object[:3, :3])).as_quat()],
            "centre_mm": [round(float(v) * 1000, 1) for v in
                          (T_base_object[:3, :3] @ bbox_centre + T_base_object[:3, 3])],
        }
        result["position_note"] = "先验引导配准（已知目标位置 + 剔点 + 精配准）"
        if progress:
            # 插槽走的是"先验引导"这条路，没有三平面，所以平面数记 0、解记 prior_register，
            # 面板上与工件共用同一条"视觉流程"，一眼能看出它用的是哪条路径。
            progress("planes", {"group": directory.name, "planes": 0,
                                "inliers": [], "orthogonal_triple": False})
            progress("register", {"group": directory.name,
                                  "chosen": "prior_register",
                                  "handle_score": round(float(solved["coverage"]), 3),
                                  "overall": round(float(solved["coverage"]), 3),
                                  "valid": bool(solved["valid"])})
        return result
    info.update(
        extent_mm=[round(float(v), 0) for v in
                   ((points.max(axis=0) - points.min(axis=0)) * 1000.0)],
        centroid_mm=[round(float(v) * 1000.0, 1) for v in points.mean(axis=0)],
    )
    centre = points.mean(axis=0)
    planes_all = dedup_planes(segment_planes(points))
    planes = filter_planes(planes_all, centre)
    result = {"group": directory.name, "planes": len(planes),
              "planes_raw": len(planes_all), **info}
    triple = choose_triple(planes) if len(planes) >= 3 else None
    if progress:
        progress("planes", {"group": directory.name, "planes": len(planes),
                            "inliers": [int(p["inliers"]) for p in planes][:4],
                            "orthogonal_triple": bool(triple)})
    if triple is None:
        # 退化情况（只有两个可见面，或第三个面不正交）：交给形状配准
        if cad_points is None:
            result["error"] = (f"只有 {len(planes)} 个可用的面，且没有给 CAD（--cad-points）"
                               if len(planes) < 3 else
                               f"没有互相正交的三平面（候选 {len(planes)} 个）")
            return result
        init = None
        if len(planes) >= 2 and template is not None:
            init = guided_two_plane(
                planes, points, template[0], template[1], cad_points,
                T_base_cam=T_base_cam, upright_prior=use_feature,
                table_height_m=LAST_TABLE_HEIGHT[0],
            )
        if init is None:
            init = global_register(cad_points, points)
        if init is None:
            result["error"] = "全局配准（FPFH+RANSAC）失败"
            return result
        points_original = points
        refined = multiscale_icp(cad_points, points, init)
        for _ in range(2):                     # 与三平面路径一致：剔点后重跑，覆盖率按剩下的点算
            kept = reject_with_pose(points, refined, cad_points)
            if len(kept) < MIN_POINTS or len(kept) >= len(points):
                break
            planes_k = filter_planes(dedup_planes(segment_planes(kept)), kept.mean(axis=0))
            init_k = None
            if len(planes_k) >= 2:
                init_k = guided_two_plane(
                    planes_k, kept, template[0], template[1], cad_points,
                    T_base_cam=T_base_cam, upright_prior=use_feature,
                    table_height_m=LAST_TABLE_HEIGHT[0],
                )
            if init_k is None:
                init_k = refined
            refined = multiscale_icp(cad_points, kept, init_k)
            points = kept
        if cad_points is not None and template is not None:
            solved = solve_pose_multistart(points_original, cad_points, [refined],
                                           template[0], template[1],
                                           feature_region=feature_region,
                                           use_feature=use_feature,
                                           T_base_cam=T_base_cam,
                                           upright_prior=use_feature)
            refined = solved["matrix"]
            result["symmetry_check"] = {
                "chosen": solved["chosen"],
                "handle_score": solved["handle_score"],
                "handle_margin": solved["handle_margin"],
                "overall": solved["overall"],
                "valid": solved["valid"],
                "ambiguous": solved["ambiguous"],
                "attempts": solved["attempts"][:6],
            }
        observed = _prepared_cloud(points, 0.006)
        template_cloud = o3d.geometry.PointCloud()
        template_cloud.points = o3d.utility.Vector3dVector(cad_points)
        evaluation = o3d.pipelines.registration.evaluate_registration(
            observed, template_cloud, 0.010, np.linalg.inv(refined))
        if T_base_cam is not None and template is not None:
            T_base_object = T_base_cam @ refined
            bbox_centre = (template[0] + template[1]) / 2
            result["pose_base"] = {
                "translation": [round(float(v), 5) for v in T_base_object[:3, 3]],
                "quaternion": [round(float(v), 6) for v in _Rotation.from_matrix(
                    np.array(T_base_object[:3, :3])).as_quat()],
                "centre_mm": [round(float(v) * 1000, 1) for v in
                              (T_base_object[:3, :3] @ bbox_centre + T_base_object[:3, 3])],
            }
        result["pose"] = {
            "rotation": np.asarray(refined[:3, :3]).round(6).tolist(),
            "translation": [round(float(v), 5) for v in refined[:3, 3]],
            "source": "global+icp",
        }
        result["pose_fitness"] = round(float(evaluation.fitness), 3)
        result["pose_rmse_mm"] = round(float(evaluation.inlier_rmse) * 1000.0, 2)
        result["fallback"] = "global"
        result["points_kept"] = int(len(points))
        if len(planes) >= 2:
            free = np.cross(planes[0]["normal"], planes[1]["normal"])
            if np.linalg.norm(free) > 1e-9:
                free /= np.linalg.norm(free)
                free_obj = np.asarray(refined[:3, :3]).T @ free
                axis = int(np.argmax(np.abs(free_obj)))
                sym = result.get("symmetry_check") or {}
                upright_ok = False
                if use_feature and T_base_cam is not None and template is not None:
                    upright_ok, _, _ = _is_upright_workpiece(refined, T_base_cam, template[0], template[1])
                constrained_fallback = bool(
                    use_feature
                    and upright_ok
                    and float(sym.get("handle_score", 0.0)) >= 0.75
                    and float(sym.get("handle_margin", 0.0)) >= 0.35
                    and float(evaluation.fitness) >= 0.90
                )
                if constrained_fallback:
                    result["unconstrained_axis_obj"] = None
                    result["constrained_by_table_and_handle"] = True
                    result["fallback_axis_constrained"] = axis
                    result["view_quality"] = {
                        "planes": len(planes), "weakest_inliers": None,
                        "unconstrained_axis": None, "verdict": "OK_2PLANE_CONSTRAINED",
                    }
                    result["position_note"] = (
                        f"双平面+桌面高度+扶手强特征联合约束（覆盖率 {evaluation.fitness:.3f}，"
                        f"扶手分 {sym.get('handle_score', 0.0):.3f}，已补齐轴 {axis}）"
                    )
                else:
                    result["unconstrained_axis_obj"] = axis
                    result["view_quality"] = {
                        "planes": len(planes), "weakest_inliers": None,
                        "unconstrained_axis": axis, "verdict": "NEED_ANOTHER_VIEW",
                    }
                    result["position_note"] = (f"只有两个可见面：沿对象轴 {axis} 的位置由模型先验给出，"
                                               f"无观测约束（该轴不要当精确值用）")
        else:
            result["position_note"] = "可见面不足，位置全部依赖模型先验"
        result["pose_valid"] = bool(evaluation.fitness >= POSE_MIN_COVERAGE)
        return result
    chosen, worst = triple
    rotation = orthonormalise([p["normal"] for p in chosen])
    corner, condition = intersect(chosen)
    if template is not None:
        pose = estimate_pose(chosen, points, template[0], template[1], corner)
        result["pose_score"] = round(pose["score"], 3)
        result["pose"] = {
            "rotation": pose["rotation"].round(6).tolist(),
            "translation": [round(float(v), 5) for v in pose["translation"]],
            "order": list(pose["order"]),
            "signs": list(pose["signs"]),
        }
        if cad_points is not None and pose.get("candidates") and template is not None:
            # 多起点求解：bbox 指派给出的前几个初值 × 四个对称候选，用扶手覆盖率选解
            inits = []
            for candidate in pose["candidates"][:4]:
                init = np.eye(4)
                init[:3, :3] = candidate["rotation"]
                init[:3, 3] = candidate["translation"]
                inits.append(init)
            solved = solve_pose_multistart(points, cad_points, inits, template[0], template[1],
                                           feature_region=feature_region,
                                           use_feature=use_feature,
                                           T_base_cam=T_base_cam,
                                           upright_prior=use_feature)
            matrix = solved["matrix"]
            if progress:
                progress("register", {"group": directory.name,
                                      "chosen": solved["chosen"],
                                      "handle_score": solved["handle_score"],
                                      "overall": solved["overall"],
                                      "valid": bool(solved["valid"])})
            matrix, yaw_fix = refine_rotation_with_planes(
                solved["matrix"], chosen, template[0], template[1])
            result["plane_rotation_fix_deg"] = round(yaw_fix, 2)
            # 与两平面路径保持一致：按已收敛位姿剔除 20 mm 以外的结构光飞点/杂点，并做一次精 ICP 收口
            kept_3p = reject_with_pose(points, matrix, cad_points, threshold_m=0.020)
            if len(kept_3p) >= MIN_POINTS:
                matrix = multiscale_icp(cad_points, kept_3p, matrix)
                points = kept_3p
            result["symmetry_check"] = {
                "chosen": solved["chosen"],
                "handle_score": solved["handle_score"],
                "handle_margin": solved["handle_margin"],
                "overall": solved["overall"],
                "valid": solved["valid"],
                "ambiguous": solved["ambiguous"],
                "attempts": solved["attempts"][:6],
            }
            result["position_note"] = ("多起点求解（扶手覆盖率选解）"
                                       + ("" if solved["valid"] else " ｜ 未收敛到正解，位姿不可用"))
            weakest = min(int(item["inliers"]) for item in chosen)
            result["view_quality"] = {
                "planes": len(planes),
                "weakest_inliers": weakest,
                "unconstrained_axis": None,
                "verdict": ("OK" if (weakest >= CORNER_ANCHOR_MIN_INLIERS and solved["valid"])
                            else "NEED_ANOTHER_VIEW"),
            }
            if T_base_cam is not None and template is not None:
                T_base_object = T_base_cam @ matrix
                bbox_centre = (template[0] + template[1]) / 2
                result["pose_base"] = {
                    "translation": [round(float(v), 5) for v in T_base_object[:3, 3]],
                    "quaternion": [round(float(v), 6) for v in _Rotation.from_matrix(
                        np.array(T_base_object[:3, :3])).as_quat()],
                    "centre_mm": [round(float(v) * 1000, 1) for v in
                                  (T_base_object[:3, :3] @ bbox_centre + T_base_object[:3, 3])],
                }
            result["pose"] = {
                "rotation": np.asarray(matrix[:3, :3]).round(6).tolist(),
                "translation": [round(float(v), 5) for v in matrix[:3, 3]],
                "source": "cad_icp",
            }
            fit, fit_rmse = _quality(points, cad_points, matrix)
            result["pose_fitness"] = round(fit, 3)
            result["pose_rmse_mm"] = round(fit_rmse, 2)
            result["points_kept"] = int(len(points))
            result["pose_valid"] = bool(fit >= POSE_MIN_COVERAGE)
    result.update(
        inliers=[p["inliers"] for p in chosen],
        ratios=[round(p["ratio"], 3) for p in chosen],
        rms_mm=[round(p["rms_mm"], 2) for p in chosen],
        orthogonality=round(worst, 4),
        condition=round(condition, 1),
        corner_mm=[round(float(v) * 1000.0, 1) for v in corner],
        rotation=rotation.round(6).tolist(),
    )
    return result


def sample_mesh(mesh: o3d.geometry.TriangleMesh, count: int, seed: int = 7) -> np.ndarray:
    """按面积均匀采样网格表面，结果可复现（Open3D 的 sample_points_uniformly 不接受 seed）。"""
    pts, _ = sample_mesh_with_normals(mesh, count, seed=seed)
    return pts


def sample_mesh_with_normals(
    mesh: o3d.geometry.TriangleMesh, count: int, seed: int = 7
) -> tuple[np.ndarray, np.ndarray]:
    """按面积均匀采样网格表面并返回精确解析三角面片外法向（供 C++17 可见面剔除与法向一致门）。"""
    triangles = np.asarray(mesh.triangles)
    vertices = np.asarray(mesh.vertices)
    a, b, c = vertices[triangles[:, 0]], vertices[triangles[:, 1]], vertices[triangles[:, 2]]
    cross = np.cross(b - a, c - a)
    norms = np.linalg.norm(cross, axis=1)
    areas = 0.5 * norms
    tri_normals = np.divide(cross, np.maximum(norms[:, None], 1e-12))
    rng = np.random.default_rng(seed)
    picks = rng.choice(len(areas), size=count, p=areas / areas.sum())
    u = rng.random(count)[:, None]
    v = rng.random(count)[:, None]
    flip = (u + v) > 1.0
    u[flip] = 1.0 - u[flip]
    v[flip] = 1.0 - v[flip]
    pts = a[picks] + u * (b[picks] - a[picks]) + v * (c[picks] - a[picks])
    return pts, tri_normals[picks]


def load_template_bbox(path: pathlib.Path) -> tuple[np.ndarray, np.ndarray]:
    mesh = o3d.io.read_triangle_mesh(str(path))
    vertices = np.asarray(mesh.vertices)
    return vertices.min(axis=0), vertices.max(axis=0)


def estimate_pose(planes: list[dict], cloud: np.ndarray, bbox_min: np.ndarray,
                  bbox_max: np.ndarray, corner_cam: np.ndarray,
                  margin_m: float = 0.006) -> dict:
    """把"三个可见面 + 角点"变成 T_camera_object。

    三平面只给出姿态和交点；交点对应 CAD bbox 的哪一个角，取决于哪三个面可见。
    这里穷举 3! 种轴指派 × 2^3 种正负号（只保留右手系），对每种组合：
      1. 旋转 R 由三个面法向按指派方向排列；
      2. 平移 t = 角点 - R·bbox 对应角点；
      3. 打分 = 工件点云落在 bbox（外扩 margin）内的比例。
    取分数最高的组合。手套形状/扶手带来的 90° 歧义（455 vs 465 mm 很接近）会被记录下来。
    """
    from itertools import permutations, product
    best = None
    candidates: list[dict] = []
    for order in permutations(range(3)):
        for signs in product((1, -1), repeat=3):
            columns = [planes[order[i]]["normal"] * signs[i] for i in range(3)]
            rotation = np.column_stack(columns)
            if np.linalg.det(rotation) < 0:
                continue
            corner_obj = np.array([bbox_max[i] if signs[i] > 0 else bbox_min[i]
                                   for i in range(3)])
            translation = corner_cam - rotation @ corner_obj
            points_obj = (cloud - translation) @ rotation          # 行向量形式
            inside = np.all(points_obj >= bbox_min - margin_m, axis=1) & \
                     np.all(points_obj <= bbox_max + margin_m, axis=1)
            # 视角约束：相机看到的是"离镜头最近的那个角"。把 8 个 bbox 角变换到相机系，
            # 真正的解必须让观测角点正好是最靠近相机原点的那个——这条能消掉 90°/180° 翻转。
            corners = np.array([[bbox_max[0] if bx else bbox_min[0],
                                 bbox_max[1] if by else bbox_min[1],
                                 bbox_max[2] if bz else bbox_min[2]]
                                for bx in (0, 1) for by in (0, 1) for bz in (0, 1)])
            corners_cam = corners @ rotation.T + translation
            nearest = int(np.argmin(np.linalg.norm(corners_cam, axis=1)))
            observed_index = int(np.argmin(np.linalg.norm(corners - corner_obj, axis=1)))
            view_ok = nearest == observed_index
            score = float(inside.mean()) * (1.0 if view_ok else 0.2)
            candidate = {"score": score, "order": order, "signs": signs,
                         "rotation": rotation, "translation": translation,
                         "corner_obj": corner_obj}
            candidates.append(candidate)
            if best is None or score > best["score"]:
                best = candidate
    candidates.sort(key=lambda item: item["score"], reverse=True)
    if best is not None:
        best["candidates"] = candidates[:8]
    return best


def _prepared_cloud(points: np.ndarray, voxel: float) -> o3d.geometry.PointCloud:
    cloud = o3d.geometry.PointCloud()
    cloud.points = o3d.utility.Vector3dVector(points)
    cloud = cloud.voxel_down_sample(voxel)
    cloud.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=voxel * 4, max_nn=30))
    return cloud


_REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
_CPP_ICP_LIB_PATH = _REPO_ROOT / "install" / "cs625_target_perception" / "lib" / "libfast_cad_icp_capi.so"
_CPP_ICP_LIB = None
_CPP_ICP_LIB_TRIED = False
_CPP_CAD_HANDLES: dict[tuple[int, str, float], int] = {}
_CPP_OBS_HANDLES: dict[tuple[int, str, float], int] = {}


def _load_cpp_icp_lib():
    global _CPP_ICP_LIB, _CPP_ICP_LIB_TRIED
    if _CPP_ICP_LIB_TRIED:
        return _CPP_ICP_LIB
    _CPP_ICP_LIB_TRIED = True
    if not _CPP_ICP_LIB_PATH.is_file():
        return None
    try:
        import ctypes
        lib = ctypes.CDLL(str(_CPP_ICP_LIB_PATH))
        c_dbl_p = ctypes.POINTER(ctypes.c_double)
        lib.cs625_icp_create_cad.argtypes = [c_dbl_p, ctypes.c_int, ctypes.c_double]
        lib.cs625_icp_create_cad.restype = ctypes.c_void_p
        lib.cs625_icp_destroy_cad.argtypes = [ctypes.c_void_p]
        lib.cs625_icp_destroy_cad.restype = None
        lib.cs625_icp_prepare_obs.argtypes = [c_dbl_p, ctypes.c_int, ctypes.c_double, ctypes.c_int]
        lib.cs625_icp_prepare_obs.restype = ctypes.c_void_p
        lib.cs625_icp_destroy_obs.argtypes = [ctypes.c_void_p]
        lib.cs625_icp_destroy_obs.restype = None
        lib.cs625_icp_run_multiscale.argtypes = [
            ctypes.c_void_p, ctypes.c_void_p, c_dbl_p, c_dbl_p, ctypes.c_int,
            c_dbl_p, ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_double),
        ]
        lib.cs625_icp_run_multiscale.restype = ctypes.c_int
        _CPP_ICP_LIB = lib
    except Exception:  # noqa: BLE001
        _CPP_ICP_LIB = None
    return _CPP_ICP_LIB


def _cloud_cache_key(points: np.ndarray, voxel: float) -> tuple[int, str, float]:
    arr = np.ascontiguousarray(np.asarray(points, dtype=np.float64)[:, :3])
    n = len(arr)
    sample = arr[:: max(1, n // 64)].tobytes()
    return (n, hashlib.blake2b(sample, digest_size=8).hexdigest(), round(float(voxel), 5))


def _try_cpp_cad_icp(
    template_points: np.ndarray,
    observed_points: np.ndarray,
    init: np.ndarray,
    scales=(0.03, 0.015, 0.008),
) -> np.ndarray | None:
    """In-process C++17 Eigen point-to-plane CAD ICP via libfast_cad_icp_capi.so (cached KD-tree, ~2 ms/call)."""
    if os.environ.get("CS625_ICP_BACKEND", "auto").strip().lower() == "open3d":
        return None
    lib = _load_cpp_icp_lib()
    if lib is None:
        return None
    try:
        import ctypes
        max_corr = float(max(scales)) if scales else 0.03
        cad_voxel = 0.005 if max_corr >= 0.01 else 0.004
        obs_voxel = 0.004

        cad_arr = np.ascontiguousarray(np.asarray(template_points, dtype=np.float64)[:, :3])
        cad_key = _cloud_cache_key(cad_arr, cad_voxel)
        cad_h = _CPP_CAD_HANDLES.get(cad_key)
        if not cad_h:
            if len(_CPP_CAD_HANDLES) >= 8:
                for old_h in _CPP_CAD_HANDLES.values():
                    lib.cs625_icp_destroy_cad(ctypes.c_void_p(old_h))
                _CPP_CAD_HANDLES.clear()
            cad_h = lib.cs625_icp_create_cad(
                cad_arr.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                int(len(cad_arr)),
                ctypes.c_double(cad_voxel),
            )
            if not cad_h:
                return None
            _CPP_CAD_HANDLES[cad_key] = cad_h

        obs_arr = np.ascontiguousarray(np.asarray(observed_points, dtype=np.float64)[:, :3])
        obs_key = _cloud_cache_key(obs_arr, obs_voxel)
        obs_h = _CPP_OBS_HANDLES.get(obs_key)
        if not obs_h:
            if len(_CPP_OBS_HANDLES) >= 8:
                for old_h in _CPP_OBS_HANDLES.values():
                    lib.cs625_icp_destroy_obs(ctypes.c_void_p(old_h))
                _CPP_OBS_HANDLES.clear()
            obs_h = lib.cs625_icp_prepare_obs(
                obs_arr.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                int(len(obs_arr)),
                ctypes.c_double(obs_voxel),
                ctypes.c_int(1),
            )
            if not obs_h:
                return None
            _CPP_OBS_HANDLES[obs_key] = obs_h

        T_in = np.ascontiguousarray(np.asarray(init, dtype=np.float64).reshape(4, 4))
        T_out = np.empty((4, 4), dtype=np.float64)
        sc_arr = np.ascontiguousarray(np.asarray(scales, dtype=np.float64))
        inliers = ctypes.c_int(0)
        rmse = ctypes.c_double(0.0)
        ok = lib.cs625_icp_run_multiscale(
            ctypes.c_void_p(cad_h),
            ctypes.c_void_p(obs_h),
            T_in.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
            sc_arr.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
            int(len(sc_arr)),
            T_out.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
            ctypes.byref(inliers),
            ctypes.byref(rmse),
        )
        if ok and inliers.value >= 30 and np.all(np.isfinite(T_out)):
            if float(np.linalg.norm(T_out[:3, 3] - T_in[:3, 3])) <= 0.35:
                return T_out
    except Exception:  # noqa: BLE001
        return None
    return None


def multiscale_icp(template_points: np.ndarray, observed_points: np.ndarray,
                   init: np.ndarray, scales=(0.03, 0.015, 0.008)) -> np.ndarray:
    """从粗到细的 ICP：优先调用进程内 C++17 `libfast_cad_icp_capi.so`（缓存 KD-Tree，~2 ms/次），失败时回退 Open3D。"""
    cpp_res = _try_cpp_cad_icp(template_points, observed_points, init, scales=scales)
    if cpp_res is not None:
        return cpp_res
    transformation = init.copy()
    observed = _prepared_cloud(observed_points, 0.004)
    template = o3d.geometry.PointCloud()
    template.points = o3d.utility.Vector3dVector(template_points)
    template = template.voxel_down_sample(0.004)
    template.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.016, max_nn=30))
    for threshold in scales:
        result = o3d.pipelines.registration.registration_icp(
            template, observed, threshold, transformation,
            o3d.pipelines.registration.TransformationEstimationPointToPlane(),
            o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=80))
        transformation = result.transformation
    return transformation


def guided_two_plane(planes: list[dict], points: np.ndarray, bbox_min: np.ndarray,
                    bbox_max: np.ndarray, cad_points: np.ndarray,
                    lam_range=0.35, lam_steps=9,
                    T_base_cam: np.ndarray | None = None,
                    upright_prior: bool = False,
                    table_height_m: float | None = None) -> np.ndarray | None:
    """只有两个可见面时的定向搜索：两个面固定两条轴，第三条轴用叉积，沿自由方向扫平移。

    2026-12-22 增强：当提供 T_base_cam 且启用 upright_prior（工件竖直立放于桌面）时，
    先剪除倾角 > 20° 的倒立/侧躺假候选，再按桌面高度（table_z + 0.232 m ≈ 0.128 m）
    锚定自由轴平移，彻底根治远距低仰角只见 2 面时算翻/漂高至 Z=358 mm 的问题。
    """
    from itertools import product
    from scipy.spatial import cKDTree
    if len(planes) < 2:
        return None
    coarse_cad = cad_points[::max(1, len(cad_points) // 6000)]
    tree = cKDTree(coarse_cad)
    observed = points[::max(1, len(points) // 12000)]
    bbox_centre = (np.asarray(bbox_min, float) + np.asarray(bbox_max, float)) / 2.0
    half_h = float(bbox_max[2] - bbox_min[2]) * 0.5
    target_z_base = (float(table_height_m) + half_h) if table_height_m is not None else 0.128
    R_bc = T_base_cam[:3, :3] if T_base_cam is not None else None
    t_bc = T_base_cam[:3, 3] if T_base_cam is not None else None
    min_up_cos = float(np.cos(np.radians(20.0)))

    best = None
    axes = [0, 1, 2]
    for missing in axes:
        others = [axis for axis in axes if axis != missing]
        for flip in (0, 1):
            i1, i2 = others if flip == 0 else others[::-1]
            for s1, s2 in product((1, -1), repeat=2):
                n1 = planes[0]["normal"] * s1
                n2 = planes[1]["normal"] * s2
                if abs(float(np.dot(n1, n2))) > 0.20:
                    continue
                e1 = n1 / np.linalg.norm(n1)
                e2 = n2 - np.dot(e1, n2) * e1
                if np.linalg.norm(e2) < 1e-9:
                    continue
                e2 /= np.linalg.norm(e2)
                e3 = np.cross(e1, e2)
                rotation = np.zeros((3, 3))
                rotation[:, i1], rotation[:, i2], rotation[:, missing] = e1, e2, e3
                if np.linalg.det(rotation) < 0:
                    continue
                if upright_prior and R_bc is not None:
                    # 工件立放约束：对象 -Z 轴在 base_link 中必须朝上 (+Z)
                    up_z_base = float(-(R_bc @ rotation[:, 2])[2])
                    if up_z_base < min_up_cos:
                        continue
                c1 = bbox_max[i1] if s1 > 0 else bbox_min[i1]
                c2 = bbox_max[i2] if s2 > 0 else bbox_min[i2]
                matrix = np.stack([n1, n2])
                rhs = np.array([-planes[0]["d"] - s1 * c1, -planes[1]["d"] - s2 * c2])
                base, *_ = np.linalg.lstsq(matrix, rhs, rcond=None)
                direction = np.cross(n1, n2)
                norm = np.linalg.norm(direction)
                if norm < 1e-9:
                    continue
                direction /= norm
                # 优先将自由轴扫描中心直接锚定到桌面高度 target_z_base，消除远距 Z 漂移
                lam_center = 0.0
                if upright_prior and R_bc is not None and t_bc is not None:
                    dir_z = float((R_bc @ direction)[2])
                    if abs(dir_z) > 0.35:
                        z0 = float((R_bc @ (rotation @ bbox_centre + base) + t_bc)[2])
                        lam_center = (target_z_base - z0) / dir_z
                for step in range(-lam_steps, lam_steps + 1):
                    lam = lam_center + (0.12 if (upright_prior and lam_center != 0.0) else lam_range) * step / lam_steps
                    translation = base + direction * lam
                    if upright_prior and R_bc is not None and t_bc is not None:
                        zc = float((R_bc @ (rotation @ bbox_centre + translation) + t_bc)[2])
                        if not (0.04 <= zc <= 0.24):
                            continue
                    points_obj = (observed - translation) @ rotation
                    distance, _ = tree.query(points_obj, k=1)
                    score = float((distance < 0.02).mean())
                    if best is None or score > best[0]:
                        best = (score, rotation, translation)
    if best is None:
        return None
    init = np.eye(4)
    init[:3, :3] = best[1]
    init[:3, 3] = best[2]
    return init


def global_register(template_points: np.ndarray, observed_points: np.ndarray) -> np.ndarray | None:
    """三平面不够时（只有两个可见面）用 FPFH + RANSAC 做全局配准，再交给多尺度 ICP。

    为什么需要它：工件转到某些角度只剩两个面可见，三平面求交退化，
    bbox 指派也无从谈起；此时只能靠形状特征（扶手、凹槽）把位姿找回来。
    """
    observed = _prepared_cloud(observed_points, 0.006)
    template = o3d.geometry.PointCloud()
    template.points = o3d.utility.Vector3dVector(template_points)
    template = template.voxel_down_sample(0.006)
    template.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.024, max_nn=30))
    radius = 0.02
    observed_fpfh = o3d.pipelines.registration.compute_fpfh_feature(
        observed, o3d.geometry.KDTreeSearchParamHybrid(radius=radius * 2, max_nn=100))
    template_fpfh = o3d.pipelines.registration.compute_fpfh_feature(
        template, o3d.geometry.KDTreeSearchParamHybrid(radius=radius * 2, max_nn=100))
    result = o3d.pipelines.registration.registration_ransac_based_on_feature_matching(
        template, observed, template_fpfh, observed_fpfh, True, 0.02,
        o3d.pipelines.registration.TransformationEstimationPointToPoint(False), 3,
        [o3d.pipelines.registration.CorrespondenceCheckerBasedOnEdgeLength(0.9),
         o3d.pipelines.registration.CorrespondenceCheckerBasedOnDistance(0.02)],
        o3d.pipelines.registration.RANSACConvergenceCriteria(400000, 0.999))
    if result.fitness <= 0.0:
        return None
    return result.transformation


def cad_register(cloud: np.ndarray, candidates: list[dict], cad_points: np.ndarray) -> dict:
    """用 CAD 形状（含扶手）把 bbox 拟合的歧义解开。

    纯 bbox 拟合对"近立方的工件"天生有 24 种等价解（455/465 mm 只差 2%）；
    扶手的凸起是唯一能把它们分开的形状信息，所以这里对每个候选做一次 ICP，
    用"观测点云到 CAD 的距离"挑最好的那个。
    """
    observed = o3d.geometry.PointCloud()
    observed.points = o3d.utility.Vector3dVector(cloud)
    observed = observed.voxel_down_sample(0.006)
    observed.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.02, max_nn=30))
    template = o3d.geometry.PointCloud()
    template.points = o3d.utility.Vector3dVector(cad_points)

    best = None
    for candidate in candidates:
        init = np.eye(4)
        init[:3, :3] = candidate["rotation"]
        init[:3, 3] = candidate["translation"]
        try:
            refined = multiscale_icp(cad_points, cloud, init)
        except Exception:                       # noqa: BLE001
            continue
        # 选择指标要看"观测点云有多少落在 CAD 上"（覆盖率），而不是反过来：
        # 只看到 3 个面时，CAD→观测的 fitness 上限本来就只有 ~0.5。
        # evaluate_registration 把 transformation 作用在 source 上：
        # source=观测（相机系）、target=CAD（对象系），所以要传 T_object_camera = inv(T_camera_object)
        evaluation = o3d.pipelines.registration.evaluate_registration(
            observed, template, 0.010, np.linalg.inv(refined))
        entry = {"transformation": refined,
                 "fitness": float(evaluation.fitness),
                 "rmse_mm": float(evaluation.inlier_rmse) * 1000.0,
                 "bbox_score": candidate["score"]}
        if best is None or (entry["fitness"], -entry["rmse_mm"]) > (best["fitness"], -best["rmse_mm"]):
            best = entry
    return best or {}


def _read_base_camera(external_node=None) -> np.ndarray | None:
    """从实时话题读 TCP，并用已验明的手眼链算出 T_base_cam（支持复用外部 ROS 2 节点零启动开销）。"""
    try:
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from scipy.spatial.transform import Rotation as RotationTool
    except Exception:                              # noqa: BLE001
        return None
    owns_node = external_node is None
    inited = False
    if owns_node:
        if not rclpy.ok():
            rclpy.init()
            inited = True
        node = rclpy.create_node("coarse_pose_tcp")
    else:
        node = external_node
    holder: dict = {}
    sub = node.create_subscription(PoseStamped, "/tcp_pose_broadcaster/pose",
                                   lambda msg: holder.__setitem__("tcp", msg), 10)
    try:
        deadline = time.time() + 8.0
        while time.time() < deadline and "tcp" not in holder:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        try:
            node.destroy_subscription(sub)
        except Exception:  # noqa: BLE001
            pass
        if owns_node:
            try:
                node.destroy_node()
            except Exception:  # noqa: BLE001
                pass
            if inited and rclpy.ok():
                rclpy.shutdown()
    if "tcp" not in holder:
        return None
    pose = holder["tcp"].pose
    T_base_tcp = np.eye(4)
    T_base_tcp[:3, :3] = RotationTool.from_quat([pose.orientation.x, pose.orientation.y,
                                                 pose.orientation.z, pose.orientation.w]).as_matrix()
    T_base_tcp[:3, 3] = [pose.position.x, pose.position.y, pose.position.z]
    handeye = json.loads((pathlib.Path(__file__).resolve().parents[1] /
                          "config" / "handeye" / "tcp_to_camera.json").read_text())
    return T_base_tcp @ np.array(handeye["T_tcp_cam"])


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--dataset", default=None, help="vision_dataset 目录（含 g*/）")
    parser.add_argument("--group", default=None, help="只分析一个组目录")
    parser.add_argument("--template", default=None, help="CAD STL（用于尺寸约束与形状消歧）")
    parser.add_argument("--no-feature", action="store_true",
                        help="不用局部特征判据（插槽这类强非对称目标用整体覆盖率选解）")
    parser.add_argument("--object-pose-base", default=None,
                        help="T_base_object 的 .npy（上一帧测得）；给了就改用【模型引导分割】")
    parser.add_argument("--focus", type=float, nargs=4, default=None,
                        metavar=("X", "Y", "Z", "R"),
                        help="只保留 base 系里以 (X,Y,Z) 为心、半径 R 的点（近距观测很有效）")
    parser.add_argument("--remove-table", action="store_true",
                        help="用当前 TCP 位姿+手眼在 base 系剔掉桌面（需驱动栈在线）")
    parser.add_argument("--depth-window", type=float, nargs=2, default=None,
                        metavar=("MIN_M", "MAX_M"),
                        help="工件所在深度窗（默认 0.55–1.05；精观测 0.45 m 时应改成 0.2–0.8）")
    parser.add_argument("--cad-points", type=int, default=0,
                        help="用 CAD 采样这么多点做 ICP 消歧（0 = 只用 bbox）")
    parser.add_argument("--out", default=None, help="把结果写成 JSON")
    args = parser.parse_args()

    base_cam = None
    if args.remove_table or args.focus or args.object_pose_base:
        base_cam = _read_base_camera()
        if base_cam is None:
            print("读不到 /tcp_pose_broadcaster/pose，无法剔桌面", file=sys.stderr)
            return 2
        print(f"手眼：相机在 base {np.round(base_cam[:3, 3], 3)}")

    if args.group:
        directories = [pathlib.Path(args.group)]
    elif args.dataset:
        directories = sorted(pathlib.Path(args.dataset).glob("g*"))
    else:
        parser.error("给 --dataset 或 --group")
    if not directories:
        print("没有找到组目录", file=sys.stderr)
        return 2

    template = None
    cad_points = None
    guide_points = None
    if args.template:
        path = pathlib.Path(args.template).expanduser()
        if path.exists():
            bbox_min, bbox_max = load_template_bbox(path)
            template = (bbox_min, bbox_max)
            if args.cad_points:
                mesh = o3d.io.read_triangle_mesh(str(path))
                cad_points = sample_mesh(mesh, args.cad_points, seed=7)
                # 引导分割要把 CAD 投到深度图，采样太稀会在掩码里留下空洞（实测 4 万点只剩 1 个面）
                guide_points = sample_mesh(mesh, max(args.cad_points, 200000), seed=11)
            print(f"模板 {path.name}: 外形 {np.round((bbox_max - bbox_min) * 1000).astype(int)} mm；"
                  f"原点相对 bbox 中心 {np.round((bbox_min + bbox_max) / 2 * 1000, 1)} mm")
        else:
            print(f"模板不存在：{path}（继续，只做三平面，不出位姿）")

    results = []
    print(f"{'组':<14}{'面数':>4}{'工件点数':>9}{'内点':>22}{'正交':>7}{'cond':>7}"
          f"{'打分':>8}{'角点(mm)':>26}")
    print("-" * 88)
    for directory in directories:
        window = tuple(args.depth_window) if args.depth_window else None
        focus = (np.array(args.focus[:3]), args.focus[3]) if args.focus else None
        T_base_object = (np.load(pathlib.Path(args.object_pose_base))
                         if args.object_pose_base else None)
        result = analyse_group(directory, template, cad_points, window, base_cam, focus,
                               T_base_object,
                               guide_points if args.object_pose_base else None,
                               use_feature=not args.no_feature)
        results.append(result)
        if result.get("error"):
            print(f"{result['group']:<14}{'':>4}  ✗ {result['error']}")
            continue
        inliers = ",".join(str(v) for v in result.get("inliers", [])) or "（全局配准）"
        corner = ",".join(f"{v:+.1f}" for v in result.get("corner_mm", [])) or "-"
        if "pose_fitness" in result:
            score = f"{result['pose_fitness']:.2f}/{result['pose_rmse_mm']:.1f}"
        elif "pose_score" in result:
            score = f"{result['pose_score']:.3f}"
        else:
            score = "  -  "
        orth = result.get("orthogonality")
        cond = result.get("condition")
        orth_text = f"{orth:.3f}" if orth is not None else "  -- "
        cond_text = f"{cond:.1f}" if cond is not None else "  --  "
        print(f"{result['group']:<14}{result['planes']:>4}{result.get('area_px', 0):>9}"
              f"{inliers:>22}{orth_text:>7}{cond_text:>7}"
              f"{score:>8}{'' if result.get('pose_valid', True) else '?'}  [{corner}]")
        if "symmetry_check" in result:
            check = result["symmetry_check"]
            mark = "有歧义" if not check.get("valid", True) else ""
            print(f"{'':<14}{'':>4}  对称解: {check['chosen']} 特征分 {check['handle_score']:.3f}"
                  f"（余量 {check['handle_margin']:.3f}）{mark}", flush=True)
        if "pose_base" in result:
            print(f"{'':<14}{'':>4}  base 中心(mm): {result['pose_base']['centre_mm']}", flush=True)

    if args.out:
        pathlib.Path(args.out).write_text(json.dumps(results, ensure_ascii=False, indent=2))
        print(f"\n结果写入 {args.out}")
    good = [r for r in results if not r.get("error")]
    print(f"\n成功 {len(good)}/{len(results)} 组")
    return 0 if good else 1


if __name__ == "__main__":
    raise SystemExit(main())
