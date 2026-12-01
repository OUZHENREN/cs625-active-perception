#!/usr/bin/env python3
"""I2 研究增量：先验站位引导的受约束局部视角优化器（纯离线，零真机运动）。

针对 `nbv_views.py` 单纯可见面积 z-buffer 打分对局部视角优劣缺乏分辨力（0.2704/0.2704/0.2715）
的问题，基于 Open3D RaycastingScene 对工件 CAD 网格做真实遮挡光线投射，联合计算：
  1. 归一化点到面 ICP 信息矩阵 H = sum_i w_i j_i^T j_i 的最小特征值 lambda_min
     与 log_det（Gelfand 2003 / Zhang 2016 几何退化判据）；
  2. 主动结构光同轴近法向高光惩罚 glare_ratio（cos(theta) > cos(12 deg)，38GH7XHZ）；
  3. 相对标称站位的 TCP 平移/旋转代价 move_cost；
  4. `config/tasks/common.yaml:workspace_bounds` 硬边界过滤。
"""

from __future__ import annotations

import argparse
import json
import math
import pathlib
import sys
from typing import Any

import numpy as np
import open3d as o3d
import yaml
from scipy.spatial.transform import Rotation as R

REPO = pathlib.Path(__file__).resolve().parents[1]

HANDEYE_PATH = REPO / "config" / "handeye" / "tcp_to_camera.json"
COMMON_YAML = REPO / "config" / "tasks" / "common.yaml"
DEFAULT_TEMPLATE = pathlib.Path.home() / "cs625_rvs_archive" / "models_20261023" / "弹仓_装配导出.STL"
FALLBACK_TEMPLATE = (
    REPO / "src" / "cs625_simulation" / "assets" / "cs625_task" / "shielding_module" / "meshes" / "shielding_module.stl"
)
DEFAULT_K = (931.473, 0.0, 648.695, 0.0, 931.595, 449.319, 0.0, 0.0, 1.0)


def pose_matrix(xyz, quat_xyzw) -> np.ndarray:
    """位置 [x, y, z] + 四元数 [x, y, z, w] → 4x4 齐次矩阵。"""
    mat = np.eye(4, dtype=float)
    mat[:3, :3] = R.from_quat(np.asarray(quat_xyzw, dtype=float)).as_matrix()
    mat[:3, 3] = np.asarray(xyz, dtype=float)
    return mat


def _point_in_box(tcp_xyz, box: dict) -> tuple[bool, str]:
    if not isinstance(box, dict) or not any(box.get(axis) for axis in ("x", "y", "z")):
        return False, "workspace_bounds 边界配置缺失或为空，拒绝放行"
    for axis, index in (("x", 0), ("y", 1), ("z", 2)):
        limits = box.get(axis)
        if not limits:
            continue
        low, high = float(limits[0]), float(limits[1])
        value = float(tcp_xyz[index])
        if not (low <= value <= high):
            return False, f"TCP {axis}={value:.3f} 超出安全作业空间 [{low}, {high}]"
    return True, ""


def target_inside_workspace(tcp_xyz, bounds: dict | None) -> tuple[bool, str]:
    """纯离线 fail-closed 工作空间分区检查（与 plan_pose_ik 口径一致，无 ROS 依赖）。"""
    if not isinstance(bounds, dict) or not bounds:
        return False, "workspace_bounds missing/unreadable"
    zones = bounds.get("zones")
    if isinstance(zones, dict) and zones:
        for _zone_name, box in zones.items():
            ok, _ = _point_in_box(tcp_xyz, box if isinstance(box, dict) else {})
            if ok:
                return True, ""
        return False, f"TCP {[round(float(v), 3) for v in tcp_xyz[:3]]} 超出全部安全分区 {list(zones.keys())}"
    return _point_in_box(tcp_xyz, bounds)


def load_handeye(path: pathlib.Path = HANDEYE_PATH) -> np.ndarray:
    payload = json.loads(path.read_text(encoding="utf-8"))
    return np.asarray(payload["T_tcp_cam"], dtype=float)


def load_common_config(path: pathlib.Path = COMMON_YAML) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8")) or {}


def resolve_template_path(template_path: str | pathlib.Path | None = None) -> pathlib.Path:
    """优先使用显式/实机归档 STL，不存在时回落至仓库内 1:1 仿真模型 STL。"""
    if template_path is not None:
        p = pathlib.Path(template_path).expanduser()
        if p.is_file():
            return p
        raise FileNotFoundError(f"指定的模板 STL 不存在: {p}")
    if DEFAULT_TEMPLATE.is_file():
        return DEFAULT_TEMPLATE
    if FALLBACK_TEMPLATE.is_file():
        return FALLBACK_TEMPLATE
    raise FileNotFoundError(f"未找到可用 STL 模板: {DEFAULT_TEMPLATE} 或 {FALLBACK_TEMPLATE}")


def load_workpiece_mesh(
    template_path: str | pathlib.Path | None = None,
) -> tuple[o3d.geometry.TriangleMesh, pathlib.Path, np.ndarray, np.ndarray]:
    """加载工件三角网格并返回 (mesh, resolved_path, bbox_min, bbox_max)。"""
    resolved = resolve_template_path(template_path)
    mesh = o3d.io.read_triangle_mesh(str(resolved))
    if len(mesh.triangles) == 0 or len(mesh.vertices) == 0:
        raise ValueError(f"STL 网格为空或损坏: {resolved}")
    mesh.compute_triangle_normals()
    bbox_min = np.asarray(mesh.get_min_bound(), dtype=float)
    bbox_max = np.asarray(mesh.get_max_bound(), dtype=float)
    return mesh, resolved, bbox_min, bbox_max


def build_raycast_scene(
    mesh: o3d.geometry.TriangleMesh,
    T_base_obj: np.ndarray,
    table_z: float | None = None,
) -> tuple[o3d.t.geometry.RaycastingScene, int]:
    """将工件 STL 变换至 base 系并构建 Open3D 光线投射场景（可选桌面遮挡平面）。"""
    mesh_base = o3d.geometry.TriangleMesh(mesh)
    mesh_base.transform(np.asarray(T_base_obj, dtype=float))
    mesh_base.compute_triangle_normals()

    scene = o3d.t.geometry.RaycastingScene()
    t_mesh = o3d.t.geometry.TriangleMesh.from_legacy(mesh_base)
    workpiece_geom_id = int(scene.add_triangles(t_mesh))

    if table_z is not None:
        table = o3d.geometry.TriangleMesh.create_box(width=2.6, height=2.6, depth=0.04)
        obj_xy = np.asarray(T_base_obj, dtype=float)[:2, 3]
        table.translate([float(obj_xy[0]) - 1.3, float(obj_xy[1]) - 1.3, float(table_z) - 0.04])
        table.compute_triangle_normals()
        scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(table))

    return scene, workpiece_geom_id


def _camera_rays_base(
    T_base_cam: np.ndarray,
    K: tuple[float, ...] = DEFAULT_K,
    width: int = 1280,
    height: int = 960,
    stride: int = 16,
) -> tuple[o3d.core.Tensor, np.ndarray, int]:
    fx, _, cx, _, fy, cy = K[0], K[1], K[2], K[3], K[4], K[5]
    step = max(1, int(stride))
    us = np.arange(step // 2, width, step, dtype=np.float32)
    vs = np.arange(step // 2, height, step, dtype=np.float32)
    uu, vv = np.meshgrid(us, vs)
    u_flat = uu.ravel()
    v_flat = vv.ravel()
    total_rays = int(len(u_flat))

    dirs_cam = np.stack(
        [(u_flat - float(cx)) / float(fx), (v_flat - float(cy)) / float(fy), np.ones_like(u_flat)],
        axis=1,
    )
    dirs_cam /= np.linalg.norm(dirs_cam, axis=1, keepdims=True)
    dirs_base = (T_base_cam[:3, :3] @ dirs_cam.T).T.astype(np.float32)
    origins_base = np.broadcast_to(T_base_cam[:3, 3].astype(np.float32), dirs_base.shape).copy()

    rays_np = np.hstack([origins_base, dirs_base])
    return o3d.core.Tensor(rays_np, dtype=o3d.core.Dtype.Float32), dirs_base, total_rays


def evaluate_view_raycast(
    scene: o3d.t.geometry.RaycastingScene,
    workpiece_geom_id: int,
    T_base_cam: np.ndarray,
    char_length: float,
    K: tuple[float, ...] = DEFAULT_K,
    width: int = 1280,
    height: int = 960,
    stride: int = 16,
    min_depth_m: float = 0.25,
    max_depth_m: float = 1.50,
    max_incidence_deg: float = 75.0,
    glare_angle_deg: float = 12.0,
    min_hits: int = 80,
    T_base_tcp: np.ndarray | None = None,
    T_nominal_tcp: np.ndarray | None = None,
) -> dict[str, Any]:
    """对给定相机位姿做光线投射，返回点到面 ICP 信息矩阵指标、高光比例与综合评分。"""
    rays, dirs_base, total_rays = _camera_rays_base(T_base_cam, K=K, width=width, height=height, stride=stride)
    ans = scene.cast_rays(rays)
    t_hit = ans["t_hit"].numpy()
    geom_ids = ans["geometry_ids"].numpy()
    normals = ans["primitive_normals"].numpy().astype(float)

    valid_geom = np.isfinite(t_hit) & (geom_ids == workpiece_geom_id) & (t_hit >= min_depth_m) & (t_hit <= max_depth_m)
    cos_all = np.zeros(total_rays, dtype=float)
    if np.any(valid_geom):
        n_norm = np.linalg.norm(normals[valid_geom], axis=1, keepdims=True)
        normals[valid_geom] = normals[valid_geom] / np.maximum(n_norm, 1e-12)
        cos_all[valid_geom] = np.sum(-dirs_base[valid_geom].astype(float) * normals[valid_geom], axis=1)

    cos_min = math.cos(math.radians(max_incidence_deg))
    keep = valid_geom & (cos_all > cos_min)
    hit_count = int(np.sum(keep))
    visible_ratio = float(hit_count / max(1, total_rays))

    move_cost = 0.0
    dt_m = 0.0
    dtheta_deg = 0.0
    if T_base_tcp is not None and T_nominal_tcp is not None:
        dt_m = float(np.linalg.norm(T_base_tcp[:3, 3] - T_nominal_tcp[:3, 3]))
        drot = R.from_matrix(T_nominal_tcp[:3, :3].T @ T_base_tcp[:3, :3]).magnitude()
        dtheta_deg = float(np.degrees(drot))
        move_cost = float(dt_m / 0.05 + dtheta_deg / 20.0)

    if hit_count < int(min_hits):
        return {
            "usable": False,
            "score": -1e9,
            "hit_count": hit_count,
            "total_rays": total_rays,
            "visible_ratio": round(visible_ratio, 4),
            "lambda_min": 0.0,
            "lambda_max": 0.0,
            "log_det": -1e9,
            "cond_number": float("inf"),
            "yaw_info": 0.0,
            "glare_ratio": 1.0,
            "move_cost": round(move_cost, 4),
            "tcp_delta_mm": round(dt_m * 1000.0, 2),
            "tcp_delta_deg": round(dtheta_deg, 2),
        }

    pts = T_base_cam[:3, 3][None, :] + t_hit[keep, None].astype(float) * dirs_base[keep].astype(float)
    n_keep = normals[keep]
    cos_keep = cos_all[keep]
    p_bar = pts.mean(axis=0)
    scale = max(float(char_length), 1e-6)

    # Gelfand 2003 归一化 6D 点到面雅可比行 [((p - p_bar)/L x n)^T, n^T]
    j_rot = np.cross((pts - p_bar) / scale, n_keep)
    J = np.hstack([j_rot, n_keep])
    H = (J * cos_keep[:, None]).T @ J
    H = 0.5 * (H + H.T)

    eigvals = np.linalg.eigvalsh(H)
    lambda_min = float(max(eigvals[0], 0.0))
    lambda_max = float(max(eigvals[-1], 0.0))
    cond_number = float(lambda_max / lambda_min) if lambda_min > 1e-12 else float("inf")
    _, log_det = np.linalg.slogdet(H + 1e-9 * np.eye(6))
    yaw_info = float(H[2, 2])
    glare_cos = math.cos(math.radians(glare_angle_deg))
    glare_ratio = float(np.mean(cos_keep > glare_cos))

    usable = bool(lambda_min > 1e-6)
    if usable:
        score = float(
            2.0 * math.log(1.0 + lambda_min)
            + 0.5 * (float(log_det) / 6.0)
            - 3.0 * glare_ratio
            - 0.15 * move_cost
        )
    else:
        score = -1e9

    return {
        "usable": usable,
        "score": round(score, 4),
        "hit_count": hit_count,
        "total_rays": total_rays,
        "visible_ratio": round(visible_ratio, 4),
        "lambda_min": round(lambda_min, 6),
        "lambda_max": round(lambda_max, 4),
        "log_det": round(float(log_det), 4),
        "cond_number": round(cond_number, 2) if math.isfinite(cond_number) else float("inf"),
        "yaw_info": round(yaw_info, 4),
        "glare_ratio": round(glare_ratio, 4),
        "move_cost": round(move_cost, 4),
        "tcp_delta_mm": round(dt_m * 1000.0, 2),
        "tcp_delta_deg": round(dtheta_deg, 2),
    }


def _reaim_camera_matrix(nominal_R_cam: np.ndarray, pos_cam: np.ndarray, target_base: np.ndarray) -> np.ndarray:
    """保持与标称滚转最接近的前提下把相机光轴 (+Z) 对准工件中心。"""
    z_new = target_base - pos_cam
    z_norm = np.linalg.norm(z_new)
    if z_norm < 1e-9:
        return nominal_R_cam.copy()
    z_new /= z_norm
    x_proj = nominal_R_cam[:, 0] - np.dot(nominal_R_cam[:, 0], z_new) * z_new
    if np.linalg.norm(x_proj) < 1e-6:
        x_proj = np.cross(nominal_R_cam[:, 1], z_new)
    x_new = x_proj / np.linalg.norm(x_proj)
    y_new = np.cross(z_new, x_new)
    return np.column_stack([x_new, y_new, z_new])


def generate_local_candidates(
    T_nominal_tcp: np.ndarray,
    T_tcp_cam: np.ndarray,
    obj_center_base: np.ndarray,
    bounds: dict | None,
    laterals_mm: tuple[float, ...] = (-40.0, 0.0, 40.0),
    pitches_deg: tuple[float, ...] = (-8.0, 0.0, 8.0),
    rolls_deg: tuple[float, ...] = (-15.0, 0.0, 15.0),
    min_cam_dist_m: float = 0.35,
    max_cam_dist_m: float = 1.15,
    max_tcp_shift_m: float = 0.12,
    max_tcp_rot_deg: float = 30.0,
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    """围绕标称站位生成受工作空间与位移预算约束的局部候选视角列表。

    返回 (accepted, rejected)，其中所有候选均带 `in_workspace` 布尔标记。
    """
    T_nom_cam = T_nominal_tcp @ T_tcp_cam
    T_cam_tcp = np.linalg.inv(T_tcp_cam)
    R_nom_cam = T_nom_cam[:3, :3]
    p_nom_cam = T_nom_cam[:3, 3]

    accepted: list[dict[str, Any]] = []
    rejected: list[dict[str, Any]] = []

    def _register(cand_id: str, lat_x_mm: float, lat_y_mm: float, pitch: float, roll: float, T_cam: np.ndarray) -> None:
        T_tcp = T_cam @ T_cam_tcp
        cam_dist = float(np.linalg.norm(obj_center_base - T_cam[:3, 3]))
        dt_m = float(np.linalg.norm(T_tcp[:3, 3] - T_nominal_tcp[:3, 3]))
        dtheta_deg = float(np.degrees(R.from_matrix(T_nominal_tcp[:3, :3].T @ T_tcp[:3, :3]).magnitude()))
        in_ws, ws_reason = target_inside_workspace(T_tcp[:3, 3], bounds=bounds)

        reasons: list[str] = []
        if not in_ws:
            reasons.append(ws_reason)
        if not (min_cam_dist_m <= cam_dist <= max_cam_dist_m):
            reasons.append(f"cam_dist={cam_dist:.3f}m 超出 [{min_cam_dist_m},{max_cam_dist_m}]")
        if cand_id != "nominal":
            if dt_m > max_tcp_shift_m:
                reasons.append(f"tcp_shift={dt_m*1000:.1f}mm > {max_tcp_shift_m*1000:.0f}mm")
            if dtheta_deg > max_tcp_rot_deg:
                reasons.append(f"tcp_rot={dtheta_deg:.1f}deg > {max_tcp_rot_deg:.0f}deg")

        item = {
            "candidate_id": cand_id,
            "lat_x_mm": float(lat_x_mm),
            "lat_y_mm": float(lat_y_mm),
            "pitch_deg": float(pitch),
            "roll_deg": float(roll),
            "in_workspace": bool(in_ws),
            "cam_dist_m": round(cam_dist, 4),
            "T_base_cam": T_cam,
            "T_base_tcp": T_tcp,
            "reject_reason": "; ".join(reasons),
        }
        if not reasons or cand_id == "nominal":
            accepted.append(item)
        else:
            rejected.append(item)

    _register("nominal", 0.0, 0.0, 0.0, 0.0, T_nom_cam)

    # 局部邻域采样：侧移沿标称相机 x/y 展开，叠加小俯仰与光学轴滚转
    lat_pairs: list[tuple[float, float]] = [(0.0, 0.0)]
    for lx in laterals_mm:
        if abs(lx) > 1e-6:
            lat_pairs.append((float(lx), 0.0))
    for ly in laterals_mm:
        if abs(ly) > 1e-6:
            lat_pairs.append((0.0, float(ly)))

    for lx_mm, ly_mm in lat_pairs:
        pos = p_nom_cam + R_nom_cam[:, 0] * (lx_mm / 1000.0) + R_nom_cam[:, 1] * (ly_mm / 1000.0)
        R_aim = _reaim_camera_matrix(R_nom_cam, pos, obj_center_base)
        for pitch in pitches_deg:
            for roll in rolls_deg:
                if abs(lx_mm) < 1e-6 and abs(ly_mm) < 1e-6 and abs(pitch) < 1e-6 and abs(roll) < 1e-6:
                    continue
                R_local = R.from_euler("xz", [float(pitch), float(roll)], degrees=True).as_matrix()
                T_cand_cam = np.eye(4, dtype=float)
                T_cand_cam[:3, :3] = R_aim @ R_local
                T_cand_cam[:3, 3] = pos
                cid = f"lx{lx_mm:+.0f}_ly{ly_mm:+.0f}_p{pitch:+.0f}_r{roll:+.0f}"
                _register(cid, lx_mm, ly_mm, pitch, roll, T_cand_cam)

    return accepted, rejected


def optimize_station(
    station_name: str,
    entry: dict,
    mesh: o3d.geometry.TriangleMesh,
    bbox_min: np.ndarray,
    bbox_max: np.ndarray,
    T_tcp_cam: np.ndarray,
    bounds: dict | None,
    stride: int = 16,
    laterals_mm: tuple[float, ...] = (-40.0, 0.0, 40.0),
    pitches_deg: tuple[float, ...] = (-8.0, 0.0, 8.0),
    rolls_deg: tuple[float, ...] = (-15.0, 0.0, 15.0),
    with_table: bool = False,
) -> dict[str, Any]:
    """对单个已验证站位执行局部视角优化对照。"""
    wp = entry.get("workpiece_pose") or {}
    T_base_obj = pose_matrix(wp["translation"], wp["quaternion"])
    T_nominal_tcp = pose_matrix(entry["tcp"], entry["quat"])

    obj_center_local = 0.5 * (bbox_min + bbox_max)
    obj_center_base = T_base_obj[:3, :3] @ obj_center_local + T_base_obj[:3, 3]
    char_length = float(np.linalg.norm(bbox_max - bbox_min))

    table_z = None
    if with_table:
        corners = np.array([[x, y, z] for x in (bbox_min[0], bbox_max[0])
                            for y in (bbox_min[1], bbox_max[1])
                            for z in (bbox_min[2], bbox_max[2])])
        corners_base = (T_base_obj[:3, :3] @ corners.T).T + T_base_obj[:3, 3]
        table_z = float(corners_base[:, 2].min() - 0.002)

    scene, workpiece_geom_id = build_raycast_scene(mesh, T_base_obj, table_z=table_z)
    accepted, rejected = generate_local_candidates(
        T_nominal_tcp=T_nominal_tcp,
        T_tcp_cam=T_tcp_cam,
        obj_center_base=obj_center_base,
        bounds=bounds,
        laterals_mm=laterals_mm,
        pitches_deg=pitches_deg,
        rolls_deg=rolls_deg,
    )

    evaluated: list[dict[str, Any]] = []
    for cand in accepted:
        metrics = evaluate_view_raycast(
            scene=scene,
            workpiece_geom_id=workpiece_geom_id,
            T_base_cam=cand["T_base_cam"],
            char_length=char_length,
            stride=stride,
            T_base_tcp=cand["T_base_tcp"],
            T_nominal_tcp=T_nominal_tcp,
        )
        row = {
            "candidate_id": cand["candidate_id"],
            "lat_x_mm": cand["lat_x_mm"],
            "lat_y_mm": cand["lat_y_mm"],
            "pitch_deg": cand["pitch_deg"],
            "roll_deg": cand["roll_deg"],
            "in_workspace": cand["in_workspace"],
            "cam_dist_m": cand["cam_dist_m"],
            "tcp": [round(float(v), 5) for v in cand["T_base_tcp"][:3, 3]],
            "quat": [round(float(v), 6) for v in R.from_matrix(cand["T_base_tcp"][:3, :3]).as_quat()],
            **metrics,
        }
        evaluated.append(row)

    nominal = next(r for r in evaluated if r["candidate_id"] == "nominal")
    evaluated.sort(key=lambda r: (r["usable"], r["score"]), reverse=True)
    best = evaluated[0]

    return {
        "station": station_name,
        "yaw_deg": float(entry.get("yaw_deg", 0.0)),
        "accepted_count": len(accepted),
        "rejected_count": len(rejected),
        "nominal": nominal,
        "best": best,
        "candidates": evaluated,
    }


def load_workpiece_pose_from_json(path: str | pathlib.Path) -> dict[str, list[float]]:
    """从 measure_object.py 输出 JSON 提取实时工件位姿（translation + quaternion）。"""
    payload = json.loads(pathlib.Path(path).read_text(encoding="utf-8"))
    if isinstance(payload.get("pose_base_template"), dict):
        pb = payload["pose_base_template"]
        if "translation" in pb and "quaternion" in pb:
            return {"translation": [float(v) for v in pb["translation"]],
                    "quaternion": [float(v) for v in pb["quaternion"]]}
    groups = payload.get("per_group") or []
    valid = [g["pose_base"] for g in groups
             if isinstance(g, dict) and isinstance(g.get("pose_base"), dict)
             and "translation" in g["pose_base"] and "quaternion" in g["pose_base"]]
    if not valid:
        raise ValueError(f"{path} 中未找到可用的 pose_base_template 或 per_group[*].pose_base")
    # 对多组平移取逐轴中位，选离中位最近的组对应四元数
    ts = np.array([g["translation"] for g in valid], dtype=float)
    med_t = np.median(ts, axis=0)
    idx = int(np.argmin(np.linalg.norm(ts - med_t, axis=1)))
    return {
        "translation": [float(v) for v in med_t],
        "quaternion": [float(v) for v in valid[idx]["quaternion"]],
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--station", default=None, help="指定 workpiece_views 键名，例如 0@20261120")
    parser.add_argument("--all-stations", action="store_true", help="评估所有 validated=true 且含 workpiece_pose 的站位")
    parser.add_argument("--workpiece-pose-json", default=None,
                        help="实时 measure_object.py 输出 JSON：覆盖 common.yaml 里的历史 workpiece_pose")
    parser.add_argument("--template", default=None, help="工件 STL 路径（默认优先 弹仓_装配导出.STL，缺失回落 shielding_module.stl）")
    parser.add_argument("--stride", type=int, default=16, help="像素光线采样步长（16 -> 80x60=4800 条光线）")
    parser.add_argument("--laterals-mm", default="-40,0,40", help="局部侧移网格（mm）")
    parser.add_argument("--pitches", default="-8,0,8", help="局部俯仰偏移（deg）")
    parser.add_argument("--rolls", default="-15,0,15", help="局部绕光轴滚转（deg）")
    parser.add_argument("--with-table", action="store_true", help="在工件底面下方添加桌面遮挡平面")
    parser.add_argument("--top", type=int, default=5, help="单站位模式打印前 N 名候选")
    parser.add_argument("--out", default=None, help="输出 JSON 路径")
    args = parser.parse_args()

    mesh, resolved_stl, bbox_min, bbox_max = load_workpiece_mesh(args.template)
    T_tcp_cam = load_handeye()
    cfg = load_common_config()
    views = cfg.get("workpiece_views") or {}
    bounds = cfg.get("workspace_bounds")

    laterals = tuple(float(v) for v in args.laterals_mm.split(",") if v.strip())
    pitches = tuple(float(v) for v in args.pitches.split(",") if v.strip())
    rolls = tuple(float(v) for v in args.rolls.split(",") if v.strip())

    live_wp = load_workpiece_pose_from_json(args.workpiece_pose_json) if args.workpiece_pose_json else None
    selected: list[tuple[str, dict]] = []
    if args.all_stations:
        for k, entry in views.items():
            if isinstance(entry, dict) and entry.get("validated") is True and (
                "workpiece_pose" in entry or live_wp is not None
            ):
                ent = dict(entry)
                if live_wp is not None:
                    ent["workpiece_pose"] = live_wp
                selected.append((k, ent))
    else:
        key = args.station or "0@20261120"
        entry = views.get(key)
        if not isinstance(entry, dict) or ("workpiece_pose" not in entry and live_wp is None):
            print(f"找不到可用站位 {key}")
            return 2
        ent = dict(entry)
        if live_wp is not None:
            ent["workpiece_pose"] = live_wp
        selected.append((key, ent))

    print(f"模板网格: {resolved_stl} (faces={len(mesh.triangles)}, L={np.linalg.norm(bbox_max-bbox_min):.4f} m)")
    print(f"{'站位':<14}{'yaw':>6}{'候选':>5}{'被拒':>5} | {'名义score':>9}{'最优score':>10} | "
          f"{'λmin(名义→优)':>18} | {'高光%(名→优)':>14} | {'可见%(名→优)':>14} | 最优候选")

    results: list[dict[str, Any]] = []
    for k, entry in selected:
        res = optimize_station(
            station_name=k,
            entry=entry,
            mesh=mesh,
            bbox_min=bbox_min,
            bbox_max=bbox_max,
            T_tcp_cam=T_tcp_cam,
            bounds=bounds,
            stride=args.stride,
            laterals_mm=laterals,
            pitches_deg=pitches,
            rolls_deg=rolls,
            with_table=args.with_table,
        )
        results.append(res)
        nom = res["nominal"]
        bst = res["best"]
        print(
            f"{k:<14}{res['yaw_deg']:>6.1f}{res['accepted_count']:>5d}{res['rejected_count']:>5d} | "
            f"{nom['score']:>9.3f}{bst['score']:>10.3f} | "
            f"{nom['lambda_min']:>7.3f}→{bst['lambda_min']:<7.3f}   | "
            f"{nom['glare_ratio']*100:>5.1f}→{bst['glare_ratio']*100:<5.1f}%  | "
            f"{nom['visible_ratio']*100:>5.1f}→{bst['visible_ratio']*100:<5.1f}%  | "
            f"{bst['candidate_id']} (Δt={bst['tcp_delta_mm']:.1f}mm, Δθ={bst['tcp_delta_deg']:.1f}°)"
        )

    if not args.all_stations and results:
        print(f"\n前 {args.top} 名候选明细：")
        for row in results[0]["candidates"][:args.top]:
            print(
                f"  {row['candidate_id']:<24} score={row['score']:>7.3f} λmin={row['lambda_min']:>7.3f} "
                f"glare={row['glare_ratio']*100:>4.1f}% vis={row['visible_ratio']*100:>4.1f}% "
                f"hits={row['hit_count']} Δt={row['tcp_delta_mm']:.1f}mm Δθ={row['tcp_delta_deg']:.1f}°"
            )
        best = results[0]["best"]
        xyz = " ".join(f"{v:.6f}" for v in best["tcp"])
        quat = " ".join(f"{v:.6f}" for v in best["quat"])
        print("\n最优候选规划校验命令（先 plan-only，确认无碰撞/腕限后再执行）：")
        print(f"  python3 scripts/plan_pose_ik.py {xyz} {quat} --output runtime/plan_ch3_opt.json")

    if args.out:
        out_path = pathlib.Path(args.out)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(
            json.dumps(
                {"template": str(resolved_stl), "stride": args.stride, "stations": results},
                ensure_ascii=False,
                indent=2,
            ),
            encoding="utf-8",
        )
        print(f"\n离线基准结果已写入: {out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
