"""test/test_local_view_optimizer.py — I2 局部视角离线光线投射评分器单元测试。"""

from __future__ import annotations

import json
import math
import pathlib
import subprocess
import sys

import numpy as np
import open3d as o3d
from scipy.spatial.transform import Rotation as R

REPO = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "scripts"))

import local_view_optimizer as lvo  # noqa: E402


def _look_at_cam(cam_pos: np.ndarray, target: np.ndarray) -> np.ndarray:
    z_axis = target - cam_pos
    z_axis /= np.linalg.norm(z_axis)
    up = np.array([0.0, 0.0, 1.0])
    x_axis = np.cross(up, z_axis)
    if np.linalg.norm(x_axis) < 1e-6:
        x_axis = np.array([1.0, 0.0, 0.0])
    x_axis /= np.linalg.norm(x_axis)
    y_axis = np.cross(z_axis, x_axis)
    mat = np.eye(4, dtype=float)
    mat[:3, :3] = np.column_stack([x_axis, y_axis, z_axis])
    mat[:3, 3] = cam_pos
    return mat


def test_degenerate_single_face_vs_well_conditioned_tri_face():
    """正面单面观测发生几何退化（lambda_min≈0），斜三面观测则良态（usable=True）。"""
    box = o3d.geometry.TriangleMesh.create_box(width=0.4, height=0.3, depth=0.2)
    box.translate([-0.2, -0.15, -0.1])
    box.compute_triangle_normals()
    char_len = float(np.linalg.norm(box.get_max_bound() - box.get_min_bound()))
    scene, gid = lvo.build_raycast_scene(box, np.eye(4))

    # 仅正对 +z 顶面，只能看到单一法向面 → 至少 3 个 DOF 退化
    cam_top = _look_at_cam(np.array([0.0, 0.0, 0.60]), np.array([0.0, 0.0, 0.0]))
    res_top = lvo.evaluate_view_raycast(scene, gid, cam_top, char_len, stride=12)

    # 斜 45° 三面视角同时覆盖 +x/+y/+z 三正交面
    cam_tri = _look_at_cam(np.array([0.52, 0.45, 0.42]), np.array([0.0, 0.0, 0.0]))
    res_tri = lvo.evaluate_view_raycast(scene, gid, cam_tri, char_len, stride=12)

    assert res_top["hit_count"] > 80
    assert res_top["lambda_min"] <= 1e-6
    assert res_top["usable"] is False
    assert math.isinf(res_top["cond_number"])

    assert res_tri["usable"] is True
    assert res_tri["lambda_min"] > 0.5
    assert res_tri["cond_number"] < 1e4


def test_specular_glare_penalty_triggers_on_perpendicular_incidence():
    """正垂入射面法向夹角 <12° 时 glare_ratio 显著升高，而倾角避让可降低高光惩罚。"""
    plate = o3d.geometry.TriangleMesh.create_box(width=0.45, height=0.45, depth=0.15)
    plate.translate([-0.225, -0.225, -0.075])
    plate.compute_triangle_normals()
    char_len = float(np.linalg.norm(plate.get_max_bound() - plate.get_min_bound()))
    scene, gid = lvo.build_raycast_scene(plate, np.eye(4))

    # 较远正垂正视（+z，0.95 m），中心大部区域射线与法向夹角 <12°
    cam_glare = _look_at_cam(np.array([0.0, 0.0, 0.95]), np.array([0.0, 0.0, 0.0]))
    res_glare = lvo.evaluate_view_raycast(scene, gid, cam_glare, char_len, stride=12)

    # 斜倾角看多个正交面，避免大面积正垂高光
    cam_tilted = _look_at_cam(np.array([0.45, 0.38, 0.42]), np.array([0.0, 0.0, 0.0]))
    res_tilted = lvo.evaluate_view_raycast(scene, gid, cam_tilted, char_len, stride=12)

    assert res_glare["glare_ratio"] > 0.35
    assert res_tilted["glare_ratio"] < 0.05
    assert res_tilted["score"] > res_glare["score"]


def test_workspace_hard_bounds_filter_rejects_out_of_box():
    """越界候选被标记 in_workspace=False 并放入 rejected 剔除，不进入 accepted。"""
    T_tcp_cam = lvo.load_handeye()
    cfg = lvo.load_common_config()
    entry = cfg["workpiece_views"]["0@20261120"]
    T_nom_tcp = lvo.pose_matrix(entry["tcp"], entry["quat"])
    T_obj = lvo.pose_matrix(entry["workpiece_pose"]["translation"], entry["workpiece_pose"]["quaternion"])

    # 只允许标称 TCP 周围极窄 ±10 mm 空间，40 mm 侧移应全部被工作空间闸拒绝
    nom_p = T_nom_tcp[:3, 3]
    tight_bounds = {
        "x": [float(nom_p[0] - 0.01), float(nom_p[0] + 0.01)],
        "y": [float(nom_p[1] - 0.01), float(nom_p[1] + 0.01)],
        "z": [float(nom_p[2] - 0.01), float(nom_p[2] + 0.01)],
    }
    accepted, rejected = lvo.generate_local_candidates(
        T_nominal_tcp=T_nom_tcp,
        T_tcp_cam=T_tcp_cam,
        obj_center_base=T_obj[:3, 3],
        bounds=tight_bounds,
        laterals_mm=(-40.0, 0.0, 40.0),
        pitches_deg=(0.0,),
        rolls_deg=(0.0,),
    )
    assert len(accepted) >= 1
    assert all(c["in_workspace"] is True or c["candidate_id"] == "nominal" for c in accepted)
    assert len(rejected) >= 2
    assert any(not r["in_workspace"] and "超出安全作业空间" in r["reject_reason"] for r in rejected)


def test_single_station_local_search_smoke():
    """站位 0@20261120 局部优化应保留 nominal 基线、排序稳定且最优得分不低于名义。"""
    mesh, _, bmin, bmax = lvo.load_workpiece_mesh()
    T_tcp_cam = lvo.load_handeye()
    cfg = lvo.load_common_config()
    entry = cfg["workpiece_views"]["0@20261120"]

    res = lvo.optimize_station(
        station_name="0@20261120",
        entry=entry,
        mesh=mesh,
        bbox_min=bmin,
        bbox_max=bmax,
        T_tcp_cam=T_tcp_cam,
        bounds=cfg["workspace_bounds"],
        stride=20,
    )
    cids = [c["candidate_id"] for c in res["candidates"]]
    assert "nominal" in cids
    assert res["best"]["usable"] is True
    assert res["best"]["score"] >= res["nominal"]["score"]
    # 验证按 (usable, score) 降序排列
    scores = [c["score"] for c in res["candidates"]]
    assert scores == sorted(scores, reverse=True)


def test_all_validated_stations_finite_and_usable():
    """config/tasks/common.yaml 中全部 validated=true 站位均可完成离线评价且无 NaN。"""
    mesh, _, bmin, bmax = lvo.load_workpiece_mesh()
    T_tcp_cam = lvo.load_handeye()
    cfg = lvo.load_common_config()
    views = cfg["workpiece_views"]
    validated = [(k, v) for k, v in views.items() if isinstance(v, dict) and v.get("validated") is True]
    assert len(validated) >= 10

    for name, entry in validated:
        res = lvo.optimize_station(
            station_name=name,
            entry=entry,
            mesh=mesh,
            bbox_min=bmin,
            bbox_max=bmax,
            T_tcp_cam=T_tcp_cam,
            bounds=cfg["workspace_bounds"],
            stride=24,
            laterals_mm=(-30.0, 0.0, 30.0),
            pitches_deg=(0.0,),
            rolls_deg=(0.0,),
        )
        for edge in (res["nominal"], res["best"]):
            assert edge["usable"] is True, f"{name} unusable"
            assert math.isfinite(edge["score"])
            assert math.isfinite(edge["lambda_min"]) and edge["lambda_min"] > 0.0
            assert 0.0 <= edge["glare_ratio"] <= 1.0


def test_cli_json_output(tmp_path: pathlib.Path):
    """CLI --station 与 --out 应正常退出并生成结构完整的 JSON。"""
    out_file = tmp_path / "local_view_out.json"
    proc = subprocess.run(
        [
            sys.executable,
            str(REPO / "scripts" / "local_view_optimizer.py"),
            "--station",
            "0@20261120",
            "--stride",
            "24",
            "--laterals-mm",
            "0,30",
            "--pitches",
            "0",
            "--rolls",
            "0",
            "--out",
            str(out_file),
        ],
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert proc.returncode == 0, proc.stderr
    payload = json.loads(out_file.read_text(encoding="utf-8"))
    assert len(payload["stations"]) == 1
    st = payload["stations"][0]
    assert st["station"] == "0@20261120"
    assert st["best"]["lambda_min"] > 0
