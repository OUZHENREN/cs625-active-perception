"""碰撞盒拟合（2026-12-19）。

存在理由：dartsim 不支持 SDF 网格碰撞，只能用盒子逼近；而"单个包围盒"会把
薄壁件放大好几倍（实测夹爪臂 287.9 cm³ vs 真实 82.9 cm³）。这里锁住两件事：
① 拟合体积必须明显小于包围盒；② 必须用**中平面横截面**，不能用整层顶点包络
（后者会把端部厚区扩散到中段，实测 259 cm³ 几乎等于包围盒）。
"""
from __future__ import annotations
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import fit_collision_boxes as fit  # noqa: E402


def _write_stl(path: Path, triangles) -> None:
    with path.open("wb") as fh:
        fh.write(b"\0" * 80)
        fh.write(struct.pack("<I", len(triangles)))
        for tri in triangles:
            fh.write(struct.pack("<3f", 0.0, 0.0, 0.0))
            for v in tri:
                fh.write(struct.pack("<3f", *v))
            fh.write(b"\0\0")


def _box_tris(lo, hi):
    """一个长方体的 12 个三角形。"""
    x0, y0, z0 = lo
    x1, y1, z1 = hi
    v = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
         (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
    faces = [(0, 1, 2), (0, 2, 3), (4, 6, 5), (4, 7, 6), (0, 4, 5), (0, 5, 1),
             (1, 5, 6), (1, 6, 2), (2, 6, 7), (2, 7, 3), (3, 7, 4), (3, 4, 0)]
    return [tuple(v[i] for i in face) for face in faces]


def test_plate_inside_bbox_is_fitted_far_below_bbox(tmp_path):
    """20 mm 厚板 + 40 mm 厚端块：拟合体积应远小于包围盒。"""
    path = tmp_path / "plate.stl"
    tris = _box_tris((-0.01, -0.005, -0.05), (0.05, 0.005, 0.05))       # 中部薄板
    tris += _box_tris((-0.01, -0.017, -0.07), (0.05, 0.017, -0.05))     # 一端厚块
    tris += _box_tris((-0.01, -0.017, 0.05), (0.05, 0.017, 0.07))       # 另一端厚块
    _write_stl(path, tris)
    boxes, stats = fit.report(str(path), slices=6, min_fill=0.1)
    assert stats["n"] >= 2
    assert stats["boxes_cm3"] < 0.7 * stats["bbox_cm3"], stats


def test_mesh_volume_matches_box_for_solid_box(tmp_path):
    path = tmp_path / "solid.stl"
    _write_stl(path, _box_tris((0, 0, 0), (0.1, 0.05, 0.2)))
    tris = fit.read_triangles(str(path))
    assert abs(fit.mesh_volume(tris) - 0.1 * 0.05 * 0.2) < 1e-9


def test_cross_section_reports_local_thickness(tmp_path):
    path = tmp_path / "plate.stl"
    _write_stl(path, _box_tris((-0.01, -0.005, -0.05), (0.05, 0.005, 0.05)))
    tris = fit.read_triangles(str(path))
    section = fit.cross_section(tris, axis=2, value=0.0)
    assert section is not None
    lo, hi = section
    assert abs((hi[1] - lo[1]) - 0.010) < 1e-6      # 中平面厚度 10 mm
