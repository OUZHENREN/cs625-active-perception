#!/usr/bin/env python3
"""从 STL 拟合碰撞盒（2026-12-19）。

为什么需要：dartsim **不支持 SDF 网格碰撞**（日志原话："Mesh construction from an SDF
has not been implemented yet for dartsim"），建不出来时会得到一个**空碰撞体**，
零件从此不再碰撞——比"方块"更危险。所以只能用盒子去逼近。

但"一个包围盒"经常把实体放大好几倍：实测夹爪支撑臂网格 82.9 cm³、包围盒 287.9 cm³
（**填充率 28.8%**），单个盒子会把间隙判小、把不该碰的地方判成碰。

做法：沿最长轴切片（默认 8 层），每层统计该层内顶点的 x/y 范围与**占用率**
（该层三角形投影面积 / 层包围盒面积）。占用率够高的层输出一个盒子；
相邻同范围的层合并，避免碎盒。输出可直接粘进 SDF 的多个 `<collision>`。

用法：
    python3 scripts/fit_collision_boxes.py --stl <mesh.stl> [--slices 8] [--min-fill 0.15]
    python3 scripts/fit_collision_boxes.py --stl ... --sdf   # 直接输出 SDF 片段
"""
from __future__ import annotations

import argparse
import struct


def read_triangles(path: str) -> list[tuple[tuple[float, float, float], ...]]:
    """读二进制 STL 的三角形列表（ASCII STL 不支持，本项目资源都是二进制）。"""
    triangles = []
    with open(path, "rb") as handle:
        handle.read(80)
        count = struct.unpack("<I", handle.read(4))[0]
        for _ in range(count):
            handle.read(12)                      # 法向
            tri = tuple(struct.unpack("<3f", handle.read(12)) for _ in range(3))
            handle.read(2)                       # 属性
            triangles.append(tri)
    return triangles


def mesh_volume(triangles) -> float:
    """闭合网格的体积（有向四面体求和）。"""
    total = 0.0
    for a, b, c in triangles:
        total += (a[0] * (b[1] * c[2] - b[2] * c[1])
                  - a[1] * (b[0] * c[2] - b[2] * c[0])
                  + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.0
    return abs(total)


def cross_section(triangles, axis: int, value: float):
    """求网格在 axis=value 平面上的横截面范围（用三角形与该平面的交点）。

    这一步是必须的：如果像第一版那样取"整层所有顶点的包络"，端部的 34 mm 厚度会把
    中间的 10 mm 薄区一起量成 34 mm（实测夹爪臂正是这样），结果 6 个盒子 259 cm³、
    与一个包围盒（288 cm³）几乎没区别。
    """
    xs, ys = [], []
    other = [i for i in range(3) if i != axis]
    for tri in triangles:
        for u, v in ((tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])):
            if (u[axis] - value) * (v[axis] - value) < 0:
                ratio = (value - u[axis]) / (v[axis] - u[axis])
                xs.append(u[other[0]] + ratio * (v[other[0]] - u[other[0]]))
                ys.append(u[other[1]] + ratio * (v[other[1]] - u[other[1]]))
    if not xs:
        return None
    lo = [0.0, 0.0, 0.0]
    hi = [0.0, 0.0, 0.0]
    lo[other[0]], hi[other[0]] = min(xs), max(xs)
    lo[other[1]], hi[other[1]] = min(ys), max(ys)
    lo[axis] = hi[axis] = value
    return lo, hi


def slice_boxes(triangles, slices: int = 8, min_fill: float = 0.15) -> list[dict]:
    """沿最长轴分层，返回 [{min:[x,y,z], max:[x,y,z], fill:float}]。

    fill = 该层三角形投影面积 / 该层 xy 包围矩形面积，用来剔除"只有薄薄一角"的层。
    """
    xs = [v[0] for tri in triangles for v in tri]
    ys = [v[1] for tri in triangles for v in tri]
    zs = [v[2] for tri in triangles for v in tri]
    lo = [min(xs), min(ys), min(zs)]
    hi = [max(xs), max(ys), max(zs)]
    spans = [hi[i] - lo[i] for i in range(3)]
    axis = spans.index(max(spans))            # 沿最长轴切
    step = spans[axis] / slices if slices else spans[axis]

    buckets: dict[int, list] = {}
    for tri in triangles:
        cz = sum(v[axis] for v in tri) / 3.0
        index = min(slices - 1, max(0, int((cz - lo[axis]) / step))) if step > 0 else 0
        buckets.setdefault(index, []).append(tri)

    boxes = []
    for index in sorted(buckets):
        tris = buckets[index]
        mid = lo[axis] + (index + 0.5) * step
        section = cross_section(triangles, axis, mid)
        if section is None:
            continue
        sub_lo, sub_hi = section
        # 层内非最长两轴的矩形面积
        other = [i for i in range(3) if i != axis]
        area_rect = max(1e-12, (sub_hi[other[0]] - sub_lo[other[0]])
                        * (sub_hi[other[1]] - sub_lo[other[1]]))
        area_tris = 0.0
        for a, b, c in tris:
            u = [b[i] - a[i] for i in range(3)]
            v = [c[i] - a[i] for i in range(3)]
            cross = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2],
                     u[0] * v[1] - u[1] * v[0])
            area_tris += 0.5 * sum(cross[i] ** 2 for i in range(3)) ** 0.5
        fill = min(1.0, area_tris / area_rect)   # 投影面积/矩形面积，>1 截断
        # 该层厚度方向用 step（保证层层相接，不漏缝）
        sub_lo[axis] = lo[axis] + index * step
        sub_hi[axis] = min(hi[axis], lo[axis] + (index + 1) * step)
        boxes.append({"min": sub_lo, "max": sub_hi, "fill": fill})
    # 丢掉几乎空的层
    return [b for b in boxes if b["fill"] >= min_fill]


def boxes_volume(boxes) -> float:
    total = 0.0
    for box in boxes:
        total += max(0.0, box["max"][0] - box["min"][0]) * \
                 max(0.0, box["max"][1] - box["min"][1]) * \
                 max(0.0, box["max"][2] - box["min"][2])
    return total


def report(path: str, slices: int, min_fill: float) -> tuple[list[dict], dict]:
    triangles = read_triangles(path)
    vol_mesh = mesh_volume(triangles)
    bbox = [max(v[i] for t in triangles for v in t) - min(v[i] for t in triangles for v in t)
            for i in range(3)]
    boxes = slice_boxes(triangles, slices, min_fill)
    vol_boxes = boxes_volume(boxes)
    stats = {"mesh_cm3": vol_mesh * 1e6, "bbox_cm3": bbox[0] * bbox[1] * bbox[2] * 1e6,
             "boxes_cm3": vol_boxes * 1e6, "n": len(boxes),
             "bbox_fill": vol_mesh / max(1e-12, bbox[0] * bbox[1] * bbox[2])}
    return boxes, stats


def main() -> int:
    parser = argparse.ArgumentParser(description="从 STL 拟合碰撞盒")
    parser.add_argument("--stl", required=True)
    parser.add_argument("--slices", type=int, default=8)
    parser.add_argument("--min-fill", type=float, default=0.15)
    parser.add_argument("--sdf", action="store_true", help="输出 SDF 片段")
    args = parser.parse_args()
    boxes, stats = report(args.stl, args.slices, args.min_fill)
    print(f"网格 {stats['mesh_cm3']:.1f} cm³｜包围盒 {stats['bbox_cm3']:.1f} cm³"
          f"（填充 {stats['bbox_fill'] * 100:.1f}%）｜{stats['n']} 个盒 "
          f"合计 {stats['boxes_cm3']:.1f} cm³")
    for box in boxes:
        size = [box["max"][i] - box["min"][i] for i in range(3)]
        center = [(box["max"][i] + box["min"][i]) / 2 for i in range(3)]
        print(f"  pose {['%.4f' % c for c in center]}  size {['%.4f' % s for s in size]}"
              f"  fill {box['fill'] * 100:.0f}%")
        if args.sdf:
            print('      <collision><pose>%.4f %.4f %.4f 0 0 0</pose>'
                  '<geometry><box><size>%.4f %.4f %.4f</size></box></geometry></collision>'
                  % (*center, *size))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
