#!/usr/bin/env python3
"""Generate pure center slot body STL (`slot_body_only.stl`) from `slot_fixture_collision.stl`.

Removes left/right fixed mounting pedestals (Y < -430.0 mm and Y > +44.0 mm), base clamping plates,
and the 10 straddling pedestal mounting bolts, retaining ONLY the 43 solid bodies of the center
aluminum slot frame (`Y in [-430.0, +44.0] mm`, `156 x 474 x 435 mm`) with the exact same
`slot_origin` coordinate frame (`[0, 0, 0]` at the top reference corner).
"""

from __future__ import annotations

import argparse
import pathlib
import numpy as np
import open3d as o3d

REPO = pathlib.Path(__file__).resolve().parents[1]
DEFAULT_SRC = (
    REPO / "src" / "cs625_simulation" / "assets" / "cs625_real_cell"
    / "slot_fixture" / "meshes" / "slot_fixture_collision.stl"
)
DEFAULT_DST = (
    REPO / "src" / "cs625_simulation" / "assets" / "cs625_real_cell"
    / "slot_fixture" / "meshes" / "slot_body_only.stl"
)

# Exact center slot frame Y boundaries in slot_origin coordinates (metres)
SLOT_BODY_Y_MIN_M = -0.4302
SLOT_BODY_Y_MAX_M = 0.0442


def build_slot_body_mesh(
    src_path: pathlib.Path = DEFAULT_SRC,
    dst_path: pathlib.Path = DEFAULT_DST,
    y_min_m: float = SLOT_BODY_Y_MIN_M,
    y_max_m: float = SLOT_BODY_Y_MAX_M,
) -> dict:
    mesh = o3d.io.read_triangle_mesh(str(src_path))
    if len(mesh.triangles) == 0:
        raise RuntimeError(f"Empty mesh: {src_path}")
    mesh.merge_close_vertices(1e-5)
    tri_clusters, cluster_cnts, _ = mesh.cluster_connected_triangles()
    tri_clusters = np.asarray(tri_clusters)
    tris = np.asarray(mesh.triangles)
    verts = np.asarray(mesh.vertices)

    keep_cids: set[int] = set()
    dropped_cids = 0
    for cid in range(len(cluster_cnts)):
        t_idx = np.where(tri_clusters == cid)[0]
        cv = verts[np.unique(tris[t_idx].ravel())]
        by0 = float(cv[:, 1].min())
        by1 = float(cv[:, 1].max())
        # Strictly inside center slot Y-span: drops both side pedestals/clamps AND straddling mount bolts
        if by0 >= y_min_m and by1 <= y_max_m:
            keep_cids.add(cid)
        else:
            dropped_cids += 1

    keep_mask = np.isin(tri_clusters, list(keep_cids))
    kept_tris = tris[keep_mask]
    out = o3d.geometry.TriangleMesh()
    out.vertices = o3d.utility.Vector3dVector(verts)
    out.triangles = o3d.utility.Vector3iVector(kept_tris)
    out.remove_unreferenced_vertices()
    out.compute_vertex_normals()

    dst_path.parent.mkdir(parents=True, exist_ok=True)
    ok = o3d.io.write_triangle_mesh(str(dst_path), out, write_ascii=False)
    if not ok:
        raise RuntimeError(f"Failed to write {dst_path}")

    ov = np.asarray(out.vertices)
    b0, b1 = ov.min(axis=0) * 1000.0, ov.max(axis=0) * 1000.0
    return {
        "src": str(src_path),
        "dst": str(dst_path),
        "bodies_kept": len(keep_cids),
        "bodies_dropped": dropped_cids,
        "triangles": int(len(out.triangles)),
        "vertices": int(len(out.vertices)),
        "bbox_min_mm": [round(float(x), 1) for x in b0],
        "bbox_max_mm": [round(float(x), 1) for x in b1],
        "size_mm": [round(float(x), 1) for x in (b1 - b0)],
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--src", type=pathlib.Path, default=DEFAULT_SRC)
    ap.add_argument("--dst", type=pathlib.Path, default=DEFAULT_DST)
    args = ap.parse_args()
    info = build_slot_body_mesh(args.src, args.dst)
    print(
        f"[slot_body_only] kept={info['bodies_kept']} bodies ({info['triangles']} tris), "
        f"dropped={info['bodies_dropped']} clamp/pedestal/bolt bodies | "
        f"size_mm={info['size_mm']} min={info['bbox_min_mm']} max={info['bbox_max_mm']} -> {info['dst']}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
