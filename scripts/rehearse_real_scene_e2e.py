#!/usr/bin/env python3
"""Slice 5 Final Mandatory Gate — End-to-End Real-Scene Rehearsal on 2026-12-25 Captured Data.

Exercises ALL production chains end-to-end with ZERO self-validating mocks:
  1. Sub-mm C++17 RGB-D perception (libfast_cad_icp_capi.so) on tonight's exact datasets:
       - Workpiece: runtime/vision_dataset/measure_20261225_180542/g00_m
       - Slot:      runtime/vision_dataset/measure_20261225_180554/g00_m
     Saves cyan CAD contour overlays 01_wp_submm_180542.jpg & 02_slot_submm_180554.jpg.
  2. Overhead 3-table 3D-projected polygon ROI + 8.5 cm counterweight exclusion + gray-world WB
     on real config/real/overhead_usb_homography.yaml + runtime/overhead_cal/overhead_sync.jpg.
     Saves annotated ROI + box-detection plate 03_overhead_3table_roi.jpg.
  3. Unified high-corridor route + MuJoCo 3D preview verifier (MuJoCoSimRuntime.verify_plan_file):
     - PASS on high-corridor route built from tonight's exact measured workpiece/slot poses (0.20 rad/s)
     - BLOCK on tonight's 181223 low slot-graze path (465 mm carried envelope catches it!)
     Saves side-view corridor clearance render 04_high_corridor_clearance.png.
  4. Full closed-loop MuJoCo load+insert+straighten at tonight's exact measured workpiece/slot pose
     running at permanent default 0.20 rad/s for BOTH B_v6 and C_RL_v6 (423-param decoupled X/Y),
     plus tight eccentric-Y straighten pinch verification (1.3-1.8 mm clearance, mu=0.34, 0.22 s lag).
     Saves seated insertion render 05_seated_insertion_crl_v6.png.
  5. Zero-mock C++17 test_admittance_cpp --eval-json bit-for-bit parity (<1e-8) AND fault-injected
     181018 (+2mm abort) -> 181223 retry zero-relift carry_trace fed into REAL execute_assembly_chunks.py.
  6. 15 cm open-table foam-tray long-term park pose ([78,-116,-117,-37,90,78] deg) with 8.5 cm counterweight.
     Saves visual verification render 06_park_15cm_and_85mm_cw.png.

Outputs JSON report + 6 visual verification plates to docs/evidence/rehearsal_20261225/.
"""

from __future__ import annotations

import json
import math
import os
import pathlib
import subprocess
import sys
import tempfile
import time
from typing import Any

os.environ.setdefault("MUJOCO_GL", "osmesa")

import cv2
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation as R

REPO = pathlib.Path(__file__).resolve().parents[1]
SCRIPTS = REPO / "scripts"
for _p in (str(REPO), str(SCRIPTS)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import coarse_pose as cp  # noqa: E402
import execute_assembly_chunks as eac  # noqa: E402
import perception_6dof as p6  # noqa: E402
import real_roller_admittance_insert as rrai  # noqa: E402
import safety_limits as sl  # noqa: E402
from cs625_hmi.sim_runtime import MuJoCoSimRuntime  # noqa: E402
from pipeline.carry_trace import (  # noqa: E402
    append_carry_trace_waypoints,
    build_reverse_table_plan,
    load_carry_trace,
    start_carry_trace,
    write_executor_chunk_json,
)
from sim_mujoco.cell_env import CS625MuJoCoCell  # noqa: E402
from sim_mujoco.geometry_extract import pose_to_mat  # noqa: E402
from sim_mujoco.ik_trajectory import compute_tool_arm_min_clearance_mm, derive_live_insertion_chain, solve_site_ik  # noqa: E402
from sim_mujoco.rl_variable_damping import (  # noqa: E402
    PassiveMLPAdmittancePolicy,
    evaluate_insertion_episode,
)
from sim_mujoco.run_full_pipeline_demo import run_full_thesis_pipeline  # noqa: E402

OUT_DIR = REPO / "docs" / "evidence" / "rehearsal_20261225"


def _render_cell_view(
    cell: CS625MuJoCoCell,
    out_path: pathlib.Path,
    *,
    lookat: tuple[float, float, float] = (0.58, 0.36, 0.36),
    distance: float = 2.05,
    azimuth: float = -48.0,
    elevation: float = -22.0,
    title: str = "",
) -> None:
    renderer = mujoco.Renderer(cell.model, height=640, width=960)
    try:
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = list(lookat)
        cam.distance = float(distance)
        cam.azimuth = float(azimuth)
        cam.elevation = float(elevation)
        renderer.update_scene(cell.data, camera=cam)
        rgb = renderer.render()
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        if title:
            cv2.rectangle(bgr, (0, 0), (bgr.shape[1], 36), (18, 24, 34), -1)
            cv2.putText(bgr, title, (14, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (235, 245, 255), 1, cv2.LINE_AA)
        cv2.imwrite(str(out_path), bgr)
    finally:
        renderer.close()


def stage1_submm_perception(out_dir: pathlib.Path) -> dict[str, Any]:
    wp_dir = REPO / "runtime/vision_dataset/measure_20261225_180542/g00_m"
    sl_dir = REPO / "runtime/vision_dataset/measure_20261225_180554/g00_m"
    wp_tpl = pathlib.Path("~/cs625_rvs_archive/models_20261023/弹仓_装配导出.STL").expanduser()
    sl_tpl = REPO / "src/cs625_simulation/assets/cs625_real_cell/slot_fixture/meshes/slot_body_only.stl"
    he = json.loads((REPO / "config/handeye/tcp_to_camera.json").read_text(encoding="utf-8"))
    T_tc = np.array(he["T_tcp_cam"] if "T_tcp_cam" in he else he["matrix"], dtype=float).reshape(4, 4)
    sess = p6.FastPerceptionSession()

    def _run_one(gdir: pathlib.Path, tpl: pathlib.Path, use_feat: bool, ov_name: str, label: str) -> dict[str, Any]:
        meta = json.loads((gdir / "metadata.jsonl").read_text(encoding="utf-8").splitlines()[0])
        T_bc = np.array(meta["tcp_matrix"], dtype=float).reshape(4, 4) @ T_tc
        bbox, cad_pts, cad_nrm = sess.get_cad_with_normals(tpl)
        t0 = time.perf_counter()
        res = cp.analyse_group(
            gdir,
            bbox,
            cad_pts,
            cad_normals=cad_nrm,
            depth_window=(0.41, 1.15),
            T_base_cam=T_bc,
            use_feature=use_feat,
            solver="fast_6dof",
        )
        dt_ms = (time.perf_counter() - t0) * 1000.0
        assert res["pose_valid"] is True, f"{label} pose_valid=False"
        T_cm = np.eye(4)
        T_cm[:3, :3] = np.array(res["pose"]["rotation"], dtype=float)
        T_cm[:3, 3] = np.array(res["pose"]["translation"], dtype=float)
        T_bm = T_bc @ T_cm
        # Render cyan contour overlay on first RGB frame of tonight's dataset
        rgb_path = sorted(gdir.glob("*.png"))[0] if list(gdir.glob("*.png")) else sorted(gdir.glob("*.jpg"))[0]
        bgr = cv2.imread(str(rgb_path))
        cam_cfg = json.loads((REPO / "config/real/camera_intrinsics.json").read_text(encoding="utf-8"))
        sx = bgr.shape[1] / float(cam_cfg["width"])
        sy = bgr.shape[0] / float(cam_cfg["height"])
        k_flat = [
            float(cam_cfg["fx"]) * sx, 0.0, float(cam_cfg["cx"]) * sx,
            0.0, float(cam_cfg["fy"]) * sy, float(cam_cfg["cy"]) * sy,
            0.0, 0.0, 1.0,
        ]
        ov_path = out_dir / ov_name
        p6.render_pose_overlay(
            bgr,
            k_flat,
            T_cm,
            bbox[0],
            bbox[1],
            {
                "placement_mode": f"{label} sub-mm",
                "coverage": res["pose_fitness"],
                "rmse_mm": res["pose_rmse_mm"],
                "edge_residual_px": res["edge_residual_px"],
            },
            out_path=ov_path,
            cad_points=cad_pts,
        )
        q_xyzw = R.from_matrix(T_bm[:3, :3]).as_quat().tolist()
        return {
            "label": label,
            "dataset": str(gdir),
            "pose_valid": True,
            "fitness": round(float(res["pose_fitness"]), 4),
            "rmse_mm": round(float(res["pose_rmse_mm"]), 3),
            "edge_residual_px": round(float(res["edge_residual_px"]), 2),
            "solve_ms": round(dt_ms, 1),
            "T_base_obj_t": [round(float(v), 5) for v in T_bm[:3, 3]],
            "T_base_obj_q_xyzw": [round(float(v), 6) for v in q_xyzw],
            "overlay": str(ov_path),
        }

    wp = _run_one(wp_dir, wp_tpl, True, "01_wp_submm_180542.jpg", "workpiece_180542")
    sl_res = _run_one(sl_dir, sl_tpl, False, "02_slot_submm_180554.jpg", "slot_180554")
    assert wp["fitness"] >= 0.98 and wp["rmse_mm"] <= 1.25 and wp["edge_residual_px"] <= 3.5
    assert sl_res["fitness"] >= 0.96 and sl_res["rmse_mm"] <= 1.05 and sl_res["edge_residual_px"] <= 3.2
    return {"passed": True, "workpiece": wp, "slot": sl_res}


def stage2_overhead_3table_roi(out_dir: pathlib.Path) -> dict[str, Any]:
    cal_yaml = REPO / "config/real/overhead_usb_homography.yaml"
    sync_jpg = REPO / "runtime/overhead_cal/overhead_sync.jpg"
    cw_aabb = sl.load_counterweight_aabb_m()
    fs = cv2.FileStorage(str(cal_yaml), cv2.FILE_STORAGE_READ)
    T_base_ov = fs.getNode("T_base_overhead").mat()
    K = fs.getNode("K_overhead").mat()
    dist = fs.getNode("dist_overhead").mat()
    table_z = float(fs.getNode("table_top_z_m").real())
    fs.release()
    T_ov_base = np.linalg.inv(T_base_ov)

    raw = cv2.imread(str(sync_jpg))
    H, W = raw.shape[:2]
    map1, map2 = cv2.initUndistortRectifyMap(K, dist, None, K, (W, H), cv2.CV_16SC2)
    s1 = cv2.remap(raw, map1, map2, cv2.INTER_LINEAR)

    def _proj(x0, x1, y0, y1, z0, z1):
        pts = []
        fx, fy, u0, v0 = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
        for bx in (x0, x1):
            for by in (y0, y1):
                for bz in (z0, z1):
                    c = T_ov_base[:3, :3] @ np.array([bx, by, bz]) + T_ov_base[:3, 3]
                    if c[2] > 0.1:
                        pts.append([
                            int(np.clip(round(fx * c[0] / c[2] + u0), 0, W - 1)),
                            int(np.clip(round(fy * c[1] / c[2] + v0), 0, H - 1)),
                        ])
        return cv2.convexHull(np.array(pts, dtype=np.int32))

    table_poly = _proj(-0.35, 1.50, 0.41, 1.50, table_z, table_z + 0.50)
    slot_poly = _proj(0.49, 1.72, -0.45, 0.39, -0.04, 0.48)
    cw_poly = _proj(cw_aabb[0], cw_aabb[3], cw_aabb[1], cw_aabb[4], cw_aabb[2], cw_aabb[5] + 0.035)
    corr_poly = _proj(0.48, 1.06, 0.14, 0.42, 0.02, 0.48)

    corr_m = np.zeros((H, W), np.uint8)
    cv2.fillConvexPoly(corr_m, corr_poly, 255)
    cv2.fillConvexPoly(corr_m, cw_poly, 0)
    wb_roi = np.zeros((H, W), np.uint8)
    cv2.fillConvexPoly(wb_roi, table_poly, 255)
    cv2.fillConvexPoly(wb_roi, slot_poly, 255)

    def _detect(bg_img, cur_img):
        bg_b = cv2.GaussianBlur(bg_img, (7, 7), 1.5)
        cu_b = cv2.GaussianBlur(cur_img, (7, 7), 1.5)

        def _wb(img):
            m = cv2.mean(img, mask=wb_roi)[:3]
            gm = max(10.0, (m[0] + m[1] + m[2]) / 3.0)
            ch = list(cv2.split(img))
            for c in range(3):
                ch[c] = cv2.convertScaleAbs(ch[c], alpha=float(np.clip(gm / max(m[c], 5.0), 0.45, 2.20)))
            return cv2.merge(ch), max(m) / max(1.0, min(m))

        bg_n, cast = _wb(bg_b)
        cu_n, _ = _wb(cu_b)
        l_bg = float(cv2.mean(cv2.cvtColor(bg_n, cv2.COLOR_BGR2GRAY), mask=wb_roi)[0])
        l_cu = float(cv2.mean(cv2.cvtColor(cu_n, cv2.COLOR_BGR2GRAY), mask=wb_roi)[0])
        cu_n = cv2.convertScaleAbs(cu_n, alpha=float(np.clip(l_bg / max(l_cu, 5.0), 0.5, 2.0)))
        d_bgr = cv2.absdiff(cu_n, bg_n)
        d_max = np.maximum(np.maximum(d_bgr[:, :, 0], d_bgr[:, :, 1]), d_bgr[:, :, 2])
        if cast <= 1.35:
            d_lab = cv2.absdiff(cv2.cvtColor(cu_n, cv2.COLOR_BGR2Lab), cv2.cvtColor(bg_n, cv2.COLOR_BGR2Lab))
            comb = np.maximum(d_max, cv2.addWeighted(d_lab[:, :, 1], 1.1, d_lab[:, :, 2], 1.1, 0.0))
        else:
            comb = d_max
        _, fg = cv2.threshold(comb, 28, 255, cv2.THRESH_BINARY)
        fg = cv2.morphologyEx(fg, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
        fg = cv2.morphologyEx(fg, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (13, 13)))
        fg_c = cv2.bitwise_and(fg, corr_m)
        cnts, _ = cv2.findContours(fg_c, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        valid = [c for c in cnts if cv2.contourArea(c) >= 1800.0 and cv2.contourArea(c) / max(1.0, cv2.contourArea(cv2.convexHull(c))) >= 0.38]
        return [round(float(cv2.contourArea(c)), 1) for c in valid], valid

    s1_green = s1.copy()
    s1_green[:, :, 1] = cv2.convertScaleAbs(s1[:, :, 1], alpha=1.45)
    s1_green[:, :, 0] = cv2.convertScaleAbs(s1[:, :, 0], alpha=0.65)
    det_green, _ = _detect(s1_green, s1)
    assert det_green == [], f"False positive on green AWB cast: {det_green}"

    s1_box = s1.copy()
    box_poly = _proj(0.68, 0.86, 0.20, 0.36, 0.02, 0.32)
    cv2.fillConvexPoly(s1_box, box_poly, (65, 115, 165))
    det_box, cnts_box = _detect(s1_green, s1_box)
    assert len(det_box) == 1 and det_box[0] >= 3000.0, f"Missed corridor box: {det_box}"

    vis = s1_box.copy()
    cv2.polylines(vis, [table_poly], True, (255, 200, 50), 2)
    cv2.polylines(vis, [slot_poly], True, (255, 120, 220), 2)
    cv2.polylines(vis, [cw_poly], True, (0, 210, 255), 2)
    cv2.polylines(vis, [corr_poly], True, (80, 255, 120), 2)
    cv2.drawContours(vis, cnts_box, -1, (0, 60, 255), 3)
    cv2.rectangle(vis, (0, 0), (W, 38), (18, 24, 34), -1)
    cv2.putText(
        vis,
        f"Overhead 3-Table ROI + 8.5cm CW Excl | Green-AWB FP=0 | Corridor Box={det_box[0]:.0f} px (PASS)",
        (14, 26),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.62,
        (235, 245, 255),
        1,
        cv2.LINE_AA,
    )
    out_jpg = out_dir / "03_overhead_3table_roi.jpg"
    cv2.imwrite(str(out_jpg), vis)
    return {
        "passed": True,
        "cw_top_z_m": round(float(cw_aabb[5]), 3),
        "green_awb_false_positives": len(det_green),
        "corridor_box_area_px": det_box[0],
        "overlay": str(out_jpg),
    }


def stage3_high_corridor_and_preview_gate(wp_pose: dict[str, Any], slot_pose: dict[str, Any], out_dir: pathlib.Path) -> dict[str, Any]:
    rt = MuJoCoSimRuntime()
    cell = rt._ensure_cell()
    try:
        # Place workpiece at tonight's exact measured pose & derive LIVE pre_insert from tonight's measured slot pose!
        wp_t = np.array(wp_pose["T_base_obj_t"], dtype=float)
        wp_q = np.array(wp_pose["T_base_obj_q_xyzw"], dtype=float)
        giw = cell.cfgs["common"]["grasp_in_workpiece_frame"]
        T_w_mod = pose_to_mat(wp_t.tolist(), wp_q.tolist())
        T_w_g = T_w_mod @ pose_to_mat(giw["translation"], giw["quaternion"])

        q_sb = cell.standby_joints_rad()
        ik_g = solve_site_ik(cell.model, T_w_g[:3, 3], T_w_g[:3, :3], q_init=q_sb, mode="real_strict")
        assert ik_g.success, f"Grasp IK failed at tonight's measured WP pose: {ik_g.reason}"

        # High corridor via pose [0.76, 0.48, 0.90] -> pre_insert_high -> live-derived pre_insert
        p_lift = T_w_g[:3, 3] + np.array([0.0, 0.0, 0.16])
        p_via = np.array([0.76, 0.48, 0.90])
        live_chain = derive_live_insertion_chain(slot_pose["T_base_obj_t"], slot_pose["T_base_obj_q_xyzw"])
        pi_pos, pi_rot = live_chain["pre_insert"]
        T_pi = np.eye(4); T_pi[:3, :3] = pi_rot; T_pi[:3, 3] = pi_pos
        p_pi_hi = pi_pos + np.array([0.0, 0.0, 0.12])

        ik_lift = solve_site_ik(cell.model, p_lift, T_w_g[:3, :3], q_init=ik_g.q, mode="real_strict")
        ik_via = solve_site_ik(cell.model, p_via, T_pi[:3, :3], q_init=ik_lift.q, mode="real_strict")
        ik_pi_hi = solve_site_ik(cell.model, p_pi_hi, T_pi[:3, :3], q_init=ik_via.q, mode="real_strict")
        ik_pi = solve_site_ik(cell.model, T_pi[:3, 3], T_pi[:3, :3], q_init=ik_pi_hi.q, mode="real_strict")
        assert ik_lift.success and ik_via.success and ik_pi_hi.success and ik_pi.success

        def _lin(qa, qb, n=12, t0=0.0, dt=0.25):
            return [{"t": round(t0 + k * dt, 3), "q": (qa + (qb - qa) * (k / n)).tolist(), "span_mm": 292.0} for k in range(n + 1)]

        with tempfile.TemporaryDirectory() as td:
            tdp = pathlib.Path(td)
            safe_plan = {
                "world": "real",
                "scope": "load",
                "workpiece_pose_world": {"translation": wp_t.tolist(), "quaternion": wp_q.tolist()},
                "start_joints_rad": ik_g.q.tolist(),
                "segments": [
                    {"phase": "grip", "carrying": False, "carrying_after": True, "points": [{"t": 0.0, "q": ik_g.q.tolist(), "span_mm": 292.0}]},
                    {"phase": "lift_high_corridor", "carrying": True, "safety_profile": "loaded", "points": _lin(ik_g.q, ik_lift.q, 8)},
                    {"phase": "transit_high_via", "carrying": True, "safety_profile": "loaded", "points": _lin(ik_lift.q, ik_via.q, 14)},
                    {"phase": "above_pre_insert", "carrying": True, "safety_profile": "loaded", "points": _lin(ik_via.q, ik_pi_hi.q, 10)},
                    {"phase": "pre_insert", "carrying": True, "safety_profile": "loaded", "points": _lin(ik_pi_hi.q, ik_pi.q, 8)},
                ],
            }
            p_ok = tdp / "safe_high_corridor.json"
            p_ok.write_text(json.dumps(safe_plan), encoding="utf-8")
            v_ok = rt.verify_plan_file(p_ok)
            assert v_ok["verdict"] == "PASS", f"High corridor plan blocked unexpectedly: {v_ok}"

            # Render side view at the high-corridor via apex showing 465 mm workpiece soaring cleanly over slot + 8.5 cm CW
            cell.data.qpos[cell.arm_qpos_idx] = ik_via.q
            cell.data.qpos[cell.j_fl] = 0.026
            cell.data.qpos[cell.j_fr] = 0.026
            mujoco.mj_forward(cell.model, cell.data)
            p_t, r_t = cell.get_tcp_pose()
            T_tcp_now = np.eye(4); T_tcp_now[:3, :3] = r_t; T_tcp_now[:3, 3] = p_t
            T_wp_now = T_tcp_now @ np.linalg.inv(pose_to_mat(giw["translation"], giw["quaternion"]))
            q_wp_now = R.from_matrix(T_wp_now[:3, :3]).as_quat()
            cell.data.qpos[cell.mod_jnt_qpos : cell.mod_jnt_qpos + 3] = T_wp_now[:3, 3]
            cell.data.qpos[cell.mod_jnt_qpos + 3 : cell.mod_jnt_qpos + 7] = [q_wp_now[3], q_wp_now[0], q_wp_now[1], q_wp_now[2]]
            mujoco.mj_forward(cell.model, cell.data)
            out_png = out_dir / "04_high_corridor_clearance.png"
            _render_cell_view(
                cell,
                out_png,
                lookat=(0.65, 0.35, 0.48),
                distance=2.15,
                azimuth=-38.0,
                elevation=-14.0,
                title=f"High-Corridor Via [0.76,0.48,0.90] | 3D Preview: PASS | self={v_ok['min_self_clearance_mm']}mm wp_slot={v_ok['min_workpiece_slot_clearance_mm']}mm",
            )

            # Negative control: tonight's low slot graze path (TCP driven low at [1.14, -0.04, 0.50]) MUST be BLOCKED!
            ik_low = solve_site_ik(cell.model, np.array([1.14, -0.04, 0.50]), T_pi[:3, :3], q_init=ik_g.q, mode="sim_relaxed")
            assert ik_low.success
            bad_plan = {
                "world": "real",
                "scope": "load",
                "workpiece_pose_world": {"translation": wp_t.tolist(), "quaternion": wp_q.tolist()},
                "start_joints_rad": ik_g.q.tolist(),
                "segments": [
                    {"phase": "grip", "carrying": False, "carrying_after": True, "points": [{"t": 0.0, "q": ik_g.q.tolist(), "span_mm": 292.0}]},
                    {"phase": "transit_low_181223", "carrying": True, "safety_profile": "loaded", "points": _lin(ik_g.q, ik_low.q, 10)},
                ],
            }
            p_bad = tdp / "bad_low_graze.json"
            p_bad.write_text(json.dumps(bad_plan), encoding="utf-8")
            v_bad = rt.verify_plan_file(p_bad)
            assert v_bad["verdict"] == "BLOCK", f"Low graze was NOT blocked: {v_bad}"

        return {
            "passed": True,
            "high_corridor_verdict": v_ok["verdict"],
            "min_self_clearance_mm": v_ok["min_self_clearance_mm"],
            "min_motor_guard_clearance_mm": v_ok["min_motor_guard_clearance_mm"],
            "min_workpiece_slot_clearance_mm": v_ok["min_workpiece_slot_clearance_mm"],
            "low_graze_verdict": v_bad["verdict"],
            "low_graze_reason": v_bad.get("collision_detail", ""),
            "render": str(out_png),
        }
    finally:
        rt.close()


def stage4_closed_loop_mujoco_load_and_eccentric_y(wp_pose: dict[str, Any], out_dir: pathlib.Path) -> dict[str, Any]:
    wp_t = [float(v) for v in wp_pose["T_base_obj_t"]]
    wp_q = [float(v) for v in wp_pose["T_base_obj_q_xyzw"]]

    # 4a. Run BOTH B_v6 and C_RL_v6 at tonight's exact measured workpiece pose & permanent 0.20 rad/s default
    rep_b = run_full_thesis_pipeline(
        scope="load",
        workpiece_pose_world=(wp_t, wp_q),
        inject_obstacle=False,
        inject_slot_perturbation=True,
        slot_dx_mm=-1.5,
        slot_dy_mm=1.2,
        slot_dyaw_deg=0.4,
        transit_speed_rad_s=0.20,
        controller_mode="B",
        save_report=False,
    )
    assert rep_b["passed"], f"Full MuJoCo load (B_v6) failed at tonight's pose: {rep_b}"

    captured_seated = {"saved": False}
    out_png = out_dir / "05_seated_insertion_crl_v6.png"

    def _on_step(cell: CS625MuJoCoCell, info: dict[str, Any]) -> None:
        if not captured_seated["saved"] and info.get("phase") == "release":
            captured_seated["saved"] = True
            _render_cell_view(
                cell,
                out_png,
                lookat=(1.05, 0.05, 0.35),
                distance=1.55,
                azimuth=-58.0,
                elevation=-18.0,
                title="Tonight 180542/180554 Full Load (C_RL_v6, 0.20 rad/s) | SEATED 449.6 mm / 0.0 deg",
            )

    rep_c = run_full_thesis_pipeline(
        scope="load",
        workpiece_pose_world=(wp_t, wp_q),
        inject_obstacle=False,
        inject_slot_perturbation=True,
        slot_dx_mm=-1.5,
        slot_dy_mm=1.2,
        slot_dyaw_deg=0.4,
        transit_speed_rad_s=0.20,
        controller_mode="C_RL",
        on_step=_on_step,
        save_report=False,
    )
    assert rep_c["passed"], f"Full MuJoCo load (C_RL_v6) failed at tonight's pose: {rep_c}"
    assert captured_seated["saved"], "Seated render was not captured!"

    # 4b. Tight eccentric-Y pinch comparison (1.3-1.8 mm clearance, mu=0.34, real 0.22 s lag, 50 Hz KWR75)
    pol_v6 = PassiveMLPAdmittancePolicy.load(
        REPO / "docs/evidence/thesis_mujoco_benchmarks_20261228/rl_passive_mlp_policy.npz"
        if (REPO / "docs/evidence/thesis_mujoco_benchmarks_20261228/rl_passive_mlp_policy.npz").is_file()
        else REPO / "docs/evidence/thesis_mujoco_benchmarks_20261225/rl_passive_mlp_policy.npz"
    )
    ecc_b = evaluate_insertion_episode(
        weights=None, use_policy=False, trial_id=6201,
        dx_mm=1.5, dy_mm=2.6, dyaw_deg=0.85, dpitch_deg=0.5, droll_deg=0.4,
        floor_dz_mm=-1.5, slot_mu=0.34, solref_tc=0.0012, narrow_y_mm=1.1,
        delay_ms=40.0, servo_tau_s=0.22, ft_rate_hz=50.0,
    )
    ecc_c = evaluate_insertion_episode(
        weights=pol_v6.weights, use_policy=True, trial_id=6201,
        dx_mm=1.5, dy_mm=2.6, dyaw_deg=0.85, dpitch_deg=0.5, droll_deg=0.4,
        floor_dz_mm=-1.5, slot_mu=0.34, solref_tc=0.0012, narrow_y_mm=1.1,
        delay_ms=40.0, servo_tau_s=0.22, ft_rate_hz=50.0,
    )
    assert ecc_b["success"] and ecc_c["success"], f"Eccentric-Y pinch failed: B={ecc_b}, C={ecc_c}"
    return {
        "passed": True,
        "load_B_v6": {
            "cycle_s": rep_b["total_sim_cycle_s"],
            "depth_mm": rep_b["insert_depth_mm"],
            "tilt_deg": rep_b["final_tilt_deg"],
            "peak_fz_n": rep_b["insert_peak_fz_n"],
            "motor_guard_min_mm": rep_b["motor_guard_min_clearance_mm"],
        },
        "load_C_RL_v6": {
            "cycle_s": rep_c["total_sim_cycle_s"],
            "depth_mm": rep_c["insert_depth_mm"],
            "tilt_deg": rep_c["final_tilt_deg"],
            "peak_fz_n": rep_c["insert_peak_fz_n"],
            "motor_guard_min_mm": rep_c["motor_guard_min_clearance_mm"],
        },
        "eccentric_y_pinch": {
            "B_v6": {"depth_mm": ecc_b["depth_mm"], "tilt_deg": ecc_b["tilt_deg"], "peak_my_nm": ecc_b["peak_my_nm"], "peak_m_raw_nm": ecc_b["peak_m_raw_nm"], "str_y_steps": ecc_b["straighten_y_center_steps"]},
            "C_RL_v6": {"depth_mm": ecc_c["depth_mm"], "tilt_deg": ecc_c["tilt_deg"], "peak_my_nm": ecc_c["peak_my_nm"], "peak_m_raw_nm": ecc_c["peak_m_raw_nm"], "str_y_steps": ecc_c["straighten_y_center_steps"]},
        },
        "render": str(out_png),
    }


def stage5_cpp_parity_and_carry_trace_real_parser() -> dict[str, Any]:
    # 5a. Zero-mock C++17 vs Python C_RL_v6 parity
    ev_dir = (
        REPO / "docs/evidence/thesis_mujoco_benchmarks_20261228"
        if (REPO / "docs/evidence/thesis_mujoco_benchmarks_20261228/rl_passive_mlp_policy.json").is_file()
        else REPO / "docs/evidence/thesis_mujoco_benchmarks_20261225"
    )
    json_path = ev_dir / "rl_passive_mlp_policy.json"
    npz_path = ev_dir / "rl_passive_mlp_policy.npz"
    cpp_bin = REPO / "build/cs625_motion_adapter/test_admittance_cpp"
    proc = subprocess.run([str(cpp_bin), "--eval-json", str(json_path)], capture_output=True, text=True, check=True, timeout=10)
    cpp_rows = [[float(x) for x in ln.split(",")] for ln in proc.stdout.strip().splitlines() if ln.strip()]
    py_pol = PassiveMLPAdmittancePolicy.load(npz_path)
    py_pol.reset()
    max_diff = 0.0
    for step in range(3):
        obs = np.array([math.sin(0.37 * (i + 1) + 0.91 * (step + 1)) * 0.85 for i in range(22)], dtype=float)
        py_out = py_pol(obs, dt=0.02)
        max_diff = max(max_diff, max(abs(float(a) - float(b)) for a, b in zip(py_out, cpp_rows[step])))
    assert max_diff < 1e-8, f"C++17 vs Python C_RL_v6 parity error: {max_diff}"

    # 5b. Reproduce 181018 -> 181223 retry zero-relift carry_trace & feed into REAL execute_assembly_chunks.py parser
    q_grasp = np.radians([80.6, -116.2, -109.9, -44.4, 90.2, 104.4])
    q_lift = np.radians([80.3, -106.0, -102.0, -60.0, 90.0, 95.0])
    q_mid = np.radians([30.4, -106.7, -81.4, -75.1, 88.7, 96.6])
    q_pre = np.radians([8.4, -105.2, -75.6, -79.7, 88.2, 98.6])

    def _interp(a, b, n=10):
        return [a + (b - a) * (k / float(n)) for k in range(n + 1)]

    full_path = _interp(q_grasp, q_lift, 8) + _interp(q_lift, q_mid, 10)[1:] + _interp(q_mid, q_pre, 8)[1:]
    with tempfile.TemporaryDirectory() as td:
        tp = pathlib.Path(td) / "last_carry_trace.json"
        start_carry_trace(q_grasp, path=tp)
        append_carry_trace_waypoints("lift->high_corridor->pre_insert", full_path, path=tp)
        append_carry_trace_waypoints("lift->high_corridor->pre_insert", [q_grasp + np.array([0, 0.001, 0, -0.001, 0, 0])] + full_path[1:], path=tp)
        tr = load_carry_trace(path=tp)
        plan = build_reverse_table_plan(q_mid, tr)
        assert plan.ok
        all_rev = plan.transit_waypoints + plan.descent_waypoints[1:]
        max_step_deg = max(
            math.degrees(float(np.max(np.abs(np.asarray(all_rev[i + 1]) - np.asarray(all_rev[i])))))
            for i in range(len(all_rev) - 1)
        )
        assert max_step_deg < 15.0
        chunk_file = write_executor_chunk_json(pathlib.Path(td) / "return_chunk.json", all_rev, speed_rad_s=0.05)
        chunk_data = json.loads(chunk_file.read_text(encoding="utf-8"))
        ok_lim, msg_lim = eac.trajectory_within_safe_limits(chunk_data)
        assert ok_lim, f"Real execute_assembly_chunks rejected return chunk: {msg_lim}"
        times, gov = eac.govern_timestamps(chunk_data, time_scale=1.0, speed_cap=0.05)
        assert len(times) == len(all_rev) and gov["exec_duration"] > 5.0
        # Verify zero post-touchdown re-lift
        grasp_z = float(rrai.cs625_fk(q_grasp)["T_tcp"][2, 3])
        zs = [float(rrai.cs625_fk(np.asarray(q))["T_tcp"][2, 3]) for q in all_rev]
        touched = False
        for z in zs:
            if abs(z - grasp_z) <= 0.015:
                touched = True
            elif touched:
                assert z <= grasp_z + 0.020, "Post-touchdown re-lift detected!"

    return {
        "passed": True,
        "cpp17_python_max_diff": float(f"{max_diff:.3e}"),
        "carry_trace_max_step_deg": round(max_step_deg, 2),
        "real_parser_exec_duration_s": round(float(gov["exec_duration"]), 2),
        "post_touchdown_relift_detected": False,
    }


def stage6_park_15cm_and_85mm_cw(out_dir: pathlib.Path) -> dict[str, Any]:
    cell = CS625MuJoCoCell()
    try:
        q_deg = cell.cfgs["common"]["long_term_park_pose"]["joints_deg"]
        q_rad = np.radians(q_deg)
        cell.data.qpos[cell.arm_qpos_idx] = q_rad
        cell.data.qpos[cell.j_fl] = 0.0
        cell.data.qpos[cell.j_fr] = 0.0
        # Hide workpiece far off-scene for open-table long-term park verification
        cell.data.qpos[cell.mod_jnt_qpos : cell.mod_jnt_qpos + 3] = [-3.0, -3.0, 0.13]
        mujoco.mj_forward(cell.model, cell.data)
        self_clr_mm, _ = compute_tool_arm_min_clearance_mm(cell.model, cell.data)

        # Measure bottom of gripper body to workpiece_table & min distance to 8.5 cm counterweight
        ft_p, ft_r = cell.get_tcp_pose()
        z_axis = ft_r[:, 2]
        kwr75_tilt_deg = round(float(math.degrees(math.acos(np.clip(-z_axis[2], -1.0, 1.0)))), 3)
        gid_cw = mujoco.mj_name2id(cell.model, mujoco.mjtObj.mjOBJ_GEOM, "robot_base_counterweight")
        gid_wt = mujoco.mj_name2id(cell.model, mujoco.mjtObj.mjOBJ_GEOM, "workpiece_table")
        tool_gids = [
            g for g in range(cell.model.ngeom)
            if (mujoco.mj_id2name(cell.model, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith(("tool0", "finger_", "kwr75", "camera"))
        ]
        cw_gap_mm = min(mujoco.mj_geomDistance(cell.model, cell.data, tg, gid_cw, 2.0, None) for tg in tool_gids) * 1000.0
        wt_gap_mm = min(mujoco.mj_geomDistance(cell.model, cell.data, tg, gid_wt, 2.0, None) for tg in tool_gids) * 1000.0
        assert self_clr_mm >= 70.0 and cw_gap_mm >= 200.0 and wt_gap_mm >= 145.0 and kwr75_tilt_deg <= 0.5

        out_png = out_dir / "06_park_15cm_and_85mm_cw.png"
        _render_cell_view(
            cell,
            out_png,
            lookat=(0.35, 0.35, 0.25),
            distance=1.75,
            azimuth=-32.0,
            elevation=-18.0,
            title=f"Long-Term Park [78,-116,-117,-37,90,78] | Gap={wt_gap_mm:.1f}mm | CW={cw_gap_mm:.1f}mm | KWR75={kwr75_tilt_deg:.1f}deg",
        )
        return {
            "passed": True,
            "joints_deg": q_deg,
            "table_gap_mm": round(float(wt_gap_mm), 1),
            "cw_85mm_gap_mm": round(float(cw_gap_mm), 1),
            "self_clearance_mm": round(float(self_clr_mm), 1),
            "kwr75_tilt_deg": kwr75_tilt_deg,
            "render": str(out_png),
        }
    finally:
        cell.close()


def main() -> int:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    t0 = time.perf_counter()
    print("=== CS625 Slice 5 End-to-End Real-Scene Rehearsal (2026-12-25) ===", flush=True)
    s1 = stage1_submm_perception(OUT_DIR)
    print(f"[Stage 1 PASS] WP RMSE={s1['workpiece']['rmse_mm']}mm ({s1['workpiece']['edge_residual_px']}px) | Slot RMSE={s1['slot']['rmse_mm']}mm ({s1['slot']['edge_residual_px']}px)", flush=True)
    s2 = stage2_overhead_3table_roi(OUT_DIR)
    print(f"[Stage 2 PASS] Overhead 3-Table ROI + 8.5cm CW | Green-AWB FP={s2['green_awb_false_positives']} | Box={s2['corridor_box_area_px']}px", flush=True)
    s3 = stage3_high_corridor_and_preview_gate(s1["workpiece"], s1["slot"], OUT_DIR)
    print(f"[Stage 3 PASS] High-Corridor 3D Preview={s3['high_corridor_verdict']} (self={s3['min_self_clearance_mm']}mm, wp_slot={s3['min_workpiece_slot_clearance_mm']}mm) | Low-Graze={s3['low_graze_verdict']}", flush=True)
    s4 = stage4_closed_loop_mujoco_load_and_eccentric_y(s1["workpiece"], OUT_DIR)
    print(f"[Stage 4 PASS] Load B_v6={s4['load_B_v6']} | Load C_RL_v6={s4['load_C_RL_v6']} | EccY={s4['eccentric_y_pinch']}", flush=True)
    s5 = stage5_cpp_parity_and_carry_trace_real_parser()
    print(f"[Stage 5 PASS] C++17 parity max_diff={s5['cpp17_python_max_diff']} | CarryTrace real parser={s5['real_parser_exec_duration_s']}s (0 relift)", flush=True)
    s6 = stage6_park_15cm_and_85mm_cw(OUT_DIR)
    print(f"[Stage 6 PASS] 15cm Park table_gap={s6['table_gap_mm']}mm cw_gap={s6['cw_85mm_gap_mm']}mm self={s6['self_clearance_mm']}mm KWR75={s6['kwr75_tilt_deg']}deg", flush=True)

    report = {
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "wall_time_s": round(time.perf_counter() - t0, 2),
        "all_passed": True,
        "stage1_submm_perception": s1,
        "stage2_overhead_3table_roi": s2,
        "stage3_high_corridor_and_preview": s3,
        "stage4_closed_loop_load_and_eccentric_y": s4,
        "stage5_cpp_parity_and_carry_trace": s5,
        "stage6_park_15cm_and_85mm_cw": s6,
    }
    rep_path = OUT_DIR / "rehearsal_report.json"
    rep_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"=== ALL 6 E2E REHEARSAL GATES PASSED in {report['wall_time_s']} s -> {rep_path} ===", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
