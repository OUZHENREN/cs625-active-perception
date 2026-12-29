#!/usr/bin/env python3
"""一条命令完成"观测 → 测量 → 质量判定 → base 系位姿"（效率模式观测环节的替代接口）。

它做的事
--------
    采集 N 组 → 三平面 + CAD 配准（含翻转消歧）→ base 系位姿 → 重复性与质量判定

质量门槛（不通过就以退出码 2 拒绝输出，下游不得使用）
    · 每组都要出位姿（三平面成功或兜底成功）
    · 覆盖率中位数 ≥ 0.95
    · 无翻转歧义（flip_check.ambiguous 全为 False）
    · 组间中心重复性 ≤ 5 mm、姿态重复性 ≤ 2°

用法
----
    source scripts/source_dev_env.sh --full
    python3 scripts/measure_object.py \
        --template ~/cs625_rvs_archive/models_20261023/弹仓_装配导出.STL \
        --depth-window 0.5 1.2 --groups 4 --out runtime/measurements/workpiece.json
"""

from __future__ import annotations

import argparse
import json
import pathlib
import subprocess
import sys
import time

import numpy as np

REPO = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "scripts"))
import coarse_pose as cp                                        # noqa: E402

# 覆盖率判据（2026-11-19 所有者：0.95 略严，降到 0.90 作为硬底线）
# 分两层，既放宽又不丢失"证据是否充分"这个信号：
#   · ≥ MIN_COVERAGE（0.95）        → 合格
#   · MIN_COVERAGE_FLOOR..0.95      → 合格但**标记低覆盖**（输出/日志里带 low_coverage），
#                                     论文里可与高覆盖样本区分
#   · < MIN_COVERAGE_FLOOR（0.90）  → REFUSE
MIN_COVERAGE = 0.95
MIN_COVERAGE_FLOOR = 0.90
# 精观测门（2026-11-12 收紧）：扶手与工件之间的插入间隙每侧只有 2 mm，
# 5 mm / 2° 的"重复性"根本保证不了能插进去。历史实测能做到 0.3–0.5 mm，
# 所以精观测要求 ≤1.0 mm / ≤0.5°；达不到就应当换视角重测，而不是带着误差去抓。
MAX_TRANSLATION_MM = 1.0
MAX_ROTATION_DEG = 0.5


def refine_pose_base(row: dict, directory, cad, bbox, base_cam,
                     depth_window=(0.41, 1.10)) -> dict:
    """在 D2 位姿上做 D3 细配准，并把结果写回 pose_base。"""
    import fine_pose as fp
    from scipy.spatial.transform import Rotation as _R
    if base_cam is None:
        return row
    pose = np.eye(4)
    pose[:3, :3] = _R.from_quat(row["pose_base"]["quaternion"]).as_matrix()
    pose[:3, 3] = row["pose_base"]["translation"]
    depth, k = cp.load_group(directory)
    points, _ = cp.extract_workpiece(depth, k, *depth_window)
    pose_cam = np.linalg.inv(base_cam) @ pose
    points = cp.reject_with_pose(points, pose_cam, cad, threshold_m=0.02)
    refined_cam = fp.fine_icp(points, cad, pose_cam)
    refined = base_cam @ refined_cam
    fit_before, _ = fp.coverage(points, cad, pose_cam)
    fit_after, rmse_after = fp.coverage(points, cad, refined_cam)
    shift = float(np.linalg.norm(refined_cam[:3, 3] - pose_cam[:3, 3]) * 1000.0)
    if shift > 20.0 or fit_after + 1e-6 < fit_before:
        row["refine"] = {"accepted": False, "shift_mm": round(shift, 2),
                         "coverage_before": round(fit_before, 4),
                         "coverage_after": round(fit_after, 4)}
        return row
    centre_obj = (bbox[0] + bbox[1]) / 2
    row["pose_base"] = {
        "translation": [round(float(v), 5) for v in refined[:3, 3]],
        "quaternion": [round(float(v), 6) for v in
                       _R.from_matrix(np.array(refined[:3, :3])).as_quat()],
        "centre_mm": [round(float(v) * 1000, 1) for v in
                      (refined[:3, :3] @ centre_obj + refined[:3, 3])],
    }
    row["refine"] = {"accepted": True, "shift_mm": round(shift, 2),
                     "coverage_before": round(fit_before, 4),
                     "coverage_after": round(fit_after, 4),
                     "rmse_mm": round(rmse_after, 2)}
    return row


def publish_stage(node, stage: str, payload: dict) -> None:
    """把视觉流程的每一步发到 /vision_stage（面板订阅它，把"黑盒"摊开）。"""
    try:
        from std_msgs.msg import String
        if getattr(node, "vision_pub", None) is None:
            node.vision_pub = node.create_publisher(String, "/vision_stage", 10)
        payload = dict(payload)
        payload["stage"] = stage
        payload["stamp"] = time.time()
        node.vision_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))
    except Exception:  # noqa: BLE001 - 进度推送不能影响测量
        pass


def workpiece_on_wooden_table(row: dict) -> tuple[bool, str]:
    """2026-12-29 硬围栏：工件预设的 6-DOF 中心必须落在木质工件桌范围内，
    严禁把铝合金插槽台（Y≈208 mm, Z≈-15 mm，2026-12-28 192034 事故）误判为平躺工件。"""
    pb = row.get("pose_base")
    if not isinstance(pb, dict):
        return True, ""
    c_mm = pb.get("centre_mm")
    if not (isinstance(c_mm, (list, tuple)) and len(c_mm) == 3):
        return True, ""
    try:
        x_m, y_m, z_m = float(c_mm[0]) / 1000.0, float(c_mm[1]) / 1000.0, float(c_mm[2]) / 1000.0
    except (TypeError, ValueError):
        return True, ""
    if not (-0.40 <= x_m <= 1.55 and 0.42 <= y_m <= 1.55 and -0.08 <= z_m <= 0.40):
        return (
            False,
            f"工件中心不在木桌范围内 (xyz=[{c_mm[0]:.1f},{c_mm[1]:.1f},{c_mm[2]:.1f}]mm, 要求 Y∈[420,1550]mm)",
        )
    return True, ""


def row_is_credible(row: dict, coarse_stage: bool, preset: str = "") -> bool:
    """一组测量是否可信。

    精观测：位姿有效 + 对称解可用 + 没有"缺一轴"（或已由双平面+桌面+扶手联合约束补齐）。
    粗观测：只看覆盖率（扶手判据在粗观测不适用），但 workpiece 预设仍须落在木桌 3D 围栏内。
    """
    if preset == "workpiece":
        on_tbl, _ = workpiece_on_wooden_table(row)
        if not on_tbl:
            return False
    check = row.get("symmetry_check") or {}
    if coarse_stage:
        return float(row.get("pose_fitness", 0.0)) >= 0.70
    if row.get("unconstrained_axis_obj") is not None:
        return False
    return bool(row.get("pose_valid", True)) and bool(check.get("valid", True))


def row_passes_early_stop(row: dict, preset: str, coarse_stage: bool) -> tuple[bool, str]:
    """判定单组测量是否达到高置信早停条件（达标即可跳过剩余组，不浪费后续拍图时间）。"""
    if "pose_base" not in row:
        return False, "no_pose"
    if not row_is_credible(row, coarse_stage, preset=preset):
        return False, row_degenerate_reason(row, preset=preset)
    cov = float(row.get("pose_fitness") or 0.0)
    check = row.get("symmetry_check") or {}
    if check.get("ambiguous"):
        return False, "flip_ambiguous"
    if check.get("prior_rejected"):
        return False, "prior_rejected"
    if coarse_stage:
        if cov >= 0.85:
            return True, f"coarse_high_conf(cov={cov:.3f})"
        return False, f"coarse_cov={cov:.3f}<0.85"
    if preset == "workpiece":
        h_score = float(check.get("handle_score") or 0.0)
        h_margin = float(check.get("handle_margin") or 0.0)
        rmse = row.get("pose_rmse_mm")
        rmse_ok = (rmse is None) or (float(rmse) <= 4.2)
        if row.get("source") == "fast_6dof":
            pen_mm = float(row.get("penetration_mm") or 0.0)
            edge_px = row.get("edge_residual_px")
            edge_ok = (edge_px is None) or (float(edge_px) <= 3.0)
            if cov >= 0.95 and h_score >= 0.78 and h_margin >= 0.40 and rmse_ok and pen_mm <= 35.0 and edge_ok:
                return (
                    True,
                    f"fast_6dof_high_conf(mode={row.get('placement_mode')},cov={cov:.3f},"
                    f"rmse={rmse},handle={h_score:.3f},margin={h_margin:.3f},edge={edge_px}px)",
                )
            return (
                False,
                f"fast_6dof(cov={cov:.3f},rmse={rmse},handle={h_score:.3f},margin={h_margin:.3f},"
                f"pen={pen_mm},edge={edge_px}px)",
            )
        raw_planes = row.get("planes")
        planes_ok = True if raw_planes is None else (int(raw_planes) >= 3)
        # Calibrated to real PS800-E1 brushed-aluminum noise floor (3.4-3.9 mm on 4-plane 0.97+ cov);
        # require >=3 planes (when reported by legacy 3-plane) + high coverage + clear handle margin to early-stop on group 1,
        # otherwise automatically capture all 3 groups for median fusion.
        if cov >= 0.96 and h_score >= 0.80 and h_margin >= 0.55 and planes_ok and rmse_ok:
            return (
                True,
                f"workpiece_high_conf(cov={cov:.3f},planes={raw_planes},rmse={rmse},handle={h_score:.3f},margin={h_margin:.3f})",
            )
        return False, f"cov={cov:.3f},planes={raw_planes},rmse={rmse},handle={h_score:.3f},margin={h_margin:.3f}"
    # slot fine
    rmse = row.get("pose_rmse_mm")
    rmse_ok = (rmse is None) or (float(rmse) <= 4.2)
    edge_px = row.get("edge_residual_px")
    slot_edge_ok = (edge_px is None) or (float(edge_px) <= 3.5)
    if cov >= 0.93 and rmse_ok and slot_edge_ok:
        return True, f"slot_high_conf(cov={cov:.3f},rmse={rmse},edge={edge_px}px,mode={row.get('placement_mode')})"
    return False, f"slot_cov={cov:.3f},rmse={rmse},edge={edge_px}px"


def aggregate_template_pose(credible_rows: list[dict]) -> dict:
    """融合多组模板位姿：平移取中位，姿态取离中位平移最近的一组。"""
    from scipy.spatial.transform import Rotation as _R
    tpl_trans = np.array([row["pose_base"]["translation"] for row in credible_rows], dtype=float)
    template_t = np.median(tpl_trans, axis=0)
    nearest = int(np.argmin(np.linalg.norm(tpl_trans - template_t, axis=1)))
    quat = np.array(
        _R.from_quat(credible_rows[nearest]["pose_base"]["quaternion"]).as_quat(),
        dtype=float,
    )
    return {
        "translation": [round(float(v), 5) for v in template_t],
        "quaternion": [round(float(v), 6) for v in quat.tolist()],
        "per_group_translation": [
            [round(float(v), 5) for v in row["pose_base"]["translation"]]
            for row in credible_rows
        ],
    }


def row_degenerate_reason(row: dict, preset: str = "") -> str:
    """说清楚一组为什么不可信（不要再把所有情况都叫"退化"）。"""
    if preset == "workpiece":
        on_tbl, tbl_reason = workpiece_on_wooden_table(row)
        if not on_tbl:
            return tbl_reason
    axis = row.get("unconstrained_axis_obj")
    if axis is not None:
        return f"缺一轴（沿对象轴 {axis} 无观测约束，需换视角）"
    check = row.get("symmetry_check") or {}
    if not check.get("valid", True):
        # 不确定是"扶手分低"还是"扶手余量不足"，只报实际数值，不要编造"< 0.5"
        return (f"对称性判据不过（扶手 {check.get('handle_score')}，"
                f"余量 {check.get('handle_margin')}）")
    if not row.get("pose_valid", True):
        return "位姿置信不足"
    return "退化"


def prior_stub_payload(pose_base: dict, age_min: float) -> dict:
    """先验顶替实拍时写下的记录。

    2026-11-24 修正（所有者：为什么这次粗观测没有实拍）：这里**不再编造覆盖率**。
    旧代码是 ``coverage = float(payload.get("coverage", 0.97))``，而先验文件里
    根本没有 coverage 字段，于是每次都写成 0.97——下游看到"覆盖率 0.97"，
    实际上一张照片都没有。现在如实写 ``coverage_median = None`` + ``measured=false``，
    宁可让下游拒绝（例如 add_station_from_measurement 会直接报"无法登记"），
    也不给假证据。
    """
    return {
        "stamp": time.strftime("%Y%m%d_%H%M%S"),
        "source": "prior",
        "measured": False,
        "prior_age_min": round(float(age_min), 1),
        "groups": 0,
        "verdict": "OK",
        "reasons": [],
        "coverage_median": None,
        "coverage_note": "来自先验，未实测（measure 阶段命中 --prior-max-age-min 捷径）",
        "per_group": [{"group": "g00_m", "planes": 0, "pose_fitness": None,
                       "pose_base": pose_base, "source": "prior"}],
    }


HAND_EYE_PATH = REPO / "config" / "handeye" / "tcp_to_camera.json"


def write_env_metadata(dataset: pathlib.Path, base_cam) -> None:
    """给采集组补上 ``metadata.jsonl`` + ``<组名>_depth.npy``，让环境建模能直接用。

    背景（所有者 2026-11-25 决定 A）：测量数据集本来只写 ``depth.npy`` + ``meta.json``，
    而 meta.json 里**没有机械臂位姿**，所以 ``model_environment.py`` 会把每组都跳过
    （"no metadata.jsonl (depth frames carry no pose)"），现有的点云因此无法用来建模。

    但测量时机械臂是静止的，``T_base_cam`` 已经算出来了，所以可以反推
    ``T_base_tcp = T_base_cam @ inv(T_tcp_cam)`` 写进 metadata。
    model_environment 需要的形式是：每帧 ``<stem>_depth.npy`` 加上
    ``metadata.jsonl`` 里一行 ``{"file": <stem>, "tcp_matrix": <16 个浮点>}``。

    深度文件用**硬链接**指向原来的 ``depth.npy``，不额外占空间；同一份数据两边都能读。
    """
    if base_cam is None:
        print("[env metadata] 没有 T_base_cam，跳过（这份数据集不能用于环境建模）")
        return
    try:
        handeye = json.loads(HAND_EYE_PATH.read_text(encoding="utf-8"))
        T_tcp_cam = np.array(handeye["T_tcp_cam"], dtype=float)
    except Exception as error:  # noqa: BLE001
        print(f"[env metadata] 读手眼标定失败，跳过：{error}")
        return
    T_base_tcp = np.asarray(base_cam, dtype=float) @ np.linalg.inv(T_tcp_cam)
    flat = [round(float(v), 6) for v in T_base_tcp.reshape(-1)]
    written = 0
    for directory in sorted(dataset.glob("g*")):
        if not directory.is_dir():
            continue
        depth = directory / "depth.npy"
        if not depth.is_file():
            continue
        stem = directory.name
        link = directory / f"{stem}_depth.npy"
        # 单位必须转换：measure_object 存的是**米（float32）**，
        # 而 model_environment 按 **uint16 毫米** 处理（阈值 DEPTH_MIN_M*1000=150 …
        # DEPTH_MAX_M*1000=2000）。直接硬链接会让整帧被判"无效"，
        # 表现为 "frames with fewer than 1000 valid points"（2026-11-25 实测）。
        try:
            metres = np.load(depth).astype(np.float32)
            millimetres = np.where(np.isfinite(metres) & (metres > 0.0),
                                   metres * 1000.0, 0.0)
            np.save(link, np.clip(millimetres, 0, 65535).astype(np.uint16))
        except Exception as error:  # noqa: BLE001
            print(f"[env metadata] {stem}: 深度转换失败，跳过（{error}）")
            continue
        (directory / "metadata.jsonl").write_text(json.dumps({
            "file": stem,
            "tcp_matrix": flat,
            "tcp_base": [round(float(v), 6) for v in np.asarray(base_cam, float)[:3, 3]],
            "source": "measure_object (T_base_tcp = T_base_cam @ inv(T_tcp_cam))",
        }, ensure_ascii=False) + "\n", encoding="utf-8")
        written += 1
    print(f"[env metadata] 已为 {written} 个采集组写入 metadata.jsonl + 深度硬链接"
          f"（T_base_tcp xyz={np.round(T_base_tcp[:3, 3], 4).tolist()}）")


def main(argv: list[str] | None = None, *, session=None, external_node=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--preset", choices=["workpiece", "slot"], default="workpiece",
                        help="workpiece=弹仓（用扶手判据）；slot=插槽夹具（用整体覆盖率判据）")
    parser.add_argument("--solver", choices=["fast_6dof", "legacy_3plane"], default="fast_6dof",
                        help="fast_6dof=全6-DOF C++17批量配准(默认)；legacy_3plane=保留旧三平面RANSAC供论文消融")
    parser.add_argument("--template", default=None)
    parser.add_argument("--no-refine", dest="refine", action="store_false",
                        help="fine 阶段不做 D3 细配准（默认做）")
    parser.add_argument("--stage", choices=["coarse", "fine"], default="fine",
                        help="coarse=只要能给出一个'够用来算精观测位'的粗略位姿（5–20 mm 可接受）；"
                             "fine=严格质量门（给最终位姿）")
    parser.add_argument("--groups", type=int, default=4, help="采集组数（每组取中位）")
    parser.add_argument("--frames", type=int, default=3,
                        help="每组帧数（默认 3，取中位）。所有者 2026-11-24："
                             "粗观测用 2 组×2 帧提速，精观测保持 3 组×3 帧不变")
    parser.add_argument("--prior", default="",
                        help="先验 JSON（粗观测/上次成功结果）；写 auto 表示用 "
                             "runtime/measurements/workpiece_prior.json（会自动更新）")
    parser.add_argument("--prior-max-age-min", type=float, default=0.0,
                        help="先验文件足够新（分钟）时，粗观测直接采用它、不再重新测量；"
                             "0 表示总重新测量")
    parser.add_argument("--auto-release", action="store_true",
                        help="带先验失败时自动退回【无先验】重试一次（工件被大幅移动后的冷启动）")
    parser.add_argument(
        "--cluster-tol-mm", type=float, default=2.0,
        help="组间一致性阈值（mm），超过即判离群。粗观测可放宽到 15（正视平板时组间位姿散 1 cm）；"
             "精观测必须保持 2（扶手间隙每侧只有 2 mm）")
    parser.add_argument("--prior-tol-mm", type=float, default=40.0)
    parser.add_argument("--prior-tol-deg", type=float, default=15.0)
    parser.add_argument("--depth-window", type=float, nargs=2, default=None,
                        metavar=("MIN_M", "MAX_M"),
                        help="默认用 preset 的建议深度窗（工件 0.41–1.10 / 插槽 0.48–1.35）")
    parser.add_argument("--observe-pose", default=None,
                        help="观测位名字（config 里）；给了就先做取景检查，BAD 直接拒绝采集")
    parser.add_argument("--object-pose", default=None,
                        help="工件的上一帧测量结果（取景检查用）；插槽不需要")
    parser.add_argument("--cad-points", type=int, default=40000)
    parser.add_argument("--early-stop", dest="early_stop", action="store_true", default=True,
                        help="按组流式采集：首组/前组满足高置信判据即早停跳过剩余组（默认开启；--groups 为最大上限）")
    parser.add_argument("--no-early-stop", dest="early_stop", action="store_false",
                        help="禁用早停，完整采集全部 --groups 组（用于论文组间重复性统计实验）")
    parser.add_argument("--offline-dataset", default=None,
                        help="离线复算已有 runtime/vision_dataset/<stamp> 目录（不连相机；配合 --T-base-cam 或元信息）")
    parser.add_argument("--out", default=None)
    args = parser.parse_args(argv)

    _slot_body = (
        REPO / "src/cs625_simulation/assets/cs625_real_cell/slot_fixture"
        / "meshes/slot_body_only.stl"
    )
    _slot_full = (
        REPO / "src/cs625_simulation/assets/cs625_real_cell/slot_fixture"
        / "meshes/slot_fixture_collision.stl"
    )
    presets = {
        "workpiece": {
            "template": str(pathlib.Path.home()
                            / "cs625_rvs_archive/models_20261023/弹仓_装配导出.STL"),
            "window": (0.41, 1.40),      # 2026-12-22 放宽至 1.40 m 覆盖 ±200 mm 大范围移远工件
        },
        "slot": {
            # 2026-12-24 所有者：视觉定位模板只用中间纯插槽主体（去掉左右固定座、压块与联接螺栓）
            "template": str(_slot_body if _slot_body.is_file() else _slot_full),
            "window": (0.48, 1.35),      # frame_check(slot_coarse) 建议值
        },
    }
    template_arg = args.template or presets[args.preset]["template"]
    use_feature = args.preset == "workpiece"
    if args.template is None:
        print(f"preset {args.preset} → 模板 {template_arg}，特征判据 {'用' if use_feature else '不用'}")

    if args.observe_pose:
        import frame_check
        try:
            frame = frame_check.check(args.preset, args.observe_pose, args.object_pose)
        except (KeyError, ValueError) as error:
            print(f"取景检查跳过：{error}")
            frame = None
        if frame:
            print(f"取景检查：{frame['verdict']}，{frame['corners_inside']}/8 角入画，"
                  f"深度 {frame['depth_range_m'][0]:.2f}–{frame['depth_range_m'][1]:.2f} m，"
                  f"建议窗 {frame['suggested_window_m']}")
            if frame["verdict"] == "BAD":
                print("取景判定 BAD：先调整观测位，不采集", file=sys.stderr)
                return 2

    stamp = time.strftime("%Y%m%d_%H%M%S")
    template_path = pathlib.Path(template_arg).expanduser()
    cad_normals = None
    if session is not None:
        bbox, cad, cad_normals = session.get_cad_with_normals(template_path)
    else:
        bbox = cp.load_template_bbox(template_path)
        import open3d as o3d
        mesh = o3d.io.read_triangle_mesh(str(template_path))
        cad, cad_normals = cp.sample_mesh_with_normals(mesh, args.cad_points, seed=7)

    offline_dirs: list[pathlib.Path] | None = None
    base_cam = None
    if args.offline_dataset:
        dataset = pathlib.Path(args.offline_dataset)
        offline_dirs = sorted(p for p in dataset.glob("g*") if p.is_dir())
        if not offline_dirs:
            print(f"离线数据集 {dataset} 中没有 g* 目录", file=sys.stderr)
            return 2
        # Recover T_base_cam from metadata.jsonl + hand-eye if available
        meta_j = offline_dirs[0] / "metadata.jsonl"
        if meta_j.is_file():
            try:
                m_row = json.loads(meta_j.read_text(encoding="utf-8").splitlines()[0])
                T_b_tcp = np.asarray(m_row["tcp_matrix"], dtype=float).reshape(4, 4)
                he = json.loads(HAND_EYE_PATH.read_text(encoding="utf-8"))
                base_cam = T_b_tcp @ np.asarray(he["T_tcp_cam"], dtype=float)
            except Exception:  # noqa: BLE001
                base_cam = None
    else:
        dataset = REPO / "runtime" / "vision_dataset" / f"measure_{stamp}"
        base_cam = cp._read_base_camera(external_node=external_node)
    if base_cam is None:
        print("读不到 TCP，无法换算到 base 系", file=sys.stderr)
        return 2

    depth_window = tuple(args.depth_window or presets[args.preset]["window"])
    focus = None
    prior_pose_base = None
    if args.preset == "workpiece":
        # 2026-12-22 适配 ±200 mm / ±45° 大范围移件：
        # 粗观测半径放宽至 0.55 m（旧 0.30 m 会切掉移远工件本体与扶手）；
        # 精观测若有当次粗测中心，自动以当次粗测中心为中心做 0.36 m 紧球裁。
        import yaml
        config = yaml.safe_load((REPO / "config/tasks/common.yaml").read_text()) or {}
        spec = config.get("workpiece_focus")
        if spec and len(spec) >= 4:
            f_center = np.array(spec[:3], dtype=float)
            f_radius = max(float(spec[3]), 0.55) if args.stage == "coarse" else max(float(spec[3]), 0.36)
            if args.stage == "fine" and args.prior and args.prior != "auto":
                try:
                    _pp = json.loads(pathlib.Path(args.prior).read_text(encoding="utf-8"))
                    _cm = _pp.get("pose_base_centre_mm")
                    if _cm and len(_cm) == 3:
                        f_center = np.array([float(v) / 1000.0 for v in _cm], dtype=float)
                except Exception:  # noqa: BLE001
                    pass
            focus = (f_center, f_radius)
            print(f"工件球裁({args.stage})：中心 {np.round(focus[0], 3)}，半径 {focus[1]:.2f} m")
    if args.preset == "slot":
        # 2026-12-24 宽区裁剪 + 软先验种子（兼容标准装夹与后续斜放/短边朝下/移位）：
        # 纯插槽主体模板不含两侧黑色固定座与压块，半径 0.55 m 覆盖整张插槽台面，
        # 两侧固定座由 fast_6dof 的 20 mm 模型邻域自动剥离。
        import yaml
        from scipy.spatial.transform import Rotation as _Rotation
        config = yaml.safe_load((REPO / "config/tasks/common.yaml").read_text())
        bbox_centre = (bbox[0] + bbox[1]) / 2
        T_base_slot = np.eye(4)
        T_base_slot[:3, :3] = _Rotation.from_quat(config["slot_origin_q"]).as_matrix()
        T_base_slot[:3, 3] = config["slot_origin"]
        centre = T_base_slot[:3, :3] @ bbox_centre + T_base_slot[:3, 3]
        radius = max(0.55, float(np.linalg.norm(bbox[1] - bbox[0]) / 2 + 0.12))
        focus = (centre, radius)
        prior_pose_base = T_base_slot.copy()      # 软先验种子（在 fast_6dof 中与全 6-DOF 候选同台竞争）
        print(f"插槽主体宽区裁剪：中心 {np.round(centre, 3)}，球裁半径 {radius:.2f} m（软先验）")
    print(f"深度窗：{depth_window[0]:.2f}–{depth_window[1]:.2f} m")
    # 视觉流程进度：有 rclpy 就发 /vision_stage，没有就只打印
    coarse_stage = args.stage == "coarse"
    prior_pose = None
    prior_path = args.prior
    if prior_path == "auto":
        candidate = REPO / "runtime" / "measurements" / "workpiece_prior.json"
        if candidate.exists() and args.prior_max_age_min > 0:
            age_min = (time.time() - candidate.stat().st_mtime) / 60.0
            if age_min <= args.prior_max_age_min:
                print(f"先验新鲜（{age_min:.1f} 分钟 < {args.prior_max_age_min:.1f}）"
                      f"→ 粗观测直接采用先验，不再测量")
                print("  注意：本次**没有拍照**，coverage_median 记为 None（不再用 0.97 顶替）")
                payload = json.loads(candidate.read_text(encoding="utf-8"))
                pose = payload["per_group"][0]["pose_base"]
                out = pathlib.Path(args.out) if args.out else None
                if out:
                    out.parent.mkdir(parents=True, exist_ok=True)
                    out.write_text(json.dumps(prior_stub_payload(pose, age_min),
                                              ensure_ascii=False, indent=2),
                                   encoding="utf-8")
                return 0
        prior_path = str(candidate) if candidate.exists() else ""
        if prior_path:
            print(f"自动先验：{candidate.name}")
    if prior_path:
        try:
            prior_payload = json.loads(pathlib.Path(prior_path).read_text(encoding="utf-8"))
            prior_row = (prior_payload.get("per_group") or [None])[0]
            if prior_row:
                import scipy.spatial.transform as _sst
                prior_pose = (np.array(prior_row["pose_base"]["translation"], dtype=float),
                              _sst.Rotation.from_quat(prior_row["pose_base"]["quaternion"]))
                print(f"先验位姿：{np.round(prior_pose[0], 4)}（偏离 >{args.prior_tol_mm:.0f} mm 或 "
                      f">{args.prior_tol_deg:.0f}° 的组会被剔除）")
        except Exception as _error:  # noqa: BLE001
            print(f"先验读取失败：{_error}")
    stage_node = external_node
    owns_stage_node = False
    if stage_node is None and offline_dirs is None:
        try:
            import rclpy
            if not rclpy.ok():
                rclpy.init()
            stage_node = rclpy.create_node("measure_object_stages")
            owns_stage_node = True
        except Exception:  # noqa: BLE001
            stage_node = None

    def progress(stage: str, payload: dict) -> None:
        if stage_node is not None:
            publish_stage(stage_node, stage, payload)

    overlay_path = REPO / "runtime" / "measurements" / f"{args.preset}_overlay.jpg"
    results = []
    table_heights: list[float] = []
    early_stopped = False
    early_stop_reason = ""

    def _process_one_group(directory: pathlib.Path) -> dict:
        prior = None if not table_heights else float(np.median(table_heights))
        row = cp.analyse_group(directory, bbox, cad, depth_window, base_cam,
                               table_prior=prior,
                               focus=focus, use_feature=use_feature,
                               prior_pose_base=prior_pose_base,
                               progress=progress,
                               solver=args.solver,
                               overlay_out=overlay_path,
                               cad_normals=cad_normals)
        if base_cam is not None:
            row["T_base_cam"] = [[round(float(v), 6) for v in line] for line in base_cam]
        # fast_6dof already polishes against 40k dense CAD @ 3.5 mm in C++17 Stage 2; skip redundant Open3D refine
        if (not coarse_stage) and args.refine and "pose_base" in row and row.get("source") != "fast_6dof":
            row = refine_pose_base(row, directory, cad, bbox, base_cam,
                                   depth_window=depth_window)
        if prior_pose is not None and "pose_base" in row:
            import scipy.spatial.transform as _sst
            delta_mm = float(np.linalg.norm(np.array(row["pose_base"]["translation"], dtype=float)
                                            - prior_pose[0]) * 1000.0)
            delta_deg = float(np.degrees(
                (_sst.Rotation.from_quat(row["pose_base"]["quaternion"]) * prior_pose[1].inv())
                .magnitude()))
            row["prior_delta"] = {"mm": round(delta_mm, 1), "deg": round(delta_deg, 1)}
            if (not coarse_stage) and (delta_mm > args.prior_tol_mm or delta_deg > args.prior_tol_deg):
                # 2026-12-24 修复：绝不再让远距弱粗测先验一票否决近距高置信精测解（16:01 真机事故根因），
                # 仅记录偏离告警供溯源；最终可信性由精测自身覆盖率/扶手特征/边残差决定。
                row["prior_warning"] = f"偏离弱先验 {delta_mm:.0f} mm / {delta_deg:.1f}°（已保留高置信精测解）"
                print(f"   [prior] {row['group']} 偏离弱先验 {delta_mm:.0f} mm / {delta_deg:.1f}° "
                      f"→ 仅记告警，不否决精测高置信解")
        height = cp.LAST_TABLE_HEIGHT[0]
        if height is not None:
            table_heights.append(float(height))
            row["table_height_m"] = round(float(height), 4)
        return row

    if offline_dirs is not None:
        max_n = min(len(offline_dirs), max(1, int(args.groups)))
        for directory in offline_dirs[:max_n]:
            row = _process_one_group(directory)
            results.append(row)
            if args.early_stop:
                ok_es, es_reason = row_passes_early_stop(row, args.preset, coarse_stage)
                if ok_es:
                    early_stopped = True
                    early_stop_reason = es_reason
                    print(f"[early-stop] 第 {len(results)}/{max_n} 组已达高置信门槛 ({es_reason})，跳过剩余组")
                    break
    elif args.early_stop:
        import vision_capture as vc
        shared_cap = vc._open_shared_capture(external_node=external_node)
        try:
            for g_idx in range(max(1, int(args.groups))):
                directory, cap_m = vc.capture_single_group(
                    dataset, g_idx, int(args.frames), tag="m", timeout=90.0, shared=shared_cap
                )
                if directory is None:
                    print(f"[capture] 第 {g_idx + 1}/{args.groups} 组未收到深度或内参，停止采集", file=sys.stderr)
                    break
                print(f"[capture] g{g_idx:02d}_m 有效 {(cap_m or {}).get('valid_ratio', 0)*100:.1f}% "
                      f"重复性 {(cap_m or {}).get('repeatability_mm')} mm", flush=True)
                row = _process_one_group(directory)
                results.append(row)
                ok_es, es_reason = row_passes_early_stop(row, args.preset, coarse_stage)
                if ok_es:
                    early_stopped = True
                    early_stop_reason = es_reason
                    print(f"[early-stop] 第 {len(results)}/{args.groups} 组已达高置信门槛 ({es_reason})，提前结束测量", flush=True)
                    break
                if g_idx + 1 < int(args.groups):
                    time.sleep(0.25)
        finally:
            vc._close_shared_capture(shared_cap)
        if not results:
            print("采集失败：未获得任何有效深度组", file=sys.stderr)
            return 2
        print(f"采集完成：{dataset}（实采 {len(results)}/{args.groups} 组，early_stopped={early_stopped}）")
        write_env_metadata(dataset, base_cam)
    else:
        capture = subprocess.run(
            [sys.executable, "-u", str(REPO / "scripts" / "vision_capture.py"),
             "--groups", str(args.groups), "--frames", str(args.frames), "--tag", "m",
             "--out", str(dataset)], capture_output=True, text=True, timeout=600)
        if "产物" not in (capture.stdout or ""):
            print("采集失败：\n" + (capture.stdout or "")[-800:], file=sys.stderr)
            return 2
        print(f"采集完成：{dataset}")
        write_env_metadata(dataset, base_cam)
        for directory in sorted(dataset.glob("g*")):
            if directory.is_dir():
                results.append(_process_one_group(directory))

    good = [row for row in results if "pose_base" in row]
    if not good:
        print("所有组都没出位姿", file=sys.stderr)
        return 2

    credible_rows = [row for row in good if row_is_credible(row, coarse_stage, preset=args.preset)]
    dropped = len(good) - len(credible_rows)
    min_credible = 1 if (early_stopped or coarse_stage) else 2
    if len(credible_rows) < min_credible and prior_pose is not None and args.auto_release:
        # 冷启动：先验可能已经过时（工件被大幅移动），自动退回【无先验】重跑一次
        print("带先验失败（可能是工件已被移动）→ 自动退回无先验重试", file=sys.stderr)
        retry = [sys.executable, "-u", str(pathlib.Path(__file__).resolve())]
        for flag in ("--preset", "--observe-pose", "--stage", "--groups", "--out",
                     "--depth-window", "--focus", "--object-pose"):
            if flag in sys.argv:
                idx = sys.argv.index(flag)
                retry += [flag, sys.argv[idx + 1]]
        if "--prior" in sys.argv:
            idx = sys.argv.index("--prior")
            retry = [v for i, v in enumerate(retry)]
        return subprocess.run(retry, check=False).returncode

    if len(credible_rows) < min_credible:
        reasons = sorted({row_degenerate_reason(row, preset=args.preset) for row in good
                          if not row_is_credible(row, coarse_stage, preset=args.preset)})
        summary_reason = (f"可信组只有 {len(credible_rows)} 组（需要 ≥{min_credible}）；"
                          f"其余 {dropped} 组：{'；'.join(reasons) if reasons else '退化'}")
        print(summary_reason, file=sys.stderr)
        if stage_node is not None:
            publish_stage(stage_node, "gate", {
                "verdict": "REFUSE", "coverage": 0.0, "translation_mm": 0.0,
                "rotation_deg": 0.0, "credible": len(credible_rows),
                "group_total": len(results), "reasons": [summary_reason]})
        # 即使被判不合格也把结果写出来：面板要看每组的扶手分/覆盖率，
        # 流程里的"快速探针"也要能读到这些中间量（否则只能靠退出码猜）。
        if args.out:
            pathlib.Path(args.out).parent.mkdir(parents=True, exist_ok=True)
            pathlib.Path(args.out).write_text(json.dumps({
                "stamp": stamp, "dataset": str(dataset), "stage": args.stage,
                "groups": len(results),
        "groups_max": int(args.groups),
        "early_stopped": bool(early_stopped),
        "early_stop_reason": early_stop_reason, "verdict": "REFUSE",
                "reasons": [summary_reason],
                "coverage_median": round(float(np.median(
                    [r.get("pose_fitness", 0.0) for r in good])), 4) if good else 0.0,
                "per_group": results,
            }, ensure_ascii=False, indent=2), encoding="utf-8")
        return 2

    # 组间聚类：同一批里偶尔有一组落偏（实测 −45° 时 3 组里 1 组偏 4.3 mm，
    # 另外两组只差 0.3 mm）。取"最大的紧密簇"作为本批结果，偏出的组记为离群，
    # 若早停已由某组高置信触发且簇大小打平，优先取无翻转歧义且覆盖率最高的高置信簇。
    centres_all = np.array([row["pose_base"]["centre_mm"] for row in credible_rows])
    cluster_scores = []
    for index, row in enumerate(credible_rows):
        close = np.linalg.norm(centres_all - centres_all[index], axis=1) <= args.cluster_tol_mm
        no_ambig = 0 if (row.get("symmetry_check") or {}).get("ambiguous") else 1
        fit_sc = float(row.get("pose_fitness") or 0.0)
        cluster_scores.append((int(close.sum()), no_ambig, fit_sc))
    best_cluster = int(max(range(len(cluster_scores)), key=lambda i: cluster_scores[i]))
    keep = np.linalg.norm(centres_all - centres_all[best_cluster], axis=1) <= args.cluster_tol_mm
    outliers = [row["group"] for row, kept in zip(credible_rows, keep) if not kept]
    if outliers:
        print(f"离群组（>{args.cluster_tol_mm:.0f} mm，已剔除）：{outliers}")
    credible_rows = [row for row, kept in zip(credible_rows, keep) if kept]
    if early_stopped and len(credible_rows) > 1:
        clean_rows = [r for r in credible_rows if not (r.get("symmetry_check") or {}).get("ambiguous")]
        if clean_rows:
            credible_rows = clean_rows
    need_cluster = 1 if (coarse_stage or early_stopped) else 2
    if len(credible_rows) < need_cluster:
        print(f"紧密簇不足 {need_cluster} 组，无法给出一致位姿", file=sys.stderr)
        return 2
    centres = np.array([row["pose_base"]["centre_mm"] for row in credible_rows])
    from scipy.spatial.transform import Rotation as R
    # 姿态重复性必须用【最终位姿】pose_base——D3 只更新 pose_base，
    # 用相机系的 pose（D2 结果）会把已修正的差异当成"重复性差"（实测报 1.31°，
    # 而最终位姿之间只有 0.05–0.08°）。
    rotations = [R.from_quat(row["pose_base"]["quaternion"]) for row in credible_rows]
    translation_spread = float(np.linalg.norm(centres.max(axis=0) - centres.min(axis=0)))
    rotation_spread = max(
        float(np.degrees((rotations[i].inv() * rotations[j]).magnitude()))
        for i in range(len(rotations)) for j in range(len(rotations)))
    coverage = float(np.median([row.get("pose_fitness", 0.0) for row in credible_rows]))
    ambiguous = sum(1 for row in credible_rows if row.get("symmetry_check", {}).get("ambiguous"))

    verdict = "OK"
    reasons = []
    # 2026-12-22 所有者：--groups 改为最大重试上限，首组高置信早停时只需 1 组即合格。
    need_groups = 1 if (coarse_stage or early_stopped) else args.groups
    if len(good) < need_groups:
        verdict = "REFUSE"
        reasons.append(f"只有 {len(good)}/{need_groups} 组出位姿")
    # 大视角（工件偏转 |yaw| ≥ 40°）时可见面本就有限，覆盖率门放宽到 0.90
    # （所有者 2026-11-13 同意；精度在 −45° 时反而最好：0.28 mm / 0.045°）。
    yaw_deg = None
    try:
        import yaml as _yaml
        from scipy.spatial.transform import Rotation as _R
        config = _yaml.safe_load((REPO / "config/tasks/common.yaml").read_text())
        zero = config.get("workpiece_zero_quat")
        if zero:
            reference = _R.from_quat(np.array(zero, dtype=float))
            measured = _R.from_quat(np.array(
                credible_rows[0]["pose_base"]["quaternion"], dtype=float))
            yaw_deg = float((measured * reference.inv()).as_euler("zyx", degrees=True)[0])
    except Exception:  # noqa: BLE001 - 读不到就按常规门
        yaw_deg = None
    large_view = yaw_deg is not None and abs(yaw_deg) >= 40.0
    # 粗观测（2026-12-15 所有者：全部从宽）覆盖率 ≥0.50、中心重复性 ≤40 mm、姿态重复性 ≤40°；
    # 精观测保持不变（0.90/0.95 覆盖 + 1 mm / 1° 级）。
    min_coverage = 0.50 if coarse_stage else (0.90 if large_view else MIN_COVERAGE_FLOOR)
    max_translation = 40.0 if coarse_stage else MAX_TRANSLATION_MM
    max_rotation = 40.0 if coarse_stage else MAX_ROTATION_DEG
    low_coverage = False
    if coverage < min_coverage:
        verdict = "REFUSE"
        reasons.append(f"覆盖率中位 {coverage:.3f} < {min_coverage}")
    elif not coarse_stage and not large_view and coverage < MIN_COVERAGE:
        # 0.90–0.95：放行但标记"低覆盖"，提醒下游别把它当 1 mm 级证据链最强的那一档
        low_coverage = True
        reasons.append(f"低覆盖：{coverage:.3f} < {MIN_COVERAGE}（可接受但证据偏弱）")
    if ambiguous and not coarse_stage:
        verdict = "REFUSE"
        reasons.append(f"{ambiguous} 组存在翻转歧义")
    if translation_spread > max_translation:
        verdict = "REFUSE"
        reasons.append(f"中心重复性 {translation_spread:.1f} mm > {max_translation}")
    if rotation_spread > max_rotation:
        verdict = "REFUSE"
        reasons.append(f"姿态重复性 {rotation_spread:.2f}° > {max_rotation}")

    # 成功则把这次结果存成"下次的先验"（仅限工件测量，不能让插槽覆盖工件先验）
    if verdict == "OK" and args.preset == "workpiece":
        try:
            prior_file = REPO / "runtime" / "measurements" / "workpiece_prior.json"
            prior_file.write_text(json.dumps({
                "per_group": [{"group": "prior",
                               "pose_base": credible_rows[0]["pose_base"]}],
                "stamp": stamp,
            }, ensure_ascii=False, indent=2), encoding="utf-8")
        except Exception:  # noqa: BLE001
            pass

    template_pose = aggregate_template_pose(credible_rows)
    best_row0 = credible_rows[0]

    summary = {
        "stamp": stamp,
        "dataset": str(dataset),
        "solver": args.solver,
        "placement_mode": best_row0.get("placement_mode"),
        "edge_residual_px": best_row0.get("edge_residual_px"),
        "solve_ms": best_row0.get("solve_ms"),
        "overlay_path": str(overlay_path) if overlay_path.is_file() else None,
        "groups": len(results),
        "groups_max": int(args.groups),
        "early_stopped": bool(early_stopped),
        "early_stop_reason": early_stop_reason,
        # ⚠ 这是**模板包围盒中心**在世界系的位置，不是模板原点。
        # 下游若需要 slot_origin（模板原点在顶面角点），必须用下面 pose_base_template，
        # 不要用"中心 − 模板中心"反算——两种中心定义差 28.8/47.7 mm（2026-11-26 实测）。
        "pose_base_centre_mm": [round(float(v), 1) for v in centres.mean(axis=0)],
        # 2026-11-26：**直接输出模板完整位姿**（此前只输出中心点，下游要靠
        # "中心 − 模板中心"反算 slot_origin，而模板中心的定义不确定：包围盒中心
        # 与质心差 28.8/47.7 mm，实测反算差 30–80 mm）。这里直接给 T_base_template，
        # 下游 slot_origin = 该位姿的平移，不再经过任何中心换算。
        "pose_base_template": template_pose,
        "repeatability": {"translation_mm": round(translation_spread, 2),
                          "rotation_deg": round(rotation_spread, 3)},
        "coverage_median": round(coverage, 4),
        "flip_ambiguous_groups": ambiguous,
        "degenerate_groups_dropped": dropped,
        "credible_groups": len(credible_rows),
        "few_groups_warning": len(credible_rows) < 3,
        "outlier_groups": outliers,
        "stage": args.stage,
        "workpiece_yaw_deg": None if yaw_deg is None else round(yaw_deg, 1),
        "min_coverage_used": min_coverage,
        "low_coverage": low_coverage,
        "T_base_cam": ([[round(float(v), 6) for v in line] for line in base_cam]
                       if base_cam is not None else None),
        "verdict": verdict,
        "reasons": reasons,
        "per_group": [{k: row.get(k) for k in
                       ("group", "planes", "source", "placement_mode", "solve_ms",
                        "edge_residual_px", "penetration_mm",
                        "pose_fitness", "pose_rmse_mm", "pose_base", "symmetry_check", "prior_delta")}
                      for row in results],
    }
    print(json.dumps({k: summary[k] for k in
                      ("solver", "placement_mode", "solve_ms", "edge_residual_px",
                       "pose_base_centre_mm", "repeatability", "coverage_median",
                       "low_coverage", "flip_ambiguous_groups",
                       "degenerate_groups_dropped", "verdict", "reasons")},
                     ensure_ascii=False, indent=2))
    if stage_node is not None:
        publish_stage(stage_node, "gate", {
            "verdict": verdict, "coverage": round(coverage, 3),
            "translation_mm": round(translation_spread, 2),
            "rotation_deg": round(rotation_spread, 2),
            "credible": len(credible_rows), "group_total": len(results),
            "low_coverage": low_coverage, "reasons": reasons})
    if args.out:
        out_path = pathlib.Path(args.out)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_text = json.dumps(summary, ensure_ascii=False, indent=2)
        out_path.write_text(out_text, encoding="utf-8")
        print(f"写入 {args.out}")
        # 2026-12-25：真机工件精测通过时自动留存轻量历史快照，供 MuJoCo 实拍批量回放验收收录（不再被下次覆盖丢失）
        if verdict == "OK" and args.preset == "workpiece" and args.stage == "fine":
            try:
                hist_dir = REPO / "runtime" / "measurements" / "history"
                hist_dir.mkdir(parents=True, exist_ok=True)
                hist_file = hist_dir / f"workpiece_{stamp}.json"
                compact = {
                    k: summary[k]
                    for k in (
                        "stamp", "stage", "verdict", "workpiece_yaw_deg",
                        "coverage_median", "repeatability", "pose_base_centre_mm",
                        "pose_base_template", "per_group",
                    )
                    if k in summary
                }
                if "pose_base_template" in summary and summary["pose_base_template"]:
                    compact["pose_base"] = summary["pose_base_template"]
                hist_file.write_text(json.dumps(compact, ensure_ascii=False, indent=2), encoding="utf-8")
            except Exception:  # noqa: BLE001
                pass
    if owns_stage_node and stage_node is not None:
        try:
            stage_node.destroy_node()
        except Exception:  # noqa: BLE001
            pass
    return 0 if verdict == "OK" else 2


def run_measure_in_process(
    argv: list[str],
    *,
    session=None,
    external_node=None,
) -> tuple[int, str]:
    """In-process wrapper for run_pick_and_place.py: zero Python cold-start and reuses cached CAD + ROS node."""
    import contextlib
    import io
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf), contextlib.redirect_stderr(buf):
        rc = main(argv, session=session, external_node=external_node)
    return int(rc), buf.getvalue()


if __name__ == "__main__":
    raise SystemExit(main())
