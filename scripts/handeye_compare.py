#!/usr/bin/env python3
"""手眼标定：两步法（四元数线性化 / 经典 Tsai–Lenz）与 Daniilidis 对偶四元数法对比（第 3.1 节）。

背景说明（2026-12-01 审计核实）
------------------------------
核查真实标定文件 `config/handeye/tcp_to_camera.json`：
  · T_flange_cam_color_optical 平移 [+96.95, +42.21, +97.54] mm，等效旋转角 **90.74°**（绕 −Z 轴）；
  · T_tcp_cam 平移 [+142.95, +42.21, −255.46] mm（大偏心 ~0.30 m），等效旋转角同样为 **90.74°**。
  · 相机光轴与法兰 +Z 夹角仅 0.79°，并非 180° 倒装；经典 Tsai–Lenz 在 90.74° 处完全良态。
  · 两步法仍采用四元数线性化（Chou & Kamel 1991）作为通用实现（对任意角度含 180° 均无奇异），
    同时提供经典 Tsai–Lenz（1989）与 Daniilidis（1999）对偶四元数同步解供第 3.1 节直接对比。

数学形式（眼在手 eye-in-hand）
------------------------------
靶标固定在基座，相机随机械臂运动。对任意两个位姿 i, j：

    T_ee(i) · X · T_ct(i) = T_ee(j) · X · T_ct(j)

整理得 **A X = X B**：

    A = inv(T_ee(j)) · T_ee(i) ,   B = T_ct(j) · inv(T_ct(i))

其中 X = T_ee_cam（ee 为 flange 时求得 T_flange_cam；ee 为 TCP 时求得 T_tcp_cam）。

输入 CSV（每行一个位姿）
------------------------
    pose_id, ee_00..ee_11 (12 个数，行优先 3x4), ct_00..ct_11 (12 个数), holdout
    holdout 列取 1 表示仅用于留出评价、不参与标定。

用法
----
    python3 scripts/handeye_compare.py --csv poses.csv
    python3 scripts/handeye_compare.py --csv poses.csv --method all
    python3 scripts/handeye_compare.py --csv poses.csv --out-json runtime/handeye_compare.json
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import pathlib

import numpy as np


# ---------------------------------------------------------------- 基础工具
def mat_from_flat(values: list[float]) -> np.ndarray:
    """12 个数（3x4 行优先）→ 4x4 齐次矩阵。"""
    m = np.eye(4, dtype=float)
    m[:3, :4] = np.asarray(values, dtype=float).reshape(3, 4)
    return m


def skew(v: np.ndarray) -> np.ndarray:
    return np.array([[0.0, -v[2], v[1]],
                     [v[2], 0.0, -v[0]],
                     [-v[1], v[0], 0.0]], dtype=float)


def rot_angle_deg(Rm: np.ndarray) -> float:
    cos_t = float(np.clip((np.trace(Rm) - 1.0) / 2.0, -1.0, 1.0))
    return math.degrees(math.acos(cos_t))


def axis_angle(Rm: np.ndarray) -> tuple[np.ndarray, float]:
    """旋转矩阵 → (单位轴, 角度 rad)。角度为 0 时轴取 (0,0,0)。"""
    cos_theta = float(np.clip((np.trace(Rm) - 1.0) / 2.0, -1.0, 1.0))
    theta = math.acos(cos_theta)
    if theta < 1e-8:
        return np.zeros(3), 0.0
    if abs(theta - math.pi) < 1e-6:
        A = (Rm + np.eye(3)) / 2.0
        diag = np.clip(np.diag(A), 0.0, None)
        k = int(np.argmax(diag))
        axis = A[:, k] / math.sqrt(diag[k])
        return axis / np.linalg.norm(axis), theta
    axis = np.array([Rm[2, 1] - Rm[1, 2],
                     Rm[0, 2] - Rm[2, 0],
                     Rm[1, 0] - Rm[0, 1]], dtype=float) / (2.0 * math.sin(theta))
    return axis / np.linalg.norm(axis), theta


def quat_from_rot(Rm: np.ndarray) -> np.ndarray:
    """旋转矩阵 → 规范化四元数 (w, x, y, z)，强制 w >= 0 消除双覆盖符号翻转。"""
    t = float(np.trace(Rm))
    if t > 0.0:
        s = math.sqrt(t + 1.0) * 2.0
        w = 0.25 * s
        x = (Rm[2, 1] - Rm[1, 2]) / s
        y = (Rm[0, 2] - Rm[2, 0]) / s
        z = (Rm[1, 0] - Rm[0, 1]) / s
    elif Rm[0, 0] > Rm[1, 1] and Rm[0, 0] > Rm[2, 2]:
        s = math.sqrt(1.0 + Rm[0, 0] - Rm[1, 1] - Rm[2, 2]) * 2.0
        w = (Rm[2, 1] - Rm[1, 2]) / s
        x = 0.25 * s
        y = (Rm[0, 1] + Rm[1, 0]) / s
        z = (Rm[0, 2] + Rm[2, 0]) / s
    elif Rm[1, 1] > Rm[2, 2]:
        s = math.sqrt(1.0 + Rm[1, 1] - Rm[0, 0] - Rm[2, 2]) * 2.0
        w = (Rm[0, 2] - Rm[2, 0]) / s
        x = (Rm[0, 1] + Rm[1, 0]) / s
        y = 0.25 * s
        z = (Rm[1, 2] + Rm[2, 1]) / s
    else:
        s = math.sqrt(1.0 + Rm[2, 2] - Rm[0, 0] - Rm[1, 1]) * 2.0
        w = (Rm[1, 0] - Rm[0, 1]) / s
        x = (Rm[0, 2] + Rm[2, 0]) / s
        y = (Rm[1, 2] + Rm[2, 1]) / s
        z = 0.25 * s
    q = np.array([w, x, y, z], dtype=float)
    q = q / np.linalg.norm(q)
    # 关键：当 trace <= 0（相对转角 >= 120°）时，必须把 w 统一到非负半球，
    # 否则相似旋转 R_A 与 R_B 的四元数可能异号，直接破坏线性方程 L(qa)-R(qb)=0。
    if q[0] < -1e-12:
        q = -q
    elif abs(q[0]) <= 1e-12:
        for v in q[1:]:
            if abs(v) > 1e-12:
                if v < 0:
                    q = -q
                break
    return q


def rot_from_quat(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=float)


def q_mul(p: np.ndarray, q: np.ndarray) -> np.ndarray:
    pw, px, py, pz = p
    qw, qx, qy, qz = q
    return np.array([
        pw * qw - px * qx - py * qy - pz * qz,
        pw * qx + px * qw + py * qz - pz * qy,
        pw * qy - px * qz + py * qw + pz * qx,
        pw * qz + px * qy - py * qx + pz * qw,
    ], dtype=float)


def q_conj(q: np.ndarray) -> np.ndarray:
    return np.array([q[0], -q[1], -q[2], -q[3]], dtype=float)


def omega_left(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q
    return np.array([[w, -x, -y, -z],
                     [x, w, -z, y],
                     [y, z, w, -x],
                     [z, -y, x, w]], dtype=float)


def omega_right(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q
    return np.array([[w, -x, -y, -z],
                     [x, w, z, -y],
                     [y, -z, w, x],
                     [z, y, -x, w]], dtype=float)


def dual_quat(T: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """4x4 位姿 → 对偶四元数 (q_r, q_d)，q_d = 0.5 · (0, t) ⊗ q_r。"""
    qr = quat_from_rot(T[:3, :3])
    t = T[:3, 3]
    qd = 0.5 * q_mul(np.array([0.0, t[0], t[1], t[2]]), qr)
    return qr, qd


def _solve_translation(Rx: np.ndarray, a_list, b_list) -> np.ndarray:
    blocks, rhs = [], []
    for A, B in zip(a_list, b_list):
        blocks.append(A[:3, :3] - np.eye(3))
        rhs.append(Rx @ B[:3, 3] - A[:3, 3])
    tx, *_ = np.linalg.lstsq(np.vstack(blocks), np.concatenate(rhs), rcond=None)
    return tx


def _mean_rotation(rotations: list[np.ndarray]) -> np.ndarray:
    """SO(3) 弦均值旋转（SVD 投影至 det=+1 的最近正交阵）。"""
    M = np.sum(rotations, axis=0)
    U, _, Vt = np.linalg.svd(M)
    R_mean = U @ Vt
    if np.linalg.det(R_mean) < 0:
        U[:, -1] *= -1.0
        R_mean = U @ Vt
    return R_mean


# ---------------------------------------------------------------- 构造 A/B
def build_ab(
    ee: list[np.ndarray],
    ct: list[np.ndarray],
    min_angle_deg: float = 5.0,
) -> tuple[list[np.ndarray], list[np.ndarray]]:
    """由位姿序列构造 A X = X B 的 (A_k, B_k)，默认过滤转角过小（<5°）的病态对。"""
    all_a, all_b = [], []
    filt_a, filt_b = [], []
    for i in range(len(ee)):
        for j in range(i + 1, len(ee)):
            A = np.linalg.inv(ee[j]) @ ee[i]
            B = ct[j] @ np.linalg.inv(ct[i])
            all_a.append(A)
            all_b.append(B)
            ang_a = rot_angle_deg(A[:3, :3])
            ang_b = rot_angle_deg(B[:3, :3])
            if ang_a >= min_angle_deg and ang_b >= min_angle_deg and ang_a < 179.0 and ang_b < 179.0:
                filt_a.append(A)
                filt_b.append(B)
    if len(filt_a) >= 3:
        return filt_a, filt_b
    return all_a, all_b


# ---------------------------------------------------------------- 经典 Tsai-Lenz (1989)
def tsai_lenz(a_list, b_list) -> np.ndarray:
    """经典 Tsai–Lenz (1989) 两步法（修正罗德里格斯向量 P = 2 sin(θ/2) n）。

    在 θ_x 远离 180° 时（如本平台真实外参 θ_x ≈ 90.74°）良态；
    仅当待求外参 X 本身旋转角接近 180° 时出现 tan(θ_x/2) → ∞ 奇异。
    """
    rows, rhs = [], []
    for A, B in zip(a_list, b_list):
        na, ta = axis_angle(A[:3, :3])
        nb, tb = axis_angle(B[:3, :3])
        if ta < 1e-6 or tb < 1e-6:
            continue
        pa = 2.0 * math.sin(ta / 2.0) * na
        pb = 2.0 * math.sin(tb / 2.0) * nb
        rows.append(skew(pa + pb))
        rhs.append(pb - pa)
    p_prime, *_ = np.linalg.lstsq(np.vstack(rows), np.concatenate(rhs), rcond=None)
    p = 2.0 * p_prime / math.sqrt(1.0 + float(p_prime @ p_prime))
    norm2 = float(p @ p)
    Rx = (1.0 - 0.5 * norm2) * np.eye(3) + 0.5 * (
        np.outer(p, p) + math.sqrt(max(0.0, 4.0 - norm2)) * skew(p)
    )
    # 投影到 SO(3) 消除数值误差
    U, _, Vt = np.linalg.svd(Rx)
    Rx = U @ Vt
    if np.linalg.det(Rx) < 0:
        U[:, -1] *= -1.0
        Rx = U @ Vt
    X = np.eye(4, dtype=float)
    X[:3, :3] = Rx
    X[:3, 3] = _solve_translation(Rx, a_list, b_list)
    return X


# ---------------------------------------------------------------- 四元数两步法 (Chou-Kamel)
def two_step(a_list, b_list) -> np.ndarray:
    """两步法（Chou & Kamel 1991 四元数线性化求旋转 + 最小二乘求平移）。

    Ra·Rx = Rx·Rb  ⇔  [L(qa) − R(qb)] · qx = 0
    对任意外参旋转角（包括 180°）均无参数化奇异。
    """
    S = []
    for A, B in zip(a_list, b_list):
        qa = quat_from_rot(A[:3, :3])
        qb = quat_from_rot(B[:3, :3])
        S.append(omega_left(qa) - omega_right(qb))
    _, _, vt = np.linalg.svd(np.vstack(S))
    qx = vt[-1]
    if qx[0] < 0:
        qx = -qx
    Rx = rot_from_quat(qx)
    X = np.eye(4, dtype=float)
    X[:3, :3] = Rx
    X[:3, 3] = _solve_translation(Rx, a_list, b_list)
    return X


# ---------------------------------------------------------------- Daniilidis (1999)
def daniilidis(a_list, b_list) -> np.ndarray:
    """Daniilidis (1999) 对偶四元数同步线性解（IJRR 1999, Eq. 31–35）。

    对 x = λ1·v7 + λ2·v8 = (u, w)，利用单位对偶四元数两条约束：
      ① 正交约束 u·w = 0 → 二次方程 (u1·w1) s² + (u1·w2 + u2·w1) s + (u2·w2) = 0（s = λ1/λ2）
      ② 单位实部 ||u||² = 1 → 在候选根中选取 ||u||²/(s²+1) 最大者（排除纯对偶退化根 (0, q_r)）。
    """
    S = []
    for A, B in zip(a_list, b_list):
        ar, ad = dual_quat(A)
        br, bd = dual_quat(B)
        Mr = omega_left(ar) - omega_right(br)
        Md = omega_left(ad) - omega_right(bd)
        top = np.hstack([Mr, np.zeros((4, 4))])
        bottom = np.hstack([Md, Mr])
        S.append(top)
        S.append(bottom)
    _, _, vt = np.linalg.svd(np.vstack(S))
    v7, v8 = vt[-2], vt[-1]
    u1, w1 = v7[:4], v7[4:]
    u2, w2 = v8[:4], v8[4:]

    # 正交约束 (λ1 u1 + λ2 u2) · (λ1 w1 + λ2 w2) = 0
    a = float(u1 @ w1)
    b = float(u1 @ w2 + u2 @ w1)
    c = float(u2 @ w2)

    candidates: list[tuple[float, float]] = []  # (lam1, lam2)
    if abs(a) < 1e-12:
        # λ2 = 0 → x = v7 是一根；若 b != 0，s = -c/b 是另一根
        candidates.append((1.0, 0.0))
        if abs(b) > 1e-12:
            candidates.append((-c / b, 1.0))
        else:
            candidates.append((0.0, 1.0))
    else:
        disc = max(0.0, b * b - 4.0 * a * c)
        sq = math.sqrt(disc)
        candidates.append(((-b + sq) / (2.0 * a), 1.0))
        candidates.append(((-b - sq) / (2.0 * a), 1.0))

    best_x = None
    best_score = -1.0
    for lam1, lam2 in candidates:
        x_cand = lam1 * v7 + lam2 * v8
        norm_sq = float(x_cand @ x_cand)
        if norm_sq < 1e-18:
            continue
        score = float(x_cand[:4] @ x_cand[:4]) / norm_sq
        if score > best_score:
            best_score = score
            best_x = x_cand

    if best_x is None:
        raise SystemExit("Daniilidis：无有效候选解")
    xr, xd = best_x[:4], best_x[4:]
    nr = float(np.linalg.norm(xr))
    if nr < 1e-12:
        raise SystemExit("Daniilidis：退化解（旋转部分为零）")
    xr = xr / nr
    xd = xd / nr
    if xr[0] < 0:
        xr, xd = -xr, -xd
    tq = q_mul(xd, q_conj(xr))
    X = np.eye(4, dtype=float)
    X[:3, :3] = rot_from_quat(xr)
    X[:3, 3] = 2.0 * tq[1:4]
    return X


# ---------------------------------------------------------------- 评价
def residuals(X, a_list, b_list) -> tuple[float, float]:
    """方程残差：AX 与 XB 的旋转差(°) 与平移差(mm)，取均值。"""
    rot_errs, trans_errs = [], []
    for A, B in zip(a_list, b_list):
        left = A @ X
        right = X @ B
        rot_errs.append(rot_angle_deg(left[:3, :3].T @ right[:3, :3]))
        trans_errs.append(float(np.linalg.norm(left[:3, 3] - right[:3, 3]) * 1000.0))
    return float(np.mean(rot_errs)), float(np.mean(trans_errs))


def holdout_rae(X, ee_hold, ct_hold) -> tuple[float, float]:
    """留出位姿的多视角重建一致性误差 R_ae（均值，mm / °）：

    以全部留出位姿反算靶标在基座系的均值位置与 SO(3) 弦均值旋转为基准，
    避免以第 0 帧为参考导致的顺序依赖。
    """
    preds = [T_ee @ X @ T_ct for T_ee, T_ct in zip(ee_hold, ct_hold)]
    if len(preds) < 2:
        return float("nan"), float("nan")
    center = np.mean([p[:3, 3] for p in preds], axis=0)
    spread_mm = float(np.mean([np.linalg.norm(p[:3, 3] - center) * 1000.0 for p in preds]))
    R_mean = _mean_rotation([p[:3, :3] for p in preds])
    angles = [rot_angle_deg(R_mean.T @ p[:3, :3]) for p in preds]
    return spread_mm, float(np.mean(angles))


# ---------------------------------------------------------------- 主流程
def load_csv(path: str):
    ee_all, ct_all, holdout = [], [], []
    with open(path, encoding="utf-8-sig") as fh:
        for row in csv.DictReader(fh):
            ee_all.append(mat_from_flat([float(row[f"ee_{i:02d}"]) for i in range(12)]))
            ct_all.append(mat_from_flat([float(row[f"ct_{i:02d}"]) for i in range(12)]))
            holdout.append(str(row.get("holdout", "0")).strip().lower() in ("1", "true", "yes"))
    return ee_all, ct_all, holdout


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--csv", required=True)
    parser.add_argument("--method", choices=("tsai_lenz", "two_step", "daniilidis", "both", "all"),
                        default="both")
    parser.add_argument("--min-angle-deg", type=float, default=5.0,
                        help="构造 A/B 时过滤小于该转角的位姿对（默认 5.0°）")
    parser.add_argument("--out-json", type=pathlib.Path, default=None,
                        help="可选：将求解结果与残差导出为 JSON")
    args = parser.parse_args()

    ee_all, ct_all, holdout = load_csv(args.csv)
    ee_fit = [x for x, h in zip(ee_all, holdout) if not h]
    ct_fit = [x for x, h in zip(ct_all, holdout) if not h]
    ee_hold = [x for x, h in zip(ee_all, holdout) if h]
    ct_hold = [x for x, h in zip(ct_all, holdout) if h]
    print(f"标定位姿 {len(ee_fit)} 个｜留出位姿 {len(ee_hold)} 个")
    if len(ee_fit) < 3:
        print("标定位姿过少（<3），无法求解")
        return 1

    a_list, b_list = build_ab(ee_fit, ct_fit, min_angle_deg=args.min_angle_deg)
    print(f"AX=XB 约束方程 {len(a_list)} 组\n")

    all_methods = {
        "tsai_lenz": ("经典 Tsai–Lenz（修正罗德里格斯）", tsai_lenz),
        "two_step": ("两步法（四元数线性化）", two_step),
        "daniilidis": ("Daniilidis 对偶四元数（同步解）", daniilidis),
    }
    if args.method == "both":
        chosen = {k: all_methods[k] for k in ("two_step", "daniilidis")}
    elif args.method == "all":
        chosen = all_methods
    else:
        chosen = {args.method: all_methods[args.method]}

    results = {}
    export: dict = {"n_fit": len(ee_fit), "n_holdout": len(ee_hold),
                    "n_pairs": len(a_list), "methods": {}}
    for key, (label, fn) in chosen.items():
        X = fn(a_list, b_list)
        e_rot, e_trans = residuals(X, a_list, b_list)
        r_ae_mm, r_ae_deg = holdout_rae(X, ee_hold, ct_hold) if ee_hold else (float("nan"), float("nan"))
        ax, ang = axis_angle(X[:3, :3])
        results[key] = (label, X, e_rot, e_trans, r_ae_mm, r_ae_deg)
        export["methods"][key] = {
            "label": label,
            "X": X.tolist(),
            "rot_angle_deg": math.degrees(ang),
            "rot_axis": ax.tolist(),
            "e_R_deg": e_rot,
            "e_T_mm": e_trans,
            "R_ae_mm": None if math.isnan(r_ae_mm) else r_ae_mm,
            "R_ae_deg": None if math.isnan(r_ae_deg) else r_ae_deg,
        }
        print(f"[{label}]")
        print(f"  X 平移 = {np.round(X[:3, 3] * 1000, 2).tolist()} mm ｜ "
              f"等效旋转 = {math.degrees(ang):.2f}° 轴 {np.round(ax, 3).tolist()}")
        print(f"  e_R = {e_rot:.4f}° ｜ e_T = {e_trans:.3f} mm")
        if ee_hold:
            print(f"  留出 R_ae = {r_ae_mm:.3f} mm / {r_ae_deg:.4f}°")
        print()

    keys = list(results.keys())
    if len(keys) >= 2:
        for idx in range(len(keys)):
            for jdx in range(idx + 1, len(keys)):
                k1, k2 = keys[idx], keys[jdx]
                X1, X2 = results[k1][1], results[k2][1]
                delta_t = float(np.linalg.norm(X1[:3, 3] - X2[:3, 3]) * 1000.0)
                delta_r = rot_angle_deg(X1[:3, :3].T @ X2[:3, :3])
                print(f"解法一致性（{k1} vs {k2}）：Δ平移 {delta_t:.3f} mm ｜ Δ旋转 {delta_r:.4f}°")

    if args.out_json is not None:
        args.out_json.parent.mkdir(parents=True, exist_ok=True)
        args.out_json.write_text(json.dumps(export, indent=2, ensure_ascii=False), encoding="utf-8")
        print(f"已导出：{args.out_json}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
