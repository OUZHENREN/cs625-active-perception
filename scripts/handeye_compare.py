#!/usr/bin/env python3
"""手眼标定：Tsai–Lenz 两步法与 Daniilidis 对偶四元数法的实现与对比（第 3.1 节）。

为什么两种都要
--------------
相机装在 TCP 后方约 0.3 m（大偏心），两种解法的病态性与收敛差别很大。
论文需要同时报告方程残差（e_R / e_T）与**留出位姿的 3D 重建误差 R_ae**，
而不是只报一种解法的结果。

数学形式
--------
眼在手（eye-in-hand）：靶标固定在基座，相机随机械臂运动。
对任意两个位姿 i, j：

    T_ee(i) · X · T_ct(i) = T_ee(j) · X · T_ct(j)

整理得 **A X = X B**：

    A = inv(T_ee(j)) · T_ee(i        ，B = T_ct(j) · inv(T_ct(i))

其中 X = T_ee_cam 为待求的手眼变换。

两种解法
--------
1. Tsai–Lenz (1989)：先由罗德里格斯参数线性求旋转，再用最小二乘求平移；
2. Daniilidis (1999)：对偶四元数同步线性求解（SVD + 二次方程定尺度）。

输入 CSV（每行一个位姿）
------------------------
    pose_id, ee_00..ee_11 (12 个数，行优先 3x4)，ct_00..ct_11 (12 个数), holdout
    其中 ee = T_base_ee（法兰在基座系），ct = T_cam_target（靶标在相机系）
    holdout 列取 1 表示只用于评价、不参与标定

用法
----
    python3 scripts/handeye_compare.py --csv poses.csv
    python3 scripts/handeye_compare.py --csv poses.csv --method two_step
输出：两种解法的 X、残差 e_R/e_T、留出位姿 R_ae（mm/deg）。
"""

from __future__ import annotations

import argparse
import csv
import math

import numpy as np

# ---------------------------------------------------------------- 基础工具
def mat_from_flat(values: list[float]) -> np.ndarray:
    """12 个数（3x4 行优先）→ 4x4 齐次矩阵。"""
    m = np.eye(4)
    m[:3, :4] = np.asarray(values, dtype=float).reshape(3, 4)
    return m


def skew(v: np.ndarray) -> np.ndarray:
    return np.array([[0.0, -v[2], v[1]],
                     [v[2], 0.0, -v[0]],
                     [-v[1], v[0], 0.0]])


def axis_angle(Rm: np.ndarray) -> tuple[np.ndarray, float]:
    """旋转矩阵 → (单位轴, 角度 rad)。角度为 0 时轴取 (0,0,0)。"""
    cos_theta = (np.trace(Rm) - 1.0) / 2.0
    cos_theta = float(np.clip(cos_theta, -1.0, 1.0))
    theta = math.acos(cos_theta)
    if theta < 1e-8:
        return np.zeros(3), 0.0
    if abs(theta - math.pi) < 1e-6:
        # 180°：从 (R + I)/2 的对角线取轴
        A = (Rm + np.eye(3)) / 2.0
        axis = np.sqrt(np.clip(np.diag(A), 0.0, None))
        k = int(np.argmax(axis))
        if axis[k] > 0:
            axis = A[:, k] / axis[k]
        return axis / np.linalg.norm(axis), theta
    axis = np.array([Rm[2, 1] - Rm[1, 2],
                     Rm[0, 2] - Rm[2, 0],
                     Rm[1, 0] - Rm[0, 1]]) / (2.0 * math.sin(theta))
    return axis / np.linalg.norm(axis), theta


def quat_from_rot(Rm: np.ndarray) -> np.ndarray:
    """旋转矩阵 → 四元数 (w, x, y, z)，数值稳定分支。"""
    t = np.trace(Rm)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        w = 0.25 * s
        x = (Rm[2, 1] - Rm[1, 2]) / s
        y = (Rm[0, 2] - Rm[2, 0]) / s
        z = (Rm[1, 0] - Rm[0, 1]) / s
    elif Rm[0, 0] > Rm[1, 1] and Rm[0, 0] > Rm[2, 2]:
        s = math.sqrt(1.0 + Rm[0, 0] - Rm[1, 1] - Rm[2, 2]) * 2
        w = (Rm[2, 1] - Rm[1, 2]) / s
        x = 0.25 * s
        y = (Rm[0, 1] + Rm[1, 0]) / s
        z = (Rm[0, 2] + Rm[2, 0]) / s
    elif Rm[1, 1] > Rm[2, 2]:
        s = math.sqrt(1.0 + Rm[1, 1] - Rm[0, 0] - Rm[2, 2]) * 2
        w = (Rm[0, 2] - Rm[2, 0]) / s
        x = (Rm[0, 1] + Rm[1, 0]) / s
        y = 0.25 * s
        z = (Rm[1, 2] + Rm[2, 1]) / s
    else:
        s = math.sqrt(1.0 + Rm[2, 2] - Rm[0, 0] - Rm[1, 1]) * 2
        w = (Rm[1, 0] - Rm[0, 1]) / s
        x = (Rm[0, 2] + Rm[2, 0]) / s
        y = (Rm[1, 2] + Rm[2, 1]) / s
        z = 0.25 * s
    q = np.array([w, x, y, z])
    return q / np.linalg.norm(q)


def rot_from_quat(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def q_mul(p: np.ndarray, q: np.ndarray) -> np.ndarray:
    """四元数乘法（标量在前）。"""
    pw, px, py, pz = p
    qw, qx, qy, qz = q
    return np.array([
        pw * qw - px * qx - py * qy - pz * qz,
        pw * qx + px * qw + py * qz - pz * qy,
        pw * qy - px * qz + py * qw + pz * qx,
        pw * qz + px * qy - py * qx + pz * qw,
    ])


def q_conj(q: np.ndarray) -> np.ndarray:
    return np.array([q[0], -q[1], -q[2], -q[3]])


def dual_quat(T: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """4x4 位姿 → 对偶四元数 (real, dual)。

    定义： q_d = 1/2 · (0, t) ⊗ q_r
    （2026-12-01 修正：原先手写叉积时 y/z 交叉项符号弄反了，
      用通用乘法后与定义逐位一致，已由 test_handeye_compare 覆盖）
    """
    qr = quat_from_rot(T[:3, :3])
    t = T[:3, 3]
    qd = 0.5 * q_mul(np.array([0.0, t[0], t[1], t[2]]), qr)
    return qr, qd


# ---------------------------------------------------------------- 构造 A/B
def build_ab(ee: list[np.ndarray], ct: list[np.ndarray]) -> tuple[list[np.ndarray], list[np.ndarray]]:
    """由位姿序列构造 A X = X B 的 (A_i, B_i)。"""
    a_list, b_list = [], []
    for i in range(len(ee)):
        for j in range(i + 1, len(ee)):
            A = np.linalg.inv(ee[j]) @ ee[i]
            B = ct[j] @ np.linalg.inv(ct[i])
            a_list.append(A)
            b_list.append(B)
    return a_list, b_list


# ---------------------------------------------------------------- 两步法
def two_step(A_list, B_list) -> np.ndarray:
    """两步法：先由四元数线性系统求旋转，再最小二乘求平移。

    为什么不用 Tsai–Lenz 经典的轴角形式
    ----------------------------------
    Tsai–Lenz (1989) 用"修正罗德里格斯参数" Pg = 2·tan(θx/2)·nx 解旋转，
    在 **θx = 180° 处奇异**（tan(90°) → ∞）。
    而我们这套系统的相机是**倒装**的：真值 X 的旋转就是 180°
    （2026-12-01 用合成数据验证：θx=180.000°，实测 20 个随机位姿集里
     轴角形式只有 3 个能精确恢复，其余完全解错）。

    因此这里采用 Tsai–Lenz 的**四元数线性化形式**（Chou & Kamel 1991、
    Park & Martin 1994 的等价做法），对 180° 良态：

        Ra·Rx = Rx·Rb   ⇔   L(qa)·qx − R(qb)·qx = 0
        ⇒  [L(qa) − R(qb)] · qx = 0

    把所有位姿对的 4×4 块叠起来做 SVD，最小奇异值对应的右奇异向量即 qx。
    平移仍按两步法的第二步： (Ra − I)·tx = Rx·tb − ta 最小二乘。
    """
    def left(q):
        w, x, y, z = q
        return np.array([[w, -x, -y, -z],
                         [x, w, -z, y],
                         [y, z, w, -x],
                         [z, -y, x, w]])

    def right(q):
        w, x, y, z = q
        return np.array([[w, -x, -y, -z],
                         [x, w, z, -y],
                         [y, -z, w, x],
                         [z, y, -x, w]])

    S = []
    for A, B in zip(A_list, B_list):
        qa = quat_from_rot(A[:3, :3])
        qb = quat_from_rot(B[:3, :3])
        S.append(left(qa) - right(qb))
    S = np.vstack(S)
    _, _, vt = np.linalg.svd(S)
    qx = vt[-1]
    if qx[0] < 0:            # 统一符号（q 与 −q 等价，取标量部分为正）
        qx = -qx
    Rx = rot_from_quat(qx)
    # 第二步：平移
    blocks, rhs = [], []
    for A, B in zip(A_list, B_list):
        blocks.append(A[:3, :3] - np.eye(3))
        rhs.append(Rx @ B[:3, 3] - A[:3, 3])
    tx, *_ = np.linalg.lstsq(np.vstack(blocks), np.concatenate(rhs), rcond=None)
    X = np.eye(4)
    X[:3, :3] = Rx
    X[:3, 3] = tx
    return X


# ---------------------------------------------------------------- Daniilidis
def daniilidis(a_list, b_list) -> np.ndarray:
    """Daniilidis 对偶四元数同步线性解：SVD 取零空间两向量后解二次方程定尺度。"""
    S = []
    for A, B in zip(a_list, b_list):
        ar, ad = dual_quat(A)
        br, bd = dual_quat(B)
        # 旋转约束： a_r ⊗ x_r − x_r ⊗ b_r = 0
        def omega_left(q):
            w, x, y, z = q
            return np.array([[w, -x, -y, -z],
                             [x, w, -z, y],
                             [y, z, w, -x],
                             [z, -y, x, w]])
        def omega_right(q):
            w, x, y, z = q
            return np.array([[w, -x, -y, -z],
                             [x, w, z, -y],
                             [y, -z, w, x],
                             [z, y, -x, w]])
        top = np.hstack([omega_left(ar) - omega_right(br), np.zeros((4, 4))])
        # 对偶约束： a_r ⊗ x_d + a_d ⊗ x_r − x_r ⊗ b_d − x_d ⊗ b_r = 0
        # x = [x_r (4); x_d (4)]
        # 实部约束只含 x_r：       [M_r, 0]
        # 对偶约束：M_r·x_d + M_d·x_r = 0 → [M_d, M_r]
        # （2026-12-01 修正：原先写成 [M_r, M_d]，块顺序反了，解出完全错误的 X）
        bottom = np.hstack([omega_left(ad) - omega_right(bd),
                            omega_left(ar) - omega_right(br)])
        S.append(top)
        S.append(bottom)
    S = np.vstack(S)
    _, _, vt = np.linalg.svd(S)
    v7, v8 = vt[-2], vt[-1]
    u1, w1 = v7[:4], v7[4:]
    u2, w2 = v8[:4], v8[4:]
    # 二次方程 a k² + b k + c = 0，k = λ1/λ2
    a = u1 @ u1 - w1 @ w1
    b = 2 * (u1 @ u2 - w1 @ w2)
    c = u2 @ u2 - w2 @ w2
    if abs(a) < 1e-12:
        root = -c / b if abs(b) > 1e-12 else 0.0
        k = root
    else:
        disc = b * b - 4 * a * c
        disc = max(disc, 0.0)
        roots = [(-b + math.sqrt(disc)) / (2 * a), (-b - math.sqrt(disc)) / (2 * a)]
        # 选根准则（2026-12-01 修正）：二次方程的两个根都在零空间里，
        # 用 |S x|/|x| 无法区分（两者都≈0），实测 20 个种子里 5 个选错、
        # 误差高达 376 mm。正确判据是**对偶四元数的正交约束**：
        # 单位对偶四元数满足 q_r·q_d = 0，只有真解满足它。
        best, k = None, roots[0]
        for cand in roots:
            cand_x = v7 + cand * v8
            nr = np.linalg.norm(cand_x[:4])
            if nr < 1e-12:
                continue
            qr_c, qd_c = cand_x[:4] / nr, cand_x[4:] / nr
            score = abs(float(qr_c @ qd_c))     # 正交约束残差，越小越真
            if best is None or score < best:
                best, k = score, cand
    x = v7 + k * v8
    xr, xd = x[:4], x[4:]
    nr = np.linalg.norm(xr)
    if nr < 1e-12:
        raise SystemExit("Daniilidis：退化解（旋转部分为零）")
    xr = xr / nr
    xd = xd / nr
    # 平移： t = 2 * x_d ⊗ conj(x_r) 的向量部分
    tq = q_mul(xd, q_conj(xr))
    X = np.eye(4)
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
        R_rel = left[:3, :3].T @ right[:3, :3]
        angle = math.degrees(math.acos(float(np.clip((np.trace(R_rel) - 1) / 2, -1, 1))))
        rot_errs.append(angle)
        trans_errs.append(float(np.linalg.norm(left[:3, 3] - right[:3, 3]) * 1000))
    return float(np.mean(rot_errs)), float(np.mean(trans_errs))


def holdout_rae(X, ee_hold, ct_hold) -> tuple[float, float]:
    """留出位姿的一致性误差 R_ae：由各位姿反算靶标在基座系的位置/姿态，看离散程度。"""
    preds = [T_ee @ X @ T_ct for T_ee, T_ct in zip(ee_hold, ct_hold)]
    if len(preds) < 2:
        return float("nan"), float("nan")
    center = np.mean([p[:3, 3] for p in preds], axis=0)
    spread_mm = float(np.mean([np.linalg.norm(p[:3, 3] - center) * 1000 for p in preds]))
    ref = preds[0][:3, :3]
    angles = []
    for p in preds[1:]:
        R_rel = ref.T @ p[:3, :3]
        angles.append(math.degrees(math.acos(float(np.clip((np.trace(R_rel) - 1) / 2, -1, 1)))))
    return spread_mm, float(np.mean(angles)) if angles else float("nan")


# ---------------------------------------------------------------- 主流程
def load_csv(path: str):
    ee_all, ct_all, holdout = [], [], []
    with open(path, encoding="utf-8-sig") as fh:
        for row in csv.DictReader(fh):
            ee_all.append(mat_from_flat([float(row[f"ee_{i:02d}"]) for i in range(12)]))
            ct_all.append(mat_from_flat([float(row[f"ct_{i:02d}"]) for i in range(12)]))
            holdout.append(str(row.get("holdout", "0")).strip() in ("1", "true", "True"))
    return ee_all, ct_all, holdout


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--csv", required=True)
    parser.add_argument("--method", choices=("two_step", "daniilidis", "both"), default="both")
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

    a_list, b_list = build_ab(ee_fit, ct_fit)
    print(f"AX=XB 约束方程 {len(a_list)} 组\n")

    methods = {"two_step": ("两步法（四元数线性化）", two_step),
               "daniilidis": ("Daniilidis 对偶四元数（同步解）", daniilidis)}
    chosen = methods if args.method == "both" else {args.method: methods[args.method]}
    results = {}
    for key, (label, fn) in chosen.items():
        X = fn(a_list, b_list)
        e_rot, e_trans = residuals(X, a_list, b_list)
        r_ae_mm, r_ae_deg = holdout_rae(X, ee_hold, ct_hold) if ee_hold else (float("nan"), float("nan"))
        results[key] = (label, X, e_rot, e_trans, r_ae_mm, r_ae_deg)
        print(f"[{label}]")
        print(f"  X 平移 = {np.round(X[:3, 3] * 1000, 2).tolist()} mm")
        print(f"  e_R = {e_rot:.4f}° ｜ e_T = {e_trans:.3f} mm")
        if ee_hold:
            print(f"  留出 R_ae = {r_ae_mm:.3f} mm / {r_ae_deg:.4f}°")
        print()

    if len(results) == 2:
        (l1, X1, *_), (l2, X2, *_) = results.values()
        delta_t = np.linalg.norm(X1[:3, 3] - X2[:3, 3]) * 1000
        R_rel = X1[:3, :3].T @ X2[:3, :3]
        delta_r = math.degrees(math.acos(float(np.clip((np.trace(R_rel) - 1) / 2, -1, 1))))
        print(f"两解法一致性：Δ平移 {delta_t:.3f} mm ｜ Δ旋转 {delta_r:.4f}°")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
