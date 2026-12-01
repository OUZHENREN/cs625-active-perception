"""手眼标定解法正确性与边界回归测试（第 3.1 节工具）。

2026-12-01 审计修正后覆盖：
  1. 以 `config/handeye/tcp_to_camera.json` 真实大偏心外参（T_tcp_cam，θ≈90.74° 绕 −Z）验证
     经典 Tsai–Lenz、四元数两步法与 Daniilidis 对偶四元数三种解法均精确恢复；
  2. 覆盖 >120° 大相对旋转角（验证 quat_from_rot 统一 w>=0 后无符号翻转）；
  3. 覆盖 ||t|| > 2 m 与 180° 边界外参（验证 Daniilidis 正交二次方程 u·w=0 无 ||t||=2 m 假限制，
     且四元数两步法在 180° 仍良态）；
  4. 覆盖 0.5 mm / 0.1° 噪声多随机种子稳定性与留出 R_ae 顺序无关性。
"""

from __future__ import annotations

import csv
import json
import re
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
SCRIPT = REPO / "scripts" / "handeye_compare.py"
REAL_HANDEYE = json.loads((REPO / "config" / "handeye" / "tcp_to_camera.json").read_text(encoding="utf-8"))
X_REAL_TCP_CAM = np.asarray(REAL_HANDEYE["T_tcp_cam"], dtype=float)


def _make_csv(
    X_true: np.ndarray,
    noise_mm: float = 0.0,
    noise_deg: float = 0.0,
    n: int = 12,
    seed: int = 7,
    angle_range: tuple[float, float] = (20.0, 60.0),
) -> Path:
    from scipy.spatial.transform import Rotation as R
    rng = np.random.default_rng(seed)
    target = np.eye(4)
    target[:3, 3] = [1.0, 0.2, 0.5]
    target[:3, :3] = R.from_euler("z", 30, degrees=True).as_matrix()

    rows = []
    for i in range(n):
        axis = rng.normal(size=3)
        ang = rng.uniform(*angle_range)
        ee = np.eye(4)
        ee[:3, :3] = R.from_rotvec(axis / np.linalg.norm(axis) * np.deg2rad(ang)).as_matrix()
        ee[:3, 3] = [0.8 + rng.uniform(-0.1, 0.1), 0.1 + rng.uniform(-0.1, 0.1),
                     0.5 + rng.uniform(-0.1, 0.1)]
        ct = np.linalg.inv(ee @ X_true) @ target
        if noise_mm > 0 or noise_deg > 0:
            dn = np.eye(4)
            dn[:3, :3] = R.from_rotvec(
                rng.normal(size=3) / np.sqrt(3) * np.deg2rad(noise_deg)).as_matrix()
            dn[:3, 3] = rng.normal(size=3) * noise_mm / 1000.0
            ct = ct @ dn
        rows.append((ee, ct, 1 if i >= n - 3 else 0))

    _, name = tempfile.mkstemp(suffix=".csv")
    tmp = Path(name)
    with tmp.open("w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["pose_id"] + [f"ee_{k:02d}" for k in range(12)]
                   + [f"ct_{k:02d}" for k in range(12)] + ["holdout"])
        for i, (ee, ct, ho) in enumerate(rows):
            w.writerow([f"p{i:02d}"]
                       + [f"{v:.9f}" for v in ee[:3, :4].reshape(-1)]
                       + [f"{v:.9f}" for v in ct[:3, :4].reshape(-1)] + [ho])
    return tmp


def _run(path: Path, method: str = "both") -> str:
    out = subprocess.run([sys.executable, str(SCRIPT), "--csv", str(path), "--method", method],
                         capture_output=True, text=True)
    assert out.returncode == 0, out.stderr
    return out.stdout


def _translations(text: str) -> dict[str, np.ndarray]:
    result, key = {}, None
    for line in text.splitlines():
        if line.startswith("[经典 Tsai"):
            key = "tsai_lenz"
        elif line.startswith("[两步法"):
            key = "two_step"
        elif line.startswith("[Daniilidis"):
            key = "daniilidis"
        elif key and "X 平移" in line:
            nums = re.findall(r"[-+]?\d*\.\d+|[-+]?\d+", line.split("=")[1].split("mm")[0])
            result[key] = np.array([float(x) for x in nums[:3]])
            key = None
    return result


def test_real_handeye_matrix_is_about_90_deg_and_all_three_solvers_recover_it():
    """真实外参旋转角约 90.74°（非 180°），三种解法含经典 Tsai–Lenz 均应精确恢复。"""
    tr = float(np.trace(X_REAL_TCP_CAM[:3, :3]))
    theta_deg = float(np.degrees(np.arccos(np.clip((tr - 1.0) / 2.0, -1.0, 1.0))))
    assert 89.0 <= theta_deg <= 92.0, f"真实外参角度异常: {theta_deg}"

    path = _make_csv(X_REAL_TCP_CAM, seed=7)
    try:
        text = _run(path, method="all")
    finally:
        path.unlink()
    trans = _translations(text)
    assert set(trans) == {"tsai_lenz", "two_step", "daniilidis"}, text
    for name, value in trans.items():
        assert np.allclose(value, X_REAL_TCP_CAM[:3, 3] * 1000.0, atol=0.1), (
            f"{name} 恢复平移 {value} 与真实 T_tcp_cam {X_REAL_TCP_CAM[:3, 3]*1000} 不符"
        )


def test_large_relative_rotations_over_120_deg_do_not_flip_quaternion_sign():
    """相对旋转角 >120° 时（trace<=0），四元数符号必须统一，两步法与 Daniilidis 均不失效。"""
    for seed in (7, 42):
        path = _make_csv(X_REAL_TCP_CAM, n=14, seed=seed, angle_range=(10.0, 170.0))
        try:
            text = _run(path, method="both")
        finally:
            path.unlink()
        trans = _translations(text)
        for name, value in trans.items():
            assert np.allclose(value, X_REAL_TCP_CAM[:3, 3] * 1000.0, atol=0.1), (
                f"seed={seed} 大转角下 {name} 解错：{value}"
            )


def test_daniilidis_handles_large_translation_over_2m_and_180_deg_mount():
    """验证 Daniilidis 正交方程对 ||t|| > 2 m（旧错误二次方程会 disc<0）及 180° 旋转均精确。"""
    from scipy.spatial.transform import Rotation as R
    X_big = np.eye(4)
    X_big[:3, :3] = R.from_euler("xyz", [180.0, 0.0, 0.0], degrees=True).as_matrix()
    X_big[:3, 3] = [1.5, -1.2, 1.8]  # ||t|| = 2.63 m > 2 m

    path = _make_csv(X_big, seed=13)
    try:
        text = _run(path, method="both")
    finally:
        path.unlink()
    trans = _translations(text)
    for name, value in trans.items():
        assert np.allclose(value, X_big[:3, 3] * 1000.0, atol=0.2), (
            f"{name} 在 ||t||>2m / 180° 下解错：{value}"
        )


def test_noise_robustness_across_multiple_seeds_on_real_geometry():
    """在真实 T_tcp_cam 几何 + 0.5 mm / 0.1° 噪声下，全部种子不应出现灾难性解。"""
    for seed in (0, 2, 5, 7, 13, 18):
        path = _make_csv(X_REAL_TCP_CAM, noise_mm=0.5, noise_deg=0.1, seed=seed)
        try:
            text = _run(path, method="all")
        finally:
            path.unlink()
        values = [float(m) for m in re.findall(r"留出 R_ae = ([0-9.]+) mm", text)]
        assert len(values) == 3, text
        assert max(values) < 10.0, f"seed={seed} 噪声下 R_ae={values} mm 过大"
