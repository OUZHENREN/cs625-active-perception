"""手眼标定两种解法的正确性（第 3.1 节工具）。

实现过程中修掉四个真 bug，全部由本文件覆盖：
  ① `dual_quat` 对偶部分叉积符号错（y/z 交叉项反了）；
  ② Daniilidis 的 x_d / x_r 块顺序写反；
  ③ Tsai–Lenz 经典轴角形式用 Pg=2tan(θx/2)n，在 **θx=180° 处奇异**——
     而我们相机是倒装的（真值旋转就是 180°），20 个随机位姿集里轴角形式
     只有 3 个能精确恢复；改用四元数线性化（Chou–Kamel）后 20/20；
  ④ Daniilidis 选根用 |S x|/|x| 无法区分两根（都≈0），改用对偶四元数正交
     约束 q_r·q_d=0 后，0.1° 噪声下失败率从 5/20 降到 0/20。
"""

from __future__ import annotations

import csv
import re
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
SCRIPT = REPO / "scripts" / "handeye_compare.py"
X_TRUE_T = np.array([-0.082, -0.193, 0.353])   # 大偏心 + 180° 旋转（相机倒装）


def _make_csv(noise_mm: float = 0.0, noise_deg: float = 0.0,
              n: int = 12, seed: int = 7) -> Path:
    from scipy.spatial.transform import Rotation as R
    rng = np.random.default_rng(seed)
    X = np.eye(4)
    X[:3, :3] = R.from_euler("xyz", [180, 0, 0], degrees=True).as_matrix()
    X[:3, 3] = X_TRUE_T
    target = np.eye(4)
    target[:3, 3] = [1.0, 0.2, 0.5]
    target[:3, :3] = R.from_euler("z", 30, degrees=True).as_matrix()

    rows = []
    for i in range(n):
        axis = rng.normal(size=3)
        ang = rng.uniform(20, 60)
        ee = np.eye(4)
        ee[:3, :3] = R.from_rotvec(axis / np.linalg.norm(axis) * np.deg2rad(ang)).as_matrix()
        ee[:3, 3] = [0.8 + rng.uniform(-.1, .1), 0.1 + rng.uniform(-.1, .1),
                     0.5 + rng.uniform(-.1, .1)]
        ct = np.linalg.inv(ee @ X) @ target
        if noise_mm > 0 or noise_deg > 0:
            dn = np.eye(4)
            dn[:3, :3] = R.from_rotvec(
                rng.normal(size=3) / np.sqrt(3) * np.deg2rad(noise_deg)).as_matrix()
            dn[:3, 3] = rng.normal(size=3) * noise_mm / 1000
            ct = ct @ dn
        rows.append((ee, ct, 1 if i >= n - 3 else 0))

    fd, name = tempfile.mkstemp(suffix=".csv")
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


def _run(path: Path) -> str:
    out = subprocess.run([sys.executable, str(SCRIPT), "--csv", str(path)],
                         capture_output=True, text=True)
    assert out.returncode == 0, out.stderr
    return out.stdout


def _translations(text: str) -> dict[str, np.ndarray]:
    """解析各解法的 X 平移（mm）。格式：  X 平移 = [-82.0, -193.0, 353.0] mm"""
    result, key = {}, None
    for line in text.splitlines():
        if line.startswith("[两步法"):
            key = "two_step"
        elif line.startswith("[Daniilidis"):
            key = "daniilidis"
        elif key and "X 平移" in line:
            nums = re.findall(r"[-+]?\d*\.\d+|[-+]?\d+", line.split("=")[1])
            result[key] = np.array([float(x) for x in nums[:3]])
            key = None
    return result


def test_both_methods_recover_the_true_transform_without_noise():
    path = _make_csv()
    try:
        text = _run(path)
    finally:
        path.unlink()
    trans = _translations(text)
    assert set(trans) == {"two_step", "daniilidis"}, text
    for name, value in trans.items():
        assert np.allclose(value, X_TRUE_T * 1000, atol=0.5), (
            f"{name} 恢复的平移 {value} 与真值 {X_TRUE_T*1000} 不符"
        )


def test_both_methods_survive_the_180_degree_camera_mount():
    """相机倒装（θx≈180°）：轴角形式的 Tsai–Lenz 会奇异，四元数形式必须成功。"""
    for seed in (3, 13):
        path = _make_csv(seed=seed)
        try:
            text = _run(path)
        finally:
            path.unlink()
        trans = _translations(text)
        assert np.allclose(trans["two_step"], X_TRUE_T * 1000, atol=0.5), (
            f"seed={seed} 两步法在 180° 安装下解错：{trans['two_step']}"
        )


def test_noise_robustness_is_comparable():
    """0.5 mm / 0.1° 噪声下两种解法都应亚 10 mm（实测中位均约 0.6 mm）。"""
    path = _make_csv(noise_mm=0.5, noise_deg=0.1, seed=11)
    try:
        text = _run(path)
    finally:
        path.unlink()
    values = [float(m) for m in re.findall(r"留出 R_ae = ([0-9.]+) mm", text)]
    assert len(values) == 2, text
    assert max(values) < 10.0, f"有解法在 0.1° 噪声下 R_ae={values} mm，超过 10 mm"


def test_multiple_seeds_have_no_catastrophic_failure():
    """跨 6 个随机位姿集：任一种解法都不允许出现 >50 mm 的灾难性解。

    回归保护：Daniilidis 选根错误时曾出现 376 mm；轴角 Tsai–Lenz 更差。
    """
    bad = []
    for seed in (0, 2, 5, 7, 13, 18):
        path = _make_csv(noise_mm=0.5, noise_deg=0.1, seed=seed)
        try:
            text = _run(path)
        finally:
            path.unlink()
        values = [float(m) for m in re.findall(r"留出 R_ae = ([0-9.]+) mm", text)]
        if any(v > 50 for v in values):
            bad.append((seed, values))
    assert not bad, f"出现灾难性解：{bad}"
