"""绕工件旋转枢轴（T_TCP_PIVOT）转动的位姿数学测试（2026-12-18）。

为什么这些测试存在：
  教学脚本里绕枢轴转动曾经"绕错轴 / 转错点"，一旦方向或中心反了，力矩会全部
  压到工件底部，把它 276 mm 的枢轴臂甩进 2 mm 的槽壁——轻则蹭槽、重则顶坏工件
  与夹爪。`pose_math.rotate_around_pivot` 用共轭变换
      result = matrix @ T_TCP_PIVOT @ Ry(angle) @ inv(T_TCP_PIVOT)
  保证枢轴这个物理点在世界系里不动、新 TCP 只是沿对应弧线平动。

本文件把三条几何不变式钉死（纯 numpy/scipy，不碰机器人、不联网）：
  · 转多少度，枢轴世界坐标都不动；
  · TCP 位移量 = 臂长 276.4 mm × |sin(角度)|（1.5° ≈ 7.24 mm）；
  · 0° 是恒等，±1.5° 的位移大小对称相等。
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts" / "teaching"))

import numpy as np  # noqa: E402
import pose_math as pm  # noqa: E402


def _sample_matrix() -> np.ndarray:
    """单位旋转 + 任意平移（模拟一个真实 TCP 位姿），四元数取 [0,0,0,1]。"""
    return pm.to_matrix([1.0, -0.04, 0.74], [0.0, 0.0, 0.0, 1.0])


def _pivot_world(matrix: np.ndarray) -> np.ndarray:
    """枢轴在世界系的坐标：matrix @ [TCP_TO_PIVOT_XYZ, 1]。"""
    return (matrix @ np.append(pm.TCP_TO_PIVOT_XYZ, 1.0))[:3]


def test_pivot_world_position_unchanged_after_rotation():
    """a. 转 1.5° 前后，枢轴世界坐标不变（差 < 1e-6 m）。"""
    matrix = _sample_matrix()
    before = _pivot_world(matrix)
    rotated = pm.rotate_around_pivot(matrix, 1.5, axis="y")
    after = _pivot_world(rotated)
    assert np.allclose(before, after, atol=1e-6)


def test_tcp_origin_displacement_is_276mm_times_sin():
    """b. 转 1.5° 后 TCP 位移 ≈ 276.4 mm × sin(1.5°) ≈ 7.24 mm（±0.1 mm）。"""
    matrix = _sample_matrix()
    rotated = pm.rotate_around_pivot(matrix, 1.5, axis="y")
    disp_mm = float(np.linalg.norm(rotated[:3, 3] - matrix[:3, 3]) * 1000.0)
    expected_mm = 276.4 * math.sin(math.radians(1.5))
    assert abs(disp_mm - expected_mm) <= 0.1


def test_zero_rotation_is_identity():
    """c. 转 0° → 位姿与原始完全一致（1e-9）。"""
    matrix = _sample_matrix()
    rotated = pm.rotate_around_pivot(matrix, 0.0, axis="y")
    assert np.allclose(rotated, matrix, atol=1e-9)


def test_positive_and_negative_rotation_displace_tcp_equally():
    """d. +1.5° 与 -1.5° 的 TCP 位移大小相等（±1e-6 m）。"""
    matrix = _sample_matrix()
    plus = pm.rotate_around_pivot(matrix, 1.5, axis="y")
    minus = pm.rotate_around_pivot(matrix, -1.5, axis="y")
    d_plus = float(np.linalg.norm(plus[:3, 3] - matrix[:3, 3]))
    d_minus = float(np.linalg.norm(minus[:3, 3] - matrix[:3, 3]))
    assert abs(d_plus - d_minus) <= 1e-6
