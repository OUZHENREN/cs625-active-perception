"""柔顺附着的纯数学部分（2026-12-19）。

目的：把"刚性焊接"换成"一次性散布 + 一阶滞后跟随"，让 SIL 能看到
夹持重复性（0.2–0.5 mm / 0.2°）与界面柔顺。数学必须可测，否则就是又一次"看起来对"。
"""
from __future__ import annotations
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import sim_elastic_attach as sea  # noqa: E402


def test_relative_transform_round_trip():
    tool = ([0.5, 0.1, 0.8], [0, 0, 0, 1])
    obj = ([0.5, 0.1, 0.6], [0, 0, 0, 1])
    rel_xyz, rel_quat = sea.inverse_relative(tool[0], tool[1], obj[0], obj[1])
    assert abs(rel_xyz[2] + 0.2) < 1e-9          # 工件在工具下方 200 mm
    # 反算回世界系应复原
    from scipy.spatial.transform import Rotation as R
    rot = R.from_quat(tool[1])
    back = np.array(tool[0]) + rot.apply(np.array(rel_xyz))
    assert np.allclose(back, obj[0], atol=1e-9)


def test_scatter_zero_is_identity():
    xyz, quat = sea.apply_scatter([0.01, 0.02, -0.2], [0, 0, 0, 1], 0.0, 0.0)
    assert xyz == [0.01, 0.02, -0.2]
    assert list(quat) == [0.0, 0.0, 0.0, 1.0]


def test_scatter_magnitude_is_in_requested_range():
    xs = [sea.apply_scatter([0, 0, 0], [0, 0, 0, 1], 0.3, 0.0, seed=s)[0][0] for s in range(400)]
    sigma = float(np.std(xs))
    assert 0.0002 < sigma < 0.0004, sigma      # 0.3 mm 的 σ


def test_lag_step_converges_monotonically_without_overshoot():
    target = ([0.1, 0.0, 0.0], [0, 0, 0, 1])
    current = ([0.0, 0.0, 0.0], [0, 0, 0, 1])
    values = []
    for _ in range(200):
        current = sea.lag_step(current, target, tau_s=0.015, dt=0.01)
        values.append(current[0][0])
    assert values[-1] > 0.099                   # 收敛
    assert all(b >= a - 1e-12 for a, b in zip(values, values[1:]))   # 单调无超调
    assert max(values) <= 0.1 + 1e-9
