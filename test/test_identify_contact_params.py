"""接触参数辨识（2026-12-18）。

锁住第一版踩的坑：**弹性段与平台段必须分开拟合**。第一版把平台点也算进刚度回归，
97 N/mm 被拟合成 0.61（R²=0.10）——这种错误在真机上会直接导致"该退不退"。
"""
from __future__ import annotations
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import identify_contact_params as ident  # noqa: E402


def _ramp(k=97.0, sat=12.0, steps=400, step_mm=0.005):
    depths, forces = [], []
    for i in range(steps):
        d = i * step_mm
        depths.append(d)
        forces.append(min(k * d, sat))
    return depths, forces


def test_stiffness_ignores_plateau_when_bound_given():
    depths, forces = _ramp()
    plate = ident.plateau_force(forces)
    fit = ident.fit_stiffness(depths, forces, contact_n=3.0, max_force_n=0.8 * plate)
    assert abs(fit["k_n_per_mm"] - 97.0) < 5.0
    assert fit["r2"] > 0.99


def test_without_upper_bound_the_plateau_biases_stiffness():
    """反证：不加上界时会严重低估（保留这个用例，防止有人删掉上界）。"""
    depths, forces = _ramp()
    fit = ident.fit_stiffness(depths, forces, contact_n=3.0)
    assert fit["k_n_per_mm"] < 20.0        # 被平台拉低
    assert fit["r2"] < 0.5


def test_plateau_detection_and_regime():
    depths, forces = _ramp()
    assert abs(ident.plateau_force(forces) - 12.0) < 0.5
    assert ident.regime(forces, depths) == "plateau"
    elastic_only = forces[:10]
    assert ident.regime(elastic_only, depths[:10], slope_threshold=20.0) in ("elastic", "insufficient")


def test_loading_fraction_rejects_release_leg():
    """反证：力随深度递减的记录必须被判成"不是加载腿"（真机 140152 就是这样）。"""
    depths = [0.1, 0.2, 0.3, 0.4, 0.5]
    forces_release = [34.8, 24.6, 14.6, 4.8, 4.8]
    assert ident.loading_fraction(depths, forces_release) < 0.7
    forces_load = [4.1, 15.0, 24.8, 34.4, 42.7]
    assert ident.loading_fraction(depths, forces_load) > 0.9


def test_insufficient_points_returns_none():
    fit = ident.fit_stiffness([0.0, 0.1], [0.0, 0.5], contact_n=3.0)
    assert fit["k_n_per_mm"] is None and fit["n"] == 0
