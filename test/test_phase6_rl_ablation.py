#!/usr/bin/env python3
"""Phase 6 unit tests: passive variable-damping RL policy bounds, rate limiter, and serialization."""

from __future__ import annotations

import pathlib
import sys

import numpy as np

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from sim_mujoco.rl_variable_damping import PassiveVariableDampingPolicy


def test_passive_variable_damping_policy_bounds_and_rate_limit(tmp_path):
    rng = np.random.default_rng(7)
    pol = PassiveVariableDampingPolicy(rng.normal(0.0, 2.0, size=PassiveVariableDampingPolicy().param_dim))
    pol.reset()
    prev = (1.0, 1.0, 1.0, 1.0, 1.0, 1.0)
    dt = 0.02
    for _ in range(100):
        obs = rng.normal(0.0, 10.0, size=22)
        a_x, a_y, a_z, a_ry, a_rx, a_rz, beta = pol(obs, dt=dt)
        for idx, (alpha, p_alpha) in enumerate(zip((a_x, a_y, a_z, a_ry, a_rx, a_rz), prev)):
            lo_i = pol.ALPHA_RX_MIN if idx == 4 else pol.ALPHA_MIN
            assert lo_i - 1e-9 <= alpha <= pol.ALPHA_MAX + 1e-9
            assert abs(alpha - p_alpha) <= pol.MAX_RATE_PER_S * dt + 1e-9
        assert pol.BETA_MIN - 1e-9 <= beta <= pol.BETA_MAX + 1e-9
        prev = (a_x, a_y, a_z, a_ry, a_rx, a_rz)

    ckpt = tmp_path / "test_policy.npz"
    pol.save(ckpt)
    pol2 = PassiveVariableDampingPolicy.load(ckpt)
    assert np.allclose(pol.weights, pol2.weights)
