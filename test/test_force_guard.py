"""六维力接触卫士（2026-12-18）：相对基线超限即取消插入段轨迹。

为什么需要：插入是紧配合，位置控制下侧向顶到槽壁时关节力矩上升很慢，
45 N·m 的力矩看门狗要等很久；六维力对接触灵敏一个量级。
"""
from __future__ import annotations
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import execute_assembly_chunks as ex  # noqa: E402


def test_no_baseline_or_no_samples_is_silent():
    params = ex.ForceGuardParams(limit_n=25.0, limit_fz_n=15.0, hold=2)
    assert ex.force_violation([], [[0.0, 0.0, 0.0]], params) is None
    assert ex.force_violation([1.0, 2.0, 3.0], [], params) is None


def test_within_thresholds_is_silent():
    params = ex.ForceGuardParams(limit_n=25.0, limit_fz_n=15.0, hold=2)
    base = [2.0, 10.0, 100.0]
    samples = [[3.0, 11.0, 105.0], [4.0, 12.0, 110.0]]
    assert ex.force_violation(base, samples, params) is None


def test_vector_norm_breach_is_reported():
    params = ex.ForceGuardParams(limit_n=25.0, limit_fz_n=0.0, hold=2)
    base = [0.0, 0.0, 0.0]
    samples = [[30.0, 0.0, 0.0], [31.0, 0.0, 0.0]]
    reason = ex.force_violation(base, samples, params)
    assert reason and "|ΔF|" in reason


def test_fz_breach_is_reported_even_when_norm_is_small():
    params = ex.ForceGuardParams(limit_n=100.0, limit_fz_n=15.0, hold=2)
    base = [0.0, 0.0, 60.0]
    samples = [[0.0, 0.0, 78.0], [0.0, 0.0, 79.0]]      # ΔFz=18–19 N
    reason = ex.force_violation(base, samples, params)
    assert reason and "ΔFz" in reason


def test_hold_requires_consecutive_samples():
    """hold=3 时，不仅样本不足 3 个不触发，单帧/两帧尖峰混入正常帧也不得误触发。"""
    params = ex.ForceGuardParams(limit_n=10.0, limit_fz_n=0.0, hold=3)
    base = [0.0, 0.0, 0.0]
    assert ex.force_violation(base, [[50.0, 0.0, 0.0], [50.0, 0.0, 0.0]], params) is None
    # 回归锁：原实现用 for+return 把"全部超限"写成了"任一超限"，[50, 0, 0] 会误停
    assert ex.force_violation(
        base, [[50.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]], params) is None
    assert ex.force_violation(
        base, [[50.0, 0.0, 0.0], [50.0, 0.0, 0.0], [1.0, 0.0, 0.0]], params) is None
    assert ex.force_violation(
        base, [[50.0, 0.0, 0.0], [50.0, 0.0, 0.0], [50.0, 0.0, 0.0]], params) is not None


def test_zero_limits_disable_the_guard():
    params = ex.ForceGuardParams(limit_n=0.0, limit_fz_n=0.0, hold=2)
    assert ex.force_violation([0, 0, 0], [[999.0, 0, 0], [999.0, 0, 0]], params) is None
