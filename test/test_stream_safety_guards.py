"""流式力控安全包络的单元测试（2026-12-18）。

为什么这些测试存在：
  2026-12-18 的事故里，力控切到 forward_position_controller 之后走的是"流式下发"
  这条新路径，它**根本不经过** `execute_assembly_chunks.py` 里的 Σ|τ|45 N·m、
  单关节 70%、关节区间这些执行器保护——一条都不生效。力控期间唯一的安全来源
  就是 `SafetyLimits` / `check_cycle` 这一层。所以这里逐条把每个触发条件钉死，
  保证以后重构安全包络时任何一条被删掉或改错都会立刻红灯。

被覆盖的四个纯函数/纯类（不需要 ROS 连接）：
  · SafetyLimits / SafetyLimits.from_config
  · check_cycle（安全 → None；否则 → 中文原因字符串）
  · canonical_positions / too_far（/joint_states 重排与单周期增量闸）
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import force_admittance_stream as fs  # noqa: E402


# 全部落在安全区间内的典型关节角（弧度）：肩 pan 0、肩 lift -1.0、肘 -1.5、腕 0..
SAFE_JOINTS = {
    "shoulder_pan_joint": 0.0,
    "shoulder_lift_joint": -1.0,
    "elbow_joint": -1.5,
    "wrist_1_joint": 0.0,
    "wrist_2_joint": 0.0,
    "wrist_3_joint": 0.0,
}


def _safe_kwargs(**overrides):
    """构造一组"默认安全"的 check_cycle 关键字参数，用例只覆盖需要触发的那一项。"""
    kwargs = dict(
        joints=dict(SAFE_JOINTS),
        efforts={name: 2.0 for name in SAFE_JOINTS},   # Σ|τ| = 12 N·m < 45，单轴远低于 70%
        force_n=5.0,
        moment_nm=1.0,
        wrench_age_ms=10.0,
        depth_mm=5.0,
        off_xy_mm=0.2,
    )
    kwargs.update(overrides)
    return kwargs


def test_all_within_limits_is_safe():
    """a. 全部正常 → check_cycle 返回 None（不误报）。"""
    assert fs.check_cycle(fs.SafetyLimits(), **_safe_kwargs()) is None


def test_stale_wrench_triggers_timeout():
    """b. 力数据龄 60 ms > 50 ms → 含"超时"。"""
    reason = fs.check_cycle(fs.SafetyLimits(), **_safe_kwargs(wrench_age_ms=60.0))
    assert reason is not None and "超时" in reason


def test_force_over_limit_triggers():
    """c. force_n=30 > 25 N → 含 "|F|"。"""
    reason = fs.check_cycle(fs.SafetyLimits(), **_safe_kwargs(force_n=30.0))
    assert reason is not None and "|F|" in reason


def test_moment_over_limit_triggers():
    """d. moment_nm=6 > 5 N·m → 含 "|M|"。"""
    reason = fs.check_cycle(fs.SafetyLimits(), **_safe_kwargs(moment_nm=6.0))
    assert reason is not None and "|M|" in reason


def test_single_joint_effort_over_70_percent():
    """e. wrist_1_joint=75 N·m > 70%×100=70 → 含 "wrist_1_joint"。

    注意：默认的 Σ|τ| 闸门会在单关节闸门之前判断，75 N·m 单独一项就已超 45 N·m，
    会先报 Σ|τ|。这里把 sum_tau_nm 抬高，专门隔离/验证"单关节 70%"这条分支。
    """
    limits = fs.SafetyLimits(sum_tau_nm=1.0e9)
    reason = fs.check_cycle(
        limits, **_safe_kwargs(efforts={"wrist_1_joint": 75.0}))
    assert reason is not None and "wrist_1_joint" in reason


def test_sum_effort_over_limit():
    """f. Σ|effort| = 46 > 45，且每轴都不超各自 70% → 含 "Σ|τ|"。"""
    efforts = {"wrist_1_joint": 23.0, "wrist_2_joint": 23.0}   # 23 < 70，合计 46
    reason = fs.check_cycle(fs.SafetyLimits(), **_safe_kwargs(efforts=efforts))
    assert reason is not None and "Σ|τ|" in reason


def test_joint_angle_out_of_safe_range():
    """g. elbow_joint=0.0 rad 超出 -2.7925..-0.7854 → 含 "elbow_joint"。"""
    reason = fs.check_cycle(
        fs.SafetyLimits(), **_safe_kwargs(joints={"elbow_joint": 0.0}))
    assert reason is not None and "elbow_joint" in reason


def test_missing_wrench_reports_data_absent():
    """h. wrench_age_ms=None → 返回"力数据缺失"。"""
    reason = fs.check_cycle(fs.SafetyLimits(), **_safe_kwargs(wrench_age_ms=None))
    assert reason == "力数据缺失"


def test_from_config_reads_overrides_and_keeps_defaults():
    """i. from_config{"sum_tau_nm":30,"joint_frac":0.5} → 覆盖两项，其余默认。"""
    limits = fs.SafetyLimits.from_config({"sum_tau_nm": 30, "joint_frac": 0.5})
    assert limits.sum_tau_nm == 30.0
    assert limits.joint_frac == 0.5
    assert limits.max_force_n == 25.0
    assert limits.max_moment_nm == 5.0
    assert limits.wrench_stale_ms == 50.0
    assert limits.max_depth_mm == 30.0
    assert limits.max_off_mm == 1.5


def test_canonical_positions_reorders_driver_order():
    """j. 驱动真实顺序 → 规范 JOINTS 顺序。"""
    names = ["elbow_joint", "shoulder_lift_joint", "shoulder_pan_joint",
             "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
    positions = [-1.53, -1.95, 0.128, -1.06, -1.55, 1.71]
    got = fs.canonical_positions(names, positions)
    assert got == [0.128, -1.95, -1.53, -1.06, -1.55, 1.71]


def test_canonical_positions_missing_joint_raises():
    """k. 缺关节 → ValueError。"""
    try:
        fs.canonical_positions(["elbow_joint"], [-1.0])
    except ValueError:
        pass
    else:
        raise AssertionError("缺关节时 canonical_positions 必须抛 ValueError")


def test_too_far_detects_large_jump():
    """l. 目标相对零位跳变巨大 → 第一项 True 且最大差值 > 1.0 rad。"""
    far, worst = fs.too_far(
        [0.0] * 6,
        [-1.53, -1.95, 0.128, -1.06, -1.55, 1.71])
    assert far is True
    assert worst > 1.0


def test_too_far_accepts_tiny_delta():
    """m. 每轴都在 0.02 rad 内 → False。"""
    far, _worst = fs.too_far(
        [0.0] * 6,
        [1e-4, -2e-4, 0.0, 0.0, 0.0, 0.0])
    assert far is False
