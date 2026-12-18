"""6 维导纳 + 工艺状态机的 SIL（2026-12-18）。

锁住四件事：
① 视觉给得准（≤5 mm）时能收敛并走完 找正→边转边插→触底→转正→完成；
② **偏 10 mm 必须拒绝**（视觉残差超预算 → 报"需重新观测"），不许假装能救；
③ 单周期位移不超过速度上限（位置流没有控制器限速，全靠这条）；
④ 深度超预算必须中止。
"""
from __future__ import annotations
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import force_admittance_core as core  # noqa: E402


@pytest.mark.parametrize("k_axial", [20.0, 97.0, 300.0])
@pytest.mark.parametrize("off_x", [0.3, 2.0, 4.0])
def test_sil_reaches_done_within_clearance(k_axial, off_x):
    result = core.run_sil(k_axial=k_axial, start_off_x=off_x, start_off_y=0.5,
                          start_theta=1.5, max_cycles=8000)
    assert result["state"] == "DONE", result
    residual = (result["off_x_mm"] ** 2 + result["off_y_mm"] ** 2) ** 0.5
    assert residual <= 0.6                      # 受 0.5 mm 视觉门限制，远小于 1–2 mm 间隙
    assert abs(result["theta_deg"]) <= 0.5      # 已转正
    assert result["peak_force_n"] <= 25.0       # 不越包络
    assert result["settle_s"] is not None


@pytest.mark.parametrize("off_x", [10.0, 20.0])
def test_sil_aborts_beyond_visual_budget(off_x):
    result = core.run_sil(start_off_x=off_x, start_off_y=0.5, start_theta=1.5,
                          max_cycles=4000)
    assert result["state"] == "ABORT"
    joined = " ".join(text for _, text in result["events"])
    assert "需重新观测" in joined or "回退" in joined


def test_force_term_alone_holds_the_target_without_feed():
    """关掉进给，只剩力项：应稳定在 5 N（说明力项本身是对的）。

    真机/整段 SIL 里必须开进给——摩擦大于目标力时纯力跟踪会一动不动，
    这一点是 2026-12-18 SIL 里发现的（见 worklog）。
    """
    plant = core.SpringPlant(k_axial=97.0)
    ctrl = core.Admittance6D({"v_feed_mm_s": 0.0})
    for _ in range(600):
        ctrl.step(plant.force(ctrl.depth, 0.0, 0.0, 0.0), 0.008)
    force = plant.force(ctrl.depth, 0.0, 0.0, 0.0)
    assert abs(force["Fz"] - ctrl.target_n) <= 0.5


def test_with_feed_force_stays_bounded_by_plant_saturation():
    plant = core.SpringPlant(k_axial=97.0, fz_saturate_n=12.0)
    ctrl = core.Admittance6D()
    for _ in range(2000):
        ctrl.step(plant.force(ctrl.depth, 0.0, 0.0, 0.0), 0.008)
    force = plant.force(ctrl.depth, 0.0, 0.0, 0.0)
    assert force["Fz"] <= 12.0 + 1e-6      # 平台化，不会随深度无限涨


def test_single_cycle_step_respects_speed_caps():
    ctrl = core.Admittance6D()
    wrench = {"Fx": 50.0, "Fy": -50.0, "Fz": 0.0, "Mx": 0.0, "My": 0.0, "Mz": 0.0}
    action = ctrl.step(wrench, 0.008)
    assert abs(action["dx"]) <= ctrl.v_lat * 0.008 + 1e-9
    assert abs(action["dy"]) <= ctrl.v_lat * 0.008 + 1e-9
    assert abs(action["dz"]) <= ctrl.v_axial * 0.008 + 1e-9


def test_depth_budget_aborts():
    ctrl = core.Admittance6D({"depth_budget_mm": 0.5})
    wrench = {"Fx": 0, "Fy": 0, "Fz": 0.0, "Mx": 0, "My": 0, "Mz": 0}
    for _ in range(200):
        action = ctrl.step(wrench, 0.008)
        if action["state"] != "RUN":
            break
    assert action["state"] == "ABORT_DEPTH"
