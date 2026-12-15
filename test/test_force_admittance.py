"""分段位置型导纳控制器（效率模式力控）的离线行为测试。

不碰硬件：用"线性弹簧表面"当被控对象，验证收敛、超压回退、死区退出与行程中止。
"""
from __future__ import annotations
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import force_control_admittance as fc  # noqa: E402


def _run(k: float, p: fc.AdmittanceParams) -> dict:
    c = fc.AdmittanceController(p)
    force = 0.0
    for _ in range(p.max_cycles):
        dz, st = c.step(force)
        if st in ("DONE", "ABORT"):
            break
        force = max(0.0, force + k * dz)
    return {"state": c.state, "cycles": c.cycles, "depth": c.depth_mm, "force": force,
            "peak": max((h[1] for h in c.history), default=0.0)}


def test_converges_to_target_on_a_soft_and_a_stiff_surface():
    for k in (20.0, 97.0, 300.0):
        r = _run(k, fc.AdmittanceParams(target_n=5.0))
        assert r["state"] == "DONE", f"刚度 {k} 未收敛：{r}"
        assert abs(r["force"] - 5.0) <= 0.6, f"刚度 {k} 稳态误差过大：{r}"


def test_overshoot_is_bounded_by_one_approach_step_and_then_settles():
    """接触瞬间的峰值上限是"一步位移 × 表面刚度"（物理不可避免），
    但控制器必须随后回退并稳定到目标附近。硬面(300 N/mm)以上要盯住这一条。"""
    p = fc.AdmittanceParams(target_n=5.0, over_n=2.0, step_max_mm=0.02)
    for k in (20.0, 97.0, 300.0, 800.0):
        r = _run(k, p)
        bound = p.target_n + p.over_n + k * p.step_max_mm
        assert r["peak"] <= bound, f"刚度 {k} 峰值 {r['peak']:.2f} N 超出物理上限 {bound:.2f}"
        assert abs(r["force"] - p.target_n) <= 0.6, f"刚度 {k} 未回落到目标带：{r}"


def test_overforce_pulls_back():
    p = fc.AdmittanceParams(target_n=3.0, over_n=1.0, step_max_mm=0.02)
    c = fc.AdmittanceController(p)
    c.step(0.0)                       # IDLE → APPROACH
    c.step(1.0)                       # 接触 → REGULATE
    dz, st = c.step(9.0)              # 远超目标
    assert st == "REGULATE" and dz < 0, "超压时必须给出负位移（回退）"


def test_aborts_when_depth_budget_is_exhausted():
    p = fc.AdmittanceParams(target_n=5.0, max_depth_mm=0.05, step_max_mm=0.02,
                            max_cycles=500)
    # 表面极软：一直压也到不了目标力 → 必须靠行程上限中止，而不是无限压
    r = _run(3.0, p)
    assert r["state"] == "ABORT", f"软表面到不了目标力时必须 ABORT：{r}"
    assert r["depth"] <= p.max_depth_mm + 1e-9, f"不得越过行程预算：{r}"


def test_steps_are_clamped_to_the_per_cycle_limit():
    p = fc.AdmittanceParams(step_max_mm=0.02)
    c = fc.AdmittanceController(p)
    for _ in range(5):
        dz, _st = c.step(0.0)
        assert abs(dz) <= max(p.step_max_mm, 0.05) + 1e-12
