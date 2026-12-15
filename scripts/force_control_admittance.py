#!/usr/bin/env python3
"""效率模式：分段位置型导纳（力控插入）。**纯逻辑 + 可选真机执行**。

为什么是"分段位置型"：本机执行器每段要重新规划（0.02 rad/s），闭环率约 0.3 Hz，
不适合连续力控；因此每周期只走一小步（默认 ≤0.02 mm），靠力反馈逐步逼近目标力。

控制律（单轴，沿工具 −Z 下压方向）：
    e = F_target − F_meas
    dz = clamp(k_p · e, −step_max, +step_max)        # k_p 单位 mm/N
    F_meas > F_target + over_n  → 直接退 step_max（防超压）
    |e| < deadband 连续 hold_cycles 次 → DONE
    超过 max_depth_mm 或超时 → ABORT

安全：本模块只计算 dz；真机执行由 `--execute` 分支调用 plan_pose_ik + execute_assembly_chunks。
"""
from __future__ import annotations
import argparse
import math
from dataclasses import dataclass


@dataclass
class AdmittanceParams:
    target_n: float = 5.0          # 目标接触力（ΔFz，相对基线）
    k_p_mm_per_n: float = 0.004    # 比例增益：5 N 误差 → 0.02 mm
    step_max_mm: float = 0.02      # 单周期最大位移（20 µm）
    deadband_n: float = 0.3
    hold_cycles: int = 3
    over_n: float = 2.0            # 超过 target+over_n 立刻回退
    max_depth_mm: float = 3.0
    max_cycles: int = 200


class AdmittanceController:
    """状态机：IDLE → APPROACH(找接触) → REGULATE(追踪力) → DONE / ABORT。"""

    def __init__(self, p: AdmittanceParams | None = None) -> None:
        self.p = p or AdmittanceParams()
        self.state = "IDLE"
        self.depth_mm = 0.0
        self.cycles = 0
        self._hold = 0
        self.history: list[tuple[float, float, float]] = []   # (depth, F, dz)

    def step(self, f_meas: float, contact_threshold_n: float = 0.5) -> tuple[float, str]:
        """输入当前 ΔFz（相对自由空间基线），返回 (dz_mm, state)。"""
        p = self.p
        self.cycles += 1
        if self.cycles > p.max_cycles:
            self.state = "ABORT"
            return 0.0, self.state

        if self.state == "IDLE":
            self.state = "APPROACH"

        if self.state == "APPROACH":
            if f_meas >= contact_threshold_n:
                self.state = "REGULATE"
            else:
                dz = min(0.05, p.step_max_mm * 2)      # 找接触允许稍快（≤0.05 mm）
                self.depth_mm += dz
                self.history.append((self.depth_mm, f_meas, dz))
                return dz, self.state

        if self.state == "REGULATE":
            e = p.target_n - f_meas
            if f_meas > p.target_n + p.over_n:
                dz = -p.step_max_mm
                self._hold = 0
            elif abs(e) <= p.deadband_n:
                self._hold += 1
                if self._hold >= p.hold_cycles:
                    self.state = "DONE"
                    return 0.0, self.state
                dz = 0.0
            else:
                dz = max(-p.step_max_mm, min(p.step_max_mm, p.k_p_mm_per_n * e))
                self._hold = 0
            self.depth_mm = max(0.0, self.depth_mm + dz)
            if self.depth_mm > p.max_depth_mm:
                self.state = "ABORT"
                return 0.0, self.state
            self.history.append((self.depth_mm, f_meas, dz))
            return dz, self.state

        return 0.0, self.state


def simulate(k_surface_n_per_mm: float = 97.0, p: AdmittanceParams | None = None,
             noise_n: float = 0.0) -> dict:
    """SIL：把控制器接到一个线性弹簧表面，检查收敛与安全性。"""
    import random
    c = AdmittanceController(p)
    force = 0.0
    for _ in range(c.p.max_cycles):
        dz, st = c.step(force + random.uniform(-noise_n, noise_n))
        if st in ("DONE", "ABORT"):
            break
        force = max(0.0, force + k_surface_n_per_mm * dz)
    return {"state": c.state, "cycles": c.cycles, "depth_mm": c.depth_mm,
            "final_force_n": force, "peak_force_n": max((h[1] for h in c.history), default=0.0)}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--sil", action="store_true", help="离线验证（不动臂）")
    ap.add_argument("--target-n", type=float, default=5.0)
    ap.add_argument("--max-depth-mm", type=float, default=3.0)
    a = ap.parse_args()
    p = AdmittanceParams(target_n=a.target_n, max_depth_mm=a.max_depth_mm)
    if a.sil:
        for k in (97.0, 20.0, 300.0):
            r = simulate(k, p)
            print(f"表面刚度 {k:5.1f} N/mm → 状态 {r['state']:7s} 周期 {r['cycles']:3d} "
                  f"深度 {r['depth_mm']:.3f} mm 终值 {r['final_force_n']:.2f} N 峰值 {r['peak_force_n']:.2f} N")
        return 0
    print("未加 --sil：真机执行分支尚未接入（下一步接 plan_pose_ik + execute_assembly_chunks）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
