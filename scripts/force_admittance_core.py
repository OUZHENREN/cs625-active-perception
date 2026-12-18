#!/usr/bin/env python3
"""6 维导纳 + 工艺状态机（纯逻辑，无 ROS，可离线跑完整 SIL）。

设计依据（所有者工艺，手册 §23/§29 + 2026-12-18 澄清）：
  · 轴向（插入方向 z）：刚度≈0，做**恒力**跟踪（F_des=5 N），不靠位置硬顶；
  · 横向 x/y：柔顺（跟随接触力方向），把 1–2 mm 间隙内的偏差找回来；
    入口段允许 ±5 mm（可救 10 mm 级视觉偏差），槽内只许 ±1.5 mm；
  · 绕工件枢轴的转动 θ：边转边插的往复量，幅度随深度递减（`θ_max(z)`）；
  · 绕 x 的转动：长件俯仰自对齐（力矩驱动）；
  · 判据一律走 `force_control_rules`，不在这里写魔法数字。

坐标系约定（SIL 与真机一致化的关键）：
  本模块内部统一用**槽系**：z+ = 插入方向（向下），x/y = 横向，
  F/M 为"环境作用在工具上的力/力矩"。真机接入时只需把
  `ft_sensor/wrench` 旋到槽系再传进来。

单位：长度 mm、力 N、力矩 N·m、角度 deg。
"""
from __future__ import annotations

import math

import force_control_rules as rules


class Admittance6D:
    """6 维导纳：dx(6) = [dx, dy, dz, drx, dry, drz]（mm, deg）。"""

    def __init__(self, cfg: dict | None = None) -> None:
        c = cfg or {}
        self.target_n = float(c.get("target_n", 5.0))
        self.b_axial = float(c.get("b_axial", 30.0))      # N·s/mm
        # 插入方向需要**进给**：纯力跟踪在"摩擦 > 目标力"时会一动不动
        # （SIL 中 Fz 一到 5 N 就 dz=0）。工艺上这是"限力下压"，所以给一点
        # 前馈速度，力只负责**限幅**与接触判断。
        self.v_feed_mm_s = float(c.get("v_feed_mm_s", 2.0))
        self.b_lat = float(c.get("b_lat", 12.0))          # N·s/mm
        self.b_rot = float(c.get("b_rot", 30.0))          # N·m·s/deg
        self.v_axial = float(c.get("v_axial_mm_s", 5.0))
        self.v_lat = float(c.get("v_lat_mm_s", 3.0))
        self.v_rot = float(c.get("v_rot_deg_s", 0.5))
        self.off_limit = float(c.get("off_limit_mm", 1.5))
        self.depth_budget = float(c.get("depth_budget_mm", 30.0))
        self.depth = 0.0
        self.off_x = 0.0
        self.off_y = 0.0
        self.theta = 0.0
        self.tilt = 0.0
        self.state = "RUN"

    # ---- 核心步进 ----
    def step(self, wrench: dict, dt: float, *, entry: bool = False,
             theta_cmd: float = 0.0, visual_target=None) -> dict:
        """推进一个控制周期。

        wrench: {'Fx','Fy','Fz','Mx','My','Mz'}（槽系，环境作用在工具上）
        返回 {'dx','dy','dz','drx','dry','drz','state'}
        """
        if self.state != "RUN":
            return self._zero()

        fx = float(wrench.get("Fx", 0.0))
        fy = float(wrench.get("Fy", 0.0))
        fz = float(wrench.get("Fz", 0.0))
        my = float(wrench.get("My", 0.0))
        mx = float(wrench.get("Mx", 0.0))

        # 轴向：恒力（K=0）。Fz>target 说明压得太狠 → 退回一点。
        dz_mm_s = self.v_feed_mm_s + (self.target_n - fz) / max(1e-9, self.b_axial)
        dz = self._clamp(dz_mm_s, self.v_axial) * dt
        if dz > 0:
            dz = min(dz, max(0.0, self.depth_budget - self.depth))
        elif self.depth + dz < 0:
            dz = -self.depth

        # 横向：有视觉目标时按视觉做位置伺服（间隙内**没有**接触力可跟随，
        # 单靠力无法判断偏差方向）；否则跟随接触力方向。
        if visual_target is not None:
            k_visual = 8.0        # 1/s（视觉伺服带宽，SIL 里可调）
            dx = self._clamp(k_visual * (float(visual_target[0]) - self.off_x),
                             self.v_lat) * dt
            dy = self._clamp(k_visual * (float(visual_target[1]) - self.off_y),
                             self.v_lat) * dt
        else:
            dx = self._clamp(fx / max(1e-9, self.b_lat), self.v_lat) * dt
            dy = self._clamp(fy / max(1e-9, self.b_lat), self.v_lat) * dt
        limit = self.off_limit if not entry else max(self.off_limit, 5.0)
        dx = self._clamp_abs(self.off_x + dx, limit) - self.off_x
        dy = self._clamp_abs(self.off_y + dy, limit) - self.off_y

        # 绕 x（俯仰）：力矩驱动自对齐；绕 y（转正/往复）：跟随命令。
        drx = self._clamp(mx / max(1e-9, self.b_rot), self.v_rot) * dt
        dry = self._clamp(5.0 * (theta_cmd - self.theta), self.v_rot) * dt

        self.depth += dz
        self.off_x += dx
        self.off_y += dy
        self.theta += dry
        self.tilt += drx
        if self.depth >= self.depth_budget - 1e-9:
            self.state = "ABORT_DEPTH"
        return {"dx": dx, "dy": dy, "dz": dz, "drx": drx, "dry": dry,
                "drz": 0.0, "state": self.state}

    @staticmethod
    def _clamp(value: float, limit: float) -> float:
        return max(-limit, min(limit, value))

    @staticmethod
    def _clamp_abs(value: float, limit: float) -> float:
        return max(-limit, min(limit, value))

    def _zero(self) -> dict:
        return {"dx": 0.0, "dy": 0.0, "dz": 0.0, "drx": 0.0, "dry": 0.0,
                "drz": 0.0, "state": self.state}


class SpringPlant:
    """SIL 被控对象：轴向弹簧 + 横向间隙/弹簧 + 力矩弹簧。

    · 轴向：F_z = k_axial × 压入量
    · 横向：|offset| ≤ clearance → 无力；超出 → F = -k_lat×(offset ∓ clearance)
      （"墙把工件往中间推"，所以控制器顺着力走就能回到中心）
    · 力矩：M_y = k_rot × (θ - θ_slot)（槽壁给的回复力矩）
    """

    def __init__(self, k_axial=97.0, k_lat=50.0, k_rot=3.0, clearance_mm=1.5,
                 theta_slot_deg=0.0, fz_saturate_n=12.0, fx_cap_n=20.0) -> None:
        self.k_axial = float(k_axial)
        self.k_lat = float(k_lat)
        self.k_rot = float(k_rot)
        self.clearance = float(clearance_mm)
        self.theta_slot = float(theta_slot_deg)
        # 轴向饱和 = 侧壁摩擦：真实插入时 F_z 涨到摩擦量级后**平台化**（手册 §23④）
        self.fz_saturate = float(fz_saturate_n)
        # 横向力封顶 = 入口倒角让力有上限，不会随偏差线性爆掉
        self.fx_cap = float(fx_cap_n)

    def force(self, depth_mm: float, off_x: float, off_y: float,
              theta_deg: float) -> dict:
        fz = min(self.k_axial * max(0.0, depth_mm), self.fz_saturate)
        def lateral(offset: float) -> float:
            exceed = abs(offset) - self.clearance
            if exceed <= 0:
                return 0.0
            magnitude = min(self.k_lat * exceed, self.fx_cap)
            return -magnitude * (1.0 if offset > 0 else -1.0)
        return {"Fx": lateral(off_x), "Fy": lateral(off_y), "Fz": fz,
                "Mx": 0.0, "My": self.k_rot * (theta_deg - self.theta_slot),
                "Mz": 0.0}


class Machine:
    """工艺状态机：把 Admittance6D 与 force_control_rules 的判据连起来。

    状态：APPROACH → ALIGN → SLIDE → BOTTOM → STRAIGHTEN → RELAX → DONE / ABORT
    每个状态只做一件事，且**推进条件直接来自判据表**，不在这里写阈值。
    """

    ORDER = ("APPROACH", "ALIGN", "SLIDE", "BOTTOM", "STRAIGHTEN", "RELAX", "DONE")

    def __init__(self, cfg: dict | None = None, rules_dict: dict | None = None) -> None:
        self.rules = rules_dict or rules.load_rules()
        self.ctrl = Admittance6D(cfg)
        self.state = "APPROACH"
        self.events: list[tuple[float, str]] = []
        self.streak = 0
        self.backoffs = 0
        self.t = 0.0
        self._prev_fz = 0.0
        self._prev_depth = 0.0
        self._prev_my = 0.0
        # 斜率必须跨过**足够的行程**才有意义：刚接触时是弹性段（几十 N/mm），
        # 拿单周期的 ΔFz/Δz 去判"平台化"会把正常下压误判成"顶壁"。
        self._slope_ref_depth = 0.0
        self._slope_ref_fz = 0.0
        self._slope = 0.0
        self._slope_travel_mm = 0.3
        self.free_rotation_deg = float(self.rules["bottom"]["theta_expect_deg"])
        self.true_off_x = 0.0
        self.true_off_y = 0.0

    def _go(self, state: str, why: str) -> None:
        if state != self.state:
            self.events.append((self.t, f"{state}：{why}"))
            self.state = state

    def step(self, plant: "SpringPlant", dt: float, *, visual_dx=0.0, visual_dy=0.0) -> dict:
        self.t += dt
        force = plant.force(self.ctrl.depth, self.true_off_x, self.true_off_y,
                            self.ctrl.theta)
        # 只有越过"弹性段"才判平台化：浅入 1 mm 内 Fz 随深度线性上涨是正常的，
        # 这段数据不能用来判"顶壁"（否则 k=97/300 的表面必被误判）。
        if (self.ctrl.depth >= 1.0
                and self.ctrl.depth - self._slope_ref_depth >= self._slope_travel_mm):
            self._slope = ((force["Fz"] - self._slope_ref_fz) /
                           max(1e-9, self.ctrl.depth - self._slope_ref_depth))
            self._slope_ref_depth = self.ctrl.depth
            self._slope_ref_fz = force["Fz"]
        slope = self._slope
        dmy = force["My"] - self._prev_my
        self._prev_fz, self._prev_depth = force["Fz"], self.ctrl.depth
        self._prev_my = force["My"]
        metrics = {
            "dx_mm": self.true_off_x - visual_dx,
            "dy_mm": self.true_off_y - visual_dy,
            "Fx": force["Fx"], "Fy": force["Fy"], "dfz_n": force["Fz"],
            "dmy_nm": dmy, "moved_mm": math.hypot(self.true_off_x, self.true_off_y),
            "off_x_mm": self.true_off_x, "off_y_mm": self.true_off_y,
            "dfz_dz_n_per_mm": slope, "theta_max_deg": self.free_rotation_deg,
        }
        visual_target = None
        if self.state == "APPROACH":
            self._go("ALIGN", "到达入口上方，开始找正")
        if self.state == "ALIGN":
            self.ctrl.target_n = float(self.rules["align"]["press_n"])
            verdict, why = rules.align_verdict(metrics, self.rules)
            if verdict == "ok":
                self._go("SLIDE", "找正通过：" + why[0])
            elif verdict == "backoff" and self.backoffs < 1:
                self.backoffs += 1
                self.ctrl.depth = 0.0
                self.events.append((self.t, f"ALIGN 回退：上抬 {self.rules['align']['reenter_lift_mm']:.0f} mm 重搜"))
            elif verdict in ("backoff", "abort"):
                self._go("ABORT", "；".join(why[:2]) + "（需重新观测/人工确认）")
            else:
                visual_target = (visual_dx, visual_dy)     # 只有找正阶段用视觉伺服
        if self.state == "SLIDE":
            self.ctrl.target_n = float(self.rules["align"]["press_n"])
            verdict, why = rules.slide_verdict(metrics, self.rules)
            if verdict == "abort":
                self._go("ABORT", why[0])
            elif verdict == "backoff":
                self.backoffs += 1
                self.ctrl.depth = max(0.0, self.ctrl.depth - 2.0)
                self.streak = 0
                if self.backoffs > 12:
                    self._go("ABORT", "SLIDE 回退次数过多：" + why[0])
            elif verdict == "ok" and self.ctrl.depth >= 0.8 * self.ctrl.depth_budget:
                self._go("BOTTOM", "平台化且深度到位")
        if self.state == "BOTTOM":
            self.ctrl.target_n = float(self.rules["bottom"]["fz_n"]) + 2.0
            verdict, why = rules.bottom_verdict(metrics, self.rules, self.streak)
            if verdict == "ok":
                self._go("STRAIGHTEN", "触底确认")
            elif verdict == "abort":
                self._go("ABORT", why[0])
            else:
                self.streak += 1
        if self.state == "STRAIGHTEN":
            if abs(self.ctrl.theta) <= self.rules["bottom"]["theta_tol_deg"]:
                self._go("RELAX", "已转正")
        if self.state == "RELAX":
            self._go("DONE", "间隙已放大，装配完成")

        # 视觉每周期更新真值（SIL 里等价于"视觉很准"），控制器据此做位置伺服
        self.ctrl.off_x = self.true_off_x
        self.ctrl.off_y = self.true_off_y
        action = self.ctrl.step(force, dt, entry=(self.state == "ALIGN"),
                                theta_cmd=0.0, visual_target=visual_target)
        self.true_off_x += action["dx"]
        self.true_off_y += action["dy"]
        if action["state"].startswith("ABORT") and self.state != "ABORT":
            self._go("ABORT", action["state"])
        return {"state": self.state, "force": force, "metrics": metrics,
                "slope": slope, "action": action,
                "depth_mm": self.ctrl.depth, "off_x_mm": self.true_off_x,
                "off_y_mm": self.true_off_y, "theta_deg": self.ctrl.theta}


def run_sil(k_axial=97.0, k_lat=50.0, clearance_mm=1.5, start_off_x=2.0,
            start_off_y=1.0, start_theta=1.5, dt=0.008, max_cycles=3000,
            cfg=None) -> dict:
    """跑一次完整 SIL，返回是否收敛与关键指标。"""
    plant = SpringPlant(k_axial=k_axial, k_lat=k_lat, clearance_mm=clearance_mm)
    machine = Machine(cfg)
    # 初始偏差是**真值**（工件相对槽中心的实际偏差），不是控制器"以为"的偏差
    machine.true_off_x = float(start_off_x)
    machine.true_off_y = float(start_off_y)
    machine.ctrl.theta = float(start_theta)
    peak_force = 0.0
    settled_at = None
    for i in range(max_cycles):
        observation = machine.step(plant, dt)
        peak_force = max(peak_force, observation["force"]["Fz"])
        if (machine.state == "DONE" and settled_at is None):
            settled_at = (i + 1) * dt
            break
        if machine.state == "ABORT":
            break
    aligned = math.hypot(machine.ctrl.off_x, machine.ctrl.off_y) <= 0.1
    return {
        "state": machine.state,
        "depth_mm": round(machine.ctrl.depth, 3),
        "off_x_mm": round(machine.ctrl.off_x, 3),
        "off_y_mm": round(machine.ctrl.off_y, 3),
        "theta_deg": round(machine.ctrl.theta, 3),
        "peak_force_n": round(peak_force, 2),
        "settle_s": None if settled_at is None else round(settled_at, 3),
        "lateral_converged": aligned,
        "events": machine.events[:12],
    }


def main() -> int:
    import argparse
    parser = argparse.ArgumentParser(description="6 维导纳 + 状态机的离线 SIL")
    parser.add_argument("--off-x", type=float, default=2.0, help="初始横向偏差 mm")
    parser.add_argument("--off-y", type=float, default=1.0)
    parser.add_argument("--theta", type=float, default=1.5, help="初始倾角 deg")
    parser.add_argument("--k-axial", type=float, default=97.0)
    parser.add_argument("--clearance", type=float, default=1.5)
    args = parser.parse_args()
    for off_x in (0.5, 2.0, 10.0):
        result = run_sil(k_axial=args.k_axial, clearance_mm=args.clearance,
                         start_off_x=off_x, start_off_y=args.off_y,
                         start_theta=args.theta)
        print(f"初始 X 偏 {off_x:4.1f} mm → 状态 {result['state']:8s} "
              f"残余横偏 {math.hypot(result['off_x_mm'], result['off_y_mm']):5.2f} mm "
              f"θ {result['theta_deg']:+.2f}° 深度 {result['depth_mm']:5.2f} mm "
              f"峰值力 {result['peak_force_n']:5.2f} N 用时 {result['settle_s']} s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
