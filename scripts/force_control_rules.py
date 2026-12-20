#!/usr/bin/env python3
"""力控判据的**唯一**实现（2026-12-18）。

为什么单独一个模块：之前"目标 / 通过 / 回退 / ABORT"的阈值散落在脚本里，
出现过两种真问题：
  ① 比例判据 `|F_x| ≤ 0.35·ΔF_z` 在 ΔF_z=3 N 时等于 1.05 N，而传感器
     40 min 就漂 1.5 N → 该判据永远不可能满足（误报"没对准"）；
  ② 判据只看力的大小，不看"是否真的接触"→ 悬空时 F 全为 0，被判成"已对中"（假通过）。
现在所有阈值只从 `config/tasks/common.yaml:force_control` 读；
所有判据都是**接触门控 + 相对阈值（带噪声地板）**，并且是纯函数，便于测试。

返回约定：`(verdict, reasons)`，verdict ∈ {"ok", "backoff", "abort", "wait"}。
"""
from __future__ import annotations

import math
from pathlib import Path

import yaml

CONFIG_PATH = Path(__file__).resolve().parents[1] / "config" / "tasks" / "common.yaml"

DEFAULTS = {
    "noise_floor_n": 2.0,
    "contact_n": 3.0,
    "align": {"press_n": 5.0, "ratio": 0.35, "visual_mm": 0.5,
              "travel_mm": 5.0, "reenter_lift_mm": 3.0},
    "slide": {"contact_n": 3.0, "dfz_dz_n_per_mm": 20.0, "off_mm": 1.5,
              "my_jump_nm": 1.0},
    "bottom": {"fz_n": 8.0, "dfz_dz_n_per_mm": 10.0, "consecutive": 3,
               "theta_expect_deg": 1.5, "theta_tol_deg": 0.5},
    "envelope": {"speed_mm_s": 5.0, "omega_deg_s": 0.5, "force_n": 25.0,
                 "moment_nm": 5.0, "depth_mm": 30.0, "wrench_stale_ms": 50.0},
}


def load_rules(path: Path | None = None) -> dict:
    """读 config 的 force_control 段，缺项用默认值补齐（深合并一层）。"""
    rules = {key: (dict(value) if isinstance(value, dict) else value)
             for key, value in DEFAULTS.items()}
    try:
        data = yaml.safe_load((path or CONFIG_PATH).read_text(encoding="utf-8")) or {}
        section = data.get("force_control") or {}
        for key, value in section.items():
            if isinstance(value, dict) and isinstance(rules.get(key), dict):
                rules[key].update(value)
            else:
                rules[key] = value
    except Exception:  # noqa: BLE001
        pass
    return rules


def lateral_gate(fx: float, fy: float, dfz: float, rules: dict) -> tuple[bool, str]:
    """左右对称判据：相对 ΔFz，但带噪声地板。

    Returns (通过?, 说明)。ΔFz 不足 contact_n 时**一律不通过**——这是防"假通过"的关键。
    """
    if dfz < rules["contact_n"]:
        return False, f"未确认接触（ΔFz={dfz:.1f} N < {rules['contact_n']:.1f} N）"
    ratio = rules["align"]["ratio"]
    floor = rules["noise_floor_n"]
    limit_x = max(ratio * dfz, floor)
    limit_y = max(ratio * dfz, floor)
    if abs(fx) > limit_x:
        return False, f"|Fx|={abs(fx):.1f} N > {limit_x:.1f} N"
    if abs(fy) > limit_y:
        return False, f"|Fy|={abs(fy):.1f} N > {limit_y:.1f} N"
    return True, f"左右平衡（|Fx|,|Fy| ≤ {max(limit_x, limit_y):.1f} N）"


def align_verdict(metrics: dict, rules: dict) -> tuple[str, list[str]]:
    """ALIGN：视觉残差 + 接触确认 + 左右对称 + 位移预算，四者同时成立才算 ok。

    metrics: dx_mm, dy_mm, Fx, Fy, dfz_n, moved_mm
    """
    reasons: list[str] = []
    dx = abs(float(metrics.get("dx_mm") or 0.0))
    dy = abs(float(metrics.get("dy_mm") or 0.0))
    visual_limit = rules["align"]["visual_mm"]
    if max(dx, dy) > visual_limit:
        reasons.append(f"视觉残差 {max(dx, dy):.2f} mm > {visual_limit:.1f} mm")
    ok_balance, why = lateral_gate(float(metrics.get("Fx") or 0.0),
                                   float(metrics.get("Fy") or 0.0),
                                   float(metrics.get("dfz_n") or 0.0), rules)
    if not ok_balance:
        reasons.append(why)
    moved = abs(float(metrics.get("moved_mm") or 0.0))
    budget = rules["align"]["travel_mm"]
    if moved > budget:
        reasons.append(f"X/Y 累计修正 {moved:.1f} mm 超过预算 {budget:.1f} mm")
    if not reasons:
        return "ok", [f"已对中（视觉 ≤{visual_limit:.1f} mm 且左右平衡）"]
    # 没接触且预算已用尽 → 上抬重搜；其余 → 继续找
    if (float(metrics.get("dfz_n") or 0.0) < rules["contact_n"]) and moved >= budget * 0.9:
        return "backoff", reasons + ["预算将尽仍无接触：上抬重搜"]
    if moved > budget:
        return "abort", reasons
    return "wait", reasons


def slide_verdict(metrics: dict, rules: dict) -> tuple[str, list[str]]:
    """SLIDE（边转边插）：要的是 F_z **平台化**，不是绝对力小。"""
    reasons: list[str] = []
    dfz = float(metrics.get("dfz_n") or 0.0)
    slope = float(metrics.get("dfz_dz_n_per_mm") or 0.0)
    off = max(abs(float(metrics.get("off_x_mm") or 0.0)),
              abs(float(metrics.get("off_y_mm") or 0.0)))
    if dfz < rules["slide"]["contact_n"]:
        return "wait", [f"尚未接触（ΔFz={dfz:.1f} N）"]
    if off > rules["slide"]["off_mm"]:
        return "abort", [f"槽内横向位移 {off:.2f} mm > {rules['slide']['off_mm']:.1f} mm"]
    if abs(float(metrics.get("dmy_nm") or 0.0)) > rules["slide"]["my_jump_nm"]:
        return "backoff", [f"|ΔMy|={abs(float(metrics.get('dmy_nm'))):.2f} N·m 突增，回退一步"]
    if abs(slope) > rules["slide"]["dfz_dz_n_per_mm"]:
        reasons.append(f"dFz/dz={slope:.1f} N/mm > {rules['slide']['dfz_dz_n_per_mm']:.0f} N/mm"
                       "（未平台化，疑似直插顶壁）")
        return "backoff", reasons
    return "ok", [f"F_z 平台化（dFz/dz={slope:.1f} N/mm）"]


def bottom_verdict(metrics: dict, rules: dict, streak: int) -> tuple[str, list[str]]:
    """BOTTOM：轴向力到位 + 平台化连续 N 次 + 自由转角接近 1.5°。"""
    cfg = rules["bottom"]
    dfz = float(metrics.get("dfz_n") or 0.0)
    slope = float(metrics.get("dfz_dz_n_per_mm") or 0.0)
    theta_max = float(metrics.get("theta_max_deg") or 0.0)
    reasons: list[str] = []
    if dfz < cfg["fz_n"]:
        reasons.append(f"ΔFz={dfz:.1f} N < {cfg['fz_n']:.1f} N")
    if abs(slope) > cfg["dfz_dz_n_per_mm"]:
        reasons.append(f"|dFz/dz|={abs(slope):.1f} > {cfg['dfz_dz_n_per_mm']:.0f} N/mm")
    if reasons:
        return "wait", reasons
    if streak < cfg["consecutive"]:
        return "wait", [f"平台化连续 {streak}/{cfg['consecutive']} 次"]
    delta = abs(theta_max - cfg["theta_expect_deg"])
    if delta > cfg["theta_tol_deg"]:
        return "abort", [f"自由转角 {theta_max:.2f}° 与预期 {cfg['theta_expect_deg']:.1f}° "
                         f"差 {delta:.2f}°（> {cfg['theta_tol_deg']:.1f}°）"
                         "：过紧/姿态偏 或 未插到底"]
    return "ok", [f"已到位（ΔFz={dfz:.1f} N，自由转角 {theta_max:.2f}°）"]


def tcp_box_violation(tcp_xyz, ref_xyz, box: dict, ref_quat=None) -> str | None:
    """插装参考系包络盒：TCP 相对当前实时推导的插装轴参考点 ref_xyz 的偏移是否越界。

    tcp_xyz / ref_xyz 单位米；若提供 ref_quat (xyzw)，先将偏移旋转至参考系局部坐标；
    box 的 dx/dy/up/down 单位毫米。返回 None 表示在盒内，否则返回中文原因。
    """
    try:
        delta = [float(tcp_xyz[i]) - float(ref_xyz[i]) for i in range(3)]
        if ref_quat is not None:
            import numpy as _np
            from scipy.spatial.transform import Rotation as _R
            local = _R.from_quat([float(v) for v in ref_quat]).inv().apply(_np.asarray(delta, float))
            dx, dy, dz = [float(v) * 1000.0 for v in local]
        else:
            dx, dy, dz = [v * 1000.0 for v in delta]
    except (TypeError, IndexError, ValueError):
        return "位姿缺失，无法做包络检查"
    if abs(dx) > float(box.get("dx_mm", 6.0)):
        return f"X 偏槽口参考轴 {dx:+.1f} mm 超出 ±{float(box['dx_mm']):.0f} mm"
    if abs(dy) > float(box.get("dy_mm", 6.0)):
        return f"Y 偏槽口参考轴 {dy:+.1f} mm 超出 ±{float(box['dy_mm']):.0f} mm"
    if dz > float(box.get("up_mm", 40.0)):
        return f"高于槽口参考点 {dz:+.1f} mm 超出 +{float(box['up_mm']):.0f} mm"
    if -dz > float(box.get("down_mm", 35.0)):
        return f"低于槽口参考点 {-dz:+.1f} mm 超出 -{float(box['down_mm']):.0f} mm"
    return None


def speed_limited_step(current, desired, max_speed_mm_s: float, dt: float):
    """把"想去的位置"按最大速度截断，返回 (截断后的位置, 实际速度 mm/s)。

    位置流没有控制器限速，唯一的速度来源就是这里。
    """
    import math as _m
    cur = [float(v) for v in current]
    if len(cur) != 3:
        raise ValueError("current 必须是 3 维位置（米）")
    try:
        want = [float(v) for v in desired]
    except (TypeError, ValueError):
        return cur, 0.0
    delta = [w - c for w, c in zip(want, cur)]
    length = _m.sqrt(sum(d * d for d in delta)) * 1000.0     # mm
    budget = max(0.0, float(max_speed_mm_s) * max(1e-9, float(dt)))   # mm
    if length <= budget or length <= 1e-9:
        return want, length / max(1e-9, dt)
    scale = budget / length
    return [c + d * scale for c, d in zip(cur, delta)], budget / max(1e-9, dt)


def envelope_violation(metrics: dict, rules: dict) -> str | None:
    """包络：任一越界即返回原因（供流式循环每周期调用）。

    顺序：力数据龄 → 力/力矩 → 速度 → 深度 → **槽系包络盒**。
    速度用实际速度（mm/s），深度用下压深度（mm，向下为正）。
    """
    cfg = rules["envelope"]
    if metrics.get("tcp_xyz") and metrics.get("slot_xyz"):
        reason = tcp_box_violation(metrics["tcp_xyz"], metrics["slot_xyz"],
                                   cfg.get("workspace_box") or {})
        if reason:
            return reason
    checks = [("速度", metrics.get("speed_mm_s"), cfg["speed_mm_s"], "mm/s"),
              ("角速度", metrics.get("omega_deg_s"), cfg["omega_deg_s"], "°/s"),
              ("|F|", metrics.get("force_n"), cfg["force_n"], "N"),
              ("|M|", metrics.get("moment_nm"), cfg["moment_nm"], "N·m"),
              ("深度", metrics.get("depth_mm"), cfg["depth_mm"], "mm"),
              ("力数据龄", metrics.get("wrench_age_ms"), cfg["wrench_stale_ms"], "ms")]
    for name, value, limit, unit in checks:
        if value is None:
            continue
        if abs(float(value)) > float(limit):
            return f"{name} {abs(float(value)):.1f} {unit} > {float(limit):g} {unit}"
    return None


def table(rules: dict) -> str:
    """打印一张人看的阈值表（--check 用）。"""
    lines = ["状态      目标                通过                                    回退/中止",
             "ALIGN     " + f"轻压 {rules['align']['press_n']:.0f} N".ljust(19)
             + f"视觉 ≤{rules['align']['visual_mm']:.1f} mm + ΔFz≥{rules['contact_n']:.0f} N ".ljust(40)
             + f"预算 {rules['align']['travel_mm']:.0f} mm 用尽且无接触→上抬 "
               f"{rules['align']['reenter_lift_mm']:.0f} mm；超预算→ABORT",
             "SLIDE     " + "恒力 + 绕枢轴往复".ljust(18)
             + f"ΔFz≥{rules['slide']['contact_n']:.0f} N 且 ".ljust(40)
             + f"dFz/dz≤{rules['slide']['dfz_dz_n_per_mm']:.0f} N/mm；|ΔMy|>{rules['slide']['my_jump_nm']:.1f}→回退；"
               f"横向>{rules['slide']['off_mm']:.1f} mm→ABORT",
             "BOTTOM    " + "到位".ljust(19)
             + f"ΔFz≥{rules['bottom']['fz_n']:.0f} N 且 |dFz/dz|≤{rules['bottom']['dfz_dz_n_per_mm']:.0f} N/mm "
               f"×{rules['bottom']['consecutive']}".ljust(40)
             + f"θ_max 与 {rules['bottom']['theta_expect_deg']:.1f}°±{rules['bottom']['theta_tol_deg']:.1f}° 不符→ABORT",
             f"噪声地板 {rules['noise_floor_n']:.1f} N（比例判据下限）"]
    return "\n".join(lines)


def main() -> int:
    import argparse
    parser = argparse.ArgumentParser(description="打印/校验力控阈值表")
    parser.add_argument("--check", action="store_true", help="打印阈值表并自检单调性")
    args = parser.parse_args()
    rules = load_rules()
    print(table(rules))
    problems = []
    if rules["noise_floor_n"] < 1.5:
        problems.append("noise_floor_n 低于传感器漂移 1.5 N")
    if rules["align"]["ratio"] * rules["contact_n"] > rules["noise_floor_n"]:
        problems.append("ratio*contact_n 已超噪声地板，说明地板没起作用（可接受，但请确认）")
    if rules["envelope"]["force_n"] <= rules["align"]["press_n"]:
        problems.append("包络力上限 <= 找正轻压力，控制目标会先撞保护")
    print("\n自检:", "OK" if not problems else "; ".join(problems))
    return 0 if not problems else 1


if __name__ == "__main__":
    raise SystemExit(main())
