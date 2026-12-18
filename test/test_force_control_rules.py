"""力控判据的唯一实现（2026-12-18）。

这些测试守的是两个**真实发生过**的错误：
  ① 比例判据 0.35·ΔFz 在 ΔFz=3 N 时 = 1.05 N，低于传感器 1.5 N 漂移 → 永远误报；
  ② 只看力大小不看接触 → 悬空时 F=0 被判"已对中"（假通过）。
"""
from __future__ import annotations
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import force_control_rules as rules_mod  # noqa: E402

RULES = rules_mod.load_rules()


def test_load_rules_from_config_has_all_sections():
    for key in ("noise_floor_n", "contact_n", "align", "slide", "bottom", "envelope"):
        assert key in RULES
    assert RULES["align"]["ratio"] == 0.35
    assert RULES["bottom"]["theta_expect_deg"] == 1.5


def test_no_contact_never_passes_even_with_zero_forces():
    """悬空：Fx=Fy=0 但 ΔFz=0 → 必须判"未确认接触"，不能 ok。"""
    verdict, reasons = rules_mod.align_verdict(
        {"dx_mm": 0.0, "dy_mm": 0.0, "Fx": 0.0, "Fy": 0.0, "dfz_n": 0.0, "moved_mm": 0.0}, RULES)
    assert verdict != "ok"
    assert any("未确认接触" in r for r in reasons)


def test_lateral_threshold_uses_noise_floor_at_low_contact_force():
    """ΔFz=3 N 时比例阈值只有 1.05 N，但地板 2 N 必须生效：2.5 N 应判不通过。"""
    ok, why = rules_mod.lateral_gate(2.5, 0.0, 3.0, RULES)
    assert ok is False and "2.0" in why


def test_lateral_gate_passes_when_balanced_and_contacted():
    ok, why = rules_mod.lateral_gate(0.5, -0.4, 6.0, RULES)
    assert ok is True


def test_align_ok_requires_all_four_components():
    good = {"dx_mm": 0.2, "dy_mm": -0.3, "Fx": 0.5, "Fy": 0.4, "dfz_n": 6.0, "moved_mm": 1.0}
    assert rules_mod.align_verdict(good, RULES)[0] == "ok"
    bad_visual = dict(good, dx_mm=1.2)
    assert rules_mod.align_verdict(bad_visual, RULES)[0] != "ok"
    over_budget = dict(good, moved_mm=6.0, dfz_n=0.5)
    assert rules_mod.align_verdict(over_budget, RULES)[0] in ("backoff", "abort")


def test_slide_aborts_when_inside_slot_offset_exceeds():
    verdict, reasons = rules_mod.slide_verdict(
        {"dfz_n": 6.0, "dfz_dz_n_per_mm": 5.0, "off_x_mm": 2.0, "off_y_mm": 0.1}, RULES)
    assert verdict == "abort" and any("横向位移" in r for r in reasons)


def test_slide_backs_off_on_my_jump_or_non_plateau():
    jump = {"dfz_n": 6.0, "dfz_dz_n_per_mm": 5.0, "off_x_mm": 0.2, "off_y_mm": 0.2, "dmy_nm": 1.5}
    assert rules_mod.slide_verdict(jump, RULES)[0] == "backoff"
    steep = {"dfz_n": 6.0, "dfz_dz_n_per_mm": 35.0, "off_x_mm": 0.2, "off_y_mm": 0.2}
    verdict, reasons = rules_mod.slide_verdict(steep, RULES)
    assert verdict == "backoff" and any("平台化" in r for r in reasons)


def test_bottom_needs_streak_then_checks_theta():
    m = {"dfz_n": 9.0, "dfz_dz_n_per_mm": 3.0, "theta_max_deg": 1.45}
    assert rules_mod.bottom_verdict(m, RULES, streak=1)[0] == "wait"
    assert rules_mod.bottom_verdict(m, RULES, streak=3)[0] == "ok"
    tight = dict(m, theta_max_deg=0.2)
    verdict, reasons = rules_mod.bottom_verdict(tight, RULES, streak=3)
    assert verdict == "abort" and any("过紧" in r for r in reasons)


def test_envelope_violation_reports_first_breach():
    assert rules_mod.envelope_violation({"speed_mm_s": 6.0}, RULES) is not None
    assert rules_mod.envelope_violation({"force_n": 26.0}, RULES) is not None
    assert rules_mod.envelope_violation({"speed_mm_s": 1.0, "force_n": 3.0}, RULES) is None
    assert rules_mod.envelope_violation({}, RULES) is None


def test_tcp_box_accepts_inside_and_rejects_outside():
    box = RULES["envelope"]["workspace_box"]
    slot = [1.107, -0.044, 0.298]
    assert rules_mod.tcp_box_violation([1.109, -0.045, 0.300], slot, box) is None
    assert "X 偏槽口" in rules_mod.tcp_box_violation([1.120, -0.044, 0.298], slot, box)
    assert "Y 偏槽口" in rules_mod.tcp_box_violation([1.107, -0.060, 0.298], slot, box)
    assert "高于槽口" in rules_mod.tcp_box_violation([1.107, -0.044, 0.360], slot, box)
    assert "低于槽口" in rules_mod.tcp_box_violation([1.107, -0.044, 0.240], slot, box)


def test_tcp_box_never_passes_without_pose():
    assert rules_mod.tcp_box_violation(None, [0, 0, 0], {}) is not None


def test_envelope_violation_checks_box_before_other_limits():
    rules = rules_mod.load_rules()
    reason = rules_mod.envelope_violation(
        {"tcp_xyz": [1.20, -0.044, 0.298], "slot_xyz": [1.107, -0.044, 0.298],
         "speed_mm_s": 0.1, "force_n": 1.0}, rules)
    assert reason is not None and "偏槽口" in reason


def test_speed_limited_step_caps_and_reports_speed():
    target, speed = rules_mod.speed_limited_step([0.0, 0.0, 0.0], [0.010, 0.0, 0.0], 5.0, 0.008)
    assert abs(target[0] - 0.00004) < 1e-9          # 5 mm/s × 8 ms = 40 µm
    assert abs(speed - 5.0) < 1e-6
    target2, speed2 = rules_mod.speed_limited_step([0.0, 0.0, 0.0], [0.00001, 0.0, 0.0], 5.0, 0.008)
    assert abs(target2[0] - 0.00001) < 1e-12         # 小步不放大
    assert speed2 < 5.0
