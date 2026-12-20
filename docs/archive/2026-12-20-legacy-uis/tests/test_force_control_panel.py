"""力控状态机监视窗的纯逻辑（2026-12-18）。

窗口本身不发指令，但显示的判据必须可信：
  · 灯色必须由"值 / 限值"的比值决定（不许写死 ok）；
  · 缺数据必须显示为 na，不能当成 0 而误判"安全"；
  · 状态字段缺失时不能让界面崩溃。
"""
from __future__ import annotations
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import force_control_panel as panel  # noqa: E402


def test_lamp_green_yellow_red_by_ratio():
    assert panel.lamp_state(10.0, 45.0) == "ok"
    assert panel.lamp_state(40.0, 45.0) == "warn"
    assert panel.lamp_state(46.0, 45.0) == "bad"
    assert panel.lamp_state(-46.0, 45.0) == "bad"


def test_lamp_na_when_missing_or_zero_limit():
    assert panel.lamp_state(None, 45.0) == "na"
    assert panel.lamp_state(10.0, None) == "na"
    assert panel.lamp_state(10.0, 0.0) == "na"


def test_summarise_fills_defaults_for_empty_payload():
    data = panel.summarise(None)
    assert data["state"] == "—"
    assert data["limits"]["sum_tau"] == 45.0
    assert data["F"] == [None, None, None]
    assert data["protect_alive"] is False


def test_summarise_merges_limits_and_truncates_vectors():
    data = panel.summarise({"state": "SLIDE", "F": [1, 2, 3, 4],
                            "limits": {"sum_tau": 30.0}, "protect_alive": True,
                            "joint_pct": {"wrist_1_joint": 35.0}})
    assert data["state"] == "SLIDE"
    assert data["F"] == [1, 2, 3]
    assert data["limits"]["sum_tau"] == 30.0
    assert data["limits"]["F"] == 25.0          # 未覆盖的保持默认
    assert data["protect_alive"] is True


def test_state_names_cover_the_craft_states():
    for name in ("APPROACH", "ENTRY", "ALIGN", "SLIDE", "BOTTOM", "STRAIGHTEN", "RELAX"):
        assert name in panel.STATES
        assert name in panel.STATE_TEXT
