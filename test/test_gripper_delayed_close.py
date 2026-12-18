"""延迟闭合（2026-12-18）：倒计时可取消、拒绝重复闭合。

为什么单独测：这是"一个人操作"的辅助动作，倒计时期间人可能已经把手伸过去，
取消必须 100% 生效；闭合用的是 pos 而不是 init（12-15 事故：init 会全闭导致掉件）。
"""
from __future__ import annotations
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import gripper_delayed_close as mod  # noqa: E402


def test_no_cancel_file_means_continue(tmp_path, monkeypatch):
    monkeypatch.setattr(mod, "CANCEL", tmp_path / "cancel")
    monkeypatch.setattr(mod.time, "sleep", lambda _s: None)
    assert mod.abort_requested() is False
    assert mod.countdown(3, out=lambda _m: None) is True


def test_cancel_file_stops_the_countdown(tmp_path, monkeypatch):
    cancel = tmp_path / "cancel"
    cancel.write_text("1")
    monkeypatch.setattr(mod, "CANCEL", cancel)
    monkeypatch.setattr(mod.time, "sleep", lambda _s: None)
    assert mod.abort_requested() is True
    assert mod.countdown(20, out=lambda _m: None) is False


def test_keyboard_interrupt_stops_the_countdown(tmp_path, monkeypatch):
    monkeypatch.setattr(mod, "CANCEL", tmp_path / "cancel")

    def boom(_s):
        raise KeyboardInterrupt

    monkeypatch.setattr(mod.time, "sleep", boom)
    assert mod.countdown(20, out=lambda _m: None) is False
