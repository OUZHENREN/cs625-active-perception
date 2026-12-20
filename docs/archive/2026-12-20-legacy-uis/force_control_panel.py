#!/usr/bin/env python3
"""力控状态机独立监视窗（只读，2026-12-18 所有者要求）。

为什么单独一个窗口：主面板的六轴力矩图只回答"现在多少"，回答不了
"力控走到哪个状态、判据是否满足、保护到底在不在生效"。这个窗口专门显示状态机。

数据源：`/force_control/state`（std_msgs/String，JSON，≥20 Hz，由
`scripts/force_admittance_stream.py` 发布）。**本窗口不发布任何指令**，
`/forward_position_controller/commands` 的发布者必须始终为 0。

用法：
    python3 scripts/force_control_panel.py                 # 连 ROS，只读订阅
    python3 scripts/force_control_panel.py --demo          # 假数据看界面（不需要 ROS）
    python3 scripts/force_control_panel.py --smoke out.png # 离屏渲染截图后退出
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time

from PyQt5 import QtCore, QtGui, QtWidgets

STATES = ["APPROACH", "ENTRY", "ALIGN", "SLIDE", "BOTTOM", "STRAIGHTEN", "RELAX", "DONE"]
STATE_TEXT = {
    "APPROACH": "接近", "ENTRY": "入口(-10°)", "ALIGN": "X/Y 找正", "SLIDE": "边转边插",
    "BOTTOM": "触底判定", "STRAIGHTEN": "转正", "RELAX": "放大间隙", "DONE": "完成",
    "ABORT": "中止",
}
C_OK, C_WARN, C_BAD, C_DIM = "#3fb950", "#d6a52f", "#e05252", "#8b949e"

DEFAULT_LIMITS = {"sum_tau": 45.0, "F": 25.0, "Fx": 8.0, "Fy": 8.0, "M": 5.0,
                  "depth": 30.0, "off_in_slot": 1.5, "off_entry": 5.0,
                  "wrench_age_ms": 50.0}


def lamp_state(value: float | None, limit: float | None,
               warn_ratio: float = 0.7) -> str:
    """返回 'ok' / 'warn' / 'bad' / 'na'。纯函数，便于测试。"""
    if value is None or limit is None or limit <= 0:
        return "na"
    ratio = abs(value) / limit
    if ratio >= 1.0:
        return "bad"
    if ratio >= warn_ratio:
        return "warn"
    return "ok"


def summarise(payload: dict | None) -> dict:
    """把 /force_control/state 的 JSON 归一成界面要用的字段（缺项填 None）。"""
    p = payload or {}
    limits = dict(DEFAULT_LIMITS)
    limits.update(p.get("limits") or {})
    force = list(p.get("F") or [None, None, None]) + [None] * 3
    moment = list(p.get("M") or [None, None, None]) + [None] * 3
    return {
        "state": str(p.get("state", "—")),
        "state_since": p.get("state_since"),
        "depth_mm": p.get("depth_mm"),
        "depth_target": p.get("depth_target"),
        "theta_deg": p.get("theta_deg"),
        "theta_max_deg": p.get("theta_max_deg"),
        "off_x_mm": p.get("off_x_mm"),
        "off_y_mm": p.get("off_y_mm"),
        "F": force[:3],
        "M": moment[:3],
        "limits": limits,
        "sum_tau": p.get("sum_tau"),
        "joint_pct": dict(p.get("joint_pct") or {}),
        "rate_hz": p.get("rate_hz"),
        "jac_age_ms": p.get("jac_age_ms"),
        "latency_ms": p.get("latency_ms"),
        "protect_alive": bool(p.get("protect_alive", False)),
        "flags": list(p.get("flags") or []),
        "events": list(p.get("events") or []),
    }


class StateBand(QtWidgets.QWidget):
    """七个状态一字排开，当前态高亮并显示停留时间。"""

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setMinimumHeight(56)
        self.state = "—"
        self.dwell_s = 0.0

    def update_state(self, state: str, since) -> None:
        self.state = state
        self.dwell_s = (time.time() - float(since)) if since else 0.0
        self.update()

    def paintEvent(self, event) -> None:  # noqa: N802
        painter = QtGui.QPainter(self)
        painter.fillRect(self.rect(), QtGui.QColor("#0a0f14"))
        width = (self.width() - 8) / len(STATES)
        font = painter.font()
        font.setPointSizeF(8.5)
        painter.setFont(font)
        for index, name in enumerate(STATES):
            x = 4 + index * width
            rect = QtCore.QRectF(x + 2, 14, width - 4, 30)
            active = name == self.state
            colour = QtGui.QColor("#1f6feb" if active else "#161b22")
            painter.setBrush(colour)
            painter.setPen(QtGui.QPen(QtGui.QColor("#30363d"), 1))
            painter.drawRoundedRect(rect, 4, 4)
            painter.setPen(QtGui.QColor("#ffffff" if active else C_DIM))
            painter.drawText(rect, QtCore.Qt.AlignCenter, f"{name}\n{STATE_TEXT.get(name, '')}")
        painter.setPen(QtGui.QColor(C_OK if self.state != "ABORT" else C_BAD))
        painter.drawText(6, 10, f"{self.state}  {self.dwell_s:.1f} s")
        painter.end()


class Bars(QtWidgets.QWidget):
    """力/力矩条形图，带阈值线。"""

    ROWS = [("Fx", "Fx", "Fx"), ("Fy", "Fy", "Fy"), ("Fz", "Fz", "F"),
            ("Mx", "Mx", "M"), ("My", "My", "M"), ("Mz", "Mz", "M")]

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setMinimumHeight(150)
        self.data = summarise(None)

    def update_data(self, data: dict) -> None:
        self.data = data
        self.update()

    def paintEvent(self, event) -> None:  # noqa: N802
        painter = QtGui.QPainter(self)
        painter.fillRect(self.rect(), QtGui.QColor("#0a0f14"))
        font = painter.font(); font.setPointSizeF(7.5); painter.setFont(font)
        row_h = (self.height() - 8) / len(self.ROWS)
        for index, (key, label, limit_key) in enumerate(self.ROWS):
            value = (self.data["F"][["Fx", "Fy", "Fz"].index(key)]
                     if key in ("Fx", "Fy", "Fz")
                     else self.data["M"][["Mx", "My", "Mz"].index(key)])
            limit = self.data["limits"].get(limit_key)
            unit = "N" if key.startswith("F") else "N·m"
            y = index * row_h + 2
            painter.setPen(QtGui.QColor("#c9d1d9"))
            painter.drawText(2, int(y + row_h * 0.6), label)
            span_ratio = 0.0 if not limit else min(1.0, abs(value or 0.0) / limit)
            colour = {"ok": C_OK, "warn": C_WARN, "bad": C_BAD,
                      "na": C_DIM}[lamp_state(value, limit)]
            painter.setPen(QtGui.QColor(colour))
            painter.drawText(24, int(y + row_h * 0.6), f"{value:+.2f} {unit}" if value is not None else "—")
            bar_x, bar_w = 100, max(20, self.width() - 140)
            painter.setPen(QtGui.QPen(QtGui.QColor("#21262d"), 1))
            painter.drawRect(bar_x, int(y + row_h * 0.25), bar_w, int(row_h * 0.5))
            painter.fillRect(bar_x + 1, int(y + row_h * 0.28), int((bar_w - 2) * span_ratio),
                             int(row_h * 0.44), QtGui.QColor(colour))
            if limit:
                painter.drawText(bar_x + bar_w + 4, int(y + row_h * 0.6), f"≤{limit:g}")
        painter.end()


class Lamps(QtWidgets.QWidget):
    """判据灯：保护是否生效、各项是否越线。"""

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setMinimumHeight(120)
        self.data = summarise(None)

    def update_data(self, data: dict) -> None:
        self.data = data
        self.update()

    def _rows(self) -> list[tuple[str, str, str]]:
        d = self.data
        lim = d["limits"]
        depth_lim = lim.get("off_in_slot", 1.5)
        rows = [
            ("保护在生效", "ok" if d["protect_alive"] else "bad",
             "125 Hz 循环内 Σ|τ|/单关节/关节区间" if d["protect_alive"] else "未启用（危险）"),
            ("Σ|τ|", lamp_state(d["sum_tau"], lim.get("sum_tau")),
             f"{d['sum_tau']:.1f}/{lim.get('sum_tau'):g} N·m" if d["sum_tau"] is not None else "—"),
            ("Fz 平台化", "ok" if (d["depth_mm"] or 0) > 0 and abs(d["F"][2] or 0) <= lim.get("F", 25) else "na",
             f"Fz={d['F'][2]:+.1f} N" if d["F"][2] is not None else "—"),
            ("θ vs θ_max", lamp_state(d["theta_deg"], d["theta_max_deg"]),
             f"{d['theta_deg']:.2f}° / {d['theta_max_deg']:.2f}°"
             if d["theta_deg"] is not None and d["theta_max_deg"] is not None else "—"),
            ("X 偏移", lamp_state(d["off_x_mm"], lim.get("off_entry")),
             f"{d['off_x_mm']:+.2f} mm" if d["off_x_mm"] is not None else "—"),
            ("Y 偏移", lamp_state(d["off_y_mm"], lim.get("off_entry")),
             f"{d['off_y_mm']:+.2f} mm" if d["off_y_mm"] is not None else "—"),
            ("深度", lamp_state(d["depth_mm"], lim.get("depth")),
             f"{d['depth_mm']:.1f}/{lim.get('depth'):g} mm" if d["depth_mm"] is not None else "—"),
        ]
        wrist = d["joint_pct"].get("wrist_1_joint")
        rows.append(("腕1 (J4)", lamp_state(wrist, 100.0, 0.35),
                     f"{wrist:.0f}% 额上限" if wrist is not None else "—"))
        return rows

    def paintEvent(self, event) -> None:  # noqa: N802
        painter = QtGui.QPainter(self)
        painter.fillRect(self.rect(), QtGui.QColor("#0a0f14"))
        font = painter.font(); font.setPointSizeF(7.5); painter.setFont(font)
        rows = self._rows()
        row_h = (self.height() - 6) / max(1, len(rows))
        colours = {"ok": C_OK, "warn": C_WARN, "bad": C_BAD, "na": C_DIM}
        for index, (label, state, detail) in enumerate(rows):
            y = index * row_h
            painter.setBrush(QtGui.QColor(colours[state]))
            painter.setPen(QtCore.Qt.NoPen)
            painter.drawEllipse(QtCore.QPointF(8, y + row_h * 0.55), 4, 4)
            painter.setPen(QtGui.QColor("#c9d1d9"))
            painter.drawText(18, int(y + row_h * 0.75), label)
            painter.setPen(QtGui.QColor(colours[state]))
            painter.drawText(110, int(y + row_h * 0.75), detail)
        painter.end()


class ForceControlWindow(QtWidgets.QWidget):
    def __init__(self, demo: bool = False) -> None:
        super().__init__()
        self.setWindowTitle("力控状态机监视（只读）")
        self.resize(980, 620)
        self.setStyleSheet("background:#0d1117;color:#c9d1d9;")
        layout = QtWidgets.QVBoxLayout(self)

        self.band = StateBand()
        layout.addWidget(self.band, 1)

        middle = QtWidgets.QHBoxLayout()
        self.bars = Bars()
        middle.addWidget(self._group("六维力 / 力矩（阈值线=各轴上限）", self.bars), 3)
        self.lamps = Lamps()
        middle.addWidget(self._group("判据灯（红=越线/未生效）", self.lamps), 2)
        layout.addLayout(middle, 3)

        quantities = QtWidgets.QWidget()
        qgrid = QtWidgets.QGridLayout(quantities)
        qgrid.setContentsMargins(4, 2, 4, 2)
        self.labels: dict[str, QtWidgets.QLabel] = {}
        fields = [("depth", "深度 / 目标"), ("theta", "θ / θ_max（实测）"),
                  ("off", "X/Y 偏移"), ("perf", "循环性能")]
        for index, (key, title) in enumerate(fields):
            box = QtWidgets.QVBoxLayout()
            head = QtWidgets.QLabel(title)
            head.setStyleSheet("color:#8b949e;font-size:11px;")
            value = QtWidgets.QLabel("—")
            value.setStyleSheet("color:#e6edf3;font-size:14px;font-weight:600;")
            box.addWidget(head)
            box.addWidget(value)
            wrapper = QtWidgets.QWidget()
            wrapper.setLayout(box)
            qgrid.addWidget(wrapper, 0, index)
            self.labels[key] = value
        layout.addWidget(self._group("关键量", quantities), 1)

        log_box = QtWidgets.QVBoxLayout()
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setStyleSheet("background:#0a0f14;color:#9fb3c8;font-size:11px;")
        self.log.setMaximumBlockCount(400)
        log_box.addWidget(self.log)
        holder = QtWidgets.QWidget(); holder.setLayout(log_box)
        layout.addWidget(self._group("事件日志（首次接触/顶壁回退/横移/转正遇阻/ABORT）", holder), 2)

        self.payload: dict | None = None
        if demo:
            self._demo_timer = QtCore.QTimer(self)
            self._demo_timer.timeout.connect(self._demo_step)
            self._demo_t = 0.0
            self._demo_timer.start(120)

    @staticmethod
    def _group(title: str, widget: QtWidgets.QWidget) -> QtWidgets.QGroupBox:
        box = QtWidgets.QGroupBox(title)
        box.setStyleSheet("QGroupBox{color:#8b949e;border:1px solid #21262d;"
                          "margin-top:8px;} QGroupBox::title{subcontrol-origin:margin;"
                          "left:8px;padding:0 4px;}")
        inner = QtWidgets.QVBoxLayout(box)
        inner.setContentsMargins(4, 8, 4, 4)
        inner.addWidget(widget)
        return box

    def apply(self, payload: dict | None) -> None:
        data = summarise(payload)
        self.band.update_state(data["state"], data["state_since"])
        self.bars.update_data(data)
        self.lamps.update_data(data)
        depth = data["depth_mm"]
        target = data["depth_target"]
        self.labels["depth"].setText(
            f"{depth:.1f} / {target:.1f} mm" if depth is not None and target is not None else "—")
        theta, theta_max = data["theta_deg"], data["theta_max_deg"]
        self.labels["theta"].setText(
            f"{theta:.2f}° / {theta_max:.2f}°" if theta is not None and theta_max is not None else "—")
        ox, oy = data["off_x_mm"], data["off_y_mm"]
        self.labels["off"].setText(
            f"{ox:+.2f} / {oy:+.2f} mm" if ox is not None and oy is not None else "—")
        rate = data["rate_hz"]
        jac = data["jac_age_ms"]
        latency = data["latency_ms"]
        self.labels["perf"].setText(
            f"{rate:.0f} Hz · 雅可比 {jac:.0f} ms · 延迟 "
            f"{latency:.0f} ms" if rate is not None and jac is not None and latency is not None else "—")
        events = data["events"]
        while self.log.blockCount() - 1 < len(events):
            index = self.log.blockCount() - 1
            when, text = events[index][0], events[index][1]
            self.log.appendPlainText(f"{time.strftime('%H:%M:%S', time.localtime(float(when)))}  {text}")

    def _demo_step(self) -> None:
        """假数据：走一遍状态机，让界面在没有 ROS、没有机器人时也能看。"""
        self._demo_t += 0.12
        t = self._demo_t
        phase = int(t // 3) % len(STATES)
        state = STATES[phase]
        depth = min(30.0, 2.0 + t)
        theta = 1.5 * math.sin(t * 1.2)
        payload = {
            "state": state, "state_since": time.time() - (t % 3),
            "depth_mm": depth, "depth_target": 30.0,
            "theta_deg": theta, "theta_max_deg": 1.5,
            "off_x_mm": 0.4 * math.sin(t), "off_y_mm": 0.3 * math.cos(t),
            "F": [3.0 * math.sin(t), 2.0 * math.cos(t), 5.0 + 2.0 * math.sin(3 * t)],
            "M": [0.4 * math.sin(t), 1.2 * math.cos(t), 0.2],
            "sum_tau": 28.0 + 6.0 * math.sin(t),
            "joint_pct": {"wrist_1_joint": 34.0 + 10.0 * math.sin(t)},
            "rate_hz": 124.6, "jac_age_ms": 82.0, "latency_ms": 18.0,
            "protect_alive": True,
            "events": [[time.time() - 5, "首次接触 (ΔFz=3.2 N)"],
                       [time.time() - 3, "SLIDE 开始：θ ±3°→±1.5°"],
                       [time.time() - 1, "M_y 残差 +0.6，未回退"]],
        }
        self.apply(payload)


def run_smoke(path: str) -> int:
    app = QtWidgets.QApplication(sys.argv[:1])
    window = ForceControlWindow(demo=True)
    window.resize(1200, 760)
    window.show()
    window._demo_step()
    for _ in range(6):
        app.processEvents()
    window.grab().save(path)
    print(f"[smoke] {window.width()}x{window.height()} -> {path}")
    return 0


def run_live() -> int:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String

    app = QtWidgets.QApplication(sys.argv[:1])
    window = ForceControlWindow()
    window.show()

    rclpy.init(args=None)
    node = Node("force_control_panel_readonly")
    holder: dict = {}

    def on_state(msg):
        try:
            holder["payload"] = json.loads(msg.data)
        except json.JSONDecodeError:
            return

    node.create_subscription(String, "/force_control/state", on_state, 20)
    timer = QtCore.QTimer()
    timer.timeout.connect(lambda: (rclpy.spin_once(node, timeout_sec=0.0),
                                   window.apply(holder.get("payload"))))
    timer.start(100)
    code = app.exec_()
    node.destroy_node()
    rclpy.shutdown()
    return code


def main() -> int:
    parser = argparse.ArgumentParser(description="力控状态机监视（只读）")
    parser.add_argument("--demo", action="store_true", help="假数据看界面（不连 ROS）")
    parser.add_argument("--smoke", metavar="PNG", help="离屏渲染截图后退出")
    args = parser.parse_args()
    if args.smoke:
        return run_smoke(args.smoke)
    if args.demo:
        app = QtWidgets.QApplication(sys.argv[:1])
        window = ForceControlWindow(demo=True)
        window.show()
        return app.exec_()
    return run_live()


if __name__ == "__main__":
    raise SystemExit(main())
