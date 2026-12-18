#!/usr/bin/env python3
"""CS625 双模式操作面板（紧凑控制台，PyQt5）。

两种模式跑同一条示教链路：

  安全模式  bash scripts/resume_teaching.sh        门检/静置/fitness 全开，失败自动重启并续跑
  效率模式  python3 scripts/teaching/teaching_debug.py --from A --to B [--no-gates] ...

界面规则（所有者 2026-11-07）：
  · 不写解释性小字：只有「标签 + 数值」，说明放 tooltip
  · 一屏放下：阶段表固定高度不出滚动条，遥测/场景/日志同屏
  · 编号与阶段名固定列宽、左对齐
  · 3D 交给 RViz（config/rviz/cs625_teaching.rviz）；面板只显示数据源状态卡，
    见 scripts/panel_status.py

用法：
    python3 scripts/cs625_panel.py
    python3 scripts/cs625_panel.py --smoke out.png     # 离屏渲染，不需要 ROS
    python3 scripts/cs625_panel.py --no-probe
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import pathlib
import re
import signal
import subprocess
import sys
import threading
import time
from typing import Sequence

import yaml

from PyQt5 import QtCore, QtGui, QtWidgets

REPO = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from panel_status import RvizStatusCard, source_summary   # noqa: E402
from panel_camera import CameraView                        # noqa: E402

RUN_STATE = REPO / "runtime" / "teaching_run_state.json"
DEBUG_RUNS = REPO / "runtime" / "debug_runs"
DEBUG = REPO / "scripts" / "teaching" / "teaching_debug.py"
RESUME = REPO / "scripts" / "resume_teaching.sh"
EFFICIENCY_GRIPPER_BUTTONS = (
    ("状态", "status"),
    ("初始化", "init"),
    ("撑开/夹持", "grip"),
    ("收拢/释放", "release"),
)

DEFAULT_SIZE = (2200, 1250)      # 4K 屏上会被 target_size() 覆盖
MIN_SIZE = (1280, 760)

# 界面缩放：4K（纵向 2160）下取 1.7，1080p 下为 1.0。字体/行高/控件高度都乘这个系数，
# 所以在 4K 上不是"把 1080p 的界面拉大"，而是字号本身变大、信息量保持。
SCALE = [1.0]


def set_scale(_screen_height: int) -> float:
    """默认不额外放大：字号用逻辑点（pt），Qt 会按系统 DPI 缩放。

    强行按 4K 放大字号会把布局撑得很空（所有者 2026-11-07 反馈），所以界面保持紧凑，
    只让窗口占据更大的可用区域。
    """
    SCALE[0] = 1.0
    return SCALE[0]


def target_size(screen: QtCore.QRect) -> tuple[int, int]:
    """窗口占据可用逻辑区域的 ~92%（不做物理像素换算，Qt 已处理 DPI）。"""
    # 4K 屏上直接把窗口开大（所有者 2026-11-08：基本都够用，别裁信息）
    width = min(int(screen.width() * 0.94), 3600)
    height = min(int(screen.height() * 0.94), 2000)
    return max(width, MIN_SIZE[0]), max(height, MIN_SIZE[1])

UI_FAMILY = "Noto Sans CJK SC, Source Han Sans SC, WenQuanYi Micro Hei, sans-serif"
MONO_FAMILY = "JetBrains Mono, DejaVu Sans Mono, monospace"

C_BG = "#0b1015"
C_PANEL = "#121b24"
C_BORDER = "#1f2c39"
C_TEXT = "#dbe7f1"
C_MUTED = "#7d93a6"
C_OK = "#3ec98a"
C_WARN = "#d6a52f"
C_BAD = "#e05252"
C_ACCENT = "#2fd6c9"

# 示教链阶段（第 2 步「插槽粗观测」已删除，不再出现在面板里）
EFFICIENCY_SCOPE = "load"
EFFICIENCY_MODE = "efficient"
PHASE_LABELS = {
    "observe:workpiece_coarse": "工件粗观测",
    "observe:workpiece_fine": "工件精观测",
    "observe:tables": "桌面观测",
    "observe:slot_coarse": "插槽粗观测",
    "observe:slot_fine": "插槽精观测",
    "nbv:workpiece": "NBV 换精观测位",
    "measure:workpiece_fine": "工件精观测（原地）",
    "measure:slot_fine": "插槽精观测（原地）",
    "nbv:slot": "NBV 换槽精观测位",
    "baseline": "基准位",
    "pre_grasp": "预抓取",
    "gripper_init": "夹爪初始化",
    "grasp": "进入抓取",
    "grip": "张开涨紧",
    "lift": "抬升",
    "transit": "转运",
    "staging": "槽前分级",
    "pre_insert": "预插入",
    "insert": "插入",
    "straighten": "转正",
    "release": "释放",
    "withdraw": "退出",
}


def efficiency_phases() -> list[str]:
    """效率流程的真实阶段序列（读 config/tasks/<scope>_<mode>.yaml）。

    面板以前用的是示教链的静态阶段表，其中"插槽粗观测"被删掉了，
    所以效率模式里看不到这一步——其实流程配置里一直有。
    """
    path = REPO / "config" / "tasks" / f"{EFFICIENCY_SCOPE}_{EFFICIENCY_MODE}.yaml"
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        phases = [str(v) for v in (data.get("phases") or [])]
        return phases or []
    except OSError:
        return []


STAGES = [
    (0, "环境模型"), (1, "插槽精观测"), (3, "工件粗观测"), (4, "工件精观测"),
    (5, "预抓取"), (6, "进入抓取"), (7, "张爪夹持"), (8, "抬升"),
    (9, "抬到安全高度"), (10, "transit"), (11, "staging"), (12, "旋转"),
    (13, "下降到预插入"), (14, "插入"), (15, "转平"), (16, "释放"),
]
SPEED_PHASES = ["pre_grasp", "grasp", "lift", "transit", "staging",
                "pre_insert", "insert", "straighten"]

# 每一阶段的关键约束/产物，直接写在表里，省得去翻文档
STAGE_NOTES = {
    0: "model.json，门禁 < 2 h",
    1: "T1 · fitness ≥ 0.9 · 位姿库比对",
    3: "T2 · 只定相机站位 ≥ 0.8",
    4: "T3 · 抓取位 · fitness ≥ 0.9",
    5: "抓取位上方 150 mm · 门 1.5 mm",
    6: "竖直下降 · 门 0.4°",
    7: "闭合到位 · 挂载工件到场景",
    8: "0.15 m · 持件 ≤ 0.013 m/s",
    9: "z = 0.53，转向前先抬高",
    10: "持件转运，环境场景已清空",
    11: "槽前分级位",
    12: "绕工具轴 −10°",
    13: "门 1.0 mm/0.4° + 目标正确性",
    14: "0.002 m/s · 6 段 · 力矩监督",
    15: "绕 TCP y 轴 0.5°/步，遇阻回退",
    16: "需 --allow-release",
}

def build_style(scale: float) -> str:
    body = 12.0 * scale
    small = 10.5 * scale
    mono = 12.0 * scale
    title = 14.5 * scale
    return f"""
QWidget {{ background: {C_BG}; color: {C_TEXT}; font-family: {UI_FAMILY}; font-size: {body:.1f}pt; }}
QLabel {{ background: transparent; }}
QLabel#Title {{ font-size: {title:.1f}pt; font-weight: 700; }}
QLabel#Mono {{ font-family: {MONO_FAMILY}; font-size: {mono:.1f}pt; }}
QLabel#Cap {{ color: {C_MUTED}; font-size: {small:.1f}pt; }}
QGroupBox {{ background: {C_PANEL}; border: 1px solid {C_BORDER}; border-radius: 2px;
    margin-top: {int(9*scale)}px; padding: 2px; font-size: {small:.1f}pt; }}
QGroupBox::title {{ subcontrol-origin: margin; left: 6px; padding: 0 3px;
    color: {C_MUTED}; font-size: {small:.1f}pt; }}
QFrame#Chip {{ background: {C_PANEL}; border: 1px solid {C_BORDER}; border-radius: 2px; }}
QLabel#ChipValue[level="ok"] {{ color: {C_OK}; }}
QLabel#ChipValue[level="warn"] {{ color: {C_WARN}; }}
QLabel#ChipValue[level="bad"] {{ color: {C_BAD}; }}
QPlainTextEdit {{ background: #0a0f14; border: 1px solid {C_BORDER};
    font-family: {MONO_FAMILY}; font-size: {small + 0.5:.1f}pt; color: #b9c9d8; }}
QTableWidget {{ background: #0a0f14; alternate-background-color: #0e151c;
    gridline-color: {C_BORDER}; border: 1px solid {C_BORDER};
    font-family: {MONO_FAMILY}; font-size: {small + 0.5:.1f}pt; }}
QTableWidget::item {{ padding: 0 3px; }}
QHeaderView::section {{ background: #16202a; color: {C_MUTED}; border: none;
    padding: 1px 3px; font-size: {small:.1f}pt; }}
QPushButton {{ background: #17222d; border: 1px solid #263444; border-radius: 2px;
    padding: 2px 8px; font-size: {body:.1f}pt; min-height: {int(22*scale)}px; }}
QPushButton:hover {{ background: #1f2e3c; }}
QPushButton:disabled {{ color: #4f606e; }}
QPushButton[role="go"] {{ background: #10423e; border-color: {C_ACCENT}; font-weight: 700; }}
QPushButton[role="stop"] {{ background: #471a1e; border-color: #a83c44; font-weight: 700; }}
QCheckBox {{ font-size: {small + 0.5:.1f}pt; spacing: 4px; }}
QLineEdit {{ background: #0a0f14; border: 1px solid {C_BORDER}; padding: 1px 3px;
    font-family: {MONO_FAMILY}; font-size: {small + 0.5:.1f}pt; }}
QProgressBar {{ background: #0a0f14; border: 1px solid {C_BORDER}; text-align: center;
    font-family: {MONO_FAMILY}; font-size: {small:.1f}pt; }}
QProgressBar::chunk {{ background: #1f6f6a; }}
QTabBar::tab {{ background: #16202a; color: #c8d6e2; padding: 3px 14px;
    border: 1px solid {C_BORDER}; border-bottom: none; font-size: {body:.1f}pt; }}
QTabBar::tab:selected {{ background: {C_PANEL}; color: {C_ACCENT}; font-weight: 700; }}
QSplitter::handle {{ background: {C_BORDER}; }}
"""


STYLE = build_style(1.0)          # 启动时按真实屏幕重算（见 main）


# --------------------------------------------------------------------------- helpers
def run_cmd(args: Sequence[str], timeout: float = 6.0) -> tuple[int, str]:
    try:
        done = subprocess.run(args, capture_output=True, text=True, timeout=timeout, cwd=str(REPO))
        return done.returncode, (done.stdout or "") + (done.stderr or "")
    except (subprocess.TimeoutExpired, FileNotFoundError):
        return 1, ""


def drive_channels() -> int:
    count = 0
    for path in ("/proc/net/tcp", "/proc/net/tcp6"):
        try:
            lines = pathlib.Path(path).read_text().splitlines()[1:]
        except OSError:
            continue
        for line in lines:
            fields = line.split()
            if len(fields) < 4 or fields[3] != "01":
                continue
            try:
                port = int(fields[1].rsplit(":", 1)[1], 16)
            except (IndexError, ValueError):
                continue
            if port in (50001, 50003, 50004):
                count += 1
    return count


def read_run_state() -> dict:
    try:
        return json.loads(RUN_STATE.read_text())
    except (OSError, json.JSONDecodeError):
        return {}


def topic_mode(topic: str, timeout: float = 2.5) -> int | None:
    code, text = run_cmd(["timeout", str(timeout), "ros2", "topic", "echo", topic, "--once"],
                         timeout=timeout + 1.5)
    if code != 0:
        return None
    match = re.search(r"^mode:\s*(-?\d+)", text, re.MULTILINE)
    return int(match.group(1)) if match else None


class Poller(QtCore.QThread):
    result = QtCore.pyqtSignal(dict)

    def __init__(self, period_s: float = 2.0, parent=None) -> None:
        super().__init__(parent)
        self._period = period_s
        self._stop = False

    def stop(self) -> None:
        self._stop = True

    def run(self) -> None:
        while not self._stop:
            payload = {
                "channels": drive_channels(),
                "safety": topic_mode("/io_and_status_controller/safety_mode"),
                "robot": topic_mode("/io_and_status_controller/robot_mode"),
            }
            self.result.emit(payload)
            for _ in range(int(self._period / 0.1)):
                if self._stop:
                    return
                time.sleep(0.1)


# --------------------------------------------------------------------------- widgets
class Chip(QtWidgets.QFrame):
    def __init__(self, title: str, parent=None) -> None:
        super().__init__(parent)
        self.setObjectName("Chip")
        self.setFixedHeight(int(24 * SCALE[0]))
        layout = QtWidgets.QHBoxLayout(self)
        layout.setContentsMargins(6, 0, 6, 0)
        layout.setSpacing(6)
        label = QtWidgets.QLabel(title)
        label.setObjectName("Cap")
        self.value = QtWidgets.QLabel("—")
        self.value.setObjectName("Mono")
        self.value.setProperty("level", "idle")
        layout.addWidget(label, 0)
        layout.addStretch(1)
        layout.addWidget(self.value, 0)

    def set_value(self, level: str, text: str) -> None:
        self.value.setText(text)
        self.value.setProperty("level", level)
        self.value.style().unpolish(self.value)
        self.value.style().polish(self.value)


class StageTable(QtWidgets.QTableWidget):
    ROW_H = 18          # 实际行高由字体决定，构造后按实测值设置

    def __init__(self, parent=None) -> None:
        super().__init__(len(STAGES), 5, parent)
        self.setHorizontalHeaderLabels(["#", "阶段", "状态", "耗时", "说明"])
        self.verticalHeader().setVisible(False)
        self.setShowGrid(False)
        self.setAlternatingRowColors(True)
        self.setSelectionMode(QtWidgets.QAbstractItemView.NoSelection)
        self.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.setFocusPolicy(QtCore.Qt.NoFocus)
        self.setVerticalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        header = self.horizontalHeader()
        header.setStretchLastSection(False)
        for column, width in ((0, 34), (1, 150), (2, 70), (3, 58)):
            header.setSectionResizeMode(column, QtWidgets.QHeaderView.Fixed)
            self.setColumnWidth(column, width)
        header.setSectionResizeMode(4, QtWidgets.QHeaderView.Stretch)
        self._row_h = row_height_for(self, 8)
        self.verticalHeader().setDefaultSectionSize(self._row_h)
        self.setFixedHeight(self._row_h * len(STAGES) + 32)
        self._rows: dict[int, int] = {}
        self._state: dict[int, str] = {}
        header = self.horizontalHeader()
        for column in range(5):
            item = self.horizontalHeaderItem(column)
            if item is not None:
                align = (QtCore.Qt.AlignRight if column in (0, 3)
                         else QtCore.Qt.AlignLeft)
                item.setTextAlignment(align | QtCore.Qt.AlignVCenter)
        for row, (number, name) in enumerate(STAGES):
            self._rows[number] = row
            self._state[number] = "idle"
            for column, text in enumerate((f"{number:02d}", name, "未开始", "",
                                           STAGE_NOTES.get(number, ""))):
                item = QtWidgets.QTableWidgetItem(text)
                right = column in (0, 3)
                item.setTextAlignment((QtCore.Qt.AlignRight if right else QtCore.Qt.AlignLeft)
                                      | QtCore.Qt.AlignVCenter)
                if column in (0, 2):
                    item.setForeground(QtGui.QColor(C_MUTED))
                self.setItem(row, column, item)

    def set_stage(self, number: int, state: str, seconds: float | None = None) -> None:
        row = self._rows.get(number)
        if row is None:
            return
        self._state[number] = state
        if seconds is not None:
            cell = self.item(row, 3)
            if cell is not None:
                cell.setText(f"{seconds:.1f}")
        colors = {"run": C_ACCENT, "ok": C_OK, "bad": C_BAD, "idle": C_MUTED}
        labels = {"run": "进行中", "ok": "完成", "bad": "失败", "idle": "未开始"}
        item = self.item(row, 2)
        if item is not None:
            item.setText(labels.get(state, state))
            item.setForeground(QtGui.QColor(colors.get(state, C_MUTED)))

    def reset(self) -> None:
        for number in self._rows:
            self.set_stage(number, "idle")

    def mark_current(self, number: int) -> None:
        for n, state in list(self._state.items()):
            if state == "run" and n != number:
                self.set_stage(n, "idle")
        self.set_stage(number, "run")

    def complete(self) -> set[int]:
        return {n for n, state in self._state.items() if state == "ok"}


class EffortBars(QtWidgets.QWidget):
    """六关节力矩：固定量程的横条 + 数值，一眼能看出哪一轴在吃力。"""

    ORDER = [("shoulder_pan_joint", "J1"), ("shoulder_lift_joint", "J2"),
             ("elbow_joint", "J3"), ("wrist_1_joint", "J4"),
             ("wrist_2_joint", "J5"), ("wrist_3_joint", "J6")]
    FULL_SCALE = 60.0          # N·m；超过就按满格画

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self._values = {name: 0.0 for name, _ in self.ORDER}

    def set_efforts(self, efforts: dict) -> None:
        for name, _ in self.ORDER:
            self._values[name] = abs(float(efforts.get(name, 0.0)))
        self.update()

    def paintEvent(self, event) -> None:            # noqa: N802
        painter = QtGui.QPainter(self)
        painter.fillRect(self.rect(), QtGui.QColor("#0a0f14"))
        font = painter.font()
        font.setPointSizeF(8.0)
        painter.setFont(font)
        rows = len(self.ORDER)
        row_h = self.height() / rows
        label_w, value_w = 26, 46
        track_x = label_w + 6
        track_w = max(10.0, self.width() - track_x - value_w - 14)
        for index, (name, label) in enumerate(self.ORDER):
            value = self._values[name]
            top = index * row_h
            mid = top + row_h * 0.5
            painter.setPen(QtGui.QColor(C_MUTED))
            painter.drawText(4, int(mid + 4), label)
            # 轨道 + 填充
            painter.setPen(QtCore.Qt.NoPen)
            painter.setBrush(QtGui.QColor("#16202a"))
            painter.drawRoundedRect(QtCore.QRectF(track_x, mid - row_h * 0.22, track_w, row_h * 0.44), 2, 2)
            ratio = min(1.0, value / self.FULL_SCALE)
            if ratio > 0:
                colour = C_ACCENT if ratio < 0.7 else (C_WARN if ratio < 0.9 else C_BAD)
                painter.setBrush(QtGui.QColor(colour))
                painter.drawRoundedRect(
                    QtCore.QRectF(track_x, mid - row_h * 0.22, track_w * ratio, row_h * 0.44), 2, 2)
            painter.setPen(QtGui.QColor(C_TEXT))
            painter.drawText(int(self.width() - value_w), int(mid + 4), f"{value:5.1f}")
        painter.end()


class WrenchChart(QtWidgets.QWidget):
    """六维力曲线：**左右分栏**——左=力(N)，右=力矩(N·m)，各自独立缩放。

    上下分栏会让每一栏太矮；左右分栏高度不变、宽度各半，读数用大号字直接写在栏顶。
    """

    AXES = (("Fx", "#e05252"), ("Fy", "#4ec27a"), ("Fz", "#4a90d9"),
            ("Mx", "#d6a52f"), ("My", "#b07ad6"), ("Mz", "#2fd6c9"))
    WINDOW = 300

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self._series: dict[str, list[float]] = {name: [] for name, _ in self.AXES}
        self._have_data = False
        self._latest: dict | None = None

    def push(self, values: dict | None) -> None:
        self._latest = dict(values) if values else None
        if not values:
            self._have_data = False
        else:
            self._have_data = True
            for name, _ in self.AXES:
                series = self._series[name]
                series.append(float(values.get(name, 0.0)))
                del series[:-self.WINDOW]
        self.update()

    def paintEvent(self, event) -> None:            # noqa: N802
        painter = QtGui.QPainter(self)
        painter.fillRect(self.rect(), QtGui.QColor("#0a0f14"))
        width, height = self.width(), self.height()
        if not self._have_data:
            painter.setPen(QtGui.QColor("#465866"))
            font = painter.font(); font.setPointSizeF(9.0); painter.setFont(font)
            painter.drawText(12, height // 2, "等待 /ft_sensor/wrench …（任务①会拉起驱动）")
            painter.end()
            return

        colours = dict(self.AXES)
        groups = ((0, width // 2 - 6, "力 N", ("Fx", "Fy", "Fz"), 1.0),
                  (width // 2 + 6, width, "力矩 N·m", ("Mx", "My", "Mz"), 0.2))
        painter.setPen(QtGui.QPen(QtGui.QColor("#1f2c39"), 1))
        painter.drawLine(width // 2, 8, width // 2, height - 8)

        for left, right, title, keys, floor in groups:
            painter.setPen(QtGui.QColor("#5d7284"))
            font = painter.font(); font.setPointSizeF(8.0); font.setBold(False); painter.setFont(font)
            painter.drawText(left + 8, 14, title)
            # 大号当前值：一行三个
            font.setPointSizeF(12.0); font.setBold(True); painter.setFont(font)
            span = (right - left - 16) / 3.0
            for i, name in enumerate(keys):
                value = float((self._latest or {}).get(name, 0.0))
                painter.setPen(QtGui.QColor(colours[name]))
                painter.drawText(int(left + 8 + i * span), 36, f"{name} {value:+.2f}")
            # 独立缩放
            values = [abs(v) for name in keys for v in self._series[name]] or [1.0]
            peak = max(floor, max(values) * 1.2)
            top, bottom = 46, height - 12
            mid = (top + bottom) / 2.0
            half = (bottom - top) / 2.0
            painter.setPen(QtGui.QPen(QtGui.QColor("#22303c"), 1))
            painter.drawLine(left + 8, int(mid), right - 22, int(mid))
            n = max(1, self.WINDOW - 1)
            for name in keys:
                series = self._series[name]
                if len(series) < 2:
                    continue
                path = QtGui.QPainterPath()
                for index, value in enumerate(series):
                    px = left + 8 + (right - left - 30) * index / n
                    py = mid - half * (value / peak)
                    path.moveTo(px, py) if index == 0 else path.lineTo(px, py)
                painter.setPen(QtGui.QPen(QtGui.QColor(colours[name]), 1.4))
                painter.drawPath(path)
            font.setPointSizeF(7.5); font.setBold(False); painter.setFont(font)
            painter.setPen(QtGui.QColor("#4a5b6b"))
            painter.drawText(right - 30, int(mid) - 4, f"±{peak:.1f}")
        painter.end()

    def _draw_legend(self, painter: QtGui.QPainter, width: int) -> None:
        """保留接口（旧代码可能调用）；数值已在栏顶大字显示。"""
        return


JOINT_EFFORT_LIMITS = {"shoulder_pan_joint": 730.0, "shoulder_lift_joint": 730.0,
                       "elbow_joint": 430.0, "wrist_1_joint": 100.0,
                       "wrist_2_joint": 100.0, "wrist_3_joint": 100.0}
JOINT_LABELS = (("shoulder_pan_joint", "J1 肩转"), ("shoulder_lift_joint", "J2 肩抬"),
                ("elbow_joint", "J3 肘"), ("wrist_1_joint", "J4 腕1"),
                ("wrist_2_joint", "J5 腕2"), ("wrist_3_joint", "J6 腕3"))


class _JointMini(QtWidgets.QWidget):
    """单关节力矩小图：曲线 + 自身额上限红线 + 当前值/百分比。

    所有者 2026-12-18：Σ|τ| 会把单轴过载稀释掉（wrist_1 就这样被漏过），
    所以六轴要**各自一张**，重点看 J4（腕 1）。
    """

    WINDOW = 240

    def __init__(self, name: str, label: str, limit: float, focus: bool = False, parent=None) -> None:
        super().__init__(parent)
        self.name = name
        self.label = label
        self.limit = float(limit)
        self.focus = focus
        self.series: list[float] = []
        self.current = 0.0
        self.peak = 0.0
        self.setMinimumHeight(52)

    def push(self, value: float | None) -> None:
        if value is not None:
            self.current = float(value)
            self.series.append(self.current)
            del self.series[:-self.WINDOW]
            self.peak = max(self.peak, self.current)
        self.update()

    def paintEvent(self, event) -> None:   # noqa: N802
        painter = QtGui.QPainter(self)
        painter.fillRect(self.rect(), QtGui.QColor("#0a0f14"))
        w, h = self.width(), self.height()
        top, bottom, left, right = 16, h - 6, 4, w - 4
        ratio = self.current / self.limit if self.limit > 0 else 0.0
        colour = C_OK if ratio < 0.7 else (C_WARN if ratio < 1.0 else C_BAD)
        font = painter.font(); font.setPointSizeF(7.5); font.setBold(self.focus); painter.setFont(font)
        painter.setPen(QtGui.QColor(colour))
        tag = "★ " if self.focus else ""
        painter.drawText(left, 11, f"{tag}{self.label}  {self.current:5.1f} / {self.limit:.0f} N·m"
                                  f"  ({ratio * 100:.0f}%)")
        # 上限线（红虚线）与 70% 提醒线（黄虚线）
        span = max(self.limit * 1.15, self.peak * 1.1, 1.0)
        for level, color in ((self.limit, "#e05252"), (0.7 * self.limit, "#d6a52f")):
            y = int(round(bottom - (bottom - top) * min(1.0, level / span)))
            pen = QtGui.QPen(QtGui.QColor(color), 1.0); pen.setStyle(QtCore.Qt.DashLine)
            painter.setPen(pen); painter.drawLine(left, y, right, y)
        # 曲线
        if self.series:
            path = QtGui.QPainterPath()
            n = len(self.series)
            for i, value in enumerate(self.series):
                x = left + (right - left) * (i / max(1, n - 1))
                y = bottom - (bottom - top) * min(1.0, value / span)
                path.moveTo(x, y) if i == 0 else path.lineTo(x, y)
            painter.setPen(QtGui.QPen(QtGui.QColor(colour), 1.3))
            painter.drawPath(path)
        painter.end()


class JointEffortGrid(QtWidgets.QWidget):
    """六张单关节力矩小图（2 列 × 3 行）。"""

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        layout = QtWidgets.QGridLayout(self)
        layout.setContentsMargins(2, 2, 2, 2)
        layout.setHorizontalSpacing(6)
        layout.setVerticalSpacing(2)
        self.minis: dict[str, _JointMini] = {}
        for index, (name, label) in enumerate(JOINT_LABELS):
            mini = _JointMini(name, label, JOINT_EFFORT_LIMITS[name],
                              focus=(name == "wrist_1_joint"))
            self.minis[name] = mini
            layout.addWidget(mini, index // 2, index % 2)

    def push(self, values: dict[str, float] | None) -> None:
        for name, mini in self.minis.items():
            mini.push(None if values is None else values.get(name))


class TcpGripLabel(QtWidgets.QLabel):
    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setObjectName("Mono")
        self.setStyleSheet("background:#0a0f14; padding:2px 4px; color:#c2d3e2;")
        self._tcp = None
        self._grip = None
        self._render()

    def set_tcp(self, tcp) -> None:
        self._tcp = tcp
        self._render()

    def set_grip(self, grip) -> None:
        self._grip = grip
        self._render()

    def _render(self) -> None:
        tcp = "—" if self._tcp is None else \
            f"{self._tcp[0]:.3f}  {self._tcp[1]:.3f}  {self._tcp[2]:.3f}"
        grip = "—" if self._grip is None else str(self._grip)
        self.setText(f"TCP   {tcp}\n夹爪  {grip}")


class LogView(QtWidgets.QPlainTextEdit):
    COLORS = {"err": C_BAD, "warn": C_WARN, "ok": C_OK, "info": "#b9c9d8"}

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setReadOnly(True)
        self.setMaximumBlockCount(3000)
        # 长命令按窗口宽度自动换行，不再需要横向拖动查看
        self.setLineWrapMode(QtWidgets.QPlainTextEdit.WidgetWidth)
        self.setWordWrapMode(QtGui.QTextOption.WrapAtWordBoundaryOrAnywhere)
        self.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        self.setVerticalScrollBarPolicy(QtCore.Qt.ScrollBarAsNeeded)

    def append_line(self, line: str, level: str | None = None) -> None:
        if level is None:
            low = line.lower()
            if "error" in low or "failed" in low or "traceback" in low:
                level = "err"
            elif "warn" in low:
                level = "warn"
            elif ": ok" in low or low.strip() == "ok":
                level = "ok"
            else:
                level = "info"
        color = self.COLORS.get(level, C_TEXT)
        self.appendHtml(f'<span style="color:{color}">{line}</span>')


def _effort_limit() -> tuple[float, str]:
    """当前生效的力矩上限：优先按控制器实际负载判定（与执行器同一口径）。"""
    try:
        from set_payload import dashboard_payload
        mass = float(str(dashboard_payload()).split(":")[-1])
        profile = "workpiece" if mass >= 10.0 else "empty"
    except Exception:  # noqa: BLE001
        profile = "workpiece"
    try:
        from execute_assembly_chunks import EFFORT_ABS_LIMIT_NM
        return float(EFFORT_ABS_LIMIT_NM[profile]), profile
    except Exception:  # noqa: BLE001
        return (45.0 if profile == "workpiece" else 25.0), profile


class EffortChart(QtWidgets.QWidget):
    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self._rows: list[tuple[float, float]] = []
        # 2026-12-18（所有者）：实时模式——视觉流程下方显示 Σ|关节力矩| 曲线，
        # 画出上限线并给出"还剩多少余量"，便于盯着 45 N·m 的边界。
        self._live: list[float] = []
        self._limit = 45.0
        self._profile = "workpiece"
        self._peak = 0.0

    def push(self, total: float | None, limit: float = 45.0,
             profile: str = "workpiece") -> None:
        """实时推一个 Σ|effort| 采样（N·m）。"""
        self._limit = float(limit)
        self._profile = profile
        if total is None:
            self.update(); return
        self._live.append(float(total))
        del self._live[:-900]
        self._peak = max(self._peak, float(total))
        self.update()

    def load(self, csv_path: pathlib.Path) -> None:
        rows: list[tuple[float, float]] = []
        if csv_path.exists():
            try:
                with csv_path.open() as handle:
                    for record in csv.DictReader(handle):
                        try:
                            rows.append((float(record["t"]), float(record["fast"])))
                        except (KeyError, ValueError):
                            continue
            except OSError:
                rows = []
        self._rows = rows
        self.update()

    def paintEvent(self, event) -> None:            # noqa: N802
        painter = QtGui.QPainter(self)
        painter.fillRect(self.rect(), QtGui.QColor("#0a0f14"))
        font = painter.font()
        font.setPointSizeF(8.0)
        painter.setFont(font)
        if self._live:
            self._paint_live(painter)
            painter.end()
            return
        font.setPointSizeF(7.5)
        painter.setFont(font)
        if not self._rows:
            painter.setPen(QtGui.QColor("#465866"))
            painter.drawText(self.rect().adjusted(6, 0, 0, 0),
                             QtCore.Qt.AlignVCenter, "无 effort 数据")
            painter.end()
            return
        times = [row[0] for row in self._rows]
        values = [row[1] for row in self._rows]
        span_t = max(1e-6, times[-1] - times[0])
        lo, hi = min(values), max(values)
        span_v = max(1e-6, hi - lo)
        width = self.width() - 12
        height = self.height() - 16
        path = QtGui.QPainterPath()
        for index, (t, v) in enumerate(self._rows):
            x = 6 + width * (t - times[0]) / span_t
            y = 8 + height * (1 - (v - lo) / span_v)
            path.moveTo(x, y) if index == 0 else path.lineTo(x, y)
        painter.setPen(QtGui.QPen(QtGui.QColor(C_ACCENT), 1.4))
        painter.drawPath(path)
        painter.setPen(QtGui.QColor("#5d7284"))
        painter.drawText(6, self.height() - 3, f"{lo:.1f} … {hi:.1f}")
        painter.end()


    def _paint_live(self, painter: QtGui.QPainter) -> None:
        """实时曲线：y 轴 0..max(上限*1.15, 峰值*1.1)，红虚线=上限，右侧余量文字。"""
        width, height = self.width(), self.height()
        left, right, top, bottom = 46, width - 8, 22, height - 16
        current = self._live[-1]
        limit = max(1.0, self._limit)
        span = max(limit * 1.15, self._peak * 1.1)
        # 网格 + 刻度
        painter.setPen(QtGui.QPen(QtGui.QColor("#1f2c39"), 1))
        for frac in (0.0, 0.25, 0.5, 0.75, 1.0):
            y = int(round(bottom - (bottom - top) * frac))
            painter.drawLine(left, y, right, y)
            painter.setPen(QtGui.QColor("#5d7284"))
            painter.drawText(2, int(y) + 4, f"{span * frac:.0f}")
            painter.setPen(QtGui.QPen(QtGui.QColor("#1f2c39"), 1))
        # 上限线
        y_limit = int(round(bottom - (bottom - top) * min(1.0, limit / span)))
        pen = QtGui.QPen(QtGui.QColor("#e05252"), 1.2)
        pen.setStyle(QtCore.Qt.DashLine)
        painter.setPen(pen)
        painter.drawLine(left, y_limit, right, y_limit)
        painter.setPen(QtGui.QColor("#e05252"))
        painter.drawText(left + 4, y_limit - 4, f"上限 {limit:.0f} N·m（{self._profile}）")
        # 曲线
        path = QtGui.QPainterPath()
        n = len(self._live)
        for index, value in enumerate(self._live):
            x = left + (right - left) * (index / max(1, n - 1))
            y = bottom - (bottom - top) * min(1.0, float(value) / span)
            path.moveTo(x, y) if index == 0 else path.lineTo(x, y)
        colour = "#4ec27a" if current < limit * 0.8 else ("#d6a52f" if current < limit else "#e05252")
        painter.setPen(QtGui.QPen(QtGui.QColor(colour), 1.6))
        painter.drawPath(path)
        # 顶部读数：当前 / 余量 / 峰值
        margin = limit - current
        painter.setPen(QtGui.QColor(colour))
        font = painter.font(); font.setPointSizeF(9.0); font.setBold(True); painter.setFont(font)
        painter.drawText(left, 14,
                         f"Σ|τ| = {current:.1f} N·m"
                         f"    余量 {margin:+.1f} N·m"
                         f"    （峰值 {self._peak:.1f}）")


def make_group(title: str, widget: QtWidgets.QWidget) -> QtWidgets.QGroupBox:
    box = QtWidgets.QGroupBox(title)
    layout = QtWidgets.QVBoxLayout(box)
    layout.setContentsMargins(2, 3, 2, 2)
    layout.addWidget(widget)
    return box


def row_height_for(widget: QtWidgets.QWidget, extra: int = 8) -> int:
    """按控件自己的字体算行高，避免把 24/34/78 这类像素值写死。

    字体（或 DPI、--scale）一变，行高跟着变，不会再出现“字被行高裁掉”。
    ensurePolished() 先让 QSS 里的 font-size 生效，否则读到的是默认字体。
    """
    widget.ensurePolished()
    return max(12, widget.fontMetrics().lineSpacing() + extra)


def table_body_height(table: QtWidgets.QTableWidget) -> int:
    """表格表头 + 各行 + 边框所需的高度（用于把表格收紧到内容高度）。"""
    table.ensurePolished()
    header = table.horizontalHeader().sizeHint().height()
    body = sum(table.rowHeight(row) for row in range(table.rowCount()))
    return header + body + 2 * table.frameWidth() + 2


# --------------------------------------------------------------------------- tabs
class SafeTab(QtWidgets.QWidget):
    def __init__(self, probe: bool = True, parent=None) -> None:
        super().__init__(parent)
        self._process: QtCore.QProcess | None = None
        self._started_at = 0.0
        self._probe = probe
        self._current: int | None = None
        self._build()
        if probe:
            self._poller = Poller(parent=self)
            self._poller.result.connect(self._on_status)
            self._poller.start()
        self._timer = QtCore.QTimer(self)
        self._timer.setInterval(500)
        self._timer.timeout.connect(self._tick)
        self._timer.start()
        self._refresh_run_state()

    # ------------------------------------------------------------------ ui
    def _build(self) -> None:
        root = QtWidgets.QVBoxLayout(self)
        root.setContentsMargins(4, 4, 4, 4)
        root.setSpacing(3)

        top = QtWidgets.QHBoxLayout()
        top.setSpacing(4)
        self.chips = {
            "safety": Chip("safety_mode"),
            "robot": Chip("robot_mode"),
            "channels": Chip("反控"),
            "grip": Chip("夹爪"),
        }
        for chip in self.chips.values():
            top.addWidget(chip, 1)
        self.btn_start = QtWidgets.QPushButton("开始示教")
        self.btn_start.setProperty("role", "go")
        self.btn_start.setToolTip("bash scripts/resume_teaching.sh")
        self.btn_start.clicked.connect(self._start)
        self.btn_resume = QtWidgets.QPushButton("续跑")
        self.btn_resume.setToolTip("只续跑，不重启驱动栈")
        self.btn_resume.clicked.connect(self._resume)
        self.btn_abort = QtWidgets.QPushButton("中止")
        self.btn_abort.setProperty("role", "stop")
        self.btn_abort.setEnabled(False)
        self.btn_abort.clicked.connect(self._abort)
        for button in (self.btn_start, self.btn_resume, self.btn_abort):
            button.setFixedWidth(92)
            top.addWidget(button, 0)

        # 相机：RVS 与 ROS 相机互斥，这里只负责启动/停止/查看状态
        self.btn_camera = QtWidgets.QPushButton("相机 ▾")
        self.btn_camera.setFixedWidth(76)
        self.btn_camera.setToolTip("启动/停止 Percipio 相机（与 RVS 互斥）")
        menu = QtWidgets.QMenu(self.btn_camera)
        menu.addAction("启动（fast，无深度）", lambda: self._camera("fast"))
        menu.addAction("启动（modeling，1280x960）", lambda: self._camera("modeling"))
        menu.addAction("停止", lambda: self._camera("stop"))
        menu.addSeparator()
        menu.addAction("状态", lambda: self._camera("status"))
        self.btn_camera.setMenu(menu)
        top.addWidget(self.btn_camera, 0)

        # 效率模式的两个 RViz：一个看碰撞与规划，一个看点云（与示教模式的 RViz 分开）
        self.btn_rviz = QtWidgets.QPushButton("RViz ▾")
        self.btn_rviz.setFixedWidth(76)
        self.btn_rviz.setToolTip("效率模式观察用 RViz：碰撞/规划 与 点云 分开打开")
        rviz_menu = QtWidgets.QMenu(self.btn_rviz)
        rviz_menu.addAction("碰撞与规划", lambda: self._rviz("planning"))
        rviz_menu.addAction("点云", lambda: self._rviz("cloud"))
        rviz_menu.addSeparator()
        rviz_menu.addAction("两个都开", lambda: self._rviz("both"))
        self.btn_rviz.setMenu(rviz_menu)
        top.addWidget(self.btn_rviz, 0)
        root.addLayout(top)

        splitter = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        splitter.setHandleWidth(4)
        splitter.addWidget(self._build_left())
        splitter.addWidget(self._build_right())
        splitter.addWidget(self._build_camera_column())
        splitter.setStretchFactor(0, 24)
        splitter.setStretchFactor(1, 30)
        splitter.setStretchFactor(2, 46)
        splitter.setSizes([460, 580, 900])
        root.addWidget(splitter, 1)

    def _build_left(self) -> QtWidgets.QWidget:
        panel = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(panel)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(3)

        self.stage_table = StageTable()
        stage_box = make_group("阶段", self.stage_table)
        stage_box.setFixedHeight(self.stage_table.height() + 22)
        layout.addWidget(stage_box, 0)

        self.state_label = QtWidgets.QLabel("空闲")
        self.state_label.setObjectName("Mono")
        self.resume_label = QtWidgets.QLabel("")
        self.resume_label.setObjectName("Cap")
        info = QtWidgets.QWidget()
        info_layout = QtWidgets.QHBoxLayout(info)
        info_layout.setContentsMargins(2, 0, 2, 0)
        info_layout.addWidget(self.state_label, 0)
        info_layout.addStretch(1)
        info_layout.addWidget(self.resume_label, 0)
        layout.addWidget(info, 0)

        self.log = LogView()
        layout.addWidget(make_group("日志", self.log), 2)
        return panel

    def _build_right(self) -> QtWidgets.QWidget:
        """中列：力矩(整行) / 六维力(整行) / [TCP+夹爪控制] | [关键数值] / [采集伸到底] | [3D+摘要]。"""
        panel = QtWidgets.QWidget()
        outer = QtWidgets.QVBoxLayout(panel)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(3)

        self.effort_bars = EffortBars()
        self.effort_bars.setFixedHeight(150)
        effort_box = make_group("关节力矩 N·m（满量程 60）", self.effort_bars)
        effort_box.setFixedHeight(178)
        outer.addWidget(effort_box, 0)

        self.wrench = WrenchChart()
        self.wrench.setFixedHeight(150)          # 与关节力矩同高
        wrench_box = make_group("六维力（未安装）", self.wrench)
        wrench_box.setFixedHeight(178)
        outer.addWidget(wrench_box, 0)

        # 下半部分：左右两列
        lower = QtWidgets.QWidget()
        lower_layout = QtWidgets.QHBoxLayout(lower)
        lower_layout.setContentsMargins(0, 0, 0, 0)
        lower_layout.setSpacing(3)

        left_column = QtWidgets.QVBoxLayout()
        left_column.setSpacing(3)
        self.tcp_label = TcpGripLabel()
        self.tcp_label.setFixedHeight(52)
        left_column.addWidget(make_group("TCP / 夹爪", self.tcp_label), 0)

        gripper_box = QtWidgets.QGroupBox("夹爪控制")
        gripper_layout = QtWidgets.QVBoxLayout(gripper_box)
        gripper_layout.setContentsMargins(8, 4, 8, 4)
        gripper_layout.setSpacing(3)
        self.gripper_label = QtWidgets.QLabel("位置 — · 状态 —")
        self.gripper_label.setObjectName("Mono")
        gripper_layout.addWidget(self.gripper_label)
        gripper_buttons = QtWidgets.QGridLayout()
        gripper_buttons.setSpacing(3)
        for index, (text, command) in enumerate((("状态", "status"), ("初始化", "init"),
                                                 ("张开", "release"), ("闭合", "grip"))):
            button = QtWidgets.QPushButton(text)
            button.setFixedHeight(28)
            button.clicked.connect(lambda _checked=False, c=command: self._gripper(c))
            gripper_buttons.addWidget(button, index // 2, index % 2)
        gripper_layout.addLayout(gripper_buttons)
        gripper_box.setFixedHeight(112)
        left_column.addWidget(gripper_box, 0)

        self.captures = QtWidgets.QTableWidget(0, 4)
        self.captures.setHorizontalHeaderLabels(["命令", "fitness", "z m", "时间"])
        self.captures.verticalHeader().setVisible(False)
        self.captures.setShowGrid(False)
        self.captures.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.captures.verticalHeader().setDefaultSectionSize(row_height_for(self.captures, 8))
        header = self.captures.horizontalHeader()
        header.setStretchLastSection(True)
        for column, width in {0: 46, 1: 66, 2: 60}.items():
            header.setSectionResizeMode(column, QtWidgets.QHeaderView.Fixed)
            self.captures.setColumnWidth(column, width)
        left_column.addWidget(make_group("最近采集", self.captures), 1)
        lower_layout.addLayout(left_column, 1)

        right_column = QtWidgets.QVBoxLayout()
        right_column.setSpacing(3)
        key_box = QtWidgets.QGroupBox("关键数值")
        key_grid = QtWidgets.QGridLayout(key_box)
        key_grid.setContentsMargins(8, 4, 8, 4)
        key_grid.setHorizontalSpacing(8)
        key_grid.setVerticalSpacing(2)
        self.key_labels: dict[str, QtWidgets.QLabel] = {}
        for row, name in enumerate(("T1 fitness", "T3 fitness", "最近采集", "上次阶段",
                                    "反控", "当前阶段", "相机", "RViz", "分支", "提交")):
            label = QtWidgets.QLabel(name)
            label.setObjectName("Cap")
            value = QtWidgets.QLabel("—")
            value.setObjectName("Mono")
            self.key_labels[name] = value
            key_grid.addWidget(label, row, 0)
            key_grid.addWidget(value, row, 1)
        key_grid.setColumnStretch(1, 1)
        key_box.setFixedHeight(268)
        right_column.addWidget(key_box, 0)

        self.status_card = RvizStatusCard(probe=self._probe)
        self.status_card.open_rviz.connect(self._open_rviz)
        self.status_card.diagnose.connect(self._diagnose_scene)
        if self._probe:
            self.status_card._worker.frame.connect(
                lambda payload: self._on_telemetry(payload))
        status_box = make_group("3D 状态（RViz）", self.status_card)
        status_box.setFixedHeight(206)
        right_column.addWidget(status_box, 0)

        # 长信息栏：最近一次运行摘要（放得下就多写几行）
        self.summary = LogView()
        right_column.addWidget(make_group("最近一次运行", self.summary), 1)
        lower_layout.addLayout(right_column, 1)

        outer.addWidget(lower, 1)
        return panel

    def _build_camera_column(self) -> QtWidgets.QWidget:
        """右列：相机整列高（原始像素 1:1）+ 最近采集 + 3D 状态。"""
        panel = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(panel)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(3)

        self.camera = CameraView(probe=self._probe, node_suffix="safety")
        camera_group = make_group("相机（1:1 原始像素）", self.camera)
        # 所有者要求：安全页把相机区域缩小，右下角那段留空（暂时不填充东西）
        camera_group.setFixedHeight(660)
        layout.addWidget(camera_group, 0)
        layout.addStretch(1)
        return panel

    # --------------------------------------------------------------- actions
    def _spawn(self, args: Sequence[str]) -> None:
        if self._process is not None:
            self.log.append_line("已有进程在运行", "warn")
            return
        self.log.append_line("$ " + " ".join(args), "info")
        self.stage_table.reset()
        self._current = None
        process = QtCore.QProcess(self)
        process.setWorkingDirectory(str(REPO))
        process.setProcessChannelMode(QtCore.QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(self._drain)
        process.finished.connect(self._finished)
        process.start(args[0], list(args[1:]))
        self._process = process
        self._started_at = time.time()
        self.btn_abort.setEnabled(True)
        self.btn_start.setEnabled(False)
        self.btn_resume.setEnabled(False)

    def _drain(self) -> None:
        if self._process is None:
            return
        text = bytes(self._process.readAllStandardOutput()).decode("utf-8", "replace")
        for line in text.splitlines():
            self.log.append_line(line)
            self._parse(line)

    def _parse(self, line: str) -> None:
        match = re.match(r"^\[(\d+)\]", line.strip())
        if match:
            number = int(match.group(1))
            if number in dict(STAGES):
                self._current = number
                self.stage_table.mark_current(number)

        done = re.match(r"^\s+(.+?):\s*(OK|FAILED)", line)
        if done and self._current is not None:
            self.stage_table.set_stage(
                self._current, "ok" if done.group(2) == "OK" else "bad")

    def _finished(self, code: int, status) -> None:
        self.log.append_line(f"[面板] 进程结束 code={code}", "ok" if code == 0 else "err")
        self._process = None
        self.btn_abort.setEnabled(False)
        self.btn_start.setEnabled(True)
        self.btn_resume.setEnabled(True)
        self._refresh_run_state()

    def _gripper(self, command: str) -> None:
        """夹爪控制：调用 scripts/teaching/gripper.py，输出进日志。"""
        script = REPO / "scripts" / "teaching" / "gripper.py"
        self.log.append_line(f"$ python3 {script.name} {command}", "info")
        process = QtCore.QProcess(self)
        process.setWorkingDirectory(str(REPO))
        process.setProcessChannelMode(QtCore.QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(
            lambda: [self.log.append_line(line) for line in
                     bytes(process.readAllStandardOutput()).decode("utf-8", "replace").splitlines()])
        process.finished.connect(
            lambda code, _status: self.log.append_line(
                f"[夹爪] {command} 结束 code={code}", "ok" if code == 0 else "err"))
        process.start(sys.executable, [str(script), command])

    def _rviz(self, mode: str) -> None:
        """打开效率模式的 RViz（独立进程，不阻塞面板）。"""
        command = ["bash", str(REPO / "scripts" / "rviz_efficiency.sh"), f"--{mode}"]
        self.log.append_line("$ " + " ".join(command), "info")
        process = QtCore.QProcess(self)
        process.setWorkingDirectory(str(REPO))
        process.setProcessChannelMode(QtCore.QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(
            lambda: [self.log.append_line(line) for line in
                     bytes(process.readAllStandardOutput()).decode("utf-8", "replace").splitlines()])
        process.finished.connect(lambda code, _status: self.log.append_line(
            f"[rviz] {mode} 结束 code={code}", "ok" if code == 0 else "err"))
        process.start(command[0], command[1:])

    def _camera(self, action: str) -> None:
        """在后台跑 camera_mode.py（子进程），输出进日志，不阻塞界面。"""
        command = [sys.executable, str(REPO / "scripts" / "camera_mode.py"), action]
        self.log.append_line("$ " + " ".join(command), "info")
        process = QtCore.QProcess(self)
        process.setWorkingDirectory(str(REPO))
        process.setProcessChannelMode(QtCore.QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(
            lambda: [self.log.append_line(line) for line in
                     bytes(process.readAllStandardOutput()).decode("utf-8", "replace").splitlines()])
        process.finished.connect(lambda code, _status: self.log.append_line(
            f"[相机] {action} 结束 code={code}", "ok" if code == 0 else "err"))
        process.start(command[0], command[1:])

    def _diagnose_scene(self) -> None:
        """把 3D 四个数据源的真实状态打到日志里（每项都是 ros2 命令，失败不影响界面）。"""
        checks = (
            ("/joint_states", ["ros2", "topic", "info", "/joint_states"]),
            ("/compute_fk", ["ros2", "service", "list"]),
            ("点云 /sensors/camera/points",
             ["ros2", "topic", "info", "/sensors/camera/points"]),
            ("/robot_description", ["ros2", "topic", "info", "/robot_description"]),
        )
        self.log.append_line("[诊断] 开始检查 3D 数据源", "info")
        for label, command in checks:
            code, text = run_cmd(command, timeout=8.0)
            if code != 0:
                self.log.append_line(f"[诊断] {label}: 命令失败（ROS 未启动？）", "err")
                continue
            if label == "/compute_fk":
                hit = "/compute_fk" in text
                self.log.append_line(
                    f"[诊断] /compute_fk: {'可用' if hit else '缺失（move_group 未运行）'}",
                    "ok" if hit else "warn")
                continue
            publishers = re.search(r"Publisher count:\s*(\d+)", text)
            subscribers = re.search(r"Subscription count:\s*(\d+)", text)
            count = publishers.group(1) if publishers else "?"
            subs = subscribers.group(1) if subscribers else "?"
            level = "ok" if count not in ("0", "?") else "warn"
            self.log.append_line(f"[诊断] {label}: 发布者 {count} / 订阅者 {subs}", level)

    def _open_rviz(self) -> None:
        """在本面板之外打开标准 RViz（同一份 MoveIt 显示配置）。"""
        QtCore.QProcess.startDetached(
            "bash", [str(REPO / "scripts" / "open_rviz.sh")], str(REPO))
        self.log.append_line("[面板] 已请求打开 RViz（scripts/open_rviz.sh）", "info")

    def _start(self) -> None:
        self._spawn(["bash", str(RESUME)])

    def _resume(self) -> None:
        self._spawn(["bash", str(RESUME), "--no-restart"])

    def _abort(self) -> None:
        if self._process is None:
            return
        try:
            os.kill(int(self._process.processId()), signal.SIGINT)
            self.log.append_line("[面板] 已发送 SIGINT", "warn")
        except OSError as exc:
            self.log.append_line(f"[面板] 中止失败：{exc}", "err")

    # ---------------------------------------------------------------- update
    def _on_status(self, payload: dict) -> None:
        safety = payload.get("safety")
        level = "ok" if safety == 1 else ("warn" if safety in (2, 4, 5) else "bad")
        self.chips["safety"].set_value(level, "—" if safety is None else str(safety))
        robot = payload.get("robot")
        level = "ok" if robot == 7 else "bad"
        self.chips["robot"].set_value(level, "—" if robot is None else str(robot))
        channels = payload.get("channels", 0)
        self.chips["channels"].set_value(
            "ok" if channels >= 3 else ("warn" if channels else "bad"), f"{channels}/3")

    def _on_telemetry(self, payload: dict) -> None:
        efforts = payload.get("efforts") or {}
        if efforts:
            self.effort_bars.set_efforts(efforts)
        tcp = payload.get("tcp")
        if tcp is not None:
            self.tcp_label.set_tcp(tcp)

    def _capture_entries(self) -> list[tuple[pathlib.Path, dict, float]]:
        """最近 40 个 RVS 采集记录（路径/内容/修改时间），带 2 s 缓存。

        安全页 `_tick` 是 500 ms；`runtime/rvs_teaching` 里现在有约 190 个 json，
        原来的实现每 500 ms 重新 glob + stat + 读取 40 个文件。缓存后实际扫描
        降到 0.5 Hz，界面刷新仍按原节奏执行。
        """
        now = time.time()
        cache = getattr(self, "_captures_cache", None)
        if cache is not None and now - cache["at"] < 2.0:
            return cache["entries"]
        folder = REPO / "runtime" / "rvs_teaching"
        candidates: list[pathlib.Path] = []
        if folder.is_dir():
            try:
                candidates = sorted(folder.glob("*.json"),
                                    key=lambda q: q.stat().st_mtime)[-40:]
            except OSError:
                candidates = []
        entries: list[tuple[pathlib.Path, dict, float]] = []
        for path in candidates:
            try:
                data = json.loads(path.read_text())
                stamp = path.stat().st_mtime
            except (OSError, json.JSONDecodeError):
                continue
            entries.append((path, data, stamp))
        self._captures_cache = {"at": now, "entries": entries}
        return entries

    def _refresh_captures(self) -> None:
        entries = self._capture_entries()
        self.captures.setRowCount(0)
        shown = 0
        for path, data, stamp in reversed(entries):
            # 目录里还混着手工记录与历史文件；只展示真正的 RVS 采集
            if data.get("command") not in ("T0", "T1", "T2", "T3"):
                continue
            if shown >= 16:
                break
            shown += 1
            row = self.captures.rowCount()
            self.captures.insertRow(row)
            position = data.get("position") or [0, 0, 0]
            fitness = data.get("fitness")
            command = str(data.get("command"))
            limit = {"T1": 0.9, "T3": 0.9, "T2": 0.8, "T0": 0.8}.get(command, 0.8)
            values = [command,
                      "—" if fitness is None else f"{fitness:.3f}",
                      f"{position[2]:.3f}" if len(position) > 2 else "—",
                      time.strftime("%H:%M:%S", time.localtime(stamp))]
            for column, text in enumerate(values):
                item = QtWidgets.QTableWidgetItem(text)
                item.setTextAlignment(
                    QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter if column
                    else QtCore.Qt.AlignLeft | QtCore.Qt.AlignVCenter)
                if column == 1 and fitness is not None:
                    item.setForeground(QtGui.QColor(
                        C_OK if fitness >= limit else C_WARN))
                self.captures.setItem(row, column, item)

    def _refresh_session(self) -> None:
        """会话卡：分支 / 最近提交 / 配置 / 工作目录（只读信息，一次算好缓存）。"""
        if getattr(self, "_session_cache", None) is not None:
            return
        branch, commit, stamp = "—", "—", "—"
        try:
            branch = subprocess.run(["git", "rev-parse", "--abbrev-ref", "HEAD"],
                                    cwd=str(REPO), capture_output=True, text=True,
                                    timeout=4).stdout.strip() or "—"
            log = subprocess.run(["git", "log", "-1", "--format=%h %s"],
                                 cwd=str(REPO), capture_output=True, text=True,
                                 timeout=4).stdout.strip()
            commit = log.split(" ", 1)[0] if log else "—"
            stamp = log.split(" ", 1)[1][:28] if " " in log else "—"
        except (OSError, subprocess.SubprocessError):
            pass
        self._set_key("分支", branch)
        self._set_key("提交", f"{commit} · {stamp}")
        self._session_cache = True

    def _set_key(self, name: str, text: str) -> None:
        """安全写入"关键数值"卡：键不存在时忽略而不是抛 KeyError。

        2026-11-19：`_refresh_keys` 曾写入从未注册的 "界面" 键，每 500 ms 抛一次异常，
        把 `_tick` 后半段（会话信息、采集表、状态行）全部卡死。缺键不再能让刷新崩掉。
        """
        label = self.key_labels.get(name)
        if label is not None:
            label.setText(text)

    def _refresh_keys(self) -> None:
        """用最新采集与运行状态填充关键数值卡（无数据时显示 —）。"""
        newest: dict[str, tuple[float, dict]] = {}
        # 与下方采集表共用 2 s 缓存，避免每 500 ms 重读约 190 个 json。
        for _path, data, stamp in self._capture_entries():
            command = data.get("command")
            if command and (command not in newest or stamp > newest[command][0]):
                newest[command] = (stamp, data)
        for command, name in (("T1", "T1 fitness"), ("T3", "T3 fitness")):
            entry = newest.get(command)
            if entry and entry[1].get("fitness") is not None:
                self.key_labels[name].setText(f"{entry[1]['fitness']:.3f}")
            else:
                self.key_labels[name].setText("—")
        if newest:
            stamp = max(value[0] for value in newest.values())
            self._set_key("最近采集", 
                time.strftime("%H:%M:%S", time.localtime(stamp)))
        state = read_run_state()
        self._set_key("上次阶段", str(state.get("last_phase") or "—"))
        self._set_key("反控", self.chips["channels"].value.text())
        self._set_key("当前阶段", 
            str(self._current) if self._current is not None else "—")
        ready = sum(1 for row in self.status_card.rows.values()
                    if row.value.text() not in ("—", "缺失", "move_group 未运行"))
        self._set_key("相机", 
            "在线" if self.status_card.rows["cloud"].value.text().endswith("帧/秒") else "未就绪")
        self._set_key("RViz", f"{ready}/4 就绪")
        self._refresh_session()

    def _tick(self) -> None:
        self._refresh_keys()
        self._refresh_captures()
        if self._process is None:
            self.state_label.setText("空闲")
            return
        elapsed = time.time() - self._started_at
        self.state_label.setText(f"运行 {elapsed:6.1f}s  pid={self._process.processId()}")

    def _refresh_run_state(self) -> None:
        state = read_run_state()
        last = state.get("last_phase")
        start = state.get("resume_start_from")
        stamp = (state.get("stamp") or "")[11:19]
        self.resume_label.setText(f"上次 {last} → {start}  {stamp}" if last else "")


class VisionPipelineView(QtWidgets.QWidget):
    """视觉流程"摊开"视图：把每个算法步骤的输入/输出/状态/耗时列出来。

    数据来自 /vision_stage（measure_object 每个阶段发一条 JSON）。
    目的：让视觉不再是黑盒——能直接看到"现在走到哪一步、这一步吃进去什么、吐出来什么"。
    """

    STAGES = [
        ("capture", "① 采集", "组数×帧数", "帧数/分辨率"),
        ("segment", "② 分割", "原始点云", "剔桌面/高度过滤/球裁后点数"),
        ("planes", "③ 平面", "工件点云", "平面数/内点数/是否正交"),
        ("register", "④ 配准", "平面 + CAD", "选解/扶手分/覆盖率"),
        ("gate", "⑤ 质量门", "各组位姿", "判定/重复性/中心"),
    ]

    stage_received = QtCore.pyqtSignal(dict)

    def __init__(self, probe: bool = True, parent=None) -> None:
        super().__init__(parent)
        self._stop = False
        self._probe = probe
        self.stage_received.connect(self.on_stage)
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        # 2026-12-18（所有者要求）：在"输出"和"耗时"之间加"更新时间"，
        # 这样每行指标最后一次刷新是什么时候一目了然（旧数据不会伪装成实时）。
        self.table = QtWidgets.QTableWidget(len(self.STAGES), 6)
        self.table.setHorizontalHeaderLabels(["步骤", "状态", "输入", "输出", "更新", "耗时"])
        self.table.setWordWrap(True)
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.table.setShowGrid(False)
        # 2026-12-18：六列在窄窗口下会超出宽度，改为按需横向滚动 + 省略号，
        # 不再像以前那样把"耗时/更新"悄悄裁掉（看起来像少了一列）。
        self.table.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAsNeeded)
        self.table.setTextElideMode(QtCore.Qt.ElideRight)
        self.table.setVerticalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        header = self.table.horizontalHeader()
        header.setStretchLastSection(False)
        # 2026-11-19：状态列以前固定 70 px 且占位符只有"待"两个字，看起来像被裁掉。
        # 现在按字体量出最长的状态词，占位符也写成完整词"待执行"。
        fm = self.table.fontMetrics()
        status_width = max(fm.horizontalAdvance(text) for text in
                           ("待执行", "运行中", "通过", "拒绝", "退化", "可疑")) + 24
        # 2026-12-18：加了"更新时间"后总宽超出分组宽度，"耗时"被挤没了。
        # 收窄固定列，把剩余宽度留给"输出"（Stretch），六列都可见。
        header.setMinimumSectionSize(34)
        status_width = min(status_width, 74)
        for column, width in ((0, 88), (1, status_width), (2, 106)):
            header.setSectionResizeMode(column, QtWidgets.QHeaderView.Fixed)
            self.table.setColumnWidth(column, width)
        header.setSectionResizeMode(3, QtWidgets.QHeaderView.Interactive)
        self.table.setColumnWidth(3, 210)
        for fixed_column, width in ((4, 66), (5, 58)):
            header.setSectionResizeMode(fixed_column, QtWidgets.QHeaderView.Fixed)
            self.table.setColumnWidth(fixed_column, width)
        # 表头与单元格用同一套对齐，避免"表头居中、数值靠左"看起来错位。
        for column, align in ((0, QtCore.Qt.AlignLeft), (1, QtCore.Qt.AlignLeft),
                              (2, QtCore.Qt.AlignLeft), (3, QtCore.Qt.AlignLeft),
                              (4, QtCore.Qt.AlignRight), (5, QtCore.Qt.AlignRight)):
            item = self.table.horizontalHeaderItem(column)
            if item is not None:
                item.setTextAlignment(align | QtCore.Qt.AlignVCenter)
        self._started: dict[str, float] = {}
        self._last_update: dict[int, float] = {}
        self._cell_align = {0: QtCore.Qt.AlignLeft, 1: QtCore.Qt.AlignLeft,
                            2: QtCore.Qt.AlignLeft, 3: QtCore.Qt.AlignLeft,
                            4: QtCore.Qt.AlignRight, 5: QtCore.Qt.AlignRight}
        for row, (key, label, _in, _out) in enumerate(self.STAGES):
            for column, text in ((0, label), (1, "待执行"), (2, "—"), (3, "—"),
                                 (4, "—"), (5, "—")):
                item = QtWidgets.QTableWidgetItem(text)
                item.setTextAlignment(self._cell_align[column] | QtCore.Qt.AlignVCenter)
                self.table.setItem(row, column, item)
        self._viewport_width = 0
        self._fixed_cols = {0: 88, 1: status_width, 4: 62, 5: 58}
        self._autosize_rows()
        # 每 10 s 把超过 120 s 没刷新的行标成"（旧）"，避免旧数据看着像实时
        self._stale_timer = QtCore.QTimer(self)
        self._stale_timer.timeout.connect(self._mark_stale)
        self._stale_timer.start(10000)
        QtCore.QTimer.singleShot(0, lambda: self._fit_columns(self.table.viewport().width()))
        layout.addWidget(self.table, 1)
        # 只有真正带 ROS 的实例才起订阅线程：--no-probe / 截图模式不连 ROS，
        # 否则退出时会因为没有 rclpy 上下文而崩溃。
        if self._probe:
            self._thread = threading.Thread(target=self._ros_loop, daemon=True)
            self._thread.start()

    def _ros_loop(self) -> None:
        """订阅 /vision_stage：measure_object 每完成一步就发一条 JSON。"""
        try:
            import rclpy
            from rclpy.node import Node
            from std_msgs.msg import String
            from panel_status import SPIN_LOCK
            if not rclpy.ok():
                rclpy.init(args=None)
            node = rclpy.create_node("vision_pipeline_view")
            node.create_subscription(
                String, "/vision_stage",
                lambda msg: self.stage_received.emit(json.loads(msg.data or "{}")), 10)
            while not self._stop and rclpy.ok():
                with SPIN_LOCK:
                    rclpy.spin_once(node, timeout_sec=0.1)
        except Exception:  # noqa: BLE001 - 没有 ROS 时保持空白即可
            return

    def stop(self) -> None:
        self._stop = True

    def _autosize_rows(self) -> None:
        """按字体与列宽计算每行真正需要的高度，并把表格收紧到内容高度。

        之前行高写死 78：字体/DPI 一变，3 行以上就被裁；同时容器比内容高
        570 px，留白又太多。这里让行高跟着 QFontMetrics 和列宽走。
        """
        table = self.table
        table.ensurePolished()
        fm = table.fontMetrics()
        line = fm.lineSpacing()
        for row in range(table.rowCount()):
            # 至少留出两行文本的高度（流程表的输入/输出经常折成 2 行），
            # 内容真需要更多行时再按 QFontMetrics 的结果加高。
            need = 2 * line + 12
            for column in range(table.columnCount()):
                item = table.item(row, column)
                if item is None:
                    continue
                avail = max(24, table.columnWidth(column) - 10)
                rect = fm.boundingRect(QtCore.QRect(0, 0, avail, 10000),
                                       QtCore.Qt.TextWordWrap, item.text())
                need = max(need, rect.height() + 10)
            table.setRowHeight(row, need)
        height = table_body_height(table)
        if table.height() != height:
            table.setFixedHeight(height)
            self.updateGeometry()

    def _fit_columns(self, viewport: int) -> None:
        """把可用宽度分给"输入/输出"两列：窗口宽就都撑开，窄就各留最少 70 px。

        以前"输出"用 Stretch，六列在窄窗口下会把"更新/耗时"挤出可视区（看起来
        像少了一列）。现在按实际视口分配，必要时才出现横向滚动条。
        """
        header = self.table.horizontalHeader()
        fixed_total = sum(self._fixed_cols.values())
        remaining = max(0, viewport - fixed_total - 6)
        # 2026-12-18（所有者）：把"更新"往左挪——不给"输入/输出"吃满整行，
        # 各设上限，避免"输出 ↔ 更新"之间留一大段空白、更新和耗时挤在一起。
        first = max(70, min(132, int(remaining * 0.40)))
        second = max(70, min(182, remaining - first))
        for column, width in ((2, first), (3, second)):
            header.setSectionResizeMode(column, QtWidgets.QHeaderView.Fixed)
            self.table.setColumnWidth(column, width)

    def _mark_stale(self) -> None:
        """把长期未更新的行标成"（旧）"，提醒这是上一次运行的残留数据。"""
        now = time.time()
        for index, stamp in list(self._last_update.items()):
            if now - stamp <= 120.0:
                continue
            item = self.table.item(index, 4)
            if item is None:
                continue
            text = time.strftime("%H:%M:%S", time.localtime(stamp))
            if "旧" not in item.text():
                item.setText(text + "（旧）")
                item.setForeground(QtGui.QColor(C_WARN))

    def resizeEvent(self, event) -> None:            # noqa: N802
        super().resizeEvent(event)
        width = self.table.viewport().width()
        if width != self._viewport_width:
            self._viewport_width = width
            self._fit_columns(width)
            # 列宽/行高都要等布局完成后再算，否则拿到的还是 sizeHint 宽度。
            QtCore.QTimer.singleShot(0, lambda: self._fit_columns(self.table.viewport().width()))
            QtCore.QTimer.singleShot(0, self._autosize_rows)

    def reset(self) -> None:
        for row in range(self.table.rowCount()):
            self.table.item(row, 1).setText("待执行")
            self.table.item(row, 2).setText("—")
            self.table.item(row, 3).setText("—")
            self.table.item(row, 4).setText("—")
            self.table.item(row, 5).setText("—")
        self._started.clear()
        self._last_update.clear()
        self._autosize_rows()

    def on_stage(self, payload: dict) -> None:
        stage = str(payload.get("stage") or "")
        index = next((i for i, (key, *_rest) in enumerate(self.STAGES) if key == stage), None)
        if index is None:
            return
        now = time.time()
        started = self._started.setdefault(stage, now)
        elapsed = now - started
        _key, _label, input_hint, output_hint = self.STAGES[index]
        detail_in = []
        detail_out = []
        if stage == "segment":
            detail_in.append(f"{payload.get('points', '?')} 点")
            detail_out.append(f"外形 {payload.get('extent_mm')}")
            status = "OK"
        elif stage == "planes":
            detail_in.append(f"{payload.get('planes', '?')} 个面")
            detail_out.append(f"内点 {payload.get('inliers')}")
            detail_out.append("正交三面" if payload.get("orthogonal_triple") else "退化")
            status = "OK" if payload.get("orthogonal_triple") else "退化"
        elif stage == "register":
            detail_in.append("多起点 + CAD")
            detail_out.append(f"{payload.get('chosen')} 扶手 {payload.get('handle_score')}")
            detail_out.append(f"整体 {payload.get('overall')}")
            status = "OK" if payload.get("valid") else "可疑"
        elif stage == "gate":
            detail_in.append(f"{payload.get('credible')}/{payload.get('group_total')} 组")
            detail_out.append(f"{payload.get('verdict')} 覆盖 {payload.get('coverage')}")
            detail_out.append(f"{payload.get('translation_mm')} mm / "
                              f"{payload.get('rotation_deg')}°")
            status = "通过" if payload.get("verdict") == "OK" else "拒绝"
        else:
            status = "OK"
        colour = {"OK": C_OK, "通过": C_OK, "退化": C_WARN, "可疑": C_WARN,
                  "拒绝": C_BAD}.get(status, C_TEXT)
        self.table.item(index, 1).setText(status)
        self.table.item(index, 1).setForeground(QtGui.QColor(colour))
        text_in = " / ".join(detail_in) or input_hint
        text_out = " / ".join(detail_out) or output_hint
        self.table.item(index, 2).setText(text_in)
        self.table.item(index, 2).setToolTip(text_in)
        self.table.item(index, 3).setText(text_out)
        self.table.item(index, 3).setToolTip(text_out)
        self._last_update[index] = now
        item_ts = self.table.item(index, 4)
        item_ts.setText(time.strftime("%H:%M:%S", time.localtime(now)))
        item_ts.setForeground(QtGui.QColor(C_TEXT))      # 刷新过 = 正常色
        self.table.item(index, 5).setText(f"{elapsed:.1f} s")
        self._autosize_rows()


class VisionDataBox(QtWidgets.QGroupBox):
    """右上角的"视觉实验数据"：读 runtime/measurements/*.json，展示两类目标的测量结果。

    放什么（按调试时的顺序）：
      判定 / 覆盖率 / 组数(可信-退化) / 平移重复性 / 旋转重复性 / 中心坐标 / 更新时间
    这些正是 measure_object 的质量门指标，看板上一眼就能判断"这次测得准不准"。
    """

    TARGETS = (
        ("工件", REPO / "runtime" / "measurements" / "workpiece_latest.json"),
        ("插槽", REPO / "runtime" / "measurements" / "slot_latest.json"),
    )
    ROWS = ("判定", "覆盖率", "组数(可信/退化)", "平移重复性", "旋转重复性", "中心 (mm)", "更新时间")

    def __init__(self, compact: bool = False, parent=None) -> None:
        super().__init__("视觉实验数据", parent)
        self._compact = compact
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(6, 4, 6, 4)
        self.table = QtWidgets.QTableWidget(len(self.ROWS), 3)
        self.table.setHorizontalHeaderLabels(["指标", "工件", "插槽"])
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.table.setShowGrid(False)
        self.table.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        self.table.setVerticalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        header = self.table.horizontalHeader()
        header.setStretchLastSection(False)
        header.setSectionResizeMode(0, QtWidgets.QHeaderView.Fixed)
        self.table.setColumnWidth(0, 190)
        header.setSectionResizeMode(1, QtWidgets.QHeaderView.Stretch)
        header.setSectionResizeMode(2, QtWidgets.QHeaderView.Stretch)
        for column in range(3):
            item = self.table.horizontalHeaderItem(column)
            if item is not None:
                item.setTextAlignment(QtCore.Qt.AlignLeft | QtCore.Qt.AlignVCenter)
        self._row_h = row_height_for(self.table, 12)
        self.table.verticalHeader().setMinimumSectionSize(self._row_h)
        for row, name in enumerate(self.ROWS):
            self.table.setItem(row, 0, QtWidgets.QTableWidgetItem(name))
            self.table.setItem(row, 1, QtWidgets.QTableWidgetItem("—"))
            self.table.setItem(row, 2, QtWidgets.QTableWidgetItem("—"))
            self.table.setRowHeight(row, self._row_h)
        # 表格收紧到内容高度：外层只占需要的空间，剩余高度留给“动态伸缩区”。
        self.table.setFixedHeight(table_body_height(self.table))
        layout.addWidget(self.table)
        self._last = 0.0
        self.refresh()

    @staticmethod
    def _value_or_dash(value, formatter) -> str:
        """None（未采集/字段缺失）显示 —，绝不再把缺失值显示成 0.00。"""
        if value is None:
            return "—"
        try:
            return formatter(value)
        except (TypeError, ValueError):
            return "—"

    def refresh(self) -> None:
        for column, (_label, path) in enumerate(self.TARGETS, start=1):
            data: dict = {}
            try:
                data = json.loads(path.read_text(encoding="utf-8"))
            except (OSError, ValueError):
                data = {}
            if not isinstance(data, dict):
                data = {}
            verdict = str(data.get("verdict") or "—")
            groups = data.get("groups")
            dropped = data.get("degenerate_groups_dropped")
            repeat = data.get("repeatability") or {}
            if not isinstance(repeat, dict):
                repeat = {}
            centre = data.get("pose_base_centre_mm") or []
            values = [
                verdict,
                self._value_or_dash(data.get("coverage_median"),
                                    lambda v: f"{float(v):.3f}"),
                "—" if groups is None else
                f"{int(groups) - int(dropped or 0)}/{int(dropped or 0)}",
                self._value_or_dash(repeat.get("translation_mm"),
                                    lambda v: f"{float(v):.2f} mm"),
                self._value_or_dash(repeat.get("rotation_deg"),
                                    lambda v: f"{float(v):.2f}°"),
                ", ".join(f"{float(v):.1f}" for v in centre) if centre else "—",
                time.strftime("%H:%M:%S", time.localtime(path.stat().st_mtime))
                if path.exists() else "—",
            ]
            for row, text in enumerate(values):
                item = self.table.item(row, column)
                if item is None:
                    item = QtWidgets.QTableWidgetItem()
                    self.table.setItem(row, column, item)
                item.setText(text)
                if row == 0:
                    level = "#3ec98a" if verdict == "OK" else (
                        "#d6a52f" if verdict == "—" else "#e05252")
                    item.setForeground(QtGui.QColor(level))
        # 不再调用 resizeColumnsToContents()：它会每 2 s 覆盖固定/拉伸列宽，
        # 把“工件”列压到几十像素、把“插槽”列拉成一条。


class EfficiencyTab(QtWidgets.QWidget):
    """效率模式：左侧配置（阶段/速度/参数/执行），右侧看结果（状态/力矩/记录/日志）。"""

    def __init__(self, probe: bool = True, parent=None) -> None:
        super().__init__(parent)
        self._probe = probe
        self._process: QtCore.QProcess | None = None
        self._build()
        self._timer = QtCore.QTimer(self)
        self._timer.setInterval(2000)
        self._timer.timeout.connect(self._drain_task_feed)
        self._timer.timeout.connect(self._refresh_views)
        self._timer.timeout.connect(
            lambda: self.vision_data.refresh() if getattr(self, "vision_data", None) else None)
        self._timer.start()

    def _build(self) -> None:
        root = QtWidgets.QHBoxLayout(self)
        root.setContentsMargins(4, 4, 4, 4)
        root.setSpacing(4)

        # ---------------- 左：配置 ----------------
        left = QtWidgets.QWidget()
        left.setFixedWidth(1200)      # 400 → 1200：日志横向约 3 倍（388→1188 px）
        left_layout = QtWidgets.QVBoxLayout(left)
        left_layout.setContentsMargins(0, 0, 0, 0)
        left_layout.setSpacing(4)

        stage_box = QtWidgets.QGroupBox("选择阶段（按勾选阶段执行；重复阶段名如 observe:slot_coarse 会一并命中）")
        stage_grid = QtWidgets.QGridLayout(stage_box)
        stage_grid.setContentsMargins(8, 6, 8, 6)
        stage_grid.setHorizontalSpacing(10)
        stage_grid.setVerticalSpacing(4)
        # 阶段列表直接来自效率流程配置（含 observe:slot_coarse 等观测点）
        self.efficiency_phase_keys = efficiency_phases()
        # 注意：流程里 observe:slot_coarse 出现两次（开头和收尾），
        # 所以勾选框按【序号】而不是阶段名做 key，否则两个会互相覆盖。
        self.stage_checks: dict[int, QtWidgets.QCheckBox] = {}
        if not self.efficiency_phase_keys:
            fallback = QtWidgets.QLabel("读不到 config/tasks/load_efficient.yaml 的阶段表")
            fallback.setProperty("level", "bad")
            stage_grid.addWidget(fallback, 0, 0)
        for index, key in enumerate(self.efficiency_phase_keys):
            label = PHASE_LABELS.get(key, key)
            check = QtWidgets.QCheckBox(f"{index + 1:02d} {label}")
            check.setChecked(key in ("pre_grasp", "grasp", "grip"))
            self.stage_checks[index] = check
            # 左栏 1200 px 用 3 列（21 项 → 7 行）；原来 2 列时阶段名会被截断。
            stage_grid.addWidget(check, index // 3, index % 3)
        left_layout.addWidget(stage_box, 0)

        speed_box = QtWidgets.QGroupBox("速度覆盖 m/s（留空＝用默认）")
        speed_grid = QtWidgets.QGridLayout(speed_box)
        speed_grid.setContentsMargins(8, 6, 8, 6)
        speed_grid.setHorizontalSpacing(12)
        speed_grid.setVerticalSpacing(3)
        self.speed_edits: dict[str, QtWidgets.QLineEdit] = {}
        for index, phase in enumerate(SPEED_PHASES):
            label = QtWidgets.QLabel(phase)
            label.setObjectName("Cap")
            edit = QtWidgets.QLineEdit()
            edit.setPlaceholderText("默认")
            edit.setFixedWidth(66)
            edit.setToolTip("run_task.py 目前没有速度覆盖参数，此项暂不生效（见 _build_command 的告警）")
            self.speed_edits[phase] = edit
            # 1200 px 宽下 4 组/行（8 项 → 2 行），省出的高度给日志。
            speed_grid.addWidget(label, index // 4, (index % 4) * 2)
            speed_grid.addWidget(edit, index // 4, (index % 4) * 2 + 1)
        # 2026-11-19 所有者决定：run_task.py 没有速度覆盖参数，这一块隐藏。
        # 保留对象引用，将来 run_task.py 接了参数可一行恢复显示。
        self.speed_box = speed_box
        speed_box.setVisible(False)

        param_box = QtWidgets.QGroupBox("运行参数")
        param_grid = QtWidgets.QGridLayout(param_box)
        param_grid.setContentsMargins(8, 6, 8, 6)
        param_grid.setHorizontalSpacing(12)
        param_grid.setVerticalSpacing(4)
        self.repeat_edit = QtWidgets.QLineEdit("1")
        self.repeat_edit.setFixedWidth(56)
        self.repeat_edit.setToolTip("run_task.py 目前没有 --repeat 参数，此项暂不生效")
        self.check_nogates = QtWidgets.QCheckBox("跳过位姿门")
        self.check_nogates.setToolTip("run_task.py 目前没有 --no-gates 参数，此项暂不生效")
        self.check_nosettle = QtWidgets.QCheckBox("跳过静置")
        self.check_nosettle.setToolTip("run_task.py 目前没有 --no-settle 参数，此项暂不生效")
        self.check_dry = QtWidgets.QCheckBox("预演（不动臂）")
        # 2026-11-19 所有者决定：重复次数 / 跳过位姿门 / 跳过静置 没有后端参数，
        # 隐藏（对象保留，便于将来接线后恢复）；只保留真正生效的"预演（不动臂）"。
        repeat_label = QtWidgets.QLabel("重复次数")
        for widget in (repeat_label, self.repeat_edit,
                       self.check_nogates, self.check_nosettle):
            widget.setVisible(False)
        param_grid.addWidget(self.check_dry, 0, 0)
        param_grid.setColumnStretch(1, 1)
        left_layout.addWidget(param_box, 0)

        gripper_box = QtWidgets.QGroupBox("夹爪控制（效率模式）")
        gripper_row = QtWidgets.QHBoxLayout(gripper_box)
        gripper_row.setContentsMargins(8, 4, 8, 4)
        gripper_row.setSpacing(4)
        self._gripper_buttons: list[QtWidgets.QPushButton] = []
        self._gripper_process: QtCore.QProcess | None = None
        for text, command in EFFICIENCY_GRIPPER_BUTTONS:
            button = QtWidgets.QPushButton(text)
            button.setFixedHeight(28)
            button.clicked.connect(lambda _checked=False, c=command: self._gripper(c))
            gripper_row.addWidget(button)
            self._gripper_buttons.append(button)
        self.gripper_box = gripper_box          # 放到右列：视觉指标下方

        buttons = QtWidgets.QHBoxLayout()
        buttons.setSpacing(4)
        self.btn_run = QtWidgets.QPushButton("执行所选阶段")
        self.btn_run.setProperty("role", "go")
        self.btn_run.setFixedHeight(34)
        self.btn_run.clicked.connect(self._run)
        self.btn_abort = QtWidgets.QPushButton("中止")
        self.btn_abort.setProperty("role", "stop")
        self.btn_abort.setFixedHeight(34)
        self.btn_abort.setEnabled(False)
        self.btn_abort.clicked.connect(self._abort)
        buttons.addWidget(self.btn_run, 3)
        buttons.addWidget(self.btn_abort, 1)
        left_layout.addLayout(buttons)

        # 2026-12-15：面板要能看到"终端里跑流程"的日志（此前完全没有订阅 /task_log）。
        self._task_lines: list[str] = []
        self._task_state = None
        self.phase_label = QtWidgets.QLabel("当前阶段：—")
        self.phase_label.setObjectName("Cap")
        self.phase_label.setStyleSheet("color:#9fb3c8; padding:2px 4px;")
        left_layout.addWidget(self.phase_label, 0)
        self.log = LogView()
        left_layout.addWidget(make_group("日志", self.log), 1)
        root.addWidget(left, 0)

        # ---------------- 右：结果 ----------------
        right = QtWidgets.QWidget()
        right_layout = QtWidgets.QVBoxLayout(right)
        right_layout.setContentsMargins(0, 0, 0, 0)
        right_layout.setSpacing(4)

        # 相机 + 右侧 tail（视觉流程在上、实验数据在下、底部是可伸缩区）。
        # 相机不再固定 1300 px：最小 660（快档 640 也放得下），最大 1314
        # （1280 图按 1:1 显示时的自然宽度），中间宽度由 tail 拉伸。
        camera_row = QtWidgets.QWidget()
        camera_row_layout = QtWidgets.QHBoxLayout(camera_row)
        camera_row_layout.setContentsMargins(0, 0, 0, 0)
        camera_row_layout.setSpacing(4)

        self.camera = CameraView(probe=self._probe, fit=True, node_suffix="efficiency")
        camera_group = make_group("相机（等比适应，可切 1:1）", self.camera)
        camera_group.setMinimumWidth(660)
        camera_group.setMaximumWidth(1314)
        camera_group.setSizePolicy(QtWidgets.QSizePolicy.Expanding,
                                   QtWidgets.QSizePolicy.Expanding)
        camera_row_layout.addWidget(camera_group, 2)

        self.pipeline = VisionPipelineView(probe=self._probe)
        pipeline_group = make_group("视觉流程（每一步的输入/输出）", self.pipeline)
        pipeline_group.setMinimumWidth(640)
        pipeline_group.setSizePolicy(QtWidgets.QSizePolicy.Expanding,
                                     QtWidgets.QSizePolicy.Fixed)

        self.vision_data = VisionDataBox(compact=True)
        # VisionDataBox 自己就是带标题的 QGroupBox：不再套第二层 make_group，
        # 否则左上角会出现两个同名标题（审计时看到的实际现象）。
        self.vision_data.setSizePolicy(QtWidgets.QSizePolicy.Expanding,
                                       QtWidgets.QSizePolicy.Fixed)

        tail = QtWidgets.QWidget()
        tail_layout = QtWidgets.QVBoxLayout(tail)
        tail_layout.setContentsMargins(0, 0, 0, 0)
        tail_layout.setSpacing(4)
        tail_layout.addWidget(pipeline_group, 0)
        tail_layout.addWidget(self.vision_data, 0)
        # 2026-12-18（所有者）：视觉流程下方的空白放"关节力矩实时曲线"，
        # 能直接看到 Σ|τ| 距离 45 N·m 还剩多少。
        self.effort_live = EffortChart()
        self.effort_live.setMinimumHeight(150)
        effort_group = make_group("关节力矩 Σ|τ| 实时（上限线 = 当前负载档）", self.effort_live)
        effort_group.setSizePolicy(QtWidgets.QSizePolicy.Expanding,
                                   QtWidgets.QSizePolicy.Expanding)
        tail_layout.addWidget(effort_group, 1)
        self._effort_latest: float | None = None
        self._effort_lock = threading.Lock()
        self._effort_stop = False
        if self._probe:
            self._effort_thread = threading.Thread(target=self._effort_loop, daemon=True)
            self._effort_thread.start()
        self._effort_timer = QtCore.QTimer(self)
        self._effort_timer.timeout.connect(self._push_effort)
        self._effort_timer.start(100)
        camera_row_layout.addWidget(tail, 1)

        # 4:1:1 的竖向权重：相机行 ~1065 px（1280×960 按原生像素显示），
        # 力矩/六维力各约 267 px，底行固定 320 px。
        right_layout.addWidget(camera_row, 3)
        # 2026-12-15 所有者：夹爪控制放在视觉指标下方；机械臂自带力矩曲线不再使用
        right_layout.addWidget(self.gripper_box, 0)
        self.wrench_chart = WrenchChart()
        self.wrench_chart.push(None)
        self._ft_latest: dict | None = None
        self._ft_lock = threading.Lock()
        self._ft_stop = False
        self._ft_thread = None
        # 截图/离屏模式(probe=False)不连 ROS——与 VisionPipelineView 同一约定，
        # 否则退出时会因缺少 rclpy 上下文而 abort。
        if self._probe:
            self._ft_thread = threading.Thread(target=self._ft_loop, daemon=True)
            self._ft_thread.start()
        # 2026-12-18（所有者）：六维力压缩到左侧，右侧放 6 张单关节力矩小图
        self.joint_grid = JointEffortGrid()
        self._joint_latest: dict[str, float] | None = None
        torque_row = QtWidgets.QHBoxLayout()
        torque_row.setSpacing(4)
        self.ft_diag_label = QtWidgets.QLabel("力传感器诊断：等待 /ft_sensor/diagnostics")
        self.ft_diag_label.setStyleSheet("color:#8b949e;font-size:11px;")
        ft_box = make_group("六维力 KWR75 (N / N·m，已扣零点)", self.wrench_chart)
        ft_box.layout().addWidget(self.ft_diag_label)
        torque_row.addWidget(ft_box, 2)
        torque_row.addWidget(make_group("关节力矩 · 六轴各自监测（红=额上限，黄=70%）",
                                        self.joint_grid), 3)
        right_layout.addLayout(torque_row, 2)
        self._joint_timer = QtCore.QTimer(self)
        self._joint_timer.timeout.connect(self._push_joints)
        self._joint_timer.start(100)
        self._diag_timer = QtCore.QTimer(self)
        self._diag_timer.timeout.connect(self._push_ft_diag)
        self._diag_timer.start(500)

        self.results = QtWidgets.QTableWidget(0, 6)
        self.results.setHorizontalHeaderLabels(["时间", "成功", "时长 s", "卡滞", "力峰值", "备注"])
        self.results.verticalHeader().setVisible(False)
        self.results.setShowGrid(False)
        self._results_row_h = row_height_for(self.results, 6)
        self.results.verticalHeader().setMinimumSectionSize(self._results_row_h)
        header = self.results.horizontalHeader()
        header.setStretchLastSection(True)
        for column, width in {0: 120, 1: 60, 2: 70, 3: 60, 4: 80}.items():
            header.setSectionResizeMode(column, QtWidgets.QHeaderView.Fixed)
            self.results.setColumnWidth(column, width)
        for column in range(6):
            item = self.results.horizontalHeaderItem(column)
            if item is not None:
                item.setTextAlignment((QtCore.Qt.AlignLeft if column in (0, 5)
                                       else QtCore.Qt.AlignRight) | QtCore.Qt.AlignVCenter)
        self.results.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)

        self.status_card = RvizStatusCard(probe=False)
        self.status_card.open_rviz.connect(
            lambda: QtCore.QProcess.startDetached(
                "bash", [str(REPO / "scripts" / "open_rviz.sh")], str(REPO)))

        bottom = QtWidgets.QWidget()
        bottom_row = QtWidgets.QHBoxLayout(bottom)
        bottom_row.setContentsMargins(0, 0, 0, 0)
        bottom_row.setSpacing(3)
        status_box = make_group("3D 状态（RViz）", self.status_card)
        status_box.setFixedWidth(640)          # 4 行短信息不需要 1500 px 宽
        bottom_row.addWidget(status_box, 0)
        results_box = make_group("运行记录", self.results)
        bottom_row.addWidget(results_box, 1)
        # 320 px：10 条运行记录（10×行高 + 表头）刚好放得下，不再只露 5 行。
        bottom.setFixedHeight(320)
        right_layout.addWidget(bottom, 0)

        root.addWidget(right, 1)

    def _gripper(self, command: str) -> None:
        """效率模式夹爪控制（内撑式：grip=撑开至50 mm夹持，release=收拢至0 mm释放）。"""
        warnings = {
            "grip": "即将执行【撑开/夹持 (grip)】：内撑式夹爪将张开至约 50 mm 顶紧工件！确认周围无干涉后继续？",
            "release": "即将执行【收拢/释放 (release)】：内撑式夹爪将收拢至 0 mm 并释放工件！请确认工件已放稳，避免摔落。",
            "init": "即将执行【夹爪初始化 (init)】：夹爪将回零到闭合初始位！确认当前无负载后继续？",
        }
        if command in warnings:
            reply = QtWidgets.QMessageBox.question(
                self,
                "夹爪动作二次确认",
                warnings[command],
                QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
                QtWidgets.QMessageBox.No,
            )
            if reply != QtWidgets.QMessageBox.Yes:
                self.log.append_line(f"[夹爪] 已取消 {command}", "warn")
                return
        if self._gripper_process is not None:
            self.log.append_line("[夹爪] 上一条夹爪指令仍在执行，请稍候", "warn")
            return
        script = REPO / "scripts" / "teaching" / "gripper.py"
        self.log.append_line(f"$ python3 {script.name} {command}", "info")
        for btn in self._gripper_buttons:
            btn.setEnabled(False)
        process = QtCore.QProcess(self)
        self._gripper_process = process
        process.setWorkingDirectory(str(REPO))
        process.setProcessChannelMode(QtCore.QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(
            lambda: [self.log.append_line(line) for line in
                     bytes(process.readAllStandardOutput()).decode("utf-8", "replace").splitlines()])

        def _done(code: int, _status) -> None:
            self.log.append_line(
                f"[夹爪] {command} 结束 code={code}", "ok" if code == 0 else "err")
            self._gripper_process = None
            for btn in self._gripper_buttons:
                btn.setEnabled(True)

        process.finished.connect(_done)
        process.start(sys.executable, [str(script), command])

    def _build_command(self) -> list[str]:
        """效率模式跑的是【新流程】run_task.py，不再是示教链。

        选中的阶段按勾选顺序通过 --phases 传给 run_task.py；
        全部勾选时省略 --phases 按完整流程执行；空选返回 [] 拒绝触发全流程。
        """
        selected = [
            self.efficiency_phase_keys[index]
            for index in sorted(self.stage_checks)
            if self.stage_checks[index].isChecked()
        ]
        if not selected:
            return []
        command = [sys.executable, str(REPO / "scripts" / "run_task.py"),
                   "--scope", EFFICIENCY_SCOPE, "--mode", EFFICIENCY_MODE,
                   "--world", "real"]
        if self.check_dry.isChecked():
            command.append("--dry-run")
        else:
            command.append("--confirm")
        if len(selected) < len(self.efficiency_phase_keys):
            command += ["--phases", ",".join(selected)]
        return command

    def _run(self) -> None:
        if self._process is not None:
            return
        command = self._build_command()
        if not command:
            self.log.append_line("[拒绝] 请至少勾选一个阶段再执行", "warn")
            QtWidgets.QMessageBox.warning(self, "未选择阶段", "请至少勾选一个阶段再执行。")
            return
        self.log.append_line("$ " + " ".join(command), "info")
        process = QtCore.QProcess(self)
        process.setWorkingDirectory(str(REPO))
        process.setProcessChannelMode(QtCore.QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(self._drain)
        process.finished.connect(self._finished)
        process.start(command[0], command[1:])
        self._process = process
        self.btn_run.setEnabled(False)
        self.btn_abort.setEnabled(True)

    def _drain(self) -> None:
        if self._process is None:
            return
        text = bytes(self._process.readAllStandardOutput()).decode("utf-8", "replace")
        for line in text.splitlines():
            self.log.append_line(line)

    def _finished(self, code: int, status) -> None:
        self.log.append_line(f"[面板] 结束 code={code}", "ok" if code == 0 else "err")
        self._process = None
        self.btn_run.setEnabled(True)
        self.btn_abort.setEnabled(False)
        self._refresh_views()

    def _abort(self) -> None:
        if self._process is None:
            return
        try:
            os.kill(int(self._process.processId()), signal.SIGINT)
        except OSError:
            pass

    def _effort_loop(self) -> None:
        """订阅 /joint_states，算六轴 Σ|effort|（N·m）。只读，不发指令。"""
        try:
            import rclpy
            from rclpy.node import Node
            from sensor_msgs.msg import JointState
            from panel_status import SPIN_LOCK
        except Exception:  # noqa: BLE001
            return
        owns = not rclpy.ok()
        if owns:
            rclpy.init(args=None)
        node = Node("efficiency_effort")
        arm = {"shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
               "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"}

        def on_js(msg):
            if not msg.effort:
                return
            per_joint = {name: abs(float(v)) for name, v in zip(msg.name, msg.effort)
                         if name in arm}
            with self._effort_lock:
                self._effort_latest = sum(per_joint.values())
                self._joint_latest = per_joint

        node.create_subscription(JointState, "/joint_states", on_js, 50)
        while not self._effort_stop and rclpy.ok():
            with SPIN_LOCK:
                rclpy.spin_once(node, timeout_sec=0.1)

    def _push_ft_diag(self) -> None:
        data = getattr(self, "_ft_diag", None)
        if not data:
            return
        warn = bool(data.get("warn"))
        colour = "#e05252" if warn else "#3fb950"
        rate = data.get("rate_hz", 0.0)
        bad = data.get("bad_frames", 0)
        resync = data.get("resyncs", 0)
        text = (f"力传感器 {rate:.0f} Hz ｜ 坏帧 {bad}"
                f"（{data.get('bad_per_min', 0.0):.1f}/min）｜ 重同步 {resync}"
                f"（{data.get('resync_per_min', 0.0):.1f}/min）"
                + ("  ⚠ 偏高，查拓展坞/线路/usbip" if warn else ""))
        self.ft_diag_label.setText(text)
        self.ft_diag_label.setStyleSheet(f"color:{colour};font-size:11px;")

    def _push_joints(self) -> None:
        with self._effort_lock:
            values = self._joint_latest
        self.joint_grid.push(values)

    def _push_effort(self) -> None:
        with self._effort_lock:
            value = self._effort_latest
        limit, profile = _effort_limit()
        self.effort_live.push(value, limit=limit, profile=profile)

    def _ft_loop(self) -> None:
        """效率模式专用：订阅 /ft_sensor/wrench，把最新值交给 GUI 线程推送。
        不碰安全模式（SafeTab），也不碰六模式（cs625_ui.py）。"""
        try:
            import rclpy
            from rclpy.node import Node
            from geometry_msgs.msg import WrenchStamped
            from std_msgs.msg import String
            from panel_status import SPIN_LOCK
        except Exception:  # noqa: BLE001
            return
        owns = not rclpy.ok()
        if owns:
            rclpy.init(args=None)
        node = Node("efficiency_force")
        box: dict = {}

        def on_w(m):
            w = m.wrench
            box["v"] = {"Fx": w.force.x, "Fy": w.force.y, "Fz": w.force.z,
                        "Mx": w.torque.x, "My": w.torque.y, "Mz": w.torque.z}

        node.create_subscription(WrenchStamped, "/ft_sensor/wrench", on_w, 50)

        def on_ft_diag(m):
            try:
                self._ft_diag = json.loads(str(m.data))
            except Exception:  # noqa: BLE001
                return

        node.create_subscription(String, "/ft_sensor/diagnostics", on_ft_diag, 10)

        def on_log(m):
            with self._ft_lock:
                self._task_lines.append(str(m.data))
                del self._task_lines[:-300]

        def on_state(m):
            try:
                self._task_state = json.loads(str(m.data))
            except Exception:  # noqa: BLE001
                pass

        node.create_subscription(String, "/task_log", on_log, 20)
        node.create_subscription(String, "/task_state", on_state, 10)
        while not self._ft_stop and rclpy.ok():
            with SPIN_LOCK:
                rclpy.spin_once(node, timeout_sec=0.1)
            with self._ft_lock:
                if "v" in box:
                    self._ft_latest = box["v"]
        try:
            node.destroy_node()
            if owns:
                rclpy.try_shutdown()          # 避免 Qt 退出时 C++ 端 terminate
        except Exception:  # noqa: BLE001
            pass

    def _drain_task_feed(self) -> None:
        """把 /task_log、/task_state 的内容显示到左侧日志与"当前阶段"。"""
        with self._ft_lock:
            lines = self._task_lines[:]
            self._task_lines.clear()
            state = self._task_state
        for line in lines:
            level = "err" if "FAIL" in line or "失败" in line else (
                "ok" if "OK" in line else "info")
            self.log.append_line(line, level)
        if state:
            phase = state.get("phase") or "—"
            ok = state.get("ok")
            mark = "" if ok is None else ("  ✅" if ok else "  ❌")
            self.phase_label.setText(f"当前阶段：{phase}{mark}")
            self.phase_label.setStyleSheet(
                "color:#4ec27a; padding:2px 4px;" if ok else
                ("color:#e05252; padding:2px 4px;" if ok is False else
                 "color:#9fb3c8; padding:2px 4px;"))

    def _refresh_views(self) -> None:
        with self._ft_lock:
            latest = dict(self._ft_latest) if self._ft_latest else None
        if getattr(self, "wrench_chart", None) is not None:
            self.wrench_chart.push(latest)
        runs = sorted(DEBUG_RUNS.glob("*/result.json")) if DEBUG_RUNS.is_dir() else []
        self.results.setRowCount(0)
        for path in runs[-10:]:
            try:
                data = json.loads(path.read_text())
            except (OSError, json.JSONDecodeError):
                continue
            row = self.results.rowCount()
            self.results.insertRow(row)
            self.results.setRowHeight(row, self._results_row_h)
            name = path.parent.name
            # 目录名是 YYYYMMDD_HHMMSS；只显示 HHMMSS（原逻辑在长度恰好 15 时
            # 退回显示全名，被 96 px 列省略成“20261107…”）。完整名字放 tooltip。
            stamp = name[9:15] if len(name) >= 15 else name
            values = [stamp,
                      "是" if data.get("success") is True else
                      ("否" if data.get("success") is False else "预演"),
                      str(data.get("duration_s", "—")),
                      str(data.get("jam_count", "—")),
                      str(data.get("force_peak_n", "—"))]
            for column, text in enumerate(values):
                item = QtWidgets.QTableWidgetItem(text)
                if column == 0:
                    item.setToolTip(name)
                item.setTextAlignment(
                    (QtCore.Qt.AlignLeft if column in (0, 5) else QtCore.Qt.AlignRight)
                    | QtCore.Qt.AlignVCenter)
                self.results.setItem(row, column, item)
        if runs:
            if getattr(self, "effort_chart", None) is not None:
                self.effort_chart.load(runs[-1].parent / "effort.csv")


class PanelWindow(QtWidgets.QMainWindow):
    def __init__(self, smoke: bool = False, probe: bool = True) -> None:
        super().__init__()
        self.setWindowTitle("CS625")
        self.setStyleSheet(build_style(SCALE[0]))
        self.setMinimumSize(*MIN_SIZE)   # 紧凑布局下 1280x760 依然够用
        screen = QtWidgets.QApplication.primaryScreen()
        geometry = screen.availableGeometry() if screen is not None else None
        self.resize(*(target_size(geometry) if geometry is not None else DEFAULT_SIZE))

        central = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(central)
        layout.setContentsMargins(5, 3, 5, 3)
        layout.setSpacing(2)

        header = QtWidgets.QHBoxLayout()
        title = QtWidgets.QLabel("CS625")
        title.setObjectName("Title")
        header.addWidget(title, 0)
        header.addStretch(1)
        layout.addLayout(header)

        self.tabs = QtWidgets.QTabWidget()
        self.safe = SafeTab(probe=probe and not smoke)
        self.efficient = EfficiencyTab(probe=probe and not smoke)
        # 安全页相机仍是 1:1，需要窗口给它留出整幅图像的空间；
        # 效率页相机是 fit（等比缩放），由布局自己解决，不再按图像宽度撑窗口。
        for tab in (self.safe, self.efficient):
            camera = getattr(tab, "camera", None)
            if camera is None or getattr(camera, "is_fit", False):
                continue
            camera.image_size.connect(self._ensure_camera_room)
            if camera._image is not None:
                self._ensure_camera_room(camera._image.width(), camera._image.height())
        self.tabs.addTab(self.safe, "安全模式")
        self.tabs.addTab(self.efficient, "效率模式")
        self.tabs.setCurrentWidget(self.efficient)
        layout.addWidget(self.tabs, 1)
        self.setCentralWidget(central)

    def _ensure_camera_room(self, width: int, height: int) -> None:
        """1:1 相机：给整幅图像留空间，但不让窗口越出当前屏幕太多。

        效率页相机是 fit 模式（不接这个槽）；这里只剩安全页的 1:1 相机。
        下限保持原来的 1280×960 时代（2280×1180），避免小屏/离屏 smoke
        反而被压得比改动前更挤；上限按屏幕可用区域封顶（2560 图不再把窗口
        顶到屏幕外）。
        """
        need_w = width + 1000          # 左列 + 中列 + 边距
        need_h = height + 220
        floor_w, floor_h = 2280, 1180
        screen = QtWidgets.QApplication.primaryScreen()
        if screen is not None:
            available = screen.availableGeometry()
            need_w = min(need_w, max(floor_w, available.width() - 16))
            need_h = min(need_h, max(floor_h, available.height() - 16))
        if self.minimumWidth() < need_w or self.minimumHeight() < need_h:
            self.setMinimumSize(max(MIN_SIZE[0], need_w), max(MIN_SIZE[1], need_h))
        if self.width() < need_w or self.height() < need_h:
            self.resize(max(self.width(), need_w), max(self.height(), need_h))

    def closeEvent(self, event) -> None:            # noqa: N802
        poller = getattr(self.safe, "_poller", None)
        if poller is not None:
            poller.stop()
            poller.wait(1200)
        for tab in (self.safe, self.efficient):
            card = getattr(tab, "status_card", None)
            if card is not None:
                card.stop()
            camera = getattr(tab, "camera", None)
            if camera is not None:
                camera.stop()
            pipeline = getattr(tab, "pipeline", None)
            if pipeline is not None and hasattr(pipeline, "stop"):
                pipeline.stop()
        super().closeEvent(event)


def run_smoke(app: QtWidgets.QApplication, window: PanelWindow, path: pathlib.Path) -> int:
    window.show()
    app.processEvents()
    QtCore.QTimer.singleShot(500, app.quit)
    app.exec_()
    pixmap = window.grab()
    pixmap.save(str(path))
    print(f"[smoke] {pixmap.width()}x{pixmap.height()} -> {path} ({path.stat().st_size} 字节)")
    return 0


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--smoke", metavar="PNG", help="离屏渲染截图后退出（不需要 ROS）")
    parser.add_argument("--no-probe", action="store_true", help="不读取 ROS 状态")
    parser.add_argument("--scale", type=float, default=None,
                        help="界面缩放系数（默认按屏幕高度自动：1080p=1.0，4K≈1.7）")
    parser.add_argument("--size", metavar="WxH", default=None,
                        help="强制窗口尺寸（离屏截图或单屏验证用）")
    args = parser.parse_args(argv)

    if args.smoke:
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    QtWidgets.QApplication.setAttribute(QtCore.Qt.AA_EnableHighDpiScaling, True)
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication(sys.argv[:1])
    screen = app.primaryScreen()
    height = screen.availableGeometry().height() if screen is not None else 1250
    if args.scale is not None:
        SCALE[0] = args.scale
    else:
        set_scale(height)
    app.setStyleSheet(build_style(SCALE[0]))
    print(f"[panel] 屏幕 {screen.availableGeometry().width()}x{height} "
          f"→ 缩放 {SCALE[0]:.2f}")
    window = PanelWindow(smoke=bool(args.smoke), probe=not args.no_probe)
    if args.size:
        width, _, height = args.size.lower().partition("x")
        window.resize(int(width), int(height))
    if args.smoke:
        return run_smoke(app, window, pathlib.Path(args.smoke))
    window.show()
    return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())
