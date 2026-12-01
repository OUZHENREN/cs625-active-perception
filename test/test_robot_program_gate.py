"""四项门必须包含 robot_task_running（所有者 2026-12-01 指出）。

背景：2026-12-01 急停之后 `robot_mode` 仍报 7(RUNNING)，但外部控制程序已经停了，
`/io_and_status_controller/robot_task_running` 为 false。此时下发轨迹会"被接受但不动"，
表现成 NO_MOTION，白等 10 s 后失败。仅看 robot_mode 的四项门查不出这种情况。

2026-12-01 审计回归保护：
  此前 robot_program_running() 在 controller_active() shutdown rclpy 后未重新 init，
  导致 create_node 恒抛异常并被 except 静默吞成 None → 门检永远报 True。
"""

from __future__ import annotations

import pathlib

REPO = pathlib.Path(__file__).resolve().parents[1]
SOURCE = (REPO / "scripts" / "control_health.py").read_text(encoding="utf-8")


def test_health_checks_robot_program_running():
    assert "robot_program_running" in SOURCE, "缺少 robot_task_running 探针"
    assert "robot_task_running" in SOURCE, "没有订阅 robot_task_running 话题"


def test_robot_program_running_initializes_rclpy_and_uses_transient_local():
    block = SOURCE[SOURCE.index("def robot_program_running"):SOURCE.index("def inspect")]
    assert "rclpy.init(" in block, "必须显式初始化 rclpy，否则在 controller_active shutdown 后恒异常"
    assert "rclpy.shutdown()" in block, "由本探针 init 的 rclpy 必须成对 shutdown，否则影响后续 joints_flowing"
    assert "TRANSIENT_LOCAL" in block, "必须使用 TRANSIENT_LOCAL 兼容 latched 状态话题"


def test_unknown_does_not_fail_but_false_does():
    """话题不可用（None）不能判失败，否则老驱动会被误杀；只有明确 false 才失败。"""
    assert "running is not False" in SOURCE, (
        "必须写成 `running is not False`：None（话题不可用）应当放行"
    )


def test_failure_gives_the_recovery_commands():
    assert "recover_control.sh" in SOURCE, "失败提示里必须给出恢复命令"
    assert "NO_MOTION" in SOURCE, "提示里要说明症状是 NO_MOTION"
