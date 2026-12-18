"""力矩看门狗（所有者 2026-12-01 定；同日审计修复撞码/异步取消/双阈值互斥/旧缓冲 bug）。"""

from __future__ import annotations

import importlib.util
import pathlib
import re
import sys

REPO = pathlib.Path(__file__).resolve().parents[1]
SCRIPT = REPO / "scripts" / "execute_assembly_chunks.py"
SOURCE = SCRIPT.read_text(encoding="utf-8")


def _load_module():
    spec = importlib.util.spec_from_file_location("exec_chunks_watchdog", SCRIPT)
    mod = importlib.util.module_from_spec(spec)
    sys.modules["exec_chunks_watchdog"] = mod
    spec.loader.exec_module(mod)
    return mod


def test_max_effort_defaults_follow_the_payload_profile():
    """负载工况分档：空载 25 / 带件 45（带件由 35 上调为 **2026-12-18 所有者临时放宽**）。

    显式 ``--max-effort`` 仍然优先；这里只钉住"不给值时落在安全区间"这一条。
    """
    match = re.search(r'"--max-effort",\s*type=float,\s*default=(\w+)', SOURCE)
    assert match, "--max-effort 参数缺失"
    assert match.group(1) == "None", "默认值应交给 --payload-profile 决定，而不是写死"
    mod = _load_module()
    for profile in ("empty", "workpiece"):
        cap = mod.effort_absolute_cap(profile)
        # 上限放到 45：带件抬升实测 Σ|effort| 已达 35.0+，35 会当场取消轨迹；
        # 机器人自身保护在 46，45 只留 1 N·m 余量（所有者 2026-12-18 明确要求）。
        assert 20.0 <= cap <= 45.0, (
            f"{profile} 工况默认阈值 {cap} 超出 20–45 区间：太低会误停，"
            "高于 45 就逼近机器人自身的 46 N·m 保护"
        )
    assert mod.effort_absolute_cap("empty") == 25.0
    assert mod.effort_absolute_cap("workpiece") == 45.0


def test_watchdog_requires_consecutive_samples_and_waits_for_cancel():
    assert "EFFORT_LIMIT" in SOURCE
    assert "efforts.clear()" in SOURCE, "发包后必须清空发包前静态探针样本，避免起动前误停"
    assert "len(efforts) >= 3" in SOURCE, "必须等够 3 个采样再判，避免单点噪声"
    assert "min(recent) > effort_ceiling" in SOURCE, "连续 3 个采样都要超限才停"
    block = SOURCE[SOURCE.index("EFFORT_LIMIT:") - 600:SOURCE.index("EFFORT_LIMIT:") + 900]
    assert "cancel_goal_async()" in block, "超限必须先取消轨迹"
    assert "spin_until_future_complete(node, cancel" in block, "取消后必须等待回执，避免进程秒退丢失取消包"
    assert "return EFFORT_LIMIT_EXIT_CODE" in block
    assert "effort_limit" in block, "必须写 estop_marker 标记，便于事后溯源"


def test_effort_exit_code_does_not_collide_with_refused_contact():
    assert "EFFORT_LIMIT_EXIT_CODE = 20" in SOURCE
    # 15 已被 REFUSED_CONTACT 占用
    assert "REFUSED_CONTACT" in SOURCE


def test_compute_effort_ceiling_enforces_stricter_of_absolute_and_rise():
    try:
        mod = _load_module()
    except ModuleNotFoundError:
        # 无 rclpy 时从源码提取纯函数校验
        ns: dict = {}
        start = SOURCE.index("def compute_effort_ceiling")
        end = SOURCE.index("\n\n", start)
        exec(SOURCE[start:end], ns)
        fn = ns["compute_effort_ceiling"]
    else:
        fn = mod.compute_effort_ceiling
        assert "goto_slot_insert" not in mod.SAFE_TRANSIT_PHASES
    assert fn(25.0, 0.0, 10.0) == 25.0
    assert fn(0.0, 12.0, 10.0) == 22.0
    # 两者同开时必须取更严的上限，不允许相对阈值屏蔽绝对上限
    assert fn(25.0, 12.0, 21.8) == 25.0
    assert fn(35.0, 12.0, 10.0) == 22.0
    assert fn(0.0, 0.0, 10.0) is None
