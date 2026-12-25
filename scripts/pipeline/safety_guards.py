#!/usr/bin/env python3
"""单一权威运行时安全护栏：夹爪物理防掉件硬锁、四方负载启动对账、现场未提交热修检查。

被 scripts/run_task.py、scripts/pipeline/*、scripts/gripper_delayed_close.py 与 cs625_hmi/ 共享，
消除多处散落拷贝导致的“改一头漏一头”。
"""
from __future__ import annotations

import json
import pathlib
import subprocess
import time
from dataclasses import dataclass
from typing import Any

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
ESTOP_MARKER_PATH = pathlib.Path("/tmp/teaching_estop_marker.json")
LAST_COMMANDED_PATH = REPO_ROOT / "runtime" / "last_commanded_pose.json"

# 关键耦合安全/控制文件列表（现场启动前检测未提交热修，落实 AGENTS.md Rule 8）
CRITICAL_SAFETY_PATHS = (
    "config/tasks/common.yaml",
    "scripts/safety_limits.py",
    "scripts/run_pick_and_place.py",
    "scripts/pipeline/",
    "src/cs625_motion_adapter/",
    "src/cs625_bringup/config/",
    "src/cs625_ap_description/",
)


@dataclass
class GuardVerdict:
    ok: bool
    code: str
    reason: str
    details: dict[str, Any]


def check_gripper_action_safe(
    action: str,
    *,
    carrying: bool = False,
    ft_force_n: float | None = None,
    gripper_pos_mm: float | None = None,
    allow_release: bool = False,
    arm_moving: bool = False,
) -> GuardVerdict:
    """物理防掉件硬锁（2026-12-24 事故 #5 & 手册 #11/#90）：

    只要满足以下任一物理证据，即判定可能夹持 9.85 kg 工件，强制拦截 init / close / 低宽 pos：
      1. 软件 carrying 标志为真；
      2. KWR75 合力 |F| > 110.0 N（空工具重 58 N，带 9.85 kg 工件重 ~155 N）；
      3. 夹爪实测开度 >= 35.0 mm（撑爪外扩态）。
    仅当显式给出 allow_release=True 且机械臂静止（arm_moving=False）时放行松爪/闭合。
    """
    act = (action or "").strip().lower()
    is_closing = act in ("init", "close", "release") or (
        act.startswith("pos:") and _parse_pos_arg(act) < 35.0
    )
    if not is_closing:
        return GuardVerdict(True, "OK", f"非闭合指令 ({action}) 放行", {})

    if arm_moving:
        return GuardVerdict(
            False,
            "ARM_MOVING_LOCK",
            "拒绝：机械臂仍在运动中，严禁执行夹爪闭合/初始化",
            {"action": action, "arm_moving": True},
        )

    evidence: list[str] = []
    if carrying:
        evidence.append("carrying=True")
    if ft_force_n is not None and float(ft_force_n) > 110.0:
        evidence.append(f"KWR75 |F|={float(ft_force_n):.1f} N > 110 N")
    if gripper_pos_mm is not None and float(gripper_pos_mm) >= 35.0:
        evidence.append(f"夹爪开度 {float(gripper_pos_mm):.1f} mm >= 35 mm")

    if evidence and not allow_release:
        return GuardVerdict(
            False,
            "ANTI_DROP_LOCK",
            "防掉件硬锁拦截 "
            + action
            + "（检测到带件物理证据："
            + "，".join(evidence)
            + "；确需释放请确认工件已稳坐支撑面并显式启用 --allow-release）",
            {
                "action": action,
                "evidence": evidence,
                "carrying": carrying,
                "ft_force_n": ft_force_n,
                "gripper_pos_mm": gripper_pos_mm,
            },
        )
    return GuardVerdict(
        True,
        "OK",
        "已通过物理防掉件检查" + ("（显式 --allow-release）" if allow_release else ""),
        {"action": action, "evidence": evidence, "allow_release": allow_release},
    )


def _parse_pos_arg(act: str) -> float:
    try:
        return float(act.split(":", 1)[1].strip())
    except Exception:
        return 0.0


def reconcile_payload_four_way(
    *,
    controller_mass_kg: float | None,
    ft_force_n: float | None,
    gripper_pos_mm: float | None,
    overhead_workpiece_on_table: bool | None,
    stationary: bool = True,
) -> GuardVerdict:
    """启动静止态四方负载对账（控制器负载 / KWR75 / 夹爪开度 / 顶置 USB）。

    - 运行中（stationary=False）发现任何矛盾立即拦截，绝不自动改负载档；
    - 启动前静止（stationary=True）若三项物理传感器一致指向空载或带件，但控制器残留了旧负载档，
      返回 recommended_profile 供自动纠偏（调用 set_payload.py）。
    """
    ctrl_loaded = None if controller_mass_kg is None else (float(controller_mass_kg) >= 10.0)
    ft_loaded = None if ft_force_n is None else (float(ft_force_n) >= 110.0)
    grip_loaded = None if gripper_pos_mm is None else (float(gripper_pos_mm) >= 35.0)
    # 顶置相机看到工件稳稳在工件桌上 => 机械臂一定没拿着工件（False）
    ov_loaded = None if overhead_workpiece_on_table is None else (not bool(overhead_workpiece_on_table))

    votes_loaded = [v for v in (ft_loaded, grip_loaded, ov_loaded) if v is not None]
    details = {
        "controller_mass_kg": controller_mass_kg,
        "ctrl_loaded": ctrl_loaded,
        "ft_loaded": ft_loaded,
        "grip_loaded": grip_loaded,
        "ov_loaded": ov_loaded,
        "stationary": stationary,
    }
    if not votes_loaded:
        return GuardVerdict(True, "NO_PHYSICAL_VOTE", "无额外物理传感器投票，沿用控制器负载档", details)

    # 物理传感器内部冲突（例如 KWR75 显示 155 N 但夹爪开度 < 10 mm，或顶置看到件在桌但 KWR75 > 110 N）
    if any(votes_loaded) and not all(votes_loaded):
        return GuardVerdict(
            False,
            "PHYSICAL_CONFLICT",
            f"四方负载对账冲突（KWR75={ft_loaded}, 夹爪={grip_loaded}, 顶置={ov_loaded}），请人工核查现场",
            details,
        )

    physical_loaded = bool(votes_loaded[0])
    target_profile = "workpiece" if physical_loaded else "empty"
    details["physical_loaded"] = physical_loaded
    details["recommended_profile"] = target_profile

    if ctrl_loaded is None or ctrl_loaded == physical_loaded:
        return GuardVerdict(
            True,
            "CONSISTENT",
            f"四方负载对账一致（profile={target_profile}）",
            details,
        )

    if not stationary:
        return GuardVerdict(
            False,
            "RUNTIME_PAYLOAD_MISMATCH",
            f"运行中检测到控制器负载档（loaded={ctrl_loaded}）与物理状态（{target_profile}）不一致，立即拦截",
            details,
        )

    return GuardVerdict(
        True,
        "NEEDS_STARTUP_RECONCILE",
        f"启动静止态检测到控制器残留负载档（{controller_mass_kg:.2f} kg），物理三方一致为 {target_profile}，允许自动纠偏",
        details,
    )


def check_estop_cooldown(cooldown_s: float = 60.0, marker_path: pathlib.Path = ESTOP_MARKER_PATH) -> GuardVerdict:
    """11-03 事故防线：急停/保护停后 60 s 内禁止自动续跑。"""
    if not marker_path.exists():
        return GuardVerdict(True, "OK", "无近期急停记录", {})
    try:
        data = json.loads(marker_path.read_text(encoding="utf-8"))
        age = time.time() - float(data.get("t", 0.0))
        if 0.0 <= age < float(cooldown_s):
            return GuardVerdict(
                False,
                "ESTOP_COOLDOWN",
                f"距上次急停/保护停仅 {age:.1f} s (< {cooldown_s:.0f} s)，原因={data.get('reason', '?')}，需人工确认后再运行",
                {"age_s": round(age, 1), "marker": data},
            )
    except Exception:
        pass
    return GuardVerdict(True, "OK", "急停冷却期已过", {})


def write_estop_marker(reason: str, source: str = "safety_guards", marker_path: pathlib.Path = ESTOP_MARKER_PATH) -> None:
    try:
        marker_path.write_text(
            json.dumps({"t": time.time(), "reason": str(reason), "source": str(source)}, ensure_ascii=False),
            encoding="utf-8",
        )
    except OSError:
        pass


def check_dirty_safety_files(repo_root: pathlib.Path = REPO_ROOT) -> list[str]:
    """检测关键安全/运动/C++/URDF/SRDF 路径是否有未提交改动（用于真机启动前主动提醒）。"""
    try:
        res = subprocess.run(
            ["git", "status", "--porcelain", "--", *CRITICAL_SAFETY_PATHS],
            cwd=str(repo_root),
            capture_output=True,
            text=True,
            timeout=5,
        )
        if res.returncode != 0:
            return []
        return [line.strip() for line in res.stdout.splitlines() if line.strip()]
    except Exception:
        return []
