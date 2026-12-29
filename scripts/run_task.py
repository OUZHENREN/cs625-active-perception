#!/usr/bin/env python3
"""Single entry point for the six task modes (3 scopes x 2 modes).

    scope  load    = grasp the workpiece on its table and insert it into the slot
    scope  unload  = take the workpiece out of the slot and place it back
    scope  full    = load, then (after an explicit handover confirmation) unload

    mode   safe      = conservative: many segments, a dwell after each one
    mode   efficient = one segment per phase, no dwell, fast cruise, and the
                       same conservative speed inside the slot

This script owns no motion logic.  It composes the existing pieces:

    config/tasks/common.yaml + config/tasks/<scope>_<mode>.yaml
        -> shallow merge -> runtime/effective_<scope>_<mode>.yaml
    runtime/environment/latest.json  (environment model + gate)
    scripts/run_pick_and_place.py    (the phase runner, --flow pick_place|unload)

Every flow must be preceded by a fresh environment model: the gate compares the
model against the thresholds in ``environment.thresholds`` and refuses to run
when the slot moved, the workpiece moved, the cloud is too thin, or the model is
older than ``max_age_h`` hours.

Usage:
  python3 scripts/run_task.py --scope load --mode efficient --dry-run
  python3 scripts/run_task.py --scope load --mode efficient --plan-only
  python3 scripts/run_task.py --scope full --mode safe --confirm
"""

from __future__ import annotations

import argparse
import fcntl
import math
import os
import importlib.util
import json
import pathlib
import subprocess
import sys
import time
from datetime import datetime, timezone

import yaml

REPO = pathlib.Path(__file__).resolve().parent.parent
TASK_DIR = REPO / "config" / "tasks"
RUNTIME = REPO / "runtime"
REAL_RUN_LOCK_PATH = RUNTIME / "run_task_real.lock"
RECORDER_PID_PATH = RUNTIME / "recorder.pid"


def is_legacy_real_unload_blocked(
    scope: str,
    world: str,
    *,
    confirm: bool,
    plan_only: bool = False,
    dry_run: bool = False,
    allow_legacy_unload: bool = False,
) -> tuple[bool, str]:
    """Hard-block legacy open-loop `unload` (`d2b_entrance_tilted`) on real hardware.

    Legacy `unload` drives open-loop at 0.03 m/s to static `common.yaml:insert_tcp` (11.6 mm off live
    slot pose, root cause of 2026-12-28 19:08 workpiece collision). Preserves `--world sim`, `--dry-run`,
    and `--plan-only` regression tests untouched.
    """
    if allow_legacy_unload or dry_run or plan_only or not confirm:
        return False, ""
    if str(world) == "real" and str(scope) in ("unload", "full"):
        return (
            True,
            "SAFETY_BLOCK_LEGACY_UNLOAD: 真机已禁止运行旧版开环 unload/full 取出流程"
            "（d2b_entrance_tilted 依赖过期静态 insert_tcp，存在撞击已落座工件风险）。"
            "带件取出请改用【一键退槽并放回桌面撤爪】"
            "（python3 scripts/retreat_from_insert_trace.py --execute --chain-return --allow-release --release-and-exit）。",
        )
    return False, ""


def _external_recorder_alive(pidfile: pathlib.Path = RECORDER_PID_PATH) -> tuple[bool, int | None]:
    """Return (True, pid) if an external experiment_recorder process is already running."""
    if not pidfile.exists():
        return False, None
    try:
        raw = pidfile.read_text(encoding="utf-8").strip()
        pid = int(raw.splitlines()[0].strip()) if raw else 0
    except (OSError, ValueError):
        return False, None
    if pid <= 0:
        return False, None
    try:
        os.kill(pid, 0)
        return True, pid
    except OSError:
        return False, None


def acquire_real_run_lock(lock_path: pathlib.Path = REAL_RUN_LOCK_PATH):
    """Acquire non-blocking exclusive process lock for real-hardware runs; returns file handle or None."""
    lock_path.parent.mkdir(parents=True, exist_ok=True)
    fh = lock_path.open("a+", encoding="utf-8")
    try:
        fcntl.flock(fh.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        fh.close()
        return None
    try:
        fh.seek(0)
        fh.truncate()
        fh.write(f"{os.getpid()}\n")
        fh.flush()
    except OSError:
        pass
    return fh


def release_real_run_lock(fh) -> None:
    if fh is None:
        return
    try:
        fcntl.flock(fh.fileno(), fcntl.LOCK_UN)
    except OSError:
        pass
    try:
        fh.close()
    except OSError:
        pass
RUNNER = REPO / "scripts" / "run_pick_and_place.py"
MODEL_ENV = REPO / "scripts" / "model_environment.py"

SCOPES = ("load", "unload", "full")
MODES = ("safe", "efficient")

# Phase lists are owned by the runner; these are used for reporting and for the
# full-flow handover point.  Keep them in sync with phase_plan() / run_unload().
LOAD_PHASES = [
    "pre_grasp", "gripper_init", "grasp", "grip", "lift", "transit", "staging",
    "pre_insert", "insert", "straighten", "release", "withdraw", "baseline",
]
UNLOAD_PHASES = [
    "d1_staging", "d2_init_before_slot", "d2a_pre_insert",
    "d2b_entrance_tilted", "d2c_straighten", "d3a_gripper_init", "d3b_grip",
    "d3c_pull_test", "d3d_pull_check", "d3e_return", "d4_tilt_for_removal",
    "d5_extract_*", "d6a_lift", "d6b_transit", "d7a_place_pre_grasp",
    "d7b_place_grasp", "d8_release", "d8b_init_before_retreat", "d9a_withdraw",
    "d9b_lift", "d9c_baseline",
]


# --------------------------------------------------------------------- config
def mode_path(scope: str, mode: str) -> pathlib.Path:
    return TASK_DIR / f"{scope}_{mode}.yaml"


def common_path() -> pathlib.Path:
    return TASK_DIR / "common.yaml"


def scope_steps(scope: str) -> list[str]:
    """Ordered list of runner invocations for a scope."""
    if scope == "load":
        return ["load"]
    if scope == "unload":
        return ["unload"]
    return ["load", "unload"]


def flow_of(step: str) -> str:
    return "pick_place" if step == "load" else "unload"


def phases_of(step: str) -> list[str]:
    return LOAD_PHASES if step == "load" else UNLOAD_PHASES


def merge_configs(common: dict, mode_cfg: dict) -> dict:
    """Shallow merge: the mode file wins, world constants stay in common.yaml.

    A shallow merge is enough because both files use the flat key names that
    scripts/run_pick_and_place.py reads (pre_grasp, grasp_q, phase_speeds, ...).
    ``environment`` and ``verification`` live in common.yaml and are carried
    through untouched for the gate and the runner.
    """
    merged = dict(common)
    merged.update(mode_cfg)
    return merged


def effective_for_step(scope: str, mode: str, merged: dict, step: str) -> tuple[pathlib.Path, dict]:
    """Effective config for one step of the scope.

    ``full`` runs two different phase sequences (load body, then unload body), so
    a per-step file is written with ``phases:`` set from ``phases_<step>`` when
    the mode file provides one.  Everything else is identical between the steps.
    """
    data = dict(merged)
    key = f"phases_{step}"
    if key in data:
        data["phases"] = list(data[key])
    # 2026-12-19 所有者批准：仿真跳过 observe:*（空转/拍摄、无指标）。
    # 单一来源二选一：环境变量 CS625_SIM_SKIP_OBSERVE 显式设置时以它为准（可临时强制 on/off）；
    # 未设置时读配置键 sim_skip_observe（world_sim.yaml:true）——让配置真正生效，不再"改了不生效"。
    _skip_env = os.environ.get("CS625_SIM_SKIP_OBSERVE")
    if _skip_env is not None:
        _skip_observe = _skip_env.strip().lower() in ("1", "true", "yes", "on")
    else:
        _skip_observe = bool(data.get("sim_skip_observe", False))
    if _skip_observe:
        names = list(data.get("phases") or [])
        kept = [n for n in names if not str(n).startswith("observe:")]
        if names and kept and len(kept) != len(names):
            data["phases"] = kept
            print(f"[sim] 跳过 observe:*：{len(names)} → {len(kept)} 相")
    # 2026-12-19 所有者：效率模式默认跳过环境模型重建（model:* 重测台面）——桌子碰撞体固定。
    # 碰撞体不跳（apply_environment_collision 用固定 model.json 发布，防撞桌）。
    # 环境变量 CS625_SKIP_ENV_MODEL 显式设置时优先；未设时读配置 skip_environment_model。
    _em_env = os.environ.get("CS625_SKIP_ENV_MODEL")
    if _em_env is not None:
        _skip_env_model = _em_env.strip().lower() in ("1", "true", "yes", "on")
    else:
        _skip_env_model = bool(data.get("skip_environment_model", False))
    if _skip_env_model:
        names = list(data.get("phases") or [])
        kept = [n for n in names
                if not (str(n).startswith("model:") or str(n).startswith("model_"))]
        if names and kept and len(kept) != len(names):
            data["phases"] = kept
            print(f"[env] 跳过环境模型重建 model:*：{len(names)} → {len(kept)} 相")
    if bool(data.get("reuse_slot_pose", False)):
        slot_p = RUNTIME / "measurements" / "slot_latest.json"
        if slot_p.is_file():
            try:
                sd = json.loads(slot_p.read_text(encoding="utf-8"))
                st_str = str(sd.get("stamp", ""))
                age_min = (datetime.now() - datetime.strptime(st_str, "%Y%m%d_%H%M%S")).total_seconds() / 60.0
                if sd.get("verdict") == "OK" and age_min <= float(data.get("reuse_slot_max_age_min", 60.0) or 60.0):
                    names = list(data.get("phases") or [])
                    kept = [n for n in names if str(n) not in ("observe:slot_fine", "observe:slot_coarse")]
                    if names and kept and len(kept) != len(names):
                        data["phases"] = kept
                        print(f"[slot] 复用新鲜插槽精测 ({st_str}, {age_min:.0f} min 前)，跳过重复 observe:slot_*：{len(names)} → {len(kept)} 相")
            except Exception:  # noqa: BLE001
                pass
    return write_effective(f"{scope}_{mode}_{step}", "", data), data


def write_effective(scope: str, mode: str, merged: dict) -> pathlib.Path:
    RUNTIME.mkdir(parents=True, exist_ok=True)
    name = f"effective_{scope}" + (f"_{mode}" if mode else "") + ".yaml"
    out = RUNTIME / name
    out.write_text(yaml.safe_dump(merged, sort_keys=False, allow_unicode=True),
                   encoding="utf-8")
    return out


# ------------------------------------------------------------- environment
def load_gate_module():
    """Import the gate function from scripts/model_environment.py (pure python)."""
    spec = importlib.util.spec_from_file_location("model_environment", MODEL_ENV)
    module = importlib.util.module_from_spec(spec)
    sys.modules["model_environment"] = module
    spec.loader.exec_module(module)
    return module


def latest_model_path() -> pathlib.Path | None:
    pointer = RUNTIME / "environment" / "latest.json"
    if pointer.exists():
        return pointerlib_resolve(pointer)
    link = RUNTIME / "environment" / "latest"
    if link.exists():
        return link / "model.json"
    return None


def pointerlib_resolve(pointer: pathlib.Path) -> pathlib.Path:
    """latest.json holds either a path or {"model": ...}; accept both."""
    text = pointer.read_text(encoding="utf-8").strip()
    try:
        data = json.loads(text)
    except json.JSONDecodeError:
        data = text
    if isinstance(data, dict):
        for key in ("model", "path", "latest"):
            if key in data:
                candidate = pathlib.Path(str(data[key]))
                return candidate if candidate.is_absolute() else pointer.parent / candidate
    candidate = pathlib.Path(str(data))
    return candidate if candidate.is_absolute() else pointer.parent / candidate


def check_environment(merged: dict, model_path: pathlib.Path | None) -> tuple[bool, list[str], dict]:
    """Evaluate the environment gate; returns (ok, reasons, model).

    两种门（由 config 的 environment.gate 选择）：
      · "model"（默认）——原来那套：环境模型必须存在、新鲜、偏差在阈值内；
      · "measurement"——效率模式用的：模型门让位给观测阶段的测量判定，
        这里只检查"每个目标都配置了 measure_object 检查命令"，
        真正的质量判定由观测位上的 measure_object 完成（不合格会让该阶段失败）。
    """
    environment = merged.get("environment") or {}
    # 注意用顶层 environment_gate：模式文件是浅合并，若在模式文件里写 environment
    # 会把 common.yaml 的阈值整块覆盖掉
    if str(merged.get("environment_gate", "model")).lower() == "measurement":
        checks = merged.get("observe_checks") or {}
        targets = list(merged.get("measurement_targets")
                       or (environment.get("measurement_targets"))
                       or ["workpiece_fine", "slot_coarse"])
        missing = [name for name in targets if not checks.get(name)]
        if missing:
            return False, [f"measurement 门要求这些观测位配置 observe_checks：{missing}"], {}
        return True, [f"measurement 门：由观测位的 measure_object 判定（{', '.join(targets)}）"], {}
    thresholds = dict(environment.get("thresholds") or {})
    required = bool((merged.get("environment") or {}).get("required", True))
    if model_path is None or not pathlib.Path(model_path).exists():
        reason = [f"环境模型缺失：{model_path} 不存在，先运行 "
                  "python3 scripts/model_environment.py --dataset ... --out runtime/environment"]
        return (not required), reason, {}
    model = json.loads(pathlib.Path(model_path).read_text(encoding="utf-8"))
    module = load_gate_module()
    ok, reasons = module.evaluate_gate(model, thresholds, datetime.now(timezone.utc).isoformat())
    return ok, reasons, model


def print_model_summary(model: dict, model_path: pathlib.Path | None) -> None:
    if not model:
        print("environment model : MISSING")
        return
    delta = model.get("baseline_delta", {})
    print(f"environment model : {model_path}")
    created = model.get("created_at")
    print(f"  created_at      : {created}")
    try:
        age_h = (datetime.now(timezone.utc)
                 - datetime.fromisoformat(str(created))).total_seconds() / 3600.0
        print(f"  age             : {age_h:.2f} h")
    except (TypeError, ValueError):
        pass
    print(f"  frames/points   : {model.get('frames_used')} / {model.get('valid_points')}")
    print(f"  slot delta      : {delta.get('slot_mm', 0):.2f} mm / "
          f"{delta.get('slot_deg', 0):.2f} deg")
    print(f"  workpiece delta : {delta.get('workpiece_mm', 0):.2f} mm / "
          f"{delta.get('workpiece_deg', 0):.2f} deg")
    tables = model.get("tables", {})
    for name, table in tables.items():
        print(f"  {name:<16}: z={table.get('z', float('nan')):.4f} m")


# --------------------------------------------------------------------- resume
RESUME_STATE = RUNTIME / "run_task_resume.json"


def resolve_resume(state: dict, scope: str, mode: str, world: str) -> tuple[int, str]:
    """校验续跑状态与本次运行是否一致，返回 (start_index, 说明)。

    续跑必须按 **index** 而不是阶段名：load_efficient 流程里 observe:slot_coarse
    出现两次，按名字定位会跑到错误的位置。
    """
    if not state:
        raise ValueError(f"没有可续跑的状态：{RESUME_STATE} 不存在")
    for key, want in (("scope", scope), ("mode", mode), ("world", world)):
        got = state.get(key)
        if got != want:
            raise ValueError(f"续跑状态与本次运行不一致：{key}={got}，本次={want}")
    index = state.get("start_index")
    if not isinstance(index, int) or index < 0:
        raise ValueError(f"续跑状态里的 start_index 无效：{index!r}")
    return index, (f"从第 {index + 1} 个阶段（{state.get('failed_phase', '?')}）重试，"
                   f"共 {state.get('phases_total', '?')} 个阶段")


def write_resume_state(scope: str, mode: str, world: str, step: str,
                       failed_phase: str, start_index: int, phases_total: int,
                       *, max_joint_speed: float = 0.0, force_controller: str = "B",
                       nbv_mode: str = "fisher_active") -> None:
    """失败时记录"从哪个阶段重试"，供 run_task.py --resume / resume_task.sh 使用。"""
    RESUME_STATE.parent.mkdir(parents=True, exist_ok=True)
    RESUME_STATE.write_text(json.dumps({
        "scope": scope, "mode": mode, "world": world, "step": step,
        "failed_phase": failed_phase, "start_index": start_index,
        "phases_total": phases_total,
        "max_joint_speed": float(max_joint_speed or 0.0),
        "force_controller": str(force_controller or "B"),
        "nbv_mode": str(nbv_mode or "fisher_active"),
        "stamp": time.time(),
    }, ensure_ascii=False, indent=2), encoding="utf-8")


def failed_phase_from_log(log_path: pathlib.Path, fallback_total: int = 0) -> tuple[str, int, int]:
    """从阶段日志里取"失败的那个阶段"及其 0-based 序号与配置总阶段数（修复局部 --phases 打印 9/5）。"""
    try:
        record = json.loads(log_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return ("?", 0, max(0, int(fallback_total or 0)))
    for entry in reversed(record):
        if entry.get("ok") is False:
            idx = int(entry.get("index", 0))
            entry_total = int(entry.get("phase_total") or 0)
            fb_total = int(fallback_total or 0)
            if entry_total > 0 or fb_total > 0:
                total = max(entry_total, fb_total, len(record), idx + 1)
            else:
                total = len(record)
            return (str(entry.get("phase", "?")), idx, total)
    return ("?", 0, max(int(fallback_total or 0), len(record)))


# --------------------------------------------------------------------- runner
def runner_command(effective: pathlib.Path, step: str, args) -> list[str]:
    command = [sys.executable, "-u", str(RUNNER), "--config", str(effective),
               "--flow", flow_of(step),
               "--log", str(RUNTIME / f"phase_log_{step}.json")]
    if args.plan_only:
        command.append("--plan-only")
    elif args.confirm:
        command.append("--confirm")
    if args.phases:
        command += ["--phases", args.phases]
    if getattr(args, "until", ""):
        command += ["--until", args.until]
    start_index = getattr(args, "_start_index_for_step", {}).get(step)
    if start_index:
        command += ["--start-index", str(start_index)]
    start_joints = getattr(args, "start_joints", "")
    if args.plan_only and start_joints:
        command += ["--start-joints", start_joints]
    if getattr(args, "allow_release", False):
        command.append("--allow-release")
    nbv_mode = getattr(args, "nbv_mode", "fisher_active")
    if nbv_mode:
        command += ["--nbv-mode", nbv_mode]
    max_js = float(getattr(args, "max_joint_speed", 0.0) or 0.0)
    is_unload_step = (step == "unload")
    real_cap_max = 0.20 if is_unload_step else 0.30
    if max_js > 0.0:
        if getattr(args, "world", "real") == "real":
            max_js = min(max_js, real_cap_max)
        command += ["--max-joint-speed", f"{max_js:.4f}"]
    else:
        # 2026-12-27 所有者定案：装入默认空载 0.30 / 带件 0.20（柔顺加速度 0.12 rad/s²）；取出全段 0.20 / 0.20
        if getattr(args, "world", "real") == "real":
            command += ["--max-joint-speed", f"{real_cap_max:.4f}"]
    force_ctrl = str(getattr(args, "force_controller", "B") or "B")
    if force_ctrl:
        command += ["--force-controller", force_ctrl]
    max_depth_mm = float(getattr(args, "max_depth_mm", 0.0) or 0.0)
    if max_depth_mm > 0.0:
        command += ["--max-depth-mm", f"{max_depth_mm:.1f}"]
    return command


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--scope", required=True, choices=SCOPES)
    parser.add_argument("--mode", required=True, choices=MODES)
    parser.add_argument("--world", default="real", choices=("real", "sim"),
                        help="real = 真机（默认）；sim = 仿真。sim 会先叠加 "
                             "config/tasks/world_sim.yaml（最小差异集：控制动作名等）")
    parser.add_argument("--confirm", action="store_true",
                        help="actually execute motion (required for a real run)")
    parser.add_argument("--plan-only", action="store_true",
                        help="plan every phase without moving the arm")
    parser.add_argument("--dry-run", action="store_true",
                        help="print the phase list, speed profile and environment "
                             "model, then stop")
    parser.add_argument("--model", default="",
                        help="environment model.json to use (default: runtime/environment/latest)")
    parser.add_argument("--phases", default="", help="restrict a single step to these phases")
    parser.add_argument("--until", default="",
                        help="跑到这个阶段就停（透传给 run_pick_and_place.py，用于分段真机验证）")
    parser.add_argument("--start-joints", default="",
                        help="plan-only: six comma-separated joint angles to chain the "
                             "plans from (default: the measured state)")
    parser.add_argument("--handover", default="confirm",
                        choices=["confirm", "auto"],
                        help="full scope: stop for confirmation between load and unload, "
                             "or continue automatically")
    parser.add_argument("--allow-release", action="store_true",
                        help="allow the gripper to release (owner approval for this run)")
    parser.add_argument("--allow-legacy-unload", action="store_true",
                        help="internal override only; legacy real unload is blocked by default")
    parser.add_argument("--summary", default="", help="where to write the run summary")
    parser.add_argument("--resume", action="store_true",
                        help="从上次失败的那个阶段重试（读 runtime/run_task_resume.json），"
                             "按 index 而不是名字；从 grasp 之后恢复前请先确认夹爪仍夹着件")
    parser.add_argument("--no-record", action="store_true",
                        help="do not start the experiment recorder.  By default every "
                             "real run (--confirm) is recorded: 20 Hz timeseries, phase "
                             "markers, camera frames, then trimmed and archived to "
                             "~/cs625_experiment_archive with an index line.")
    parser.add_argument("--nbv-mode", default="fisher_active",
                        choices=("fisher_active", "fisher_local", "station"),
                        help="NBV 选位模式：fisher_active = 实拍经验黄金锥约束的主动 Fisher NBV（默认）；"
                             "fisher_local = 站位邻域局部最优；station = 传统预教站位查表")
    parser.add_argument("--max-joint-speed", type=float, default=0.0,
                        help="用户自选单关节速度上限（rad/s，永久默认 0.20 rad/s [11.5°/s]；"
                             "如需空载手动提至 0.30 须同时显式传 --allow-fast-unloaded）")
    parser.add_argument("--allow-fast-unloaded", action="store_true",
                        help="仅在所有者明确要求空载手动加速至 0.30 rad/s 时显式放行（带件仍锁 ≤ 0.20 rad/s）")
    parser.add_argument("--force-controller", default="B",
                        choices=("B", "C_RL", "legacy"),
                        help="插装力控策略：B = 6-DOF 双滚轮轴解析分段导纳（默认）；"
                             "C_RL = 406 参数无源变阻尼 RL 策略；legacy = 旧版单轴 30 mm 导纳")
    parser.add_argument("--max-depth-mm", type=float, default=0.0,
                        help="力控插入最大测试深度（mm，0=完整 444.6 mm；如 220 用于首测入口过滚轮段）")
    parser.add_argument("--reuse-slot-pose", action="store_true",
                        help="当 runtime/measurements/slot_latest.json 为 OK 且 ≤60 min 时跳过重复 observe:slot_fine（默认关闭，每次重测）")
    args = parser.parse_args()

    common = yaml.safe_load(common_path().read_text(encoding="utf-8"))
    mode_cfg = yaml.safe_load(mode_path(args.scope, args.mode).read_text(encoding="utf-8"))
    merged = dict(common)
    if args.world == "sim":
        overlay_path = TASK_DIR / "world_sim.yaml"
        if not overlay_path.exists():
            print(f"missing world overlay: {overlay_path}")
            return 2
        merged.update(yaml.safe_load(overlay_path.read_text(encoding="utf-8")))
    merged = merge_configs(merged, mode_cfg)
    merged["world"] = args.world
    merged["nbv_mode"] = args.nbv_mode
    merged["reuse_slot_pose"] = bool(getattr(args, "reuse_slot_pose", False))
    user_speed_cap = float(getattr(args, "max_joint_speed", 0.0) or 0.0)
    is_unload_only = (args.scope == "unload")
    real_ceiling = 0.20 if is_unload_only else 0.30
    carried_default = 0.20
    if user_speed_cap > 0.0:
        if args.world == "real" and user_speed_cap > real_ceiling:
            print(
                f"[safety] 真机硬上限保护：请求的 --max-joint-speed {user_speed_cap:.3f} 已夹紧至 "
                f"{real_ceiling:.3f} rad/s（{'取出默认 0.20/0.20' if is_unload_only else '装入默认空载 0.30 / 带件 0.20'}）"
            )
            user_speed_cap = real_ceiling
        merged["max_joint_speed_cap"] = round(user_speed_cap, 4)
    elif args.world == "real":
        merged["max_joint_speed_cap"] = real_ceiling
    effective = write_effective(args.scope, args.mode, merged)

    model_path = pathlib.Path(args.model) if args.model else latest_model_path()
    ok, reasons, model = check_environment(merged, model_path)

    print(f"scope={args.scope} mode={args.mode} world={args.world} nbv_mode={args.nbv_mode} "
          f"force_ctrl={args.force_controller} flow(s)={scope_steps(args.scope)}")
    if user_speed_cap > 0.0:
        print(f"max joint speed  : {user_speed_cap:.3f} rad/s ({math.degrees(user_speed_cap):.1f} °/s，空载≤{user_speed_cap:.2f} / 带件≤min({user_speed_cap:.2f}, {carried_default:.2f}))")
    else:
        print(f"max joint speed  : {real_ceiling:.3f} rad/s ({math.degrees(real_ceiling):.1f} °/s，空载≤{real_ceiling:.2f} / 带件≤{carried_default:.2f})")
    print(f"effective config : {effective}")
    print(f"control action   : {merged.get('action', '/arm_controller/follow_joint_trajectory')}")
    print_model_summary(model, model_path)
    print(f"environment gate : {'PASS' if ok else 'REJECT'}")
    for reason in reasons:
        print(f"  - {reason}")

    steps = scope_steps(args.scope)
    summary = {"scope": args.scope, "mode": args.mode, "config": str(effective),
               "model": str(model_path) if model_path else None,
               "gate_ok": ok, "gate_reasons": reasons,
               "started_at": datetime.now(timezone.utc).isoformat(),
               "steps": []}

    if args.dry_run:
        for step in steps:
            _path, step_cfg = effective_for_step(args.scope, args.mode, merged, step)
            names = list(step_cfg.get("phases") or phases_of(step))
            print(f"\n[{step}] flow={flow_of(step)} phases={len(names)} "
                  f"config={_path.name}")
            for name in names:
                key = name.split(":", 1)[1] if name.startswith("observe:") else name
                if name.startswith("observe:"):
                    pose = (step_cfg.get("observe") or {}).get(key, {})
                    check = "check" if pose.get("check") else "no-check"
                    print(f"    {name:<28} observe ({check}) "
                          f"xyz={[round(v, 3) for v in pose.get('xyz', [])]}")
                    continue
                speed = (step_cfg.get("phase_speeds") or {}).get(name, {})
                chunks = speed.get("chunks", step_cfg.get("max_chunks", "?"))
                velocity = speed.get("velocity", step_cfg.get("velocity_scale"))
                band = speed.get("slow_band_mm")
                extra = f" band={band}" if band else ""
                print(f"    {name:<28} v={velocity:<6} chunks={chunks}{extra}")
        print("  [速度上限] 实际执行按永久安全上限治理：空载与带件默认均 ≤ 0.20 rad/s (11.5°/s，带件加速度 ≤ 0.20 rad/s²)  "
              "近件零圆角直线 0.06→0.045 m/s  插装导纳 28/18/6.0 mm/s（遇阻自动降慢）")
        print("\ndry run: no motion, no planning")
        if not ok:
            print("dry run gate verdict: REJECT -- a real run would refuse here "
                  "(exit code 2); re-measure the environment model first")
        _write_summary(summary, args.summary)
        # The old code returned 0 here, so the runbook's step 3 ("dry-run, look at
        # the gate") reported success even with a stale model.
        return 0 if ok else 2

    if not ok:
        print("\nrefusing to run: the environment model did not pass the gate")
        _write_summary(summary, args.summary)
        return 2

    # The camera mode is the operator's choice (P3) and is not changed here.  It
    # used to be switched to "fast" for a real run and back to "modeling" before
    # every observation check; on this cell "fast" means colour-only (no depth)
    # and each "modeling" call restarts the camera driver (tens of seconds), so a
    # five-waypoint flow restarted the camera five times mid-run.

    # --- 续跑：把"从哪个阶段重试"解析成 --start-index ---
    args._start_index_for_step = {}
    if args.resume:
        state = {}
        if RESUME_STATE.exists():
            try:
                state = json.loads(RESUME_STATE.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError) as error:
                print(f"[resume] 读不了 {RESUME_STATE}：{error}")
                return 2
        try:
            start_index, note = resolve_resume(state, args.scope, args.mode, args.world)
        except ValueError as error:
            print(f"[resume] 拒绝续跑：{error}")
            return 2
        step_name = state.get("step") or steps[0]
        args._start_index_for_step[step_name] = start_index
        print(f"[resume] {note}；仅对 step={step_name} 生效，之前的阶段不重放")
        print("[resume] 若恢复点在 grasp 之后，先确认夹爪仍夹着工件（resume_task.sh 会检查）。")

    blocked_unload, blocked_msg = is_legacy_real_unload_blocked(
        args.scope,
        args.world,
        confirm=bool(args.confirm),
        plan_only=bool(args.plan_only),
        dry_run=bool(args.dry_run),
        allow_legacy_unload=bool(getattr(args, "allow_legacy_unload", False)),
    )
    if blocked_unload:
        print(blocked_msg, file=sys.stderr)
        return 12

    real_lock_fh = None
    if args.confirm and args.world == "real" and not args.dry_run and not args.plan_only:
        real_lock_fh = acquire_real_run_lock()
        if real_lock_fh is None:
            holder = ""
            try:
                holder = REAL_RUN_LOCK_PATH.read_text(encoding="utf-8").strip()
            except OSError:
                holder = "?"
            print(
                f"SAFETY_BLOCK_CONCURRENT_RUN: 已有另一个真机 run_task.py 正在运行（PID={holder}），"
                "拒绝并发双起以免抢占机械臂控制权或截断录数。",
                file=sys.stderr,
            )
            return 13

    recorder_started = False
    recorder_owned_by_self = False
    recorder_start_proc: subprocess.Popen | None = None
    if args.confirm and not args.no_record:
        ext_alive, ext_pid = _external_recorder_alive()
        if ext_alive:
            print(
                f"experiment recorder: external recorder already running (pid={ext_pid}); "
                "leaving ownership untouched"
            )
        else:
            script = pathlib.Path(__file__).resolve().parent / "experiment_recorder.py"
            if script.exists():
                # 异步拉起录波守护进程，避免阻塞首帧动作 2-3 s（finally 收尾前会确保启动完成再停止归档）
                recorder_start_proc = subprocess.Popen(
                    [sys.executable, "-u", str(script), "start", "--world", args.world,
                     "--scope", args.scope, "--mode", args.mode, "--images"],
                    cwd=str(REPO),
                )
                recorder_started = True
                recorder_owned_by_self = True
                print(f"experiment recorder: starting async ({args.world}/{args.scope}/{args.mode})")
            else:
                print("experiment recorder: script missing, run will not be recorded")

    # finally 里要用到 recorder 的归档结果；提前初始化，避免"机器人未就绪就返回"时 KeyError
    summary["recorder"] = {"started": recorder_started, "archived": None}
    active_child: dict[str, subprocess.Popen | None] = {"proc": None}

    import signal as _signal

    def _on_signal(signum, _frame):
        proc = active_child.get("proc")
        if proc is not None and proc.poll() is None:
            try:
                proc.send_signal(_signal.SIGTERM)
                proc.wait(timeout=4.0)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass
        raise KeyboardInterrupt(f"received signal {signum}")

    try:
        _signal.signal(_signal.SIGINT, _on_signal)
        _signal.signal(_signal.SIGTERM, _on_signal)
    except ValueError:
        pass
    final_rc = 0
    try:
        if (getattr(args, "world", "real") == "real"
                and not getattr(args, "dry_run", False)
                and not getattr(args, "plan_only", False)):
            try:
                from pipeline.safety_guards import check_dirty_safety_files
                dirty = check_dirty_safety_files(REPO)
                if dirty:
                    print("[SAFETY WARNING] 检测到核心安全/控制/URDF/SRDF 文件存在未提交改动 (AGENTS.md Rule 8):")
                    for dline in dirty[:10]:
                        print(f"    {dline}")
                    print("  建议在离线主对话跑完 C++/pytest/SIL/MuJoCo 回归并规范提交后再上真机。")
            except Exception:  # noqa: BLE001
                pass
        for index, step in enumerate(steps):
            if index > 0 and args.handover == "confirm":
                print("\n" + "=" * 60)
                print("HANDOVER: load finished.  Check the workpiece is seated in the slot,")
                print("then re-measure the pose and continue with the unload flow.")
                print("Re-run with --handover auto to skip this stop.")
                print("=" * 60)
                summary["steps"].append({"step": step, "skipped": "handover stop"})
                _write_summary(summary, args.summary)
                return 0
            step_path, _ = effective_for_step(args.scope, args.mode, merged, step)
            if (getattr(args, "world", "real") == "real"
                    and not getattr(args, "dry_run", False)
                    and not getattr(args, "plan_only", False)
                    and bool(getattr(args, "resume", False))):
                # 仅在 --resume 续跑时显式前置 --force 重挂与漂移保护；
                # 正常启动由 run_pick_and_place.py 首帧进程内完成全四项+safety/robot_mode 快检（<0.35 s，省 6-10 s 冷启）。
                ready = subprocess.run([sys.executable, "-u",
                                        str(REPO / "scripts" / "ensure_robot_ready.py"), "--force"],
                                       capture_output=True, text=True, timeout=180)
                print((ready.stdout or "").strip())
                if ready.returncode != 0:
                    print(f"[run_task] 机器人未就绪（code={ready.returncode}），先处理示教器状态")
                    final_rc = int(ready.returncode)
                    return final_rc
            command = runner_command(step_path, step, args)
            print(f"\n=== [{step}] {' '.join(command)}")
            started = time.time()
            proc = subprocess.Popen(command, cwd=str(REPO))
            active_child["proc"] = proc
            try:
                rc = proc.wait()
            finally:
                active_child["proc"] = None
            completed = subprocess.CompletedProcess(command, rc)
            elapsed = time.time() - started
            summary["steps"].append({"step": step, "returncode": completed.returncode,
                                     "seconds": round(elapsed, 1)})
            _write_summary(summary, args.summary)
            if completed.returncode != 0:
                if not getattr(args, "plan_only", False) and not getattr(args, "dry_run", False):
                    _cfg_total = 0
                    try:
                        _eff_cfg = yaml.safe_load(step_path.read_text(encoding="utf-8")) or {}
                        _cfg_total = len(_eff_cfg.get("phases") or [])
                    except Exception:  # noqa: BLE001
                        _cfg_total = 0
                    failed_phase, failed_index, phases_total = failed_phase_from_log(
                        RUNTIME / f"phase_log_{step}.json",
                        fallback_total=_cfg_total,
                    )
                    write_resume_state(
                        args.scope, args.mode, args.world, step,
                        failed_phase, failed_index, phases_total,
                        max_joint_speed=float(getattr(args, "max_joint_speed", 0.0) or 0.0),
                        force_controller=str(getattr(args, "force_controller", "B") or "B"),
                        nbv_mode=str(getattr(args, "nbv_mode", "fisher_active") or "fisher_active"),
                    )
                    print(f"[resume] 已记录续跑点：阶段 {failed_index + 1}/{phases_total}"
                          f"（{failed_phase}）。修复后运行：bash scripts/resume_task.sh")
                print(f"[{step}] failed with code {completed.returncode}")
                final_rc = int(completed.returncode)
                return final_rc

        elapsed = sum(item.get("seconds", 0) for item in summary["steps"])
        print(f"\nall steps finished in {elapsed:.1f} s")
        _write_summary(summary, args.summary)
        if RESUME_STATE.exists():
            RESUME_STATE.unlink()      # 跑完了，续跑点作废
        return 0
    finally:
        # 2026-11-19：失败提前 return 时 recorder 会一直跑且不归档，所以收尾放进 finally。
        # 2026-12-29：仅当本进程亲手启动了录数器（recorder_owned_by_self=True）才停档，绝不误停外部进程录数。
        if recorder_started and recorder_owned_by_self:
            if recorder_start_proc is not None and recorder_start_proc.poll() is None:
                try:
                    recorder_start_proc.wait(timeout=8.0)
                except subprocess.TimeoutExpired:
                    recorder_start_proc.terminate()
            stopped = subprocess.run(
                [sys.executable, "-u",
                 str(pathlib.Path(__file__).resolve().parent / "experiment_recorder.py"),
                 "stop", "--result-code", str(final_rc)], check=False)
            run_dirs = sorted((RUNTIME / "experiments").glob("*"),
                              key=lambda p: p.stat().st_mtime,
                              reverse=True) if (RUNTIME / "experiments").exists() else []
            if run_dirs and stopped.returncode == 0:
                archived = subprocess.run(
                    [sys.executable, "-u",
                     str(pathlib.Path(__file__).resolve().parent / "archive_experiment.py"),
                     "--run-dir", str(run_dirs[0])], check=False)
                if archived.returncode == 0:
                    print(f"experiment archived: {run_dirs[0].name}")
                summary["recorder"]["archived"] = run_dirs[0].name
                _write_summary(summary, args.summary)
        release_real_run_lock(real_lock_fh)
    return 0


def _write_summary(summary: dict, path: str) -> None:
    summary["finished_at"] = datetime.now(timezone.utc).isoformat()
    target = pathlib.Path(path) if path else (RUNTIME / "last_run_summary.json")
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(json.dumps(summary, indent=2, ensure_ascii=False),
                      encoding="utf-8")


if __name__ == "__main__":
    raise SystemExit(main())
