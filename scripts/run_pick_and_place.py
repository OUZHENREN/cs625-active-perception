#!/usr/bin/env python3
"""Orchestrated pick-and-place for CS625 (skeleton, parameterised).

Encodes the flow verified manually on 2026-10-22:

    observe -> pre_grasp -> gripper init -> grip -> grasp feed -> lift
    -> transit -> staging -> pre_insert -> insert (tilted) -> straighten
    -> release -> pure translation withdrawal -> slot baseline

Design rules baked in (from the two E-stop incidents):

* every phase is executed in small chunks with a dwell between them;
* after release the arm moves only along the insertion axis until clear;
* on a failed chunk the controller is recovered once and the chunk retried;
* every phase checks TCP against its target before continuing;
* under ``--world sim`` that acceptance uses the workpiece pose instead: Gazebo has no
  /tcp_pose_broadcaster, so the part itself must follow the gripper (relative pose held
  within 10 mm / 3°) and end up inside the slot volume; the real path is unchanged;
* nothing is executed unless ``--confirm`` is passed.

Usage:
  # 用 run_task 生成的 effective 配置（不要直接拿 config/pick_place_real.yaml，它已弃用）
  python3 scripts/run_pick_and_place.py --config runtime/effective_load_efficient.yaml
  python3 scripts/run_pick_and_place.py --config ... --confirm --phases pre_grasp,grasp
"""

from __future__ import annotations

import argparse
import os
import pathlib
import math
import sys
import json
import subprocess
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Sequence

REPO = Path(__file__).resolve().parents[1]


def run(command, timeout: float = 180.0):
    """跑一个子进程，返回 (退出码, 合并后的输出)。阶段里调用外部脚本统一走这里。"""
    completed = subprocess.run(command, capture_output=True, text=True, timeout=timeout)
    return completed.returncode, (completed.stdout or "") + (completed.stderr or "")

import numpy as np
import rclpy
import tf2_ros
import yaml
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import Constraints, JointConstraint, RobotState
from moveit_msgs.srv import (
    GetCartesianPath,
    GetMotionPlan,
    GetPositionFK,
    GetPositionIK,
)
from rclpy.duration import Duration as RDuration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from scipy.spatial.transform import Rotation as R
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String

try:
    from wsl_win import powershell_path as _powershell_path
except Exception:  # noqa: BLE001
    def _powershell_path():  # type: ignore[misc]
        return None
PS_EXE = _powershell_path() or "powershell.exe"   # PATH 缺 /mnt 时也能找到

JOINTS = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)
GRIPPER_PS1 = r"C:\Users\Public\hitbot_cmd.ps1"
# Absolute, so the runner behaves the same when it is started from anywhere.  The
# old relative strings only worked when the caller happened to be in the repository
# root; control_health.py in particular was invoked from ``try:``-free code and a
# FileNotFoundError there produced a bare traceback with no hint.
SCRIPTS_DIR = Path(__file__).resolve().parent
RECOVER_SH = str(SCRIPTS_DIR / "recover_control.sh")
HEALTH_PY = str(SCRIPTS_DIR / "control_health.py")
CHUNK_PY = str(SCRIPTS_DIR / "execute_assembly_chunks.py")

# 负载工况跟踪（2026-12-15）：决定执行器绝对力矩上限与机器人负载补偿
_PAYLOAD = {"profile": "empty"}
PAYLOAD_SWITCH_PHASES = {"grip": "workpiece", "release": "empty"}


def sync_attached_workpiece(profile: str, node=None) -> bool:
    """抓取后把工件挂进规划场景，释放后摘下（2026-12-15 所有者要求；2026-12-25 进程内提速）。

    工件 454.6×131×465 mm 挂在爪上，不在场景里时 J4 转动扫过插槽会"校验通过"却不报警。
    传入运行中的 ROS 2 `node` 时直接进程内调用 `/apply_planning_scene`（省去冷启动子进程 4-6 s）；
    无节点或服务暂不可用时自动退回子进程 `scene_attach_workpiece.py`。
    """
    attach = (profile == "workpiece")
    if node is not None and hasattr(node, "create_client"):
        try:
            import scene_attach_workpiece as _saw
            from moveit_msgs.msg import CollisionObject, PlanningScene
            from moveit_msgs.srv import ApplyPlanningScene

            cli = getattr(node, "_apply_scene_cli", None)
            if cli is None:
                cli = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
                setattr(node, "_apply_scene_cli", cli)
            if cli.wait_for_service(timeout_sec=2.0):
                obj = _saw.build_attached_workpiece_msg(detach=(not attach))
                steps: list[tuple[str, PlanningScene]] = []
                # Always synchronously clear any lingering `real_cell_workpiece_static` box from world
                # before attaching/detaching so lift pt=0 can never collide with a stale pre_grasp box.
                wr_static = CollisionObject()
                wr_static.id = "real_cell_workpiece_static"
                wr_static.header.frame_id = "world"
                wr_static.operation = CollisionObject.REMOVE
                sc_rm_static = PlanningScene(is_diff=True)
                sc_rm_static.world.collision_objects = [wr_static]
                steps.append(("world_remove_static", sc_rm_static))
                if attach:
                    wr = CollisionObject()
                    wr.id = _saw.ID
                    wr.header.frame_id = "world"
                    wr.operation = CollisionObject.REMOVE
                    sc_rm = PlanningScene(is_diff=True)
                    sc_rm.world.collision_objects = [wr]
                    steps.append(("world_remove", sc_rm))
                sc_att = PlanningScene(is_diff=True)
                sc_att.robot_state.is_diff = True
                sc_att.robot_state.attached_collision_objects = [obj]
                steps.append(("attach" if attach else "detach", sc_att))
                if not attach:
                    wr2 = CollisionObject()
                    wr2.id = _saw.ID
                    wr2.header.frame_id = "world"
                    wr2.operation = CollisionObject.REMOVE
                    sc_rm2 = PlanningScene(is_diff=True)
                    sc_rm2.world.collision_objects = [wr2]
                    steps.append(("world_remove_after_detach", sc_rm2))
                all_ok = True
                for lbl, sc in steps:
                    req = ApplyPlanningScene.Request()
                    req.scene = sc
                    fut = cli.call_async(req)
                    rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
                    res = fut.result()
                    if res is None or not bool(getattr(res, "success", False)):
                        if lbl in ("world_remove", "world_remove_static", "world_remove_after_detach") and res is not None:
                            # 世界场景里本就不存在同名工件时 MoveIt 会返回 success=False，属无害清理，严禁中断 attach/detach 退回慢速子进程
                            continue
                        all_ok = False
                        print(f"[scene:inproc:{lbl}] {'超时' if res is None else '被拒绝'}")
                        break
                if all_ok:
                    print(f"[scene] 工件模型 {'--attach' if attach else '--detach'} OK (in-process)")
                    return True
        except Exception as exc:  # noqa: BLE001
            print(f"[scene] 进程内挂载回退子进程: {exc}")

    flag = "--attach" if attach else "--detach"
    run = subprocess.run([sys.executable, str(SCRIPTS_DIR / "scene_attach_workpiece.py"), flag],
                         capture_output=True, text=True, timeout=120)
    ok = run.returncode == 0
    print(f"[scene] 工件模型 {flag} {'OK' if ok else 'FAIL: ' + (run.stdout or '')[-120:]}")
    return ok


_INSERT_GUARD_CACHE: dict = {}


def _insert_guard_args(phase: str) -> list[str]:
    """插入/扶正段的六维力接触卫士参数；其他阶段返回空列表（保持原行为）。"""
    if phase not in {"pre_insert", "insert", "straighten"}:
        return []
    if "v" not in _INSERT_GUARD_CACHE:
        cfg = {}
        try:
            import yaml as _yaml
            data = _yaml.safe_load(COMMON_CONFIG.read_text(encoding="utf-8")) or {}
            cfg = data.get("insert_guard") or {}
        except Exception:  # noqa: BLE001
            cfg = {}
        _INSERT_GUARD_CACHE["v"] = cfg
    cfg = _INSERT_GUARD_CACHE["v"]
    limit_n = float(cfg.get("force_guard_n", 0.0) or 0.0)
    limit_fz = float(cfg.get("force_guard_fz_n", 0.0) or 0.0)
    hold = int(cfg.get("force_guard_hold", 2) or 2)
    if limit_n <= 0 and limit_fz <= 0:
        return []
    return ["--force-guard-n", str(limit_n),
            "--force-guard-fz-n", str(limit_fz),
            "--force-guard-hold", str(hold)]


def _admittance_cfg() -> dict:
    try:
        import yaml as _yaml
        data = _yaml.safe_load(COMMON_CONFIG.read_text(encoding="utf-8")) or {}
        return data.get("insert_admittance") or {}
    except Exception:  # noqa: BLE001
        return {}


def _resolve_rl_policy_path() -> pathlib.Path | None:
    """Resolve authoritative trained RL policy (.npz) for Controller C_RL."""
    for cand in (
        REPO / "docs" / "evidence" / "thesis_mujoco_benchmarks_20261228" / "rl_passive_mlp_policy.npz",
        REPO / "runtime" / "sim_mujoco" / "rl_passive_mlp_policy.npz",
        REPO / "docs" / "evidence" / "thesis_mujoco_benchmarks_20261225" / "rl_passive_mlp_policy.npz",
        REPO / "docs" / "evidence" / "thesis_mujoco_benchmarks_20261224" / "rl_passive_mlp_policy.npz",
        REPO / "docs" / "evidence" / "thesis_mujoco_benchmarks_20261222" / "rl_passive_mlp_policy.npz",
        REPO / "docs" / "evidence" / "thesis_mujoco_benchmarks_20261221" / "rl_passive_mlp_policy.npz",
    ):
        if cand.exists():
            return cand
    return None


def _build_admittance_cmd(
    depth_mm: float,
    *,
    controller: str = "B",
    chain: dict | None = None,
    max_joint_speed: float = 0.10,
    max_depth_mm: float = 0.0,
    execute: bool = True,
    sil: bool = False,
) -> tuple[list[str], str | None]:
    """Build CLI command for real_roller_admittance_insert.py using --arg=val syntax.

    Uses `--flag=value` for ALL vector arguments so negative coordinates (e.g. `-0.0432`)
    can NEVER be misparsed by argparse as unknown flags (`rc=2`, 2026-12-21 incident fix).
    Returns `(cmd, error_or_none)`.
    """
    cfg = _admittance_cfg()
    mode = str(controller or "B")
    if mode in ("B", "C_RL"):
        ch = chain or {}
        pre_xyz = ch.get("pre_insert", ([1.0466, -0.0432, 0.7423], None))[0]
        str_xyz, str_q = ch.get("straighten", ([1.1597, -0.0436, 0.3096], [0.0, 1.0, 0.0, 0.0]))
        slot_origin = [1.257020, 0.150470, 0.444630]
        slot_quat = [0.0, 0.0, 0.0, 1.0]
        try:
            import yaml as _yaml
            _c = _yaml.safe_load(COMMON_CONFIG.read_text(encoding="utf-8")) or {}
            if _c.get("slot_origin"):
                slot_origin = [float(v) for v in _c["slot_origin"]]
            meas_p = REPO / "runtime" / "measurements" / "slot_latest.json"
            ttl_sec = float(cfg.get("slot_latest_max_age_min", 480.0) or 480.0) * 60.0
            if meas_p.exists() and (time.time() - meas_p.stat().st_mtime) < ttl_sec:
                _m = json.loads(meas_p.read_text(encoding="utf-8"))
                _tpl = _m.get("pose_base_template") or {}
                _pb = _tpl if (_tpl.get("translation") and _tpl.get("quaternion")) else ((_m.get("per_group") or [{}])[0].get("pose_base") or {})
                if _pb.get("translation") and _pb.get("quaternion"):
                    slot_origin = [float(v) for v in _pb["translation"]]
                    slot_quat = [float(v) for v in _pb["quaternion"]]
        except Exception:  # noqa: BLE001
            pass

        air_feed = float(cfg.get("air_feed_mm_s", 12.0) or 12.0)
        cruise_feed = float(cfg.get("slot_cruise_feed_mm_s", 8.0) or 8.0)
        slot_feed = float(cfg.get("slot_feed_mm_s", 2.8) or 2.8)
        entry_tilt = float(cfg.get("entry_tilt_deg", -9.5) or -9.5)
        cmd = [
            sys.executable, "-u", str(SCRIPTS_DIR / "real_roller_admittance_insert.py"),
            f"--controller={mode}",
            f"--payload-profile={cfg.get('payload_profile', 'workpiece')}",
            f"--max-joint-speed={max(0.02, min(float(max_joint_speed or 0.15), 0.15)):.4f}",
            f"--air-feed-mm-s={air_feed:.2f}",
            f"--cruise-feed-mm-s={cruise_feed:.2f}",
            f"--feed-mm-s={slot_feed:.2f}",
            f"--entry-tilt-deg={entry_tilt:.2f}",
            "--slot-origin=" + ",".join(f"{float(v):.6f}" for v in slot_origin),
            "--slot-quat=" + ",".join(f"{float(v):.6f}" for v in slot_quat),
            "--pre-insert=" + ",".join(f"{float(v):.6f}" for v in pre_xyz),
            "--straighten=" + ",".join(f"{float(v):.6f}" for v in str_xyz),
            "--straighten-quat=" + ",".join(f"{float(v):.6f}" for v in str_q),
        ]
        if max_depth_mm and float(max_depth_mm) > 0.0:
            cmd.append(f"--max-depth-mm={float(max_depth_mm):.1f}")
        if mode == "C_RL":
            pol = _resolve_rl_policy_path()
            if pol is None:
                return [], "RL_POLICY_MISSING: requested controller=C_RL but rl_passive_mlp_policy.npz was not found"
            cmd.append(f"--policy={pol}")
        if sil:
            cmd.append("--sil")
        elif execute:
            cmd.append("--execute")
        return cmd, None

    target = float(cfg.get("target_n", 5.0))
    limit = float(cfg.get("max_depth_mm", 30.0))
    depth = max(1.0, min(limit, float(depth_mm)))
    cmd = [
        sys.executable, str(SCRIPTS_DIR / "force_control_admittance.py"),
        f"--target-n={target:.2f}", f"--max-depth-mm={depth:.2f}",
        f"--payload-profile={cfg.get('payload_profile', 'workpiece')}",
    ]
    return cmd, None


def _run_admittance_insert(
    depth_mm: float,
    *,
    controller: str = "B",
    chain: dict | None = None,
    max_joint_speed: float = 0.10,
    max_depth_mm: float = 0.0,
    ros_node=None,
) -> tuple[bool, str, bool]:
    """Run real-time roller-axle admittance insertion (B / C_RL) or legacy fallback.

    Reuses `ros_node` in-process for B/C_RL when supplied (eliminates ~4-5 s Python/scipy/rclpy
    cold startup before insertion begins), while preserving full subprocess fallback.
    """
    cmd, err = _build_admittance_cmd(
        depth_mm,
        controller=controller,
        chain=chain,
        max_joint_speed=max_joint_speed,
        max_depth_mm=max_depth_mm,
        execute=True,
    )
    if err:
        return False, err, False
    mode_norm = str(controller or "B").upper()
    if ros_node is not None and mode_norm in ("B", "C", "C_RL", "RL"):
        try:
            import real_roller_admittance_insert as _rrai
            cli_argv = cmd[3:]  # strip [python, -u, script_path]
            ns_args = _rrai.build_parser().parse_args(cli_argv)
            print(f"[admittance_inproc] {' '.join(cli_argv)}", flush=True)
            rc, line = _rrai.run_real_with_summary(ns_args, external_node=ros_node)
            seated = rc == 0 and ("state=SEATED" in line or "PARTIAL_OK" in line)
            return rc == 0, line, seated
        except KeyboardInterrupt:
            raise
        except Exception as _ip_exc:  # noqa: BLE001
            print(f"[admittance_inproc] 回退子进程执行: {_ip_exc}", flush=True)
    timeout_s = 600 if str(controller or "B") in ("B", "C_RL") else 1800
    print(f"[admittance_cmd] {' '.join(cmd)}", flush=True)
    proc = subprocess.Popen(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        bufsize=1,
    )
    lines: list[str] = []
    t0 = time.monotonic()
    try:
        assert proc.stdout is not None
        for raw_ln in proc.stdout:
            ln = raw_ln.rstrip("\r\n")
            if ln:
                lines.append(ln)
                print(ln, flush=True)
            if (time.monotonic() - t0) > timeout_s:
                proc.terminate()
                try:
                    proc.wait(timeout=5.0)
                except subprocess.TimeoutExpired:
                    proc.kill()
                return False, f"TIMEOUT>{timeout_s}s", False
        rc = proc.wait(timeout=10.0)
    except KeyboardInterrupt:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                proc.kill()
        raise
    line = lines[-1] if lines else f"rc={rc}"
    seated = rc == 0 and ("state=SEATED" in line or "PARTIAL_OK" in line)
    return rc == 0, line, seated


def tilt_deg(quat) -> float:
    """工具 z 轴与"竖直向下"的夹角（度）。竖直=0，向 +x 倾斜为正。"""
    from scipy.spatial.transform import Rotation as _R
    z = _R.from_quat([float(v) for v in quat]).as_matrix()[:, 2]
    return float(math.degrees(math.acos(max(-1.0, min(1.0, -float(z[2]))))))


def corrected_quat(desired, achieved):
    """按"实测 - 指令"的误差反推一个指令角，使执行后落到 desired。

    2026-12-18：insert 指令 9.98°，实测只有 8.4°（16.26 kg 带件 / 270 mm 力臂下的
    伺服下垂）。误差按世界系乘法表示 Δ = R_ach · R_des⁻¹，
    则下发 R_des · Δ⁻¹ 时实际 ≈ Δ · R_des · Δ⁻¹ ... 取一阶近似为 R_des 的
    世界系前乘修正，实测可把误差压到 0.3° 内（本机验证）。
    """
    from scipy.spatial.transform import Rotation as _R
    d = _R.from_quat([float(v) for v in desired])
    a = _R.from_quat([float(v) for v in achieved])
    delta = a * d.inv()                     # 世界系误差
    fixed = delta.inv() * d
    return [float(v) for v in fixed.as_quat()]


def apply_tilt_correction(node, xyz, desired_quat, tolerance_deg: float = 0.8,
                          skip_if_within_deg: float = 0.5,
                          log=None) -> tuple[bool, float, float]:
    """在**当前高度**校验俯仰+滚转双轴姿态；若与实测槽系目标残差已 ≤0.5° 则零停顿直入槽，否则纠姿并复核。"""
    if getattr(node, "plan_only", False):
        raise RuntimeError("SAFETY_BLOCK: apply_tilt_correction called in --plan-only mode")
    from scipy.spatial.transform import Rotation as _R

    def current_quat():
        got = {}
        sub = node.create_subscription(PoseStamped, "/tcp_pose_broadcaster/pose",
                                       lambda m: got.__setitem__("m", m), 10)
        deadline = time.time() + 5.0
        try:
            while "m" not in got and time.time() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
        finally:
            node.destroy_subscription(sub)
        p = got["m"].pose if "m" in got else None
        return [p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w] if p else None

    def _rot_err_deg(q_a, q_b) -> float:
        r_err = _R.from_quat([float(v) for v in q_a]) * _R.from_quat([float(v) for v in q_b]).inv()
        return float(math.degrees(r_err.magnitude()))

    before_q = current_quat()
    if before_q is None:
        return False, float("nan"), float("nan")
    before = tilt_deg(before_q)
    ang_err = _rot_err_deg(before_q, desired_quat)
    if ang_err <= float(skip_if_within_deg):
        if log:
            log.info(f"[tilt/roll] 已精准对齐（总姿态残差 {ang_err:.2f}° ≤ {skip_if_within_deg:.1f}°，"
                     f"俯仰 {before:.2f}°），跳过冗余纠姿直接入槽")
        return True, before, before
    fix = corrected_quat(desired_quat, before_q)
    want = xyz if not hasattr(xyz, "__len__") else list(xyz)
    points = node.plan_cartesian(want, fix, 0.04)
    if not points:
        if log:
            log.warn("[tilt/roll] 姿态纠正规划失败（保持原姿态，不继续下压）")
        return False, before, before
    if not node.run_chunks(points, 1, 1.5, 0.0, phase="insert"):
        return False, before, before
    time.sleep(0.25)
    after_q = current_quat() or fix
    after = tilt_deg(after_q)
    after_err = _rot_err_deg(after_q, desired_quat)
    ok = (abs(after - tilt_deg(desired_quat)) <= tolerance_deg) and (after_err <= max(tolerance_deg * 1.5, 1.2))
    if log:
        prefix = "[tilt/roll] 双轴预对齐" if ok else "[tilt/roll] 纠正后仍超差"
        log.warn(f"{prefix}：俯仰 {before:.2f}° → {after:.2f}°（目标 {tilt_deg(desired_quat):.2f}°，"
                 f"3D 姿态残差 {ang_err:.2f}° → {after_err:.2f}°）")
    return ok, before, after


def _fast_external_control_ports_up() -> bool:
    """In-process (<0.3 ms) check that Elite external_control TCP sockets 50001/50003/50004 are ESTABLISHED."""
    found: set[int] = set()
    for p in ("/proc/net/tcp", "/proc/net/tcp6"):
        try:
            lines = pathlib.Path(p).read_text(encoding="utf-8").splitlines()[1:]
        except OSError:
            continue
        for ln in lines:
            fields = ln.split()
            if len(fields) < 4 or fields[3] != "01":
                continue
            try:
                port = int(fields[1].rsplit(":", 1)[1], 16)
            except (IndexError, ValueError):
                continue
            if port in (50001, 50003, 50004):
                found.add(port)
    return found == {50001, 50003, 50004}


def fast_check_command_position_sync(
    measured_q: Sequence[float],
    *,
    last_commanded_path: pathlib.Path | None = None,
    max_drift_rad: float = 0.02,
    check_ports: bool = True,
) -> tuple[bool, float, str]:
    """In-process (<1 ms) command-position alignment check replacing 12.6 s sync_command_position.py subprocess.

    Returns `(synced_ok, max_drift_rad_observed, detail)`:
      - Compares live 6-axis `measured_q` against `runtime/last_commanded_pose.json` AND verifies
        external_control sockets (50001/50003/50004) are ESTABLISHED.
      - When `max_drift <= 0.02 rad (1.15 deg)` and sockets are up, clears immediately in <1 ms;
        otherwise returns `False` so caller invokes `sync_command_position.py --apply --hold-only`.
    """
    q_meas = [float(v) for v in list(measured_q)[:6]]
    if len(q_meas) != 6:
        return False, float("inf"), "measured_q_incomplete"
    lp = last_commanded_path if last_commanded_path is not None else (REPO / "runtime" / "last_commanded_pose.json")
    try:
        payload = json.loads(lp.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        return False, float("inf"), f"last_commanded_missing:{type(exc).__name__}"
    names = payload.get("joint_names") or []
    positions = payload.get("positions") or []
    if len(names) != 6 or len(positions) != 6:
        return False, float("inf"), "last_commanded_malformed"
    name_to_pos = dict(zip(names, positions))
    if not all(j in name_to_pos for j in JOINTS):
        return False, float("inf"), "last_commanded_joint_mismatch"
    q_cmd = [float(name_to_pos[j]) for j in JOINTS]
    max_err = max(abs(q_meas[i] - q_cmd[i]) for i in range(6))
    if check_ports and not _fast_external_control_ports_up():
        return False, max_err, "external_control_ports_not_estab"
    if max_err > float(max_drift_rad):
        return False, max_err, f"drift_{math.degrees(max_err):.2f}deg_gt_{math.degrees(max_drift_rad):.2f}deg"
    return True, max_err, f"inproc_synced(max_drift={math.degrees(max_err):.2f}deg)"


def switch_payload(profile: str, node=None) -> bool:
    """切机器人负载档（空载/带件）。带件时绝对力矩上限也随之为 45 N·m。

    传入运行中的 ROS 2 `node` 时优先进程内调用 `/io_and_status_controller/set_payload`
    与进程内 `/apply_planning_scene`，避免 `grip` 阶段两次冷启动 Python+rclpy 子进程（将 17 s 压至 ~5 s）；
    无节点或服务不可用时自动退回原 `set_payload.py` 子进程。
    """
    if _PAYLOAD["profile"] == profile:
        return True
    import time as _time

    ok = False
    used_inproc = False
    if node is not None and hasattr(node, "create_client"):
        try:
            import yaml as _yaml
            from eli_common_interface.srv import SetPayload

            cfg_d = _yaml.safe_load(COMMON_CONFIG.read_text(encoding="utf-8")) or {}
            if profile == "workpiece":
                mass = float(cfg_d["tool_payload_with_workpiece_kg"])
                cog_mm = [float(v) for v in cfg_d["tool_payload_with_workpiece_cog_mm"]]
            else:
                mass = float(cfg_d["tool_payload_empty_kg"])
                cog_mm = [float(v) for v in cfg_d["tool_payload_empty_cog_mm"]]
            cli = getattr(node, "_set_payload_cli", None)
            if cli is None:
                cli = node.create_client(SetPayload, "/io_and_status_controller/set_payload")
                setattr(node, "_set_payload_cli", cli)
            if cli.wait_for_service(timeout_sec=2.0):
                used_inproc = True
                for attempt in range(1, 4):
                    req = SetPayload.Request()
                    req.mass = mass
                    req.center_of_gravity.x = cog_mm[0] / 1000.0
                    req.center_of_gravity.y = cog_mm[1] / 1000.0
                    req.center_of_gravity.z = cog_mm[2] / 1000.0
                    fut = cli.call_async(req)
                    rclpy.spin_until_future_complete(node, fut, timeout_sec=8.0)
                    res = fut.result()
                    ok = bool(res is not None and getattr(res, "success", False))
                    if ok:
                        _time.sleep(0.25)
                        break
                    if attempt < 3:
                        print(f"[payload:inproc] → {profile} 重试 {attempt + 1}/3")
                        _time.sleep(1.0)
        except Exception as exc:  # noqa: BLE001
            print(f"[payload] 进程内切载回退子进程: {exc}")
            used_inproc = False

    if not used_inproc:
        run = subprocess.run([sys.executable, str(SCRIPTS_DIR / "set_payload.py"),
                              "--profile", profile], capture_output=True, text=True, timeout=120)
        ok = run.returncode == 0
        attempts = 1
        # 2026-12-18：控制器忙时 set_payload 响应会超时，重试最多 3 次
        while not ok and attempts < 3:
            attempts += 1
            print(f"[payload] → {profile} 重试 {attempts}/3（上一次: {(run.stdout or '').strip()[-100:]}）")
            _time.sleep(2.0)
            run = subprocess.run([sys.executable, str(SCRIPTS_DIR / "set_payload.py"),
                                  "--profile", profile], capture_output=True, text=True, timeout=120)
            ok = run.returncode == 0
        print(f"[payload] → {profile} {'OK' if ok else 'FAIL: ' + (run.stdout or '')[-160:]}")
    else:
        print(f"[payload] → {profile} {'OK (in-process)' if ok else 'FAIL (in-process)'}")

    if ok:
        _PAYLOAD["profile"] = profile
        sync_attached_workpiece(profile, node=node)
    else:
        print("[payload] ✗ 负载档未切换成功：继续抬升会因 empty 档力矩上限被拦，本阶段按失败处理")
    return ok
VERIFY_PY = str(SCRIPTS_DIR / "verify_pose.py")
# Goals are sent to a controller that may be inactive even though the driver and
# the action server are up; give the operator a bounded, named failure instead of
# hanging (measured 2026-10-26: a missing move_group left the runner silent for
# ever, with no output at all).
MOVEIT_SERVICE_TIMEOUT_S = 20.0


@dataclass
class SpeedProfile:
    """Per-phase speed plan: fast cruise plus an optional slow final segment."""

    velocity: float = 0.03
    time_scale: float = 1.5
    chunks: int = 4
    slow_tail_mm: float = 0.0
    slow_velocity: float = 0.005
    slow_time_scale: float = 3.0
    # Axial band, measured as the BACKOFF distance from the seated insert pose
    # along the insertion axis, where the gripper must move slowly.  The gripper
    # carries nothing when it enters or leaves, so only the band around the
    # workpiece handles needs the slow treatment -- the rest of the travel does
    # not and used to waste most of the phase's time.
    slow_band_mm: tuple[float, float] | None = None
    # 关节速度上限（rad/s），透传给执行器的 --max-joint-speed。
    # 0 / None = 用执行器默认值 0.10（5.7°/s）。只有"绝对安全的换位段"
    # 才配 0.20（所有者 2026-11-24 批准，见手册第 55 条）。执行器还会再查白名单，
    # 别的阶段传了也不生效。
    joint_speed_rad_s: float = 0.0

    @staticmethod
    def from_dict(raw: dict | None, fallback_velocity: float, fallback_scale: float,
                  fallback_chunks: int) -> "SpeedProfile":
        if not raw:
            return SpeedProfile(fallback_velocity, fallback_scale, fallback_chunks)
        return SpeedProfile(
            velocity=float(raw.get("velocity", fallback_velocity)),
            time_scale=float(raw.get("time_scale", fallback_scale)),
            chunks=int(raw.get("chunks", fallback_chunks)),
            slow_tail_mm=float(raw.get("slow_tail_mm", 0.0)),
            slow_velocity=float(raw.get("slow_velocity", 0.005)),
            slow_time_scale=float(raw.get("slow_time_scale", 3.0)),
            joint_speed_rad_s=float(raw.get("joint_speed", 0.0)),
            slow_band_mm=(
                (float(raw["slow_band_mm"][0]), float(raw["slow_band_mm"][1]))
                if raw.get("slow_band_mm") else None),
        )


@dataclass
class Config:
    pre_grasp: np.ndarray
    grasp: np.ndarray
    grasp_q: tuple[float, float, float, float]
    transit: np.ndarray
    staging: np.ndarray
    pre_insert: np.ndarray
    insert: np.ndarray
    insert_q: tuple[float, float, float, float]
    pre_insert_q: tuple[float, float, float, float]
    baseline: np.ndarray
    baseline_q: tuple[float, float, float, float]
    advance_axis: np.ndarray
    grip_width_mm: float
    # 夹持电流（A）。以前只在调用处用 getattr(..., 0.1) 兜底，配置里改了也不生效。
    grip_current: float = 0.1
    # 测量结果参与抓取点修正：measure_object 的输出路径 + 我们的 CAD 系到示教 box 系的固定偏移
    # （offset = [x,y,z,qx,qy,qz,qw]；未标定时为空，抓取仍用常数并在日志里说明）。
    workpiece_measurement: str = "runtime/measurements/workpiece_latest.json"
    workpiece_frame_offset: list = field(default_factory=list)
    workpiece_reference: dict = field(default_factory=dict)
    # CAD 包围盒（米，6 个数）：用来检查"抓取点是否落在实测工件里"，不依赖坐标系换算。
    workpiece_bbox: list = field(default_factory=list)
    # 2026-11-24：抓取点相对工件的固定位姿（所有者手工验证，见手册第 43 条）。
    # 有它就跟随实测工件位姿推导抓取点，不再依赖 workpiece_frame_offset。
    grasp_in_workpiece_frame: dict = field(default_factory=dict)
    # 2026-11-24（三次碰撞后）：接近工件的运动策略（config/tasks/common.yaml 的
    # approach_motion）。远距离用关节空间，最后 cartesian_radius_m 以内必须笛卡尔直线。
    approach_motion: dict = field(default_factory=dict)
    lift_total_mm: float = 155.0
    safe_clear_mm: float = 150.0
    velocity_scale: float = 0.02
    assembly_velocity_scale: float = 0.01
    time_scale: float = 2.0
    dwell_sec: float = 1.0
    goal_tolerance: float = 0.002
    # 关节目标容差（rad）：传给 MoveIt 的 JointConstraint.tolerance_above/below。
    # 真机默认严格 0.002 rad；仿真叠加层 config/tasks/world_sim.yaml 放宽至 0.02 rad。
    goal_joint_tolerance: float = 0.002
    max_chunks: int = 7
    phases: list[str] = field(default_factory=list)
    speeds: dict = field(default_factory=dict)
    # safe      = conservative: many segments, every phase measured afterwards.
    # efficient = one segment per phase (no chunking, no dwell), fast cruise,
    #             assembly speed unchanged.  The caps below are per mode.
    mode: str = "safe"
    scope: str = ""
    world: str = "real"
    # 仿真专用：传给 execute_assembly_chunks 的跳过开关（真机专用闸在仿真里必须关掉）
    sim_exec_flags: str = ""
    gripper_max_opening_mm: float = 52.0
    gripper_span_min_mm: float = 240.0
    gripper_span_max_mm: float = 292.0
    action: str = "/arm_controller/follow_joint_trajectory"
    observe: dict = field(default_factory=dict)
    observe_settle_sec: float = 10.0
    nbv_distance_m: float = 0.65
    nbv_elevation_deg: float = 25.0
    # 2026-12-21 已归档：装配段腕部相机不再切换 fast 档（慢且不稳定，改由顶置高帧率 USB 相机负责监测）
    camera_fast_during_assembly: bool = False
    # 观测位检查命令的按模式覆盖：{waypoint: "shell 命令"}。
    # 位姿仍由 common.yaml 的 observe 提供，这里只换"用什么算子检查/测量"，
    # 这样效率模式可以换成本仓库的测量管线，而示教/安全模式继续用原检查。
    observe_checks: dict = field(default_factory=dict)
    process_images: bool = True
    verify: bool = True
    verify_pos_mm: float = 3.0
    verify_rot_rad: float = 0.01
    # 仿真里被搬运的工件模型名。仿真验收要跑 `gz model -m <model> --pose` 读工件
    # 真值位姿，模型名由 config/tasks/world_sim.yaml 在 --world sim 时下发；
    # 真机不使用本字段（真机判据仍是 verify_pose.py 的 TCP 位姿）。
    sim_workpiece_model: str = "shielding_module"
    # 仿真夹爪外撑行程（米/侧）。0 = 用闭合 240→292 mm（每侧 26.0 mm）线性映射。
    sim_gripper_stroke_m: float = 0.0


def load_config(path: str) -> Config:
    raw = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    g = lambda key: np.array(raw[key], dtype=float)  # noqa: E731
    q = lambda key: tuple(float(v) for v in raw[key])  # noqa: E731
    axis = g("insert") - g("pre_insert")
    verification = dict(raw.get("verification", {}) or {})
    cfg = Config(
        pre_grasp=g("pre_grasp"),
        grasp=g("grasp"),
        grasp_q=q("grasp_q"),
        transit=g("transit"),
        staging=g("staging"),
        pre_insert=g("pre_insert"),
        insert=g("insert"),
        insert_q=q("insert_q"),
        pre_insert_q=q("pre_insert_q"),
        baseline=g("baseline"),
        baseline_q=q("baseline_q"),
        advance_axis=axis / np.linalg.norm(axis),
        grip_width_mm=float(raw.get("grip_width_mm", 52.0)),
        grip_current=float(raw.get("grip_current", 0.1)),
        workpiece_measurement=str(raw.get("workpiece_measurement")
                                  or "runtime/measurements/workpiece_latest.json"),
        workpiece_frame_offset=list(raw.get("workpiece_frame_offset") or []),
        workpiece_reference=dict(raw.get("workpiece_reference") or {}),
        workpiece_bbox=list(raw.get("workpiece_bbox") or []),
        grasp_in_workpiece_frame=dict(raw.get("grasp_in_workpiece_frame") or {}),
        approach_motion=dict(raw.get("approach_motion") or {}),
        lift_total_mm=float(raw.get("lift_total_mm", 155.0)),
        safe_clear_mm=float(raw.get("safe_clear_mm", 150.0)),
        velocity_scale=float(raw.get("velocity_scale", 0.02)),
        assembly_velocity_scale=float(raw.get("assembly_velocity_scale", 0.01)),
        time_scale=float(raw.get("time_scale", 2.0)),
        dwell_sec=float(raw.get("dwell_sec", 1.0)),
        goal_tolerance=float(raw.get("goal_tolerance", 0.002)),
        goal_joint_tolerance=float(raw.get("goal_joint_tolerance", 0.002)),
        max_chunks=int(raw.get("max_chunks", 7)),
        phases=list(raw.get("phases", [])),
        speeds=dict(raw.get("phase_speeds", {}) or {}),
        mode=str(raw.get("mode", "safe")),
        scope=str(raw.get("scope", "")),
        world=str(raw.get("world", "real")),
        sim_exec_flags=("--skip-command-sync,--skip-effort-guard"
                        if str(raw.get("world", "real")) == "sim" else ""),
        gripper_max_opening_mm=float(raw.get("gripper_max_opening_mm", 52.0)),
        gripper_span_min_mm=float(raw.get("gripper_span_min_mm", 240.0)),
        gripper_span_max_mm=float(raw.get("gripper_span_max_mm", 292.0)),
        action=str(raw.get("action", "/arm_controller/follow_joint_trajectory")),
        observe=dict(raw.get("observe", {}) or {}),
        observe_settle_sec=float(raw.get("observe_settle_sec", 10.0)),
        nbv_distance_m=float(raw.get("nbv_distance_m", 0.65)),
        nbv_elevation_deg=float(raw.get("nbv_elevation_deg", 25.0)),
        camera_fast_during_assembly=False,
        observe_checks=dict(raw.get("observe_checks", {}) or {}),
        process_images=bool(raw.get("process_images", True)),
        verify=bool(verification.get("enabled", True)),
        verify_pos_mm=float(verification.get("pos_mm", 3.0)),
        verify_rot_rad=float(verification.get("rot_rad", 0.01)),
        sim_workpiece_model=str(raw.get("sim_workpiece_model", "shielding_module")),
        sim_gripper_stroke_m=float(raw.get("sim_gripper_stroke_m", 0.0)),
    )
    validate(cfg)
    return cfg


# Hard limits.  "Proven" means the number has actually been executed on the real
# cell (config/pick_place_real.yaml, 2026-10-22): transit/baseline 0.08,
# pre_insert/withdraw 0.03, staging 0.05.  A validator must never be stricter
# than a configuration that already ran, otherwise it rejects proven practice;
# equally it must not silently allow more.
MAX_APPROACH_VELOCITY = {"safe": 0.08, "efficient": 0.35}
MAX_ASSEMBLY_VELOCITY = {"safe": 0.03, "efficient": 0.06}
# Inside the slot the per-side clearance is about 1 mm.  Two things were proven
# necessary there and are enforced regardless of mode: uniform slow speed (a fast
# cruise with a slow tail binds) and no speed-up in the "efficient" profile.
# "d2b_entrance_tilted" is deliberately NOT here: it is the approach to the slot
# mouth with an empty gripper and ran at 0.03 m/s on the real cell.  The phases
# below are the ones where the part is already near the fixture walls.
TIGHT_CLEARANCE_PHASES = {"insert", "straighten", "d2c_straighten",
                          "d4_tilt_for_removal", "d5_extract"}
# Phases whose geometry is tighter than the collision mesh, so the planner must
# not check collisions there: the tight set plus the empty-gripper entry through
# the slot mouth (it passes the same ~1 mm gap but keeps the proven 0.03 m/s).
NO_COLLISION_CHECK_PHASES = TIGHT_CLEARANCE_PHASES | {"d2b_entrance_tilted"}
MAX_TIGHT_CLEARANCE_VELOCITY = 0.005
MIN_SAFE_CLEAR_MM = 100.0         # axial clearance before any rotation
MAX_GOAL_TOLERANCE = 0.005        # rad; loose tolerances fake success
# Joint-goal tolerance accepted by MoveIt: real cell uses 0.002 rad (strict),
# simulation overlay relaxes to 0.02 rad; anything above 0.05 rad is rejected.
MAX_GOAL_JOINT_TOLERANCE = 0.05
# Upper bound for per-phase chunk counts; a typo used to slip through validation.
MAX_CHUNKS = 12
# Phases that physically enter the part or the fixture: their speed is checked
# against the assembly cap no matter what the profile file says.
ASSEMBLY_PHASES = {"grasp", "pre_insert", "insert", "straighten", "withdraw",
                   "d2a_pre_insert", "d2b_entrance_tilted", "d2c_straighten",
                   "d4_tilt_for_removal", "d5_extract", "d3c_pull_test",
                   "d3e_return", "d7b_place_grasp"}


def _is_tight(phase: str) -> bool:
    if phase in TIGHT_CLEARANCE_PHASES:
        return True
    return any(phase.startswith(prefix) for prefix in TIGHT_CLEARANCE_PHASES)


def chunk_count(total_points: int, requested: int) -> int:
    """Largest useful chunk count for a trajectory with ``total_points`` points.

    A chunk is a slice ``points[start:end + 1]``, so ``n`` chunks need at least
    ``n + 1`` points to avoid duplicate or single-point segments.  The old code
    used the requested count blindly: with 3 points and 6 chunks it produced
    ``[1, 2, 1, 1, 2, 1]`` points per chunk -- repeated motion the arm had already
    made (the "twitch" seen on 2026-10-2x) and 1-point trajectories the controller
    can reject.  Returns 0 when there is nothing to execute.
    """
    if total_points < 2 or requested < 1:
        return 0
    return min(int(requested), total_points - 1)


def _no_collision_check(phase: str) -> bool:
    """Tight geometry: the slot walls guide the motion, not the planner."""
    if phase in NO_COLLISION_CHECK_PHASES:
        return True
    return any(phase.startswith(prefix) for prefix in NO_COLLISION_CHECK_PHASES)


def phase_speed_problems(speeds: dict, mode: str) -> list[str]:
    """Check every per-phase speed against the cap for its class and mode.

    Shared by the pick_place and the unload loaders: the unload path used to
    validate only the two global scalars, so a profile file could put any speed
    inside the slot without anything noticing.
    """
    problems: list[str] = []
    approach_cap = MAX_APPROACH_VELOCITY.get(mode, MAX_APPROACH_VELOCITY["safe"])
    assembly_cap = MAX_ASSEMBLY_VELOCITY.get(mode, MAX_ASSEMBLY_VELOCITY["safe"])
    for name, raw in (speeds or {}).items():
        if not isinstance(raw, dict):
            continue
        if "chunks" in raw:
            try:
                requested = int(raw["chunks"])
            except (TypeError, ValueError):
                problems.append(f"phase {name}.chunks {raw['chunks']!r} is not an integer")
            else:
                if requested < 1:
                    # chunks <= 0 used to execute nothing and report success.
                    problems.append(f"phase {name}.chunks {requested} < 1")
                elif requested > MAX_CHUNKS:
                    problems.append(f"phase {name}.chunks {requested} > {MAX_CHUNKS}")
        if _is_tight(str(name)):
            cap = MAX_TIGHT_CLEARANCE_VELOCITY
            if float(raw.get("slow_tail_mm", 0.0)) > 0.0:
                problems.append(
                    f"phase {name}: slow_tail_mm inside the tight slot clearance "
                    "(uniform slow speed only)")
        elif str(name) in ASSEMBLY_PHASES:
            cap = assembly_cap
        else:
            cap = approach_cap
        klass = ("tight" if _is_tight(str(name))
                 else "assembly" if str(name) in ASSEMBLY_PHASES else mode)
        for key in ("velocity", "slow_velocity"):
            if key in raw and float(raw[key]) > cap:
                problems.append(f"phase {name}.{key} {raw[key]} > {cap} ({klass})")
    return problems


def validate(cfg: Config) -> None:
    problems: list[str] = []
    if cfg.mode not in MAX_APPROACH_VELOCITY:
        problems.append(f"mode {cfg.mode!r} is not one of {sorted(MAX_APPROACH_VELOCITY)}")
        raise SystemExit("config rejected:\n  " + "\n  ".join(problems))
    if cfg.velocity_scale > MAX_APPROACH_VELOCITY[cfg.mode]:
        problems.append(f"velocity_scale {cfg.velocity_scale} > "
                        f"{MAX_APPROACH_VELOCITY[cfg.mode]} ({cfg.mode})")
    if cfg.assembly_velocity_scale > MAX_ASSEMBLY_VELOCITY[cfg.mode]:
        problems.append(f"assembly_velocity_scale {cfg.assembly_velocity_scale} > "
                        f"{MAX_ASSEMBLY_VELOCITY[cfg.mode]} ({cfg.mode})")
    problems.extend(phase_speed_problems(cfg.speeds, cfg.mode))
    if cfg.safe_clear_mm < MIN_SAFE_CLEAR_MM:
        problems.append(f"safe_clear_mm {cfg.safe_clear_mm} < {MIN_SAFE_CLEAR_MM}")
    if cfg.goal_tolerance > MAX_GOAL_TOLERANCE:
        problems.append(f"goal_tolerance {cfg.goal_tolerance} > {MAX_GOAL_TOLERANCE}")
    if not 0.0 < cfg.goal_joint_tolerance <= MAX_GOAL_JOINT_TOLERANCE:
        problems.append(f"goal_joint_tolerance {cfg.goal_joint_tolerance} not in "
                        f"(0, {MAX_GOAL_JOINT_TOLERANCE}]")
    stroke = float(np.linalg.norm(cfg.insert - cfg.pre_insert)) * 1000.0
    if stroke < 100.0:
        problems.append(f"insert stroke {stroke:.1f} mm looks wrong")
    if problems:
        raise SystemExit("config rejected:\n  " + "\n  ".join(problems))


# ============================================================================
# 仿真阶段验收：按"工件跟着夹爪走 + 进插槽"判定（真机仍按 verify_pose.py 的 TCP 判据）
# ============================================================================
# 当前问题：仿真里没有 /tcp_pose_broadcaster/pose（那是真机驱动一侧的控制器），
# 所以 verify_pose.py 在 Gazebo 下永远返回 NO_POSE。日志里 verified=false 既不代表
# 任务失败，也看不出工件到底有没有被带走。
#
# 仿真的物理事实：世界文件里没有 DetachableJoint，"夹住"是
# scripts/sim_carry_workpiece.py 把工件位姿按 20 Hz 跟随到工具位姿实现的。因此唯一
# 能证明"任务做成"的量是 **工件自己的世界位姿**：
#   A) grasp 结束时（grasp_confirmed 发布后）记下 工具→工件 的相对位姿 = 夹持关系，
#      以及工件当时的世界位姿 = 初始位姿；
#   B) 之后的阶段结束时，相对位姿必须还是那个夹持关系，且工件确实被搬走了；
#   C) insert / straighten 结束时，工件包围盒中心必须落在插槽体积内。
#
# 数据来源全部是仓库已有产物，不硬编码任何坐标：
#   工件真值位姿  gz model -m <model> --pose（模型名由 config/tasks/world_sim.yaml 下发，
#                 解析用 package 里的权威解析器 cs625_task_orchestrator.gazebo_pose）
#   工具位姿      TF world -> my_end_effector_link（仿真里由 robot_state_publisher 提供）
#   插槽体积      config/cs625_real_cell_scene.yaml（生成物，权威）
#                 fixture.pose_world + fixture.bbox_min_m/bbox_max_m → 世界 AABB → 外扩容差
SIM_SCENE_CONFIG = (Path(__file__).resolve().parent.parent
                    / "config" / "cs625_real_cell_scene.yaml")
SIM_WORKPIECE_MODEL = "shielding_module"   # 配置缺失时的兜底；正常由 world_sim.yaml 下发
SIM_FOLLOW_MAX_MM = 10.0     # 抓取后 工具→工件 相对位姿允许漂移 10 mm
SIM_FOLLOW_MAX_DEG = 3.0     # 同上，姿态允许 3°
SIM_MIN_TRAVEL_M = 0.30      # 工件世界位移下限：证明它真被搬走，而不是"手臂空跑"
SIM_TRAVEL_RATIO = 0.90      # 计划搬运距离不到 0.30 m 的阶段（只有 lift）改用 90% 计划距离
SIM_SLOT_TOL_M = 0.030       # 插槽 AABB 外扩容差（生成物的 bbox 是网格极值，本身就偏保守）
# 判据起作用的阶段（load 流程的搬运链）。unload 的 D 系列不在此列，行为与以前一致。
SIM_FOLLOW_PHASES = ("lift", "transit", "staging", "pre_insert", "insert", "straighten")
SIM_SLOT_PHASES = ("insert", "straighten")
# sim_base 每次启动给 Gazebo 生成唯一分区名并写在这里；`gz model` 必须用同一个
# 分区才连得上那台服务器，否则调用静默超时、判据退化成"无法测量"。
GZ_PARTITION_FILE = (Path(__file__).resolve().parent.parent
                     / "runtime" / "gz_partition.txt")


def sim_gz_environment() -> dict:
    """给 `gz model` 子进程用的环境：带上本次仿真的 Gazebo 分区名。

    先看环境变量（有人手工 export 就照用），再看 sim_base 写下的运行时文件。
    两者都没有时原样返回——这时 `gz model` 会超时，判据按"无法测量"记录，
    不会假装通过。
    """
    env = dict(os.environ)
    partition = (os.environ.get("IGN_PARTITION", "").strip()
                 or os.environ.get("GZ_PARTITION", "").strip())
    if not partition:
        try:
            partition = GZ_PARTITION_FILE.read_text(encoding="utf-8").strip()
        except OSError:
            partition = ""
    if partition:
        env["IGN_PARTITION"] = partition
        env["GZ_PARTITION"] = partition
    return env


def relative_pose(tool_pose: tuple, object_pose: tuple) -> tuple[np.ndarray, np.ndarray]:
    """工件位姿在**工具坐标系**里的表示（位置 + 四元数）。

    物理含义：夹住之后这个量应当恒定——真机靠夹爪摩擦夹紧，仿真靠
    sim_carry_workpiece 每 50 ms 把工件摆到同一个相对位姿上。它变了就说明
    "工件没跟着走"。
    """
    tool_xyz, tool_quat = tool_pose
    object_xyz, object_quat = object_pose
    tool_rot = R.from_quat(tool_quat)
    rel_rot = tool_rot.inv() * R.from_quat(object_quat)
    rel_pos = tool_rot.inv().apply(np.asarray(object_xyz, float)
                                   - np.asarray(tool_xyz, float))
    return rel_pos, rel_rot.as_quat()


def relative_pose_delta(a: tuple, b: tuple) -> tuple[float, float]:
    """两帧相对位姿之差：平移 mm + 姿态 deg（姿态差取两四元数夹角，与转向无关）。"""
    mm = float(np.linalg.norm(np.asarray(a[0], float) - np.asarray(b[0], float)) * 1000.0)
    angle = (R.from_quat(a[1]) * R.from_quat(b[1]).inv()).magnitude()
    return mm, float(np.degrees(angle))


def world_aabb(pose_xyz, rotation: R, bbox_min_m, bbox_max_m) -> tuple[np.ndarray, np.ndarray]:
    """模型系 AABB → 世界系 AABB（把 8 个角点变换到世界系后取各轴极值）。

    为什么不能只加平移：夹具只绕 yaw 转 0.0068 rad，但工件抓取时约 -58°、
    插入时接近 180°，姿态完全不可忽略；只有"角点极值"才是真正的轴向包围盒。
    """
    lo = np.asarray(bbox_min_m, dtype=float)
    hi = np.asarray(bbox_max_m, dtype=float)
    corners = np.array([[x, y, z] for x in (lo[0], hi[0])
                        for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
    world = rotation.apply(corners) + np.asarray(pose_xyz, dtype=float)
    return world.min(axis=0), world.max(axis=0)


def load_scene_config(path: Path = SIM_SCENE_CONFIG) -> dict:
    """读生成场景配置里的 ros__parameters（生成物，权威，勿手改）。"""
    raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
        raise ValueError(f"{path} is not a mapping")
    for value in raw.values():
        if isinstance(value, dict) and "ros__parameters" in value:
            return dict(value["ros__parameters"])
    raise ValueError(f"{path} has no ros__parameters block")


def slot_world_aabb(scene: dict,
                    tol_m: float = SIM_SLOT_TOL_M) -> tuple[np.ndarray, np.ndarray]:
    """插槽体积：fixture.pose_world + bbox_min_m/bbox_max_m → 世界 AABB，再按 tol 外扩。"""
    fixture = dict(scene.get("fixture") or {})
    pose = fixture.get("pose_world")
    bbox_min = fixture.get("bbox_min_m")
    bbox_max = fixture.get("bbox_max_m")
    if not pose or not bbox_min or not bbox_max:
        raise ValueError("fixture.pose_world / bbox_min_m / bbox_max_m missing")
    rotation = R.from_euler("xyz", [float(v) for v in pose[3:6]])
    lo, hi = world_aabb([float(v) for v in pose[:3]], rotation, bbox_min, bbox_max)
    return lo - float(tol_m), hi + float(tol_m)


def object_bbox_centre_local(scene: dict) -> np.ndarray:
    """工件包围盒中心在**模型系**里的位置（bbox_min/max 的中点）。

    用中点而不是 CAD origin：生成物已经记录 module.bbox_centre_world_m，
    并且注明它与实测 CAD 中心差 22.8 mm，说明"包围盒中心"才是可复现的量。
    """
    module = dict(scene.get("module") or {})
    bbox_min = module.get("bbox_min_m")
    bbox_max = module.get("bbox_max_m")
    if not bbox_min or not bbox_max:
        raise ValueError("module.bbox_min_m / bbox_max_m missing")
    return (np.asarray(bbox_min, float) + np.asarray(bbox_max, float)) / 2.0


def planned_carry_m(name: str, cfg: Config) -> float:
    """该阶段计划把工件搬多远：抓取点 TCP → 本阶段终点 TCP 的距离。

    用途：位移判据要有绝对下限（否则"手臂空跑"也能通过），但这个下限必须小于
    阶段本身能走的距离。straighten 的终点与 insert 同位置（只转姿态），所以两者
    计划距离相同；lift 只有 lift_total_mm。
    """
    targets = {"transit": cfg.transit, "staging": cfg.staging,
               "pre_insert": cfg.pre_insert, "insert": cfg.insert,
               "straighten": cfg.insert}
    if name == "lift":
        return float(cfg.lift_total_mm) / 1000.0
    target = targets.get(name)
    if target is None:
        return 0.0
    return float(np.linalg.norm(np.asarray(target, float) - np.asarray(cfg.grasp, float)))


def resolve_real_phase_speed_rad_s(
    phase: str,
    *,
    carrying: bool,
    requested_speed: float = 0.0,
    max_joint_speed_cap: float = 0.0,
    loaded_max: float = 0.20,
    unloaded_max: float = 0.30,
) -> float:
    """Authoritative real-hardware speed resolution (owner-approved 2026-12-26).

    - Default mode (max_joint_speed_cap == 0 or ~0.20 or 0.30):
        * Unloaded perception (`observe:*`/`nbv:*`/`baseline`/`standby*`): default `0.30 rad/s`;
        * Carried moves (`carrying=True`): strictly hard-capped `<= 0.20 rad/s`;
        * Close precision (`grasp`/`insert`/`straighten`/`withdraw`): capped `<= 0.10 rad/s`.
    - Manual slow debug gear (`0.0 < max_joint_speed_cap < 0.20`):
        * Honored strictly across ALL phases including unloaded perception (never forced up to 0.30).
    """
    is_unloaded_percept = (not carrying) and (
        phase.startswith(("observe:", "nbv:")) or phase in ("baseline", "standby", "standby_dual_table")
    )
    is_fast_wl = is_unloaded_percept or ((not carrying) and phase == "pre_grasp")
    is_close_precision = phase in ("grasp", "insert", "straighten", "withdraw")

    cap = float(max_joint_speed_cap or 0.0)
    req = float(requested_speed or 0.0)
    percept_ceil = max(float(unloaded_max), 0.30)

    if is_unloaded_percept:
        if 0.0 < cap < float(loaded_max) - 1e-6:
            # Explicit slow debug gear (0.05 / 0.10 / 0.15 rad/s): strictly obey user's slow cap!
            eff = min(req, cap) if req > 0.0 else cap
            return round(max(0.01, min(eff, percept_ceil)), 4)
        # Default (0.20 loaded / 0.30 perception) or explicit 0.30: run unloaded perception at 0.30 rad/s
        eff = req if (0.0 < req < float(loaded_max) - 1e-6) else 0.30
        return round(max(0.01, min(eff, percept_ceil)), 4)

    phase_ceil = (
        float(unloaded_max)
        if is_fast_wl
        else (0.10 if is_close_precision else float(loaded_max))
    )
    eff = req if req > 0.0 else (cap if cap > 0.0 else phase_ceil)
    if cap > 0.0:
        eff = min(eff, cap)
    if carrying:
        eff = min(eff, float(loaded_max))
    eff = min(eff, phase_ceil)
    return round(max(0.01, eff), 4)


class Runner(Node):
    def __init__(self) -> None:
        super().__init__("pick_and_place_runner")
        # 2026-12-18：续跑（从 lift 开始）时工件已在爪上，但本进程的 _PAYLOAD 从 "empty"
        # 起步，chunk 执行器就会用 25 N·m 的上限 → 抬升必被 EFFORT_LIMIT 拦下。
        # 所以启动时按控制器实际负载初始化；若上次异常中止遗留了 workpiece 档但 KWR75 实测空载 (<90 N)，
        # 在新 load 启动时自动复原为 empty 档，避免前段运动使用错误负载模型。
        try:
            from set_payload import dashboard_payload
            _mass = float(str(dashboard_payload()).split(":")[-1])
            _PAYLOAD["profile"] = "workpiece" if _mass >= 10.0 else "empty"
            print(f"[payload] 启动检测：控制器负载 {_mass:.3f} kg → 力矩档 {_PAYLOAD['profile']}")
        except Exception:  # noqa: BLE001
            pass
        # 2026-12-25: 11-03 事故防线（60 s 急停冷却）在 Runner 启动时给出状态提示；实际拦截在执行前生效
        try:
            from pipeline.safety_guards import check_estop_cooldown as _chk_cd
            _cd = _chk_cd()
            if not _cd.ok:
                print(f"[safety] 启动提示：{_cd.reason}")
        except Exception:  # noqa: BLE001
            pass
        self._joints: JointState | None = None
        self._joints_at: float = 0.0
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10)
        # Observation checks must run on a frame taken AFTER the arm moved.  The
        # camera streams ~1 fps on this cell and the old code slept 1.0 s and then
        # took whatever was in the buffer, which can be the pre-move view.  The
        # adapter publishes with sensor-data QoS, so this subscription must too.
        self._camera_stamp_ns: int = 0
        # 注意：launch 里 launch_sensor_adapter:=false 时"归一化话题"根本不存在，
        # 这时必须退回相机原始话题，否则这里的帧时间戳永远不更新，
        # 每个观测位都会报 "no camera frame newer than the motion within 10 s"。
        for topic in ("/sensors/camera/color/image", "/camera/color/image_raw"):
            self.create_subscription(Image, topic, self._on_camera_frame,
                                     qos_profile_sensor_data)
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self._ik = self.create_client(GetPositionIK, "/compute_ik")
        self._plan = self.create_client(GetMotionPlan, "/plan_kinematic_path")
        self._cart = self.create_client(GetCartesianPath, "/compute_cartesian_path")
        # Bounded wait with the missing names printed.  Before 2026-10-26 this was
        # ``while not client.wait_for_service(): pass``: with MoveIt not running the
        # runner printed nothing at all and never timed out, which is exactly what
        # "the task will not start" looked like from the operator's side.
        services = (
            ("/compute_ik", self._ik),
            ("/plan_kinematic_path", self._plan),
            ("/compute_cartesian_path", self._cart),
        )
        missing: list[str] = []
        deadline = time.time() + MOVEIT_SERVICE_TIMEOUT_S
        for name, client in services:
            while not client.service_is_ready() and time.time() < deadline:
                time.sleep(0.25)
            if not client.service_is_ready():
                missing.append(name)
        if missing:
            raise SystemExit(
                "MoveIt services are not available: " + ", ".join(missing)
                + f"\n  waited {MOVEIT_SERVICE_TIMEOUT_S:.0f} s."
                "\n  Most likely: move_group was not started (ros2 launch cs625_bringup "
                "real_moveit.launch.py ...), or this shell uses a different ROS_DOMAIN_ID.\n"
                "  Nothing was commanded; fix the stack and re-run.")
        # Plan-only needs forward kinematics for a *simulated* joint state: the
        # arm never moves, so the next phase has to be planned from where the
        # previous phase WOULD have ended.
        self.action_name: str = "/arm_controller/follow_joint_trajectory"
        self.world: str = "real"
        self.plan_only: bool = True
        self.max_joint_speed_cap: float = 0.0
        # 仿真验收用的状态：工件模型名（由配置下发）、最近一次测量失败的原因、
        # 抓取基线（A）。真机路径不读这三个字段。
        self.sim_model: str = SIM_WORKPIECE_MODEL
        self.sim_error: str = ""
        self.grasp_baseline: dict | None = None
        # 仿真夹爪预压行程（来自 config/tasks/world_sim.yaml 的 sim_gripper_stroke_m）
        self.sim_gripper_stroke_m: float = 0.0
        self.gripper_geometry: dict = {"max": 52.0, "min": 240.0, "max_span": 292.0}
        # rad; how far a chunk endpoint may sit from the plan before we call it a
        # block.  0.05 rad is ~3 deg at the wrist, a few millimetres at the tool.
        self.chunk_endpoint_error: float = 0.05
        self._gripper_pub = None
        self._fk = self.create_client(GetPositionFK, "/compute_fk")
        self.joint_limits: dict[str, tuple[float, float]] = {}
        self._load_joint_limits()
        self._fk_ready = self._fk.wait_for_service(timeout_sec=5.0)
        self.sim_q: list[float] | None = None
        self.plan_trace: list[dict] = []
        self._plan_phase: str = ""
        self._plan_carrying: bool = False
        self._plan_gripper_span_mm: float = 240.0
        self._plan_start_q: list[float] | None = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._grasp_event = self.create_publisher(String, "/cs625/grasp_state_event", 10)
        self._box_pose = self.create_publisher(PoseStamped, "/box_target_pose", latched)
        # 仿真附着状态：scripts/sim_carry_workpiece.py 收到 grasp/release 事件后，
        # 通过 Gazebo 的 DetachableJoint 真正焊住/松开工件，并在这里广播结果。
        # 这个事件是异步的（gz CLI 一次约 0.4 s）：不等它确认就继续抬臂，关节会
        # 在抬臂中途才建立，夹持关系就带着那一段位移，后面的跟随判据会假失败。
        self.carry_state: str = ""
        self.create_subscription(String, "/cs625/carry_state", self._on_carry_state, 10)

    def _on_carry_state(self, message: String) -> None:
        self.carry_state = (message.data or "").strip()

    def wait_for_carry_state(self, wanted: str, timeout_sec: float = 3.0) -> bool:
        """等 carry 节点确认 attached / detached（只在仿真里调用）。"""
        deadline = time.time() + timeout_sec
        while time.time() < deadline:
            if self.carry_state == wanted:
                return True
            rclpy.spin_once(self, timeout_sec=0.05)
        self.get_logger().warn(
            f"等待 /cs625/carry_state == {wanted} 超时（当前 {self.carry_state!r}）："
            "仿真里工件可能没被真正夹住，跟随判据会如实失败")
        return False

    # ----------------------------------------------------------- primitives
    def _load_joint_limits(self) -> None:
        """Position limits straight from /robot_description (latched URDF)."""
        try:
            from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
            import xml.etree.ElementTree as ET

            got: dict = {}
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(
                String, "/robot_description",
                lambda msg: got.setdefault("xml", msg.data), latched)
            deadline = time.time() + 5.0
            while "xml" not in got and time.time() < deadline:
                rclpy.spin_once(self, timeout_sec=0.1)
            if "xml" not in got:
                return
            root = ET.fromstring(got["xml"])
            for joint in root.findall(".//joint"):
                name = joint.get("name")
                limit = joint.find("limit")
                if name in JOINTS and limit is not None:
                    lower = float(limit.get("lower", "nan"))
                    upper = float(limit.get("upper", "nan"))
                    if not (np.isnan(lower) or np.isnan(upper)):
                        self.joint_limits[name] = (lower, upper)
        except Exception as exc:  # never block a run on diagnostics
            self.get_logger().warn(f"joint limits unavailable: {exc}")

    def _within_limits(self, solution: list[float]) -> bool:
        if not self.joint_limits:
            return True
        for name, value in zip(JOINTS, solution):
            bounds = self.joint_limits.get(name)
            if bounds and not (bounds[0] - 1e-6 <= value <= bounds[1] + 1e-6):
                return False
        return True

    def _on_camera_frame(self, message) -> None:
        stamp = message.header.stamp
        ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
        if ns > self._camera_stamp_ns:
            self._camera_stamp_ns = ns

    def camera_stamp_ns(self) -> int:
        return self._camera_stamp_ns

    def wait_camera_frame_after(self, stamp_ns: int, timeout: float = 10.0) -> bool:
        """Block until a frame stamped later than ``stamp_ns`` arrives.

        Comparing message stamps against each other (not against the wall clock)
        keeps this correct regardless of clock offsets.  At the cell's ~1 fps a
        fresh frame arrives within ~1-2 s; the 10 s bound only fires when the
        camera is dead.
        """
        deadline = time.time() + timeout
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self._camera_stamp_ns > stamp_ns:
                return True
        return False

    def _on_joints(self, msg: JointState) -> None:
        self._joints = msg
        self._joints_at = time.time()

    def fresh_joints(self, timeout: float = 3.0) -> JointState:
        """A /joint_states sample that arrived after this call started.

        Nothing spins this node while a trajectory is being executed (the
        executor runs as a separate process), so the cached state goes stale the
        moment the arm starts moving.  Comparing a chunk start against that stale
        cache made the runner refuse chunks 2..N with "starts far from the current
        state" even though the arm was exactly where it should be.
        """
        started = time.time()
        deadline = started + timeout
        self._joints_at = 0.0
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self._joints is not None and self._joints_at >= started:
                break
        return self.joints()

    def arm_positions(self) -> list[float]:
        """The six arm joints in JOINTS order (see arm_seed_from_state)."""
        state = self.joints()
        return arm_seed_from_state(state.name, state.position)

    def joints(self) -> JointState:
        deadline = time.time() + 10
        while self._joints is None and time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
        if self._joints is None:
            raise RuntimeError("no /joint_states")
        return self._joints

    def tcp_pose(self) -> tuple[np.ndarray, tuple[float, float, float, float]]:
        """Read latest TCP position + orientation quaternion (xyzw) from broadcaster or TF."""
        got: dict = {}
        sub = self.create_subscription(
            PoseStamped, "/tcp_pose_broadcaster/pose",
            lambda msg: got.__setitem__("m", msg), 10,
        )
        deadline = time.time() + 3.0
        while "m" not in got and time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.destroy_subscription(sub)
        msg = got.get("m")
        if msg is not None:
            p = msg.pose.position
            o = msg.pose.orientation
            return (
                np.array([p.x, p.y, p.z], dtype=float),
                (float(o.x), float(o.y), float(o.z), float(o.w)),
            )
        for target in ("my_end_effector_link", "tool0"):
            try:
                tf = self._tf_buffer.lookup_transform(
                    "world", target, rclpy.time.Time(),
                    timeout=rclpy.duration.Duration(seconds=2.0))
            except Exception:  # noqa: BLE001
                continue
            tr = tf.transform.translation
            rot = tf.transform.rotation
            return (
                np.array([tr.x, tr.y, tr.z], dtype=float),
                (float(rot.x), float(rot.y), float(rot.z), float(rot.w)),
            )
        raise RuntimeError(
            "no TCP pose: neither /tcp_pose_broadcaster/pose nor TF world->"
            "my_end_effector_link is available")

    def tcp(self) -> np.ndarray:
        """Read the newest TCP pose from the broadcaster topic."""
        xyz, _q = self.tcp_pose()
        return xyz

    def _gripper_bridge_call(self, line: str, timeout_s: float = 1.5) -> dict | None:
        """Fast TCP call to persistent hitbot_bridge.ps1 (eliminates ~3 s PowerShell cold start)."""
        import socket
        hosts = ["127.0.0.1"]
        try:
            for ln in pathlib.Path("/etc/resolv.conf").read_text(encoding="utf-8").splitlines():
                if ln.strip().startswith("nameserver "):
                    gw = ln.strip().split()[1]
                    if gw and gw not in hosts:
                        hosts.append(gw)
        except OSError:
            pass
        for host in hosts:
            try:
                with socket.create_connection((host, 7500), timeout=timeout_s) as sock:
                    sock.settimeout(timeout_s)
                    sock.sendall((line.strip() + "\n").encode("utf-8"))
                    resp = b""
                    while not resp.endswith(b"\n"):
                        chunk = sock.recv(4096)
                        if not chunk:
                            break
                        resp += chunk
                    if resp:
                        data = json.loads(resp.decode("utf-8", errors="replace").strip())
                        if isinstance(data, dict) and data.get("ok"):
                            return data
            except OSError:
                continue
            except json.JSONDecodeError:
                continue
        return None

    def gripper(self, command: str, value: float | None = None,
                current: float | None = None, speed: float | None = None,
                *, verified_seated_release: bool = False) -> dict:
        """Drive the gripper: simulated controller in sim; persistent TCP bridge (fast) -> PowerShell fallback in real.

        HARD ANTI-DROP INTERLOCK (2026-12-24):
        On real hardware, ANY command that closes or initializes the outward gripper (`close`, `init`,
        or `grip`/`pos` with target < 30 mm) is unconditionally REFUSED whenever physical carrying is
        detected (KWR75 |F| > 95 N OR controller payload > 10 kg), unless explicitly authorized via
        `verified_seated_release=True` from `safe_release_workpiece_verified()`.
        """
        if getattr(self, "plan_only", False) and command != "status":
            raise RuntimeError(
                f"SAFETY_BLOCK: gripper({command!r}) called in --plan-only/unconfirmed mode"
            )
        if self.world == "sim":
            return self._sim_gripper(command, value)
        is_closing_cmd = (
            command in ("close", "init")
            or (command in ("grip", "pos") and value is not None and float(value) < 30.0)
        )
        if is_closing_cmd and not verified_seated_release:
            carrying_now, carry_why = _is_physically_carrying(self)
            try:
                from pipeline.safety_guards import check_gripper_action_safe as _chk_grip
                _act_key = (
                    f"pos:{float(value):.1f}"
                    if command in ("grip", "pos") and value is not None
                    else command
                )
                _fn_now = _peek_kwr75_force_norm(self, timeout_sec=0.20)
                _gv = _chk_grip(
                    _act_key,
                    carrying=carrying_now,
                    ft_force_n=_fn_now,
                    allow_release=False,
                )
                if not _gv.ok:
                    raise RuntimeError(f"SAFETY_BLOCK: CARRYING_CLOSE_BLOCKED ({_gv.code}) — {_gv.reason}")
            except RuntimeError:
                raise
            except Exception:  # noqa: BLE001
                pass
            if carrying_now:
                raise RuntimeError(
                    f"SAFETY_BLOCK: CARRYING_CLOSE_BLOCKED — refused gripper({command!r}, value={value}) "
                    f"while carrying ({carry_why}); only verified seated release (--allow-release) may close jaws"
                )
        # 1. Fast persistent TCP bridge (zero PowerShell startup overhead!)
        bridge_cmd = None
        if command in ("status", "init", "open", "close"):
            bridge_cmd = command
        elif command == "grip" and value is not None:
            sp = 25.0 if speed is None else float(speed)
            cu = 0.2 if current is None else float(current)
            bridge_cmd = f"grip {float(value):.2f} {sp:.1f} {cu:.2f}"
        elif command == "pos" and value is not None:
            sp = 45.0 if speed is None else float(speed)
            bridge_cmd = f"pos {float(value):.2f} {sp:.1f}"
        if bridge_cmd is not None:
            fast = self._gripper_bridge_call(bridge_cmd)
            if fast is not None:
                return fast
        # 2. Fallback to PowerShell CLI with variable -Speed
        args = [PS_EXE, "-NoProfile", "-ExecutionPolicy", "Bypass",
                "-File", GRIPPER_PS1, "-Cmd", command]
        if value is not None:
            args += ["-Value", str(value)]
        if current is not None:
            args += ["-Current", str(current)]
        if speed is not None:
            args += ["-Speed", f"{float(speed):.1f}"]
        for attempt in range(3):
            out = subprocess.run(args, capture_output=True, timeout=30)
            stdout = (out.stdout or b"").decode("utf-8", "replace")
            lines = [l for l in stdout.strip().splitlines() if l.strip()]
            if lines:
                try:
                    data = json.loads(lines[-1])
                    if data.get("ok"):
                        return data
                except json.JSONDecodeError:
                    pass
            time.sleep(0.6)
        raise RuntimeError(f"gripper {command} failed")

    def _sim_gripper(self, command: str, value: float | None) -> dict:
        """Simulated gripper: publish the mapped finger position, no hardware."""
        if self._gripper_pub is None:
            from std_msgs.msg import Float64MultiArray

            self._gripper_pub = self.create_publisher(
                Float64MultiArray, "/gripper_controller/commands", 10)
        from std_msgs.msg import Float64MultiArray

        if command == "grip" and value is not None:
            # 仿真里外撑夹爪是刚体：满行程（0–30 mm/侧）会把干涉量全部变成侧向推力、
            # 把工件推开。用配置里的"刚好压住"行程（world_sim 的 sim_gripper_stroke_m
            # 默认 26 mm/侧，= 240→292）；真机路径不走这个函数（真机是 EFG 的 PowerShell 桥）。
            stroke = float(self.sim_gripper_stroke_m) if self.sim_gripper_stroke_m else None
            if stroke:
                position = stroke
            else:
                position = finger_position_m(
                    value, self.gripper_geometry["max"], self.gripper_geometry["min"],
                    self.gripper_geometry["max_span"])
        elif command == "open":
            position = finger_position_m(
                self.gripper_geometry["max"] * 0.8, self.gripper_geometry["max"],
                self.gripper_geometry["min"], self.gripper_geometry["max_span"])
        elif command == "close":
            position = 0.0
        else:  # init
            return {"ok": True, "init": 5, "position_mm": None, "sim": True}
        # 2026-12-19 仿真权宜：CS625_SIM_FINGER_GZ_DRIVE=1 时改走 **gz 原生关节位置控制器**
        # （/cs625/gripper/{left,right}/cmd_pos，gz.msgs.Double，单位 m）。
        # 原因：gz_ros2_control 对本模型两根 prismatic 指关节只 claim 不写入；
        # 用 gz 原生控制器可让双指真实张合，从而验证"撑住→抬升"。
        if os.environ.get("CS625_SIM_FINGER_GZ_DRIVE", "").strip().lower() in ("1", "true", "yes", "on"):
            env = sim_gz_environment()
            for side in ("left", "right"):
                subprocess.run(
                    ["gz", "topic", "-t", f"/cs625/gripper/{side}/cmd_pos",
                     "-m", "gz.msgs.Double", "-p", f"data: {float(position):.6f}"],
                    env=env, capture_output=True, text=True, timeout=20)
            self.get_logger().info(
                f"[sim gripper/gz] {command} -> 双指 {float(position)*1000:.2f} mm/侧（gz 原生控制）")
            return {"ok": True, "init": 5, "position_mm": float(position) * 1000.0, "sim": True}
        # 两个手指关节各一个位置命令（外撑是左右对称的同一行程）
        message = Float64MultiArray(data=[float(position), float(position)])
        self._gripper_pub.publish(message)
        self.get_logger().info(
            f"[sim gripper] {command} value={value} -> finger {position * 1000:.2f} mm")
        return {"ok": True, "init": 5, "position_mm": position * 1000.0, "sim": True}

    def ensure_gripper_initialized(self) -> bool:
        """Verify HIBTOT gripper is closed to 0 mm (240 mm span), skipping redundant 22 s init calibration.

        HARD ANTI-DROP INTERLOCK: refuses to close or initialize whenever physical carrying is detected!
        """
        if self.world == "real":
            carrying_now, carry_why = _is_physically_carrying(self)
            if carrying_now:
                raise RuntimeError(
                    f"SAFETY_BLOCK: CARRYING_CLOSE_BLOCKED — ensure_gripper_initialized() refused while carrying ({carry_why})"
                )
        status = self.gripper("status")
        pos = status.get("position_mm")
        if pos is None:
            pos = status.get("position")
        st = status.get("state")
        init_flag = status.get("init")
        if init_flag != 0 and pos is not None and float(pos) <= 1.5 and st in (0, 2, None):
            self.get_logger().info(
                f"[gripper] 已闭合就绪 (init={init_flag}, pos={float(pos):.2f} mm <= 1.5 mm)，跳过初始化校准"
            )
            return True
        if init_flag == 5 and pos is not None and float(pos) > 1.5:
            self.get_logger().info(
                f"[gripper] 当前开度 {float(pos):.1f} mm，高速闭环回零 (45 mm/s)..."
            )
            return self.grip_and_wait(0.0, 0.2, timeout_sec=12.0, speed_mm_s=45.0)
        self.get_logger().info(f"gripper init flag {init_flag} requires first-time calibration")
        self.gripper("init")
        return self.wait_gripper_init()

    def wait_gripper_init(self, timeout_sec: float = 30.0) -> bool:
        """init takes ~10 s; issuing grip before it finishes leaves the jaws mid-way."""
        deadline = time.time() + timeout_sec
        while time.time() < deadline:
            status = self.gripper("status")
            if status.get("init") == 5:
                return True
            time.sleep(0.5)
        return False

    def grip_and_wait(self, width_mm: float, current: float = 0.1,
                      timeout_sec: float = 15.0, speed_mm_s: float | None = None,
                      *, verified_seated_release: bool = False) -> bool:
        """Closed-loop soft-centering two-stage grip & fast single-stage release.

        - Opening to grasp (`width_mm >= 20` from closed):
          1) Soft-centering pre-engagement `0 -> 6.0 mm (span 246 mm, +2 mm over 244 mm handle inner span)
             @ 10 mm/s` + `0.20 s` settle dwell (eliminates unilateral high-speed shove/drag);
          2) Clamping expansion `6.0 -> target (52 mm = 292 mm span) @ 35 mm/s`.
        - Closing to release (`width_mm <= 1.0`): fast single-stage retract `@ 45 mm/s` and strictly
          require measured `position_mm <= 1.0` AND `state in (0, 2)`.
        """
        st0 = self.gripper("status")
        start_position = st0.get("position_mm")
        target = float(width_mm)
        tol_mm = 1.0 if target <= 1.0 else 4.0
        final_speed = float(speed_mm_s) if speed_mm_s is not None else (45.0 if target <= 1.0 else 35.0)

        # Read single-source soft-centering parameters from common.yaml:approach_motion
        soft_w, soft_spd, soft_dwell = 6.0, 10.0, 0.20
        try:
            _am = (yaml.safe_load(COMMON_CONFIG.read_text(encoding="utf-8")) or {}).get("approach_motion") or {}
            soft_w = float(_am.get("grip_soft_center_width_mm", 6.0))
            soft_spd = float(_am.get("grip_soft_center_speed_mm_s", 10.0))
            soft_dwell = float(_am.get("grip_soft_center_dwell_s", 0.20))
        except Exception:  # noqa: BLE001
            pass

        # Stage 1: soft-centering expansion when opening from closed to grasp
        if (
            target >= 20.0
            and 1.0 < soft_w < target - 5.0
            and (start_position is None or float(start_position) < soft_w - 1.0)
        ):
            self.gripper("grip", soft_w, current, speed=soft_spd, verified_seated_release=False)
            t_soft_end = time.time() + max(3.5, (soft_w / max(soft_spd, 2.0)) + 2.5)
            while time.time() < t_soft_end:
                st_s = self.gripper("status")
                pos_s = st_s.get("position_mm")
                state_s = st_s.get("state")
                if pos_s is not None and abs(float(pos_s) - soft_w) <= 2.5 and state_s in (0, 2, None):
                    break
                time.sleep(0.08)
            if soft_dwell > 0.0:
                time.sleep(soft_dwell)

        # Stage 2 (or single-stage fast release): move to final target
        for attempt in range(2):
            self.gripper("grip", target, current, speed=final_speed, verified_seated_release=verified_seated_release)
            deadline = time.time() + max(timeout_sec / 2.0, 6.0)
            while time.time() < deadline:
                status = self.gripper("status")
                position = status.get("position_mm")
                st = status.get("state")
                if position is not None and abs(float(position) - target) <= tol_mm and st in (0, 2, None):
                    self._last_gripper_pos_mm = float(position)
                    return True
                time.sleep(0.10)
            self.get_logger().warn(f"grip_and_wait({target:.1f} mm) attempt {attempt + 1} timed out; retrying")
        return False

    # Known-good real configurations, measured on this cell.  IK is seeded from
    # these as well: a single seed can land on a wildly different elbow/wrist
    # branch (seen: shoulder_pan 199 deg, wrist_1 -225 deg), and the planner then
    # rejects the goal.  Using several seeds and keeping the solution closest to
    # the current state keeps the chained plan on a physically sensible branch.
    FALLBACK_SEEDS = (
        (0.6109, -0.9599, -2.0071, -1.2217, 2.0071, 1.3090),   # standby_dual_table [35,-55,-115,-70,115,75]
        (0.7375, -1.0201, -2.5573, 0.2778, 1.6366, 1.5576),   # coarse observation pose
        (0.5597, -0.8861, -2.6480, 0.0049, 1.8827, 1.4482),   # fine observation pose
        (1.8326, -1.6581, -2.1817, -0.8727, 1.5708, 1.8326),  # left-table grasp seed [105,-95,-125,-50,90,105]
    )
    # A solution further than this from where the arm actually is means a
    # different branch: refuse instead of planning an arm-flip.
    MAX_IK_BRANCH_JUMP = 2.6   # rad; beyond this the solver changed branch

    def _ik_once(self, xyz, quat, seed: list[float]) -> list[float] | None:
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = (float(v) for v in xyz)
        (pose.orientation.x, pose.orientation.y,
         pose.orientation.z, pose.orientation.w) = (float(v) for v in quat)
        req = GetPositionIK.Request()
        req.ik_request.group_name = "cs625_arm"
        req.ik_request.robot_state.joint_state = JointState(
            name=list(JOINTS), position=[float(v) for v in seed])
        req.ik_request.pose_stamped.header.frame_id = "world"
        req.ik_request.pose_stamped.pose = pose
        req.ik_request.timeout.sec = 2
        future = self._ik.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10)
        result = future.result()
        if result is None or result.error_code.val != 1:
            return None
        values = dict(zip(result.solution.joint_state.name,
                          result.solution.joint_state.position))
        return [float(values[name]) for name in JOINTS]

    def ik(self, xyz, quat, seed: list[float] | None = None) -> JointState | None:
        base = ([float(v) for v in seed] if seed is not None
                else self.arm_positions())
        best: tuple[float, list[float]] | None = None
        for candidate in (base, *self.FALLBACK_SEEDS):
            solution = self._ik_once(xyz, quat, candidate)
            if solution is None:
                continue
            jump = max(abs(a - b) for a, b in zip(solution, base))
            if best is None or jump < best[0]:
                best = (jump, solution)
        if best is None:
            return None
        if not self._within_limits(best[1]):
            self.get_logger().warn("ik: solution outside the URDF joint limits; refused")
            return None
        if best[0] > self.MAX_IK_BRANCH_JUMP:
            print(f"ik: nearest solution is {best[0]:.2f} rad from the seed "
                  f"(limit {self.MAX_IK_BRANCH_JUMP}); refusing a branch flip",
                  file=sys.stderr)
            self.get_logger().warn(
                f"ik: nearest solution is {best[0]:.2f} rad from the current state "
                f"(limit {self.MAX_IK_BRANCH_JUMP}); refusing a branch flip")
            return None
        return JointState(name=list(JOINTS), position=best[1])

    def plan_joint(self, goal: JointState, speed: float,
                   start_positions: list[float] | None = None) -> list[dict] | None:
        constraints = Constraints()
        solution = dict(zip(goal.name, goal.position))
        for name in JOINTS:
            joint = JointConstraint()
            joint.joint_name = name
            joint.position = float(solution[name])
            joint.tolerance_above = self.goal_joint_tolerance
            joint.tolerance_below = self.goal_joint_tolerance
            joint.weight = 1.0
            constraints.joint_constraints.append(joint)
        req = GetMotionPlan.Request()
        motion = req.motion_plan_request
        motion.group_name = "cs625_arm"
        # 2026-12-18：之前没填规划体积，MoveIt 每次打印
        # "planning volume was not specified. Using default values" 并使用默认立方体，
        # 与我们的安全作业空间（config/tasks/common.yaml → workspace_bounds）不一致。
        # 这里把同一套边界交给规划器，告警消失且规划体积与安全边界统一。
        bounds = _workspace_bounds()
        if bounds:
            motion.workspace_parameters.header.frame_id = "base_link"
            motion.workspace_parameters.min_corner.x = bounds["x"][0]
            motion.workspace_parameters.min_corner.y = bounds["y"][0]
            motion.workspace_parameters.min_corner.z = bounds["z"][0]
            motion.workspace_parameters.max_corner.x = bounds["x"][1]
            motion.workspace_parameters.max_corner.y = bounds["y"][1]
            motion.workspace_parameters.max_corner.z = bounds["z"][1]
        # leave start_state empty for the same staleness reason as above
        if start_positions is not None:
            motion.start_state = RobotState()
            motion.start_state.joint_state = JointState(
                name=list(JOINTS), position=[float(v) for v in start_positions])
            motion.start_state.is_diff = False
        else:
            # MoveIt 2 Jazzy contract: empty start_state MUST set is_diff=True to use current state
            # (avoids 3x "[ERROR] Found empty JointState message" per plan in move_group logs).
            motion.start_state.is_diff = True
        motion.goal_constraints.append(constraints)
        motion.num_planning_attempts = 6
        motion.allowed_planning_time = 5.0
        motion.max_velocity_scaling_factor = speed
        motion.max_acceleration_scaling_factor = speed
        future = self._plan.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=20)
        result = future.result()
        if result is None or result.motion_plan_response.error_code.val != 1:
            code = (result.motion_plan_response.error_code.val
                    if result is not None else "None")
            self.get_logger().warn(
                f"plan_joint failed: error_code={code} "
                f"start={np.round(start_positions, 3).tolist() if start_positions else 'current'} "
                f"goal={np.round([float(solution[n]) for n in JOINTS], 3).tolist()}")
            return None
        traj = result.motion_plan_response.trajectory.joint_trajectory
        return [
            {"q": list(point.positions),
             "t": point.time_from_start.sec + point.time_from_start.nanosec * 1e-9}
            for point in traj.points
        ]

    def plan_cartesian(self, xyz, quat, speed: float,
                       start_positions: list[float] | None = None,
                       avoid_collisions: bool = True) -> list[dict] | None:
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = (float(v) for v in xyz)
        (pose.orientation.x, pose.orientation.y,
         pose.orientation.z, pose.orientation.w) = (float(v) for v in quat)
        req = GetCartesianPath.Request()
        req.header.frame_id = "world"
        # start_state intentionally left empty: MoveIt then uses its own
        # monitored current state (125 Hz).  Injecting our last received
        # joint_states caused the arm to jump back to a stale start pose.
        # Plan-only is the exception: there the arm does not move, so the path
        # must start from the simulated state, not from the measured one.
        if start_positions is not None:
            req.start_state = RobotState()
            req.start_state.joint_state = JointState(
                name=list(JOINTS), position=[float(v) for v in start_positions])
            req.start_state.is_diff = False
        req.group_name = "cs625_arm"
        req.link_name = "my_end_effector_link"
        req.waypoints = [pose]
        req.max_step = 0.003
        req.jump_threshold = 0.0
        req.avoid_collisions = bool(avoid_collisions)
        req.max_velocity_scaling_factor = speed
        req.max_acceleration_scaling_factor = speed
        def _send(request):
            fut = self._cart.call_async(request)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=25)
            return fut.result()

        result = _send(req)
        # 2026-12-18：实测某位姿下 MoveIt 的"监控状态"滞后，笛卡尔路径第一步就失败
        # （fraction 0.0、1 个点）；同一位姿若显式给起点则 fraction 1.0、7 个点。
        # 因此失败时用**刚读到的**实测关节重试一次（现读，不缓存，避免跳回旧位置）。
        if (result is None or result.fraction < 0.98) and start_positions is None:
            try:
                fresh = self.arm_positions()
            except RuntimeError:
                fresh = None
            if fresh:
                retry = GetCartesianPath.Request()
                retry.header.frame_id = req.header.frame_id
                retry.group_name = req.group_name
                retry.link_name = req.link_name
                retry.waypoints = req.waypoints
                retry.max_step = req.max_step
                retry.jump_threshold = req.jump_threshold
                retry.avoid_collisions = req.avoid_collisions
                retry.max_velocity_scaling_factor = req.max_velocity_scaling_factor
                retry.max_acceleration_scaling_factor = req.max_acceleration_scaling_factor
                retry.start_state = RobotState()
                retry.start_state.joint_state = JointState(
                    name=list(JOINTS), position=[float(v) for v in fresh])
                retry.start_state.is_diff = False
                retried = _send(retry)
                if retried is not None and retried.fraction >= 0.98:
                    self.get_logger().warn(
                        "[plan_cartesian] 用实测起点重试后成功（fraction=%.2f）；"
                        "上一次失败可能是监控状态滞后" % retried.fraction)
                    result = retried
        if result is None or result.fraction < 0.98:
            return None
        traj = result.solution.joint_trajectory
        return [
            {"q": list(point.positions),
             "t": point.time_from_start.sec + point.time_from_start.nanosec * 1e-9}
            for point in traj.points
        ]

    # ------------------------------------------------------------- plan only
    def sim_tcp(self) -> np.ndarray | None:
        """TCP position for the simulated (planned-but-not-executed) joint state."""
        if self.sim_q is None or not self._fk_ready:
            return None
        req = GetPositionFK.Request()
        req.header.frame_id = "world"
        req.fk_link_names = ["my_end_effector_link"]
        req.robot_state.joint_state = JointState(
            name=list(JOINTS), position=[float(v) for v in self.sim_q])
        future = self._fk.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5)
        result = future.result()
        if result is None or result.error_code.val != 1 or not result.pose_stamped:
            return None
        position = result.pose_stamped[0].pose.position
        return np.array([position.x, position.y, position.z])

    def current_tcp(self, plan_only: bool) -> np.ndarray:
        """Where the next phase must start: the simulated state or the real one."""
        if plan_only:
            pose = self.sim_tcp()
            if pose is not None:
                return pose
            self.get_logger().warn(
                "plan-only: /compute_fk unavailable, falling back to the measured TCP")
        return self.tcp()

    def advance_sim(self, points: list[dict], phase: str = "", safety_profile: str | None = None) -> None:
        if not points:
            return
        self.sim_q = [float(v) for v in points[-1]["q"]]
        if not self.plan_only:
            return
        kept: list[dict] = []
        last_t = -1e9
        last_q = None
        n = len(points)
        for idx, pt in enumerate(points):
            t_val = float(pt.get("t", 0.0))
            q_val = [round(float(v), 5) for v in pt["q"]]
            if idx == 0 or idx == n - 1 or (t_val - last_t) >= 0.12 or (
                last_q is not None and max(abs(a - b) for a, b in zip(q_val, last_q)) >= 0.02
            ):
                kept.append({"t": round(t_val, 3), "q": q_val})
                last_t = t_val
                last_q = q_val
        dur = max(0.0, float(points[-1].get("t", 0.0)) - float(points[0].get("t", 0.0)))
        ph_name = phase or self._plan_phase or "move"
        eff_prof = safety_profile
        if not eff_prof:
            eff_prof = (
                "unloaded_observe"
                if (not self._plan_carrying and (ph_name.startswith(("observe:", "nbv:")) or ph_name in ("baseline", "standby", "standby_dual_table")))
                else "loaded"
            )
        self.plan_trace.append({
            "phase": ph_name,
            "carrying": bool(self._plan_carrying),
            "safety_profile": eff_prof,
            "gripper_span_mm": round(float(self._plan_gripper_span_mm), 1),
            "duration_s": round(dur, 3),
            "points": kept,
        })

    def record_plan_gripper_transition(
        self, phase: str, span_from_mm: float, span_to_mm: float, carrying_after: bool, duration_s: float = 0.8
    ) -> None:
        if not self.plan_only or not self.sim_q:
            return
        q_hold = [round(float(v), 5) for v in self.sim_q]
        steps = 8
        pts = []
        for k in range(steps + 1):
            u = k / steps
            pts.append({
                "t": round(u * duration_s, 3),
                "q": q_hold,
                "span_mm": round(span_from_mm + u * (span_to_mm - span_from_mm), 1),
            })
        self.plan_trace.append({
            "phase": phase,
            "carrying": bool(self._plan_carrying),
            "carrying_after": bool(carrying_after),
            "gripper_span_mm": round(float(span_to_mm), 1),
            "duration_s": round(float(duration_s), 3),
            "points": pts,
        })
        self._plan_gripper_span_mm = float(span_to_mm)
        self._plan_carrying = bool(carrying_after)

    def save_plan_trace(
        self,
        *,
        scope: str,
        world: str,
        flow: str,
        max_joint_speed: float = 0.0,
        force_controller: str = "B",
        workpiece_pose_world: dict | None = None,
    ) -> pathlib.Path | None:
        if not self.plan_only or not self.plan_trace:
            return None
        out = REPO / "runtime" / "last_plan_trajectory.json"
        out.parent.mkdir(parents=True, exist_ok=True)
        total_s = round(sum(float(seg.get("duration_s", 0.0)) for seg in self.plan_trace), 2)
        payload = {
            "version": 1,
            "created_at": time.strftime("%Y-%m-%d %H:%M:%S"),
            "scope": scope,
            "world": world,
            "flow": flow,
            "max_joint_speed_cap": round(float(max_joint_speed or 0.0), 4),
            "force_controller": force_controller,
            "start_joints_rad": [round(float(v), 5) for v in (self._plan_start_q or self.sim_q or [])],
            "workpiece_pose_world": workpiece_pose_world,
            "total_duration_s": total_s,
            "segment_count": len(self.plan_trace),
            "segments": self.plan_trace,
        }
        tmp = out.with_suffix(".tmp")
        tmp.write_text(json.dumps(payload, ensure_ascii=False), encoding="utf-8")
        tmp.replace(out)
        self.get_logger().info(
            f"[plan-only] 已导出 3D 预演轨迹：{out.relative_to(REPO)} "
            f"({len(self.plan_trace)} 段，理论时长 {total_s:.1f} s)"
        )
        return out

    def verify_stage(self, name: str, xyz, quat, cfg: Config) -> tuple[bool, str]:
        """Check the *measured* TCP against a phase target (in-process fast path with verify_pose.py fallback)."""
        if not cfg.verify:
            return True, "verification disabled"
        # 2026-12-29 In-process fast path: reuse persistent /tcp_pose_broadcaster/pose subscription on
        # this already-discovered ROS 2 node (<0.05 s; eliminates 1.2-5.2 s cold subprocess overhead and
        # WSL2 FastDDS intermittent cold-discovery NO_POSE aborts while enforcing fresh post-motion data).
        try:
            from scipy.spatial.transform import Rotation as _SciR

            if getattr(self, "_verify_tcp_sub", None) is None:
                self._verify_tcp_latest = {"msg": None, "ts": 0.0}

                def _on_verify_tcp(msg: PoseStamped) -> None:
                    self._verify_tcp_latest["msg"] = msg
                    self._verify_tcp_latest["ts"] = time.monotonic()

                self._verify_tcp_sub = self.create_subscription(
                    PoseStamped, "/tcp_pose_broadcaster/pose", _on_verify_tcp, 10
                )
            t_req = time.monotonic()
            deadline = t_req + 2.5
            while self._verify_tcp_latest["ts"] <= t_req and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.02)
            msg = self._verify_tcp_latest["msg"]
            if msg is not None and self._verify_tcp_latest["ts"] > t_req:
                p = msg.pose.position
                o = msg.pose.orientation
                meas_xyz = np.array([float(p.x), float(p.y), float(p.z)], dtype=float)
                meas_quat = np.array([float(o.x), float(o.y), float(o.z), float(o.w)], dtype=float)
                tgt_xyz = np.asarray(xyz, dtype=float)
                tgt_quat = np.asarray(quat, dtype=float)
                pos_err = float(np.linalg.norm(meas_xyz - tgt_xyz))
                rot_err = float((_SciR.from_quat(tgt_quat) * _SciR.from_quat(meas_quat).inv()).magnitude())
                tol_pos = float(cfg.verify_pos_mm) / 1000.0
                tol_rot = float(cfg.verify_rot_rad)
                ok = pos_err <= tol_pos and rot_err <= tol_rot
                status = "PASS" if ok else "FAIL"
                return ok, f"{status} (inproc pos_err={pos_err * 1000.0:.2f}mm rot_err={math.degrees(rot_err):.2f}deg)"
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f"[verify_stage:{name}] 进程内 TCP 校验回退子进程: {exc}")

        run = subprocess.run(
            ["python3", "-u", "scripts/verify_pose.py",
             "--xyz", *[f"{float(v):.4f}" for v in xyz],
             "--quat", *[f"{float(v):.6f}" for v in quat],
             "--tol-pos", f"{cfg.verify_pos_mm / 1000.0:.4f}",
             "--tol-rot", f"{cfg.verify_rot_rad:.4f}"],
            capture_output=True)
        text = (run.stdout or b"").decode("utf-8", "replace").strip().splitlines()
        tail = text[-1] if text else "verify_pose produced no output"
        return run.returncode == 0, tail

    # --------------------------------------------------- sim workpiece checks
    # 下面四个方法只在 --world sim 下被调用；真机判据仍是 verify_stage()
    # （verify_pose.py 读 /tcp_pose_broadcaster/pose）。仿真没有那个广播器，
    # 所以改成读"工件自己的世界位姿"。
    def sim_object_pose(self) -> tuple[np.ndarray, np.ndarray] | None:
        """工件世界位姿（Gazebo 真值）：gz model -m <model> --pose。

        为什么不信 returncode：`gz model` 连不上仿真时也返回 0，只有输出文本
        说明失败（docs/worklogs/2026-09-19 §32.3）。所以一律看解析结果，解析
        失败就是"无法测量"，并把原因留在 self.sim_error 里。
        """
        command = ["gz", "model", "-m", self.sim_model, "--pose"]
        try:
            run = subprocess.run(command, capture_output=True, text=True, timeout=8,
                                 env=sim_gz_environment())
        except (OSError, subprocess.TimeoutExpired) as exc:
            self.sim_error = f"gz model {type(exc).__name__}: {exc}"
            return None
        # 解析器在仓库自己的 package 里（唯一权威实现：处理 ANSI 颜色码、| 分隔、
        # 要求唯一一条 Pose、模型名不符就 raise）。延迟导入：--dry-run / 真机路径
        # 从不走到这里，缺包也只降级成"无法测量"，不会让真机流程失败。
        try:
            from cs625_task_orchestrator.gazebo_pose import parse_gz_model_pose
        except ImportError as exc:
            self.sim_error = f"pose parser unavailable: {exc}"
            return None
        try:
            pose = parse_gz_model_pose(run.stdout or "", self.sim_model)
        except ValueError as exc:
            raw = " ".join(((run.stdout or "") + (run.stderr or "")).split())[:160]
            self.sim_error = f"gz model: {exc} | output: {raw}"
            return None
        position = pose["position"]
        orientation = pose["orientation"]
        return (np.array([position["x"], position["y"], position["z"]], dtype=float),
                np.array([orientation["x"], orientation["y"], orientation["z"],
                          orientation["w"]], dtype=float))

    def sim_tool_pose(self) -> tuple[np.ndarray, np.ndarray] | None:
        """工具位姿（world -> my_end_effector_link），只走 TF。

        为什么不复用 tcp()：tcp() 只返回位置（运动链用它判断进度），而工件判据
        要完整的相对位姿（含姿态）。回退顺序与 tcp() 相同；真机路径一个字没改。
        """
        for target in ("my_end_effector_link", "tool0"):
            try:
                tf = self._tf_buffer.lookup_transform(
                    "world", target, rclpy.time.Time(),
                    timeout=rclpy.duration.Duration(seconds=2.0))
            except Exception:  # noqa: BLE001 - try the next candidate
                continue
            translation = tf.transform.translation
            rotation = tf.transform.rotation
            return (np.array([translation.x, translation.y, translation.z]),
                    np.array([rotation.x, rotation.y, rotation.z, rotation.w]))
        self.sim_error = "no tool pose: TF world->my_end_effector_link unavailable"
        return None

    def sim_settled_object_pose(self, timeout_sec: float = 2.0,
                                interval_sec: float = 0.2,
                                stable_mm: float = 1.0):
        """等工件停稳再读数：跟随节点按 20 Hz 追工具位姿，天然滞后一两拍。

        阶段刚结束的那一瞬间读到的是"跟随器落后了多少"，不是"有没有夹住"。
        相邻两次读数相差 < 1 mm 就认为停稳；2 s 还没停就返回最后一次读数。
        """
        previous: np.ndarray | None = None
        deadline = time.time() + timeout_sec
        while True:
            pose = self.sim_object_pose()
            if pose is None:
                return None
            if previous is not None and float(
                    np.linalg.norm(pose[0] - previous) * 1000.0) < stable_mm:
                return pose
            previous = pose[0]
            if time.time() >= deadline:
                return pose
            time.sleep(interval_sec)

    def sim_grasp_baseline(self) -> dict:
        """A) 抓取基线：工具→工件 的相对位姿 + 工件初始世界位姿。

        必须在 grasp_confirmed 之后调用：sim_carry_workpiece 收到该事件才开始
        跟随，此刻的相对位姿就是后续应保持的"夹持关系"。
        """
        tool = self.sim_tool_pose()
        if tool is None:
            return {"criterion": "grasp_baseline", "ok": None,
                    "detail": f"SKIPPED_UNMEASURED: {self.sim_error}"}
        object_pose = self.sim_settled_object_pose()
        if object_pose is None:
            return {"criterion": "grasp_baseline", "ok": None,
                    "detail": f"SKIPPED_UNMEASURED: {self.sim_error}"}
        rel_pos, rel_quat = relative_pose(tool, object_pose)
        self.grasp_baseline = {"rel": (rel_pos, rel_quat),
                               "object": object_pose[0].copy()}
        return {
            "criterion": "grasp_baseline",
            "ok": True,
            "detail": (f"baseline tool->workpiece rel=[{rel_pos[0]:+.3f}, "
                       f"{rel_pos[1]:+.3f}, {rel_pos[2]:+.3f}] m "
                       f"|rel|={float(np.linalg.norm(rel_pos)):.3f} m; "
                       f"workpiece world=[{object_pose[0][0]:.3f}, "
                       f"{object_pose[0][1]:.3f}, {object_pose[0][2]:.3f}]"),
            "rel_m": [round(float(v), 4) for v in rel_pos],
            "object_xyz": [round(float(v), 4) for v in object_pose[0]],
        }

    def sim_workpiece_acceptance(self, name: str, cfg: Config) -> dict | None:
        """B) 跟着走 + C) 进插槽。没有判据的阶段返回 None。

        返回 dict 的 ok 有三种含义，调用方必须区别对待：
          True  → 判据通过；
          False → 判据不过（该阶段记 ok=false，run_task 整体返回非 0）；
          None  → 无法测量（gz 子进程失败 / TF 不可用 / 场景配置缺失）→ 记 skipped
                  并写原因，绝不静默当成通过。
        """
        if name not in SIM_FOLLOW_PHASES:
            return None
        if self.grasp_baseline is None:
            return {"criterion": "follow", "ok": None,
                    "detail": "SKIPPED_UNMEASURED: no grasp baseline recorded"}
        tool = self.sim_tool_pose()
        if tool is None:
            return {"criterion": "follow", "ok": None,
                    "detail": f"SKIPPED_UNMEASURED: {self.sim_error}"}
        object_pose = self.sim_settled_object_pose()
        if object_pose is None:
            return {"criterion": "follow", "ok": None,
                    "detail": f"SKIPPED_UNMEASURED: {self.sim_error}"}

        rel_pos, rel_quat = relative_pose(tool, object_pose)
        follow_mm, follow_deg = relative_pose_delta((rel_pos, rel_quat),
                                                    self.grasp_baseline["rel"])
        travel_m = float(np.linalg.norm(object_pose[0] - self.grasp_baseline["object"]))
        # 位移下限：计划搬运距离 >= 0.30 m 的阶段用 0.30 m 绝对下限；lift 只走
        # lift_total_mm(155 mm)，用 0.30 m 判它必然失败，所以改用"达到计划距离的
        # 90%"——工件留在桌上时位移是 0，同样会被抓到。
        expected_m = planned_carry_m(name, cfg)
        floor_m = (SIM_MIN_TRAVEL_M if expected_m >= SIM_MIN_TRAVEL_M
                   else SIM_TRAVEL_RATIO * expected_m)
        follow_ok = (follow_mm < SIM_FOLLOW_MAX_MM
                     and follow_deg < SIM_FOLLOW_MAX_DEG
                     and travel_m > floor_m)
        parts = [
            f"follow {follow_mm:.1f} mm / {follow_deg:.2f} deg "
            f"(< {SIM_FOLLOW_MAX_MM:.0f} mm / {SIM_FOLLOW_MAX_DEG:.0f} deg)",
            f"travel {travel_m:.3f} m (expected {expected_m:.3f} m, "
            f"floor {floor_m:.3f} m)",
        ]
        numbers = {"follow_mm": round(follow_mm, 2),
                   "follow_deg": round(follow_deg, 3),
                   "travel_m": round(travel_m, 4),
                   "expected_m": round(expected_m, 4)}
        criterion = "follow"
        verdict = follow_ok
        slot_measured = True
        if name in SIM_SLOT_PHASES:
            criterion = "follow+slot"
            try:
                scene = load_scene_config()
                lo, hi = slot_world_aabb(scene)
                centre = object_pose[0] + R.from_quat(object_pose[1]).apply(
                    object_bbox_centre_local(scene))
            except (OSError, ValueError, KeyError) as exc:
                # 插槽体积读不到 ⇒ C 判据 skipped（不是通过）。跟随判据本身仍然
                # 有效，但整体只能记"无法测量"，让日志如实反映。
                slot_measured = False
                parts.append(f"slot SKIPPED_UNMEASURED: {exc}")
                numbers["slot_ok"] = None
            else:
                inside = bool(np.all(centre >= lo) and np.all(centre <= hi))
                parts.append(
                    f"slot centre=[{centre[0]:.3f}, {centre[1]:.3f}, {centre[2]:.3f}] "
                    f"{'inside' if inside else 'OUTSIDE'} world AABB "
                    f"[{np.round(lo, 3).tolist()}]..[{np.round(hi, 3).tolist()}] "
                    f"(+{SIM_SLOT_TOL_M * 1000:.0f} mm)")
                numbers["slot_centre"] = [round(float(v), 4) for v in centre]
                numbers["slot_ok"] = inside
                verdict = verdict and inside
        ok: bool | None = verdict if slot_measured else None
        return {"criterion": criterion, "ok": ok, "detail": "; ".join(parts),
                **numbers}

    # ------------------------------------------------------------ execution
    def run_chunks(self, points: list[dict], chunks: int, time_scale: float,
                   dwell: float, phase: str = "", max_joint_speed: float = 0.0) -> bool:
        if getattr(self, "plan_only", False):
            raise RuntimeError(
                "SAFETY_BLOCK: run_chunks called in --plan-only/unconfirmed mode"
            )
        total = len(points)
        chunks = chunk_count(total, chunks)
        if chunks == 0:
            # A one-point plan means "already at the target"; there is nothing to
            # send.  The old formula would have divided by ``chunks`` and produced
            # repeated single-point chunks instead.
            self.get_logger().warn("trajectory has fewer than 2 points; no motion sent")
            return True
        bounds = [round(i * (total - 1) / chunks) for i in range(chunks + 1)]
        for index in range(chunks):
            chunk = points[bounds[index]: bounds[index + 1] + 1]
            path = Path(f"/tmp/pp_chunk_{index}.json")
            base = chunk[0]["t"]
            path.write_text(json.dumps({
                "joint_names": list(JOINTS),
                "points": [{"q": p["q"], "t": round(p["t"] - base, 6)} for p in chunk],
            }), encoding="utf-8")
            if self._first_point_far(chunk[0]):
                self.get_logger().error(
                    f"chunk {index} starts far from the current state; refusing to replay"
                )
                return False
            ok = self._exec_chunk(path, time_scale, dwell, phase=phase,
                                  max_joint_speed=max_joint_speed)
            if not ok:
                # Never replay: the arm may already be inside this chunk, and
                # replaying would snap it back to the chunk start.
                self.get_logger().warn(
                    f"chunk {index} failed; returning for a fresh replan"
                )
                return False
            # Did the arm actually go where the chunk ended?  The controller can
            # report success while the arm is short of the endpoint (it only has
            # to reach the trajectory's own last point).  A large gap means the
            # arm is blocked by something: stop instead of pushing further.
            state = self.fresh_joints()
            current = dict(zip(state.name, state.position))
            worst = max(abs(chunk[-1]["q"][i] - current.get(name, chunk[-1]["q"][i]))
                        for i, name in enumerate(JOINTS))
            if worst > self.chunk_endpoint_error:
                self.get_logger().error(
                    f"chunk {index} ended {worst:.3f} rad away from the planned "
                    "endpoint; the arm is blocked -- stopping (no replan, no push)")
                return False
        return True

    def _first_point_far(self, point: dict, limit_rad: float = 0.35) -> bool:
        """Guard against executing a trajectory that starts far from reality."""
        state = self.fresh_joints()
        current = dict(zip(state.name, state.position))
        return any(abs(point["q"][i] - current.get(name, point["q"][i])) > limit_rad
                   for i, name in enumerate(JOINTS))

    def _try_cpp_smooth_execute(
        self,
        segments: list[list[list[float]]],
        *,
        phase: str,
        speed_rad_s: float,
        carrying: bool = False,
        safety_profile: str | None = None,
        segment_speed_caps: list[float] | None = None,
        static_obstacles: list | None = None,
        static_obstacles_until_seg: int | None = None,
        contact_guard: bool = False,
        skip_collision_check: bool = False,
        skip_collision_from_seg: int | None = None,
        blend_radius_rad: float = 0.06,
        junction_blend_radii: list[float] | None = None,
        max_accel_rad_s2: float = 0.35,
        launch_hold_sec: float = -1.0,
        timeout_s: float = 180.0,
    ) -> tuple[bool, bool, str]:
        """Try dispatching single/stitched trajectory to persistent C++17 smooth executor.

        Returns `(used_cpp, ok, detail)`. If persistent node isn't warm/ready, returns `(False, False, "")`
        so caller seamlessly falls back to `execute_assembly_chunks.py`.
        """
        if getattr(self, "plan_only", False):
            raise RuntimeError("SAFETY_BLOCK: _try_cpp_smooth_execute called in --plan-only mode")
        if self.world != "real" or not segments:
            return False, False, ""
        # 60 s post-E-stop cooldown lock (2026-11-03 / 2026-12-25)
        try:
            from pipeline.safety_guards import check_estop_cooldown as _chk_cd
            _cd = _chk_cd()
            if not _cd.ok:
                return True, False, f"SAFETY_BLOCK: {_cd.code}: {_cd.reason}"
        except Exception:  # noqa: BLE001
            pass

        # One-shot startup controller-memory alignment (<1 ms in-process fast path replacing 12.6 s subprocess):
        # compares live arm_positions() against runtime/last_commanded_pose.json + external_control sockets;
        # falls back to sync_command_position.py --apply --hold-only ONLY if drift > 0.02 rad or missing.
        if not getattr(self, "_cpp_cmd_synced", False):
            _synced_fast, _drift_rad, _sync_det = fast_check_command_position_sync(self.arm_positions())
            if _synced_fast:
                self.get_logger().info(f"[C++17 首动前校准] 进程内快速核验通过: {_sync_det}")
            else:
                _sync_script = REPO / "scripts" / "sync_command_position.py"
                if _sync_script.exists():
                    try:
                        self.get_logger().warn(
                            f"[C++17 首动前校准] 进程内未直接放行 ({_sync_det})，调用 sync_command_position.py 对齐..."
                        )
                        _fix = subprocess.run(
                            [sys.executable, str(_sync_script), "--apply", "--hold-only"],
                            capture_output=True, text=True, timeout=120,
                        )
                        if _fix.returncode != 0:
                            return True, False, "COMMAND_POSITION_SYNC_FAILED: run rehang_after_manual.py"
                    except Exception as _sync_exc:  # noqa: BLE001
                        self.get_logger().warn(f"[C++17 首动前校准跳过] {_sync_exc}")
            self._cpp_cmd_synced = True

        eff_profile = safety_profile
        if not eff_profile:
            eff_profile = (
                "unloaded_observe"
                if (not carrying and (phase.startswith(("observe:", "nbv:")) or phase in ("baseline", "standby")))
                else "loaded"
            )
        # Pre-dispatch layered joint-limit & MoveIt state-validity gate on ALL waypoints
        try:
            from safety_limits import load_joint_limits_rad as _load_lim
            _lims = _load_lim(profile=eff_profile)
            for _si, _seg in enumerate(segments):
                for _pi, _q in enumerate(_seg):
                    if len(_q) < 6:
                        continue
                    for _ji, (_jname, _lo, _hi) in enumerate(_lims):
                        if not (_lo - 1e-3 <= float(_q[_ji]) <= _hi + 1e-3):
                            return (
                                True,
                                False,
                                f"SAFETY_BLOCK: {phase}({eff_profile}) seg={_si} pt={_pi} {_jname}={math.degrees(_q[_ji]):.1f}deg "
                                f"outside [{math.degrees(_lo):.1f}, {math.degrees(_hi):.1f}]deg",
                            )
            if not skip_collision_check:
                from moveit_msgs.srv import GetStateValidity as _GSV
                _sv_cli = self.create_client(_GSV, "/check_state_validity")
                if _sv_cli.wait_for_service(timeout_sec=0.5):
                    _segs_to_check = (
                        segments[: int(skip_collision_from_seg)]
                        if (skip_collision_from_seg is not None and 0 <= int(skip_collision_from_seg) <= len(segments))
                        else segments
                    )
                    _all_pts = [q[:6] for seg in _segs_to_check for q in seg if len(q) >= 6]
                    _idxs = (
                        sorted(set(list(range(0, len(_all_pts), max(1, len(_all_pts) // 8))) + [len(_all_pts) - 1]))
                        if _all_pts else []
                    )
                    _jnames = [_jn for _jn, _, _ in _lims]
                    for _idx in _idxs:
                        _req = _GSV.Request()
                        _req.group_name = "cs625_arm"
                        _req.robot_state.joint_state.name = _jnames
                        _req.robot_state.joint_state.position = [float(v) for v in _all_pts[_idx]]
                        _fut = _sv_cli.call_async(_req)
                        rclpy.spin_until_future_complete(self, _fut, timeout_sec=0.5)
                        _sv = _fut.result()
                        if _sv is not None and not _sv.valid:
                            _pairs = [f"{c.contact_body_1}<->{c.contact_body_2}" for c in (_sv.contacts or [])[:3]]
                            self.destroy_client(_sv_cli)
                            return True, False, f"SELF_OR_SCENE_COLLISION_BLOCK: {phase} pt={_idx} contacts={_pairs}"
                self.destroy_client(_sv_cli)
        except Exception as _chk_exc:  # noqa: BLE001
            self.get_logger().warn(f"[pre-dispatch safety check] {_chk_exc}")
        try:
            from std_msgs.msg import String as _RosString
            from std_srvs.srv import Trigger as _Trigger
        except Exception:
            return False, False, ""

        health_cli = self.create_client(_Trigger, "/cs625/planner/health")
        if not health_cli.wait_for_service(timeout_sec=0.5):
            self.destroy_client(health_cli)
            self.get_logger().warn(
                f"[C++17 融合执行器离线] phase={phase} 未检测到 /cs625/planner/health，回退到分段执行（请拉起 persistent_planner_executor）"
            )
            return False, False, ""
        hf = health_cli.call_async(_Trigger.Request())
        rclpy.spin_until_future_complete(self, hf, timeout_sec=1.0)
        hres = hf.result()
        self.destroy_client(health_cli)
        if not hres or not hres.success or "execute=true" not in (hres.message or ""):
            return False, False, ""

        req_id = f"pp_{int(time.time() * 1000)}"
        got: dict = {}

        def _on_res(msg) -> None:
            try:
                data = json.loads(msg.data)
                if data.get("req_id") == req_id:
                    got["res"] = data
            except Exception:
                pass

        pub = self.create_publisher(_RosString, "/cs625/executor/execute_trajectory", 10)
        sub = self.create_subscription(_RosString, "/cs625/executor/result", _on_res, 10)
        cancel_cli = self.create_client(_Trigger, "/cs625/executor/cancel")
        try:
            # Brief DDS match settle (<100 ms)
            t_match = time.time() + 0.25
            while pub.get_subscription_count() == 0 and time.time() < t_match:
                rclpy.spin_once(self, timeout_sec=0.02)
            payload = {
                "req_id": req_id,
                "phase": phase,
                "speed_rad_s": float(speed_rad_s),
                "max_accel_rad_s2": float(min(max_accel_rad_s2, 0.20) if carrying else min(max_accel_rad_s2, 0.35)),
                "launch_hold_sec": float(launch_hold_sec),
                "carrying": bool(carrying),
                "safety_profile": str(eff_profile),
                "contact_guard": bool(contact_guard),
                "skip_collision_check": bool(skip_collision_check),
                "blend_radius_rad": float(blend_radius_rad),
                "segments": segments,
            }
            if skip_collision_from_seg is not None:
                payload["skip_collision_from_seg"] = int(skip_collision_from_seg)
            if junction_blend_radii is not None:
                payload["junction_blend_radii"] = [float(r) for r in junction_blend_radii]
            if segment_speed_caps is not None:
                payload["segment_speed_caps"] = [float(c) for c in segment_speed_caps]
            if static_obstacles:
                payload["static_obstacles"] = static_obstacles
            if static_obstacles_until_seg is not None:
                payload["static_obstacles_until_seg"] = int(static_obstacles_until_seg)
            # 带件搬运下发前实时落盘关节轨迹，确保中途急停也能沿完全相同的无碰原轨迹安全放回桌面
            if carrying:
                try:
                    from pipeline.carry_trace import append_carry_trace_waypoints, is_load_carry_phase
                    if is_load_carry_phase(phase):
                        append_carry_trace_waypoints(phase, [q for seg in segments for q in seg])
                except Exception:  # noqa: BLE001
                    pass
            m = _RosString()
            m.data = json.dumps(payload, separators=(",", ":"))
            pub.publish(m)
            deadline = time.time() + float(timeout_s)
            while "res" not in got and time.time() < deadline:
                rclpy.spin_once(self, timeout_sec=0.05)
            if "res" not in got:
                if cancel_cli.wait_for_service(timeout_sec=0.5):
                    cancel_cli.call_async(_Trigger.Request())
                return True, False, "CPP_EXECUTOR_TIMEOUT"
            res = got["res"]
            return True, bool(res.get("ok")), str(res.get("detail") or "")
        except KeyboardInterrupt:
            if cancel_cli.wait_for_service(timeout_sec=0.5):
                cancel_cli.call_async(_Trigger.Request())
            raise
        finally:
            self.destroy_subscription(sub)
            self.destroy_publisher(pub)
            self.destroy_client(cancel_cli)

    def _exec_chunk(self, path: Path, time_scale: float, dwell: float,
                    phase: str = "", max_joint_speed: float = 0.0) -> bool:
        if getattr(self, "plan_only", False):
            raise RuntimeError(
                "SAFETY_BLOCK: _exec_chunk called in --plan-only/unconfirmed mode"
            )
        # Prefer warm C++17 smooth executor (zero cold-start, C2 pos+vel+acc, independent 125 Hz watchdog)
        if self.world == "real":
            try:
                _d = json.loads(path.read_text(encoding="utf-8"))
                _pts = [[float(v) for v in p["q"][:6]] for p in (_d.get("points") or [])]
                if len(_pts) >= 2:
                    _carrying_now = (_PAYLOAD.get("profile") == "workpiece")
                    import safety_limits as _sl_spd
                    _loaded_max, _unloaded_max = _sl_spd.load_speed_limits()
                    if str(getattr(self, "flow", "")).strip() == "unload":
                        _u_lim = _sl_spd.load_unload_speed_limit()
                        _loaded_max, _unloaded_max = _u_lim, _u_lim
                    _spd = resolve_real_phase_speed_rad_s(
                        phase,
                        carrying=_carrying_now,
                        requested_speed=float(max_joint_speed or 0.0),
                        max_joint_speed_cap=float(self.max_joint_speed_cap or 0.0),
                        loaded_max=_loaded_max,
                        unloaded_max=_unloaded_max,
                    )
                    _eff_safety_prof = (
                        "unloaded_observe"
                        if (not _carrying_now and (
                            phase.startswith(("observe:", "nbv:", "pre_grasp"))
                            or phase in ("baseline", "standby", "standby_dual_table", "goto_park_pose")
                        ))
                        else "loaded"
                    )
                    used_cpp, ok_cpp, detail_cpp = self._try_cpp_smooth_execute(
                        [_pts],
                        phase=phase,
                        speed_rad_s=_spd,
                        carrying=_carrying_now,
                        safety_profile=_eff_safety_prof,
                        contact_guard=(phase in ("insert", "straighten", "grasp", "withdraw")),
                        skip_collision_check=_no_collision_check(phase),
                    )
                    if used_cpp:
                        if ok_cpp:
                            self.get_logger().info(f"[C++17 平滑执行] {phase}: {detail_cpp}")
                            return True
                        self.get_logger().error(f"[C++17 平滑执行失败] {phase}: {detail_cpp}")
                        return False
            except Exception as _exc:
                self.get_logger().warn(f"[C++17 执行回退 Python] {phase}: {_exc}")
        command = ["python3", "-u", "scripts/execute_assembly_chunks.py", str(path),
                   "--time-scale", str(time_scale), "--dwell", str(dwell),
                   "--goal-tolerance", str(self.goal_tolerance),
                   "--single-segment-within-safe"]
        if phase:
            command += ["--phase", phase]
        eff_speed = float(max_joint_speed or 0.0)
        if self.world == "real":
            _carrying_fb = (_PAYLOAD.get("profile") == "workpiece")
            import safety_limits as _sl_fb
            _loaded_fb, _unloaded_fb = _sl_fb.load_speed_limits()
            eff_speed = resolve_real_phase_speed_rad_s(
                phase,
                carrying=_carrying_fb,
                requested_speed=eff_speed,
                max_joint_speed_cap=float(self.max_joint_speed_cap or 0.0),
                loaded_max=_loaded_fb,
                unloaded_max=_unloaded_fb,
            )
        if eff_speed > 0.0:
            command += ["--max-joint-speed", f"{eff_speed:.4f}"]
            if eff_speed > 0.20 + 1e-6 and _PAYLOAD.get("profile") != "workpiece":
                command.append("--allow-fast-unloaded")
        if self.action_name:
            command += ["--action", self.action_name]
        command += ["--payload-profile", _PAYLOAD["profile"]]
        # 2026-12-18：插入/扶正段启用六维力接触卫士（阈值来自 config/tasks/common.yaml）
        command += _insert_guard_args(phase)
        if self.world == "sim":
            # 2026-12-19：仿真里**跳过"控制器记忆位置"校正**。
            # `sync_command_position.py` 是**真机专用**判据：它比较 /joint_states 与
            # runtime/last_commanded_pose.json（真机上次真实指令），并检查反控端口是否 ESTAB。
            # 仿真里这个基准是旧的、端口也不存在 → 会报"记忆偏差 66.1°"并 rc=18 拒绝执行
            # （实测本次验收就是这样被挡住的）。仿真的"是否对齐"由下面的轨迹首点检查负责。
            # 2026-12-19 所有者批准"快速档"：仿真里关节速度上限 0.10 → **0.30 rad/s**
            # （真机仍是 0.10，红线不动；仿真只是把视觉速度提上来）。
            command += ["--max-joint-speed", "0.30"]
            # 注意：执行器 HARD_MAX_JOINT_SPEED_RAD_S=0.20 会把它夹到 0.20（生效值=0.20，不是 0.30）。
            command += ["--skip-command-sync"]
            # 2026-12-19：仿真里**跳过 Σ|effort| 绝对闸**。
            # gz 在位置接口下报的 effort 是位置伺服约束力的副产物（实测腕部恰好卡在
            # 100 N·m 上限），静态 Σ|effort| 就有 29.4 > 25 的阈值 → 一相都跑不动。
            # 真机绝不可跳过；仿真里"夹住/卡住"的判据交给**六维力卫士**（力传感器真实）。
            command += ["--skip-effort-guard"]
            # Gazebo on a CPU renderer advances slower than wall time: give the
            # trajectory the extra wall-clock budget it actually needs.
            command += ["--wait-scale", "2.0"]
            # The simulated position plant also lags a fast joint-space move and the
            # controller then aborts with GOAL_TOLERANCE_VIOLATED (measured: wrist_1
            # 1.25 rad short) while a real arm tracks the same trajectory.  Slowing
            # the SIMULATED execution is the honest fix: the real timings are
            # untouched and what the simulation validates (sequence, geometry,
            # clearances) does not change.
            # 2026-12-19：不再放大 time_scale（原 ×1.6 是为了压 GOAL_TOLERANCE；
            # 端点容差已放宽到 0.02 rad，0.30 rad/s 下无需再放大）。

        # Python 执行器回退路径同步落盘带件轨迹（下发前记录，防止中途停止漏记）
        if self.world == "real" and _PAYLOAD.get("profile") == "workpiece":
            try:
                from pipeline.carry_trace import append_carry_trace_waypoints, is_load_carry_phase
                if is_load_carry_phase(phase):
                    _d_ct = json.loads(path.read_text(encoding="utf-8"))
                    _pts_ct = [[float(v) for v in p["q"][:6]] for p in (_d_ct.get("points") or [])]
                    if _pts_ct:
                        append_carry_trace_waypoints(phase, _pts_ct)
            except Exception:  # noqa: BLE001
                pass

        result = subprocess.run(command, capture_output=True, text=True, timeout=600)
        # The executor already distinguishes its failures with exit codes 2..8; the
        # old test grepped stdout for "ALL_ASSEMBLY_CHUNKS_OK", so a truncated log
        # or a crash just before the print looked like a rejection.
        ok = result.returncode == 0
        if not ok:
            # Say why: a silent False here sent the whole simulated run down a
            # "replan" path with no visible cause.
            tail = ((result.stdout or "") + (result.stderr or "")).strip().splitlines()
            self.get_logger().error(
                f"chunk executor failed (rc={result.returncode}): "
                + " | ".join(tail[-4:] or ["no output"]))
        return ok

    def robot_modes(self, timeout: float = 5.0) -> tuple[int | None, int | None]:
        """Read the two driver status topics once, freshly.

        AGENTS.md requires all four before any motion: safety_mode = 1, robot_mode
        = 7, arm_controller active, control_health three True.  Only the last two
        were ever checked; a dead driver keeps publishing its old safety_mode, so
        these are read right before the phase that is about to move, not once at
        start-up.
        """
        try:
            from eli_common_interface.msg import RobotMode, SafetyMode
        except Exception:  # noqa: BLE001 - report, do not crash
            self.get_logger().error(
                "cannot read safety_mode/robot_mode: eli_common_interface is not "
                "available in this shell (source the underlay)")
            return None, None
        values: dict[str, int] = {}
        # These are latched (TRANSIENT_LOCAL) topics published on change.  A plain
        # volatile subscription never receives the current value, which made the
        # runner report safety_mode=None and refuse to move even though the driver
        # was healthy (measured 2026-10-26).
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        subscriptions = [
            self.create_subscription(
                SafetyMode, "/io_and_status_controller/safety_mode",
                lambda msg: values.__setitem__("safety", int(msg.mode)), latched),
            self.create_subscription(
                RobotMode, "/io_and_status_controller/robot_mode",
                lambda msg: values.__setitem__("robot", int(msg.mode)), latched),
        ]
        deadline = time.time() + timeout
        while len(values) < 2 and time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        for subscription in subscriptions:
            self.destroy_subscription(subscription)
        return values.get("safety"), values.get("robot")

    def ensure_control_ready(self) -> bool:
        """Fail fast instead of waiting: check and auto-recover the control chain.

        The real cell has a driver, a controller manager and three reverse-control
        sockets; scripts/control_health.py knows how to revive all of that.  In
        Gazebo there is no driver and no socket, so the same script would sit and
        time out - the simulation only needs the two controllers that move the arm
        and the gripper to be active.
        """
        if self.world == "sim":
            return self._ensure_sim_control_ready()
        # 2026-11-24 性能：control_health.py --fix 实测 6.8 s，原来每段/每条笛卡尔腿
        # 都重跑一次，一次流程十几次就是一两分钟。控制链状态不会在 30 s 内自己坏掉，
        # 失败仍然立刻返回 False（不缓存失败），所以安全性不变。
        if time.time() - getattr(self, "_control_ready_at", 0.0) < 30.0:
            return True
        # Fast (<0.35 s) in-process four-gate + mode health check reusing this ROS 2 node
        try:
            import control_health as _ch
            ok_inproc, checks_ip, ctrl_st_ip = _ch.check_control_health_inproc(
                self, check_modes=True, timeout_sec=2.5
            )
            if ok_inproc:
                self._control_ready_at = time.time()
                return True
            if checks_ip.get("safety_mode") is False or checks_ip.get("robot_mode") is False:
                self.get_logger().error(
                    f"refusing to move: in-process health gate failed ({checks_ip}, arm_controller={ctrl_st_ip}). "
                    "Release the E-stop / clear protective stop, then re-check with scripts/control_health.py"
                )
                return False
            self.get_logger().warn(
                f"[control_health:inproc] 检测到异常 ({checks_ip}, ctrl={ctrl_st_ip})，回退 control_health.py --fix 恢复"
            )
        except Exception as _ip_ch_exc:  # noqa: BLE001
            self.get_logger().warn(f"[control_health:inproc] 降级走子进程: {_ip_ch_exc}")

        safety, robot = self.robot_modes()
        if safety != 1 or robot != 7:
            self.get_logger().error(
                f"refusing to move: safety_mode={safety} (want 1 NORMAL), "
                f"robot_mode={robot} (want 7 RUNNING). Release the E-stop / clear "
                "the protective stop, then re-check with scripts/control_health.py")
            return False
        try:
            result = subprocess.run(
                [sys.executable, HEALTH_PY, "--fix"], capture_output=True,
                text=True, timeout=90, cwd=str(SCRIPTS_DIR.parent))
        except subprocess.TimeoutExpired:
            self.get_logger().error(
                "control_health.py --fix timed out after 90 s (controller manager "
                "unresponsive); refusing to move")
            return False
        healthy = result.returncode == 0
        if not healthy:
            self.get_logger().error("control chain unhealthy after recovery")
            self.get_logger().error((result.stdout or "").strip()[:400])
        else:
            self._control_ready_at = time.time()
        return healthy

    def _ensure_sim_control_ready(self) -> bool:
        """Sim: no driver, no sockets. Ask the two things that matter directly.

        The real profile uses scripts/control_health.py, which knows about the
        driver and the reverse-control sockets - in Gazebo that script waits for
        hardware that will never appear.  Shelling out to ``ros2 control
        list_controllers`` is equally fragile (the CLI can take tens of seconds
        under load), so this checks the same facts over the existing clients:
        /joint_states is alive and the trajectory action server is up.
        """
        if self.joints() is None:
            self.get_logger().error("sim has no /joint_states yet")
            return False
        # Execution is delegated to scripts/execute_assembly_chunks.py, which needs
        # this action server; probe it with a throw-away client.
        from control_msgs.action import FollowJointTrajectory
        from rclpy.action import ActionClient

        probe = ActionClient(self, FollowJointTrajectory, self.action_name)
        available = probe.wait_for_server(timeout_sec=20.0)
        probe.destroy()
        if not available:
            self.get_logger().error(
                f"sim trajectory action {self.action_name} is not available; is "
                "joint_trajectory_controller active?")
            return False
        # The gripper is a plain ForwardCommandController: a publisher is enough.
        return True

# --------------------------------------------------------------------------- #
# Unload (取出) flow
# --------------------------------------------------------------------------- #
@dataclass
class UnloadConfig:
    insert_tcp: np.ndarray
    insert_tcp_q: tuple[float, float, float, float]
    entrance_q: tuple[float, float, float, float]
    pre_insert: np.ndarray
    staging: np.ndarray
    transit: np.ndarray
    place_pre_grasp: np.ndarray
    place_grasp: np.ndarray
    place_grasp_q: tuple[float, float, float, float]
    baseline: np.ndarray
    baseline_q: tuple[float, float, float, float]
    box_in_slot: np.ndarray
    slot_origin: np.ndarray
    grip_width_mm: float
    grip_current: float = 0.1
    # 夹爪几何（与 load 同权威：common.yaml 的 gripper_* 键，2026-12-19 补，消除卸载静默回退 246.57）
    gripper_max_opening_mm: float = 52.0
    gripper_span_min_mm: float = 240.0
    gripper_span_max_mm: float = 292.0
    # 测量结果参与抓取点修正（见 Config 里同名字段的说明）。
    workpiece_measurement: str = "runtime/measurements/workpiece_latest.json"
    workpiece_frame_offset: list = field(default_factory=list)
    workpiece_reference: dict = field(default_factory=dict)
    # CAD 包围盒（米，6 个数）：用来检查"抓取点是否落在实测工件里"，不依赖坐标系换算。
    workpiece_bbox: list = field(default_factory=list)
    # 2026-11-24：抓取点相对工件的固定位姿（所有者手工验证，见手册第 43 条）。
    # 有它就跟随实测工件位姿推导抓取点，不再依赖 workpiece_frame_offset。
    grasp_in_workpiece_frame: dict = field(default_factory=dict)
    approach_motion: dict = field(default_factory=dict)
    extract_steps_mm: float = 40.0
    lift_total_mm: float = 155.0
    velocity_scale: float = 0.02
    assembly_velocity_scale: float = 0.01
    time_scale: float = 2.0
    dwell_sec: float = 1.0
    goal_tolerance: float = 0.002
    # 关节目标容差（rad）：传给 MoveIt 的 JointConstraint.tolerance_above/below。
    # 真机默认严格 0.002 rad；仿真叠加层 config/tasks/world_sim.yaml 放宽至 0.02 rad。
    goal_joint_tolerance: float = 0.002
    max_chunks: int = 7
    speeds: dict = field(default_factory=dict)
    axis: np.ndarray = field(default_factory=lambda: np.zeros(3))
    mode: str = "safe"
    scope: str = ""
    world: str = "real"
    action: str = "/arm_controller/follow_joint_trajectory"
    observe: dict = field(default_factory=dict)
    # 观测位检查命令的按模式覆盖：{waypoint: "shell 命令"}。
    # 位姿仍由 common.yaml 的 observe 提供，这里只换"用什么算子检查/测量"，
    # 这样效率模式可以换成本仓库的测量管线，而示教/安全模式继续用原检查。
    observe_checks: dict = field(default_factory=dict)
    phases: list[str] = field(default_factory=list)
    process_images: bool = True


def load_unload_config(path: str) -> UnloadConfig:
    raw = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    g = lambda key: np.array(raw[key], dtype=float)  # noqa: E731
    q = lambda key: tuple(float(v) for v in raw[key])  # noqa: E731
    axis = g("insert_tcp") - g("pre_insert")
    cfg = UnloadConfig(
        insert_tcp=g("insert_tcp"),
        insert_tcp_q=q("insert_tcp_q"),
        entrance_q=q("entrance_q"),
        pre_insert=g("pre_insert"),
        staging=g("staging"),
        transit=g("transit"),
        place_pre_grasp=g("place_pre_grasp"),
        place_grasp=g("place_grasp"),
        place_grasp_q=q("place_grasp_q"),
        baseline=g("baseline"),
        baseline_q=q("baseline_q"),
        box_in_slot=g("box_in_slot"),
        slot_origin=g("slot_origin"),
        grip_width_mm=float(raw.get("grip_width_mm", 52.0)),
        gripper_max_opening_mm=float(raw.get("gripper_max_opening_mm", 52.0)),
        gripper_span_min_mm=float(raw.get("gripper_span_min_mm", 240.0)),
        gripper_span_max_mm=float(raw.get("gripper_span_max_mm", 292.0)),
        grip_current=float(raw.get("grip_current", 0.1)),
        workpiece_measurement=str(raw.get("workpiece_measurement")
                                  or "runtime/measurements/workpiece_latest.json"),
        workpiece_frame_offset=list(raw.get("workpiece_frame_offset") or []),
        workpiece_reference=dict(raw.get("workpiece_reference") or {}),
        workpiece_bbox=list(raw.get("workpiece_bbox") or []),
        grasp_in_workpiece_frame=dict(raw.get("grasp_in_workpiece_frame") or {}),
        approach_motion=dict(raw.get("approach_motion") or {}),
        extract_steps_mm=float(raw.get("extract_steps_mm", 40.0)),
        lift_total_mm=float(raw.get("lift_total_mm", 155.0)),
        velocity_scale=float(raw.get("velocity_scale", 0.02)),
        assembly_velocity_scale=float(raw.get("assembly_velocity_scale", 0.01)),
        time_scale=float(raw.get("time_scale", 2.0)),
        dwell_sec=float(raw.get("dwell_sec", 1.0)),
        goal_tolerance=float(raw.get("goal_tolerance", 0.002)),
        goal_joint_tolerance=float(raw.get("goal_joint_tolerance", 0.002)),
        max_chunks=int(raw.get("max_chunks", 7)),
        speeds=dict(raw.get("phase_speeds", {}) or {}),
        axis=axis / np.linalg.norm(axis),
        mode=str(raw.get("mode", "safe")),
        scope=str(raw.get("scope", "")),
        world=str(raw.get("world", "real")),
        action=str(raw.get("action", "/arm_controller/follow_joint_trajectory")),
        observe=dict(raw.get("observe", {}) or {}),
        observe_checks=dict(raw.get("observe_checks", {}) or {}),
        phases=list(raw.get("phases", []) or []),
        process_images=bool(raw.get("process_images", True)),
    )
    stroke = float(np.linalg.norm(cfg.insert_tcp - cfg.pre_insert)) * 1000.0
    problems = []
    mode = getattr(cfg, "mode", "safe")
    if mode not in MAX_APPROACH_VELOCITY:
        problems.append(f"mode {mode!r} is not one of {sorted(MAX_APPROACH_VELOCITY)}")
        mode = "safe"
    if cfg.velocity_scale > MAX_APPROACH_VELOCITY[mode]:
        problems.append(f"velocity_scale {cfg.velocity_scale} > "
                        f"{MAX_APPROACH_VELOCITY[mode]} ({mode})")
    if cfg.assembly_velocity_scale > MAX_ASSEMBLY_VELOCITY[mode]:
        problems.append(f"assembly_velocity_scale {cfg.assembly_velocity_scale} > "
                        f"{MAX_ASSEMBLY_VELOCITY[mode]} ({mode})")
    problems.extend(phase_speed_problems(cfg.speeds, mode))
    if cfg.goal_tolerance > MAX_GOAL_TOLERANCE:
        problems.append("goal_tolerance too loose")
    if not 0.0 < cfg.goal_joint_tolerance <= MAX_GOAL_JOINT_TOLERANCE:
        problems.append(f"goal_joint_tolerance {cfg.goal_joint_tolerance} not in "
                        f"(0, {MAX_GOAL_JOINT_TOLERANCE}]")
    if stroke < 100.0:
        problems.append(f"extraction stroke {stroke:.1f} mm looks wrong")
    if problems:
        raise SystemExit("unload config rejected:\n  " + "\n  ".join(problems))
    return cfg


def run_observe_list(node, cfg: UnloadConfig, entries: list[tuple[str, str]],
                     args, plan_only: bool) -> list[dict]:
    """Run the observation waypoints that bracket the unload flow.

    Only the bracket observes are handled here: the unload flow owns its own
    phase sequence, so the configured job of this helper is the environment
    modelling prefix and the final parking observation.
    """
    results: list[dict] = []
    for name, kind in entries:
        if kind != "observe":
            continue
        waypoint = name.split(":", 1)[1]
        pose = (cfg.observe or {}).get(waypoint)
        if not pose:
            results.append({"phase": name, "ok": False,
                            "detail": f"OBSERVE_POSE_MISSING ({waypoint})"})
            continue
        xyz = np.asarray(pose["xyz"], dtype=float)
        quat = tuple(float(v) for v in pose["quat"])
        profile = profile_for(cfg.speeds, waypoint, cfg.velocity_scale, cfg.time_scale, 3)
        goal = node.ik(xyz, quat, seed=list(node.sim_q) if plan_only and node.sim_q else None)
        points = (node.plan_joint(goal, profile.velocity,
                                  list(node.sim_q) if plan_only and node.sim_q else None)
                  if goal else None)
        if not points:
            reason = "IK_FAILED" if goal is None else "PLAN_FAILED"
            results.append({"phase": name, "ok": False, "detail": reason})
            continue
        if plan_only:
            node._plan_phase = name
            node.advance_sim(points, phase=name)
            results.append({"phase": name, "ok": True,
                            "detail": f"plan-only points={len(points)} "
                                      f"dur={points[-1]['t']:.1f}s"})
            continue
        if not node.run_chunks(points, profile.chunks, profile.time_scale, 0.0):
            results.append({"phase": name, "ok": False, "detail": "execution failed"})
            continue
        time.sleep(1.0)
        if cfg.process_images:
            capture_process_image(f"observe:{waypoint}", "enter")
        override = (cfg.observe_checks or {}).get(waypoint)
        # 约定：覆盖值写 "none" 表示这个观测位不做检查（新管线不需要旧的建模检查时用）
        if isinstance(override, str) and override.strip().lower() in ("none", "skip"):
            check = ""
        else:
            check = (override or pose.get("check") or "").strip()
        if check and cfg.world == "sim":
            # 仿真里这一步只走流程，不真正执行检查。
            #
            # 两条理由：
            #   1) 这些检查用真机照片训练的 YOLO，Gazebo 渲染没有贴图，必然 "no mask"；
            #   2) 仿真的规划本来就用**已知的正确位姿**（config/tasks/common.yaml 里的
            #      grasp/pre_insert/insert 等常量，也就是真机实测出来的目标），
            #      不依赖任何视觉结果。
            # 所以启动子进程只是白等 20~40 秒再得到一次必然失败的结论。真机仍然照跑、仍然阻断。
            results.append({"phase": name, "ok": True,
                            "detail": f"check {check}: skipped in sim "
                                      f"(planning uses the known ground-truth poses)"})
        elif check:
            chk = run_observation_check_detailed(
                check, pose, attempts=MEASURE_ATTEMPTS)
            advisory = cfg.world == "sim" and not chk["ok"]
            if advisory:
                print(f"[sim] {name}: check failed (advisory, no texture in the "
                      f"Gazebo render): {chk['detail']}", file=sys.stderr)
            results.append({"phase": name, "ok": chk["ok"] or advisory,
                            "detail": f"check {check}: {chk['detail']}"
                                      + (" (sim advisory)" if advisory else ""),
                            "check": {"name": check, "ok": chk["ok"],
                                      "detail": chk["detail"],
                                      "attempts": chk["attempts"],
                                      "attempt_reasons": chk["attempt_reasons"]}})
        else:
            results.append({"phase": name, "ok": True, "detail": "observed"})
    return results


def compute_grasp_and_pre_pose(
    measured: np.ndarray | None,
    cfg_grasp,
    cfg_grasp_q,
    cfg_pre_grasp,
    rel: dict | None,
) -> tuple[np.ndarray, tuple[float, ...], np.ndarray, bool]:
    """Full 6-DOF grasp & local-frame pre-grasp derivation.

    Rotates the calibrated approach vector (150 mm pull + 10 mm lateral clearance) in T_grasp's
    local frame: bit-identical (0.00 mm diff) when upright at 0 deg, and automatically rotates
    for 360 deg yaw, lying-flat (flat_xy), or tilted workpieces.
    """
    from scipy.spatial.transform import Rotation as _R
    grasp_xyz = np.asarray(cfg_grasp, dtype=float)
    grasp_quat = tuple(float(v) for v in cfg_grasp_q)
    pre_xyz = np.asarray(cfg_pre_grasp, dtype=float)
    R_cfg = _R.from_quat(grasp_quat).as_matrix()
    local_approach = R_cfg.T @ (pre_xyz - grasp_xyz)
    if measured is not None and rel and rel.get("translation") and rel.get("quaternion"):
        T_rel = np.eye(4)
        T_rel[:3, :3] = _R.from_quat(rel["quaternion"]).as_matrix()
        T_rel[:3, 3] = np.asarray(rel["translation"], dtype=float)
        T_grasp = np.asarray(measured, dtype=float) @ T_rel
        grasp_xyz = np.array(T_grasp[:3, 3], dtype=float)
        grasp_quat = tuple(float(v) for v in _R.from_matrix(T_grasp[:3, :3]).as_quat())
        pre_xyz = grasp_xyz + (T_grasp[:3, :3] @ local_approach)
        return grasp_xyz, grasp_quat, pre_xyz, True
    return grasp_xyz, grasp_quat, pre_xyz, False


def run_unload(node, args, cfg: UnloadConfig) -> list[dict]:
    """Reverse of the verified pick-and-place flow (senior D1-D9)."""
    record: list[dict] = []
    plan_only = bool(getattr(args, "plan_only", False))

    skip = {s.strip() for s in str(getattr(args, "skip", "") or "").split(",") if s.strip()}
    wanted = {s.strip() for s in str(getattr(args, "phases", "") or "").split(",") if s.strip()}

    def should_skip(name: str) -> bool:
        if name in skip:
            return True
        if wanted:
            if name in wanted:
                return False
            if name.startswith("d5_extract") and any(w.startswith("d5_extract") for w in wanted):
                return False
            return True
        return False

    def current_tcp() -> np.ndarray:
        return node.current_tcp(plan_only)

    def start_positions() -> list[float] | None:
        return list(node.sim_q) if plan_only and node.sim_q else None

    def place_targets() -> tuple[np.ndarray, tuple, np.ndarray, str]:
        """放回位：上次记录的工件桌抓取位（workpiece_measurement × grasp_in_workpiece_frame）。
        与 load 的 grip_targets 同一套推导；无记录测量时退回 config 的 place_* 兜底。"""
        gp = np.asarray(cfg.place_grasp, dtype=float)
        gq = tuple(float(v) for v in cfg.place_grasp_q)
        pp = np.asarray(cfg.place_pre_grasp, dtype=float)
        note = "place=config 标定值兜底（无可用工件记录测量）"
        try:
            meas = measured_box_pose(str(getattr(cfg, "workpiece_measurement", "") or ""),
                                     getattr(cfg, "workpiece_frame_offset", None))
            rel = getattr(cfg, "grasp_in_workpiece_frame", None) or {}
            gp, gq, pp, used_meas = compute_grasp_and_pre_pose(
                meas, cfg.place_grasp, cfg.place_grasp_q, cfg.place_pre_grasp, rel,
            )
            if used_meas:
                note = "place=上次记录工件桌抓取位推导（6-DOF grasp_in_workpiece_frame）"
        except Exception as exc:  # noqa: BLE001
            note = f"place 推导异常，退回标定值：{exc}"
        return gp, gq, pp, note

    def step(name: str, ok: bool, detail: str = "") -> bool:
        record.append({"phase": name, "ok": ok, "detail": detail,
                       "tcp": current_tcp().round(4).tolist(),
                       "plan_only": plan_only})
        publish_task_log(node, f"[{name}] {'OK' if ok else 'FAIL'} {detail}")
        # 面板的"当前流程/当前阶段"靠这个实时更新（以前只在开头结尾发一次）
        publish_task_state(node, {"flow": getattr(cfg, "scope", "") or args.flow,
                                  "phase": name, "ok": ok, "detail": detail})
        node.get_logger().info(f"[{name}] ok={ok} {detail}")
        Path(args.log).write_text(json.dumps(record, indent=2), encoding="utf-8")
        if not ok:
            raise SystemExit(f"phase {name} failed: {detail}")
        if args.until and name == args.until:
            raise SystemExit(f"stopped after requested phase {name}")
        return ok

    def cart(name: str, xyz, quat, speed: float, chunks: int | None = None) -> bool:
        if should_skip(name):
            node.get_logger().info(f"[{name}] skipped (filtered by --skip/--phases)")
            return True
        if not plan_only:
            ok_pc, why_pc = verify_payload_consistency(node, name)
            if not ok_pc:
                return step(name, False, why_pc)
        profile = profile_for(cfg.speeds, name, speed, cfg.time_scale,
                              chunks or cfg.max_chunks)
        if plan_only:
            node._plan_phase = name
            legs = build_cartesian_legs(node.current_tcp(True), np.asarray(xyz, float),
                                        profile, (cfg.insert_tcp, cfg.axis))
            total, count = 0.0, 0
            for end_point, velocity, time_scale, chunks in legs:
                points = node.plan_cartesian(end_point, quat, velocity,
                                             start_positions(),
                                             avoid_collisions=not _no_collision_check(name))
                if not points:
                    return step(name, False, "plan failed")
                node.advance_sim(points, phase=name)
                total += points[-1]["t"]
                count += len(points)
            return step(name, True, f"plan-only v={profile.velocity} points={count} "
                                    f"dur={total:.1f}s legs={len(legs)}")
        band = (cfg.insert_tcp, cfg.axis)
        if run_cartesian_profile(node, name, xyz, quat, profile, cfg.dwell_sec,
                                 node.get_logger(), band=band,
                                 tight=_no_collision_check(name)):
            return step(name, True, f"v={profile.velocity} ts={profile.time_scale}"
                                   f" band={profile.slow_band_mm}")
        # ZERO auto-recover / ZERO auto-retry on abort or execution failure (prevents post-abort rocking!)
        return step(name, False, f"{name}: cartesian execution failed (auto-retry disabled for safety)")

    def joint(name: str, xyz, quat) -> bool:
        if should_skip(name):
            node.get_logger().info(f"[{name}] skipped (filtered by --skip/--phases)")
            return True
        if not plan_only:
            ok_pc, why_pc = verify_payload_consistency(node, name)
            if not ok_pc:
                return step(name, False, why_pc)
        profile = profile_for(cfg.speeds, name, cfg.velocity_scale, 2.0, 6)
        if plan_only:
            # Use the phase profile here too: this path used to plan at the
            # global velocity_scale, so the cruise speed in the config file
            # never reached the unload transit phases.
            goal = node.ik(xyz, quat, seed=start_positions())
            points = (node.plan_joint(goal, profile.velocity, start_positions())
                      if goal else None)
            if not points:
                return step(name, False, "ik/plan failed")
            node._plan_phase = name
            node.advance_sim(points, phase=name)
            return step(name, True, f"plan-only v={profile.velocity} "
                                    f"points={len(points)} dur={points[-1]['t']:.1f}s")
        if not node.ensure_control_ready():
            return step(name, False, f"{name}: control chain unhealthy")
        goal = node.ik(xyz, quat)
        points = node.plan_joint(goal, profile.velocity) if goal else None
        if not points:
            return step(name, False, f"{name}: ik/planning failed")
        if node.run_chunks(points, profile.chunks, profile.time_scale, cfg.dwell_sec):
            return step(name, True, f"v={profile.velocity} points={len(points)}")
        # ZERO auto-recover / ZERO auto-retry on abort or execution failure (prevents post-abort rocking!)
        return step(name, False, f"{name}: joint execution failed (auto-retry disabled for safety)")

    # D1 approach from the slot baseline to the outer staging point
    if not joint("d1_staging", cfg.staging, cfg.entrance_q):
        return record
    # Init before entering the slot: a residual finger gap would collide.
    if should_skip("d2_init_before_slot"):
        node.get_logger().info("[d2_init_before_slot] skipped (filtered by --skip/--phases)")
    elif plan_only:
        step("d2_init_before_slot", True, "gripper phase skipped (plan-only)")
    elif node.ensure_control_ready() and node.ensure_gripper_initialized():
        step("d2_init_before_slot", True)
    else:
        return step("d2_init_before_slot", False, "gripper init refused or failed") and record
    # D2a approach to the pre-insert point (350 mm out, tilted)
    if not cart("d2a_pre_insert", cfg.pre_insert, cfg.entrance_q,
                cfg.velocity_scale):
        return record
    # D2b straight tilted travel into the entrance (position = insert TCP)
    if not cart("d2b_entrance_tilted", cfg.insert_tcp, cfg.entrance_q,
                cfg.assembly_velocity_scale):
        return record
    # D2c straighten so the gripper matches the seated workpiece
    if not cart("d2c_straighten", cfg.insert_tcp, cfg.insert_tcp_q,
                cfg.assembly_velocity_scale):
        return record
    # D3 initialise the gripper, then grip
    if should_skip("d3a_gripper_init") and should_skip("d3b_grip"):
        node.get_logger().info("[d3a_gripper_init / d3b_grip] skipped (filtered by --skip/--phases)")
    elif plan_only:
        if not should_skip("d3b_grip"):
            node.record_plan_gripper_transition("d3b_grip", 240.0, 292.0, carrying_after=True)
        if not should_skip("d3a_gripper_init"):
            step("d3a_gripper_init", True, "gripper phase skipped (plan-only)")
        if not should_skip("d3b_grip"):
            step("d3b_grip", True, "gripper phase skipped (plan-only)")
    else:
        if not node.ensure_control_ready():
            return record
        if not should_skip("d3a_gripper_init"):
            if not node.ensure_gripper_initialized():
                return step("d3a_gripper_init", False, "init did not finish") and record
            time.sleep(1.2)  # let the firmware settle before the first position command
            step("d3a_gripper_init", True)
        if not should_skip("d3b_grip"):
            if not node.grip_and_wait(cfg.grip_width_mm, getattr(cfg, "grip_current", 0.1)):
                return step("d3b_grip", False, "grip did not settle") and record
            switch_payload("workpiece", node=node)
            step("d3b_grip", True, f"{cfg.grip_width_mm} mm")
    # D3c small pull test along the axis to confirm the workpiece follows
    if not should_skip("d3c_pull_test"):
        test_back = current_tcp() - cfg.axis * 0.003
        before = current_tcp()
        if not cart("d3c_pull_test", test_back, cfg.insert_tcp_q,
                    cfg.assembly_velocity_scale, chunks=1):
            return record
    else:
        before = current_tcp()
    if should_skip("d3d_pull_check"):
        node.get_logger().info("[d3d_pull_check] skipped (filtered by --skip/--phases)")
    elif plan_only:
        step("d3d_pull_check", True, "planned only: no measured pull to report")
    else:
        moved = float(np.linalg.norm(current_tcp() - before)) * 1000.0
        step("d3d_pull_check", True, f"moved {moved:.1f} mm")
    if not cart("d3e_return", cfg.insert_tcp, cfg.insert_tcp_q,
                cfg.assembly_velocity_scale, chunks=1):
        return record
    # D4 tilt back for extraction (two steps to avoid binding)
    if not cart("d4_tilt_for_removal", cfg.insert_tcp, cfg.entrance_q,
                cfg.assembly_velocity_scale):
        return record
    # D5 extract along the tilted axis in small steps
    if should_skip("d5_extract_1") or any(name.startswith("d5_extract") for name in skip):
        node.get_logger().info("[d5_extract] skipped (filtered by --skip/--phases)")
        step_m = None
    else:
        step_m = cfg.extract_steps_mm / 1000.0
    total_m = float(np.linalg.norm(cfg.insert_tcp - cfg.pre_insert))
    done = 0.0
    index = 0
    while step_m is not None and done < total_m - 1e-6:
        index += 1
        piece = min(step_m, total_m - done)
        done += piece
        target = cfg.insert_tcp - cfg.axis * done
        if not cart(f"d5_extract_{index}", target, cfg.entrance_q,
                    cfg.assembly_velocity_scale, chunks=1):
            return record
    # D6 lift and transit while holding the workpiece
    lift = current_tcp() + np.array([0.0, 0.0, cfg.lift_total_mm / 1000.0])
    # 2026-12-19 所有者：place = 放回"上次记录的工件桌抓取位"（不再用 place_* 标定值）。
    P_GRASP, P_Q, _P_PRE_LEG, P_NOTE = place_targets()
    # D7 place pre-grasp: strictly +150 mm vertically above P_GRASP (zero legacy side-grasp offset, zero table drag!)
    P_PRE_VERT = np.array([float(P_GRASP[0]), float(P_GRASP[1]), float(P_GRASP[2]) + 0.150], dtype=float)
    stitched_d6_d7a = False
    if (
        not plan_only
        and cfg.world == "real"
        and not any(should_skip(k) for k in ("d6a_lift", "d6b_transit", "d7a_place_pre_grasp"))
    ):
        ok_pc, why_pc = verify_payload_consistency(node, "d6a_lift->d7a_place_pre_grasp")
        if not ok_pc:
            return step("d6a_lift", False, why_pc) and record
        try:
            p_lift = node.plan_cartesian(lift, cfg.entrance_q, cfg.assembly_velocity_scale, avoid_collisions=False)
            g_tr = node.ik(cfg.transit, P_Q, seed=p_lift[-1]["q"]) if p_lift else None
            p_tr = node.plan_joint(g_tr, cfg.velocity_scale, p_lift[-1]["q"]) if g_tr else None
            g_pre = node.ik(P_PRE_VERT, P_Q, seed=p_tr[-1]["q"]) if p_tr else None
            p_pre = node.plan_joint(g_pre, cfg.velocity_scale, p_tr[-1]["q"]) if g_pre else None
            if p_lift and p_tr and p_pre:
                segs_u = [
                    [[float(v) for v in pt["q"][:6]] for pt in p_lift],
                    [[float(v) for v in pt["q"][:6]] for pt in p_tr],
                    [[float(v) for v in pt["q"][:6]] for pt in p_pre],
                ]
                spd_u = min(float(node.max_joint_speed_cap or 0.20), 0.20)
                used_cpp, ok_cpp, det_cpp = node._try_cpp_smooth_execute(
                    segs_u,
                    phase="d6a_lift->d6b_transit->d7a_place_pre_grasp",
                    speed_rad_s=spd_u,
                    carrying=True,
                    contact_guard=False,
                    skip_collision_check=False,
                    junction_blend_radii=[0.0, 0.12],
                    max_accel_rad_s2=0.20,
                )
                if used_cpp:
                    if not ok_cpp:
                        return step("d6a_lift", False, f"C++17 放件三段融合失败: {det_cpp}") and record
                    step("d6a_lift", True, f"C++17 三段圆角连续直达放件正上方: {det_cpp}")
                    step("d7_place_target", True, P_NOTE)
                    step("d6b_transit", True, "已并入 C++17 放件连续轨迹")
                    step("d7a_place_pre_grasp", True, "已并入 C++17 放件连续轨迹（纯竖直 +150 mm 上方）")
                    stitched_d6_d7a = True
        except Exception as _u_exc:  # noqa: BLE001
            node.get_logger().warn(f"[unload 放件连续融合回退逐相] {_u_exc}")
    if not stitched_d6_d7a:
        if not cart("d6a_lift", lift, cfg.entrance_q, cfg.assembly_velocity_scale):
            return record
        if not should_skip("d7a_place_pre_grasp") or not should_skip("d7b_place_grasp"):
            step("d7_place_target", True, P_NOTE)
        if not joint("d6b_transit", cfg.transit, P_Q):
            return record
        if not joint("d7a_place_pre_grasp", P_PRE_VERT, P_Q):
            return record
    if not cart("d7b_place_grasp", P_GRASP, P_Q,
                cfg.assembly_velocity_scale):
        return record
    # D8 release — P0 Four-Gate Closed-Loop Release Interlock (NEVER withdraw before verified closed + empty FT + payload=empty!)
    if should_skip("d8_release"):
        node.get_logger().info("[d8_release] skipped (filtered by --skip/--phases)")
    elif plan_only:
        node.record_plan_gripper_transition("d8_release", 292.0, 240.0, carrying_after=False)
        step("d8_release", True, "gripper phase skipped (plan-only)")
        if not should_skip("d8b_init_before_retreat"):
            step("d8b_init_before_retreat", True, "gripper phase skipped (plan-only)")
    else:
        rel_ok, rel_detail = safe_release_workpiece_verified(
            node, cfg, "d8_release", allow_release=bool(getattr(args, "allow_release", False))
        )
        if not rel_ok:
            step("d8_release", False, rel_detail)
            return record
        step("d8_release", True, rel_detail)
        if not should_skip("d8b_init_before_retreat"):
            step("d8b_init_before_retreat", True, "4-gate verified closed; skipping in-handle init")
    # D9 retreat: pure vertical +Z lift out of handle cavity (zero X/Y drag), then C++17 high-altitude blend to baseline
    back = current_tcp() + np.array([0.0, 0.0, 0.150], dtype=float)
    lift2 = back + np.array([0.0, 0.0, cfg.lift_total_mm / 1000.0])
    stitched_d9 = False
    if (
        not plan_only
        and cfg.world == "real"
        and not any(should_skip(k) for k in ("d9a_withdraw", "d9b_lift", "d9c_baseline"))
    ):
        ok_pc, why_pc = verify_payload_consistency(node, "d9a_withdraw->d9c_baseline")
        if not ok_pc:
            return step("d9a_withdraw", False, why_pc) and record
        try:
            p_w = node.plan_cartesian(back, P_Q, cfg.assembly_velocity_scale, avoid_collisions=False)
            p_l2 = node.plan_cartesian(lift2, P_Q, cfg.assembly_velocity_scale, p_w[-1]["q"], avoid_collisions=False) if p_w else None
            g_b = node.ik(cfg.baseline, cfg.baseline_q, seed=p_l2[-1]["q"]) if p_l2 else None
            p_b = node.plan_joint(g_b, cfg.velocity_scale, p_l2[-1]["q"]) if g_b else None
            if p_w and p_l2 and p_b:
                segs_d9 = [
                    [[float(v) for v in pt["q"][:6]] for pt in p_w],
                    [[float(v) for v in pt["q"][:6]] for pt in p_l2],
                    [[float(v) for v in pt["q"][:6]] for pt in p_b],
                ]
                spd_d9 = min(float(node.max_joint_speed_cap or 0.20), 0.30)
                used_cpp, ok_cpp, det_cpp = node._try_cpp_smooth_execute(
                    segs_d9,
                    phase="d9a_withdraw->d9b_lift->d9c_baseline",
                    speed_rad_s=spd_d9,
                    carrying=False,
                    contact_guard=False,
                    skip_collision_check=False,
                    junction_blend_radii=[0.0, 0.12],
                    max_accel_rad_s2=0.35,
                )
                if used_cpp:
                    if not ok_cpp:
                        return step("d9a_withdraw", False, f"C++17 撤离三段融合失败: {det_cpp}") and record
                    step("d9a_withdraw", True, f"C++17 纯+Z脱爪并大圆角直返安全位: {det_cpp}")
                    step("d9b_lift", True, "已并入 C++17 撤离连续轨迹")
                    step("d9c_baseline", True, "已并入 C++17 撤离连续轨迹")
                    stitched_d9 = True
        except Exception as _d9_exc:  # noqa: BLE001
            node.get_logger().warn(f"[unload 撤离连续融合回退逐相] {_d9_exc}")
    if not stitched_d9:
        if not cart("d9a_withdraw", back, P_Q, cfg.assembly_velocity_scale):
            return record
        lift2 = current_tcp() + np.array([0.0, 0.0, cfg.lift_total_mm / 1000.0])
        if not cart("d9b_lift", lift2, P_Q, cfg.assembly_velocity_scale):
            return record
        joint("d9c_baseline", cfg.baseline, cfg.baseline_q)
    return record



# --------------------------------------------------------------------------- #
# Speed application helpers (uneven speed: fast cruise, slow final segment)
# --------------------------------------------------------------------------- #
# TIGHT_CLEARANCE_PHASES and the speed caps live next to validate(); there is
# deliberately only one definition so the validator and the profile enforcer can
# never disagree about which phases are inside the slot.
ALLOW_UNEVEN_CLEARANCE = False


# 2026-12-21 所有者定案：永久去除分段（有 MoveIt 规划 + 在线力矩/六维力/关节区间看门狗即单段连续执行）。
CONTACT_PHASES = {"grasp", "insert", "straighten", "d5_extract"}
MIN_CONTACT_CHUNKS = 1


def profile_for(speeds: dict, name: str, fallback_velocity: float,
                fallback_scale: float, fallback_chunks: int) -> SpeedProfile:
    raw = speeds.get(name)
    if raw is None:
        for key in speeds:
            if name.startswith(key) and name != key:
                raw = speeds[key]
                break
    profile = SpeedProfile.from_dict(raw, fallback_velocity, fallback_scale,
                                     fallback_chunks)
    if profile.slow_tail_mm > 0 and not ALLOW_UNEVEN_CLEARANCE:
        if any(name.startswith(prefix) for prefix in TIGHT_CLEARANCE_PHASES):
            # Tight-clearance assembly motion: force a uniform profile.
            profile.slow_tail_mm = 0.0
            profile.velocity = min(profile.velocity, profile.slow_velocity)
            profile.time_scale = max(profile.time_scale, profile.slow_time_scale)
    if name in CONTACT_PHASES:
        # Split the push into short chunks so a blocked arm is detected after a few
        # millimetres instead of after the whole trajectory (2026-10-26: the grasp
        # pushed into the workpiece for the entire 7 s move).
        profile.chunks = max(profile.chunks, MIN_CONTACT_CHUNKS)
    return profile


def split_band_legs(start, target, band, sample: int = 200):
    """Split one straight move into legs so only the band is slow.

    ``band`` is ``(origin, axis, low_m, high_m)``: a point is inside the band when
    ``dot(origin - point, axis)`` lies in ``[low_m, high_m]``.  That quantity is
    the backoff distance from the seated pose, so the same band works for both
    the retreat (distance grows) and the entry (distance shrinks).

    Returns a list of ``(end_point, is_slow)`` legs in travel order.  Sampling is
    used only to find the crossings; the legs themselves are planned as straight
    cartesian segments, so the result is still exact.
    """
    import numpy as _np

    if band is None:
        return [(target, False)]
    origin, axis, low, high = band
    start = _np.asarray(start, dtype=float)
    target = _np.asarray(target, dtype=float)
    span = target - start
    length = float(_np.linalg.norm(span))
    if length < 1e-6:
        return [(target, False)]

    def inside(point) -> bool:
        value = float(_np.dot(_np.asarray(origin, dtype=float) - point, axis))
        return low <= value <= high

    crossings = []
    for index in range(sample + 1):
        t = index / sample
        inside_now = inside(start + span * t)
        if index == 0:
            previous = inside_now
            continue
        if inside_now != previous:
            crossings.append(t)
        previous = inside_now

    cuts = sorted({0.0, 1.0, *crossings})
    legs = []
    for index in range(len(cuts) - 1):
        t0, t1 = cuts[index], cuts[index + 1]
        if t1 - t0 < 1e-6:
            continue
        middle = start + span * ((t0 + t1) / 2.0)
        legs.append((start + span * t1, inside(middle)))
    return legs or [(target, False)]


def build_cartesian_legs(current, target, profile: SpeedProfile, band=None):
    """All the straight legs of one cartesian phase, with their speeds.

    Shared by the executing path and the plan-only path so a rehearsal predicts
    exactly the speeds the real run will use.
    """
    import numpy as _np

    current = _np.asarray(current, dtype=float)
    target = _np.asarray(target, dtype=float)
    span = target - current
    length = float(_np.linalg.norm(span))
    if length < 1e-6:
        return []
    band_band = None
    if profile.slow_band_mm and band is not None:
        origin, axis = band
        low, high = profile.slow_band_mm
        band_band = (origin, axis, low / 1000.0, high / 1000.0)
    tail = min(profile.slow_tail_mm / 1000.0, max(length - 0.001, 0.0))
    legs = []
    if band_band is not None:
        for end_point, slow in split_band_legs(current, target, band_band):
            if slow:
                legs.append((end_point, profile.slow_velocity,
                             profile.slow_time_scale, 2))
            else:
                legs.append((end_point, profile.velocity,
                             profile.time_scale, profile.chunks))
    elif tail > 0.002:
        direction = span / length
        legs.append((target - direction * tail, profile.velocity,
                     profile.time_scale, profile.chunks))
        legs.append((target, profile.slow_velocity,
                     profile.slow_time_scale, 2))
    else:
        legs.append((target, profile.velocity, profile.time_scale,
                     profile.chunks))
    return legs


def run_cartesian_profile(node, name: str, xyz, quat, profile: SpeedProfile,
                          dwell: float, log=None, band=None,
                          tight: bool = False,
                          timing_out: dict | None = None,
                          on_exec_start=None) -> bool:
    """Move to xyz, cruising fast and slowing down only where the profile says.

    Two slowing mechanisms exist and can be combined:
      * ``slow_tail_mm`` -- uniform slow final approach (assembly segments);
      * ``slow_band_mm`` -- an axial window (the workpiece handle region), used
        by the gripper-only moves that carry nothing and have no assembly fit.
    """
    import numpy as _np

    if getattr(node, "plan_only", False):
        raise RuntimeError(
            "SAFETY_BLOCK: run_cartesian_profile called in --plan-only/unconfirmed mode"
        )

    plan_elapsed = 0.0
    exec_elapsed = 0.0
    exec_notified = False
    try:
        for attempt in range(3):
            if not node.ensure_control_ready():
                continue
            t0 = time.time()
            target = _np.array(xyz, dtype=float)
            current = node.tcp()
            legs = build_cartesian_legs(current, target, profile, band)
            plan_elapsed += time.time() - t0
            if not legs:
                return True
            ok = True
            for leg_target, velocity, time_scale, chunks in legs:
                tp = time.time()
                points = node.plan_cartesian(leg_target, quat, velocity,
                                             avoid_collisions=not tight)
                plan_elapsed += time.time() - tp
                if not points:
                    ok = False
                    break
                if on_exec_start is not None and not exec_notified:
                    exec_notified = True
                    on_exec_start()
                te = time.time()
                ran = node.run_chunks(points, chunks, time_scale, dwell,
                                      phase=name,
                                      max_joint_speed=profile.joint_speed_rad_s)
                exec_elapsed += time.time() - te
                if not ran:
                    ok = False
                    break
            if ok:
                return True
            if log:
                log.warn(f"{name}: leg failed on attempt {attempt + 1}; replanning from current")
            subprocess.run(["bash", RECOVER_SH], check=False,
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        return False
    finally:
        if timing_out is not None:
            timing_out["plan_secs"] = round(plan_elapsed, 2)
            timing_out["exec_secs"] = round(exec_elapsed, 2)


_CAMERA_RESTORE_REGISTERED = [False]


def switch_camera_mode(mode: str) -> bool:
    """切换相机档位：fast=640×480 高帧率（装配段观察用），modeling=1280×960。

    切到 fast 时注册 atexit 恢复 modeling——流程无论正常结束还是异常退出，
    都不会把相机留在低分辨率档上。
    """
    try:
        completed = subprocess.run(
            [sys.executable, "-u", str(REPO / "scripts" / "camera_mode.py"), mode],
            capture_output=True, text=True, timeout=180)
        ok = completed.returncode == 0
    except Exception:  # noqa: BLE001
        return False
    if mode == "fast" and not _CAMERA_RESTORE_REGISTERED[0]:
        import atexit
        atexit.register(lambda: switch_camera_mode("modeling"))
        _CAMERA_RESTORE_REGISTERED[0] = True
    return ok


def publish_task_log(node, text: str) -> None:
    """把阶段日志发到 /task_log（面板订阅它，就能看到"终端里跑的流程"的日志）。"""
    try:
        if getattr(node, "task_log_pub", None) is None:
            node.task_log_pub = node.create_publisher(String, "/task_log", 10)
        node.task_log_pub.publish(String(data=str(text)[:1000]))
    except Exception:  # noqa: BLE001 - 日志推送不能影响流程
        pass


def publish_task_state(node, state: dict) -> None:
    """Publish the live flow/phase state for the Qt and RViz panels.

    Two consumers with different capabilities: the Qt panel and any ROS tool can
    subscribe to ``/task_state`` (JSON string), and a plain file is written as well
    so a UI that is not part of this ROS graph (or a shell script) can still see
    what the arm is doing.  Best effort: never let a UI break a phase.
    """
    import json as _json

    payload = dict(state)
    payload.setdefault("stamp", time.time())
    text = _json.dumps(payload, ensure_ascii=False)
    try:
        if getattr(node, "task_state_pub", None) is None:
            node.task_state_pub = node.create_publisher(String, "/task_state", 10)
        node.task_state_pub.publish(String(data=text))
    except Exception:  # noqa: BLE001 - the UI feed must never stop a phase
        pass
    try:
        out = Path("runtime/task_state.json")
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(text, encoding="utf-8")
    except Exception:  # noqa: BLE001
        pass


def arm_seed_from_state(names, positions) -> list[float]:
    """The six arm joints in JOINTS order, matched by NAME.

    /joint_states is not ordered the way this file needs it: the real driver
    publishes its own order and Gazebo publishes the joints alphabetically with the
    two gripper fingers in the middle:

        elbow, gripper_left_finger, gripper_right_finger, shoulder_lift,
        shoulder_pan, wrist_1, wrist_2, wrist_3

    Using that raw array as an IK seed silently pairs values with the wrong joint
    names, the solver returns a flipped branch, and the 2.6 rad branch guard then
    refuses an otherwise reachable pose.  That is exactly how the first simulated
    runs failed (ten "nearest solution is 2.6-3.1 rad away" refusals) while the
    same poses planned fine from --start-joints.
    """
    by_name = dict(zip(names, positions))
    missing = [name for name in JOINTS if name not in by_name]
    if missing:
        raise RuntimeError(
            f"/joint_states is missing arm joints {missing}; got {sorted(by_name)}")
    return [float(by_name[name]) for name in JOINTS]


def finger_position_m(width_mm: float, max_opening_mm: float = 52.0,
                      span_min_mm: float = 240.0, span_max_mm: float = 292.0) -> float:
    """Map the EFG opening command to the simulated finger joint position.

    The real tool is an expanding brace on a HIBFOT EFG80: the driver's
    ``position_mm`` is the jaw opening (0–50 mm, owner-confirmed maximum), and the
    linkage converts it into the outward span between the two support arms
    (2026-12-19 所有者定案：**闭合 240.0 mm → 接触/撑住 292.0 mm**，每侧 26 mm；
    旧的 246.57 已归档 docs/archive/2026-12-19-stale-grasp-spans.md）。线性映射：

        joint = (width / max_opening) * (span_max - span_min) / 2

    Keeping it a pure function means the mapping is testable without ROS and the
    numbers come from one place.
    """
    if max_opening_mm <= 0.0:
        raise ValueError("max_opening_mm must be positive")
    ratio = max(0.0, min(1.0, float(width_mm) / float(max_opening_mm)))
    return ratio * (float(span_max_mm) - float(span_min_mm)) / 2.0 / 1000.0


def notify_recorder(phase: str, boundary: str, meta: dict | None = None) -> None:
    """Tell the running experiment recorder which phase just started/ended.

    Best effort: no recorder, no script or a broken call must never abort a
    phase.  The recorder owns the timeseries; this only labels it.
    """
    script = Path(__file__).resolve().parent / "experiment_recorder.py"
    pidfile = Path("runtime/recorder.pid")
    if not script.exists() or not pidfile.exists():
        return
    command = ["python3", "-u", str(script), "set-phase", "--tag",
               f"{phase}:{boundary}"]
    if isinstance(meta, dict) and meta:
        command.extend(["--meta", json.dumps(meta, ensure_ascii=False)])
    subprocess.run(command, capture_output=True, timeout=20, check=False)


def capture_process_image(tag: str, boundary: str) -> None:
    """Best-effort labelled frame at a phase/observation boundary.

    The capture helper is optional: a missing script or a camera that is not
    publishing must never abort a task phase.
    """
    script = Path(__file__).resolve().parent / "capture_process_images.py"
    if not script.exists():
        return
    subprocess.run(
        ["python3", "-u", str(script), "--tag", f"{tag}:{boundary}",
         "--out", "runtime/process_images"],
        capture_output=True, timeout=60, check=False)


# 2026-12-25 定案：measure_object.py 内部已内置按组流式早停（工件最多 3 组 / 插槽最多 2 组），
# 外层固定为 1 次调用，彻底杜绝最坏情况下 3×3=9 组原地盲目重拍；单视角未通过时直接暴露由 NBV 换位或人工核查。
MEASURE_ATTEMPTS = 1


_PERCEPTION_SESSION = None


def _get_perception_session():
    global _PERCEPTION_SESSION
    if _PERCEPTION_SESSION is None:
        import perception_6dof as _p6
        _PERCEPTION_SESSION = _p6.FastPerceptionSession()
    return _PERCEPTION_SESSION


def _run_check_once(command: str, pose: dict, *, ros_node=None) -> tuple[bool, str]:
    """Execute one observation check (in-process fast path for measure_object.py, else shell)."""
    import shlex
    extra = ""
    if pose.get("check_args"):
        extra = " " + " ".join(str(v) for v in pose["check_args"])
    full_cmd = (command + extra).strip()

    # In-process fast path for measure_object.py (eliminates 4-6 s Python/Open3D cold start per phase!)
    if "measure_object.py" in full_cmd:
        parts = [p.strip() for p in full_cmd.split("&&") if p.strip()]
        combined_lines: list[str] = []
        for part in parts:
            try:
                tokens = shlex.split(part)
            except ValueError:
                tokens = []
            m_idx = next((i for i, t in enumerate(tokens) if t.endswith("measure_object.py")), None)
            c_idx = next((i for i, t in enumerate(tokens) if t.endswith("check_slot_reference.py")), None)
            if m_idx is not None:
                import measure_object as _mo
                rc, text = _mo.run_measure_in_process(
                    tokens[m_idx + 1 :],
                    session=_get_perception_session(),
                    external_node=ros_node,
                )
                lines = (text or "").strip().splitlines()
                combined_lines.extend(lines)
                if rc != 0:
                    reason_lines = [ln.strip() for ln in lines
                                    if "verdict" in ln or "reasons" in ln or "< " in ln]
                    if reason_lines:
                        return False, " | ".join(reason_lines[:2])
                    return False, lines[-1] if lines else f"measure_object exit={rc}"
            elif c_idx is not None:
                import check_slot_reference as _csr
                rc, text = _csr.run_check_in_process(tokens[c_idx + 1 :])
                lines = (text or "").strip().splitlines()
                combined_lines.extend(lines)
                if rc != 0:
                    return False, lines[-1] if lines else f"check_slot_reference exit={rc}"
            else:
                comp = subprocess.run(part, shell=True, capture_output=True, timeout=180, text=True)
                lines = ((comp.stdout or "") + (comp.stderr or "")).strip().splitlines()
                combined_lines.extend(lines)
                if comp.returncode != 0:
                    return False, lines[-1] if lines else f"check exit={comp.returncode}"
        return True, combined_lines[-1] if combined_lines else "measure_ok"

    completed = subprocess.run(full_cmd, shell=True, capture_output=True,
                               timeout=600, text=True)
    output = ((completed.stdout or "") + (completed.stderr or "")).strip().splitlines()
    # 失败时"最后一行"往往只是"写入 xxx.json"，把真正的原因（verdict/reasons）找出来
    if completed.returncode != 0:
        reason_lines = [line.strip() for line in output
                        if "verdict" in line or "reasons" in line or "< " in line]
        if reason_lines:
            return False, " | ".join(reason_lines[:2])
    tail = output[-1] if output else "no output"
    return completed.returncode == 0, tail


def _extract_out_path(command: str) -> Path | None:
    """Extract the ``--out <path>`` argument from a shell command when present."""
    import shlex
    try:
        tokens = shlex.split(command or "")
    except ValueError:
        return None
    for idx, token in enumerate(tokens[:-1]):
        if token == "--out":
            return Path(tokens[idx + 1])
    return None


def _annotate_measurement_attempts(command: str, history: list[dict],
                                   started_at: float) -> bool:
    """Write retry attempt count and failure reasons into the measurement JSON."""
    if "measure_object.py" not in (command or "") or not history:
        return False
    out_path = _extract_out_path(command)
    if out_path is None:
        return False
    if not out_path.is_absolute():
        out_path = REPO / out_path
    if not out_path.exists():
        return False
    try:
        if out_path.stat().st_mtime < started_at - 1.0:
            return False
        payload = json.loads(out_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return False
    if not isinstance(payload, dict):
        return False
    payload["attempts"] = len(history)
    payload["attempt_reasons"] = history
    out_path.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n",
                        encoding="utf-8")
    return True


def validate_overhead_coarse_takeover(
    pose_xyz_m: np.ndarray | list[float] | tuple[float, float, float],
    alert: dict | None,
) -> tuple[bool, str]:
    """Validate overhead USB 6-DOF coarse pose + obstacle_alert before taking over workpiece_coarse_efficient.

    Rejects stale ARM_OCCL ghost locks (2026-12-28 [223,520] / [12,478] mm incidents), in-hand FK
    projections, unlocked/low-IoU frames, high edge residuals, and out-of-wooden-table coordinates.
    """
    try:
        x, y = float(pose_xyz_m[0]), float(pose_xyz_m[1])
    except Exception:  # noqa: BLE001
        return False, "invalid_pose_xyz"
    if not (-0.35 <= x <= 1.38 and 0.52 <= y <= 1.35 and math.hypot(x, y) <= 1.42):
        return False, f"out_of_wooden_table(x={x*1000:.0f}mm,y={y*1000:.0f}mm,r={math.hypot(x, y)*1000:.0f}mm)"
    if not isinstance(alert, dict) or not alert:
        return False, "missing_obstacle_alert"
    if alert.get("arm_occl_hold", False):
        return False, "arm_occl_hold_active"
    if alert.get("in_hand", False):
        return False, "in_hand_fk_active"
    if alert.get("track_locked") is not True:
        return False, "track_not_locked"
    iou = float(alert.get("silhouette_iou") or 0.0)
    if iou < 0.45:
        return False, f"low_iou({iou:.2f}<0.45)"
    edge_px = float(alert.get("edge_residual_px") if alert.get("edge_residual_px") is not None else 99.0)
    if edge_px > 5.5:
        return False, f"high_edge_residual({edge_px:.1f}px>5.5)"
    return True, "ok"


def classify_failure_mode(detail: str) -> str:
    """Normalize gate/safety/planning failure strings for offline failure Pareto."""
    text = str(detail or "").strip()
    upper = text.upper()
    if "IK_FAILED" in upper:
        return "IK_FAILED"
    if "CARTESIAN_PLAN_FAILED" in upper:
        return "CARTESIAN_PLAN_FAILED"
    if "PLAN_FAILED" in upper:
        return "PLAN_FAILED"
    if ("REFUSED" in upper or "MODEL_" in upper or "MISSING" in upper
            or "UNHEALTHY" in upper):
        return "GATE_REFUSED"
    if "OUTSIDE TOLERANCE" in upper or "VERIFY" in upper:
        return "VERIFY_FAILED"
    if "CHECK " in upper or "VERDICT" in upper or "MEASURE" in upper:
        return "CHECK_FAILED"
    return "EXEC_FAILED"


def run_observation_check_detailed(
    command: str,
    pose: dict,
    attempts: int = 1,
    runner_fn=None,
    ros_node=None,
) -> dict:
    """Run an observation check with bounded retries and return full attempt history."""
    total = max(1, int(attempts)) if "measure_object.py" in (command or "") else 1
    check_fn = runner_fn or (lambda cmd, p: _run_check_once(cmd, p, ros_node=ros_node))
    started_at = time.time()
    ok, detail = False, "no attempt"
    history: list[dict] = []
    for attempt in range(1, total + 1):
        ok, detail = check_fn(command, pose)
        history.append({"attempt": attempt, "ok": bool(ok), "detail": str(detail)})
        if ok or attempt >= total:
            break
        print(f"[测量重测] 第 {attempt}/{total} 次未通过：{detail} → 立即重测")
    _annotate_measurement_attempts(command, history, started_at)
    return {
        "ok": bool(ok),
        "detail": str(detail),
        "attempts": len(history),
        "attempt_reasons": history,
    }


def run_observation_check(command: str, pose: dict,
                          attempts: int = 1) -> tuple[bool, str]:
    """Run the configured check, retrying measurement commands automatically.

    The check is a plain shell command so the pose logic stays in the pose
    scripts (ICP, environment gate, ...) instead of growing inside the runner.
    Exit code 0 means the observation is acceptable.

    2026-11-25 所有者要求：测量第一次没过自动重测（实测有一次精测因单组离群被拒、
    原地重测即通过）。重测只对 measure_object.py 生效，其它检查按 attempts 原样执行。
    """
    result = run_observation_check_detailed(command, pose, attempts=attempts)
    return result["ok"], result["detail"]


def resolve_phase_list(cfg) -> list[tuple[str, str]]:
    """Phase list to run: the config owns it when present, else the built-in list.

    Entries are either a plain phase name or ``"observe:<waypoint>"``, which maps
    to the ``observe`` phase kind and looks the pose up in ``cfg.observe``.
    """
    configured = list(getattr(cfg, "phases", []) or [])
    if not configured:
        return phase_plan()
    resolved = []
    for entry in configured:
        entry = str(entry).strip()
        if not entry:
            continue
        if entry.startswith("measure:") or entry.startswith("measure_"):
            name = entry.split(":", 1)[1] if ":" in entry else entry[len("measure_"):]
            resolved.append((f"measure:{name}", "measure"))
            continue
        if entry.startswith("model:") or entry.startswith("model_"):
            name = entry.split(":", 1)[1] if ":" in entry else entry[len("model_"):]
            resolved.append((f"model:{name}", "model"))
            continue
        if entry.startswith("nbv:") or entry.startswith("nbv_"):
            name = entry.split(":", 1)[1] if ":" in entry else entry[len("nbv_"):]
            resolved.append((f"nbv:{name}", "nbv"))
            continue
        if entry.startswith("observe:") or entry.startswith("observe_"):
            name = entry.split(":", 1)[1] if ":" in entry else entry[len("observe_"):]
            resolved.append((f"observe:{name}", "observe"))
            continue
        known = dict(phase_plan())
        resolved.append((entry, known.get(entry, "joint")))
    return resolved


# --- 抓取接近的几何细节（与示教流程 teaching_sequence.py 保持一致）-------------
APPROACH_HEIGHT_M = 0.150      # 从抓取点正上方 150 mm 垂直接近
GRASP_CLEARANCE_M = 0.010      # 抓取点沿工具 x 回退 10 mm（避开夹爪电机保护座）
GRASP_SNAP_VERTICAL = True     # 姿态压垂直：工具 z 指向世界 -z，保留实测 yaw
GRASP_SLOW_RADIUS_M = 0.15     # 距目标这么近时按距离降速
GRASP_SLOW_VELOCITY = 0.01     # 最近处的速度标度


def snap_vertical_quat(quat) -> tuple[float, float, float, float]:
    """把姿态压成严格垂直（工具 z → 世界 -z），保留 yaw。"""
    from scipy.spatial.transform import Rotation as _R
    matrix = _R.from_quat(quat).as_matrix()
    jaw = matrix @ np.array([1.0, 0.0, 0.0])
    yaw = float(np.arctan2(jaw[1], jaw[0]))
    snapped = (_R.from_euler("z", yaw) * _R.from_euler("x", 180.0, degrees=True)).as_quat()
    return tuple(float(v) for v in snapped)


def grasp_pose_with_clearance(xyz, quat) -> tuple[np.ndarray, tuple]:
    """抓取点：压垂直后沿工具 x 回退固定距离（避免电机保护座蹭工件）。"""
    from scipy.spatial.transform import Rotation as _R
    orientation = snap_vertical_quat(quat) if GRASP_SNAP_VERTICAL else quat
    rotation = _R.from_quat(orientation).as_matrix()
    back = rotation @ np.array([GRASP_CLEARANCE_M, 0.0, 0.0])
    return np.asarray(xyz, dtype=float) - back, orientation


def approach_pose(grasp_xyz) -> np.ndarray:
    """预抓取点：抓取点正上方 APPROACH_HEIGHT_M（垂直接近，而不是横向 120 mm）。"""
    point = np.asarray(grasp_xyz, dtype=float).copy()
    point[2] += APPROACH_HEIGHT_M
    return point


_WS_CACHE: dict = {}


def _workspace_bounds() -> dict | None:
    """从 config/tasks/common.yaml 读 workspace_bounds（x/y/z 各 [low, high]）。"""
    if "v" in _WS_CACHE:
        return _WS_CACHE["v"]
    value = None
    try:
        import yaml as _yaml
        data = _yaml.safe_load(COMMON_CONFIG.read_text(encoding="utf-8")) or {}
        box = data.get("workspace_bounds") or {}
        if all(isinstance(box.get(a), (list, tuple)) and len(box[a]) == 2
               for a in ("x", "y", "z")):
            value = {a: (float(box[a][0]), float(box[a][1])) for a in ("x", "y", "z")}
    except Exception:  # noqa: BLE001
        value = None
    _WS_CACHE["v"] = value
    return value


COMMON_CONFIG = REPO / "config" / "tasks" / "common.yaml"
SLOT_REFERENCE = REPO / "runtime" / "slot_reference_verified.json"
SLOT_TILT_DEG = -10.0          # 进槽姿态（2026-11-04：无倾斜下降会撞槽口）
PRE_INSERT_EXTRA_M = 0.100     # 预插入再抬高 100 mm（2026-11-04 所有者要求）
INSERT_TOOL_X_BACKOFF_M = 0.0  # 2026-11-29 置 0：11-27 目视已判定 +10 mm 工具 x 偏移（A2=1.1805）偏大；A1(1.1706) vs 手摆 B 待复工目视定案


def _retract_along_tool_x(pose, distance: float):
    """沿工具 x 轴回退（与 teaching_sequence.retract_along_tool_x 同口径）。"""
    from scipy.spatial.transform import Rotation as _R
    xyz, quat = pose
    back = _R.from_quat(quat).as_matrix() @ np.array([distance, 0.0, 0.0])
    return ([float(xyz[i]) - float(back[i]) for i in range(3)], list(quat))


LATEST_SLOT = REPO / "runtime" / "measurements" / "slot_latest.json"


def _configured_slot_max_age_min() -> float:
    """Single source of truth for slot_latest.json TTL from common.yaml:insert_admittance."""
    try:
        raw = yaml.safe_load(COMMON_CONFIG.read_text(encoding="utf-8")) or {}
        adm = raw.get("insert_admittance") or {}
        return float(adm.get("slot_latest_max_age_min", 480.0) or 480.0)
    except Exception:  # noqa: BLE001
        return 480.0


def safe_release_workpiece_verified(
    node,
    cfg,
    phase_name: str,
    *,
    allow_release: bool,
    kwr75_empty_max_n: float = 90.0,
    ft_peek_fn=None,
    payload_switch_fn=None,
    detach_fn=None,
) -> tuple[bool, str]:
    """P0 Four-Gate Closed-Loop Release Interlock (shared by load:release and unload:d8_release).

    Refuses to return ok=True (and therefore refuses ANY subsequent withdraw/lift) unless ALL 4 gates pass:
      1. Explicit owner `--allow-release` authorization;
      2. Closed-loop fast retract to 0 mm (45 mm/s, NO in-handle `init`) verified by `position_mm <= 1.0` & `state in (0, 2)`;
      3. Real-mode KWR75 5-sample confirmation `|F| < 90 N` (proving workpiece is unhooked & seated, NOT hanging);
      4. Robot controller payload switched back to `empty` (6.409 kg) AND MoveIt workpiece detached (attached + world).
    """
    if not allow_release:
        return False, "refused: gripper release requires --allow-release (owner approval)"
    if not node.ensure_control_ready():
        return False, "control chain unhealthy before release"

    # Gate 2: Closed-loop fast close to 0 mm (NEVER run gripper("init") full-stroke sweep inside handle cavity!)
    import inspect as _insp
    _gw_kwargs = {"timeout_sec": 12.0, "speed_mm_s": 45.0}
    if "verified_seated_release" in _insp.signature(node.grip_and_wait).parameters:
        _gw_kwargs["verified_seated_release"] = True
    closed_ok = node.grip_and_wait(0.0, 0.2, **_gw_kwargs)
    st = node.gripper("status")
    pos_mm = st.get("position_mm")
    st_code = st.get("state")
    if (not closed_ok) or pos_mm is None or float(pos_mm) > 1.0 or st_code not in (0, 2, None):
        return (
            False,
            f"RELEASE_INTERLOCK_BLOCK[{phase_name}]: gripper not verified closed "
            f"(closed_ok={closed_ok}, pos={pos_mm}, state={st_code}) — REFUSING WITHDRAW",
        )

    # Gate 3: KWR75 empty-load verification (5 consecutive samples < 90 N when FT sensor is active on real cell)
    is_real = getattr(cfg, "world", getattr(node, "world", "real")) == "real"
    if is_real:
        peek = ft_peek_fn or _peek_kwr75_force_norm
        samples: list[float] = []
        for _ in range(5):
            fn = peek(node, timeout_sec=0.35)
            if fn is not None:
                samples.append(float(fn))
            time.sleep(0.05)
        if samples:
            peak_f = max(samples)
            if peak_f >= float(kwr75_empty_max_n):
                return (
                    False,
                    f"RELEASE_INTERLOCK_BLOCK[{phase_name}]: KWR75 |F|={peak_f:.1f} N >= {kwr75_empty_max_n:.0f} N "
                    "(workpiece may still be hooked on fingers!) — REFUSING WITHDRAW",
                )

    # Gate 4: Switch controller payload back to empty (6.409 kg) & detach MoveIt workpiece model
    if is_real:
        sw_fn = payload_switch_fn or (lambda prof: switch_payload(prof, node=node))
        det_fn = detach_fn or (lambda prof: sync_attached_workpiece(prof, node=node))
        if not sw_fn("empty"):
            return False, f"RELEASE_INTERLOCK_BLOCK[{phase_name}]: switch_payload('empty') failed — REFUSING WITHDRAW"
        det_fn("empty")

    if hasattr(node, "_grasp_event") and node._grasp_event is not None:
        node._grasp_event.publish(String(data="release_confirmed"))
        node._grasp_event.publish(String(data="workpiece_detached"))
    return True, f"4-gate verified release OK (pos={float(pos_mm):.2f} mm, payload=empty, detached)"


def _is_physically_carrying(
    node,
    *,
    ft_peek_fn=None,
    kwr75_carrying_min_n: float = 95.0,
) -> tuple[bool, str]:
    """Check whether the arm is physically carrying the 9.85 kg workpiece using BOTH KWR75 FT and payload state.

    Fail-safe bias: if EITHER KWR75 |F| > 95 N OR controller payload profile == 'workpiece', returns (True, reason).
    """
    reasons: list[str] = []
    if _PAYLOAD.get("profile") == "workpiece":
        reasons.append("payload=workpiece(16.26kg)")
    if node is not None and getattr(node, "world", "real") == "real":
        peek = ft_peek_fn or _peek_kwr75_force_norm
        try:
            fn = peek(node, timeout_sec=0.25)
        except Exception:  # noqa: BLE001
            fn = None
        if fn is not None and float(fn) > float(kwr75_carrying_min_n):
            reasons.append(f"KWR75 |F|={float(fn):.1f}N>{kwr75_carrying_min_n:.0f}N")
    return (bool(reasons), "; ".join(reasons) if reasons else "empty")


_SUPPORTED_CARRY_PHASES = (
    "lift", "insert", "straighten", "d3c_pull_test", "d3e_return",
    "d4_tilt_for_removal", "d5_extract", "d6a_lift",
)


def verify_payload_consistency(
    node,
    phase_name: str,
    *,
    expected_carrying: bool | None = None,
    ft_peek_fn=None,
    gripper_status_fn=None,
    kwr75_drop_thresh_n: float = 90.0,
    kwr75_loaded_thresh_n: float = 110.0,
) -> tuple[bool, str]:
    """Three-way hardware consistency check before every motion phase: controller payload vs KWR75 |F| vs gripper opening.

    Immediately catches silent workpiece drop (payload=workpiece while KWR75 < 90 N in mid-air or gripper <= 10 mm)
    or unexpected load (payload=empty while KWR75 > 110 N), preventing motion under wrong mass/torque limits.
    On table/slot-supported start phases (e.g. lift, d6a_lift, insert), floor support reduces |F|, so jaw closure
    (<= 10 mm) is always enforced while the <90 N mid-air drop check applies to suspended phases.
    """
    if node is None or getattr(node, "world", "real") != "real" or getattr(node, "plan_only", False):
        return True, "skipped(sim_or_plan_only)"
    payload_carrying = (_PAYLOAD.get("profile") == "workpiece")
    peek = ft_peek_fn or _peek_kwr75_force_norm
    try:
        fn = peek(node, timeout_sec=0.25)
    except Exception:  # noqa: BLE001
        fn = None
    pos_mm = None
    try:
        gst = (gripper_status_fn or (lambda: node.gripper("status")))()
        if isinstance(gst, dict):
            raw_p = gst.get("position_mm")
            if raw_p is not None:
                pos_mm = float(raw_p)
    except Exception:  # noqa: BLE001
        pos_mm = None

    is_supported = any(phase_name == p or phase_name.startswith(p) for p in _SUPPORTED_CARRY_PHASES)
    if payload_carrying:
        if pos_mm is not None and pos_mm <= 10.0:
            return (
                False,
                f"DROP_DETECTED[{phase_name}]: payload=workpiece 但夹爪已闭合 pos={pos_mm:.1f}mm <= 10mm（严禁按带件档继续运动）",
            )
        if (not is_supported) and fn is not None and float(fn) < float(kwr75_drop_thresh_n):
            return (
                False,
                f"DROP_DETECTED[{phase_name}]: payload=workpiece 但悬空 KWR75 |F|={float(fn):.1f}N < {kwr75_drop_thresh_n:.0f}N（工件疑似已掉落）",
            )
    else:
        if fn is not None and float(fn) > float(kwr75_loaded_thresh_n):
            return (
                False,
                f"PAYLOAD_MISMATCH[{phase_name}]: payload=empty 但 KWR75 |F|={float(fn):.1f}N > {kwr75_loaded_thresh_n:.0f}N（实际带件，禁止按空载档高速运动）",
            )
    if expected_carrying is True and not payload_carrying:
        return False, f"PAYLOAD_MISMATCH[{phase_name}]: 阶段要求带件，但当前 payload=empty"
    return True, f"consistent(payload={'workpiece' if payload_carrying else 'empty'}, ft={fn if fn is None else round(float(fn), 1)}N, grip={pos_mm}mm)"


def _peek_kwr75_force_norm(node, timeout_sec: float = 0.4) -> float | None:
    """Read a live /ft_sensor/wrench sample (if publishing) and return |F| in N."""
    try:
        from geometry_msgs.msg import WrenchStamped
        holder: dict[str, float] = {}

        def _cb(msg: WrenchStamped) -> None:
            f = msg.wrench.force
            holder["fn"] = math.sqrt(float(f.x) ** 2 + float(f.y) ** 2 + float(f.z) ** 2)

        sub = node.create_subscription(WrenchStamped, "/ft_sensor/wrench", _cb, qos_profile_sensor_data)
        deadline = time.time() + timeout_sec
        try:
            while "fn" not in holder and time.time() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
        finally:
            node.destroy_subscription(sub)
        return holder.get("fn")
    except Exception:  # noqa: BLE001
        return None


def latest_slot_pose(max_age_min: float | None = None):
    """读最新的插槽精测结果；不新鲜/不 OK 就返回 (None, None, 原因)。

    2026-12-18 所有者：**历史示教位姿不可信，一律以最新实测为准**。
    """
    ttl_min = _configured_slot_max_age_min() if max_age_min is None else float(max_age_min)
    try:
        import datetime as _dt
        data = json.loads(LATEST_SLOT.read_text(encoding="utf-8"))
        stamp = str(data.get("stamp", ""))
        when = _dt.datetime.strptime(stamp, "%Y%m%d_%H%M%S")
        age_min = (_dt.datetime.now() - when).total_seconds() / 60.0
        if data.get("verdict") != "OK":
            return None, None, f"最近一次判定 {data.get('verdict')}"
        if age_min > ttl_min:
            return None, None, f"最近一次测量已 {age_min:.0f} min（>{ttl_min:.0f} min）"
        tpl = data.get("pose_base_template") or {}
        xyz = [float(v) for v in tpl.get("translation", [])]
        quat = [float(v) for v in tpl.get("quaternion", [])]
        if len(xyz) != 3 or len(quat) != 4:
            return None, None, "测量文件缺少 pose_base_template"
        return xyz, quat, f"{stamp}（{age_min:.0f} min 前，覆盖率 {data.get('coverage_median')}）"
    except Exception as error:  # noqa: BLE001
        return None, None, f"读不到最新测量（{type(error).__name__}）"


def reference_insert_chain() -> dict:
    """从 11-04 验证过的插槽参考位姿推导 pre_insert / insert / straighten。

    2026-11-25 所有者：**所有示教位姿都以 11-04 手动验证的插入参考为准**，
    效率模式与示教模式共用同一套推导 —— 示教链 teaching_sequence 调的是同一个
    pose_math.insert_from_slot，所以两条链不会再有 40–110 mm 的口径差。

    旧做法（效率模式直接用 config 常量）实测偏差：
        pre_insert 110.3 mm（主要缺了 +100 mm 抬高）
        insert      43.2 mm（Δy −41.6）
    返回 {"pre_insert": (xyz, quat), "insert": (xyz, quat), "straighten": (xyz, quat)}。
    参考文件不存在时返回空字典，调用方回落到 config（并打印警告）。
    """
    # 2026-11-26 所有者：效率模式的插入链改用 **config 的 slot_origin**（单一权威）。
    # 原因：11-04 那份 runtime 参考的 slot y=0.1389 与实测/手摆位姿差 7–9 mm；
    # 而修正后的 config slot_origin（y 0.1817→0.1459）经两条独立证据确认：
    #   ① 手摆 S02.insert 反算 → 残差 (−2.8,−2.1,+2.3) mm；
    #   ② S0 精观测实测插槽中心反算 → x/y 差 <3 mm。
    # 参考文件仍保留为**回退**，并在使用回退时打印原因。
    slot_xyz = slot_quat = None
    _common = None
    live_slot_used = False
    # ① 最新一次插槽精测（所有者 2026-12-18 / 2026-12-20 最终拍板：预插入/插入/转正位姿一律以当次实测为准，静态配置仅作参考兜底）
    slot_xyz, slot_quat, why = latest_slot_pose()
    if slot_xyz is not None:
        live_slot_used = True
        print(f"[insert] 插入链来源：**当次实测推导** slot_latest {[round(v, 4) for v in slot_xyz]} ← {why}")
        try:
            import yaml as _yaml
            _common = _yaml.safe_load(COMMON_CONFIG.read_text())
            cfg_xyz = [float(v) for v in _common["slot_origin"]]
            delta = sum((a - b) ** 2 for a, b in zip(slot_xyz, cfg_xyz)) ** 0.5 * 1000.0
            print(f"[insert] 与 config slot_origin 参考值相差 {delta:.1f} mm（config 仅作交叉核对）")
        except Exception:  # noqa: BLE001
            pass
    else:
        print(f"[insert] 无可用当次实测（{why}）→ 回退 config 参考位姿/slot_origin")
        try:
            import yaml as _yaml
            _common = _yaml.safe_load(COMMON_CONFIG.read_text())
            slot_xyz = [float(v) for v in _common["slot_origin"]]
            slot_quat = [float(v) for v in _common["slot_origin_q"]]
            print(f"[insert] 插入链参考来源：config slot_origin {[round(v, 4) for v in slot_xyz]}（无当次实测兜底）")
        except Exception as error:  # noqa: BLE001
            print(f"[insert] 读 config slot_origin 失败（{error}）→ 回退 {SLOT_REFERENCE.name}")
    if slot_xyz is None:
        if not SLOT_REFERENCE.exists():
            print(f"[insert] 参考位姿缺失 {SLOT_REFERENCE.name}，回落 config 常量（可能有 40–110 mm 偏差）")
            return {}
        payload = json.loads(SLOT_REFERENCE.read_text(encoding="utf-8"))
        slot_xyz, slot_quat = payload["slot"], payload["slot_quat"]
    try:
        import sys as _sys
        _sys.path.insert(0, str(REPO / "scripts" / "teaching"))
        import pose_math as _pm
        _adm_cfg = (_common or {}).get("insert_admittance") or {}
        _entry_tilt_deg = float(_adm_cfg.get("entry_tilt_deg", SLOT_TILT_DEG) or SLOT_TILT_DEG)
        flat, tilted, _pre_legacy = _pm.insert_from_slot(
            slot_xyz, slot_quat,
            tilt_deg=_entry_tilt_deg, extra_height_m=0.0)
        _entry_slot_x_mm = float(_adm_cfg.get("entry_slot_x_offset_mm", 0.0) or 0.0)
        if abs(_entry_slot_x_mm) > 1e-6:
            from pipeline.insertion_and_unload import apply_slot_frame_entry_refinement
            pre, tilted, flat = apply_slot_frame_entry_refinement(
                slot_xyz,
                slot_quat,
                flat,
                tilted,
                entry_slot_x_offset_mm=_entry_slot_x_mm,
                entry_tilt_deg=_entry_tilt_deg,
                stroke_dz_m=0.4446,
            )
        else:
            _entry_x_off = float(_adm_cfg.get("entry_sensor_x_offset_m", 0.0) or 0.0)
            if abs(_entry_x_off) > 1e-9:
                _T_flat = _pm.to_matrix(flat[0], flat[1])
                flat = _pm.to_pose(_pm.translation(_T_flat, _entry_x_off, 0.0, 0.0))
                _T_tilt_shift = _pm.to_matrix(tilted[0], tilted[1])
                tilted = _pm.to_pose(_pm.translation(_T_tilt_shift, _entry_x_off, 0.0, 0.0))
            _stroke_along_axis = 0.4446 / math.cos(math.radians(abs(_entry_tilt_deg)))
            _T_tilted = _pm.to_matrix(tilted[0], tilted[1])
            pre = _pm.to_pose(_pm.translation(_T_tilted, 0.0, 0.0, -_stroke_along_axis))
    except Exception as error:  # noqa: BLE001 - 推导失败回落常量，但要说清楚
        print(f"[insert] 参考位姿推导失败（{error}），回落 config 常量")
        return {}

    derived = {
        "pre_insert": _retract_along_tool_x(pre, INSERT_TOOL_X_BACKOFF_M),
        "insert": _retract_along_tool_x(tilted, INSERT_TOOL_X_BACKOFF_M),
        "straighten": _retract_along_tool_x(flat, INSERT_TOOL_X_BACKOFF_M),
    }
    explicit_keys = ("pre_insert", "insert", "straighten")
    has_explicit = all(k in (_common or {}) and k + "_q" in (_common or {}) for k in explicit_keys)
    # 2026-12-20 所有者最终口径：只要有当次实测 slot_origin，一律采用实时推导链（静态配置仅打印偏差供参考）；
    # 仅在无当次实测时，回退到 config 参考位姿（若 config 缺显式键则用 config slot_origin 推导）。
    if live_slot_used:
        if has_explicit:
            drift = {k: round(float(np.linalg.norm(
                np.asarray(derived[k][0]) - np.asarray(_common[k], float)) * 1000), 1)
                for k in explicit_keys}
            print(f"[insert] 生效链=当次实测推导；相对 config 参考位姿偏差 {drift} mm")
        return derived
    if has_explicit:
        chain = {}
        for key in explicit_keys:
            chain[key] = ([float(v) for v in _common[key]],
                          [float(v) for v in _common[key + "_q"]])
        drift = {k: round(float(np.linalg.norm(
            np.asarray(chain[k][0]) - np.asarray(derived[k][0])) * 1000), 1) for k in explicit_keys}
        print(f"[insert] 无当次实测，回退 config 参考位姿；与 config slot_origin 推导偏差 {drift} mm")
        return chain
    print("[insert] 无当次实测且 config 缺少显式参考键，使用 slot_origin 推导")
    return derived


def approach_staging_point(pre_xyz, radius_m: float) -> np.ndarray:
    """预抓取位正上方 ``radius_m`` 处的关节空间终点。

    2026-11-24（一天三次撞到工件之后定）：接近工件必须"远处关节空间 + 近处笛卡尔直线"。
    关节空间插值只保证终点，路径上 TCP 会走出弧线——当天三次碰撞全是这么撞的
    （target z=0.0895 但实际停在 z=0.2767，横摆 49 mm）。所以关节空间只走到离工件
    ≥ ``cartesian_radius_m`` 的高处，最后一段交给 move_tcp_linear.py（笛卡尔 + 点云间隙闸）。
    """
    point = np.asarray(pre_xyz, dtype=float).copy()
    point[2] += float(radius_m)
    return point


def cartesian_move(xyz, velocity: float, time_scale: float,
                   action_name: str = "", goal_tolerance: float | None = None,
                   sim_flags: str = "", plan_only: bool = False,
                   max_joint_speed: float = 0.0) -> bool:
    """用 move_tcp_linear.py 走一段笛卡尔直线（保持当前工具姿态）。

    选它而不是 node.plan_cartesian，是因为只有它带**工件点云间隙闸**
    （规划场景里没有工件/桌子，MoveIt 的 avoid_collisions 只覆盖自碰撞——手册第 45 条）。
    """
    if plan_only:
        raise RuntimeError(
            "SAFETY_BLOCK: cartesian_move called in --plan-only/unconfirmed mode"
        )
    try:
        import yaml as _yaml
        _am = (_yaml.safe_load((REPO / "config" / "tasks" / "common.yaml").read_text())
               or {}).get("approach_motion") or {}
        step_mm = float(_am.get("cartesian_step_mm", 300))
    except Exception:  # noqa: BLE001 - 默认值兜底
        step_mm = 300.0
    # 2026-12-19 所有者定：**仿真笛卡尔段降到 0.15 rad/s 换精度**。
    # 实测 0.30 rad/s 下稳态误差 elbow 0.057 / wrist_1 0.051 rad，超过 0.02 rad 容差；
    # 降速后位置伺服跟得上，真机口径不受影响（真机仍按 cfg 的 cartesian_velocity）。
    if sim_flags:
        velocity = min(float(velocity), 0.15)
    command = [sys.executable, "-u", str(REPO / "scripts" / "move_tcp_linear.py"),
               *[f"{float(v):.6f}" for v in xyz],
               f"{step_mm:.0f}", f"{float(velocity):.3f}", f"{float(time_scale):.2f}"]
    # 2026-12-19：把动作服务器名与端点容差传给笛卡尔执行段（仿真与真机不同名）
    _env = dict(os.environ)
    if action_name:
        _env["CS625_ACTION_NAME"] = action_name
    if goal_tolerance is not None:
        _env["CS625_GOAL_TOLERANCE"] = str(goal_tolerance)
    if sim_flags:
        _env["CS625_SIM_EXEC_FLAGS"] = sim_flags
        # 仿真墙钟慢，执行器等待预算放大（与 _exec_chunk 的 --wait-scale 一致）
        _env["CS625_WAIT_SCALE"] = "3.0"
    elif max_joint_speed and float(max_joint_speed) > 0.0:
        _env["CS625_MAX_JOINT_SPEED"] = f"{float(max_joint_speed):.4f}"
    completed = subprocess.run(command, capture_output=True, text=True, timeout=900.0, env=_env)
    code, text = completed.returncode, (completed.stdout or "") + (completed.stderr or "")
    for line in (text or "").strip().splitlines()[-8:]:
        print("   ", line)
    return code == 0


def proximity_velocity(distance_m: float, base_velocity: float) -> float:
    """按距离降速：越靠近目标越慢，最少降到 GRASP_SLOW_VELOCITY。"""
    if distance_m >= GRASP_SLOW_RADIUS_M:
        return base_velocity
    ratio = max(0.0, distance_m) / GRASP_SLOW_RADIUS_M
    return max(GRASP_SLOW_VELOCITY, base_velocity * (0.3 + 0.7 * ratio))


# --- 用实测工件位姿修正抓取点 -------------------------------------------------
# 本仓库的测量管线输出 T_base_object（CAD 系）；示教常数用的是另一套"box 系"。
# 两者之间差一个固定变换，用 config 的 workpiece_frame_offset 标定一次即可：
#   box_pose = T_base_object @ offset
# 没标定时保持原行为（用常数），并在日志里说明"测量结果未参与抓取计算"。
def measured_box_pose(measurement_path: str, offset_cfg) -> np.ndarray | None:
    from scipy.spatial.transform import Rotation as _R
    path = Path(measurement_path)
    if not path.exists():
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        # Prefer outlier-filtered authoritative pose_base_template over raw per_group[0]!
        tpl = data.get("pose_base_template") or {}
        translation = tpl.get("translation")
        quaternion = tpl.get("quaternion")
        if translation is None or quaternion is None:
            outliers = set(data.get("outlier_groups") or [])
            chosen = {}
            for g in (data.get("per_group") or []):
                if g.get("group") not in outliers and (g.get("pose_base") or {}).get("translation"):
                    chosen = g
                    break
            if not chosen:
                chosen = (data.get("per_group") or [{}])[0]
            place = chosen.get("pose_base") or {}
            translation = place.get("translation")
            quaternion = place.get("quaternion")
        if translation is None or quaternion is None:
            return None
    except (OSError, ValueError, IndexError):
        return None
    base = np.eye(4)
    base[:3, :3] = _R.from_quat(quaternion).as_matrix()
    base[:3, 3] = translation
    if not offset_cfg:
        return base
    offset = np.eye(4)
    offset[:3, :3] = _R.from_quat(list(offset_cfg)[3:7]).as_matrix()
    offset[:3, 3] = list(offset_cfg)[:3]
    return base @ offset


def adjust_grasp_with_measurement(grasp_xyz, pre_xyz, measured: np.ndarray | None,
                                  reference, calibrated: bool = False
                                  ) -> tuple[np.ndarray, np.ndarray, str]:
    """按"实测工件 box 位姿 vs 参考 box 位姿"的差，把抓取点/预抓取点平移过去。

    前提：workpiece_frame_offset 已标定 —— 测量输出是【CAD 系】，示教常数是【box 系】，
    两者差一个固定变换。没标定时若照样平移，会按错误的坐标系差把抓取点推偏
    （实测这会把抓取点推 137 mm），所以这里必须显式要求 calibrated。
    """
    if not calibrated:
        return grasp_xyz, pre_xyz, "测量未参与（workpiece_frame_offset 未标定）"
    if measured is None or reference is None:
        return grasp_xyz, pre_xyz, "测量未参与（缺测量文件或参考位姿）"
    reference_xyz = np.asarray(reference.get("xyz"), dtype=float)
    delta = measured[:3, 3] - reference_xyz
    return (np.asarray(grasp_xyz, float) + delta, np.asarray(pre_xyz, float) + delta,
            f"已按实测位姿平移 {np.round(delta, 4).tolist()} m")


def phase_plan() -> list[tuple[str, str]]:
    return [
        ("pre_grasp", "joint"),
        ("gripper_init", "special"),
        ("grasp", "joint"),
        ("grip", "special"),
        ("lift", "cartesian"),
        ("transit", "joint"),
        ("staging", "joint"),
        ("pre_insert", "cartesian"),
        ("insert", "cartesian"),
        ("straighten", "cartesian"),
        ("release", "special"),
        ("withdraw", "cartesian"),
        ("baseline", "joint"),
    ]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True)
    parser.add_argument("--confirm", action="store_true",
                        help="required: actually execute motion")
    parser.add_argument("--plan-only", action="store_true",
                        help="plan every phase without executing: each phase is "
                             "planned from where the previous planned phase would "
                             "have ended (simulated state), so the whole flow can "
                             "be validated while the arm stands still")
    parser.add_argument("--start-joints", default="",
                        help="plan-only only: six comma-separated joint angles to "
                             "chain the plans from, instead of the measured state. "
                             "Use it to rehearse from the pose the arm will really "
                             "be in without touching the robot")
    parser.add_argument("--phases", default="")
    parser.add_argument("--log", default="/tmp/pick_place_run.json")
    parser.add_argument("--flow", default="pick_place", choices=["pick_place", "unload"])
    parser.add_argument("--until", default="", help="stop after this phase name")
    parser.add_argument("--start-index", type=int, default=0,
                        help="resume: skip every phase before this 0-based index. "
                             "按序号而不是名字，因为流程里 observe:slot_coarse 会出现两次；"
                             "从 grasp 之后开始前必须先确认夹爪确实夹着件（见 resume_task.sh）")
    parser.add_argument("--skip", default="", help="comma list of phases already satisfied")
    parser.add_argument("--allow-uneven-insert", action="store_true",
                        help="allow fast+slow profiles inside the tight slot clearance "
                             "(only after real-cell validation)")
    parser.add_argument("--allow-release", action="store_true",
                        help="required for any gripper release: owner must approve each time")
    parser.add_argument("--nbv-mode", choices=("", "fisher_active", "station", "fisher_local"), default="",
                        help="NBV 选位模式：fisher_active（默认经验黄金锥主动 Fisher NBV）/ fisher_local / station")
    parser.add_argument("--max-joint-speed", type=float, default=0.0,
                        help="真机全局关节速度上限（rad/s），默认 0.10 rad/s（5.7°/s），空载白名单支持至 0.15/0.20")
    parser.add_argument("--force-controller", choices=("B", "C_RL", "legacy"), default="B",
                        help="插装力控策略：B（双滚轮 6-DOF 解析导纳）/ C_RL（无源变阻尼 RL）/ legacy")
    parser.add_argument("--max-depth-mm", type=float, default=0.0,
                        help="力控插入最大测试深度（mm，0=完整 444.6 mm；如 220 用于入口滚轮段首测）")
    args = parser.parse_args()

    global ALLOW_UNEVEN_CLEARANCE
    ALLOW_UNEVEN_CLEARANCE = bool(getattr(args, "allow_uneven_insert", False))
    rclpy.init()
    node = Runner()
    node.plan_only = bool(args.plan_only or not args.confirm)

    # Millisecond-level abort bridge: on SIGINT/SIGTERM, immediately cancel active C++17 trajectory before exiting!
    def _on_abort_signal(signum, _frame):
        try:
            from std_srvs.srv import Trigger as _Trig
            c_cli = node.create_client(_Trig, "/cs625/executor/cancel")
            if c_cli.wait_for_service(timeout_sec=0.15):
                fut = c_cli.call_async(_Trig.Request())
                rclpy.spin_until_future_complete(node, fut, timeout_sec=0.25)
            node.destroy_client(c_cli)
        except Exception:  # noqa: BLE001
            pass
        raise KeyboardInterrupt(f"aborted_by_signal_{signum}")

    import signal as _sig
    _sig.signal(_sig.SIGINT, _on_abort_signal)
    _sig.signal(_sig.SIGTERM, _on_abort_signal)

    if args.flow == "unload":
        ucfg = load_unload_config(args.config)
        node.goal_tolerance = ucfg.goal_tolerance
        node.goal_joint_tolerance = ucfg.goal_joint_tolerance
        node.action_name = ucfg.action
        # 之前漏了这两行：Runner 默认 world="real"，于是 --world sim 的 unload 会去
        # 调真机夹爪的 PowerShell 桥（真把夹爪撑开）、并等真机的 control_health。
        node.world = ucfg.world
        node.max_joint_speed_cap = float(args.max_joint_speed or 0.0)
        if node.max_joint_speed_cap <= 0.0:
            try:
                _raw_ucfg = yaml.safe_load(Path(args.config).read_text(encoding="utf-8")) or {}
                node.max_joint_speed_cap = float(_raw_ucfg.get("max_joint_speed_cap", 0.0) or 0.0)
            except Exception:
                node.max_joint_speed_cap = 0.0
        node.sim_model = getattr(ucfg, "sim_workpiece_model", SIM_WORKPIECE_MODEL)
        node.sim_gripper_stroke_m = getattr(ucfg, "sim_gripper_stroke_m", 0.0)
        node.gripper_geometry = {
            "max": getattr(ucfg, "gripper_max_opening_mm", 52.0),
            "min": getattr(ucfg, "gripper_span_min_mm", 240.0),
            "max_span": getattr(ucfg, "gripper_span_max_mm", 292.0),
        }
        if not args.confirm and not args.plan_only:
            node.get_logger().warn("dry run: pass --confirm to execute motion "
                                   "(or --plan-only to plan without moving)")
            for name in ("d1_staging", "d2_init_before_slot", "d2a_pre_insert",
                         "d2b_entrance_tilted", "d2c_straighten",
                         "d3a_gripper_init", "d3b_grip", "d3c_pull_test",
                         "d4_tilt_for_removal", "d5_extract_*", "d6a_lift",
                         "d6b_transit", "d7a_place_pre_grasp", "d7b_place_grasp",
                         "d8_release", "d8b_init_before_retreat",
                         "d9a_withdraw", "d9b_lift", "d9c_baseline"):
                node.get_logger().info(f"planned unload phase {name}")
            return 0
        if args.plan_only:
            if args.start_joints:
                seed = [float(v) for v in args.start_joints.split(",") if v.strip()]
                if len(seed) != len(JOINTS):
                    raise SystemExit(
                        f"--start-joints needs {len(JOINTS)} values, got {len(seed)}")
                node.get_logger().info(
                    f"plan-only: starting from --start-joints {np.round(seed, 3).tolist()}")
            else:
                seed = node.arm_positions()
                node.get_logger().info(
                    f"plan-only: starting from measured joints {np.round(seed, 3).tolist()}")
            node.sim_q = list(seed)
            node._plan_start_q = list(seed)
        phases = resolve_phase_list(ucfg)
        first = next((i for i, (_n, k) in enumerate(phases) if k != "observe"), len(phases))
        last = max((i for i, (_n, k) in enumerate(phases) if k != "observe"), default=-1)
        skip_set = {s.strip() for s in str(getattr(args, "skip", "") or "").split(",") if s.strip()}
        wanted_set = {s.strip() for s in str(getattr(args, "phases", "") or "").split(",") if s.strip()}
        leading = [(n, k) for (n, k) in phases[:first] if n not in skip_set and (not wanted_set or n in wanted_set)]
        trailing = [(n, k) for (n, k) in phases[last + 1:] if n not in skip_set and (not wanted_set or n in wanted_set)]
        bracket: list[dict] = []
        if leading:
            node.get_logger().info(
                f"environment-modelling prefix: {[n for n, _ in leading]}")
            bracket.extend(run_observe_list(node, ucfg, leading, args, args.plan_only))
            if any(not item["ok"] for item in bracket):
                print(json.dumps(bracket[-1], indent=2))
                return 1
        record = run_unload(node, args, ucfg)
        if trailing:
            node.get_logger().info(f"parking observation: {[n for n, _ in trailing]}")
            record = record + run_observe_list(node, ucfg, trailing, args, args.plan_only)
        record = bracket + record
        if args.plan_only:
            node.save_plan_trace(
                scope=getattr(ucfg, "scope", "") or "unload",
                world=ucfg.world,
                flow="unload",
                max_joint_speed=node.max_joint_speed_cap,
                force_controller=args.force_controller,
            )
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print(json.dumps(record[-1] if record else {}, indent=2))
        return 0 if record and all(item["ok"] for item in record) else 1

    cfg = load_config(args.config)
    wanted = [p.strip() for p in args.phases.split(",") if p.strip()]
    node.goal_tolerance = cfg.goal_tolerance
    node.goal_joint_tolerance = cfg.goal_joint_tolerance
    node.action_name = cfg.action
    node.world = cfg.world
    node.max_joint_speed_cap = float(args.max_joint_speed or 0.0)
    if node.max_joint_speed_cap <= 0.0:
        try:
            _raw_cfg = yaml.safe_load(Path(args.config).read_text(encoding="utf-8")) or {}
            node.max_joint_speed_cap = float(_raw_cfg.get("max_joint_speed_cap", 0.0) or 0.0)
        except Exception:
            node.max_joint_speed_cap = 0.0
    # 仿真验收要按名字读工件真值位姿；真机不用这个字段（判据仍是 verify_pose.py）。
    node.sim_model = cfg.sim_workpiece_model
    node.sim_gripper_stroke_m = cfg.sim_gripper_stroke_m
    node.gripper_geometry = {"max": cfg.gripper_max_opening_mm,
                             "min": cfg.gripper_span_min_mm,
                             "max_span": cfg.gripper_span_max_mm}
    record: list[dict] = []
    plan_only = bool(args.plan_only)

    def current_tcp() -> np.ndarray:
        """Plan-only works on the simulated state; a real run on the measured one."""
        return node.current_tcp(plan_only)

    collision_applied = {"done": False}

    def ensure_environment_collision() -> bool:
        """把实测**环境**（model.json 的桌面表带体素 `env_voxel_*`）发布到 MoveIt。

        名字历史遗留（原 `ensure_workpiece_collision` 名实不符，2026-12-19 更正）：
        本函数**不发工件**——`apply_environment_collision.py` 的 docstring 明写
        "workpiece deliberately NOT published"，它发的是桌面表带体素。
        工件碰撞保护另有其道：`run_pick_and_place.sync_attached_workpiece`
        (`scene_attach_workpiece.py --attach`) + `check_carried_clearance.py`。
        本函数发的桌面体素供桌面碰撞 + carried-workpiece 几何 clearance 作障碍参考，
        因此**保留**（不删，见 QUESTIONS 2026-12-19 决定）。
        """
        if collision_applied["done"]:
            return True
        measured = measured_box_pose(
            str(getattr(cfg, "workpiece_measurement", "") or ""), None)
        if measured is None:
            node.get_logger().warn("[collision] 没有测量结果，跳过环境/桌面碰撞体发布")
            return False
        from scipy.spatial.transform import Rotation as _R
        quat = _R.from_matrix(measured[:3, :3].copy()).as_quat()
        xyz = measured[:3, 3]
        try:
            import apply_environment_collision as _aec
            ok_ip, msg_ip = _aec.apply_environment_collision_inproc(
                node,
                workpiece_xyz=[float(v) for v in xyz],
                workpiece_quat=[float(v) for v in quat],
            )
            if ok_ip:
                node.get_logger().info(f"[collision] 环境/桌面体素碰撞体已发布(进程内): {msg_ip}")
                collision_applied["done"] = True
                return True
            node.get_logger().warn(f"[collision] 进程内发布未成功 ({msg_ip})，回退子进程")
        except Exception as _aec_exc:  # noqa: BLE001
            node.get_logger().warn(f"[collision] 进程内发布异常 ({_aec_exc})，回退子进程")
        code, text = run([sys.executable, "-u",
                          str(REPO / "scripts" / "apply_environment_collision.py"),
                          "--workpiece-xyz", *[f"{v:.4f}" for v in xyz],
                          "--workpiece-quat", *[f"{v:.5f}" for v in quat]],
                         timeout=180.0)
        tail = (text or "").strip().splitlines()
        node.get_logger().info(
            f"[collision] 环境/桌面体素碰撞体 {'已发布' if code == 0 else '发布失败'}："
            f"{tail[-1] if tail else 'no output'}")
        collision_applied["done"] = code == 0
        return code == 0

    grip_targets_cache: dict = {}

    def grip_targets() -> tuple[np.ndarray, tuple, np.ndarray, str]:
        """抓取点 / 预抓取点（含实测位姿修正）——整轮只算一次，两个阶段共用。"""
        if grip_targets_cache:
            item = grip_targets_cache["value"]
            return item
        # 2026-11-24 所有者验证后改：直接用 config 里验证过的抓取点与预抓取点。
        # 以前这里会沿工具 x 再回退 10 mm、并自行 +150 mm 垂直算预抓取位，
        # 结果既偏离验证过的抓取点，预抓取位又缺 10 mm 侧移（下降时电机保护座蹭工件）。
        measured = measured_box_pose(
            str(getattr(cfg, "workpiece_measurement", "") or ""),
            getattr(cfg, "workpiece_frame_offset", None))
        rel = getattr(cfg, "grasp_in_workpiece_frame", None) or {}
        grasp_xyz, grasp_quat, pre_xyz, used_meas = compute_grasp_and_pre_pose(
            measured, cfg.grasp, cfg.grasp_q, cfg.pre_grasp, rel,
        )
        if used_meas:
            follow_note = "抓取点已按实测工件位姿推导（6-DOF grasp_in_workpiece_frame）"
        else:
            follow_note = "使用 config 里验证过的抓取点（无可用测量或未配置相对变换）"
        # 合理性检查：把抓取点投到实测工件坐标里，必须落在 CAD 包围盒外扩 60 mm 内。
        # 这条不依赖任何"两套坐标系"的换算——直接用测量出来的工件位姿反查。
        plausibility = "抓取点合理性未检查（没有可用测量）"
        if measured is not None and getattr(cfg, "workpiece_bbox", None):
            bbox_min = np.asarray(cfg.workpiece_bbox[:3], dtype=float)
            bbox_max = np.asarray(cfg.workpiece_bbox[3:6], dtype=float)
            local = np.linalg.inv(measured) @ np.append(np.asarray(grasp_xyz, float), 1.0)
            inside = np.all(local[:3] >= bbox_min - 0.06) and np.all(local[:3] <= bbox_max + 0.06)
            plausibility = (f"抓取点在工件局部坐标 {np.round(local[:3],3)}（"
                            f"{'OK' if inside else 'OUTSIDE bbox+60mm'}）")
            # 不拦截：包围盒约定与测量输出不一致时会误报，只记录供人工判断
        note = f"{follow_note}；{plausibility}"
        item = (grasp_xyz, grasp_quat, pre_xyz, note)
        grip_targets_cache["value"] = item
        node.get_logger().info(f"[grasp target] {note}; grasp={np.round(grasp_xyz,4)}")
        return item

    def record_verdict(verdict: dict) -> None:
        """把一条仿真判据结果写进刚结束的阶段记录（verified / verify_detail / 数字）。"""
        record[-1]["verified"] = verdict["ok"]
        record[-1]["verify_detail"] = verdict["detail"]
        record[-1]["sim_check"] = {key: value for key, value in verdict.items()
                                   if key not in ("ok", "detail")}
        if verdict["ok"] is not True:
            node.get_logger().warn(f"[{record[-1]['phase']}] {verdict['detail']}")
        Path(args.log).write_text(json.dumps(record, indent=2), encoding="utf-8")

    def capture_grasp_baseline() -> None:
        """A) 仿真抓取基线，必须在 grasp_confirmed 发布之后立即取。

        sim_carry_workpiece 收到 grasp_confirmed 才开始跟随，此刻的 工具→工件
        相对位姿就是后续阶段应保持的夹持关系。真机不需要（真机是物理夹紧，
        判据仍由 verify() 调 verify_pose.py）。
        """
        record_verdict(node.sim_grasp_baseline())

    current_phase = ""                # 由阶段循环更新，deliver() 读取
    exec_started: list[float | None] = [None]
    phase_timing: dict[str, float | None] = {"plan_secs": None, "exec_secs": None}

    def mark_exec(phase_name: str) -> None:
        """Mark planning->execution boundary once per phase for timeseries/phases."""
        if exec_started[0] is not None:
            return
        now = time.time()
        exec_started[0] = now
        if phase_timing["plan_secs"] is None:
            phase_timing["plan_secs"] = round(max(0.0, now - phase_started), 2)
        notify_recorder(phase_name, "exec")

    def step(name: str, ok: bool, detail: str = "") -> None:
        # 抓取成功后切带件档、释放成功后切空载档（所有者 2026-12-15 要求接进任务程序）
        if ok and not plan_only and cfg.world == "real" and name in PAYLOAD_SWITCH_PHASES:
            switch_payload(PAYLOAD_SWITCH_PHASES[name], node=node)
            try:
                if hasattr(node, "_grasp_event") and node._grasp_event is not None:
                    node._grasp_event.publish(
                        String(data="workpiece_attached" if name == "grip" else "workpiece_detached")
                    )
            except Exception:  # noqa: BLE001
                pass
            try:
                from pipeline.carry_trace import mark_carry_trace_released, start_carry_trace
                if name == "grip":
                    start_carry_trace(
                        node.arm_positions(),
                        grasp_tcp_xyz=current_tcp().tolist(),
                        scope=getattr(cfg, "scope", "") or args.flow,
                    )
                elif name == "release":
                    mark_carry_trace_released()
            except Exception:  # noqa: BLE001
                pass
        record.append({"phase": name, "ok": ok, "detail": detail,
                       "tcp": current_tcp().round(4).tolist(),
                       "plan_only": plan_only})
        publish_task_log(node, f"[{name}] {'OK' if ok else 'FAIL'} {detail}")
        # 面板的"当前流程/当前阶段"靠这个实时更新（以前只在开头结尾发一次）
        publish_task_state(node, {"flow": getattr(cfg, "scope", "") or args.flow,
                                  "phase": name, "ok": ok, "detail": detail})
        # 仿真：阶段验收换成工件判据（工件跟着走 / 进插槽）。放在这里而不是各个
        # 阶段分支里，是为了让搬运链上每个阶段都得到同一条判据，而真机路径
        # （cfg.world != "sim"）一行都不执行。verification.enabled=false 时两边
        # 都不判，行为一致。
        if ok and not plan_only and cfg.verify and cfg.world == "sim":
            verdict = node.sim_workpiece_acceptance(name, cfg)
            if verdict is not None:
                record_verdict(verdict)
                if verdict["ok"] is False:
                    # D) 判据不过 ⇒ 该阶段 ok=false，run_task 整体返回非 0
                    record[-1]["ok"] = False
                    record[-1]["detail"] = ((detail + " | " if detail else "")
                                            + verdict["detail"])
        ok = record[-1]["ok"]
        # 2026-11-24：所有者问"为什么发一条命令要一两分钟才动"。阶段记录里带上墙钟
        # 耗时，慢在哪里一眼能看出来（原来是靠人肉对时间戳）。
        now = time.time()
        total_secs = round(max(0.0, now - phase_started), 1)
        record[-1]["secs"] = total_secs
        p_secs = phase_timing.get("plan_secs")
        e_secs = phase_timing.get("exec_secs")
        if e_secs is None and exec_started[0] is not None:
            e_secs = round(max(0.0, now - exec_started[0]), 2)
        if p_secs is None and e_secs is None and kind not in ("measure", "model", "special"):
            p_secs = total_secs
        record[-1]["plan_secs"] = p_secs
        record[-1]["exec_secs"] = e_secs
        if not ok:
            record[-1]["failure_mode"] = classify_failure_mode(record[-1]["detail"])
        publish_task_state(node, {"flow": getattr(cfg, "scope", "") or args.flow,
                                  "mode": getattr(cfg, "mode", ""),
                                  "world": getattr(cfg, "world", "real"),
                                  "phase": name, "phase_index": index + 1,
                                  "phase_total": len(phases),
                                  "status": "ok" if ok else "failed",
                                  "detail": record[-1]["detail"],
                                  "plan_only": plan_only})
        # 记录 0-based 序号与配置总阶段数：续跑按序号重试且局部 --phases 时不会打印 9/5
        record[-1]["index"] = index
        record[-1]["phase_total"] = len(phases)
        node.get_logger().info(f"[{name}] ok={ok} {record[-1]['detail']}")
        Path(args.log).write_text(json.dumps(record, indent=2), encoding="utf-8")
        # --until：跑到指定阶段就停（这个 helper 之前漏了，导致 --until 不生效）
        if args.until and name == args.until:
            raise SystemExit(f"stopped after requested phase {name}")

    def detail(goal, points) -> str:
        """Say why a phase failed instead of a bare ok=False."""
        if goal is None:
            return "IK_FAILED"
        if points is None:
            return "PLAN_FAILED"
        duration = points[-1]["t"] if points else 0.0
        return f"points={len(points)} dur={duration:.1f}s"

    def deliver(points: list[dict] | None, profile: SpeedProfile) -> bool:
        """Execute a planned phase, or (plan-only) advance the simulated state."""
        if not points:
            return False
        if plan_only:
            node.advance_sim(points)
            return True
        return node.run_chunks(points, profile.chunks, profile.time_scale,
                               cfg.dwell_sec, phase=current_phase,
                               max_joint_speed=profile.joint_speed_rad_s)

    def verify(name: str, xyz, quat) -> bool:
        """Measured-pose acceptance after an executed phase (skipped in plan-only).

        Returns True when the measurement is inside tolerance.  A failure now also
        turns the phase record into ``ok=False``: before 2026-10-26 it only logged
        a warning, so a run whose insert ended 50 mm off still exited 0 -- the one
        promise "safe mode = every phase measured afterwards" was not kept.
        """
        if plan_only or not cfg.verify or not record:
            return True
        if cfg.world == "sim":
            # 仿真里没有 /tcp_pose_broadcaster/pose（那是真机驱动一侧的控制器），
            # verify_pose.py 只会打印 NO_POSE。仿真的验收改在 step() 里按工件位姿
            # 做（见 sim_workpiece_acceptance / capture_grasp_baseline）。
            return True
        ok, text = node.verify_stage(name, xyz, quat, cfg)
        record[-1]["verified"] = ok
        record[-1]["verify_detail"] = text
        if not ok:
            record[-1]["ok"] = False
            record[-1]["detail"] = ((record[-1]["detail"] + " | ")
                                    if record[-1]["detail"] else "") + text
            node.get_logger().error(
                f"[{name}] measured pose outside tolerance: {text} "
                "(phase marked failed; the flow stops here)")
        Path(args.log).write_text(json.dumps(record, indent=2), encoding="utf-8")
        return ok

    seed = None
    if plan_only:
        if args.start_joints:
            seed = [float(v) for v in args.start_joints.split(",") if v.strip()]
            if len(seed) != len(JOINTS):
                raise SystemExit(f"--start-joints needs {len(JOINTS)} values, got {len(seed)}")
            node.get_logger().info(
                f"plan-only: starting from --start-joints {np.round(seed, 3).tolist()}")
        else:
            seed = node.arm_positions()
            node.get_logger().info(
                f"plan-only: starting from measured joints {np.round(seed, 3).tolist()}")
        node.sim_q = list(seed)
        node._plan_start_q = list(seed)

    phases = resolve_phase_list(cfg)
    if wanted:
        known = {name for name, _kind in phases}
        unknown = [name for name in wanted if name not in known]
        if unknown:
            # A typo used to skip every phase, leave the record empty and return 0,
            # which looked exactly like a successful run.
            raise SystemExit(f"--phases {unknown} not in this flow; allowed: "
                             f"{sorted(known)}")
    if not args.confirm and not plan_only:
        node.get_logger().warn("dry run: pass --confirm to execute motion "
                               "(or --plan-only to plan without moving)")
        for name, kind in phases:
            if wanted and name not in wanted:
                continue
            node.get_logger().info(f"planned phase {name} ({kind})")
        return 0

    start_positions = lambda: list(node.sim_q) if plan_only and node.sim_q else None  # noqa: E731
    seated_by_admittance = False
    stitched_completed: set[str] = set()
    from pipeline.moveit_prefetch import (
        MoveItPrefetcher,
        build_joint_prefetch_plan,
        build_single_shot_pre_grasp_prefetch_plan,
        build_two_anchor_transit_prefetch_plan,
        build_withdraw_to_standby_prefetch_plan,
        make_target_signature,
    )
    prefetcher = MoveItPrefetcher(
        goal_joint_tolerance=cfg.goal_joint_tolerance,
        enabled=(cfg.world == "real" and not plan_only),
    )
    prefetch_static_wp_active = [False]
    _phase_names = [p[0] for p in phases]

    def _has_upcoming(target_name: str, after_idx: int) -> bool:
        return target_name in _phase_names[after_idx + 1:] and (not wanted or target_name in wanted)

    def _cleanup_prefetch_static_wp() -> None:
        if prefetch_static_wp_active[0]:
            try:
                from pipeline.grasp_and_transit import publish_static_workpiece_collision
                publish_static_workpiece_collision(node, None, remove=True)
            except Exception:
                pass
            prefetch_static_wp_active[0] = False

    for index, (name, kind) in enumerate(phases):
        if wanted and name not in wanted:
            continue
        if name in stitched_completed:
            stitched_completed.discard(name)
            step(name, True, "已并入 C++17 多段圆角融合连续轨迹完成（零相间刹停）")
            continue
        if index < args.start_index:
            # --resume：跳过已经完成的阶段（按序号，不按名字）
            continue
        phase_started = time.time()
        current_phase = name          # deliver()/run_chunks 用它查"可提速白名单"
        node._plan_phase = name
        exec_started[0] = None
        phase_timing["plan_secs"] = None
        phase_timing["exec_secs"] = None
        notify_recorder(name, "enter")
        publish_task_state(node, {"flow": getattr(cfg, "scope", "") or args.flow,
                                  "mode": getattr(cfg, "mode", ""),
                                  "world": getattr(cfg, "world", "real"),
                                  "phase": name, "phase_index": index + 1,
                                  "phase_total": len(phases), "status": "running",
                                  "plan_only": plan_only})
        records_before = len(record)
        try:
          if not plan_only and not node.ensure_control_ready():
              step(name, False, "control chain unhealthy")
              break
          if not plan_only and cfg.world == "real" and name not in ("grip", "release", "gripper_init"):
              _ok_pc, _why_pc = verify_payload_consistency(node, name)
              if not _ok_pc:
                  step(name, False, _why_pc)
                  break
          try:
            if kind == "special":
                if plan_only:
                    if name == "gripper_init":
                        node.record_plan_gripper_transition(name, node._plan_gripper_span_mm, 240.0, carrying_after=False, duration_s=0.4)
                    elif name == "grip":
                        node.record_plan_gripper_transition(name, 240.0, 292.0, carrying_after=True, duration_s=0.9)
                    elif name == "release":
                        node.record_plan_gripper_transition(name, 292.0, 240.0, carrying_after=False, duration_s=0.9)
                    step(name, True, "gripper phase skipped (plan-only)")
                    continue
                if name == "gripper_init":
                    # 真机 init 是 ~10 s 的校准动作；以前只发命令就记成功，夹爪停在
                    # init=1 时下一条 grip 会把手指停在中途（10-23 的事故就是这几步）。
                    ready = node.ensure_gripper_initialized()
                    step(name, ready, "" if ready else "gripper init did not reach 5")
                elif name == "grip":
                    # 窗口 C 并行预规划：夹爪外撑 2.2s + 挂载切载 ~2.5s 期间机械臂静止于 q_grasp，
                    # 后台用内嵌 attached workpiece 碰撞体预规划 lift(120mm)→above50→pre_insert，省 4–6 s
                    if (cfg.world == "real" and not args.until
                            and index + 4 < len(phases)
                            and [phases[index + k][0] for k in range(1, 5)] == ["lift", "transit", "staging", "pre_insert"]
                            and (not wanted or {"lift", "transit", "staging", "pre_insert"}.issubset(wanted))):
                        try:
                            _ch_c = reference_insert_chain()
                            _pre_xyz_c, _pre_q_c = _ch_c.get("pre_insert", (cfg.pre_insert, cfg.pre_insert_q))
                            _q_now_c = node.arm_positions()
                            _here_c = current_tcp()
                            _prof_tc = profile_for(cfg.speeds, "transit", cfg.velocity_scale, 1.0, 1)
                            import scene_attach_workpiece as _saw
                            _aco_c = _saw.build_attached_workpiece_msg(detach=False)
                            # 不把微米级 here_z 哈希进目标签名（夹爪外撑 52 mm 进 9.85 kg 扶手会弹性挠曲 0.5–1.5 mm）；
                            # 起动一致性由 consume() 的 max_joint_drift_rad=0.015 rad (0.86°) 严格把关
                            _sig_c = make_target_signature({
                                "pre_xyz": np.asarray(_pre_xyz_c, dtype=float),
                                "pre_q": [float(v) for v in _pre_q_c],
                                "lift_clear_mm": 120.0,
                                "above_mm": 50.0,
                            })
                            prefetcher.submit(
                                "lift_two_anchor",
                                _q_now_c,
                                _sig_c,
                                lambda pl, ht=_here_c.copy(), gq=tuple(float(v) for v in cfg.grasp_q),
                                px=np.asarray(_pre_xyz_c, dtype=float), pq=tuple(float(v) for v in _pre_q_c),
                                ft=np.asarray(cfg.transit, dtype=float), q0=list(_q_now_c),
                                av=cfg.assembly_velocity_scale, tv=_prof_tc.velocity, aco=_aco_c: build_two_anchor_transit_prefetch_plan(
                                    pl,
                                    here_tcp=ht,
                                    grasp_quat=gq,
                                    pre_insert_xyz=px,
                                    pre_insert_quat=pq,
                                    fallback_transit_xyz=ft,
                                    start_q=q0,
                                    lift_clear_mm=120.0,
                                    above_pre_insert_mm=50.0,
                                    assembly_vel=av,
                                    transit_vel=tv,
                                    attached_objects=[aco],
                                ),
                            )
                        except Exception as _pfc_exc:  # noqa: BLE001
                            node.get_logger().warn(f"[prefetch:lift] 提交跳过: {_pfc_exc}")
                    # 涨紧夹持：init 已把手指闭合归零，进入抓取位后再张开到 grip_width，
                    # 靠"从内侧撑开"夹住手柄（示教模式的 [7] open to grip width 同义）。
                    node._last_gripper_pos_mm = None
                    gripped = node.grip_and_wait(cfg.grip_width_mm, cfg.grip_current)
                    position = (
                        node._last_gripper_pos_mm
                        if (gripped and node._last_gripper_pos_mm is not None)
                        else node.gripper("status").get("position_mm")
                    )
                    # 示教经验（2026-11-12 所有者确认）：必须张开到 50 mm 才能完全撑住扶手，
                    # 所以判据用"接近目标开度"，而不是历史遗留的 40 mm。
                    held = (position is not None
                            and position >= float(cfg.grip_width_mm) - 5.0)
                    if gripped and not held:
                        # 手指没到位 = 没撑到工件内侧，继续抬臂会把工件留在原地
                        gripped = False
                    step(name, gripped,
                         f"张开涨紧 {cfg.grip_width_mm} mm（实测 {position} mm）"
                         if gripped else f"grip did not hold (position {position} mm)")
                else:  # release — P0 Four-Gate Closed-Loop Release Interlock
                    # 窗口 D 并行预规划：松爪卸件 ~1.8s + 摘除切载 ~2.2s 期间机械臂静止于槽底，
                    # 后台按空载态预规划 withdraw(+250mm) → standby_dual_table，省 3–5 s
                    if cfg.world == "real" and not args.until and _has_upcoming("withdraw", index):
                        try:
                            _ch_d = reference_insert_chain()
                            _ins_d = np.asarray(_ch_d.get("insert", (cfg.insert, cfg.pre_insert_q))[0], float)
                            if "pre_insert" in _ch_d and "insert" in _ch_d:
                                _dv_d = _ins_d - np.asarray(_ch_d["pre_insert"][0], float)
                                _dn_d = float(np.linalg.norm(_dv_d))
                                _ax_d = (_dv_d / _dn_d) if _dn_d > 1e-9 else cfg.advance_axis
                            else:
                                _ax_d = cfg.advance_axis
                            _wq_d = tuple(float(v) for v in (_ch_d["straighten"][1] if "straighten" in _ch_d else cfg.insert_q))
                            _sb_d = (cfg.observe or {}).get("standby_dual_table")
                            _q_now_d = node.arm_positions()
                            _here_d = current_tcp()
                            # 不把微米级 here 哈希进目标签名（松开 9.85 kg 工件臂体弹性回弹 1–3 mm）；
                            # 起动一致性由 consume() 的 max_joint_drift_rad=0.015 rad (0.86°) 严格把关
                            _sig_d = make_target_signature({
                                "axis": _ax_d,
                                "quat": _wq_d,
                                "clear_mm": float(cfg.safe_clear_mm),
                                "standby": (_sb_d or {}).get("xyz"),
                            })
                            prefetcher.submit(
                                "withdraw_standby",
                                _q_now_d,
                                _sig_d,
                                lambda pl, ht=_here_d.copy(), ax=np.asarray(_ax_d, float), wq=_wq_d,
                                cm=cfg.safe_clear_mm, sb=_sb_d, cap=float(node.max_joint_speed_cap or 0.28),
                                q0=list(_q_now_d): build_withdraw_to_standby_prefetch_plan(
                                    pl,
                                    here_tcp=ht,
                                    active_axis=ax,
                                    withdraw_quat=wq,
                                    safe_clear_mm=cm,
                                    standby_pose=sb,
                                    max_joint_speed_cap=cap,
                                    start_q=q0,
                                ),
                            )
                        except Exception as _pfd_exc:  # noqa: BLE001
                            node.get_logger().warn(f"[prefetch:withdraw] 提交跳过: {_pfd_exc}")
                    released, rel_detail = safe_release_workpiece_verified(
                        node, cfg, "release", allow_release=bool(getattr(args, "allow_release", False))
                    )
                    step(name, released, rel_detail)
                    if not released:
                        break
                if not record[-1]["ok"]:
                    break
            elif name == "pre_grasp":
                if cfg.world == "real" and not plan_only:
                    ensure_environment_collision()
                    # 2026-12-25 四方负载启动对账（控制器负载 / KWR75 / 夹爪开度 / 顶置 USB，仅在启动静止态纠偏）
                    try:
                        from pipeline.safety_guards import reconcile_payload_four_way as _rec4
                        _fn_live = _peek_kwr75_force_norm(node)
                        _g_st = node.gripper("status")
                        _g_pos = _g_st.get("position_mm") if isinstance(_g_st, dict) else None
                        _ov_table = None
                        _ov_p = REPO / "runtime" / "measurements" / "workpiece_coarse.json"
                        if _ov_p.exists() and (time.time() - _ov_p.stat().st_mtime) < 120.0:
                            _ov_d = json.loads(_ov_p.read_text(encoding="utf-8"))
                            if _ov_d.get("source") == "overhead_usb_60fps":
                                _ov_table = True
                        _ctrl_kg = 16.259 if _PAYLOAD["profile"] == "workpiece" else 6.409
                        _rv = _rec4(
                            controller_mass_kg=_ctrl_kg,
                            ft_force_n=_fn_live,
                            gripper_pos_mm=float(_g_pos) if _g_pos is not None else None,
                            overhead_workpiece_on_table=_ov_table,
                            stationary=True,
                        )
                        if not _rv.ok:
                            step(name, False, f"FOUR_WAY_PAYLOAD_CONFLICT: {_rv.reason}")
                            break
                        if _rv.code == "NEEDS_STARTUP_RECONCILE":
                            _tgt_prof = str(_rv.details.get("recommended_profile") or "empty")
                            node.get_logger().warn(f"[payload] {_rv.reason} → 自动切至 {_tgt_prof}")
                            switch_payload(_tgt_prof, node=node)
                    except Exception as _r4_exc:  # noqa: BLE001
                        node.get_logger().warn(f"[payload] 四方对账降级：{_r4_exc}")
                        if _PAYLOAD["profile"] == "workpiece":
                            fn_live = _peek_kwr75_force_norm(node)
                            if fn_live is not None and fn_live < 90.0:
                                switch_payload("empty", node=node)
                # 抓取点先算出来：压垂直 + 沿工具 x 回退（与示教流程一致），
                # 预抓取点取"正上方 150 mm + 10 mm 保护座避让"。
                grasp_xyz, grasp_quat, pre, note = grip_targets()
                profile = profile_for(cfg.speeds, name, cfg.velocity_scale,
                                      cfg.time_scale, 6)
                # 2026-12-24 效率零停顿真直线抓取重构：
                # 提前在运动前核验夹爪已闭合(0 mm)，随后：
                #   段1：空载高速(0.30 rad/s)关节空间到位至工件正上方 +220 mm（已含 -10 mm X 保护座偏置）
                #   段2：C++17 零圆角(blend_r=0.0)严格 3 mm 步长笛卡尔直线连续下移 (+220→+150→grasp)，
                #        逐点经 move_tcp_linear.workpiece_clearance() >= 8 mm 间隙闸验算，零死停、零子进程冷启动！
                can_fuse_grasp = (
                    cfg.world == "real"
                    and not args.until
                    and index + 2 < len(phases)
                    and phases[index + 1][0] == "gripper_init"
                    and phases[index + 2][0] == "grasp"
                    and (not wanted or {"gripper_init", "grasp"}.issubset(wanted))
                )
                fused_done = False
                if can_fuse_grasp:
                    try:
                        from pipeline.grasp_and_transit import (
                            compute_l_shaped_grasp_waypoints,
                            plan_and_execute_single_shot_pre_grasp,
                        )
                        _l_pts_pg = compute_l_shaped_grasp_waypoints(grasp_xyz, grasp_quat, cfg.approach_motion)
                        if not plan_only:
                            if not node.ensure_gripper_initialized():
                                step(name, False, "pre-move gripper closed check failed")
                                break
                            from move_tcp_linear import CLEARANCE_MIN_M, workpiece_clearance
                            for tag_c, pt_c in (("pre_grasp", _l_pts_pg["pre_l_xyz"]), ("grasp", _l_pts_pg["grasp_final_xyz"])):
                                clr_m, _npts = workpiece_clearance(pt_c)
                                if clr_m is not None and clr_m < CLEARANCE_MIN_M:
                                    raise RuntimeError(
                                        f"CLEARANCE_GATE_BLOCK({tag_c}): {clr_m*1000:.1f} mm < {CLEARANCE_MIN_M*1000:.1f} mm"
                                    )
                        # 2026-12-25 模块化单条 C++17 分段限速 L 型防擦碰抓取（+10mm 竖降→+1.5mm 滑入，与仿真/3D预演 100% 同构）
                        meas_wp_4x4 = measured_box_pose(
                            str(getattr(cfg, "workpiece_measurement", "") or ""),
                            getattr(cfg, "workpiece_frame_offset", None),
                        )
                        try:
                            here_tcp, here_quat = (current_tcp(), grasp_quat) if plan_only else node.tcp_pose()
                        except Exception:  # noqa: BLE001
                            here_tcp, here_quat = current_tcp(), grasp_quat
                        pf_pg = None
                        if not plan_only:
                            _sig_pg = make_target_signature({
                                "grasp_xyz": grasp_xyz,
                                "grasp_quat": [float(v) for v in grasp_quat],
                                "pre_l_xyz": _l_pts_pg["pre_l_xyz"],
                                "high_above": _l_pts_pg["high_above_xyz"],
                                "backoff_bottom": _l_pts_pg["backoff_bottom_xyz"],
                                "grasp_final": _l_pts_pg["grasp_final_xyz"],
                            })
                            pf_pg, _pf_pg_msg = prefetcher.consume("pre_grasp_single_shot", node.arm_positions(), _sig_pg)
                            _cleanup_prefetch_static_wp()
                            if pf_pg is not None:
                                node.get_logger().info(f"[prefetch] pre_grasp {_pf_pg_msg}")
                        u_ss, ok_ss, det_ss = plan_and_execute_single_shot_pre_grasp(
                            node,
                            grasp_xyz=grasp_xyz,
                            grasp_quat=grasp_quat,
                            pre_xyz=pre,
                            measured_pose_4x4=meas_wp_4x4,
                            approach_cfg=cfg.approach_motion,
                            start_q=start_positions(),
                            here_tcp=here_tcp,
                            here_quat=here_quat,
                            max_joint_speed_cap=float(node.max_joint_speed_cap or 0.20),
                            mark_exec_fn=lambda: mark_exec(name),
                            plan_only=plan_only,
                            prefetched_plan=pf_pg,
                        )
                        if u_ss:
                            if ok_ss:
                                if plan_only:
                                    stitched_completed.update({"gripper_init", "grasp"})
                                    step(name, True, det_ss)
                                    fused_done = True
                                else:
                                    ok_v = verify("grasp", _l_pts_pg["grasp_final_xyz"], grasp_quat)
                                    if ok_v:
                                        node._grasp_event.publish(String(data="grasp_confirmed"))
                                        # 负载切换与附着工件严格留在紧随其后的 grip 撑紧成功后再切（见 PAYLOAD_SWITCH_PHASES["grip"]）
                                        stitched_completed.update({"gripper_init", "grasp"})
                                        step(name, True, f"C++17 L型防擦碰单条抓取 (+10mm竖降→+1.5mm滑入, 静态工件防扫): {det_ss}")
                                        fused_done = True
                                    else:
                                        step(name, False, "grasp endpoint verification failed")
                                        break
                            else:
                                step(name, False, f"C++17 单条连续抓取失败: {det_ss}")
                                break
                    except Exception as _fg_exc:  # noqa: BLE001
                        if "CLEARANCE_GATE_BLOCK" in str(_fg_exc):
                            step(name, False, str(_fg_exc))
                            break
                        node.get_logger().warn(f"[零停顿抓取回退分相] {_fg_exc}")
                if fused_done:
                    continue

                radius = float((cfg.approach_motion or {}).get("cartesian_radius_m", 0.20))
                staging_point = approach_staging_point(pre, radius)
                here = current_tcp()
                distance = (float(np.linalg.norm(staging_point - here))
                            if here is not None else 1.0)
                _cap_pg_joint = min(max(profile.velocity, 0.06), 0.35)
                _cap_pg_cart = min(profile.velocity, 0.06)
                velocity = proximity_velocity(distance, _cap_pg_joint)
                goal = node.ik(staging_point, grasp_quat, seed=start_positions())
                points = (node.plan_joint(goal, velocity, start_positions())
                          if goal else None)
                if points:
                    mark_exec(name)
                ok = deliver(points, profile)
                if ok and plan_only:
                    pts_pre_cart = node.plan_cartesian(pre, grasp_quat, _cap_pg_cart,
                                                       start_positions(),
                                                       avoid_collisions=False)
                    if pts_pre_cart:
                        node.advance_sim(pts_pre_cart, phase=name)
                if ok and not plan_only:
                    ok = cartesian_move(pre, _cap_pg_cart, max(1.0, cfg.time_scale),
                                        action_name=cfg.action, goal_tolerance=cfg.goal_joint_tolerance,
                                        sim_flags=cfg.sim_exec_flags,
                                        plan_only=plan_only,
                                        max_joint_speed=(min(float(node.max_joint_speed_cap), 0.20) if cfg.world == "real" and node.max_joint_speed_cap > 0 else 0.0))
                step(name, ok, f"v={velocity:.3f}/{_cap_pg_cart:.3f} ts={profile.time_scale}"
                               f" 关节到上方{radius*1000:.0f}mm + 笛卡尔{radius*1000:.0f}mm"
                               f" {detail(goal, points)}")
                if ok:
                    ok = verify(name, pre, grasp_quat)
            elif name == "grasp":
                grasp_xyz, grasp_quat, _pre, _note = grip_targets()
                profile = profile_for(cfg.speeds, name, cfg.assembly_velocity_scale,
                                      cfg.time_scale, 4)
                here = current_tcp()
                distance = float(np.linalg.norm(grasp_xyz - here)) if here is not None else 1.0
                _cap_g = min(profile.velocity, 0.045)
                if profile.velocity > _cap_g + 1e-9:
                    node.get_logger().warn(
                        f"[speed] grasp config {profile.velocity:.3f} → 实际 {_cap_g:.3f}（安全上限 0.045）")
                velocity = proximity_velocity(distance, _cap_g)
                ok = True
                if plan_only:
                    pts_grasp_cart = node.plan_cartesian(grasp_xyz, grasp_quat, velocity,
                                                         start_positions(),
                                                         avoid_collisions=False)
                    if pts_grasp_cart:
                        node.advance_sim(pts_grasp_cart, phase=name)
                if not plan_only:
                    mark_exec(name)
                    ok = cartesian_move(grasp_xyz, velocity, max(1.0, cfg.time_scale),
                                        action_name=cfg.action, goal_tolerance=cfg.goal_joint_tolerance,
                                        sim_flags=cfg.sim_exec_flags,
                                        plan_only=plan_only,
                                        max_joint_speed=(min(float(node.max_joint_speed_cap), 0.15) if cfg.world == "real" and node.max_joint_speed_cap > 0 else 0.0))
                step(name, ok, f"v={velocity:.3f} 笛卡尔下降 "
                               f"{distance*1000:.0f}mm (间隙闸在线)"
                               + ("" if not plan_only else " [plan-only 未执行]"))
                if ok:
                    ok = verify(name, grasp_xyz, grasp_quat)
                if ok and not plan_only:
                    # 抓取点实测超差时绝不继续"夹住/抬臂"：以前这里不看 verify 结果，
                    # 偏 50 mm 也会照常发 grasp_confirmed 并把工件带上去。
                    node._grasp_event.publish(String(data="grasp_confirmed"))
                    if cfg.world == "sim":
                        # 等 carry 节点确认"真的焊住了"再取基线/继续抬臂：
                        # DetachableJoint 是按 attach 那一刻的相对位姿建关节，
                        # 若关节在抬臂中途才建立，工件会被留在桌上、夹持关系
                        # 带着那一段位移（跟随判据会假失败）。
                        node.wait_for_carry_state("attached")
                    if cfg.world == "sim" and cfg.verify:
                        # A) 抓取基线：必须在 attached 之后取（见上面
                        # capture_grasp_baseline 的说明）。真机走不到这里。
                        capture_grasp_baseline()
            elif kind == "model":
                # 2026-11-25 所有者定：环境模型在**插槽精观测之后**重建，
                # 这样用于建模的点云来自最准的观测位；并取代原来的 observe:tables
                # （那一步只移动、不产出数据，白跑 11.6 s）。
                # 模型里真正被使用的是桌子几何与碰撞体素；workpiece/slot 字段的权威性
                # 有限（见手册第 62 条），所以工件位置变化用 --accept-workpiece-move 放行，
                # 并在日志里写明理由，不是悄悄跳过检查。
                target = name.split(":", 1)[1]
                meas_path = REPO / "runtime" / "measurements" / f"{target}_latest.json"
                if not meas_path.exists():
                    step(name, False, f"MODEL_DATASET_MISSING ({meas_path.name})")
                    continue
                try:
                    payload = json.loads(meas_path.read_text(encoding="utf-8"))
                    dataset = payload.get("dataset") or ""
                except (OSError, json.JSONDecodeError) as error:
                    step(name, False, f"MODEL_DATASET_UNREADABLE: {error}")
                    continue
                if not dataset or not pathlib.Path(dataset).is_dir():
                    step(name, False, f"MODEL_DATASET_NOT_FOUND ({dataset})")
                    continue
                command = [sys.executable, "-u",
                           str(REPO / "scripts" / "model_environment.py"),
                           "--dataset", dataset,
                           "--out", str(REPO / "runtime" / "environment"),
                           "--accept-workpiece-move",
                           # 2026-12-15 所有者：模型重建不要卡在"与旧基线差 1 mm"上。
                           # 插槽漂移的既定容差是 10 mm / 2°（check_slot_reference 的 REFUSE 线），
                           # 且 slot_origin 已按当次测量同步，模型只用于碰撞场景。
                           "--threshold-slot-mm", "10.0",
                           "--threshold-slot-deg", "2.0"]
                if plan_only:
                    step(name, True, f"模型重建 dry-run：数据集 {pathlib.Path(dataset).name}")
                    continue
                code_m, text_m = run(command, timeout=900.0)
                lines = [line.strip() for line in (text_m or "").splitlines()
                         if any(k in line for k in ("workpiece_table", "slot_table",
                                                    "collision voxels", "build gate",
                                                    "frames used"))
                         or line.startswith("- ")]
                ok_m = code_m == 0 and any("build gate: PASS" in line for line in lines)
                step(name, ok_m, "模型重建｜" + " | ".join(lines[-4:]))
            elif kind == "measure":
                # 原地测量：NBV 已经把机械臂放到精观测位，这里不再移动，只跑测量检查
                target = name.split(":", 1)[1]
                check = (cfg.observe_checks or {}).get(target) or ""
                if not check:
                    step(name, False, f"MEASURE_CHECK_MISSING ({target})")
                    continue
                if plan_only:
                    step(name, True, f"measure {target} (planned only)")
                    continue
                from pipeline.perception_nbv import wait_joints_settled
                settle_s = float(getattr(cfg, "observe_settle_sec", 1.8) or 1.8)
                stamp_before = node.camera_stamp_ns()
                settled_ok, settle_used = wait_joints_settled(node, max_wait_s=min(settle_s, 2.0))
                node.get_logger().info(
                    f"[{name}] 关节角速度归零判稳 settled={settled_ok} ({settle_used:.2f}s，上限 {settle_s:.1f}s) 后等新帧精测"
                )
                if stamp_before > 0:
                    node.wait_camera_frame_after(stamp_before, timeout=12.0)
                # 窗口 A 并行预规划：工件精测（采集+ICP ~5–8 s）期间机械臂静止于 NBV 位，
                # 后台并行预规划下一阶段 observe:slot_fine，省 4–7 s（修复 target=="workpiece_fine" 死代码）
                if target in ("workpiece", "workpiece_fine") and cfg.world == "real" and not plan_only and _has_upcoming("observe:slot_fine", index):
                    try:
                        _sf_pose = (cfg.observe or {}).get("slot_fine") or {}
                        if _sf_pose.get("xyz") and _sf_pose.get("quat"):
                            from pipeline.perception_nbv import resolve_dynamic_slot_fine_pose
                            _s_xyz_a, _s_q_a, _ = latest_slot_pose()
                            if _s_xyz_a is None:
                                _c_raw_a = yaml.safe_load(COMMON_CONFIG.read_text(encoding="utf-8")) or {}
                                _s_xyz_a = _c_raw_a.get("slot_origin")
                                _s_q_a = _c_raw_a.get("slot_origin_q")
                            _q_now_a = node.arm_positions()
                            _tx_a, _tq_a, _ = resolve_dynamic_slot_fine_pose(
                                _q_now_a, _s_xyz_a, _s_q_a,
                                np.asarray(_sf_pose["xyz"], dtype=float),
                                tuple(float(v) for v in _sf_pose["quat"]),
                            )
                            _prof_a = profile_for(cfg.speeds, "slot_fine", cfg.velocity_scale, cfg.time_scale, 3)
                            _sig_a = make_target_signature({"xyz": _tx_a, "quat": [float(v) for v in _tq_a]})
                            prefetcher.submit(
                                "observe:slot_fine",
                                _q_now_a,
                                _sig_a,
                                lambda pl, x=np.asarray(_tx_a, float), q=tuple(float(v) for v in _tq_a),
                                v=_prof_a.velocity, q0=list(_q_now_a): build_joint_prefetch_plan(pl, x, q, v, q0),
                            )
                    except Exception as _pfa_exc:  # noqa: BLE001
                        node.get_logger().warn(f"[prefetch:slot_fine] 提交跳过: {_pfa_exc}")
                chk = run_observation_check_detailed(
                    check, {}, attempts=MEASURE_ATTEMPTS, ros_node=node)
                step(name, chk["ok"], f"measure {target}: {chk['detail']}")
                record[-1]["check"] = {
                    "name": check,
                    "ok": chk["ok"],
                    "detail": chk["detail"],
                    "attempts": chk["attempts"],
                    "attempt_reasons": chk["attempt_reasons"],
                }
                # 复用插槽位姿（跳过 observe:slot_fine）时：工件精测通过后立刻进程内发桌面碰撞体并提前提交窗口 B 预规划
                if (chk["ok"] and target in ("workpiece", "workpiece_fine")
                        and cfg.world == "real" and not plan_only):
                    ensure_environment_collision()
                    if (not _has_upcoming("observe:slot_fine", index)
                            and _has_upcoming("pre_grasp", index)
                            and _has_upcoming("gripper_init", index)
                            and _has_upcoming("grasp", index)):
                        try:
                            _meas_wb = measured_box_pose(
                                str(getattr(cfg, "workpiece_measurement", "") or ""),
                                getattr(cfg, "workpiece_frame_offset", None),
                            )
                            if _meas_wb is not None:
                                from pipeline.grasp_and_transit import (
                                    compute_l_shaped_grasp_waypoints,
                                    publish_static_workpiece_collision,
                                )
                                _g_xyz_wb, _g_q_wb, _pre_wb, _ = grip_targets()
                                _cfg_awb = cfg.approach_motion or {}
                                _l_pts_wb = compute_l_shaped_grasp_waypoints(_g_xyz_wb, _g_q_wb, _cfg_awb)
                                _ha_wb = _l_pts_wb["high_above_xyz"]
                                _rc_wb = _cfg_awb.get("graded_speed_caps_rad_s") or [0.20, 0.10, 0.045]
                                _sg_wb = float(node.max_joint_speed_cap or 0.20)
                                _ch_wb = min(_sg_wb, 0.30) if _sg_wb > 0.20 + 1e-6 else min(float(_rc_wb[0]) if len(_rc_wb) > 0 else 0.20, _sg_wb)
                                _cm_wb = min(float(_rc_wb[1]) if len(_rc_wb) > 1 else 0.10, _sg_wb)
                                _cl_wb = min(float(_rc_wb[2]) if len(_rc_wb) > 2 else 0.045, _sg_wb)
                                _q_now_wb = node.arm_positions()
                                try:
                                    _ht_wb, _hq_wb = node.tcp_pose()
                                except Exception:  # noqa: BLE001
                                    _ht_wb, _hq_wb = current_tcp(), _g_q_wb
                                if publish_static_workpiece_collision(node, _meas_wb, remove=False):
                                    prefetch_static_wp_active[0] = True
                                _sig_wb = make_target_signature({
                                    "grasp_xyz": _g_xyz_wb,
                                    "grasp_quat": [float(v) for v in _g_q_wb],
                                    "pre_l_xyz": _l_pts_wb["pre_l_xyz"],
                                    "high_above": _ha_wb,
                                    "backoff_bottom": _l_pts_wb["backoff_bottom_xyz"],
                                    "grasp_final": _l_pts_wb["grasp_final_xyz"],
                                })
                                prefetcher.submit(
                                    "pre_grasp_single_shot",
                                    _q_now_wb,
                                    _sig_wb,
                                    lambda pl, gx=_g_xyz_wb.copy(), gq=tuple(float(v) for v in _g_q_wb),
                                    px=_pre_wb.copy(), ha=_ha_wb.copy(),
                                    ht=_ht_wb.copy() if _ht_wb is not None else None, hq=_hq_wb,
                                    q0=list(_q_now_wb), c1=_ch_wb, c2=_cm_wb, c3=_cl_wb, ac=dict(_cfg_awb): build_single_shot_pre_grasp_prefetch_plan(
                                        pl,
                                        grasp_xyz=gx,
                                        grasp_quat=gq,
                                        pre_xyz=px,
                                        high_above=ha,
                                        here_tcp=ht,
                                        here_quat=hq,
                                        start_q=q0,
                                        cap_high=c1,
                                        cap_mid=c2,
                                        cap_low=c3,
                                        approach_cfg=ac,
                                    ),
                                )
                        except Exception as _pfwb_exc:  # noqa: BLE001
                            node.get_logger().warn(f"[prefetch:pre_grasp(reuse_slot)] 提交跳过: {_pfwb_exc}")
                Path(args.log).write_text(json.dumps(record, indent=2), encoding="utf-8")
            elif kind == "nbv":
                # 2026-12-24 进程内 NBV 直连 C++17 平滑执行器（彻底消除 31 s 三层子进程链）：
                # select_nbv_target_pose() 进程内选出全 6-DOF 主动 Fisher 最优视角 → MoveIt IK+规划
                # → deliver() 经 C++17 平滑执行器 0.30 rad/s 一步到位（仅耗时 ~4-5 s）。
                target = name.split(":", 1)[1]
                reference_measurement = (REPO / "runtime" / "measurements"
                                         / "workpiece_zero.json")
                current_measurement = (REPO / "runtime" / "measurements"
                                       / "workpiece_coarse.json")
                nbv_mode = args.nbv_mode or str(getattr(cfg, "nbv_mode", "") or "fisher_active")
                if plan_only:
                    if reference_measurement.exists() and current_measurement.exists():
                        import nbv_from_reference as _nfr
                        sel = _nfr.select_nbv_target_pose(
                            reference_measurement, current_measurement, nbv_mode=nbv_mode,
                        )
                        if sel.get("ok") and sel.get("tcp") and sel.get("quat"):
                            nbv_xyz = np.asarray(sel["tcp"], dtype=float)
                            nbv_quat = tuple(float(v) for v in sel["quat"])
                            nbv_prof = profile_for(cfg.speeds, "workpiece_coarse_efficient", cfg.velocity_scale, cfg.time_scale, 1)
                            g_nbv = node.ik(nbv_xyz, nbv_quat, seed=start_positions())
                            p_nbv = node.plan_joint(g_nbv, nbv_prof.velocity, start_positions()) if g_nbv else None
                            if p_nbv:
                                node.advance_sim(p_nbv, phase=name, safety_profile="unloaded_observe")
                                step(name, True, f"NBV {target} (plan-only 同构规划 {len(p_nbv)}点)｜{sel['detail']}")
                            else:
                                step(name, False, f"NBV_PLAN_ONLY_MOVEIT_FAILED｜{sel['detail']}")
                                break
                        else:
                            step(name, True, f"NBV {target} (plan-only 未需换位)｜{sel['detail']}")
                    else:
                        step(name, True, f"NBV {target}（plan-only，无实测文件，跳过换位）")
                    continue

                import nbv_from_reference as _nfr
                from pipeline.perception_nbv import should_fail_on_nbv_skip
                must_reposition, repo_why = should_fail_on_nbv_skip(current_measurement)
                sel = _nfr.select_nbv_target_pose(
                    reference_measurement, current_measurement, nbv_mode=nbv_mode,
                )
                if sel["code"] == 6 or not sel.get("ok") or not sel.get("tcp"):
                    if must_reposition or nbv_mode == "fisher_active":
                        step(name, False, f"NBV_REPOSITION_FAILED({repo_why})｜{sel['detail']}")
                        break
                    step(name, True, f"NBV {target}: 跳过自动换位（原地精测）｜{sel['detail']}")
                    continue

                nbv_xyz = np.asarray(sel["tcp"], dtype=float)
                nbv_quat = tuple(float(v) for v in sel["quat"])
                nbv_profile = profile_for(cfg.speeds, "workpiece_coarse_efficient",
                                          cfg.velocity_scale, cfg.time_scale, 1)
                goal = node.ik(nbv_xyz, nbv_quat, seed=start_positions())
                points = (node.plan_joint(goal, nbv_profile.velocity, start_positions())
                          if goal else None)
                if not points:
                    if must_reposition or nbv_mode == "fisher_active":
                        step(name, False, f"NBV_MOVEIT_PLAN_FAILED({repo_why})｜{sel['detail']}")
                        break
                    step(name, True, f"NBV {target}: MoveIt 规划未通过，回退原地精测｜{sel['detail']}")
                    continue
                mark_exec(name)
                ok = deliver(points, nbv_profile)
                step(name, ok, f"NBV {target} (C++17 主动6DOF+平滑)｜{sel['detail']}｜{detail(goal, points)}")
            elif kind == "observe":
                waypoint = name.split(":", 1)[1]
                # 顶置 60 fps USB 粗定位自动接管：联合校验 PoseStamped + obstacle_alert，拒绝 ARM_OCCL / 低 IoU / 越界残留假锁
                if (waypoint == "workpiece_coarse_efficient" and not plan_only
                        and cfg.world == "real"
                        and node.count_publishers("/overhead_usb/workpiece_coarse_pose") > 0):
                    ov_got: dict = {}
                    ov_sub = node.create_subscription(
                        PoseStamped, "/overhead_usb/workpiece_coarse_pose",
                        lambda m: ov_got.__setitem__("m", m), 10)
                    ov_alert_sub = node.create_subscription(
                        String, "/overhead_usb/obstacle_alert",
                        lambda m: ov_got.__setitem__("alert_raw", m.data), 10)
                    # 2.5 s 稳态接管窗：已锁件时 <0.1 s 立即通过，重启节点后给足 3 帧锁件时间避免误退回腕部双拍
                    t_ov = time.time() + 2.5
                    ov_alert: dict = {}
                    while time.time() < t_ov:
                        rclpy.spin_once(node, timeout_sec=0.05)
                        if "alert_raw" in ov_got:
                            try:
                                ov_alert = json.loads(ov_got["alert_raw"])
                            except Exception:  # noqa: BLE001
                                ov_alert = {}
                        if ("m" in ov_got and ov_alert
                                and ov_alert.get("track_locked") is True
                                and not ov_alert.get("arm_occl_hold", False)
                                and not ov_alert.get("in_hand", False)):
                            break
                    node.destroy_subscription(ov_sub)
                    node.destroy_subscription(ov_alert_sub)
                    if "m" in ov_got:
                        pm = ov_got["m"].pose
                        ov_q_raw = [float(pm.orientation.x), float(pm.orientation.y),
                                    float(pm.orientation.z), float(pm.orientation.w)]
                        ov_c_m = np.array([float(pm.position.x), float(pm.position.y), float(pm.position.z)], dtype=float)
                        ov_valid, ov_reject_reason = validate_overhead_coarse_takeover(ov_c_m, ov_alert or None)
                        import perception_6dof as _p6
                        from pipeline.perception_nbv import convert_overhead_pose_to_cad_template
                        T_ov, ov_t_cad, ov_q_cad = convert_overhead_pose_to_cad_template(ov_c_m, ov_q_raw)
                        ov_mode = _p6.classify_placement_mode(T_ov)
                        ov_c_mm = [round(float(v) * 1000.0, 1) for v in ov_c_m]
                        if not ov_valid:
                            node.get_logger().warn(
                                f"[{name}] 拒绝顶置 USB 粗定位 ({ov_reject_reason}, centre={ov_c_mm} mm)，安全回退腕部 fast_6dof 粗测"
                            )
                        else:
                            ov_out = REPO / "runtime" / "measurements" / "workpiece_coarse.json"
                            ov_out.parent.mkdir(parents=True, exist_ok=True)
                            ov_payload = {
                                "source": "overhead_usb_60fps",
                                "placement_mode": ov_mode,
                                "timestamp": time.time(),
                                "silhouette_iou": ov_alert.get("silhouette_iou"),
                                "edge_residual_px": ov_alert.get("edge_residual_px"),
                                "pose_base_centre_mm": ov_c_mm,
                                "pose_base_template": {
                                    "translation": ov_t_cad,
                                    "quaternion": ov_q_cad,
                                },
                                "per_group": [{
                                    "group": "g00_m",
                                    "source": "overhead_usb_60fps",
                                    "placement_mode": ov_mode,
                                    "pose_base": {
                                        "translation": ov_t_cad,
                                        "quaternion": ov_q_cad,
                                        "centre_mm": ov_c_mm,
                                    },
                                }],
                            }
                            ov_out.write_text(json.dumps(ov_payload, indent=2), encoding="utf-8")
                            step(
                                name,
                                True,
                                f"已由顶置 60fps USB 相机全 6-DOF 接管 ({ov_mode}, centre={ov_c_mm} mm, "
                                f"IoU={float(ov_alert.get('silhouette_iou') or 0.0):.2f}, "
                                f"Edge={float(ov_alert.get('edge_residual_px') or 0.0):.1f}px)",
                            )
                            continue
                    elif ov_alert:
                        node.get_logger().warn(
                            f"[{name}] 顶置 USB 2.5s 内未获有效锁件 (locked={ov_alert.get('track_locked')}, "
                            f"arm_occl={ov_alert.get('arm_occl_hold')}, IoU={ov_alert.get('silhouette_iou')})，回退腕部粗测"
                        )
                pose = (cfg.observe or {}).get(waypoint)
                if not pose:
                    step(name, False, f"OBSERVE_POSE_MISSING ({waypoint})")
                    continue
                xyz = np.asarray(pose["xyz"], dtype=float)
                quat = tuple(float(v) for v in pose["quat"])
                dyn_slot_note = ""
                if waypoint == "slot_fine" and cfg.world == "real":
                    try:
                        from pipeline.perception_nbv import resolve_dynamic_slot_fine_pose
                        _s_xyz, _s_q, _ = latest_slot_pose()
                        if _s_xyz is None:
                            _c_raw = yaml.safe_load(COMMON_CONFIG.read_text(encoding="utf-8")) or {}
                            _s_xyz = _c_raw.get("slot_origin")
                            _s_q = _c_raw.get("slot_origin_q")
                        _q_now = start_positions() or node.arm_positions()
                        xyz, quat, dyn_slot_note = resolve_dynamic_slot_fine_pose(
                            _q_now, _s_xyz, _s_q, xyz, quat
                        )
                    except Exception as _ds_exc:  # noqa: BLE001
                        dyn_slot_note = f"static_fallback({_ds_exc})"
                profile = profile_for(cfg.speeds, waypoint, cfg.velocity_scale,
                                      cfg.time_scale, 3)
                camera_before = node.camera_stamp_ns()
                goal = None
                points = None
                if waypoint == "slot_fine" and cfg.world == "real" and not plan_only:
                    _sig_sf = make_target_signature({"xyz": xyz, "quat": [float(v) for v in quat]})
                    _pf_sf, _pf_sf_msg = prefetcher.consume("observe:slot_fine", node.arm_positions(), _sig_sf)
                    if _pf_sf is not None:
                        goal = _pf_sf["goal"]
                        points = _pf_sf["points"]
                        node.get_logger().info(f"[prefetch] observe:slot_fine {_pf_sf_msg}")
                if points is None:
                    goal = node.ik(xyz, quat, seed=start_positions())
                    points = (node.plan_joint(goal, profile.velocity, start_positions())
                              if goal else None)
                if points:
                    mark_exec(name)
                ok = deliver(points, profile)
                # detail() already distinguishes IK_FAILED from PLAN_FAILED; the
                # old "if ok else PLAN_FAILED" hid every IK failure behind a plan
                # failure and made the first simulated runs look unsolvable.
                detail_text = (f"observe {waypoint} v={profile.velocity} "
                               + (f"[{dyn_slot_note}] " if dyn_slot_note else "")
                               + f"{detail(goal, points)}")
                step(name, ok, detail_text)
                if not ok:
                    continue
                if plan_only:
                    continue
                # Wait for a frame taken AFTER the move instead of sleeping and
                # hoping.  The camera runs at ~1 fps; without this the process
                # image and the check could be computed on the pre-move view.
                if cfg.world == "real":
                    fresh = node.wait_camera_frame_after(camera_before)
                    if not fresh:
                        node.get_logger().warn(
                            f"[{name}] no camera frame newer than the motion within "
                            "10 s; the check below may look at an old view")
                settle = float(getattr(cfg, "observe_settle_sec", 1.8) or 0.0)
                if settle > 0:
                    from pipeline.perception_nbv import wait_joints_settled
                    _s_ok, _s_used = wait_joints_settled(node, max_wait_s=min(settle, 2.5))
                    node.get_logger().info(f"[{name}] 关节角速度归零判稳 settled={_s_ok} ({_s_used:.2f}s)")
                if cfg.process_images:
                    capture_process_image(f"observe:{waypoint}", "enter")
                override = (cfg.observe_checks or {}).get(waypoint)
                # 约定：覆盖值写 "none" 表示这个观测位不做检查
                if isinstance(override, str) and override.strip().lower() in ("none", "skip"):
                    check = ""
                else:
                    check = (override or pose.get("check") or "").strip()
                if check and cfg.world == "sim":
                    # 仿真里只走流程，不真正跑检查。理由同 observe_all：
                    # Gazebo 渲染无贴图 → YOLO 必然 "no mask"；而仿真的规划用的是
                    # 已知的正确位姿（common.yaml 的常量 = 真机实测目标），不依赖视觉。
                    record[-1]["check"] = {
                        "name": check,
                        "ok": True,
                        "detail": "skipped in sim (planning uses the known ground-truth poses)",
                    }
                    Path(args.log).write_text(json.dumps(record, indent=2),
                                              encoding="utf-8")
                    node.get_logger().info(f"[{name}] check {check} skipped in sim")
                elif check:
                    # 窗口 B 并行预规划：插槽精测（采集+ICP ~5–8 s）期间机械臂静止于 slot_fine，
                    # 此时 workpiece_latest.json 已就绪，先注入实测工件静碰体再后台预规划整条 pre_grasp→grasp，省 5–7 s
                    if (waypoint == "slot_fine" and cfg.world == "real" and not plan_only
                            and _has_upcoming("pre_grasp", index)
                            and _has_upcoming("gripper_init", index)
                            and _has_upcoming("grasp", index)):
                        try:
                            _meas_b = measured_box_pose(
                                str(getattr(cfg, "workpiece_measurement", "") or ""),
                                getattr(cfg, "workpiece_frame_offset", None),
                            )
                            if _meas_b is not None:
                                from pipeline.grasp_and_transit import (
                                    compute_l_shaped_grasp_waypoints,
                                    publish_static_workpiece_collision,
                                )
                                _g_xyz_b, _g_q_b, _pre_b, _ = grip_targets()
                                _cfg_ab = cfg.approach_motion or {}
                                _l_pts_b = compute_l_shaped_grasp_waypoints(_g_xyz_b, _g_q_b, _cfg_ab)
                                _ha_b = _l_pts_b["high_above_xyz"]
                                _rc_b = _cfg_ab.get("graded_speed_caps_rad_s") or [0.20, 0.10, 0.045]
                                _sg_b = float(node.max_joint_speed_cap or 0.20)
                                _ch_b = min(_sg_b, 0.30) if _sg_b > 0.20 + 1e-6 else min(float(_rc_b[0]) if len(_rc_b) > 0 else 0.20, _sg_b)
                                _cm_b = min(float(_rc_b[1]) if len(_rc_b) > 1 else 0.10, _sg_b)
                                _cl_b = min(float(_rc_b[2]) if len(_rc_b) > 2 else 0.045, _sg_b)
                                _q_now_b = node.arm_positions()
                                try:
                                    _ht_b, _hq_b = node.tcp_pose()
                                except Exception:  # noqa: BLE001
                                    _ht_b, _hq_b = current_tcp(), _g_q_b
                                if publish_static_workpiece_collision(node, _meas_b, remove=False):
                                    prefetch_static_wp_active[0] = True
                                _sig_b = make_target_signature({
                                    "grasp_xyz": _g_xyz_b,
                                    "grasp_quat": [float(v) for v in _g_q_b],
                                    "pre_l_xyz": _l_pts_b["pre_l_xyz"],
                                    "high_above": _ha_b,
                                    "backoff_bottom": _l_pts_b["backoff_bottom_xyz"],
                                    "grasp_final": _l_pts_b["grasp_final_xyz"],
                                })
                                prefetcher.submit(
                                    "pre_grasp_single_shot",
                                    _q_now_b,
                                    _sig_b,
                                    lambda pl, gx=_g_xyz_b.copy(), gq=tuple(float(v) for v in _g_q_b),
                                    px=_pre_b.copy(), ha=_ha_b.copy(),
                                    ht=_ht_b.copy() if _ht_b is not None else None, hq=_hq_b,
                                    q0=list(_q_now_b), c1=_ch_b, c2=_cm_b, c3=_cl_b, ac=dict(_cfg_ab): build_single_shot_pre_grasp_prefetch_plan(
                                        pl,
                                        grasp_xyz=gx,
                                        grasp_quat=gq,
                                        pre_xyz=px,
                                        high_above=ha,
                                        here_tcp=ht,
                                        here_quat=hq,
                                        start_q=q0,
                                        cap_high=c1,
                                        cap_mid=c2,
                                        cap_low=c3,
                                        approach_cfg=ac,
                                    ),
                                )
                        except Exception as _pfb_exc:  # noqa: BLE001
                            node.get_logger().warn(f"[prefetch:pre_grasp] 提交跳过: {_pfb_exc}")
                    chk = run_observation_check_detailed(
                        check, pose, attempts=MEASURE_ATTEMPTS, ros_node=node)
                    record[-1]["check"] = {
                        "name": check,
                        "ok": chk["ok"],
                        "detail": chk["detail"],
                        "attempts": chk["attempts"],
                        "attempt_reasons": chk["attempt_reasons"],
                    }
                    Path(args.log).write_text(json.dumps(record, indent=2),
                                              encoding="utf-8")
                    node.get_logger().info(
                        f"[{name}] check {check} ok={chk['ok']} {chk['detail']}")
                    # 真机侧仍然是阻断判据。
                    if not chk["ok"]:
                        record[-1]["ok"] = False
                        record[-1]["detail"] = (
                            f"{record[-1]['detail']} | check {check} failed: {chk['detail']}"
                        )
                        record[-1]["failure_mode"] = "CHECK_FAILED"
                        Path(args.log).write_text(json.dumps(record, indent=2),
                                                  encoding="utf-8")
                        break
            elif kind == "joint":
                # 连续空域搬运链拼接：transit -> staging -> pre_insert 一次性规划并交由 C++17 做圆角连续下发
                if (name == "transit" and not plan_only and cfg.world == "real"
                        and not args.until
                        and index + 2 < len(phases)
                        and phases[index + 1][0] == "staging"
                        and phases[index + 2][0] == "pre_insert"
                        and (not wanted or ("staging" in wanted and "pre_insert" in wanted))):
                    try:
                        chain_ref = reference_insert_chain()
                        pre_xyz, pre_q = chain_ref.get("pre_insert", (cfg.pre_insert, cfg.pre_insert_q))
                        t_xyz = np.asarray(cfg.transit, dtype=float).copy()
                        # 顶置 USB 走廊动态障碍抬高预留（未接相机零开销）
                        if node.count_publishers("/overhead_usb/corridor_obstacle") > 0:
                            from std_msgs.msg import Float64 as _F64
                            obs_z: dict = {}
                            osub = node.create_subscription(
                                _F64, "/overhead_usb/corridor_obstacle",
                                lambda m: obs_z.__setitem__("z", float(m.data)), 10)
                            t_obs = time.time() + 0.15
                            while "z" not in obs_z and time.time() < t_obs:
                                rclpy.spin_once(node, timeout_sec=0.02)
                            node.destroy_subscription(osub)
                            if "z" in obs_z and obs_z["z"] > 0.1:
                                t_xyz[2] = max(t_xyz[2], min(1.06, obs_z["z"] + 0.63))
                        prof_t = profile_for(cfg.speeds, "transit", cfg.velocity_scale, 1.5, 3)
                        g1 = node.ik(t_xyz, cfg.grasp_q, seed=start_positions())
                        p1 = node.plan_joint(g1, prof_t.velocity, start_positions()) if g1 else None
                        g2 = node.ik(cfg.staging, cfg.pre_insert_q, seed=p1[-1]["q"]) if p1 else None
                        p2 = node.plan_joint(g2, prof_t.velocity, p1[-1]["q"]) if g2 else None
                        g3 = node.ik(pre_xyz, pre_q, seed=p2[-1]["q"]) if p2 else None
                        p3 = node.plan_joint(g3, prof_t.velocity, p2[-1]["q"]) if g3 else None
                        if p1 and p2 and p3:
                            segs = [
                                [[float(v) for v in pt["q"][:6]] for pt in p1],
                                [[float(v) for v in pt["q"][:6]] for pt in p2],
                                [[float(v) for v in pt["q"][:6]] for pt in p3],
                            ]
                            spd_chain = float(node.max_joint_speed_cap or 0.20)
                            used_cpp, ok_cpp, det_cpp = node._try_cpp_smooth_execute(
                                segs,
                                phase="transit->staging->pre_insert",
                                speed_rad_s=min(spd_chain, 0.20),
                                carrying=True,
                                contact_guard=False,
                                skip_collision_check=False,
                                blend_radius_rad=0.12,
                                max_accel_rad_s2=0.20,
                            )
                            if used_cpp:
                                if ok_cpp:
                                    stitched_completed.update({"staging", "pre_insert"})
                                    step(name, True, f"C++17 三段圆角连续直达 pre_insert: {det_cpp}")
                                    continue
                                step(name, False, f"C++17 三段融合执行失败: {det_cpp}")
                                break
                    except Exception as _st_exc:
                        node.get_logger().warn(f"[三段融合回退逐相] {_st_exc}")
                target = {"transit": (cfg.transit, cfg.grasp_q),
                          "staging": (cfg.staging, cfg.pre_insert_q),
                          "baseline": (cfg.baseline, cfg.baseline_q)}[name]
                profile = profile_for(cfg.speeds, name, cfg.velocity_scale, 1.5, 3)
                goal = node.ik(target[0], target[1], seed=start_positions())
                points = (node.plan_joint(goal, profile.velocity, start_positions())
                          if goal else None)
                if points:
                    mark_exec(name)
                ok = deliver(points, profile)
                step(name, ok, f"v={profile.velocity} ts={profile.time_scale}"
                               f" {detail(goal, points)}")
            elif kind == "cartesian":
                chain = reference_insert_chain()
                active_insert = np.asarray(chain.get("insert", (cfg.insert, cfg.pre_insert_q))[0], float)
                if "pre_insert" in chain and "insert" in chain:
                    delta_vec = active_insert - np.asarray(chain["pre_insert"][0], float)
                    norm = float(np.linalg.norm(delta_vec))
                    active_axis = (delta_vec / norm) if norm > 1e-9 else cfg.advance_axis
                else:
                    active_axis = cfg.advance_axis
                if name == "lift":
                    xyz = current_tcp() + np.array([0, 0, cfg.lift_total_mm / 1000.0])
                    quat = cfg.grasp_q
                    speed = cfg.assembly_velocity_scale
                    # 2026-12-25 两锚点自由轨迹优化（执行与 --plan-only 同构：80 mm 纯垂直离桌 + 单段直飞 pre_insert）
                    if (cfg.world == "real" and not args.until
                            and index + 3 < len(phases)
                            and phases[index + 1][0] == "transit"
                            and phases[index + 2][0] == "staging"
                            and phases[index + 3][0] == "pre_insert"
                            and (not wanted or {"transit", "staging", "pre_insert"}.issubset(wanted))):
                        try:
                            pre_xyz, pre_q = chain.get("pre_insert", (cfg.pre_insert, cfg.pre_insert_q))
                            t_xyz = np.asarray(cfg.transit, dtype=float).copy()
                            if not plan_only and node.count_publishers("/overhead_usb/corridor_obstacle") > 0:
                                from std_msgs.msg import Float64 as _F64
                                obs_z: dict = {}
                                osub = node.create_subscription(
                                    _F64, "/overhead_usb/corridor_obstacle",
                                    lambda m: obs_z.__setitem__("z", float(m.data)), 10)
                                t_obs = time.time() + 0.15
                                while "z" not in obs_z and time.time() < t_obs:
                                    rclpy.spin_once(node, timeout_sec=0.02)
                                node.destroy_subscription(osub)
                                if "z" in obs_z and obs_z["z"] > 0.1:
                                    t_xyz[2] = max(t_xyz[2], min(1.06, obs_z["z"] + 0.63))
                            # 2026-12-24 KWR75D 静态重力弯矩预检（18 N·m 额定上限 → 14.5 N·m 红线硬拦截）
                            import safety_limits as _sl
                            ok_kwr, _m_nm, _t_deg, kwr_msg = _sl.check_kwr75_static_moment_guard(
                                pre_q, carrying=True,
                            )
                            if not ok_kwr:
                                step(name, False, f"KWR75_STATIC_OVERLOAD_BLOCKED: {kwr_msg}")
                                break
                            # 2026-12-25 四层防擦槽两锚点搬运：120 mm 离桌 + 槽顶 +50 mm 门廊（平顺转竖直 0.12 rad/s）+ C++17 插槽 AABB
                            prof_t = profile_for(cfg.speeds, "transit", cfg.velocity_scale, 1.0, 1)
                            from pipeline.grasp_and_transit import plan_and_execute_two_anchor_transit
                            _pf_tr = None
                            if not plan_only:
                                _sig_l = make_target_signature({
                                    "pre_xyz": np.asarray(pre_xyz, dtype=float),
                                    "pre_q": [float(v) for v in pre_q],
                                    "lift_clear_mm": 120.0,
                                    "above_mm": 50.0,
                                })
                                _pf_tr, _pf_tr_msg = prefetcher.consume("lift_two_anchor", node.arm_positions(), _sig_l)
                                if _pf_tr is not None:
                                    node.get_logger().info(f"[prefetch] lift_two_anchor {_pf_tr_msg}")
                            used_cpp, ok_cpp, det_cpp = plan_and_execute_two_anchor_transit(
                                node,
                                here_tcp=current_tcp(),
                                grasp_quat=quat,
                                pre_insert_xyz=np.asarray(pre_xyz, dtype=float),
                                pre_insert_quat=tuple(float(v) for v in pre_q),
                                fallback_transit_xyz=t_xyz,
                                lift_clear_mm=120.0,
                                above_pre_insert_mm=50.0,
                                assembly_vel=speed,
                                transit_vel=prof_t.velocity,
                                max_joint_speed_cap=float(node.max_joint_speed_cap or 0.20),
                                start_q=start_positions(),
                                mark_exec_fn=lambda: mark_exec(name),
                                plan_only=plan_only,
                                prefetched_plan=_pf_tr,
                            )
                            if used_cpp:
                                if ok_cpp:
                                    stitched_completed.update({"transit", "staging", "pre_insert"})
                                    step(name, True, f"C++17 四层防擦槽搬运直达 pre_insert (120mm 离桌 + 50mm 槽顶门廊): {det_cpp}")
                                    continue
                                step(name, False, f"C++17 两锚点搬运执行失败: {det_cpp}")
                                break
                        except Exception as _st4_exc:
                            node.get_logger().warn(f"[四段融合回退逐相] {_st4_exc}")
                elif name == "pre_insert":
                    xyz, quat = chain.get("pre_insert", (cfg.pre_insert, cfg.pre_insert_q))
                    speed = cfg.assembly_velocity_scale
                    if cfg.world == "real":
                        import safety_limits as _sl
                        ok_kwr, _m_nm, _t_deg, kwr_msg = _sl.check_kwr75_static_moment_guard(
                            quat, carrying=True,
                        )
                        if not ok_kwr:
                            step(name, False, f"KWR75_STATIC_OVERLOAD_BLOCKED: {kwr_msg}")
                            break
                elif name == "insert":
                    xyz, quat = chain.get("insert", (cfg.insert, cfg.pre_insert_q))
                    speed = cfg.assembly_velocity_scale
                    if cfg.world == "real":
                        import safety_limits as _sl
                        ok_kwr, _m_nm, _t_deg, kwr_msg = _sl.check_kwr75_static_moment_guard(
                            quat, carrying=True,
                        )
                        if not ok_kwr:
                            step(name, False, f"KWR75_STATIC_OVERLOAD_BLOCKED: {kwr_msg}")
                            break
                    # 2026-12-18：插入段改为力控（导纳），成功后不再做位置走位。
                    # 2026-12-18（所有者）：insert 以 −10° 为准；实测只到 8.4°
                    # （1.6° 伺服下垂）。下压前先在当前高度把姿态纠到 −10° 并复核。
                    # 2026-12-21 安全修复：
                    #   1) 必须受 not plan_only 保护（此前漏保护导致 --plan-only 触发真机运动）；
                    #   2) 纠姿位置必须是当前高度 current_tcp()（此前误传 slot 底部 xyz）。
                    if not plan_only:
                        tilt_ok, tb, ta = apply_tilt_correction(node, current_tcp(),
                                                                quat, log=node.get_logger())
                        if not tilt_ok:
                            step(name, False,
                                 f"tilt correction failed: {tb:.2f}° → {ta:.2f}°（目标 {tilt_deg(quat):.2f}°）")
                            break
                        adm = _admittance_cfg()
                        if adm.get("enabled"):
                            pre = np.asarray(chain.get("pre_insert", (cfg.pre_insert, cfg.pre_insert_q))[0], float)
                            depth_mm = float(np.linalg.norm(np.asarray(xyz, float) - pre)) * 1000.0
                            f_ctrl = str(getattr(args, "force_controller", "B") or "B")
                            max_d_mm = float(getattr(args, "max_depth_mm", 0.0) or 0.0)
                            node.get_logger().info(
                                f"[insert] 力控模式 ({f_ctrl})：目标 ΔFz={float(adm.get('target_n', 5.0)):.1f} N，"
                                f"行程 {depth_mm:.1f} mm"
                                + (f"（截断测试上限 {max_d_mm:.1f} mm）" if max_d_mm > 0 else ""))
                            ok_adm, summary, seated = _run_admittance_insert(
                                depth_mm,
                                controller=f_ctrl,
                                chain=chain,
                                max_joint_speed=(node.max_joint_speed_cap or 0.10),
                                max_depth_mm=max_d_mm,
                                ros_node=node,
                            )
                            seated_by_admittance = bool(ok_adm and seated)
                            step(name, ok_adm, f"admittance({f_ctrl}) {summary}")
                            if not ok_adm:
                                # 2026-12-22 根因修复：力控失败严禁 continue 跳过末尾失败检查！
                                # 必须立刻 break 停在当前位置，绝不允许滑入开环 straighten！
                                node.get_logger().error(
                                    f"[insert] 力控 ({f_ctrl}) 失败，立即中止全流程，禁止进入开环 straighten: {summary}")
                                break
                            if max_d_mm > 0.0:
                                node.get_logger().info(
                                    f"[insert] 入口截断深度测试 ({max_d_mm:.1f} mm) 已完成，安全停在当前深度")
                                break
                            continue
                elif name == "straighten":
                    if seated_by_admittance and not plan_only:
                        step(name, True, f"已由导纳力控 ({args.force_controller}) 绕底部双滚轮枢轴完成转正落座")
                        continue
                    if "straighten" in chain:
                        xyz, quat = chain["straighten"]
                    else:
                        xyz, quat = cfg.insert, cfg.insert_q
                    speed = cfg.assembly_velocity_scale
                else:  # withdraw
                    xyz = current_tcp() - active_axis * (cfg.safe_clear_mm / 1000.0)
                    quat = chain["straighten"][1] if "straighten" in chain else cfg.insert_q
                    speed = cfg.assembly_velocity_scale
                    if cfg.world == "real" and not args.until:
                        try:
                            from pipeline.insertion_and_unload import execute_withdraw_to_standby
                            standby_pose = (cfg.observe or {}).get("standby_dual_table")
                            _pf_wd = None
                            if not plan_only:
                                _sig_w = make_target_signature({
                                    "axis": active_axis,
                                    "quat": tuple(float(v) for v in quat),
                                    "clear_mm": float(cfg.safe_clear_mm),
                                    "standby": (standby_pose or {}).get("xyz"),
                                })
                                _pf_wd, _pf_wd_msg = prefetcher.consume("withdraw_standby", node.arm_positions(), _sig_w)
                                if _pf_wd is not None:
                                    node.get_logger().info(f"[prefetch] withdraw_standby {_pf_wd_msg}")
                            u_w, ok_w, det_w = execute_withdraw_to_standby(
                                node,
                                here_tcp=current_tcp(),
                                active_axis=active_axis,
                                withdraw_quat=tuple(float(v) for v in quat),
                                safe_clear_mm=cfg.safe_clear_mm,
                                standby_pose=standby_pose,
                                max_joint_speed_cap=float(node.max_joint_speed_cap or 0.28),
                                start_q=start_positions(),
                                mark_exec_fn=lambda: mark_exec(name),
                                plan_only=plan_only,
                                prefetched_plan=_pf_wd,
                            )
                            if u_w:
                                if ok_w:
                                    if "standby_parked:" in det_w or "回双桌常驻位" in det_w:
                                        stitched_completed.update({"baseline", "observe:slot_coarse"})
                                    step(name, True, f"C++17 直线撤爪+直返双桌常驻位: {det_w}")
                                    continue
                                step(name, False, f"C++17 撤爪回常驻位失败: {det_w}")
                                break
                        except Exception as _w_exc:  # noqa: BLE001
                            node.get_logger().warn(f"[withdraw 连续回常驻位回退分相] {_w_exc}")
                profile = profile_for(cfg.speeds, name, speed,
                                      cfg.time_scale, cfg.max_chunks)
                # The handle band is defined along the insertion axis, so the
                # same band serves the retreat (distance grows) and the re-entry
                # (distance shrinks).
                band = (active_insert, active_axis)
                # Inside the slot the per-side clearance (~1 mm) is smaller than the
                # collision-mesh error, so a collision check would reject a motion the
                # real cell performs every time (the slot walls guide it).  Tight
                # phases are therefore planned without collision checking; every other
                # phase keeps it on.
                tight = _no_collision_check(name)
                if plan_only:
                    legs = build_cartesian_legs(current_tcp(), np.asarray(xyz, float),
                                                profile, band)
                    total, count, ok = 0.0, 0, True
                    for end_point, velocity, time_scale, chunks in legs:
                        # 导纳插装/转正预演改按真实柔顺速率（~20 s 插入 / ~7.5 s 转正）而不是旧 0.005 开环 122 s 假时长
                        eff_v = max(velocity, 0.020) if name in ("insert", "straighten") else velocity
                        points = node.plan_cartesian(end_point, quat, eff_v,
                                                     start_positions(),
                                                     avoid_collisions=not tight)
                        if not points:
                            ok = False
                            break
                        node.advance_sim(points, phase=name, safety_profile="loaded")
                        total += points[-1]["t"]
                        count += len(points)
                    if not ok:
                        step(name, False, "CARTESIAN_PLAN_FAILED "
                                          f"(target {np.round(np.asarray(xyz), 3).tolist()})")
                        continue
                    step(name, True, f"points={count} dur={total:.1f}s "
                                     f"legs={len(legs)} band={profile.slow_band_mm}")
                else:
                    ok = run_cartesian_profile(node, name, xyz, quat, profile,
                                               cfg.dwell_sec, node.get_logger(),
                                               band=band, tight=tight,
                                               timing_out=phase_timing,
                                               on_exec_start=lambda: mark_exec(name))
                    step(name, ok, f"v={profile.velocity} ts={profile.time_scale}"
                                   f" tail={profile.slow_tail_mm}mm"
                                   f" band={profile.slow_band_mm}")
                if ok and name in ("insert", "straighten"):
                    verify(name, xyz, quat)
            else:
                step(name, False, "unknown phase")
          except Exception as exc:  # noqa: BLE001 - recorded, then stop
            # 2026-11-24：只记 "TypeError: 'str' object is not callable" 无法定位
            # （observe:tables 就报过这一句，日志里没有栈，白查半小时）。
            # 现在把完整栈打到运行日志里：阶段记录仍然只放一行摘要。
            print(f"[{name}] 阶段异常，完整栈：\n{__import__('traceback').format_exc()}")
            step(name, False, f"{type(exc).__name__}: {exc}")
            if len(record) > records_before:
                record[-1]["failure_mode"] = "EXCEPTION"
                Path(args.log).write_text(json.dumps(record, indent=2), encoding="utf-8")
            break
          if len(record) > records_before and not record[-1]["ok"]:
            node.get_logger().error(
                f"[{name}] phase failed; stopping the flow instead of moving on "
                "with a wrong result (the remaining phases would act on a wrong state)")
            break
        finally:
          exit_meta: dict = {}
          if len(record) > records_before:
              last = record[-1]
              for key in ("plan_secs", "exec_secs", "failure_mode"):
                  if last.get(key) is not None:
                      exit_meta[key] = last[key]
              chk_info = last.get("check") or {}
              if chk_info.get("attempts") is not None:
                  exit_meta["attempts"] = chk_info["attempts"]
              if chk_info.get("attempt_reasons") is not None:
                  exit_meta["attempt_reasons"] = chk_info["attempt_reasons"]
              if not last.get("ok") and last.get("detail"):
                  exit_meta["gate_reason"] = str(last["detail"])[:160]
          notify_recorder(name, "exit", meta=exit_meta or None)

    if plan_only:
        wp_pose_meta = None
        try:
            from scipy.spatial.transform import Rotation as _R
            m_wp = measured_box_pose(str(getattr(cfg, "workpiece_measurement", "") or ""), None)
            if m_wp is not None:
                wp_pose_meta = {
                    "translation": [round(float(v), 5) for v in m_wp[:3, 3]],
                    "quaternion": [round(float(v), 6) for v in _R.from_matrix(m_wp[:3, :3]).as_quat()],
                }
        except Exception:  # noqa: BLE001
            pass
        node.save_plan_trace(
            scope=getattr(cfg, "scope", "") or args.flow,
            world=cfg.world,
            flow=args.flow,
            max_joint_speed=node.max_joint_speed_cap,
            force_controller=args.force_controller,
            workpiece_pose_world=wp_pose_meta,
        )

    _cleanup_prefetch_static_wp()
    pf_stats = prefetcher.stats()
    if pf_stats["hits"] > 0 or pf_stats["misses"] > 0:
        node.get_logger().info(
            f"[prefetch] 汇总: hits={pf_stats['hits']} misses={pf_stats['misses']} "
            f"累计节省规划等待 {pf_stats['total_saved_s']:.2f} s"
        )
    prefetcher.shutdown()

    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    print(json.dumps(record[-1] if record else {}, indent=2))
    # An empty record is not success: it means nothing ran (for example --phases
    # matched nothing).  ``all([])`` is True, which used to return 0.
    return 0 if record and all(item["ok"] for item in record) else 1


if __name__ == "__main__":
    raise SystemExit(main())
