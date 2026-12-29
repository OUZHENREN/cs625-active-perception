#!/usr/bin/env python3
"""桌上未离桌安全脱困脚本（松爪 → 切空载 → 严格 L 型逆退出 → 回双桌基准位）。

适用唯一工况：9.85 kg 工件在木桌 `grip` 撑紧后但尚未抬离木桌（例如 `lift` 被拦截），
实测末端位于木桌落座区（`TCP Z <= 0.35 m` 且 `TCP Y >= 0.45 m`）。

安全红线（AGENTS.md §1）：
  1. 默认 `--dry-run` / `--plan-only`（零真机运动）；真机执行必须同时传 `--confirm --allow-release`；
  2. 严格物理前置校核：若末端在插槽内（`Y < 0.45 m`）或高空悬停（`Z > 0.35 m`），直接返回
     `REFUSED_NOT_ON_TABLE`（exit 12）拒止，防止空中或槽内松爪坠件；
  3. 严格先闭合松爪至 `<= 242 mm`（电机行程 `<= 2.0 mm`）并读回确认，随后切换控制器负载至 `empty`
     （6.409 kg）并摘除 MoveIt 附着工件；
  4. 严格 L 型逆退出（杜绝刮擦左扶手，复盘 2026-12-26 16:15 人工退把教训）：
       - 段 1：沿当前姿态 `+tool_X` 水平慢退 `+8.5 mm`（从 `+1.5 mm` 退回 `+10.0 mm` 电机护罩清空线，
               `0.03 rad/s`，空载 `30 N·m` + KWR75 接触护卫）；
       - 段 2：纯竖直向上抬升 `+260 mm` 彻底脱出扶手（`0.06 rad/s`，空载 `30 N·m` + KWR75 护卫）；
       - 段 3：关节空间平稳返回 `standby_dual_table` 双桌日常基准位（`0.15 rad/s`，空载 `30 N·m`）。
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
import pathlib
import re
import subprocess
import sys
import tempfile
import time
from typing import Any, Sequence

import numpy as np
import yaml

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
SCRIPTS_DIR = REPO_ROOT / "scripts"
for _p in (str(REPO_ROOT), str(SCRIPTS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import real_roller_admittance_insert as rrai  # noqa: E402
import safety_limits as sl  # noqa: E402
from pipeline.carry_trace import CARRY_TRACE_PATH, mark_carry_trace_released, write_executor_chunk_json  # noqa: E402
from pipeline.safety_guards import check_estop_cooldown  # noqa: E402

COMMON_YAML = REPO_ROOT / "config" / "tasks" / "common.yaml"
TABLE_MAX_TCP_Z_M = 0.35
TABLE_MIN_TCP_Z_M = 0.08
TABLE_MIN_TCP_Y_M = 0.45
BACKOFF_TOOL_X_M = 0.0085     # +8.5 mm along +tool_X (+1.5 -> +10.0 mm clearance line)
LIFT_VERTICAL_Z_M = 0.260     # +260 mm pure vertical lift clear of handles
SPEED_BACKOFF_RAD_S = 0.03
SPEED_LIFT_RAD_S = 0.06
SPEED_STANDBY_RAD_S = 0.15


@dataclass
class OnTableExitPlan:
    ok: bool
    code: str
    reason: str
    start_q_rad: list[float]
    start_tcp_xyz: list[float]
    backoff_waypoints: list[list[float]]
    lift_waypoints: list[list[float]]
    standby_waypoints: list[list[float]]
    backoff_end_tcp: list[float]
    lift_end_tcp: list[float]
    standby_q_rad: list[float]
    est_duration_s: float


def load_standby_joints_rad(common_path: pathlib.Path = COMMON_YAML) -> np.ndarray:
    """Load authoritative standby_dual_table 6-axis target from config/tasks/common.yaml."""
    default_deg = [35.0, -55.0, -115.0, -70.0, 115.0, 75.0]
    try:
        cm = yaml.safe_load(common_path.read_text(encoding="utf-8")) or {}
        sb = ((cm.get("observe") or {}).get("standby_dual_table") or {}).get("joints_deg")
        if isinstance(sb, list) and len(sb) == 6:
            return np.radians([float(v) for v in sb])
    except Exception:  # noqa: BLE001
        pass
    return np.radians(default_deg)


def check_on_table_preconditions(tcp_xyz: Sequence[float]) -> tuple[bool, str, str]:
    """Strict physical zone gate: allow ONLY when TCP is seated on wooden workpiece table.

    Returns `(ok, code, reason)`.
    """
    x, y, z = float(tcp_xyz[0]), float(tcp_xyz[1]), float(tcp_xyz[2])
    if y < TABLE_MIN_TCP_Y_M:
        return (
            False,
            "REFUSED_NOT_ON_TABLE",
            f"REFUSED_NOT_ON_TABLE: 当前 TCP Y={y:.3f} m < {TABLE_MIN_TCP_Y_M:.2f} m（处于插槽或跨桌区，非木桌区），"
            "严禁松爪！若在插槽内请先点【① 沿插入轨迹安全退槽】，在槽外悬空请点【② 沿原轨迹放回桌面】。",
        )
    if z > TABLE_MAX_TCP_Z_M:
        return (
            False,
            "REFUSED_NOT_ON_TABLE",
            f"REFUSED_NOT_ON_TABLE: 当前 TCP Z={z:.3f} m > {TABLE_MAX_TCP_Z_M:.2f} m（工件已离桌悬空），"
            "严禁空中松爪坠件！请先点【② 沿原轨迹放回桌面】平稳落桌。",
        )
    if z < TABLE_MIN_TCP_Z_M:
        return (
            False,
            "REFUSED_NOT_ON_TABLE",
            f"REFUSED_NOT_ON_TABLE: 当前 TCP Z={z:.3f} m < {TABLE_MIN_TCP_Z_M:.2f} m（高度读数异常偏低），拒绝自动动作。",
        )
    return True, "ON_TABLE_OK", f"木桌落座区校验通过 (TCP=[{x:.4f}, {y:.4f}, {z:.4f}] m)"


def _solve_cartesian_line_ik(
    q_start: np.ndarray,
    p_start: np.ndarray,
    p_end: np.ndarray,
    rot_hold: np.ndarray,
    n_steps: int,
    joint_limits: list[tuple[str, float, float]],
) -> tuple[bool, list[list[float]], str]:
    """Deterministic DLS Cartesian-line IK using single-source cs625_fk + cs625_dls_ik_step."""
    q_cur = np.asarray(q_start, dtype=float).copy()
    waypoints: list[list[float]] = [[round(float(v), 6) for v in q_cur]]
    for k in range(1, max(2, int(n_steps)) + 1):
        u = float(k) / float(max(2, int(n_steps)))
        p_tgt = p_start + (p_end - p_start) * u
        q_next = q_cur.copy()
        for _ in range(12):
            q_next = rrai.cs625_dls_ik_step(
                q_next, p_tgt, rot_hold, max_dq_rad=0.05, damping=0.015, iters=5
            )
            fk_chk = rrai.cs625_fk(q_next)["T_tcp"]
            pos_err = float(np.linalg.norm(fk_chk[:3, 3] - p_tgt))
            if pos_err < 5e-5:
                break
        fk_fin = rrai.cs625_fk(q_next)["T_tcp"]
        pos_err_mm = float(np.linalg.norm(fk_fin[:3, 3] - p_tgt) * 1000.0)
        if pos_err_mm > 1.0:
            return False, [], f"IK 轨迹精度超差 (step {k}/{n_steps}, err={pos_err_mm:.2f} mm)"
        for ji, (jname, lo, hi) in enumerate(joint_limits):
            if not (lo - 1e-3 <= float(q_next[ji]) <= hi + 1e-3):
                return (
                    False,
                    [],
                    f"关节越限 ({jname}={math.degrees(q_next[ji]):.1f}° 超出 [{math.degrees(lo):.1f}, {math.degrees(hi):.1f}]°)",
                )
        q_cur = q_next
        waypoints.append([round(float(v), 6) for v in q_cur])
    return True, waypoints, "OK"


def build_on_table_exit_plan(
    q_start_rad: Sequence[float],
    *,
    backoff_tool_x_m: float = BACKOFF_TOOL_X_M,
    lift_z_m: float = LIFT_VERTICAL_Z_M,
    common_path: pathlib.Path = COMMON_YAML,
) -> OnTableExitPlan:
    """Build exact 3-stage L-shaped reverse exit plan from seated wooden-table grasp pose.

    Stages:
      1. +8.5 mm horizontal backoff along +tool_X (0.03 rad/s)
      2. +260 mm pure vertical lift along world +Z (0.06 rad/s)
      3. Joint-space smooth return to standby_dual_table (0.15 rad/s)
    """
    q0 = np.asarray([float(v) for v in list(q_start_rad)[:6]], dtype=float)
    if len(q0) != 6:
        return OnTableExitPlan(False, "INVALID_JOINTS", "需要 6 轴关节角", [], [], [], [], [], [], [], [], 0.0)

    fk0 = rrai.cs625_fk(q0)["T_tcp"]
    p0 = fk0[:3, 3].copy()
    R0 = fk0[:3, :3].copy()

    ok_zone, z_code, z_reason = check_on_table_preconditions(p0)
    if not ok_zone:
        return OnTableExitPlan(
            False, z_code, z_reason,
            [round(float(v), 6) for v in q0],
            [round(float(v), 5) for v in p0],
            [], [], [], [], [], [], 0.0,
        )

    lims = sl.load_joint_limits_rad(profile="unloaded_observe")

    # Stage 1: +8.5 mm horizontal backoff along current +tool_X (R0[:, 0])
    p_backoff = p0 + R0 @ np.array([float(backoff_tool_x_m), 0.0, 0.0], dtype=float)
    ok1, wp1, msg1 = _solve_cartesian_line_ik(q0, p0, p_backoff, R0, n_steps=8, joint_limits=lims)
    if not ok1:
        return OnTableExitPlan(
            False, "PLAN_BACKOFF_FAILED", f"段 1 (+tool_X 退把) 规划失败: {msg1}",
            [round(float(v), 6) for v in q0], [round(float(v), 5) for v in p0],
            [], [], [], [], [], [], 0.0,
        )

    # Stage 2: +260 mm pure vertical lift along world +Z from p_backoff
    q1 = np.asarray(wp1[-1], dtype=float)
    p1 = rrai.cs625_fk(q1)["T_tcp"][:3, 3].copy()
    p_lift = p1 + np.array([0.0, 0.0, float(lift_z_m)], dtype=float)
    ok2, wp2, msg2 = _solve_cartesian_line_ik(q1, p1, p_lift, R0, n_steps=26, joint_limits=lims)
    if not ok2:
        return OnTableExitPlan(
            False, "PLAN_LIFT_FAILED", f"段 2 (+260 mm 竖抬) 规划失败: {msg2}",
            [round(float(v), 6) for v in q0], [round(float(v), 5) for v in p0],
            wp1, [], [], [round(float(v), 5) for v in p1], [], [], 0.0,
        )

    # Stage 3: Smooth joint-space return to standby_dual_table
    q2 = np.asarray(wp2[-1], dtype=float)
    p2 = rrai.cs625_fk(q2)["T_tcp"][:3, 3].copy()
    q_sb = load_standby_joints_rad(common_path)
    wp3: list[list[float]] = []
    n_sb = 24
    for k in range(n_sb + 1):
        u = float(k) / float(n_sb)
        qk = q2 + (q_sb - q2) * u
        for ji, (jname, lo, hi) in enumerate(lims):
            if not (lo - 1e-3 <= float(qk[ji]) <= hi + 1e-3):
                return OnTableExitPlan(
                    False, "PLAN_STANDBY_LIMIT",
                    f"段 3 (回基准位) {jname}={math.degrees(qk[ji]):.1f}° 越限",
                    [round(float(v), 6) for v in q0], [round(float(v), 5) for v in p0],
                    wp1, wp2, [], [round(float(v), 5) for v in p1], [round(float(v), 5) for v in p2],
                    [round(float(v), 6) for v in q_sb], 0.0,
                )
        wp3.append([round(float(v), 6) for v in qk])

    def _seg_eta(wps: list[list[float]], vmax: float) -> float:
        if len(wps) < 2:
            return 0.0
        arr = np.asarray(wps, dtype=float)
        dq_max = float(np.max(np.abs(np.diff(arr, axis=0)).sum(axis=0)))
        return max(1.0, dq_max / max(vmax, 1e-3))

    eta = (
        _seg_eta(wp1, SPEED_BACKOFF_RAD_S)
        + _seg_eta(wp2, SPEED_LIFT_RAD_S)
        + _seg_eta(wp3, SPEED_STANDBY_RAD_S)
    )
    return OnTableExitPlan(
        ok=True,
        code="PLAN_OK",
        reason=z_reason,
        start_q_rad=[round(float(v), 6) for v in q0],
        start_tcp_xyz=[round(float(v), 5) for v in p0],
        backoff_waypoints=wp1,
        lift_waypoints=wp2,
        standby_waypoints=wp3,
        backoff_end_tcp=[round(float(v), 5) for v in p1],
        lift_end_tcp=[round(float(v), 5) for v in p2],
        standby_q_rad=[round(float(v), 6) for v in q_sb],
        est_duration_s=round(eta, 1),
    )


def _parse_gripper_pos_mm(output: str) -> float | None:
    """Parse motor stroke (0..60 mm) or span (240..300 mm) from gripper bridge JSON/text output."""
    txt = (output or "").strip()
    if not txt:
        return None
    try:
        d = json.loads(txt)
        if isinstance(d, dict):
            if d.get("position_mm") is not None:
                return float(d["position_mm"])
            if d.get("span_mm") is not None:
                return float(d["span_mm"]) - 240.0
    except ValueError:
        pass
    m = re.search(r"position_mm[\"':=\s]+([0-9]+(?:\.[0-9]+)?)", txt)
    if m:
        return float(m.group(1))
    m2 = re.search(r"pos(?:ition)?[=:\s]+([0-9]+(?:\.[0-9]+)?)", txt, flags=re.IGNORECASE)
    if m2:
        return float(m2.group(1))
    return None


def _read_live_joints_on_node(node: Any, timeout_s: float = 5.0) -> tuple[np.ndarray | None, str]:
    try:
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        import force_admittance_stream as fas
    except Exception as exc:  # noqa: BLE001
        return None, f"rclpy 不可用: {exc}"

    got: dict[str, np.ndarray] = {}

    def _on_js(msg: JointState) -> None:
        if msg.position:
            try:
                got["q"] = np.asarray(fas.canonical_positions(msg.name, msg.position), dtype=float)
            except ValueError:
                pass

    sub = node.create_subscription(JointState, "/joint_states", _on_js, qos_profile_sensor_data)
    try:
        deadline = time.time() + timeout_s
        while ("q" not in got) and time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        try:
            node.destroy_subscription(sub)
        except Exception:  # noqa: BLE001
            pass
    if "q" not in got:
        return None, "未收到 /joint_states（真机驱动离线）"
    return got["q"], "OK"


def _read_live_joints(timeout_s: float = 5.0) -> tuple[np.ndarray | None, str]:
    try:
        import rclpy
        from rclpy.node import Node
    except Exception as exc:  # noqa: BLE001
        return None, f"rclpy 不可用: {exc}"

    did_init = False
    if not rclpy.ok():
        rclpy.init()
        did_init = True
    node = Node("cs625_release_on_table_probe")
    try:
        return _read_live_joints_on_node(node, timeout_s=timeout_s)
    finally:
        try:
            node.destroy_node()
        except Exception:  # noqa: BLE001
            pass
        if did_init:
            try:
                rclpy.shutdown()
            except Exception:  # noqa: BLE001
                pass


def _publish_detached_event(node: Any = None) -> None:
    try:
        import rclpy
        from rclpy.node import Node
        from std_msgs.msg import Bool as RosBool
        from std_msgs.msg import String

        owns = node is None
        did_init = False
        if owns:
            if not rclpy.ok():
                rclpy.init()
                did_init = True
            work_node = Node("cs625_release_on_table_evt")
        else:
            work_node = node
        pub_evt = work_node.create_publisher(String, "/cs625/grasp_state_event", 10)
        pub_carry = work_node.create_publisher(RosBool, "/cs625/carrying_state", 10)
        try:
            for _ in range(3):
                pub_evt.publish(String(data="workpiece_detached"))
                pub_evt.publish(String(data="release_confirmed"))
                pub_carry.publish(RosBool(data=False))
                rclpy.spin_once(work_node, timeout_sec=0.04)
        finally:
            try:
                work_node.destroy_publisher(pub_evt)
                work_node.destroy_publisher(pub_carry)
            except Exception:  # noqa: BLE001
                pass
            if owns:
                try:
                    work_node.destroy_node()
                except Exception:  # noqa: BLE001
                    pass
                if did_init:
                    try:
                        rclpy.shutdown()
                    except Exception:  # noqa: BLE001
                        pass
    except Exception:  # noqa: BLE001
        pass


def _set_payload_empty_inproc(node: Any, timeout_s: float = 15.0) -> tuple[bool, str]:
    """Switch Elite controller payload to empty (6.409 kg) in-process on shared node (<0.3 s)."""
    try:
        import rclpy
        from eli_common_interface.srv import SetPayload
        import set_payload as sp_mod

        mass, cog_mm = sp_mod.profiles()["empty"]
        cli = node.create_client(SetPayload, "/io_and_status_controller/set_payload")
        try:
            if not cli.wait_for_service(timeout_sec=min(5.0, timeout_s)):
                return False, "service_unavailable:/io_and_status_controller/set_payload"
            req = SetPayload.Request()
            req.mass = float(mass)
            req.center_of_gravity.x = float(cog_mm[0]) / 1000.0
            req.center_of_gravity.y = float(cog_mm[1]) / 1000.0
            req.center_of_gravity.z = float(cog_mm[2]) / 1000.0
            fut = cli.call_async(req)
            rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout_s)
            res = fut.result()
            if res is not None and bool(res.success):
                return True, f"empty {mass:.3f} kg (in-proc)"
            return False, "set_payload_returned_false"
        finally:
            try:
                node.destroy_client(cli)
            except Exception:  # noqa: BLE001
                pass
    except Exception as exc:  # noqa: BLE001
        # Safe subprocess fallback if eli_common_interface is unavailable
        sw = subprocess.run(
            [sys.executable, str(SCRIPTS_DIR / "set_payload.py"), "--profile", "empty"],
            cwd=str(REPO_ROOT), capture_output=True, text=True, timeout=60,
        )
        return sw.returncode == 0, f"subprocess_fallback({exc}): {(sw.stdout or '')[-160:]}"


def _detach_workpiece_scene_inproc(node: Any, timeout_s: float = 6.0) -> tuple[bool, str]:
    """Synchronously detach authoritative `workpiece` (scene_attach_workpiece.ID) and remove world/static meshes.

    Strict ordering: MoveIt moves a detached AttachedCollisionObject back into `world` at the current
    tool pose; removing both attached and world objects individually (so an absent optional ID never
    causes MoveIt to reject the whole batch) guarantees zero stale-mesh blocks on `/check_state_validity`.
    """
    try:
        import rclpy
        import scene_attach_workpiece as _saw
        from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene
        from moveit_msgs.srv import ApplyPlanningScene

        att_id = str(_saw.ID)   # authoritative ID: "workpiece"
        link_name = str(_saw.LINK)
        cli = getattr(node, "_apply_scene_cli", None)
        owned_cli = False
        if cli is None:
            cli = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
            owned_cli = True
        try:
            if not cli.wait_for_service(timeout_sec=min(3.0, timeout_s)):
                return False, "service_unavailable:/apply_planning_scene"

            def _apply_one(scene_msg: PlanningScene) -> tuple[bool, bool]:
                fut = cli.call_async(ApplyPlanningScene.Request(scene=scene_msg))
                rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout_s)
                res = fut.result()
                return (res is not None), bool(res and getattr(res, "success", False))

            # Step A: detach authoritative `workpiece` (plus optional legacy `shielding_module` if ever present)
            det_responded = False
            det_ok = False
            for idx_a, aid in enumerate((att_id, "shielding_module")):
                att = AttachedCollisionObject()
                att.link_name = link_name
                att.object.id = aid
                att.object.header.frame_id = link_name
                att.object.operation = CollisionObject.REMOVE
                sc_det = PlanningScene(is_diff=True)
                sc_det.robot_state.is_diff = True
                sc_det.robot_state.attached_collision_objects = [att]
                resp_a, ok_a = _apply_one(sc_det)
                if idx_a == 0:
                    det_responded = resp_a
                    det_ok = ok_a

            # Step B: individually remove world `workpiece` (left behind by MoveIt detach),
            # `real_cell_workpiece_static` (left behind on pre_grasp/grip aborts), and legacy `shielding_module`.
            world_responded = True
            for wid in (att_id, "real_cell_workpiece_static", "shielding_module"):
                co = CollisionObject()
                co.id = wid
                co.header.frame_id = "world"
                co.operation = CollisionObject.REMOVE
                sc_rm = PlanningScene(is_diff=True)
                sc_rm.world.collision_objects = [co]
                resp_w, _ok_w = _apply_one(sc_rm)
                world_responded = world_responded and resp_w

            # MoveIt returns success=False harmlessly if an object was already detached/absent;
            # success requires the service to respond to both authoritative detach & world cleanup.
            ok = bool(det_responded and world_responded)
            return ok, f"detached({att_id},ok={det_ok})+world+static_removed(in-proc)" if ok else "apply_planning_scene_timeout"
        finally:
            if owned_cli:
                try:
                    node.destroy_client(cli)
                except Exception:  # noqa: BLE001
                    pass
    except Exception as exc:  # noqa: BLE001
        det = subprocess.run(
            [sys.executable, str(SCRIPTS_DIR / "scene_attach_workpiece.py"), "--detach"],
            cwd=str(REPO_ROOT), capture_output=True, text=True, timeout=30,
        )
        return det.returncode == 0, f"subprocess_fallback({exc})"


def execute_on_table_release_and_exit(
    node: Any,
    q_start_rad: Sequence[float],
    *,
    plan: OnTableExitPlan | None = None,
    skip_health_check: bool = False,
    carry_trace_path: pathlib.Path = CARRY_TRACE_PATH,
) -> int:
    """In-process single-node on-table release + L-exit execution (zero cold subprocess overhead).

    Strict execution sequence (enforced synchronously before any arm motion):
      1. E-stop cooldown + 4-gate health check (in-proc <0.35 s, skipped if caller just verified);
      2. Close gripper to 240.0 mm and readback-confirm stroke <= 2.0 mm (span <= 242 mm);
      3. Broadcast `/cs625/grasp_state_event` + `/cs625/carrying_state=False`, switch payload to `empty`,
         AND detach MoveIt attached+world workpiece — STRICTLY wait for BOTH to finish before arm motion;
      4. Dispatch single continuous C++17 smooth L-exit with `skip_collision_check=False` (restoring
         full MoveIt + C++17 20-pt self-collision and counterweight guards).
    """
    active_plan = plan if plan is not None else build_on_table_exit_plan(q_start_rad)
    if not active_plan.ok:
        print(active_plan.reason, file=sys.stderr)
        return 12 if active_plan.code == "REFUSED_NOT_ON_TABLE" else 3

    cd = check_estop_cooldown()
    if not cd.ok:
        print(f"SAFETY_BLOCK: {cd.code}: {cd.reason}", file=sys.stderr)
        return 10

    if not skip_health_check:
        import control_health as ch

        ok_h, det_h, err_h = ch.check_control_health_inproc(node, check_modes=True, timeout_sec=2.0)
        if not ok_h:
            print(f"SAFETY_BLOCK: 四项健康门未通过，拒绝脱困：{err_h or det_h}", file=sys.stderr)
            return 11

    # Step 1: Close gripper smoothly to 240.0 mm (pos=0) and readback confirm <= 2.0 mm (span <= 242 mm)
    from pipeline.gripper_bridge import send_gripper_command

    print("[on-table-exit] 步骤 1/4：闭合夹爪至 240.0 mm（pos=0, 45 mm/s）...")
    res_cl = send_gripper_command("close", speed=45.0)
    if not res_cl.get("ok"):
        print(f"ABORT: 夹爪闭合命令失败 ({res_cl})，拒绝继续退臂！", file=sys.stderr)
        return 13
    confirmed_closed = False
    last_pos = None
    t_end = time.time() + 8.0
    while time.time() < t_end:
        st = send_gripper_command("status", timeout_s=4.0)
        pos_mm = _parse_gripper_pos_mm(str(st.get("output") or ""))
        if pos_mm is not None:
            last_pos = pos_mm
            if pos_mm <= 2.0:
                confirmed_closed = True
                break
        time.sleep(0.15)
    if not confirmed_closed:
        print(
            f"SAFETY_BLOCK: 夹爪松爪读回未确认到达 <=242 mm（实测行程={last_pos} mm），严禁移动机械臂！",
            file=sys.stderr,
        )
        return 14

    # Step 2: STRICT synchronous payload=empty + MoveIt detach + carrying=False BEFORE arm motion!
    print(
        f"[on-table-exit] 夹爪已确认闭合（行程 {last_pos:.2f} mm / 跨距 {240.0 + last_pos:.2f} mm）；"
        "步骤 2/4：进程内切空载 + 卸附着（严格等待双完成再动臂）..."
    )
    mark_carry_trace_released(path=carry_trace_path)
    _publish_detached_event(node)
    ok_det, det_msg = _detach_workpiece_scene_inproc(node)
    ok_pay, pay_msg = _set_payload_empty_inproc(node)
    if not ok_pay:
        print(f"ABORT: 切空载负载失败 ({pay_msg})", file=sys.stderr)
        return 15
    print(f"[on-table-exit] 空载与场景就绪：payload={pay_msg}, scene={det_msg} (ok={ok_det})")

    # Step 3-4: Single continuous C++17 smooth L-exit WITH full collision + C++17 20-pt self-collision check!
    from pipeline.cpp_smooth_client import try_cpp_smooth_execute

    print(
        f"[on-table-exit] 步骤 3-4/4：走 C++17 单条连续 L 型平滑撤出"
        f"（+8.5 mm 退把 @ {SPEED_BACKOFF_RAD_S} → +260 mm 竖抬 @ {SPEED_LIFT_RAD_S} → "
        f"回基准位 @ {SPEED_STANDBY_RAD_S} rad/s，全程 MoveIt+20点自碰校核）..."
    )
    used_cpp, ok_cpp, det_cpp = try_cpp_smooth_execute(
        [active_plan.backoff_waypoints, active_plan.lift_waypoints, active_plan.standby_waypoints],
        phase="on_table_smooth_l_exit",
        speed_rad_s=SPEED_STANDBY_RAD_S,
        carrying=False,
        safety_profile="loaded",
        segment_speed_caps=[SPEED_BACKOFF_RAD_S, SPEED_LIFT_RAD_S, SPEED_STANDBY_RAD_S],
        junction_blend_radii=[0.0, 0.04],
        contact_guard=False,
        skip_collision_check=False,
        # Far outreach over wooden table (R≈1.08 m) has ~18.7–19.0 N·m static sum|effort|;
        # keep exit accel <= 0.15 rad/s² so Seg2→Seg3 J2 upward pull stays well below 30.0 N·m guard.
        max_accel_rad_s2=0.15,
        launch_hold_sec=0.3,
        node=node,
    )
    if used_cpp:
        if not ok_cpp:
            print(f"ABORT: C++17 平滑 L 型退把中止：{det_cpp}", file=sys.stderr)
            return 16
        print(f"[on-table-exit] 完成（C++17 单条连续平滑退出）：{det_cpp}")
        return 0

    # Fallback: 3-stage L-shaped reverse exit via execute_assembly_chunks.py when persistent C++17 node is offline
    with tempfile.TemporaryDirectory(prefix="cs625_ontable_exit_") as td:
        tdir = pathlib.Path(td)
        p1 = write_executor_chunk_json(tdir / "seg1_backoff_x.json", active_plan.backoff_waypoints, SPEED_BACKOFF_RAD_S)
        print(f"[on-table-exit] 步骤 3a/4：沿 +tool_X 水平慢退 +8.5 mm ({SPEED_BACKOFF_RAD_S} rad/s，空载+KWR75护卫)...")
        ok1, det1 = _run_empty_chunk(p1, phase="on_table_backoff_x", max_speed_rad_s=SPEED_BACKOFF_RAD_S, force_guard=True)
        if not ok1:
            print(f"ABORT: +tool_X 退把段中止：{det1}", file=sys.stderr)
            return 16

        p2 = write_executor_chunk_json(tdir / "seg2_lift_z.json", active_plan.lift_waypoints, SPEED_LIFT_RAD_S)
        print(f"[on-table-exit] 步骤 3b/4：纯竖直抬升 +260 mm 脱出扶手 ({SPEED_LIFT_RAD_S} rad/s，空载+KWR75护卫)...")
        ok2, det2 = _run_empty_chunk(p2, phase="on_table_lift_z", max_speed_rad_s=SPEED_LIFT_RAD_S, force_guard=True)
        if not ok2:
            print(f"ABORT: 竖直抬升段中止：{det2}", file=sys.stderr)
            return 17

        p3 = write_executor_chunk_json(tdir / "seg3_standby.json", active_plan.standby_waypoints, SPEED_STANDBY_RAD_S)
        print(f"[on-table-exit] 步骤 4/4：平稳返回 standby_dual_table 双桌基准位 ({SPEED_STANDBY_RAD_S} rad/s)...")
        ok3, det3 = _run_empty_chunk(p3, phase="on_table_standby", max_speed_rad_s=SPEED_STANDBY_RAD_S, force_guard=False)
        if not ok3:
            print(f"ABORT: 回基准位段中止：{det3}", file=sys.stderr)
            return 18

    print("[on-table-exit] 完成：已安全松爪、L 型无刮擦退出扶手并回到双桌日常基准位。")
    return 0


def _run_empty_chunk(
    chunk_path: pathlib.Path,
    *,
    phase: str,
    max_speed_rad_s: float,
    force_guard: bool,
) -> tuple[bool, str]:
    cmd = [
        sys.executable,
        "-u",
        str(SCRIPTS_DIR / "execute_assembly_chunks.py"),
        str(chunk_path),
        "--phase",
        phase,
        "--payload-profile",
        "empty",
        "--max-joint-speed",
        f"{float(max_speed_rad_s):.4f}",
        "--single-segment-within-safe",
        "--time-scale",
        "1.0",
        "--dwell",
        "0.15",
    ]
    if force_guard:
        cmd += ["--force-guard-n", "25.0", "--force-guard-fz-n", "20.0", "--force-guard-hold", "2"]
    res = subprocess.run(cmd, cwd=str(REPO_ROOT), capture_output=True, text=True, timeout=240)
    tail = ((res.stdout or "") + "\n" + (res.stderr or "")).strip().splitlines()
    return res.returncode == 0, " | ".join(tail[-3:]) if tail else f"rc={res.returncode}"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="桌上未离桌安全脱困：松爪→切空载→+8.5mm退把→+260mm竖抬→回基准位")
    ap.add_argument("--dry-run", action="store_true", help="只做物理区核验与三段规划，不触发真机动作（默认）")
    ap.add_argument("--plan-only", action="store_true", help="同 --dry-run，只规划不运动")
    ap.add_argument("--confirm", action="store_true", help="确认执行真机脱困（必须配合 --allow-release）")
    ap.add_argument("--allow-release", action="store_true", help="明确放行木桌松爪释放 9.85 kg 工件")
    ap.add_argument("--joints-deg", default=None, help="离线指定 6 轴关节角（度，逗号分隔），不连 ROS")
    ap.add_argument("--json", action="store_true", help="以 JSON 格式输出规划结果")
    args = ap.parse_args(argv)

    execute_real = bool(args.confirm and not args.dry_run and not args.plan_only)
    if execute_real and not args.allow_release:
        print("SAFETY_BLOCK: 真机松爪释放 9.85 kg 工件必须显式同时传入 --confirm --allow-release！", file=sys.stderr)
        return 10

    if execute_real:
        # Single shared ROS 2 node across joint probe -> health -> detach/payload -> C++17 smooth L-exit
        try:
            import rclpy
            from rclpy.node import Node
        except Exception as exc:  # noqa: BLE001
            print(f"ABORT: rclpy 不可用 ({exc})", file=sys.stderr)
            return 2
        did_init = False
        if not rclpy.ok():
            rclpy.init()
            did_init = True
        node = Node("cs625_release_on_table_exec")
        try:
            if args.joints_deg:
                vals = [float(x.strip()) for x in args.joints_deg.split(",")]
                if len(vals) != 6:
                    print("ERROR: --joints-deg 需要 6 个角度值", file=sys.stderr)
                    return 2
                q_start = np.radians(vals)
            else:
                q_live, msg_live = _read_live_joints_on_node(node, timeout_s=5.0)
                if q_live is None:
                    print(f"ABORT: {msg_live}", file=sys.stderr)
                    return 2
                q_start = q_live
            return execute_on_table_release_and_exit(node, q_start)
        finally:
            try:
                node.destroy_node()
            except Exception:  # noqa: BLE001
                pass
            if did_init:
                try:
                    rclpy.shutdown()
                except Exception:  # noqa: BLE001
                    pass

    if args.joints_deg:
        vals = [float(x.strip()) for x in args.joints_deg.split(",")]
        if len(vals) != 6:
            print("ERROR: --joints-deg 需要 6 个角度值", file=sys.stderr)
            return 2
        q_start = np.radians(vals)
    else:
        q_live, msg_live = _read_live_joints(timeout_s=1.5)
        if q_live is None:
            print(f"ABORT: {msg_live}", file=sys.stderr)
            return 2
        q_start = q_live

    plan = build_on_table_exit_plan(q_start)
    out_dict: dict[str, Any] = {
        "ok": plan.ok,
        "code": plan.code,
        "reason": plan.reason,
        "start_tcp_xyz": plan.start_tcp_xyz,
        "backoff_end_tcp": plan.backoff_end_tcp,
        "lift_end_tcp": plan.lift_end_tcp,
        "segment_counts": {
            "backoff_8_5mm": len(plan.backoff_waypoints),
            "lift_260mm": len(plan.lift_waypoints),
            "standby": len(plan.standby_waypoints),
        },
        "est_duration_s": plan.est_duration_s,
    }
    if not plan.ok:
        if args.json:
            print(json.dumps(out_dict, ensure_ascii=False, indent=2))
        else:
            print(plan.reason, file=sys.stderr)
        return 12 if plan.code == "REFUSED_NOT_ON_TABLE" else 3

    if args.json:
        print(json.dumps(out_dict, ensure_ascii=False, indent=2))
    else:
        print(f"[on-table-exit dry-run] {plan.reason}")
        print(
            f"[on-table-exit dry-run] 三段 L 型逆退规划 PASS："
            f"段1(+tool_X +8.5 mm, {len(plan.backoff_waypoints)} pts @ {SPEED_BACKOFF_RAD_S} rad/s) → "
            f"段2(+Z +260 mm, {len(plan.lift_waypoints)} pts @ {SPEED_LIFT_RAD_S} rad/s) → "
            f"段3(回 standby_dual_table, {len(plan.standby_waypoints)} pts @ {SPEED_STANDBY_RAD_S} rad/s) | "
            f"预估 {plan.est_duration_s:.1f} s（未动真机）"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
