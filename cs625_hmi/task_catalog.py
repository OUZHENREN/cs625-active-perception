"""Task catalog, legacy telemetry readers, and maintenance action registry for CS625 Web HMI.

Reads authoritative phase lists directly from config/tasks/{load,unload,full}_efficient.yaml,
reads measurement JSONs (workpiece_latest.json / slot_latest.json), environment model freshness,
robot TCP drive channels (50001/50003/50004), and verifies compiled C++17 binaries.
"""

from __future__ import annotations

import json
import pathlib
import sys
import time
from typing import Any

import yaml

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]

# Clean Chinese engineering phase labels (no redundant numeric literals in labels)
PHASE_LABELS: dict[str, str] = {
    "observe:workpiece_coarse_efficient": "工件粗观测",
    "observe:workpiece_coarse": "工件粗观测",
    "measure:workpiece_coarse": "工件粗测量",
    "nbv:workpiece": "主动视角规划",
    "observe:workpiece_fine": "工件精观测",
    "measure:workpiece_fine": "工件精测量",
    "observe:slot_coarse": "插槽粗观测",
    "observe:slot_fine": "插槽精观测",
    "measure:slot_fine": "插槽精测量",
    "observe:tables": "桌面观测",
    "model:slot": "插槽建模",
    "baseline": "回基准位",
    "pre_grasp": "预抓取",
    "gripper_init": "夹爪初始化",
    "grasp": "进入抓取",
    "grip": "夹爪撑紧",
    "lift": "工件抬升",
    "transit": "跨桌转运",
    "staging": "槽前就位",
    "pre_insert": "预插入",
    "insert": "柔顺插入",
    "straighten": "触底转正",
    "release": "松爪释放",
    "withdraw": "安全退出",
    # Unload flow phases
    "d1_staging": "槽前就位",
    "d2_init_before_slot": "入槽前初始化",
    "d2a_pre_insert": "预进入",
    "d2b_entrance_tilted": "倾斜入槽",
    "d2c_straighten": "槽内对正",
    "d3a_gripper_init": "夹爪初始化",
    "d3b_grip": "夹爪撑紧",
    "d3c_pull_test": "拉拔预试",
    "d3d_pull_check": "拉拔核验",
    "d3e_return": "回位卸力",
    "d4_tilt_for_removal": "倾斜退槽",
    "d5_extract_*": "拔出工件",
    "d5_extract": "拔出工件",
    "d6a_lift": "抬升工件",
    "d6b_transit": "跨桌回运",
    "d7a_place_pre_grasp": "放回预位",
    "d7b_place_grasp": "放回台面",
    "d8_release": "松爪释放",
    "d8b_init_before_retreat": "撤离前初始化",
    "d9a_withdraw": "安全退出",
    "d9b_lift": "抬升撤离",
    "d9c_baseline": "回基准位",
}

PHASE_GROUPS: dict[str, str] = {
    "observe:": "感知",
    "measure:": "感知",
    "nbv:": "感知",
    "model:": "建模",
    "pre_grasp": "抓取",
    "gripper_init": "抓取",
    "grasp": "抓取",
    "grip": "抓取",
    "lift": "转运",
    "transit": "转运",
    "staging": "转运",
    "pre_insert": "插装",
    "insert": "插装",
    "straighten": "插装",
    "release": "收尾",
    "withdraw": "收尾",
    "baseline": "换位",
}

JOINT_EFFORT_LIMITS_NM: dict[str, float] = {
    "shoulder_pan_joint": 730.0,
    "shoulder_lift_joint": 730.0,
    "elbow_joint": 430.0,
    "wrist_1_joint": 100.0,
    "wrist_2_joint": 100.0,
    "wrist_3_joint": 100.0,
}

# Maintenance & quick-pose actions unified from legacy VS Code tasks
MAINTENANCE_ACTIONS: dict[str, dict[str, Any]] = {
    "control_health": {
        "label": "四项健康检查",
        "group": "quick",
        "moves_robot": False,
        "cmd": [sys.executable, "scripts/control_health.py"],
        "hint": "只读校验通信套接字、控制器、关节状态与运行态",
    },
    "preflight_motion": {
        "label": "运动前就绪检查",
        "group": "quick",
        "moves_robot": False,
        "cmd": [sys.executable, "scripts/preflight_motion.py"],
        "hint": "只读检查时钟、碰撞场景与安全状态",
    },
    "rehang_after_manual": {
        "label": "切回远程重挂",
        "group": "quick",
        "moves_robot": False,
        "confirm_needed": True,
        "cmd": [sys.executable, "scripts/rehang_after_manual.py", "--apply", "--accept-drift"],
        "hint": "示教器切本地或手拖后对齐控制器记忆并重新挂起外部控制",
    },
    "goto_standby_dual_table": {
        "label": "回双桌日常基准位",
        "group": "quick",
        "moves_robot": True,
        "confirm_needed": True,
        "cmd": [sys.executable, "scripts/goto_park_pose.py", "--profile", "standby", "--execute"],
        "hint": "回到双桌日常待命基准位 standby_dual_table（不遮顶置 USB、距双桌最近；仅限通电日常作业间待机）",
    },
    "goto_park_pose": {
        "label": "回长期停机位(15cm海绵托盘)",
        "group": "quick",
        "moves_robot": True,
        "confirm_needed": True,
        "cmd": [sys.executable, "scripts/goto_park_pose.py", "--profile", "long_term", "--execute"],
        "hint": "过年/长假断电首选 [78,-116,-117,-37,90,78]°（开阔木桌 Y=0.809 m，可平放 530×767×150 mm 白色海绵托盘；距银色配重块 24.1 cm、KWR75 竖直 0°、工具底距木桌 15.6 cm；换垫块可用 --pad-height-cm 微调）",
    },
    "goto_park_suspended": {
        "label": "回长期悬空停机位(免垫块)",
        "group": "maint",
        "moves_robot": True,
        "confirm_needed": True,
        "cmd": [sys.executable, "scripts/goto_park_pose.py", "--profile", "suspended", "--execute"],
        "hint": "不便放垫块时的长期断电折中位 [35,-80,-135,-75,90,35]°（|τ_J4|=6.48 N·m、KWR75 弯矩 1.66 N·m、净空 94.7 mm）",
    },
    "goto_park_dry_run": {
        "label": "长期停机位安全预检",
        "group": "maint",
        "moves_robot": False,
        "cmd": [sys.executable, "scripts/goto_park_pose.py", "--profile", "long_term", "--dry-run"],
        "hint": "离线校验长期停机位关节限位与物理建议（不动臂）",
    },
    "goto_workpiece_coarse": {
        "label": "回工件粗观测位",
        "group": "quick",
        "moves_robot": True,
        "confirm_needed": True,
        "cmd": [sys.executable, "scripts/goto_workpiece_coarse.py", "--execute", "--allow-flip"],
        "hint": "回到效率主线起点（内置标准停车→粗观测换位许可）",
    },
    "record_park_pose": {
        "label": "记录当前停车位",
        "group": "maint",
        "moves_robot": False,
        "cmd": [sys.executable, "scripts/goto_park_pose.py", "--record"],
        "hint": "将当前六轴关节角写入 common.yaml（不动臂）",
    },
    "goto_slot_fine_plan": {
        "label": "插槽精观测位（仅规划）",
        "group": "maint",
        "moves_robot": False,
        "cmd": [sys.executable, "scripts/goto_slot_fine.py"],
        "hint": "仅规划到插槽精观测位，不触发真机运动",
    },
    "goto_tool_change": {
        "label": "回易拆装位",
        "group": "maint",
        "moves_robot": True,
        "confirm_needed": True,
        "cmd": [sys.executable, "scripts/goto_tool_change_pose.py", "--execute", "--max-joint-speed", "0.02"],
        "hint": "低速移动至夹爪/传感器拆装位",
    },
    "goto_tool_install": {
        "label": "回末端工具安装位",
        "group": "maint",
        "moves_robot": True,
        "confirm_needed": True,
        "cmd": [
            sys.executable, "scripts/goto_tool_change_pose.py",
            "--pose-file", "runtime/tool_install_pose.json",
            "--execute", "--max-joint-speed", "0.02",
        ],
        "hint": "低速关节模式回到末端工具安装位",
    },
    "freedrive_dry_run": {
        "label": "官方拖拽安全预检",
        "group": "maint",
        "moves_robot": False,
        "cmd": [sys.executable, "scripts/freedrive_guard.py", "--dry-run"],
        "hint": "干跑打印 freedrive_controller 切换与空载校验步骤",
    },
    "set_payload_empty": {
        "label": "设为空载负载",
        "group": "maint",
        "moves_robot": False,
        "cmd": [sys.executable, "scripts/set_payload.py", "--profile", "empty"],
        "hint": "切换控制器负载参数为空载末端工具",
    },
    "set_payload_workpiece": {
        "label": "设为带件负载",
        "group": "maint",
        "moves_robot": False,
        "cmd": [sys.executable, "scripts/set_payload.py", "--profile", "workpiece"],
        "hint": "切换控制器负载参数为携带工件",
    },
    "set_speed_100": {
        "label": "速度滑块 100%",
        "group": "maint",
        "moves_robot": False,
        "cmd": [sys.executable, "scripts/set_speed_slider.py", "--fraction", "1.00"],
        "hint": "恢复默认 100% 真机速度滑块（由软件限速统一治理）",
    },
    "set_speed_50": {
        "label": "速度滑块 50%",
        "group": "maint",
        "moves_robot": False,
        "cmd": [sys.executable, "scripts/set_speed_slider.py", "--fraction", "0.50"],
        "hint": "临时下调至 50% 真机速度滑块",
    },
    "set_speed_30": {
        "label": "速度滑块 30%",
        "group": "maint",
        "moves_robot": False,
        "cmd": [sys.executable, "scripts/set_speed_slider.py", "--fraction", "0.30"],
        "hint": "设为保守 30% 真机速度滑块",
    },
    "gripper_delayed_close": {
        "label": "夹爪延迟闭合",
        "group": "maint",
        "moves_robot": True,
        "confirm_needed": True,
        "cmd": [sys.executable, "scripts/gripper_delayed_close.py", "--delay", "20", "--width", "0", "--unlock"],
        "hint": "倒计时 20 s 后闭合至 0 mm（用于单人取出卡滞工件）",
    },
    "release_on_table_and_exit": {
        "label": "⓪ 桌上未离桌脱困（松爪→退把→回基准位）",
        "group": "quick",
        "moves_robot": True,
        "confirm_needed": True,
        "cmd": [sys.executable, "scripts/release_on_table_and_exit.py", "--confirm", "--allow-release"],
        "hint": "【仅限工件稳坐木桌未离桌（TCP Z≤0.35 m 且 Y≥0.45 m）】严格顺序：闭合松爪至 ≤242 mm → 切空载并卸附着 → 沿 +tool_X 水平退把 +8.5 mm → 纯竖直抬升 +260 mm → 回双桌基准位；若在槽内或悬空自动拒止 REFUSED_NOT_ON_TABLE",
    },
    "retreat_and_return_table_exit": {
        "label": "一键退槽并放回桌面撤爪",
        "group": "quick",
        "moves_robot": True,
        "confirm_needed": True,
        "cmd": [
            sys.executable,
            "scripts/retreat_from_insert_trace.py",
            "--execute",
            "--chain-return",
            "--allow-release",
            "--release-and-exit",
        ],
        "hint": "【单进程无缝串联·消除槽顶卡顿·含释放 9.85 kg 工件】沿实录 6 轴轨迹退槽脱出滚轮 → 进程内切回 arm_controller → C++17 单条平滑放回木桌（落座校验 ≤5 mm）→ 松爪切空载 → L 型撤爪回双桌常驻位",
    },
    "retreat_from_insert_trace": {
        "label": "① 沿插入轨迹安全退槽",
        "group": "quick",
        "moves_robot": True,
        "confirm_needed": True,
        "cmd": [sys.executable, "scripts/retreat_from_insert_trace.py", "--execute"],
        "hint": "【严格两段第 1 步·仅限带件在槽内】按增量实录 6 轴关节轨迹精确倒放退回 pre_insert 悬停（含 25.0 N·m / 60 N 保护与带件物理互锁）；脱槽目视确认后再决定重插或放回桌面",
    },
    "return_workpiece_to_table": {
        "label": "② 沿原轨迹放回桌面",
        "group": "quick",
        "moves_robot": True,
        "confirm_needed": True,
        "cmd": [sys.executable, "scripts/return_workpiece_to_table.py", "--execute"],
        "hint": "【严格两段第 2 步·仅限带件在槽外】沿搬运轨迹连续线段投影 C++17 单条平滑落桌（落桌保持撑爪不松爪）；若仍在槽内自动拦截，须先点【① 沿插入轨迹安全退槽】",
    },
    "return_workpiece_to_table_and_exit": {
        "label": "② 沿原轨迹放回桌面（落桌后自动松爪撤出回基准位）",
        "group": "quick",
        "moves_robot": True,
        "confirm_needed": True,
        "cmd": [sys.executable, "scripts/return_workpiece_to_table.py", "--execute", "--allow-release", "--release-and-exit"],
        "hint": "【严格两段第 2 步·仅限带件在槽外】C++17 单条平滑放回桌面 → 校核落座偏差 ≤5 mm 后自动松爪切空载 → 单条平滑 L 型退把并回双桌基准位；若仍在槽内自动拦截",
    },
    "return_workpiece_to_table_dry": {
        "label": "放回桌面轨迹预检",
        "group": "maint",
        "moves_robot": False,
        "cmd": [sys.executable, "scripts/return_workpiece_to_table.py", "--dry-run"],
        "hint": "只读校验最近一次搬运/插槽轨迹连续性与限位（不动真机）",
    },
    "update_insert_spline_preview": {
        "label": "力控样条反向标定预览",
        "group": "maint",
        "moves_robot": False,
        "cmd": [sys.executable, "scripts/calibrate_insert_from_force_trace.py", "--update-spline"],
        "hint": "从实测零阻力轨迹提取 slot_frame 非线性样条节点（只读预览，不改配置）",
    },
    "ft_latency_dry": {
        "label": "力控延迟探针（干跑）",
        "group": "maint",
        "moves_robot": False,
        "cmd": [sys.executable, "scripts/ft_latency_probe.py", "--dry-run"],
        "hint": "离线检查 KWR75 延迟辨识参数",
    },
    "ft_health_check": {
        "label": "KWR75 过载后只读体检",
        "group": "maint",
        "moves_robot": False,
        "cmd": [sys.executable, "scripts/ft_health_check.py"],
        "hint": "不动臂采样 3 s 核对 KWR75D 零漂、自重与噪声",
    },
    "calibrate_from_force": {
        "label": "力控轨迹反向标定预览",
        "group": "maint",
        "moves_robot": False,
        "cmd": [sys.executable, "scripts/calibrate_insert_from_force_trace.py"],
        "hint": "分析最新柔顺插入轨迹并输出最优入口角与位姿差值（只读）",
    },
    "usb_calib_selftest": {
        "label": "顶置相机标定自检",
        "group": "maint",
        "moves_robot": False,
        "cmd": [sys.executable, "scripts/calibrate_overhead_usb.py", "--self-test"],
        "hint": "双相机共拍标定板与桌面单应性离线闭环自检",
    },
}


# Calibrated per-phase real-hardware measured durations (seconds, anchored to 2026-12-27 runs: ~105 s reuse / ~117 s full)
PHASE_EST_SEC: dict[str, float] = {
    "observe:workpiece_coarse_efficient": 0.8,
    "observe:workpiece_coarse": 0.8,
    "nbv:workpiece": 6.4,
    "measure:workpiece_fine": 5.5,
    "observe:slot_fine": 11.5,
    "observe:slot_coarse": 8.0,
    "pre_grasp": 19.0,
    "gripper_init": 0.0,
    "grasp": 0.0,
    "grip": 4.5,
    "lift": 18.0,
    "transit": 0.0,
    "staging": 0.0,
    "pre_insert": 0.0,
    "insert": 45.0,
    "straighten": 0.0,
    "release": 3.0,
    "withdraw": 7.0,
    "baseline": 0.0,
    "d1_staging": 6.0,
    "d2_init_before_slot": 0.5,
    "d2a_pre_insert": 5.0,
    "d2b_entrance_tilted": 14.0,
    "d2c_straighten": 10.0,
    "d3a_gripper_init": 0.5,
    "d3b_grip": 2.2,
    "d3c_pull_test": 1.5,
    "d3d_pull_check": 0.5,
    "d3e_return": 1.0,
    "d4_tilt_for_removal": 10.0,
    "d5_extract_*": 22.0,
    "d6a_lift": 4.5,
    "d6b_transit": 6.5,
    "d7a_place_pre_grasp": 5.0,
    "d7b_place_grasp": 4.5,
    "d8_release": 2.5,
    "d8b_init_before_retreat": 0.2,
    "d9a_withdraw": 4.0,
    "d9b_lift": 3.0,
    "d9c_baseline": 4.5,
}


def phase_est_sec(key: str) -> float:
    if key in PHASE_EST_SEC:
        return float(PHASE_EST_SEC[key])
    if key.startswith("d5_extract"):
        return 22.0
    if key.startswith("observe:"):
        return 12.0
    return 6.0


def phase_label(key: str) -> str:
    if key in PHASE_LABELS:
        return PHASE_LABELS[key]
    return key


def phase_group(key: str) -> str:
    for prefix, grp in PHASE_GROUPS.items():
        if key.startswith(prefix) or key == prefix:
            return grp
    if key.startswith("d"):
        return "卸料"
    return "装配"


def load_scope_phases(scope: str = "load") -> list[dict[str, Any]]:
    """Read authoritative efficiency phase list from config/tasks/<scope>_efficient.yaml."""
    if scope not in ("load", "unload", "full"):
        scope = "load"
    path = REPO_ROOT / "config" / "tasks" / f"{scope}_efficient.yaml"
    if not path.is_file():
        return []
    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    skip_env = bool(data.get("skip_environment_model", False))
    speeds = data.get("phase_speeds") or {}

    if scope == "full":
        raw_phases = list(data.get("phases_load") or data.get("phases") or []) + list(data.get("phases_unload") or [])
    else:
        raw_phases = list(data.get("phases") or [])

    out: list[dict[str, Any]] = []
    for idx, key in enumerate(raw_phases):
        k = str(key)
        sp_key = k.split(":", 1)[1] if ":" in k else k
        sp = speeds.get(sp_key) or {}
        default_checked = not (skip_env and k.startswith("model:"))
        out.append({
            "index": idx,
            "key": k,
            "label": phase_label(k),
            "group": phase_group(k),
            "default_checked": default_checked,
            "velocity": sp.get("velocity"),
            "joint_speed": sp.get("joint_speed"),
            "est_sec": phase_est_sec(k),
        })
    return out


def read_vision_measurements() -> dict[str, Any]:
    """Read runtime/measurements/{workpiece_latest,slot_latest}.json (restores VisionDataBox)."""
    out: dict[str, Any] = {}
    for target, fname in (("workpiece", "workpiece_latest.json"), ("slot", "slot_latest.json")):
        p = REPO_ROOT / "runtime" / "measurements" / fname
        if not p.is_file():
            out[target] = None
            continue
        try:
            d = json.loads(p.read_text(encoding="utf-8"))
            st = p.stat()
            pose = d.get("pose") or d.get("target_pose") or {}
            per_grp = d.get("per_group") or []
            if not pose and isinstance(per_grp, list) and per_grp and isinstance(per_grp[0], dict):
                pose = per_grp[0].get("pose_base") or {}
            t_xyz = pose.get("translation") or pose.get("xyz") or d.get("center_m")
            rep = d.get("repeatability") if isinstance(d.get("repeatability"), dict) else {}
            trans_rep = (
                d.get("translation_repeatability_mm")
                if d.get("translation_repeatability_mm") is not None
                else rep.get("translation_mm", d.get("pos_std_mm"))
            )
            rot_rep = (
                d.get("rotation_repeatability_deg")
                if d.get("rotation_repeatability_deg") is not None
                else rep.get("rotation_deg", d.get("rot_std_deg"))
            )
            ov_p = REPO_ROOT / "runtime" / "measurements" / f"{target}_overlay.jpg"
            out[target] = {
                "verdict": d.get("verdict") or ("OK" if d.get("ok") else "—"),
                "solver": d.get("solver"),
                "placement_mode": d.get("placement_mode"),
                "solve_ms": d.get("solve_ms"),
                "edge_residual_px": d.get("edge_residual_px"),
                "overlay_available": ov_p.is_file(),
                "coverage": d.get("coverage_median") if d.get("coverage_median") is not None else d.get("coverage"),
                "groups_trusted": d.get("credible_groups", d.get("trusted_groups", d.get("groups_ok"))),
                "groups_degraded": d.get("degenerate_groups_dropped", d.get("degraded_groups", 0)),
                "trans_rep_mm": round(float(trans_rep), 3) if isinstance(trans_rep, (int, float)) else trans_rep,
                "rot_rep_deg": round(float(rot_rep), 3) if isinstance(rot_rep, (int, float)) else rot_rep,
                "center_mm": [round(float(v) * 1000.0, 1) for v in t_xyz[:3]] if isinstance(t_xyz, (list, tuple)) and len(t_xyz) >= 3 else None,
                "updated_at": time.strftime("%m-%d %H:%M:%S", time.localtime(st.st_mtime)),
                "age_min": round((time.time() - st.st_mtime) / 60.0, 1),
            }
        except Exception:  # noqa: BLE001
            out[target] = None
    return out


def read_environment_model() -> dict[str, Any]:
    p = REPO_ROOT / "runtime" / "environment" / "latest" / "model.json"
    if not p.is_file():
        return {"present": False, "points": 0, "age_h": None, "fresh_ok": False}
    try:
        d = json.loads(p.read_text(encoding="utf-8"))
        age_h = (time.time() - p.stat().st_mtime) / 3600.0
        pts = int(d.get("valid_points") or d.get("total_points") or d.get("point_count") or d.get("points") or 0)
        return {
            "present": True,
            "points": pts,
            "age_h": round(age_h, 2),
            "fresh_ok": bool(age_h <= 2.0 and pts >= 12000),
        }
    except Exception:  # noqa: BLE001
        return {"present": True, "points": 0, "age_h": None, "fresh_ok": False}


def detect_drive_channels() -> int:
    """Count active Elite CS625 TCP sockets on 50001/50003/50004 (from cs625_panel.py)."""
    count = 0
    for path in ("/proc/net/tcp", "/proc/net/tcp6"):
        try:
            lines = pathlib.Path(path).read_text(encoding="utf-8").splitlines()[1:]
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


def probe_cpp_nodes() -> list[dict[str, Any]]:
    """Verify real compiled C++17 executables under install/ (never hardcoded)."""
    specs = [
        ("常驻平滑执行器与125Hz卫士", "cs625_motion_adapter", "cs625_persistent_planner_executor", "/cs625/executor/execute_trajectory · C2圆角融合 · |M|≤22Nm"),
        ("实时导纳与拖拽节点", "cs625_motion_adapter", "cs625_realtime_admittance_node", "125–1000 Hz · FK+雅可比 · /force_control/state"),
        ("KWR75 串口与重力补偿", "cs625_sensor_adapter", "kwr75_rt_driver_node", "RS485 460800 · TF2 · /ft_sensor/wrench_compensated"),
        ("快速点对面 CAD-ICP (节点)", "cs625_target_perception", "fast_cad_icp_node", "PCA法向 · 6×6 Fisher · /perception/target_pose"),
        ("快速点对面 CAD-ICP (CLI)", "cs625_target_perception", "fast_cad_icp_cli", "fine_pose.py 毫秒级配准加速 (<20 ms/组)"),
        ("顶置 USB 粗定位与避障", "cs625_sensor_adapter", "overhead_usb_observer_node", "OpenCV4 单应性 · 走廊差分 · 60 fps"),
    ]
    rows = []
    for label, pkg, exe, iface in specs:
        bin_p = REPO_ROOT / "install" / pkg / "lib" / pkg / exe
        rows.append({
            "label": label,
            "package": pkg,
            "executable": exe,
            "interface": iface,
            "compiled": bin_p.is_file(),
        })
    return rows
