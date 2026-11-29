"""离线回归测试：覆盖 2026-11-29 全库安全审计与停机窗口修复项（纯 Python，无需 ROS）。"""

from __future__ import annotations

import ast
import importlib.util
import json
import math
import pathlib
import re
import sys
import types

import numpy as np
import pytest
from scipy.spatial.transform import Rotation as R

ROOT = pathlib.Path(__file__).resolve().parents[1]


def _load_with_ros_stubs(name: str, rel_path: str):
    stub_names = (
        "rclpy",
        "rclpy.action",
        "rclpy.node",
        "rclpy.qos",
        "action_msgs",
        "action_msgs.srv",
        "builtin_interfaces",
        "builtin_interfaces.msg",
        "control_msgs",
        "control_msgs.action",
        "control_msgs.msg",
        "geometry_msgs",
        "geometry_msgs.msg",
        "moveit_msgs",
        "moveit_msgs.msg",
        "moveit_msgs.srv",
        "sensor_msgs",
        "sensor_msgs.msg",
        "shape_msgs",
        "shape_msgs.msg",
        "std_msgs",
        "std_msgs.msg",
        "trajectory_msgs",
        "trajectory_msgs.msg",
    )
    saved = {k: sys.modules.get(k) for k in stub_names}

    def _stub(mod_name: str, **attrs):
        m = types.ModuleType(mod_name)
        m.__path__ = []
        for k, v in attrs.items():
            setattr(m, k, v)
        sys.modules[mod_name] = m
        return m

    _stub("rclpy", init=lambda *a, **kw: None, ok=lambda: True, shutdown=lambda: None,
          spin_once=lambda *a, **kw: None, spin_until_future_complete=lambda *a, **kw: None)
    _stub("rclpy.action", ActionClient=type("ActionClient", (), {}))
    _stub("rclpy.node", Node=type("Node", (), {}))
    _stub("rclpy.qos", DurabilityPolicy=type("DP", (), {"TRANSIENT_LOCAL": 1}),
          QoSProfile=type("QoS", (), {"__init__": lambda self, **kw: None}),
          ReliabilityPolicy=type("RP", (), {"BEST_EFFORT": 1, "RELIABLE": 2}))
    _stub("action_msgs.srv", CancelGoal=type("CancelGoal", (), {}))
    _stub("builtin_interfaces.msg", Duration=type("Duration", (), {}))
    _stub("control_msgs.action", FollowJointTrajectory=type("FollowJointTrajectory", (), {}))
    _stub("control_msgs.msg", JointTolerance=type("JointTolerance", (), {}))
    _stub("geometry_msgs.msg", PoseStamped=type("PoseStamped", (), {}), Pose=type("Pose", (), {}))
    _stub(
        "moveit_msgs.msg",
        BoundingVolume=type("BoundingVolume", (), {}),
        Constraints=type("Constraints", (), {}),
        OrientationConstraint=type("OrientationConstraint", (), {}),
        PositionConstraint=type("PositionConstraint", (), {}),
        RobotState=type("RobotState", (), {}),
    )
    _stub(
        "moveit_msgs.srv",
        GetMotionPlan=type("GetMotionPlan", (), {}),
        GetPositionIK=type("GetPositionIK", (), {}),
        GetStateValidity=type("GetStateValidity", (), {}),
    )
    _stub("shape_msgs.msg", SolidPrimitive=type("SolidPrimitive", (), {}))
    _stub("sensor_msgs.msg", JointState=type("JointState", (), {}))
    _stub("std_msgs.msg", String=type("String", (), {}))
    _stub("trajectory_msgs.msg", JointTrajectoryPoint=type("JointTrajectoryPoint", (), {}))
    try:
        spec = importlib.util.spec_from_file_location(name, ROOT / rel_path)
        mod = importlib.util.module_from_spec(spec)
        sys.modules[name] = mod
        spec.loader.exec_module(mod)
        return mod
    finally:
        for k, prev in saved.items():
            if prev is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = prev


def test_ft_latency_probe_joint_mapping_and_step_guards():
    probe = _load_with_ros_stubs("ft_probe_test", "scripts/ft_latency_probe.py")
    scrambled_names = [
        "wrist_3_joint", "shoulder_pan_joint", "wrist_1_joint",
        "elbow_joint", "wrist_2_joint", "shoulder_lift_joint",
    ]
    scrambled_pos = [0.6, 0.1, 0.4, 0.3, 0.5, 0.2]
    assert probe.ordered_positions(scrambled_names, scrambled_pos) == pytest.approx(
        [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]
    )
    with pytest.raises(ValueError):
        probe.ordered_positions(["shoulder_pan_joint"], [0.1])

    probe.validate_probe_step(math.radians(0.2), 0.25)
    with pytest.raises(ValueError):
        probe.validate_probe_step(0.05, 0.25)  # 2.86° / 0.20 rad/s 必须被拒
    with pytest.raises(ValueError):
        probe.validate_probe_step(math.radians(0.2), 0.01)  # 超速必须被拒


def test_compliant_insert_retreats_along_minus_tool_z_and_cancels_before_communicate():
    ci = _load_with_ros_stubs("ci_test", "scripts/compliant_insert.py")
    # 工具朝下（tool +Z = world -Z）：沿 -tool_z 退 50 mm → z 应升高 +0.050 m
    quat_down = R.from_euler("x", 180, degrees=True).as_quat()
    target = ci.compute_retreat_target([1.17, -0.048, 0.032], quat_down, 50.0)
    assert np.allclose(target, [1.17, -0.048, 0.082], atol=1e-6)

    src = (ROOT / "scripts" / "compliant_insert.py").read_text(encoding="utf-8")
    main_src = src[src.index("def main"):]
    safety_block = main_src[main_src.index("if safety_now:"):main_src.index('ok = "ALL_ASSEMBLY_CHUNKS_OK"')]
    assert "monitor.cancel_goal()" in safety_block
    assert safety_block.index("monitor.cancel_goal()") < safety_block.index("current.communicate")


def test_panel_efficiency_tab_gripper_labels_and_phases_command():
    spec = importlib.util.spec_from_file_location("panel_test", ROOT / "scripts" / "cs625_panel.py")
    panel = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(panel)

    mapping = dict(panel.EFFICIENCY_GRIPPER_BUTTONS)
    assert mapping["撑开/夹持"] == "grip"
    assert mapping["收拢/释放"] == "release"
    assert "张开" not in mapping and "闭合" not in mapping

    src = (ROOT / "scripts" / "cs625_panel.py").read_text(encoding="utf-8")
    tree = ast.parse(src)
    eff_cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "EfficiencyTab")
    build_cmd = next(n for n in eff_cls.body if isinstance(n, ast.FunctionDef) and n.name == "_build_command")
    build_src = ast.get_source_segment(src, build_cmd) or ""
    assert '"--phases"' in build_src
    assert '"--until"' not in build_src


def test_nbv_translated_tcp_matches_exact_se3_inverse():
    nbv_ref = _load_with_ros_stubs("nbv_ref_test", "scripts/nbv_from_reference.py")
    T_tcp_cam = np.eye(4)
    T_tcp_cam[:3, :3] = R.from_euler("zyx", [15.0, -20.0, 5.0], degrees=True).as_matrix()
    T_tcp_cam[:3, 3] = [0.143, 0.042, -0.255]

    T_base_tcp_expected = np.eye(4)
    T_base_tcp_expected[:3, :3] = R.from_euler("zyx", [-30.0, 10.0, 175.0], degrees=True).as_matrix()
    T_base_tcp_expected[:3, 3] = [0.65, 0.48, 0.56]

    T_base_cam_target = T_base_tcp_expected @ T_tcp_cam
    tcp = nbv_ref.compute_translated_tcp(
        T_base_cam_target[:3, 3],
        T_base_cam_target[:3, :3],
        T_tcp_cam,
    )
    assert np.allclose(tcp, T_base_tcp_expected[:3, 3], atol=1e-9)


def test_view_scan_look_at_right_handed_and_visible_pixels_filters_outside():
    spec = importlib.util.spec_from_file_location("vs_test", ROOT / "scripts" / "view_scan.py")
    vs = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(vs)

    rot = vs.look_at(np.array([0.8, 0.2, 0.5]), np.array([0.0, 0.0, 0.0]))
    assert np.allclose(rot.T @ rot, np.eye(3), atol=1e-9)
    assert math.isclose(float(np.linalg.det(rot)), 1.0, abs_tol=1e-9)

    # 构造密集的 +z / -z 平行方片，以及落在图像外与相机后方的点：
    # 相机在 (0, 0, 1.0) 看向原点 → 仅 +z 面可见，-z 面在后侧被遮挡，视野外与相机后方点均应计为 0
    bbox = (np.array([-0.1, -0.1, -0.1]), np.array([0.1, 0.1, 0.1]))
    gx, gy = np.meshgrid(np.linspace(-0.08, 0.08, 80), np.linspace(-0.08, 0.08, 80))
    in_view = np.column_stack([gx.ravel(), gy.ravel(), np.full(gx.size, 0.1)])
    behind_face = np.column_stack([gx.ravel() * 0.5, gy.ravel() * 0.5, np.full(gx.size, -0.1)])
    offscreen = np.array([[5.0, 5.0, 0.1], [0.0, 0.0, -5.0]])
    cad = np.vstack([in_view, behind_face, offscreen])

    T_cam_obj_direct = np.eye(4)
    T_cam_obj_direct[1, 1] = -1.0
    T_cam_obj_direct[2, 2] = -1.0
    T_cam_obj_direct[:3, 3] = [0.0, 0.0, 1.0]
    px = vs.visible_pixels(T_cam_obj_direct, bbox, cad, bin_px=4)
    assert px["+z"] > 100
    assert px["-z"] == 0 and px["+x"] == 0 and px["-x"] == 0 and px["+y"] == 0 and px["-y"] == 0


def test_sync_command_position_ports_up_requires_all_three_estab(monkeypatch):
    sync = _load_with_ros_stubs("sync_test", "scripts/sync_command_position.py")

    def fake_run(stdout_text: str):
        class Done:
            def __init__(self, out: str):
                self.stdout = out
        return lambda *a, **kw: Done(stdout_text)

    monkeypatch.setattr(sync.subprocess, "run", fake_run(
        "ESTAB 0 0 127.0.0.1:50001 127.0.0.1:40001\n"
        "LISTEN 0 0 127.0.0.1:50003 0.0.0.0:*\n"
        "ESTAB 0 0 127.0.0.1:50004 127.0.0.1:40004\n"
    ))
    assert sync.ports_up() is False

    monkeypatch.setattr(sync.subprocess, "run", fake_run(
        "ESTAB 0 0 127.0.0.1:50001 127.0.0.1:40001\n"
        "ESTAB 0 0 127.0.0.1:50003 127.0.0.1:40003\n"
        "ESTAB 0 0 127.0.0.1:50004 127.0.0.1:40004\n"
    ))
    assert sync.ports_up() is True


def test_apply_real_cell_scene_table_margin_lowers_top_keeping_bottom_fixed():
    spec = importlib.util.spec_from_file_location(
        "applier_margin", ROOT / "scripts" / "apply_real_cell_scene.py")
    applier = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(applier)

    scene = applier.load_scene(ROOT / "config" / "cs625_real_cell_scene.yaml")
    base = {s["id"]: s for s in applier.body_specs(scene, table_margin_mm=0.0) if s["kind"] == "box"}
    dropped = {s["id"]: s for s in applier.body_specs(scene, table_margin_mm=20.0) if s["kind"] == "box"}
    for key in base:
        cz0, sz0 = base[key]["pose"]["xyz"][2], base[key]["size"][2]
        cz1, sz1 = dropped[key]["pose"]["xyz"][2], dropped[key]["size"][2]
        assert math.isclose((cz0 - sz0 / 2.0), (cz1 - sz1 / 2.0), abs_tol=1e-6)
        assert math.isclose((cz0 + sz0 / 2.0) - (cz1 + sz1 / 2.0), 0.020, abs_tol=1e-6)


def test_vscode_tasks_safety_smoke():
    data = json.loads((ROOT / ".vscode" / "tasks.json").read_text(encoding="utf-8"))
    tasks = {t["label"]: t for t in data["tasks"]}
    t5 = next(v for k, v in tasks.items() if k.startswith("⑤"))
    assert "&&" in t5["command"]
    assert "pytest test/ -q;" not in t5["command"]
    t14 = next(v for k, v in tasks.items() if k.startswith("⑭"))
    assert "--apply" in t14["command"]
    for task in tasks.values():
        cmd = task.get("command", "")
        for rel in re.findall(r"(scripts/[A-Za-z0-9_./-]+\.(?:py|sh))", cmd):
            assert (ROOT / rel).is_file(), f"VS Code 任务引用了不存在的脚本: {rel}"


def test_panel_efficiency_tab_rejects_empty_phase_selection():
    src = (ROOT / "scripts" / "cs625_panel.py").read_text(encoding="utf-8")
    tree = ast.parse(src)
    eff_cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "EfficiencyTab")
    build_cmd = next(n for n in eff_cls.body if isinstance(n, ast.FunctionDef) and n.name == "_build_command")
    run_cmd = next(n for n in eff_cls.body if isinstance(n, ast.FunctionDef) and n.name == "_run")
    build_src = ast.get_source_segment(src, build_cmd) or ""
    run_src = ast.get_source_segment(src, run_cmd) or ""
    assert "if not selected:" in build_src and "return []" in build_src
    assert "if not command:" in run_src


def test_ft_latency_probe_rereads_joints_each_iteration():
    src = (ROOT / "scripts" / "ft_latency_probe.py").read_text(encoding="utf-8")
    loop_block = src[src.index("for delta in (step, -step, step):"):]
    assert "read_joints(node, JointState)" in loop_block
    assert "send_micro_trajectory(\n            node, current_start," in loop_block


def test_plan_pose_workspace_bounds_fail_closed(monkeypatch):
    ik = _load_with_ros_stubs("ik_bounds_test", "scripts/plan_pose_ik.py")
    once = _load_with_ros_stubs("once_bounds_test", "scripts/plan_pose_once.py")
    for mod in (ik, once):
        assert mod.target_inside_workspace([0.6, 0.4, 0.3], bounds={})[0] is False
        assert mod.target_inside_workspace([0.6, 0.4, 0.3], bounds={"zones": {"a": {}}})[0] is False

    monkeypatch.setattr(
        pathlib.Path,
        "read_text",
        lambda self, *a, **kw: (_ for _ in ()).throw(OSError("missing"))
        if self.name == "common.yaml"
        else pathlib.Path.read_text(self, *a, **kw),
    )
    assert ik.target_inside_workspace([0.6, 0.4, 0.3])[0] is False


def test_check_docs_worklog_midnight_and_reject_post_midnight_jump():
    spec = importlib.util.spec_from_file_location("cd_test", ROOT / "scripts" / "check_docs.py")
    cd = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(cd)

    assert cd.validate_worklog_timestamps([(22, 10), (23, 55), (0, 30), (1, 15)]) is None
    assert cd.validate_worklog_timestamps([(22, 0), (1, 0), (14, 0)]) is not None
    assert cd.validate_worklog_timestamps([(25, 99), (26, 0)]) is not None
    assert cd.validate_worklog_timestamps([(10, 0), (10, 0)]) is not None
