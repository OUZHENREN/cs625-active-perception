"""两个 ros2_control 系统必须合并成一个（2026-12-19）。

原因：gz_ros2_control 为每个 <ros2_control> 起一个同名 /controller_manager，
两个同名节点会让 spawner 连错对象，控制器全部加载失败（实测 4 条 ERROR/FATAL）。
"""
from __future__ import annotations
import importlib.util
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location(
    "sim_robot_description", ROOT / "scripts" / "sim_robot_description.py")
injector = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(injector)

TWO = '''<robot name="cs">
  <ros2_control name="cs" type="system">
    <hardware><plugin>gz_ros2_control/GazeboSimSystem</plugin></hardware>
    <joint name="shoulder_pan_joint"><command_interface name="position"/></joint>
  </ros2_control>
  <link name="gripper_left_finger_link"/>
  <ros2_control name="cs625_parallel_gripper" type="system">
    <hardware><plugin>gz_ros2_control/GazeboSimSystem</plugin></hardware>
    <joint name="gripper_left_finger_joint"><command_interface name="position"/></joint>
    <joint name="gripper_right_finger_joint"><command_interface name="position"/></joint>
  </ros2_control>
</robot>
'''


def test_two_systems_merge_into_one():
    out = injector.merge_ros2_control(TWO)
    assert out.count("<ros2_control ") == 1
    assert "shoulder_pan_joint" in out
    assert "gripper_left_finger_joint" in out and "gripper_right_finger_joint" in out


def test_single_system_is_untouched():
    one = TWO.split("<link name=")[0] + "</robot>\n"
    assert injector.merge_ros2_control(one) == one


def test_merge_is_idempotent():
    once = injector.merge_ros2_control(TWO)
    assert injector.merge_ros2_control(once) == once
