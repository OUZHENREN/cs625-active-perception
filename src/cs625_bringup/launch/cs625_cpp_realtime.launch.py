"""Opt-in unified launch file for all 5 CS625 C++17 real-time ROS 2 nodes.

Safety defaults (never triggers physical motion implicitly):
  - execute:=false
  - kwr75_port:=mock      (pass /dev/ttyUSB0 on real hardware after usbipd attach)
  - usb_device:=-1        (pass 0 after connecting 2.8mm 110deg UVC overhead camera)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("execute", default_value="false"),
        DeclareLaunchArgument("kwr75_port", default_value="mock"),
        DeclareLaunchArgument("usb_device", default_value="-1"),
        DeclareLaunchArgument("homography_yaml", default_value="config/real/overhead_usb_homography.yaml"),
        DeclareLaunchArgument("cad_stl_path", default_value="src/cs625_simulation/assets/cs625_task/shielding_module/meshes/shielding_module.stl"),
        DeclareLaunchArgument("admittance_mode", default_value="hand_guide"),
        DeclareLaunchArgument("max_joint_speed", default_value="0.20"),

        Node(
            package="cs625_sensor_adapter",
            executable="kwr75_rt_driver_node",
            name="kwr75_rt_driver_node",
            output="screen",
            parameters=[{
                "port": LaunchConfiguration("kwr75_port"),
                "baud": 460800,
                "rate_hz": 1000.0,
                "raw_is_kgf": False,
            }],
        ),
        Node(
            package="cs625_sensor_adapter",
            executable="overhead_usb_observer_node",
            name="overhead_usb_observer_node",
            output="screen",
            parameters=[{
                "device_index": LaunchConfiguration("usb_device"),
                "fps": 60.0,
                "homography_yaml": LaunchConfiguration("homography_yaml"),
            }],
        ),
        Node(
            package="cs625_target_perception",
            executable="fast_cad_icp_node",
            name="fast_cad_icp_node",
            output="screen",
            parameters=[{
                "cad_stl_path": LaunchConfiguration("cad_stl_path"),
                "voxel_size_m": 0.008,
                "normal_knn": 12,
            }],
        ),
        Node(
            package="cs625_motion_adapter",
            executable="cs625_persistent_planner_executor",
            name="cs625_persistent_planner_executor",
            output="screen",
            parameters=[{
                "execute": LaunchConfiguration("execute"),
                "max_joint_speed_rad_s": LaunchConfiguration("max_joint_speed"),
            }],
        ),
        Node(
            package="cs625_motion_adapter",
            executable="cs625_realtime_admittance_node",
            name="cs625_realtime_admittance_node",
            output="screen",
            parameters=[{
                "execute": LaunchConfiguration("execute"),
                "mode": LaunchConfiguration("admittance_mode"),
                "control_rate_hz": 125.0,
            }],
        ),
    ])
