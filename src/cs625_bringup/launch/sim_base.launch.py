"""Safe simulation composition entry point.

The fixture world remains available for interface-only checks. When the
verified senior/official underlay is present, ``launch_official_sim:=true``
composes its control launch and the thin application MoveIt launch while
supplying this repository's xacro wrapper. The underlay is never edited here.
"""

import os
from pathlib import Path

import time

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EnvironmentVariable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _compose(context):
    actions = [
        LogInfo(msg=["CS625 sim_base profile: ", LaunchConfiguration("cs_type")]),
        LogInfo(msg=["execute=", LaunchConfiguration("execute"), " (safe default is false)\n"]),
    ]

    launch_fixture = LaunchConfiguration("launch_fixture_world").perform(context).lower()
    launch_official = LaunchConfiguration("launch_official_sim").perform(context).lower()
    if launch_fixture == "true" and launch_official != "true":
        fixture_launch = PathJoinSubstitution(
            [FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]
        )
        world = LaunchConfiguration("fixture_world")
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(fixture_launch),
                launch_arguments={"gz_args": [world, " -r"]}.items(),
            )
        )

    official_launch = LaunchConfiguration("official_sim_launch").perform(context)
    if launch_official == "true":
        official_package = LaunchConfiguration("official_sim_package").perform(context)
        official_file = LaunchConfiguration("official_sim_launch_file").perform(context)
        official_launch_path = PathJoinSubstitution(
            [FindPackageShare(official_package), "launch", official_file]
        )
        actions.append(
            # Do not pass ``launch_rviz`` to this include.  The supported
            # control launch (sim_control.launch.py) has no RViz, and
            # IncludeLaunchDescription publishes arguments it does not declare
            # as *global* launch configurations.  A hardcoded
            # ``"launch_rviz": "false"`` would therefore leak into the context
            # and silently disable the application RViz include started later
            # by sim_moveit.launch.py, even when launch_rviz:=true was given.
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(official_launch_path),
                launch_arguments={
                    "cs_type": LaunchConfiguration("cs_type"),
                    "runtime_config_package": LaunchConfiguration("runtime_config_package"),
                    "controllers_file": LaunchConfiguration("controllers_file"),
                    "description_package": LaunchConfiguration("description_package"),
                    "description_file": LaunchConfiguration("description_file"),
                    "initial_positions_file": LaunchConfiguration("initial_positions_file"),
                    "initial_detach": LaunchConfiguration("initial_detach"),
                    "initial_detach_topic": LaunchConfiguration("initial_detach_topic"),
                    "prefix": LaunchConfiguration("prefix"),
                    "world_file": LaunchConfiguration("world"),
                    "headless": LaunchConfiguration("headless"),
                    # camera_rate_hz is this profile's name; sim_control keeps the
                    # xacro-facing name camera_update_rate (it is literally the
                    # Gazebo <update_rate>).
                    "camera_rate_hz": LaunchConfiguration("camera_rate_hz"),
                    "camera_image_width": LaunchConfiguration("camera_image_width"),
                    "camera_image_height": LaunchConfiguration("camera_image_height"),
                    "camera_horizontal_fov_deg": LaunchConfiguration(
                        "camera_horizontal_fov_deg"
                    ),
                    "camera_fx": LaunchConfiguration("camera_fx"),
                    "camera_fy": LaunchConfiguration("camera_fy"),
                    "camera_cx": LaunchConfiguration("camera_cx"),
                    "camera_cy": LaunchConfiguration("camera_cy"),
                    "camera_clip_near": LaunchConfiguration("camera_clip_near"),
                    "camera_clip_far": LaunchConfiguration("camera_clip_far"),
                    "camera_noise_mean": LaunchConfiguration("camera_noise_mean"),
                    "camera_noise_stddev": LaunchConfiguration("camera_noise_stddev"),
                    "camera_enabled": LaunchConfiguration("camera_enabled"),
                    "gazebo_visuals": LaunchConfiguration("gazebo_visuals"),
                    "gazebo_model_file": LaunchConfiguration("gazebo_model_file"),
                }.items(),
            )
        )
        if LaunchConfiguration("launch_moveit").perform(context).lower() == "true":
            moveit_launch_path = PathJoinSubstitution(
                [FindPackageShare("cs625_bringup"), "launch", "sim_moveit.launch.py"]
            )
            # MoveIt publishes a global robot_description.  Start it after
            # the spawned Gazebo model has initialized gz_ros2_control; if it
            # publishes first, controller_manager can load MoveIt's mock
            # hardware description instead of the model's GazeboSimSystem.
            actions.append(
                TimerAction(
                    period=12.0,
                    actions=[IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(moveit_launch_path),
                    launch_arguments={
                        "cs_type": LaunchConfiguration("cs_type"),
                        "tf_prefix": LaunchConfiguration("prefix"),
                        "prefix": LaunchConfiguration("prefix"),
                        "safety_limits": LaunchConfiguration("safety_limits"),
                        "safety_pos_margin": LaunchConfiguration("safety_pos_margin"),
                        "safety_k_position": LaunchConfiguration("safety_k_position"),
                        "use_fake_hardware": LaunchConfiguration("use_fake_hardware"),
                        "launch_rviz": LaunchConfiguration("launch_rviz"),
                        "description_package": LaunchConfiguration("description_package"),
                        "description_file": LaunchConfiguration("description_file"),
                        "initial_positions_file": LaunchConfiguration("initial_positions_file"),
                        "moveit_config_package": LaunchConfiguration("moveit_config_package"),
                        "semantic_package": LaunchConfiguration("semantic_package"),
                        "semantic_file": LaunchConfiguration("semantic_file"),
                        "moveit_controllers_package": LaunchConfiguration("moveit_controllers_package"),
                        "moveit_controllers_file": LaunchConfiguration("moveit_controllers_file"),
                        "runtime_config_package": LaunchConfiguration("runtime_config_package"),
                        "controllers_file": LaunchConfiguration("controllers_file"),
                        "sensors_config": LaunchConfiguration("moveit_sensors_config"),
                    }.items(),
                    )],
                )
            )
    elif official_launch:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(official_launch),
                launch_arguments={
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                    "use_fake_hardware": LaunchConfiguration("use_fake_hardware"),
                }.items(),
            )
        )
    else:
        actions.append(
            LogInfo(
                msg=(
                "[WARN] official CS625 sim is disabled: use launch_official_sim:=true "
                "after the underlay revision and controller contract are verified."
            )
        )
        )

    camera_enabled = LaunchConfiguration("camera_enabled").perform(context).lower()
    launch_adapter = LaunchConfiguration("launch_sensor_adapter").perform(context).lower()
    if camera_enabled == "true" and launch_adapter == "true":
        bridge_launch_path = PathJoinSubstitution(
            [FindPackageShare("cs625_bringup"), "launch", "sim_sensor_bridge.launch.py"]
        )
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(bridge_launch_path),
                launch_arguments={
                    "bridge_config": LaunchConfiguration("sensor_bridge_config"),
                }.items(),
            )
        )
        adapter_launch_path = PathJoinSubstitution(
            [FindPackageShare("cs625_bringup"), "launch", "sensor_adapter.launch.py"]
        )
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(adapter_launch_path),
                launch_arguments={
                    "common_config": LaunchConfiguration("sensor_common_config"),
                    "profile_config": LaunchConfiguration("sensor_profile_config"),
                    "input_color_topic": LaunchConfiguration("input_color_topic"),
                    "input_depth_topic": LaunchConfiguration("input_depth_topic"),
                    "input_camera_info_topic": LaunchConfiguration(
                        "input_camera_info_topic"
                    ),
                    "input_points_topic": LaunchConfiguration("input_points_topic"),
                }.items(),
            )
        )
    elif launch_adapter == "true":
        actions.append(
            LogInfo(msg="[WARN] launch_sensor_adapter=true but camera_enabled=false; skipped.")
        )
    else:
        actions.append(
            LogInfo(
                msg=(
                    "simulation sensor adapter is disabled until Gazebo source "
                    "topics are verified and supplied."
                )
            )
        )

    # Real-topic alias, so the same commands work in simulation and on the cell.
    # The Percipio driver publishes /camera/color/image_raw, /camera/depth/image_raw
    # and /camera/color/camera_info; the bridge above deliberately presents the
    # Gazebo sensor as /sim/camera/* so the adapter stays brand-neutral.  This
    # second, read-only bridge exports the three real names from the same Gazebo
    # topics.  It publishes no TF and is not part of the normalized
    # /sensors/camera/* contract; it exists so a real-cell frame capture or a
    # ``ros2 topic hz`` check can be replayed unchanged in simulation.
    if camera_enabled == "true":
        actions.append(
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="cs625_sim_real_topic_alias",
                output="screen",
                # The Gazebo side is the sensor's own /camera contract; the ROS
                # side is remapped to the real driver's names.  Naming the gz
                # topic directly (e.g. /camera/color/image_raw@...) would make
                # the bridge subscribe on Gazebo to a topic that does not exist
                # and silently publish nothing.
                arguments=[
                    "/camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
                    "/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image",
                    "/camera/camera_info@sensor_msgs/msg/CameraInfo"
                    "[gz.msgs.CameraInfo",
                ],
                remappings=[
                    ("/camera/image", "/camera/color/image_raw"),
                    ("/camera/depth_image", "/camera/depth/image_raw"),
                    ("/camera/camera_info", "/camera/color/camera_info"),
                ],
            )
        )
    return actions


def _record_gz_partition(partition: str):
    """把本次仿真的 Gazebo 分区名写进 ``runtime/gz_partition.txt``。

    为什么需要这一层：sim_base 每次启动都给 Gazebo 生成一个唯一分区
    （``cs625_<unix 时间>``），用来避免连到上一次没退干净的服务器。命令行工具
    （``gz model`` / ``gz service`` / ``ros_gz_bridge``）必须用**同一个**分区才
    连得上，而这个分区名只存在于本次 launch 进程的环境变量里。仿真侧的脚本
    （``scripts/sim_carry_workpiece.py`` 读工件位姿、``scripts/run_pick_and_place.py``
    读工件真值位姿）如果靠人手工 export，一旦忘了就是"能跑但什么也测不到"的
    静默失败。写一个运行时文件是最稳的交接方式，和 ``runtime/camera.pid`` 同类。
    """

    def _action(_context):
        try:
            path = Path(__file__).resolve().parents[3] / "runtime" / "gz_partition.txt"
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(partition + "\n", encoding="utf-8")
            print(f"[sim_base] Gazebo partition recorded: {path} -> {partition}")
        except OSError as exc:  # 写不进去不影响仿真本身
            print(f"[sim_base] could not record the Gazebo partition: {exc}")
        return []

    return OpaqueFunction(function=_action)


def generate_launch_description():
    gz_control_lib_dir = Path(get_package_prefix("gz_ros2_control")) / "lib"
    assets_resource_dir = Path(get_package_prefix("cs625_simulation")) / "share" / "cs625_simulation" / "assets"

    # 真机（师兄）那份描述用 `package://eli_cs_robot_description/meshes/...` 引用网格，
    # URDF→SDF 会把它写成 `model://eli_cs_robot_description/meshes/...`。Gazebo 解析
    # `model://<包名>/...` 时是在资源路径下找 `<包名>/...`，所以要把该包的 **share 父目录**
    # 加进 GZ_SIM_RESOURCE_PATH。不加的话表现是：机械臂在、但工具/相机视觉全部加载失败
    # （日志 "Failed to load mesh from [model://eli_cs_robot_description/...]"）。
    vendor_resource_dirs = []
    try:
        from ament_index_python.packages import get_package_share_directory

        vendor_share = Path(get_package_share_directory("eli_cs_robot_description"))
        vendor_resource_dirs.append(str(vendor_share.parent))
    except Exception:  # 厂商包不在环境里时不影响原有包装层
        pass

    gz_control_library = gz_control_lib_dir / "libgz_ros2_control-system.so"
    if not gz_control_library.is_file():
        raise RuntimeError(
            "gz_ros2_control package was found, but its Gazebo system plugin is missing: "
            f"{gz_control_library}"
        )

    # Humble uses Gazebo Fortress. Some package revisions consult the legacy
    # IGN variable while newer revisions consult the GZ variable. Prepend the
    # actual ament package lib directory to both before the senior launch
    # starts Gazebo, avoiding a silent model-plugin lookup failure.
    # Unique IGN_PARTITION prevents stale server connections across runs
    # Keep the historical unique default, while allowing an explicitly named
    # partition for repeatable headless evidence collection and Gazebo topic
    # inspection in a single simulation session.
    ign_partition = os.environ.get("CS625_GZ_PARTITION", f"cs625_{int(time.time())}")
    plugin_environment = [
        # 把本次会话的分区名落盘，给脚本层读（见 _record_gz_partition 的说明）。
        _record_gz_partition(ign_partition),
        SetEnvironmentVariable(
            "IGN_GAZEBO_SYSTEM_PLUGIN_PATH",
            [
                str(gz_control_lib_dir),
                os.pathsep,
                EnvironmentVariable("IGN_GAZEBO_SYSTEM_PLUGIN_PATH", default_value=""),
            ],
        ),
        SetEnvironmentVariable(
            "GZ_SIM_SYSTEM_PLUGIN_PATH",
            [
                str(gz_control_lib_dir),
                os.pathsep,
                EnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH", default_value=""),
            ],
        ),
        SetEnvironmentVariable(
            "GZ_SIM_RESOURCE_PATH",
            [
                # 厂商描述网格优先（见上方 vendor_resource_dirs 的说明）。
                *[f"{d}{os.pathsep}" for d in vendor_resource_dirs],
                str(assets_resource_dir),
                os.pathsep,
                EnvironmentVariable("GZ_SIM_RESOURCE_PATH", default_value=""),
            ],
        ),
        SetEnvironmentVariable("IGN_PARTITION", ign_partition),
        SetEnvironmentVariable("GZ_PARTITION", ign_partition),
        # WSLg Mesa D3D12 → Ogre-Next 2.2.5 GL3PlusTextureGpu::copyTo
        # is unimplemented (abort at material init).  llvmpipe is slow
        # but stable on this path.  Remove when Ogre-Next ≥ 2.3.3.
        SetEnvironmentVariable("LIBGL_ALWAYS_SOFTWARE", "1"),
        LogInfo(msg=f"gz_ros2_control_plugin={gz_control_library}"),
        LogInfo(msg=f"ign_partition={ign_partition}"),
    ]

    world_default = PathJoinSubstitution(
        [
            FindPackageShare("cs625_simulation"),
            "worlds",
            "minimal_occlusion.sdf",
        ]
    )
    fixture_world_default = PathJoinSubstitution(
        [
            FindPackageShare("cs625_simulation"),
            "worlds",
            "rgbd_fixture.sdf",
        ]
    )
    common_config_default = PathJoinSubstitution(
        [FindPackageShare("cs625_bringup"), "config", "common.yaml"]
    )
    sim_config_default = PathJoinSubstitution(
        [FindPackageShare("cs625_bringup"), "config", "sim.yaml"]
    )
    bridge_config_default = PathJoinSubstitution(
        [FindPackageShare("cs625_bringup"), "config", "sim_gz_bridge.yaml"]
    )
    moveit_sensors_default = PathJoinSubstitution(
        [FindPackageShare("cs625_bringup"), "config", "moveit_sensors_3d.yaml"]
    )
    arguments = [
        DeclareLaunchArgument("cs_type", default_value="cs625", description="Robot type selector."),
        DeclareLaunchArgument("use_sim_time", default_value="true", description="Use Gazebo simulation time."),
        DeclareLaunchArgument("world", default_value=world_default, description="SDF world path."),
        DeclareLaunchArgument("fixture_world", default_value=fixture_world_default, description="Interface-only fixed RGB-D fixture world."),
        DeclareLaunchArgument("launch_rviz", default_value="false", description="Reserved RViz profile switch."),
        DeclareLaunchArgument("use_fake_hardware", default_value="true", description="Use fake hardware when supported."),
        DeclareLaunchArgument("camera_enabled", default_value="true", description="Enable the profile camera path."),
        DeclareLaunchArgument("gazebo_visuals", default_value="false", description="Keep the CS625 mesh visuals in the Gazebo entity so the arm is drawn in the Gazebo GUI. Default false keeps the accepted renderer-safe mesh-free model."),
        DeclareLaunchArgument("launch_sensor_adapter", default_value="true", description="Start the common normalized RGB-D adapter after source topics are verified."),
        DeclareLaunchArgument("sensor_common_config", default_value=common_config_default, description="Shared normalized sensor configuration."),
        DeclareLaunchArgument("sensor_profile_config", default_value=sim_config_default, description="Simulation sensor profile configuration."),
        DeclareLaunchArgument("sensor_bridge_config", default_value=bridge_config_default, description="Gazebo RGB-D bridge configuration."),
        DeclareLaunchArgument("input_color_topic", default_value="", description="Verified Gazebo color topic."),
        DeclareLaunchArgument("input_depth_topic", default_value="", description="Verified Gazebo depth topic."),
        DeclareLaunchArgument("input_camera_info_topic", default_value="", description="Verified Gazebo camera-info topic."),
        DeclareLaunchArgument("input_points_topic", default_value="", description="Verified Gazebo point-cloud topic."),
        DeclareLaunchArgument("execute", default_value="false", description="Execution gate; false is mandatory outside explicit sim tests."),
        DeclareLaunchArgument("require_confirmation", default_value="true", description="Require an explicit execution confirmation."),
        DeclareLaunchArgument("launch_fixture_world", default_value="true", description="Launch the generic RGB-D fixture world."),
        DeclareLaunchArgument("launch_official_sim", default_value="true", description="Compose the verified senior/official CS625 control + MoveIt launch."),
        DeclareLaunchArgument("official_sim_package", default_value="cs625_bringup", description="Package containing the deterministic CS625 simulation control composition."),
        DeclareLaunchArgument("official_sim_launch_file", default_value="sim_control.launch.py", description="Application simulation control launch; senior CS625 model/configuration remain reused."),
        DeclareLaunchArgument("launch_moveit", default_value="true", description="Launch MoveIt with the application robot description when official simulation is enabled."),
        DeclareLaunchArgument("runtime_config_package", default_value="cs625_bringup", description="Simulation controller configuration package; override with the verified senior package when its SDK-backed controllers are available."),
        DeclareLaunchArgument("controllers_file", default_value="sim_controllers.yaml", description="Simulation controller YAML file using standard Humble ros2_controllers."),
        DeclareLaunchArgument("description_package", default_value="cs625_ap_description", description="Application description wrapper package."),
        DeclareLaunchArgument("description_file", default_value="cs625_active_perception.urdf.xacro", description="Application xacro wrapper file."),
        DeclareLaunchArgument(
            "initial_positions_file",
            default_value=PathJoinSubstitution([
                FindPackageShare("cs625_bringup"), "config", "sim_initial_positions.yaml"]),
            description="Joint positions used to initialise Gazebo and MoveIt.  The "
                        "default is the pose the real cell was in when the six-mode "
                        "observations were recorded, not the vendor all-zero pose: "
                        "starting elsewhere makes the simulated run take a different "
                        "IK branch than the real one and the 2.6 rad branch guard then "
                        "refuses the first observation."),
        DeclareLaunchArgument("initial_detach", default_value="false", description="Publish a one-shot Gazebo DetachableJoint detach command after robot spawn."),
        DeclareLaunchArgument("initial_detach_topic", default_value="/cs625/carry/detach", description="Absolute Gazebo transport detach topic used when initial_detach is true."),
        DeclareLaunchArgument("prefix", default_value="", description="Optional TF and joint-name prefix; must match the underlay controller configuration."),
        # These settings are consumed by sim_moveit.launch.py but were only
        # available because the included control launch declared them and
        # IncludeLaunchDescription publishes its arguments as global launch
        # configurations.  Declare them here so the application MoveIt include
        # no longer depends on include-order side effects.
        DeclareLaunchArgument("safety_limits", default_value="true", description="Enable the CS625 safety-limit controller in the shared description."),
        DeclareLaunchArgument("safety_pos_margin", default_value="0.15", description="Safety-limit joint position margin in radians."),
        DeclareLaunchArgument("safety_k_position", default_value="20", description="Safety-limit position controller gain."),
        DeclareLaunchArgument("moveit_config_package", default_value="elite_cs625_moveit_config", description="Underlay MoveIt configuration package."),
        DeclareLaunchArgument("semantic_package", default_value="cs625_bringup", description="Package containing the application SRDF overlay."),
        DeclareLaunchArgument("semantic_file", default_value="config/cs625_active_perception.srdf", description="Application SRDF that preserves the senior arm semantics and adds gripper-adjacency exemptions."),
        DeclareLaunchArgument("moveit_controllers_package", default_value="cs625_bringup", description="Package owning the simulation MoveIt controller mapping."),
        DeclareLaunchArgument("moveit_controllers_file", default_value="sim_moveit_controllers.yaml", description="Simulation MoveIt trajectory/controller configuration matching sim_controllers.yaml."),
        DeclareLaunchArgument("moveit_sensors_config", default_value=moveit_sensors_default, description="Normalized point-cloud configuration for MoveIt scene updates."),
        DeclareLaunchArgument("headless", default_value="false", description="Run Gazebo without GUI. WSL2/GPU: false; VMware headless: true (Xvfb+ogre1 fallback)."),
        DeclareLaunchArgument("camera_image_width", default_value="1280",
                              description="Eye-in-hand RGB-D image width for the sim profile "
                                          "(matches the real camera: 1280x960)."),
        DeclareLaunchArgument("camera_image_height", default_value="960",
                              description="Eye-in-hand RGB-D image height for the sim profile."),
        # This block is the single place where the simulation profile spells out
        # the measured camera.  The real numbers come from
        # config/real/camera_intrinsics.json (read from /camera/color/camera_info
        # on 2026-10-24) and from the bench frame-rate measurement (0.79 fps for
        # colour+depth at 1280x960, 0.797 fps at 640x480, 23 fps colour-only):
        # the depth stream is the bottleneck, not the resolution.
        DeclareLaunchArgument("camera_rate_hz", default_value="1.0",
                              description="Eye-in-hand RGB-D update rate in Hz. The real "
                                          "cell measures 0.79 fps because the depth stream is "
                                          "the bottleneck; 1 Hz is chosen to reproduce the "
                                          "\"observation phases must wait for a new frame\" "
                                          "timing, not to look good. Passed to the xacro as "
                                          "camera_update_rate."),
        DeclareLaunchArgument("camera_horizontal_fov_deg", default_value="68.98",
                              description="Horizontal FOV 2*atan(640/931.47) of the real "
                                          "camera; documentation value, the intrinsics below "
                                          "set the projection."),
        DeclareLaunchArgument("camera_fx", default_value="931.47",
                              description="Measured focal length x in pixels at 1280x960."),
        DeclareLaunchArgument("camera_fy", default_value="931.60",
                              description="Measured focal length y in pixels at 1280x960."),
        DeclareLaunchArgument("camera_cx", default_value="648.70",
                              description="Measured principal point x (8.7 px right of centre)."),
        DeclareLaunchArgument("camera_cy", default_value="449.32",
                              description="Measured principal point y (30.7 px above centre)."),
        DeclareLaunchArgument("camera_clip_near", default_value="0.2",
                              description="RGB-D near clip in metres (real PS800-E1 is "
                                          "unusable closer than ~0.2 m)."),
        DeclareLaunchArgument("camera_clip_far", default_value="3.0",
                              description="RGB-D far clip in metres (the task never looks "
                                          "further than 3 m)."),
        DeclareLaunchArgument("camera_noise_mean", default_value="0.0",
                              description="Depth Gaussian noise mean in metres."),
        DeclareLaunchArgument("camera_noise_stddev", default_value="0.003",
                              description="Depth Gaussian noise sigma in metres; the real "
                                          "ICP residual on metal parts is 3-4 mm."),
        DeclareLaunchArgument("gazebo_model_file", default_value="/tmp/cs625_active_perception_gazebo_model.urdf", description="Generated visual-mesh-free URDF used only by Gazebo."),
        DeclareLaunchArgument("official_sim_launch", default_value="", description="Pinned official CS625 simulation launch path; empty means not connected."),
    ]
    return LaunchDescription(
        plugin_environment + arguments + [OpaqueFunction(function=_compose)]
    )
