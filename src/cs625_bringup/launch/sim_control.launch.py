"""CS625 Gazebo control chain with deterministic model spawn ordering.

The application xacro continues to wrap the senior CS625 description.  This
launch owns only the simulation process ordering that the application needs:
Gazebo and robot_state_publisher start first, the robot is created once from
the transient-local robot_description topic, and controllers are spawned only
after entity creation succeeds.
"""

import pathlib

import yaml

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def camera_arguments() -> list:
    """xacro arguments for the measured Percipio PS800-E1 camera.

    All twelve numbers describe the real camera (1280x960, fx 931.47, fy 931.60,
    cx 648.70, cy 449.32, 68.98 deg horizontal FOV, 0.2-3.0 m clip, 3 mm depth
    sigma).  ``sim_base.launch.py`` is the profile entry point and documents the
    provenance of each one; this launch is also included directly by
    ``sim_active_localization.launch.py``, so its defaults mirror sim_base.

    本函数只服务 ``ExecuteProcess`` 的真实 argv：每个 ``name:=value`` 拆成
    ``name:=`` 和值两个 token，由 prepare_gazebo_model.py 再拼回去交给 xacro。
    """
    arguments: list = []
    for name in (
        "camera_image_width",
        "camera_image_height",
        "camera_horizontal_fov_deg",
        "camera_fx",
        "camera_fy",
        "camera_cx",
        "camera_cy",
        "camera_clip_near",
        "camera_clip_far",
        "camera_noise_mean",
        "camera_noise_stddev",
        "camera_enabled",
    ):
        arguments += [f"{name}:=", LaunchConfiguration(name)]
    # The Gazebo sensor element still calls the rate camera_update_rate; the
    # profile-facing launch argument is camera_rate_hz (1 Hz, real 0.79 fps).
    arguments += ["camera_update_rate:=", LaunchConfiguration("camera_rate_hz")]
    return arguments


def _compose(context):
    description_path = PathJoinSubstitution(
        [
            FindPackageShare(LaunchConfiguration("description_package")),
            "urdf",
            LaunchConfiguration("description_file"),
        ]
    )
    controllers_path = PathJoinSubstitution(
        [
            FindPackageShare(LaunchConfiguration("runtime_config_package")),
            "config",
            LaunchConfiguration("controllers_file"),
        ]
    )
    gazebo_model_path = LaunchConfiguration("gazebo_model_file")
    # gz_ros2_control is configured by the robot model to read
    # ``robot_description`` from this node.  Publish the exact renderer-safe
    # Gazebo model prepared below, not the separate full MoveIt-oriented
    # expansion: that latter expansion can select mock_components hardware and
    # makes controller initialization order-dependent.
    gazebo_robot_description = {
        "robot_description": Command(
            [FindExecutable(name="cat"), " ", gazebo_model_path]
        )
    }

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"use_sim_time": True}, gazebo_robot_description],
    )

    headless = LaunchConfiguration("headless").perform(context).lower()
    server_only = headless in ("1", "true", "yes", "on")
    # Standard Fortress EGL headless rendering with Ogre2.  On GPU-less VMs the
    # Ogre-Next 2.2.5 EGL PBuffer path may select /dev/dri/card0 and stall; the
    # VMware workaround (Xvfb + ogre1) is documented in WORKLOG_2026-08-04_RGBD_RENDER_SOLUTION.md.
    gz_flags = (
        " -s -r -v 4 --headless-rendering "
        if server_only
        else " -r -v 4 "
    )
    actions = []
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [FindPackageShare("ros_gz_sim"), "/launch/gz_sim.launch.py"]
        ),
        launch_arguments={
            "gz_args": [gz_flags, LaunchConfiguration("world_file")]
        }.items(),
    )

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="clock_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        name="cs625_spawn_robot",
        output="screen",
        arguments=[
            "-file",
            gazebo_model_path,
            "-name",
            "cs",
        ],
    )
    # Harmonic/Ogre2 on the target WSL renderer stalls while loading the
    # upstream DAE visual meshes into a camera render scene.  Gazebo receives
    # a visual-mesh-free but kinematically identical URDF by default; RSP and
    # MoveIt keep the complete official description above.  The generated file
    # retains collision, joints, ros2_control and the eye-in-hand RGB-D sensor.
    # ``gazebo_visuals:=true`` keeps the mesh visuals so the arm is drawn in the
    # Gazebo GUI; that path is opt-in because it is the one that can stall the
    # sensor render scene.
    gazebo_visuals = LaunchConfiguration("gazebo_visuals").perform(context).lower() in (
        "1",
        "true",
        "yes",
        "on",
    )
    # 为什么把注入器接在这条 prepare 命令上：Gazebo 实体（ros_gz_sim create -file）
    # 和 robot_state_publisher（cat 同一个文件）都只读 prepare 生成的这份 URDF，所以
    # 想影响仿真里的控制，就必须改这份文件。而 gz_ros2_control 的
    # position_proportional_gain 只能写在 URDF 的 <hardware> 块里、运行中设不了，
    # 那段硬件块在厂商只读包 eli_cs_robot_description 里（项目规则不允许改厂商）。
    # 于是让 scripts/sim_robot_description.py 以 xacro 的同一调用形状
    # （<xacro> <描述> [key:=value ...]）包一层，由 prepare_gazebo_model.py 先调它：
    # 默认把 CS625_POSITION_PROPORTIONAL_GAIN（默认 5.0）塞进第一个 <hardware> 块，
    # 并在用厂商描述时把工具网格换成对称的 gripper_0920；已有该参数就不动，所以对
    # 自带 0.5 的仓库包装层描述是 no-op。注入先于去网格，--keep-visuals 时换上的
    # 对称夹爪网格会被保留。
    _repo_root = pathlib.Path(__file__).resolve().parents[3]
    prepare_gazebo_model_cmd = [
        FindExecutable(name="python3"),
        PathJoinSubstitution(
            [
                FindPackageShare("cs625_bringup"),
                "scripts",
                "prepare_gazebo_model.py",
            ]
        ),
        "--preprocess",
        str(_repo_root / "scripts" / "sim_robot_description.py"),
    ]
    if gazebo_visuals:
        prepare_gazebo_model_cmd.append("--keep-visuals")
    prepare_gazebo_model_cmd += [
        "--output",
        gazebo_model_path,
        "--xacro",
        FindExecutable(name="xacro"),
        description_path,
        "name:=cs",
        "cs_type:=",
        LaunchConfiguration("cs_type"),
        "prefix:=",
        LaunchConfiguration("prefix"),
        "safety_limits:=",
        LaunchConfiguration("safety_limits"),
        "safety_pos_margin:=",
        LaunchConfiguration("safety_pos_margin"),
        "safety_k_position:=",
        LaunchConfiguration("safety_k_position"),
        "sim_ignition:=true",
        "tool_gravity:=",
        LaunchConfiguration("tool_gravity"),
        "gripper_actuated:=",
        LaunchConfiguration("gripper_actuated"),
        "simulation_controllers:=",
        controllers_path,
        "initial_positions_file:=",
        LaunchConfiguration("initial_positions_file"),
    ] + camera_arguments()
    prepare_gazebo_model = ExecuteProcess(
        cmd=prepare_gazebo_model_cmd,
        output="screen",
    )
    joint_state_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="spawner_joint_state_broadcaster",
        arguments=[
            "joint_state_broadcaster",
            "-c",
            "/controller_manager",
            "--controller-manager-timeout",
            LaunchConfiguration("controller_manager_timeout"),
            "--switch-timeout",
            LaunchConfiguration("controller_switch_timeout"),
            "--service-call-timeout",
            LaunchConfiguration("controller_service_call_timeout"),
        ],
        output="screen",
    )
    trajectory_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="spawner_joint_trajectory_controller",
        arguments=[
            "joint_trajectory_controller",
            "-c",
            "/controller_manager",
            "--controller-manager-timeout",
            LaunchConfiguration("controller_manager_timeout"),
            "--switch-timeout",
            LaunchConfiguration("controller_switch_timeout"),
            "--service-call-timeout",
            LaunchConfiguration("controller_service_call_timeout"),
        ],
        output="screen",
    )
    # 2026-12-19：默认**不再 spawn gripper_controller**。
    # 原因：双指现在默认用 fixed 关节固定在闭合基准（gripper_actuated:=false），
    # URDF 里只有**一个** ros2_control 系统（机械臂 cs），没有夹爪命令接口；
    # 继续 spawn 会得到 "Failed loading controller gripper_controller" 的 FATAL。
    # 要做外撑可动时：xacro 传 gripper_actuated:=true，并把双指关节并入同一控制系统，
    # 再把这个 LaunchConfiguration 设为 true。
    gripper_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="spawner_gripper_controller",
        condition=IfCondition(LaunchConfiguration("spawn_gripper_controller")),
        arguments=[
            "gripper_controller",
            "-c",
            "/controller_manager",
            "--controller-manager-timeout",
            LaunchConfiguration("controller_manager_timeout"),
            "--switch-timeout",
            LaunchConfiguration("controller_switch_timeout"),
            "--service-call-timeout",
            LaunchConfiguration("controller_service_call_timeout"),
        ],
        output="screen",
    )

    start_spawn_after_model_prepared = RegisterEventHandler(
        OnProcessExit(target_action=prepare_gazebo_model, on_exit=[spawn_robot])
    )
    # ``ros_gz_sim create`` returns as soon as the entity request is accepted.
    # RSP starts at t=7 s below; the controller manager only becomes fully
    # configurable after it receives that robot_description and initializes
    # its resource manager.  Its services exist earlier, so the spawner's own
    # service wait is not a readiness test.  Start controllers at t=12 s to
    # avoid the observed "already loaded / failed to configure" race.
    start_joint_state_after_spawn = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            # 2026-12-19：12 s → 18 s。GUI 模式下 Gazebo GUI 先起、世界后加载，
            # controller_manager 拿到 robot_description 更晚；12 s 在 GUI 里会撞上
            # "no controller with this name exists"（实测 jbc/jtc 双双失败）。
            on_exit=[TimerAction(period=18.0, actions=[joint_state_spawner])],
        )
    )
    initial_detach_enabled = (
        LaunchConfiguration("initial_detach").perform(context).lower()
        in ("1", "true", "yes", "on")
    )
    if initial_detach_enabled:
        initial_detach_topic = LaunchConfiguration("initial_detach_topic").perform(context)
        if not initial_detach_topic.startswith("/"):
            raise ValueError(
                "initial_detach_topic must be an absolute Gazebo transport topic"
            )
        detach_process = ExecuteProcess(
            cmd=[
                FindExecutable(name="gz"),
                "topic",
                "-t",
                initial_detach_topic,
                "-m",
                "gz.msgs.Empty",
                "-p",
                "unused: true",
            ],
            output="screen",
        )
        # DetachableJoint is attached by default in Gazebo Harmonic.  Its
        # transport subscriber is created a few seconds after entity creation,
        # so publish at t=9 s (after RSP and plugin setup, before controllers)
        # rather than immediately after ``create`` exits.
        actions.append(
            RegisterEventHandler(
                OnProcessExit(
                    target_action=spawn_robot,
                    on_exit=[TimerAction(period=9.0, actions=[detach_process])],
                )
            )
        )
    # Gazebo's control plugin can also subscribe to /robot_description.  The
    # full RSP description is deliberately suitable for MoveIt and may contain
    # a non-Gazebo mock hardware stanza, while the generated model passed to
    # ``ros_gz_sim create`` contains the required GazeboSimSystem stanza.  If
    # RSP publishes first, controller_manager nondeterministically initializes
    # the wrong hardware.  Start RSP only after the spawned model has had time
    # to initialize its own control plugin; later topic data is then ignored
    # by the already initialized resource manager.
    start_robot_state_publisher_after_spawn = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=[TimerAction(period=7.0, actions=[robot_state_publisher])],
        )
    )
    start_trajectory_after_joint_state = RegisterEventHandler(
        OnProcessExit(target_action=joint_state_spawner, on_exit=[trajectory_spawner, gripper_spawner])
    )
    # Register handlers before their target processes can exit.
    return actions + [
        clock_bridge,
        gazebo,
        start_spawn_after_model_prepared,
        start_joint_state_after_spawn,
        start_robot_state_publisher_after_spawn,
        start_trajectory_after_joint_state,
        prepare_gazebo_model,
    ]


# The calibrated eye-in-hand pose.  AGENTS.md forbids hardcoding hand-eye
# transforms in the description, so the launch reads them here and passes them to
# xacro explicitly; the xacro defaults carry the same numbers for bare
# invocations, and test/contract_checks.py fails when the two drift apart.
CAMERA_EXTRINSICS = (
    pathlib.Path(__file__).resolve().parent.parent
    / "config"
    / "camera_extrinsics_sim.yaml"
)
CAMERA_EXTRINSIC_ARGUMENTS = (
    "camera_mount_xyz",
    "camera_mount_rpy",
    "camera_optical_rpy",
    "camera_color_xyz",
    "camera_color_rpy",
)


def camera_extrinsic_arguments() -> list:
    """xacro arguments for the real camera pose, from the calibration config."""

    if not CAMERA_EXTRINSICS.is_file():
        raise RuntimeError(
            f"{CAMERA_EXTRINSICS} is missing; regenerate it with "
            "scripts/camera_extrinsics.py rather than letting the description "
            "fall back to an uncalibrated camera pose"
        )
    parameters = yaml.safe_load(CAMERA_EXTRINSICS.read_text(encoding="utf-8"))[
        "cs625_camera_extrinsics"
    ]["ros__parameters"]
    arguments: list = []
    for name in CAMERA_EXTRINSIC_ARGUMENTS:
        arguments += [
            f"{name}=",
            " ".join(str(value) for value in parameters[name]),
            " ",
        ]
    return arguments


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("cs_type", default_value="cs625"),
            DeclareLaunchArgument("prefix", default_value=""),
            DeclareLaunchArgument("safety_limits", default_value="true"),
            DeclareLaunchArgument("safety_pos_margin", default_value="0.15"),
            DeclareLaunchArgument("safety_k_position", default_value="20"),
            DeclareLaunchArgument("runtime_config_package", default_value="cs625_bringup"),
            DeclareLaunchArgument("controllers_file", default_value="sim_controllers.yaml"),
            DeclareLaunchArgument(
                # 2026-12-19 所有者要求：仿真**默认就是可动夹爪**（prismatic 0–30 mm/侧），
                # 否则"撑进扶手"根本无从验证。真机模式不走这条（它用 fixed + EFG80 桥）。
                "gripper_actuated", default_value="true",
                description="true = 双指可动（prismatic + 并入单一 ros2_control 系统）"),
            DeclareLaunchArgument(
                "spawn_gripper_controller", default_value="true",
                description="双指默认 fixed 闭合，不需要夹爪控制器；改可动夹爪时设 true"),
            DeclareLaunchArgument("description_package", default_value="cs625_ap_description"),
            DeclareLaunchArgument("description_file", default_value="cs625_active_perception.urdf.xacro"),
            DeclareLaunchArgument(
                "initial_positions_file",
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare("eli_cs_robot_description"),
                        "config",
                        "initial_positions.yaml",
                    ]
                ),
                description="Joint positions used when Gazebo initializes ros2_control.",
            ),
            DeclareLaunchArgument(
                "initial_detach",
                default_value="false",
                description="Publish one Gazebo DetachableJoint detach command after robot spawn.",
            ),
            DeclareLaunchArgument(
                "initial_detach_topic",
                default_value="/cs625/carry/detach",
                description="Absolute Gazebo transport topic used by initial_detach.",
            ),
            DeclareLaunchArgument("world_file", default_value="empty.sdf"),
            DeclareLaunchArgument("headless", default_value="true"),
            DeclareLaunchArgument(
                "camera_image_width",
                default_value="1280",
                description="Eye-in-hand RGB-D image width (real camera: 1280x960).",
            ),
            DeclareLaunchArgument(
                "camera_image_height",
                default_value="960",
                description="Eye-in-hand RGB-D image height (real camera: 1280x960).",
            ),
            DeclareLaunchArgument(
                "tool_gravity",
                default_value="false",
                description=(
                    "Force-accurate mode: leave gravity on the tool-side links "
                    "(ft_sensor + both fingers) so the simulated wrench reads the "
                    "tool weight (~61 N). Default false = all robot links gravity-free."),
            ),
            DeclareLaunchArgument(
                "camera_rate_hz",
                default_value="1.0",
                description=(
                    "Eye-in-hand RGB-D update rate in Hz.  The real cell measures "
                    "0.79 fps for colour+depth; 1 Hz reproduces the observation "
                    "timing.  Passed to the xacro as camera_update_rate."
                ),
            ),
            DeclareLaunchArgument(
                "camera_horizontal_fov_deg",
                default_value="68.98",
                description="Measured horizontal FOV: 2*atan(640/931.47).",
            ),
            DeclareLaunchArgument("camera_fx", default_value="931.47"),
            DeclareLaunchArgument("camera_fy", default_value="931.60"),
            DeclareLaunchArgument("camera_cx", default_value="648.70"),
            DeclareLaunchArgument("camera_cy", default_value="449.32"),
            DeclareLaunchArgument("camera_clip_near", default_value="0.2"),
            DeclareLaunchArgument("camera_clip_far", default_value="3.0"),
            DeclareLaunchArgument("camera_noise_mean", default_value="0.0"),
            DeclareLaunchArgument("camera_noise_stddev", default_value="0.003"),
            DeclareLaunchArgument(
                "camera_enabled",
                default_value="true",
                description="Instantiate the eye-in-hand RGB-D sensor in Gazebo.",
            ),
            DeclareLaunchArgument(
                "gazebo_visuals",
                default_value="false",
                description=(
                    "Keep the CS625 mesh visuals in the Gazebo entity so the arm "
                    "is drawn in the GUI.  Slower and unverified for RGB-D; the "
                    "default mesh-free model is the accepted sensor path."
                ),
            ),
            DeclareLaunchArgument(
                "gazebo_model_file",
                default_value="/tmp/cs625_active_perception_gazebo_model.urdf",
                description="Generated visual-mesh-free URDF used only by Gazebo.",
            ),
            DeclareLaunchArgument(
                "controller_manager_timeout",
                default_value="60",
                description="Seconds to wait for the controller-manager services.",
            ),
            DeclareLaunchArgument(
                "controller_switch_timeout",
                default_value="60",
                description="Seconds to wait while Gazebo initializes the render thread.",
            ),
            DeclareLaunchArgument(
                "controller_service_call_timeout",
                default_value="60",
                description="Seconds to wait for a controller-manager service response.",
            ),
            OpaqueFunction(function=_compose),
        ]
    )
