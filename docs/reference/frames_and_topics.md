# 坐标系与话题约定（2026-11-29）

> 取代归档的 `frames_and_topics.md`（那份只覆盖早期 P3/P4 话题）。

## 1. TF 链

```text
world → base_link                                  世界与机械臂基座
base_link → shoulder_link → upperarm_link → forearm_link
          → wrist_1_link → wrist_2_link → wrist_3_link
          → flange ├→ upper_adapter_link → ft_sensor → tool0 ├→ gripper_left_finger_link
                   │                                                └→ gripper_right_finger_link
                   ├→ camera_mount_link → camera_link ├→ camera_depth_optical_frame
                   │                                  └→ camera_color_optical_frame
                   └→ my_end_effector_link（TCP，xyz=(−0.0305, 0, 0.0995)）
```

```text
工具常量（2026-12-05 新末端）：
  T_flange_tcp   = (-0.0305, 0, 0.0995) m（夹爪扶手中心；装机时须与示教器 TCP 同步）
  T_flange_ft    = (0, 0, 0.045) m（KWR75 工具侧端面；+X/+Y/+Z 对齐传感器输出）
  T_flange_pivot = (-0.046, 0, 0.3755) m（工件旋转枢轴，独立保留于 common.yaml）
角度约定：base_link 系，X 前 Z 上（REP-103），绕 +Z 俯视逆时针为正
```

## 2. 位姿接口（应用层）

| 话题 | 类型 | 用途 |
|---|---|---|
| `/tcp_pose_broadcaster/pose` | `PoseStamped` | 当前 TCP（面板/门检/场景都用它） |
| `/slot_target_pose` | `PoseStamped` | R1：插槽位姿（**只作对比**，不作插入权威） |
| `/slot_precision_view_tcp_pose` | `PoseStamped` | S0：插槽精观测视角 |
| `/box_target_pose` | `PoseStamped` | S3：工件位姿（抓取依据） |
| `/box_precision_view_tcp_pose` | `PoseStamped` | S2：工件精观测视角 |
| `/box_grasp_tcp_pose`、`/box_pre_grasp_tcp_pose` | `PoseStamped` | 师兄桥按 S3 推出的抓取/预抓取 |

> 以上 `/slot_target_pose`、`/box_*` 为已冻结示教链 RVS 桥（9999）发布话题（RVS 命令端口 7000、RVS_AI_Center 2024）；效率模式主线使用 ROS 相机与 `measure_object.py` / `slot_corner_anchor.py`，不依赖 RVS。

## 3. 状态与安全

| 话题 | 说明 |
|---|---|
| `/io_and_status_controller/safety_mode` | 1=NORMAL 才允许运动 |
| `/io_and_status_controller/robot_mode` | 7=RUNNING |
| `/io_and_status_controller/robot_task_running` | 外部控制程序是否在跑 |
| `/speed_scaling_state_broadcaster/speed_scaling` | 速度滑条（0 = 程序暂停） |
| `/eli_ros2_control_node` / 动作接口 | `arm_controller/follow_joint_trajectory`（仿真为 `/joint_trajectory_controller/follow_joint_trajectory`） |

## 4. 力矩与传感

| 话题 | 现状 |
|---|---|
| `/joint_states`（effort 字段） | 125 Hz，可读 Σ\|τ\| 作为接触代理 |
| `/ft_sensor/wrench`、`diagnostics` | **坤维 KWR75 驱动话题**（`scripts/ft_sensor_node.py`，RS485 **1 kHz** 流模式；`experiment_recorder.py` 按 20 Hz 采样归档）；待传感器装机后接入真实力控闭环 |
| `force_torque_sensor_broadcaster` | 官方驱动内置只读端口当前无外置六维力硬件数据（非 KWR75） |

## 5. 相机与点云

| 话题 | 说明 |
|---|---|
| `/sensors/camera/points` | 归一化点云（面板 3D 场景与离线/仿真统一契约使用） |
| 品牌原始话题 `/camera/*` | **真机效率模式现状**：`start_real_stack.sh` 默认 `launch_sensor_adapter:=false`，面板与 `measure_object.py` 直接订阅 `/camera/*`（仅在启用 `cs625_sensor_adapter` 或仿真对照时统一重映射到 `/sensors/camera/*`） |

## 6. 不变量（违反即报错）

```text
· RVS 与 ROS 相机互斥：不能同时占用相机
· 反控端口 50001/50003/50004 由机器人主动拨入，本侧只监听
· 位姿门只验证"与计算目标一致"，不验证"目标本身正确"
```

## 7. 契约现状（2026-12-19 复核：producer / 多发布者）

> `AGENTS.md`「Sim/real contract」必需话题的**当前实现状态**，2026-12-19 复核（以工作区代码为准，
> 注意部分 NBV 文件尚未提交）。

| 话题 | 现状 |
|---|---|
| `/perception/localization_quality` | **有生产者**：`cs625_view_evaluation/localization_quality_estimator.py` 发 `/perception/localization_quality`（消息 `LocalizationQuality.msg`）。但**两文件均未提交(`??`)、且估计器未接入任何 launch** → **运行时不生效**，需提交 + 接入 launch。 |
| `/scene/fused_cloud` | **仍无 `create_publisher`**（测绘/融合层未实现）。 |
| `/active_localization/state` | **已单一化（2026-12-19）**：仅 `sim_episode_coordinator` 发；`reachability_filter`、`baseline_selector` 已停发（原三发布者/QoS 冲突已消除）。 |
| `/motion/status` | sim 由 `reachability_filter` 单发；real 由 `real_preflight`(一次性) + `real_readiness_monitor` 发，但全仓与 RViz 面板**无订阅者** → 保持现状。 |

> 来源：由归档原件 `frames_and_topics.md` 更新，补入 tcp_pose_broadcaster、RVS 采集话题、
> 状态/力矩话题与当前不变量。
