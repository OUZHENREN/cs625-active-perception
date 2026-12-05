# 2026-12-05 工作日志：新末端 URDF/6-STL 接入、全仓漏洞审计修复与仿真启动报错定位

> 格式：`## HH:MM 标题` → 「做了什么 / 结果 / 决策或遗留」。数字必须带单位。本日未发生任何真机运动（纯离线 URDF/配置更新、审计修复与仿真日志排障）。

## 18:22 新末端 SolidWorks 导出与 URDF/SRDF/配置接入（前期智能体执行）

### 做了什么
- 定案 KWR75D 双法兰实装 Z 向几何口径：传感器 + 上下转接法兰有效净长 **68.0 mm**（已剔除机械臂末端 J6 止口重合 **6.5 mm**），转接顶板到工件旋转枢轴固定 **307.5 mm**，工件旋转枢轴在 `flange` 系下定为 **`(-46.0, 0.0, 375.5) mm`**（相对旧 `353.0 mm` 净增 **22.5 mm**），与新系统 TCP 分离。
- 导入 SolidWorks `夹持机构_20261205` 6 份二进制 STL 至 `src/cs625_ap_description/meshes/tool/`：
  - `upper_adapter_link.stl`（修除导出时 `0.34661 mm` Y 向偏心，质量 `0.15218 kg`，flange Z `-6.50..+11.50 mm`）；
  - `ft_sensor.stl`（KWR75D 本体，`0.360 kg`，原点位于工具侧端面 `flange + (0, 0, 45.0) mm`，航插角向 `+29.9°` 核对对齐手册 +X/+Y/+Z）；
  - `tool0_20261205_visual.stl`（59,273 面）与 `tool0_20261205_collision.stl`（Open3D 保边界简化 6,000 面，flange Z `38.00..229.50 mm`，净重 `4.7921 kg` = 实秤 `5.450 kg` + 裸下法兰 `0.447 kg` − 双指 `1.1048 kg`）；
  - `finger_left_20261205.stl` 与 `finger_right_20261205.stl`（各 7,576 面、单侧 `0.5524 kg`、闭合外侧跨距 `240.0 mm`、flange Z `26.50..172.50 mm`）。
- 更新 `src/cs625_ap_description/urdf/cs625_active_perception.urdf.xacro`、`cs625_parallel_gripper.xacro`、`cs625_camera_extension.xacro` 与 `src/cs625_bringup/config/cs625_active_perception.srdf`：
  - 建立 TF 链 `flange → upper_adapter_link (0,0,0) → ft_sensor (0,0,0.045) → tool0 (0,0,0) → gripper_{left,right}_finger_link`；
  - `flange → my_end_effector_link` 更新为夹爪扶手中心 **`(-0.0305, 0.0, 0.0995) m`**；
  - `camera_mount_link → camera_link` 移除重复占位视觉/碰撞/质量（外壳实体已并入 `tool0`），保持以 `flange` 为父系；
  - 真机模式手指用 `fixed` 关节固定在 `240.0 mm` 闭合基准，仿真模式用 `prismatic` 关节挂接 `gz_ros2_control/GazeboSimSystem`。
- 同步更新 `config/tasks/common.yaml`、`scripts/run_pick_and_place.py`、`scripts/sim_robot_description.py`（自闭合 `camera_link` 兼容）、`test/test_gripper_mapping.py`、`test/test_sim_robot_description.py`、`docs/TODO.md`、`docs/agent_memory.md`、`docs/reference/flange_interface.md`、`docs/reference/frames_and_topics.md`、`docs/reference/post_upgrade_inputs.md`，并重新 `colcon build --symlink-install` 更新 `install/cs625_ap_description/` 符号链接。

### 结果
- 6 份新 STL 均为合法二进制米制网格（零 NaN、零退化面、零法向翻转、正有向体积），`xacro` 在真机/仿真双模式零 stderr 展开，`check_urdf` 通过。
- 下游工具总负载口径定为 **5.897 kg**，最新工件质量定为 **9.85 kg**（总轴向力约 `154.5 N` vs `700 N` 额定；按 `42 mm` 偏心静态弯矩约 `4.06 N·m`，10° 斜插合计约 `7.3 N·m` vs `18 N·m` 额定）。

### 决策或遗留
- 硬件尚未物理装机与手眼重标定：`config/handeye/tcp_to_camera.json`、`camera_extrinsics_sim.yaml`、`common.yaml` 既有任务位姿以及 `scripts/sync_real_handeye.py` / `scripts/capture_dataset.py` / `scripts/check_tool_envelope.py` 的旧 `353 mm` TCP 常量暂不提前改写，待装机并同步示教器 TCP 后一次性闭环换算。

## 18:41 仿真启动失败日志定位（`sim_base.launch.py` 两次尝试）

### 做了什么
- 复核所有者两次运行 `ros2 launch cs625_bringup sim_base.launch.py` 的完整终端日志、`/tmp/cs625_active_perception_gazebo_model.urdf`、`runtime/logs/driver_155330.log` 与当前宿主机进程表（`ps aux`）。

### 结果
- **第一次启动**（`launch_official_sim:=false launch_fixture_world:=false launch_rviz:=true`）：无报错但 RViz 未弹出。原因：`sim_base.launch.py` 仅在 `launch_official_sim:=true` 时加载 `sim_moveit.launch.py`（RViz2 归其启动），`false` 时只起了 `parameter_bridge` 和 `rgbd_sensor_adapter`。
- **第二次启动**（`launch_official_sim:=true launch_rviz:=true headless:=true`）：核心报错 `ELITE_CS_ROBOT_ROS_DRIVER/EliteCSPositionHardwareInterface ... does not exist`，随后 `joint_state_broadcaster`、`joint_trajectory_controller`、`gripper_controller` 全部因缺少 state/command interfaces 退出（exit code 1），`move_group` 报 `Publisher already registered for node name: 'move_group'`。
- **100% 实证根因（与今日 URDF 改动无关）**：12 月 2 日 15:53 启动的真机驱动栈仍在后台运行（同 `ROS_DOMAIN_ID`）：`real_base.launch.py`（PID `1044094`）、`eli_ros2_control_node`（PID `1044100`）、真机 `robot_state_publisher`（PID `1044103`）、真机 `move_group`（PID `1044492`）、`percipio_camera`（PID `880575`）。
  - 时序证据：`1796467647.693` Gazebo 正确 spawn 了带 `gz_ros2_control/GazeboSimSystem` 的 `/tmp/cs625_active_perception_gazebo_model.urdf`；`1796467648.979` Gazebo `controller_manager` 订阅 `/robot_description`；仅 `12 ms` 后（`1796467648.991`，比仿真 `robot_state_publisher-8` 在 `1796467656.264` 启动早 **7.3 s**）即读到了后台真机 `robot_state_publisher` 锁存的 `TRANSIENT_LOCAL` 真机 URDF（含 `EliteCSPositionHardwareInterface`），加载硬件插件失败并拒绝后续仿真 URDF 重载。
  - 交叉证据：后台 `runtime/logs/driver_155330.log` 在 `1796467657.245 / 1796467659.802 / 1796467662.070` 同步记录了真机 `eli_ros2_control_node` 收到仿真 `/robot_description` 并打印 `Ignoring attempt to reload a robot description`。
- **其余非致命日志项**：
  - `Mesh construction from an SDF has not been implemented yet for dartsim`：Gazebo Harmonic DART 物理引擎不支持 URDF→SDF 三角网格碰撞体（`-v 4` 调试输出），意味着 `upper_adapter_link` / `ft_sensor` / 新手指的 STL `<collision>` 仅在 **MoveIt/FCL** 中生效，Gazebo 物理侧会被跳过；
  - `move_group-9` exit code `-11`：仅出现在 `Ctrl-C`（SIGINT）关闭阶段的 `rclcpp::Executor::~Executor()` 析构竞态，非启动故障；
  - `sim_moveit.launch.py` 沿用厂商 `cs625_moveit_controllers.yaml`（控制器名 `arm_controller`），而仿真 `sim_controllers.yaml` 启动的是 `joint_trajectory_controller`——`run_task.py --world sim` 直接发 `/joint_trajectory_controller/follow_joint_trajectory` 不受影响，但若在仿真 RViz 中直接点 MoveIt `Plan & Execute` 会因找不到 `arm_controller` 失败。

### 决策或遗留
- 本轮未擅自杀掉后台真机进程；运行仿真前须先执行 `bash scripts/stop_all_drivers.sh`（VS Code 任务 ⑧），或以独立域隔离 `ROS_DOMAIN_ID=42 ros2 launch cs625_bringup sim_base.launch.py launch_official_sim:=true launch_rviz:=true headless:=true`。

## 19:15 全仓漏洞审计与直接修复

### 做了什么
- 逐文件核查 6 份新 STL 拓扑/包围盒/权限、`xacro` 双模式展开、`scripts/sim_robot_description.py` 注入结果、`cs625_parallel_gripper.xacro` / `cs625_active_perception.srdf`、`scripts/check_tool_envelope.py`、`scripts/update_grasped_box.py`、`config/tasks/world_sim.yaml` 及 `docs/reference/*` 一致性，直接修复 7 处确认问题：
  1. **修复 6 份新 STL 权限异常**：`chmod 644` 归正 `upper_adapter_link.stl` / `tool0_20261205_collision.stl`（原 `0666` 全局可写）与 `ft_sensor.stl` / `tool0_20261205_visual.stl` / `finger_{left,right}_20261205.stl`（原 `0755` 带可执行位）。
  2. **修复 `scripts/sim_robot_description.py:145` 增益重复注入 bug**：新夹爪在 URDF 尾部增加了第二个 `<plugin>gz_ros2_control/GazeboSimSystem</plugin>`，原代码 `xml.split("<plugin")[-1]` 误判无增益，导致 `gz_ros2_control` 插件内 `<position_proportional_gain>0.5</position_proportional_gain>` 被重复注入两次（实测 `gain_count=2`）；改为直接按 `gz_ros2_control` 插件块正则检测，恢复严格幂等（`gain_count=1`）。
  3. **修复 `scripts/sim_robot_description.py:204` 新 `tool0` 碰撞代理尺寸与中心偏移**：新 `tool0` 位于 `flange Z=+45 mm`，实测 `tool0_20261205_collision.stl` 占局部 Z `[-0.0070, +0.1845] m`（长 `191.5 mm`、中心 `+0.08875 m`）；原退回值 `0 0 0.100` / `0.214` 会伸出到 `flange Z=252 mm`（超出实体前端 `22.5 mm`）。同步修正为 `origin="0 0 0.08875"`、`size="0.060 0.140 0.1915"`，并在 `test/test_sim_robot_description.py` 更新/新增 2 项单测。
  4. **清理 `src/cs625_ap_description/urdf/cs625_parallel_gripper.xacro` 与 `cs625_active_perception.srdf` 过期自相矛盾注释**：替换夹爪文件顶部 99 行旧 `夹持机构0228`（X 轴 / `204 mm` / `4.580 kg`）注释，更新 SRDF `tool0` 位置注释。
  5. **补全 `scripts/update_grasped_box.py` ACM 白名单**：在 `link_names` 中补入 `upper_adapter_link` 与 `ft_sensor`。
  6. **修复 `scripts/check_tool_envelope.py:cross_check_config()` 倒挂输出**：原公式在 `tool_flange_to_tcp_mm=99.5` 时输出错误的 `-130 mm behind TCP`；改为正确区分 `ahead of / behind TCP`，并在 `common.yaml` 与脚本内置旧 `353 mm` 包络不一致时打印明确警告（不提前改动装机前实机包络常量）。
  7. **对齐三份参考文档**：勾选 `docs/reference/flange_interface.md` 已完成 2 项（测量中心与 SolidWorks URDF/STL 接入），同步 `docs/reference/post_upgrade_inputs.md` A 节 6 项完成状态以消除与第 0 节冲突，更新 `docs/README.md` 导航与日期。

### 结果
- 本阶段修复 7 项离线/注入器/文档漏洞（`sim_robot_description.py` 增益双重写与旧 `tool0` 代理、6 份 STL 权限、`cs625_parallel_gripper.xacro` 与 `cs625_active_perception.srdf` 过期注释、`update_grasped_box.py` ACM 白名单、`check_tool_envelope.py`、`flange_interface.md` / `post_upgrade_inputs.md` / `README.md`）。

### 决策或遗留
- 随后按所有者 19:19 指令，将历史模型/配置正式留档并把最新模型与 TCP/枢轴定义全量同步至示教模式与效率模式（见下节 19:25）。

## 19:25 历史留档与新模型/新 TCP 全量同步至示教模式与效率模式

### 做了什么
- **历史文件与旧模型完整留档（零删除）**：
  - 4 份旧 STL（`gripper_0920.stl`、`tool0_vision_body.stl`、`gripper_arm_left.stl`、`gripper_arm_right.stl`）原位保留于 `src/cs625_ap_description/meshes/tool/`；
  - 从升级前基线提交 `47f08ba` 导出完整快照至 `docs/archive/2026-12-05-pre-kwr75-upgrade/`（含 `MANIFEST.md` + 12 份旧 URDF/SRDF/配置/手眼/示教数学文件与 SHA-256 校验）。
- **统一三处默认模型入口**：`src/cs625_bringup/launch/real_moveit.launch.py`、`teaching_rviz.launch.py`、`sim_cell.launch.py` 默认描述全部切至 `cs625_ap_description / cs625_active_perception.urdf.xacro`；`cs625_active_perception.srdf` 补齐 `upper_adapter_link` / `wrist_3_link` 与双指免碰撞对；`src/cs625_ap_description/README.md` 同步 TF 链。
- **示教模式全量同步**：
  - `scripts/teaching/pose_math.py`：引入 `T_TCP_PIVOT = (-15.5, 0, +276.0) mm` 与共轭旋转 `rotate_around_pivot()`，按 `T_new = T_old @ inv(T_TCP_PIVOT)` 更新 `T_B_TCP`（`t = [-0.0195, -0.215, -0.135]`）与 `T_S_TCP`（`t = [-0.0975, -0.193, -0.1365]`），保证 `insert_from_slot` / `lock_from_insert` 绕工件底部枢轴旋转（倾斜 −10° 时工件枢轴世界坐标不动，转正 +10° 严格可逆）；
  - `scripts/teaching/record_slot_reference.py`：改为复用 `pose_math.T_S_TCP` 与 `rotate_around_pivot`；
  - `scripts/teaching/rvs_pose_client.py`、`teaching_sequence.py`、`nearest_feasible_view.py`、`scripts/teaching/README.md`：更新 `FLANGE_TO_TCP = (-0.0305, 0.0, 0.0995)` 与 `99.5 / 229.5 mm` 默认口径。
- **效率模式与共享链路全量同步**：
  - `config/tasks/common.yaml`：将全部 37 个 TCP 位姿按严格刚体变换同步换算（固定工件/相机位姿右乘 `inv(T_TCP_PIVOT)`，固定关节位姿 `j4_park_pose` / `teaching_observation_candidates` 按 `T_flange_tcp_new - T_flange_tcp_old` 换算），同步 `grasp_in_workpiece_frame`、`tool_body_half_extent_xy_m: 0.1271` 及 `workspace_bounds` 四分区边界（37/37 位姿全部落入分区）；
  - `config/handeye/tcp_to_camera.json`、`src/cs625_bringup/config/camera_extrinsics_sim.yaml`、`cs625_active_perception.urdf.xacro`、`scripts/sync_real_handeye.py`、`scripts/capture_dataset.py`：按相机固定在 KWR75 下游 `tool0` 整体前移 `+22.5 mm` 做 CAD 预平移与新 TCP 组合（`T_tcp_cam` 平移 `[+0.12745, +0.04221, +0.02054] m`，距新 TCP `135.8 mm`；相机世界位姿不变性误差 `2.78e-17`）；
  - `scripts/goto_slot_insert.py`（共轭旋转）、`scripts/check_tool_envelope.py`（新 TCP 系工具包络 `X[-19.5,+157.6], Y±123.3, Z[-106.0,+130.0] mm` 与新 `T_LINK_BOX`）、`scripts/check_carried_clearance.py`、`scripts/attach_workpiece.py`（`touch_links` 补全 `tool0`/`ft_sensor`/`upper_adapter_link`/双指）、`scripts/update_grasped_box.py`、`config/tasks/world_sim.yaml`（`sim_gripper_stroke_m: 0.003285`）。
- **单测同步与新增回归测试**：更新 `test_attach_workpiece.py`（新增枢轴共轭旋转不变性与可逆性测试）、`test_audit_holes.py`、`test_capture_reference.py`、`test_real_handeye_chain.py`、`test_sim_plumbing.py`、`test_sim_robot_description.py`。

### 结果
- `source scripts/source_dev_env.sh --full && python3 -m pytest test/ -q`：**462 passed in 22.43s**（0 failed）；
- `python3 test/contract_checks.py`：**PASS**；
- `python3 scripts/check_docs.py`：**ALL DOC CHECKS PASSED**；
- `scripts/sim_robot_description.py` + `check_urdf`：**`gain_count=1`**、新 `tool0` 代理 `xyz="0 0 0.08875"` / `size="0.060 0.140 0.1915"`、URDF 解析与 TF 树合法、零 stderr；
- `common.yaml` 校验：`grasp_in_workpiece_frame` 往返误差 `< 1e-6 m`，全部 `workpiece_views` 站位相机世界位姿不变性误差 `4.95e-7 m`，37/37 个任务与观测位姿全部落在 `workspace_bounds` 内；
- 未触碰真实机械臂，未发生真机运动。

### 决策或遗留
- 随后先补录 13:36–18:40 原始 STEP 体积质量标定明细（20:32），并于 21:08 实启 Gazebo + MoveIt 与 1:1 `sim_cell` 复检效率模式 21 阶段，捕获并修复两处 `run_pick_and_place.py` 运行时异常及仿真 MoveIt 控制器名冲突，完成冗余归档与 12 月计划更新（见下两节）。

## 20:32 补录：前期 CAD/STEP 体积质量标定与 URDF 接入实测明细（交叉引用 18:22）

### 做了什么
- **13:36–15:06（几何口径与 STEP 质量标定）**：
  - 按所有者确认口径定案并落盘 `68.0 mm`（剔除 J6 重合 `6.5 mm`）+ `307.5 mm` → 工件旋转枢轴 `(-46.0, 0.0, 375.5) mm`，并定案 4 刚体 SolidWorks 导出方案（上游、下游固定主体、左/右手指）。
  - 在隔离临时目录安装 `cascadio` + `trimesh`，结合 `test/inspect_stl_mass_properties.py` 对 4 份原始 `.STEP`（来自 `E:\Desktop\Recent\Robotic arm\01_20261112_六维力控前期工作`）做高精度网格化与封闭体积积分：
    - 旧下法兰 `执行器连接法兰_00.STEP`（`70×52×172 mm`）：`149.382 cm³`，按 6061 铝 `2700 kg/m³` 得裸盘 **`0.4033 kg`**，与实秤含螺钉 `0.40–0.45 kg` 吻合；
    - 新上法兰 `末端转接法兰_04.STEP`（`Ø80.25×18.0 mm`）：`56.362 cm³`，裸盘 **`0.1522 kg`**（含螺钉约 `0.18 kg`）；
    - 新下法兰 `执行器连接法兰_06.STEP`（`172×70×30 mm`）：`165.524 cm³`，裸盘 **`0.4469 kg`**（质心距底面 `14.32 mm`）；
    - PTFE 支撑臂 `支撑臂对称_20261203.STEP`（`34×58×146 mm`）：单根 `132.376 cm³`，按聚四氟乙烯 `2200 kg/m³` 得 **`0.2912 kg`/根**。
  - 结合所有者实秤下游（不含下法兰）**`5.45 kg`** 与最新工件质量 **`9.85 kg`**，完成 `5.897 kg` 下游质量分摊及 KWR75D 量程/PTFE 摩擦防滑风险复核（`154.5 N` vs `700 N`、10° 斜插静态总弯矩约 `7.3 N·m` vs `18 N·m`）。
- **18:22–18:40（`夹持机构_20261205` 核验与初始接入，见上节 18:22）**：
  - 实测 `shielding_module.stl` 在 `Z=179.3 mm`、`Y=80..110 mm` 扶手跨距为 `240.4 mm`（`-328.0` 至 `-87.6 mm`），与新手指闭合外侧跨距 `240.0 mm` 一致，确认 `joint=0` 为闭合基准且淘汰旧 `204.0 mm` 误推；
  - 核验新 TCP `(-30.5, 0.0, 99.5) mm` 符号（相机在 `+X`、手臂在 `-X`、`-Y` 销孔与 `ft_sensor` `+29.9°` 航插方向对齐手册 `+Fx/+Fy`），导出清理后的 6 份 STL 并完成首次接入；
  - 改写 `cs625_active_perception.urdf.xacro` / `cs625_parallel_gripper.xacro` / `cs625_camera_extension.xacro` / `cs625_active_perception.srdf`、`common.yaml`、`run_pick_and_place.py`、`test/test_gripper_mapping.py` 及 `sim_robot_description.py`（自闭合 `camera_link` 兼容）。

### 结果
- 本对话 18:40 阶段完成时离线验证全部通过：`python3 scripts/check_docs.py`（`ALL DOC CHECKS PASSED`）、`python3 test/contract_checks.py`（`PASS`）、`python3 -m pytest test/ -q`（`460 passed in 21.72s`）、`check_urdf`（真机/仿真双模式解析成功）及 `sim_robot_description.py` 零 stderr 输出（后续 19:15 / 19:25 轮次进一步扩充审计与全量位姿/手眼同步至 `462 passed`）。
- 本对话全程未运行任何真机运动指令。

### 决策或遗留
- 早期遗留的装机后闭环与仿真域隔离要求同上节 19:25（其中 `18:22` 所留位姿/手眼换算已于 `19:25` 按 CAD 预平移完成离线同步，装机后仍须以真实 RVS 重标定与示教器 TCP 同步闭环为准）。

## 21:08 仿真 MoveIt 对齐、效率模式 21 阶段实跑复检、冗余归档与 12 月计划更新

### 做了什么
- **活体 MoveIt + 新 URDF 验证**（`ROS_DOMAIN_ID=42`，`sim_base.launch.py headless:=true`）：验证三控制器全 `active`、`GetStateValidity` 无自碰撞（`valid=True, contacts=[]`）、`/compute_fk` 与设计值误差 `0.00 mm`、效率/示教 14/14 关键位姿 IK 全通过（`insert` J2=`−122.1°`/+7.9°、`straighten` J2=`−125.6°`/+4.4°）。
- **修复仿真 MoveIt 控制器名冲突**：新增 `src/cs625_bringup/config/sim_moveit_controllers.yaml`（映射 `joint_trajectory_controller`），并在 `sim_moveit.launch.py` / `sim_base.launch.py` 默认加载且向 xacro 透传 `simulation_controllers`；重编 `cs625_bringup`。
- **实跑 1:1 仿真场景下效率模式全 21 阶段 `--plan-only`（`sim_cell.launch.py` + `run_task.py --scope load --mode efficient --world sim --plan-only`）**，现场捕获并修复 `scripts/run_pick_and_place.py` 两处真 bug：
  1. `nbv:` 分支（原 3198/3208 行）给局部变量 `detail` 赋值，遮蔽内层函数 `detail(goal, points)`，导致紧随其后的 `observe:slot_coarse` 必报 `TypeError: 'str' object is not callable` → 改名为 `nbv_detail`；
  2. `straighten` / `withdraw` 分支（原 3333/3337 行）的 `chain.get("straighten", (cfg.insert, cfg.insert_tcp_q))` 提前求值 `UnloadConfig` 才有的 `cfg.insert_tcp_q`，导致 `load` 流程第 18 阶段必报 `AttributeError` → 改为惰性判断并回退 `cfg.insert_q`；
  - 并在 `test/test_insert_chain_authority.py` 新增离线回归单测锁定上述两处修复。
- **冗余计划与零引用脚本归档（经所有者审批）**：
  - 移动 5 份已完结/被取代 11 月专题计划至 `docs/plans/archive/2026-11_superseded_plans/`；
  - 移动全仓 0 引用/0 import 的旧估算脚本 `scripts/flange_thickness_impact.py` 至 `docs/archive/2026-12-05-pre-kwr75-upgrade/`（保留 `nbv_score.py` / `fine_view.py` / `lit_triage.py` 与 4 份旧 STL 原位不动）。
- **同步 12 月计划与待办**：记录新夹爪与双法兰已于 2026-12-05 下单、预计下周周中到货；登记所有者新增要求「**新夹爪开合标定**（驱动指令 `position_mm` ↔ 实测物理外跨距 `mm` 映射表）」至 `docs/TODO.md`、`docs/plans/2026-12_PLAN_FORCE_CONTROL_INSERTION.md` 与 `docs/reference/post_upgrade_inputs.md`；明确下周周中到货前聚焦力控软件在环（SIL）与 KWR75 台架零漂，不做 Gazebo 物理 RL 与 NBV 仿真扩展。

### 结果
- `sim_cell.launch.py`：`Added FollowJointTrajectory controller for joint_trajectory_controller`，3/3 控制器 `active`；
- `python3 scripts/run_task.py --scope load --mode efficient --world sim --plan-only`：**21/21 阶段全通过（`RUN_TASK_RC=0`，耗时 `3.7 s`）**，包括 `pre_grasp`（232 pts）、`insert`（837 pts）、`straighten`（394 pts）、`withdraw`（172 pts）；
- `bash scripts/pre_commit_check.sh`（三连检查）：`463 passed` + `Phase 0–6 static contract checks: PASS` + `ALL DOC CHECKS PASSED`；
- 工作日志镜像至 Obsidian 并分两条提交推送至 `origin/main`；全过程无真机运动。

### 决策或遗留
- 硬件下周周中到货前（12/8–12/10）：按更新后的 12 月计划开发力控 SIL（模拟 `/ft_sensor/wrench` 发布器 + 6 姿重力补偿 + 接触状态机 + `K_z=0` 分段位置型导纳）与 KWR75 台架 60 s 零漂自检；
- 硬件到货后（12/11 起）：装机 → 新夹爪开合标定 → 示教器 TCP `(-30.5, 0, 99.5) mm` 同步 → 实测 `T_flange_ft` → RVS 手眼重标定覆盖 CAD 预平移值 → 实机复核 `straighten` J2 余量 → D1–D4 与 P1/P2 实验。

## 21:29 全仓文档命名规范化、每日巡检脚本与 TODO 已完成项自动归拢

### 做了什么
- **全仓文档规范归位与归档（经所有者确认）**：
  - 2 份 8 月创库日志规范命名为日期前置并归位至 `docs/worklogs/2026-08/`（`2026-08-02_WORKLOG_COMMON_PROFILE_UNDERLAY_AUDIT.md`、`2026-08-02_WORKLOG_REUSE_FIRST_BASELINE.md`）；
  - 3 份 `docs/reference/` 活跃参考规范为全小写下划线（`elite_cs625_manual_spec.md`、`paper_data_pure_vision_index.md`、`paper_data_pure_vision_method.md`），同步更新 `docs/README.md`、`flange_interface.md`、`CITATION_MATRIX.md`、`2026-11-29_THESIS_OUTLINE_V2_REVISED.md` 与 `scripts/citation_matrix.py` 全部引用；
  - 5 份过期/错位文件只读归档：`observation_poses_recorded.yaml` 归档至 `docs/archive/2026-12-05-pre-kwr75-upgrade/`，`2026-12-01_frozen_pure_vision_todos.md`、`2026-09-18_zotero_top10_theses.{md,csv}` 与误放根目录的 `cs625-active-perception.code-workspace` 归档至 `docs/archive/2026-12-05-docs-cleanup/`，补齐 `MANIFEST.md` 与 `docs/archive/README.md`。
- **文档命名检查器与每日巡检脚本**：
  - 在 `scripts/check_docs.py` 新增 `find_doc_naming_violations()` / `check_doc_naming()`（支持 `--naming-only`），全量覆盖 `docs/` 根目录白名单、`worklogs/YYYY-MM/`、`decisions/`、`plans/`、`reference/`、`manuals/`、`todos/`、`literature/` 及倒置日期/临时文件拦截，自动接入 pre-commit 钩子；
  - 新增 `scripts/daily_doc_audit.sh`（支持 `--quiet`、`--naming-only`、`--install-hint`），将每日巡检报告落盘至 `runtime/doc_audit/YYYY-MM-DD.log`，超过 30 天的旧回执按月归档至 `runtime/doc_audit/archive/YYYY-MM/`（不删除）。
- **TODO 已完成项自动归拢机制**：
  - 在 `scripts/todo_week.py` 新增 `--tidy` 子命令（`tidy_done_items()`），自动把「九、本周已完成」之前分组中已勾选的 `- [x]`（含缩进续行）移入底部「九、本周已完成」；
  - 在 `scripts/check_docs.py` 的 `check_todo_structure()` 新增拦截规则：上方未完成分组存在残留 `- [x]` 时直接 FAIL 并提示运行 `todo_week.py --tidy`；实跑 `python3 scripts/todo_week.py --tidy` 自动归拢 4 条已完成项；
  - 在 `test/test_check_docs_naming.py` 新增 4 项回归单元测试（全仓 0 违规、常见误命名拦截、`todo_week.py --tidy` 归拢、`check_docs.py` 拦截残留 `[x]`）。

### 结果
- `bash scripts/pre_commit_check.sh`（三连检查）：`467 passed` + `ALL DOC CHECKS PASSED` + `Phase 0–6 static contract checks: PASS`；
- `bash scripts/daily_doc_audit.sh`：PASS，日志落盘至 `runtime/doc_audit/2026-12-05.log`；
- 本日志已镜像同步至 Obsidian，并提交推送至 `origin/main`；全过程纯离线整理，无真机运动。



