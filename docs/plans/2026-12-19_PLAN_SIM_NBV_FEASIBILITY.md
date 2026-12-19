# 仿真里跑"真正的 NBV"可行性评估（2026-12-19，只读审计）

> 只读评估：本文件是唯一写操作。评估期间未启动/重启 Gazebo，未 kill 进程，未发布任何 ROS 话题/服务。
> 所有运行期数据均来自既有 `runtime/`、`log/` 日志与静态代码，路径与行号可直接复核。

## 可行性结论（一句话）

**现有 Gazebo 仿真能跑"NBV 闭环"（生成→硬过滤→选择→执行→等新帧→repeat），但"真正的 NBV"（用实测信息增益/不确定度驱动选视角）目前没有实现——链路里唯一的"收益"项是 `sin(仰角)` 几何代理，`/perception/localization_quality` 根本没有实现；而"点数不足（95/257/261/391）"是**误读**：那 4 个数是关节轨迹的路点数，不是点云点数，真实环境模型门 `valid_points` 实测 14938 已过 12000。**

## 现状与证据

### 1. 仿真相机怎么定义（关键：不在 world SDF，在机器人 xacro）

- world SDF `src/cs625_simulation/worlds/cs625_real_cell.sdf` **没有相机**：只有 `Sensors` 插件（`:36-38`）和一个接触传感器 `task_ground_contact`（`:60-65`）。生成器 `scripts/build_sim_world.py:1007-1036` 同样只写 `Sensors` 插件 + 接触传感器，不生成相机。
- 相机是机器人 xacro 里的 `rgbd_camera`：`src/cs625_ap_description/urdf/cs625_camera_extension.xacro:57-126`；宏参数默认值在 `:11-17`；由 `src/cs625_ap_description/urdf/cs625_active_perception.urdf.xacro:50-62` 传参、`:350-372` 调用。
- launch 侧唯一权威赋值：`src/cs625_bringup/launch/sim_base.launch.py:425-479`（sim profile）与 `sim_control.launch.py:441-479`。
- **当前参数值**（`cs625_camera_extension.xacro:11-17` / `sim_base.launch.py:425-479`）：
  - 分辨率 `width=1280, height=960`；更新率 `update_rate=1.0 Hz`；
  - 视场 `horizontal_fov=68.98°`；内参 `fx=931.47, fy=931.60, cx=648.70, cy=449.32`；
  - 深度量程 `clip near=0.2 m, far=3.0 m`；噪声 `gaussian mean=0.0, stddev=0.003 m`；
  - gz 源话题 `/camera`（`<topic>`，`:122`）。
- 桥接/归一化：`src/cs625_bringup/config/sim_gz_bridge.yaml` 把 gz `/camera/points`(`gz.msgs.PointCloudPacked`) → ROS `/sim/camera/points`；`config/sim.yaml:9-12` 指定 `input_points_topic=/sim/camera/points`、`point_cloud_axis_convention=gazebo_camera_x_forward`；`point_cloud_relay.py` 只做轴变换 `(x,y,z)→(-y,-z,x)` 后转发到 `/sensors/camera/points`（`config/common.yaml:6`）。**relay 不做任何降采样/体素滤波**（`point_cloud_relay.py:140-178, 233-239`）。
- 另一个易混的相机：`src/cs625_simulation/worlds/rgbd_fixture.sdf:46-58` 有一个 `320×240, clip 0.1–15 m, 10 Hz` 的 `rgbd_camera`，那是 `sim_active_localization.launch.py` 用的"接口占位世界"，**不是**机器人眼在手相机。若误用该世界，得到的是 320×240 的低分辨率点云。

### 2. 研究 NBV 链路的入口与启动方式

- 可执行文件（各包 `setup.py` console_scripts）：
  - `cs625_sensor_adapter`: `point_cloud_relay` / `rgbd_sensor_adapter`
  - `cs625_target_perception`: `target_pose_relay`
  - `cs625_view_generation`: `candidate_generator`
  - `cs625_motion_adapter`: `reachability_filter`, `sim_view_executor`
  - `cs625_view_evaluation`: `baseline_selector`, `sim_episode_coordinator`
- launch 组合（`src/cs625_bringup/launch/`）：
  - P3 `sim_view_planning.launch.py` → `sim_base` + `candidate_generator` + `reachability_filter`（纯规划，永不下发轨迹；`execute` 参数被忽略）。默认 world 是 `minimal_occlusion.sdf`，但接受 `world:=`。
  - P4 单次 `sim_baseline_strategy.launch.py` → `baseline_selector`。
  - P4 闭环 `sim_p4_loop.launch.py` → `sim_episode_coordinator` + `sim_view_executor`（`execute_sim_motion` 门控，默认 false）。
  - P5 `sim_p5_joint_score.launch.py` → `baseline_selector`（`strategy=proposed_joint_score`）。
  - `sim_active_localization.launch.py` → 框架占位，`strategy=disabled`，日志明说"no target-perception/NBV algorithm is started"。
- 消费的点云话题：只有 `sim_view_executor` 订阅 `/sensors/camera/points`（`p4_sim_loop.yaml`、`sim_view_executor.py:60,110`），**且只用来判断"是否来了比运动时间戳更新的帧"**（`sim_view_executor.py:235-240`，`stamp > motion_stamp` → `SENSOR_SETTLED`）。`candidate_generator` 只吃 `/perception/target_pose`；`reachability_filter` 不吃点云。
- **"期望的点数下限"在 NBV 链路里不存在**：链路没有 12000 这个判据。12000 只出现在环境模型门 `scripts/model_environment.py:80`（`"min_points": 12000`）与 `config/tasks/common.yaml:168` / `config/tasks/world_sim.yaml:57`，属于另一个组件（离线建环境模型），不是 NBV 循环的输入条件。

### 3. 指标在哪里产生（哪些字段是"NBV 指标"）

- `cs625_target_perception/target_pose_relay.py`：**只转发 PoseStamped，不产生任何指标**；`/perception/localization_quality` 消息文件根本不存在（`src/cs625_ap_interfaces/msg/` 只有 ActiveLocalizationState/SensorStatus/ViewCandidate/ViewCandidateArray/ViewSelection），全仓 `src/` 无任何 producer。
- `cs625_view_generation/candidate_generator.py:185`：`candidate.coverage_proxy = math.sin(elevation)` —— **几何代理**，同一仰角所有候选相同，与"实测覆盖率/信息增益"无关。
- `cs625_view_evaluation/joint_score.py:42-63`：`localization_gain_proxy`(=`coverage_proxy`)、`joint_margin`、`motion_cost_penalty`、`planning_time_penalty`、`proposed_joint_score`。文件头明确写"localization term is a configured proxy until a validated target-localizer publishes measured information gain"。
- `cs625_view_evaluation/baseline_selector.py:118-151`（episode JSON）：`candidate_count`、`reachable_count`、`reachable_candidate_ids`、`selected_view`、`coverage_proxy`、`candidate_score_terms`、`candidate_snapshot`(joint_margin/motion_cost/planning_time_sec)、`termination_reason`、`execution=planning_only`。
- `cs625_view_evaluation/sim_episode_coordinator.py:184-212`：`source_candidate_count`、`reachable_count`、`view_records`、`termination_reason`、`episode_wall_time_sec`、`candidate_collision_rejection_count/rate`、`replan_after_execution_failure_count`。
- `cs625_motion_adapter/sim_view_executor.py:25-48`：每视角 `motion_cost`、`planning_time_sec`、`view_wall_time_sec`、ik/plan/trajectory/`sensor_settle_wait_time_sec`。
- `cs625_experiment_tools/p4_matrix_summary.py:13-49`：`reachability_rate`、`attempt_count`、`successful_observation_count/rate`、各阶段耗时合计、`episode_wall_time_sec`、`replan...`、`termination_reason`。
- `scripts/experiment_recorder.py`：20 Hz `timeseries.csv`（`joint_pos/vel/effort_1..6`、`tcp_x..qw`、`fx..tz`、`phase`，`:44-45,126-129`）——**没有任何定位误差列**。
- 对照任务问的"NBV 指标"：
  - 定位误差：**没有产生**（可用仿真真值 `cs625_task_orchestrator/gazebo_pose.py` 的 `gz model --pose` 作对照自己算，但目前没算）。
  - 覆盖率：只有 `coverage_proxy = sin(仰角)`（几何代理）。
  - 可达候选数：`reachable_count` / `reachability_rate`（真实 MoveIt IK/碰撞/规划过滤，`reachability_filter.py:271-342`）。
  - 迭代数：`cycle_index` / `max_views`(默认 3) / `len(view_records)` / `termination_reason`。
  - 收敛时间：`episode_wall_time_sec` / 各视角 wall time。

## 点数不足的根因（逐参数）

> **先纠正前提**：`95 / 257 / 261 / 391` 不是点云点数。
> 证据：`runtime/phase_log_load.json:5,20,40,60,75` 的 detail 串是
> `"observe workpiece_coarse v=0.02 points=95 dur=9.4s"` 等；该串由
> `scripts/run_pick_and_place.py:3560` 生成：`detail_text = f"observe {waypoint} v={profile.velocity} {detail(goal, points)}"`，
> 其中 `points = node.plan_joint(...)`（`:3560`），`plan_joint` 返回**关节轨迹路点 `list[dict]`**（`:1147-1148`），
> `detail()`（`:3225-3231`）返回 `f"points={len(points)} dur=..."`。即 `points=95` 表示"这段 9.4 s 的观测运动被离散成 95 个关节路点"。
> 同一日志里还有 `v=0.08 ts=1.0 points=44 dur=4.2s`、`...points=380 dur=37.9s`，量级完全符合轨迹路点，不符合任何"相机点云"。
> 结论：**没有证据表明仿真点云只有几十~几百点**。真正的点云门 `valid_points` 由 `model_environment.py` 统计，最近一次真机模型 `runtime/environment/20261218_041018/model.json` 为 `valid_points=14938, raw_points=140227, frames_used=3, pixel_stride=4, cloud_voxel_m=0.01` —— **已通过 12000**。

逐参数对照（针对"若在仿真里重新建环境模型，哪些参数决定 valid_points"）：

| 参数 | 当前值 | 是否导致点数少 | 依据 |
|---|---|---|---|
| 相机分辨率 | 1280×960 | **否**，很高 | `cs625_camera_extension.xacro:11`；`sim_base.launch.py:425-428` |
| 深度量程（相机 clip） | near 0.2 / far 3.0 m | **否**，场景在 0.5–1.5 m 内 | `cs625_camera_extension.xacro:16` |
| 深度有效窗（建模脚本） | `DEPTH_MIN_M=0.15` / `DEPTH_MAX_M=2.0` | **否** | `model_environment.py:123-124` |
| 像素步长 stride | `DEFAULT_STRIDE=4`（→320×240/帧） | **是**：先砍到 1/16 像素 | `model_environment.py:125` |
| 点云体素 | `DEFAULT_CLOUD_VOXEL=0.01` m + `remove_statistical_outlier(20,2.0)` | **是**：140227→14938 的主因；`valid_points≈可见表面积/0.01²`，本场景 ~1.2–1.5 m² ⇒ 约 1.2–1.5 万，正好卡在 12000 上方 | `model_environment.py:126,383-398` |
| 单帧下限 | `MIN_FRAME_POINTS=1000`（少于则丢帧） | 只是过滤，不制造稀疏 | `model_environment.py:132,366-367` |
| 融合帧数 | 模型用了 3 帧 | 帧越多点越多 | `model.json: frames_used=3` |

**因此"点数不足的根因"不是分辨率、也不是 depth 截断，而是建模脚本的 stride=4 + 0.01 m 体素 + 统计去噪把 14 万原始点压到 1.5 万**；且本场景可见表面积恰好让 0.01 m 体素的结果贴近 12000 门槛。把点数做大的正确旋钮是 **`--cloud-voxel`（0.01→0.005，约 4×）与 `--stride`（4→2，采更满）**，不是提高分辨率或放宽 clip。

## 最小改动清单

> 先给结论：若目标是"跑 NBV 闭环"，改动是**接线/门控**，不是点数；若目标是"信息增益驱动的真 NBV"，需要**新增定位质量估计器**（研究级，不是一个参数）。下表同时列出"提点数"的旋钮。

| 文件:行 | 现值 | 建议值 | 依据 | 风险 |
|---|---|---|---|---|
| `config/tasks/world_sim.yaml:25` | `sim_skip_observe: true` | 评估观测/建模型时用 `false`（或直接走 NBV 自己的 launch 不经六模式） | 六模式仿真把 `observe:*` 全删（`run_task.py:281-287`）、检查全 `skipped in sim`（`run_pick_and_place.py:3598-3602`） | 打开后每次观测在 RTR 0.407 下 wall time 85–161 s/相，总时长约 +5 分钟 |
| `p4_sim_loop.launch.py` / `p4_sim_loop.yaml` | `execute_sim_motion:=false`（`require_confirmation:=true`） | `execute_sim_motion:=true require_confirmation:=false` | `sim_view_executor.py:72-74` 要求 `profile==sim && execute && !require_confirmation` 才动 | 会在 Gazebo 真执行关节轨迹；先在 headless + 隔离 ROS_DOMAIN_ID 下验证 |
| `sim_view_planning.launch.py` 的 `world` | 默认 `minimal_occlusion.sdf` | `world:=.../cs625_real_cell.sdf` | 研究链路默认跑合成世界，不是真机对齐世界 | 真机世界无合成遮挡物，可达性分布会变 |
| `/perception/target_pose` 来源 | 无 | 由 Gazebo 真值发布（`gazebo_pose.py` 读 `gz model -m shielding_module --pose`） | launch 注释要求"publish a stamped /perception/target_pose ... or start the separately verified target-pose source" | 真值喂给 NBV 会弱化"感知"论证，只能作流程验证 |
| `scripts/model_environment.py:126` `DEFAULT_CLOUD_VOXEL` | `0.01` | 若实测 sim `valid_points<12000`，改 `0.005`（约 4×） | `valid_points≈表面积/leaf²` | 仅离线建模型，**不增加渲染负载、不拖 RTR**；但碰撞体素变多、耗时上升 |
| `scripts/model_environment.py:125` `DEFAULT_STRIDE` | `4` | 可选 `2`（采更满） | 同上 | 离线；耗时约 4× 像素处理 |
| 相机 `update_rate` / 分辨率 | 1.0 Hz / 1280×960 | **不建议动** | 已对齐真机实测（真机 depth 约 0.79 fps）；提高会降 RTR | 提高会显著增加 CPU 渲染负载，加剧 RTR<1 与 GUI 卡顿 |
| （新增）`cs625_ap_interfaces/msg/LocalizationQuality.msg` + producer | 不存在 | 研究级新增，需所有者批准 | 真 NBV 需要实测信息增益/协方差；AGENTS 明令不擅自加新包/新抽象 | 属新功能，不是参数改动，须先与所有者确认口径 |

**明确回答"把点数做到 ≥12000 要动哪几个参数、是否与 RTR 冲突、会不会拖死 GUI"：**
- 现有设置（1280×960、clip 3.0）本身点数就够，真机模型实测 14938；仿真相机同规格，**大概率也已 ≥12000，但必须实测确认**。
- 若要更稳：动 `model_environment.py` 的 `--cloud-voxel`(0.01→0.005) 和/或 `--stride`(4→2)。这两个是**离线建模参数，不参与 Gazebo 实时渲染，因此与 RTR 0.407 不冲突、不会拖 GUI**。
- 相反，**提高相机分辨率/更新率才会与 CPU 渲染冲突**（每帧像素、渲染次数↑⇒RTR 更低、GUI 更卡），所以不要为此动相机。

## 分阶段验证方案

> 以下命令**只写不执行**。为不抢占正在验收的 lead 会话，全部用独立 `ROS_DOMAIN_ID=42`。每步都标注"正常应看到什么 / 关键字段 / 失败含义"。

**第 1 步：单帧点云可用性（点数 ≥12000）**
```bash
source scripts/source_dev_env.sh --full
ROS_DOMAIN_ID=42 ros2 launch cs625_bringup sim_cell.launch.py scope:=load mode:=safe headless:=true launch_rviz:=false
# 另开一个 shell（同样 source + ROS_DOMAIN_ID=42）
ROS_DOMAIN_ID=42 ros2 topic hz /sensors/camera/points          # 期望 ≈1 Hz
ROS_DOMAIN_ID=42 ros2 topic echo /sensors/camera/points --once --field width   # 期望 1280
ROS_DOMAIN_ID=42 ros2 topic echo /sensors/camera/points --once --field height  # 期望 960
# 用 3 帧采集跑一次建模（采集目录按 scripts 现有 capture 流程），然后：
ROS_DOMAIN_ID=42 python3 scripts/model_environment.py --out runtime/environment_sim --verify-only
```
- 判据：`/sensors/camera/points` ≈1 Hz；单帧组织化 1280×960；`model.json` 的 `valid_points ≥ 12000`；槽位偏差 ≤1.0 mm / 0.5°，工件 ≤3.0 mm / 1.0°（均来自 `common.yaml:157-168` / `model_environment.py:74-80`）。
- 失败含义：`valid_points<12000` ⇒ 按上表调 `--cloud-voxel/--stride`；话题无数据 ⇒ 检查 gz 桥接/相机是否 spawn。

**第 2 步：候选生成 + 可达过滤（≥24 生成、可达 ≥6）**
```bash
ROS_DOMAIN_ID=42 ros2 launch cs625_bringup sim_view_planning.launch.py \
  launch_sim:=true headless:=true execute:=false \
  world:=$(ros2 pkg prefix cs625_simulation)/share/cs625_simulation/worlds/cs625_real_cell.sdf
# 另开：发布一个带时间戳的 target_pose（用 Gazebo 真值，base_link）
ROS_DOMAIN_ID=42 ros2 topic pub --once /perception/target_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: base_link, stamp: {sec: 1}}, pose: {position: {x: 0.65, y: 0.63, z: 0.12}, orientation: {w: 1.0}}}"
ROS_DOMAIN_ID=42 ros2 topic echo /view_planner/raw_candidates --once
ROS_DOMAIN_ID=42 ros2 topic echo /view_planner/reachable_candidates --once
```
- 判据：`raw_candidates.source_candidate_count = 24`（`candidate_count` 合法区间 20–50，`candidate_generator.py:116-117`）；`reachable_candidates` 中 `source_candidate_count≥24` 且 `reachable_count ≥ 6`（≥25%，**具体值须实测**）；`/motion/status` 里 `failure_counts` 记录各拒绝码。
- 失败含义：`reachable_count=0` ⇒ workspace/IK/碰撞全拒，先调 `view_radius_m`(现 0.70) 或换目标位姿。

**第 3 步：一次 NBV 迭代收敛 + 指标落盘**
```bash
ROS_DOMAIN_ID=42 ros2 launch cs625_bringup sim_p4_loop.launch.py \
  execute_sim_motion:=true require_confirmation:=false \
  strategy:=coverage_nbv scene_id:=cs625_real_cell \
  episode_log_directory:=/tmp/cs625_nbv_sim
# 建议同时开实验记录器，把 timeseries 也落盘（20 Hz）
ROS_DOMAIN_ID=42 python3 scripts/experiment_recorder.py start --world sim ...
```
- 判据：`/tmp/cs625_nbv_sim/<scene>_coverage_nbv_seed17_p4_loop.json` 生成，含 `reachable_count ≥ 6`、`view_records` 非空且 ≥1 条 `success:true`、`termination_reason` 属于 `MAX_VIEWS_REACHED` 等枚举、`episode_wall_time_sec` 有值；若开记录器，`timeseries.csv` 行数 >0 且 `phase` 列随视角更新。
- 失败含义：`EXECUTION_GATE_CLOSED` ⇒ 门控没开；`SENSOR_SETTLE_TIMEOUT` ⇒ 运动后 15 s 内没有更新帧（`sim_view_executor.py:179-182`）。
- 之后可用 `cs625_experiment_tools/paired_experiment.py` 对 `fixed_view / random_reachable / proposed_joint_score` 做同候选集配对比较（`paired_experiment.py:95-160`）。

## 我不确定的地方

1. **仿真点云的真实 `valid_points` 未实测**：只知道真机同规格相机模型是 14938；仿真深度是干净的，理论上更高，但**没有一帧仿真 `model.json` 可查**。第 1 步必须先测。
2. **真机对齐世界里 24 个候选能有多少可达**（`reachable_count`）完全取决于几何与 0.70 m 半径，未实测；第 2 步给出的是"≥6"的保守门槛，真实值待测。
3. **P4 真执行在 RTR 0.407 下的单视角 wall time** 只有间接证据（观测相 85–161 s），闭环 3 视角总时长未端到端验证。
4. **`sim_skip_observe` 是否真的生效**：`runtime/phase_log_load.json`（今日 15:37）里仍含 observe 相，说明那次不是经 `run_task.py --world sim` 过滤的入口（可能直接跑 `run_pick_and_place.py`）。lead 实际用的是哪条入口需确认。
5. **"真正的 NBV"的口径**：现有 `coverage_nbv` 只是 `max(coverage_proxy)=max(sin 仰角)`，不是信息增益；论文若要主张"真 NBV"，必须补定位不确定度估计，否则只能称"几何代理启发式"。是否新增 `/perception/localization_quality` 及其判据，需要所有者先定口径（AGENTS 禁止擅自加新包/新抽象）。
6. **相机 `update_rate` 与 RTR 的定量关系**未测（0.407 是在什么分辨率/是否 GUI 下测得的口径，需与 lead 对齐）。本报告只给方向（提分辨率/帧率会降 RTR），不给未测数字。
