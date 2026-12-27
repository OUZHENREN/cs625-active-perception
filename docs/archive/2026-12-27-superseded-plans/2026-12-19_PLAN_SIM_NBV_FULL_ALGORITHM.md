# 仿真里实现"真正的全量 NBV"（2026-12-19，实现方案）

> 本文档是 `docs/plans/2026-12-19_PLAN_SIM_NBV_FEASIBILITY.md` 的落地实现说明。
> 本轮只解决一个问题：把"候选点打分挑选（`coverage_proxy=sin(仰角)`）"替换为
> **信息增益/不确定度驱动、全量视角空间搜索**的真 NBV，并把指标落盘。
> 本文件由实现代理编写；未启动/重启/kill 任何 Gazebo 或 launch，未执行任何运行期命令。

## 1. 问题与范围

- 现状缺陷：唯一收益项是 `coverage_proxy = sin(仰角)`（`candidate_generator.py` 早期版本
  第 185 行附近），本质仍是"固定候选表上的打分挑选"；`/perception/localization_quality`
  全仓无消息、无 producer；实验记录无定位误差字段。
- 本轮交付：算法（真 NBV）、指标（可落盘）、离线单测、本方案文档。
- **不做**：不改 `scripts/*`、`config/tasks/*`、`src/cs625_bringup/launch/*`、`docs/TODO.md`、
  `docs/worklogs/*`、`AGENTS.md`、`docs/agent_memory.md`；不新增 ROS 2 package；不 git commit。

## 2. 算法定义与公式

### 2.1 不确定度来源（自建，因为原消息不存在）

新增消息 `src/cs625_ap_interfaces/msg/LocalizationQuality.msg`（最小必要：目标位置 + 3x3 协方差 +
派生标量）。producer 为 `src/cs625_view_evaluation/cs625_view_evaluation/localization_quality_estimator.py`。

数据流（输入 → Node → Topic → 输出）：

```text
/perception/target_pose (PoseStamped)
TF: base_link <- camera_depth_optical_frame
    -> cs625_localization_quality_estimator (Node)
    -> /perception/localization_quality (LocalizationQuality)
    -> cs625_sim_episode_coordinator (NBV 先验信念 Sigma_prior)
```

不确定度估计（诚实标注来源，`source` 字段）：

```text
源 A（默认）depth_sensor_model：
  单帧深度相机在距离 r 处：横向 sigma_lat = (r/f)*sigma_pixel，深度 sigma_rng = sigma_depth
  Sigma = sigma_lat^2 * P_perp(d) + sigma_rng^2 * P_par(d)
源 B empirical_pose_spread：TF 不可用时，用最近 N 帧目标位姿的逐轴方差
源 C default_isotropic：以上都不可用时用配置的默认 sigma（不是"零不确定度"）
```

它不声称"已验证局部器"；`source` 与 `sample_count` 记录来源。这样 NBV 有一个真实、可减少的
先验协方差，而不是把"完美已知"当 0 不确定度。

### 2.2 信息增益目标函数（A-最优 / 协方差迹下降）

对视角相机位姿 `c`、目标估计 `t`、单位视向 `d=(t-c)/‖t-c‖`、距离 `r`：

```text
单帧测量信息矩阵: J(c) = (1/sigma_lat^2) * (I - d d^T) + (1/sigma_rng^2) * (d d^T)
后验协方差:        Sigma_post = ( Sigma_prior^{-1} + J(c) )^{-1}
期望信息增益:      gain(c) = trace(Sigma_prior) - trace(Sigma_post)   (>= 0)
```

实现于 `nbv_algorithm.py`：`measurement_information` / `posterior_covariance` /
`expected_information_gain`。要点：
- 沿视向方差大（`sigma_depth≈3 mm`）、横向方差小 ⇒ 单帧沿射线退化；
- 与已知射线**近似正交**的第二视角把射线方向的弱轴补上，gain 最大；
- 距离越远 `sigma_lat` 越大、gain 越小。这两条单调性由单测钉住。

可选扩展（同公式换权重）：D-最优 `0.5*log det(I + Sigma J)`；本实现采用迹（A-最优），
因为"定位误差用 mm 度量、与协方差迹直接对应"，汇报口径一致。

### 2.3 全量视角空间搜索（不是小候选表）

- 采样：`sample_full_view_space(target, ViewSpaceConfig)` 在目标周围
  `azimuth_steps × elevation_steps × radii` 的球面格点上**稠密采样**（默认 12×5×3=180），
  相机朝向始终 look-at 目标。这是对连续可达工作空间的离散化，不是手工候选表。
- 选择：`plan_full_nbv(...)` 递归贪心——每步对**全部剩余且可达**的视角计算 gain，取最大者，
  用其测量更新协方差，进入下一步。可达由注入的 `reachable` 谓词决定（生产用 MoveIt
  IK/碰撞，离线单测用几何谓词），因此算法本身不绑定任何候选 ID 方案。
- 生成侧配套：`candidate_generator.py` 增加 `sampling_mode: full_grid`，按同一网格生成
  `grid_*` 候选交给既有 `reachability_filter` 做 MoveIt 硬过滤；默认仍 `fibonacci`（保持
  原有 P3 契约与 `candidate_count 20–50` 门槛不变）。

伪代码：

```text
Sigma <- Sigma_prior;  plan <- []
loop:
  if |plan| >= max_iterations:            stop "MAX_ITERATIONS"
  if trace(Sigma) <= uncertainty_thr:     stop "UNCERTAINTY_BELOW_THRESHOLD"
  best <- argmax_{v in admissible & reachable} gain(Sigma, v)
  if best is None or gain(best) < min_gain: stop "GAIN_BELOW_THRESHOLD"/"NO_ADMISSIBLE_VIEW"
  plan.append(best); Sigma <- (Sigma^-1 + J(best))^-1
```

### 2.4 终止判据（三条显式 + 无解）

1. `gain < nbv_min_gain_m2`（默认 `1e-9 m²`）→ `GAIN_BELOW_THRESHOLD`；
2. `trace(Sigma) <= nbv_uncertainty_trace_threshold_m2`（默认 `1e-9 m²`）→ `UNCERTAINTY_BELOW_THRESHOLD`；
3. 迭代 `>= nbv_max_iterations`（默认 6）→ `MAX_ITERATIONS`；
4. 初始无可达/在量程内视角 → `NO_ADMISSIBLE_VIEW`。
所有阈值来自参数（`nbv_algorithm.TerminationConfig`），不散落魔法数字。

## 3. 数据流图（全链路）

```text
/sensors/camera/points ──(sensor_adapter, 仅透传)
/perception/target_pose ──┐
TF base_link<-camera ─────┤
                          v
        localization_quality_estimator  ──> /perception/localization_quality
                                                    │
target_pose ────────────────────────────────────────┤
                                                    v
candidate_generator(full_grid) -> /view_planner/raw_candidates
   -> reachability_filter(MoveIt IK/碰撞) -> /view_planner/reachable_candidates
   -> sim_episode_coordinator(strategy=nbv_full):
          取 Sigma_prior + target + 可达候选
          plan_full_nbv 全量贪心（每步 max gain）
          按计划顺序逐视角 /view_planner/selected_view
          -> sim_view_executor(可选 execute) -> /motion/execution_status
          收敛/预算用尽 -> episode JSON + nbv_metrics.csv + nbv_steps.csv
```

## 4. 最小改动清单

| 文件:位置 | 改什么 | 依据 | 风险 |
|---|---|---|---|
| `src/cs625_ap_interfaces/msg/LocalizationQuality.msg`（新增） | 目标位置 + `float64[9] position_covariance` + 派生标量 + `source` | 全仓缺该消息；真 NBV 需先验协方差 | 需 `colcon build` 重新生成消息 |
| `src/cs625_ap_interfaces/CMakeLists.txt` | rosidl 列表加 `msg/LocalizationQuality.msg` | 同上 | 低 |
| `src/cs625_view_evaluation/cs625_view_evaluation/nbv_algorithm.py`（新增） | 纯函数：测量信息矩阵、后验协方差、期望增益、全量采样、贪心 `plan_full_nbv`、终止判据、指标/CSV | 核心算法，ROS-free 便于离线单测 | 低（新模块，不改旧路径） |
| `src/cs625_view_evaluation/cs625_view_evaluation/localization_quality_estimator.py`（新增） | producer 节点：订阅目标位姿 + TF，发 `/perception/localization_quality` | 补 producer | 需 TF `base_link<-camera_depth_optical_frame` 存在；缺失时回落 empirical/default 并标注 source |
| `src/cs625_view_evaluation/cs625_view_evaluation/sim_episode_coordinator.py:216` | 新增 `nbv_full` 分支：`_prepare_nbv_plan`/`_select_next_nbv`/`_handle_nbv_execution`；`_finish` 落 `nbv_metrics.csv`/`nbv_steps.csv`；可选 `ground_truth_pose_json` 算定位误差 | 把算法接入既有闭环 | 只在 `strategy==nbv_full` 时生效，旧策略行为不变；需运行期验证 |
| `src/cs625_view_evaluation/cs625_view_evaluation/policy.py:17` | `SUPPORTED_STRATEGIES` 加 `nbv_full`；无状态 argmax 路径显式拒绝（交由 coordinator） | 让 launch 的 `strategy:=nbv_full` 合法 | 低 |
| `src/cs625_view_generation/cs625_view_generation/candidate_generator.py:107` | 新增 `sampling_mode=full_grid`（`grid_azimuth_steps/grid_elevation_steps/grid_radii_m`），生成稠密 `grid_*`；默认仍 fibonacci | 提供"全量视角空间"生成池 | 默认不变；`full_grid` 需在 profile 打开 |
| `src/cs625_view_evaluation/package.xml` | 增 `geometry_msgs/tf2_ros/tf2_geometry_msgs` exec_depend；`setup.py` 增 producer 入口 | producer 依赖 | 低 |
| `test/test_nbv_full_algorithm.py`（新增） | 增益单调、终止判据、全量搜索不依赖候选表、指标字段完整性 | 离线保障 | 低 |

运行时需要用到的配置（**由 lead 在 `src/cs625_bringup/config/view_planning_sim.yaml` 增加**，本轮未改配置）：

```yaml
    sampling_mode: full_grid
    grid_azimuth_steps: 12
    grid_elevation_steps: 5
    grid_radii_m: [0.55, 0.70, 0.85]
```

## 5. 指标与落盘字段

写入位置与函数：
- `sim_episode_coordinator._finish`：写 `nbv_metrics.csv`（每 episode 一行）与
  `nbv_steps.csv`（每个选中视角一行），并把同样内容嵌入 `<scene>_nbv_full_seed<seed>_p4_loop.json`
  的 `nbv_metrics` / `nbv_steps`。
- 行构造：`nbv_algorithm.episode_metrics_row` / `step_metrics_rows`；列名常量
  `NBV_EPISODE_COLUMNS` / `NBV_STEP_COLUMNS`。
- 定位误差来源：`ground_truth_pose_json` 指向外部由 `gz model --pose` 生成的
  `{position:{x,y,z}}` JSON（解析器见 `src/cs625_task_orchestrator/cs625_task_orchestrator/gazebo_pose.py`）；
  未提供时字段为 null、`localization_error_source=unavailable`（不写 0 冒充）。

`nbv_metrics.csv` 列：`scene_id, strategy, seed, reachable_candidate_count,
considered_candidate_count, iterations, convergence_time_sec, termination_reason,
initial_uncertainty_trace_m2, final_uncertainty_trace_m2, final_uncertainty_sigma_m,
localization_error_mm, localization_error_deg, localization_error_source`。

`nbv_steps.csv` 列：`scene_id, strategy, seed, iteration, candidate_id, camera_x,
camera_y, camera_z, expected_information_gain_m2, prior_uncertainty_trace_m2,
posterior_uncertainty_trace_m2, actual_trace_reduction_m2`。

说明：`expected_information_gain_m2` 是该步**规划时的期望增益**；`actual_trace_reduction_m2`
当前等于模型后验迹差（同一高斯模型下一致）。真机/仿真的"实际降低"应由执行后新的
`/perception/localization_quality` 重新计算并回填——本轮未接该闭环，已列入未验证。

## 6. 给 lead 的运行验证命令（**只写不执行**，全程独立 `ROS_DOMAIN_ID=42` 不抢 lead 会话）

> 每条命令都在仓库根目录、先 `source scripts/source_dev_env.sh --full`。

**第 1 步：重建接口与包，确认新消息可用**
```bash
source scripts/source_dev_env.sh --full
colcon build --packages-select cs625_ap_interfaces cs625_view_evaluation cs625_view_generation
source install/setup.bash
ros2 interface show cs625_ap_interfaces/msg/LocalizationQuality
```
- 验收：`colcon build` 三包 `Finished`；`ros2 interface show` 打印出 `position_covariance` 等字段。
- 失败含义：消息未生成 ⇒ 检查 `CMakeLists.txt` 是否含该 msg；`build` 报缺依赖 ⇒ 装 `tf2_ros`。

**第 2 步：全量候选 + 可达过滤 + 局部质量（期望 180 生成、可达≥6、sigma≈1–4 mm）**
```bash
# 先在 src/cs625_bringup/config/view_planning_sim.yaml 打开 sampling_mode: full_grid（见上）
source scripts/source_dev_env.sh --full
ROS_DOMAIN_ID=42 ros2 launch cs625_bringup sim_view_planning.launch.py \
  launch_sim:=true headless:=true execute:=false \
  world:=$(ros2 pkg prefix cs625_simulation)/share/cs625_simulation/worlds/cs625_real_cell.sdf
# 另开 shell（同样 source + ROS_DOMAIN_ID=42）
ROS_DOMAIN_ID=42 ros2 run cs625_view_evaluation localization_quality_estimator
ROS_DOMAIN_ID=42 ros2 topic pub --once /perception/target_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: base_link, stamp: {sec: 1}}, pose: {position: {x: 0.65, y: 0.63, z: 0.12}, orientation: {w: 1.0}}}"
ROS_DOMAIN_ID=42 ros2 topic echo /view_planner/raw_candidates --once        # source_candidate_count = 180
ROS_DOMAIN_ID=42 ros2 topic echo /view_planner/reachable_candidates --once  # reachable 条数
ROS_DOMAIN_ID=42 ros2 topic echo /perception/localization_quality --once    # uncertainty_sigma_m
```
- 验收：`raw_candidates.source_candidate_count == 180`（12×5×3）；`reachable_candidates` 条数 ≥6
  （保守门槛，真值待实测）；`localization_quality.uncertainty_sigma_m` 在 0.001–0.004 m、`source=depth_sensor_model`。
- 失败含义：`raw=24` ⇒ `sampling_mode` 没生效（仍是 fibonacci）；`reachable=0` ⇒ 调 `view_radius_m`
  或换目标位姿；无 quality ⇒ TF `base_link<-camera_depth_optical_frame` 缺失。

**第 3 步：跑一次 nbv_full 闭环并检查落盘（iterations ≤6，含增益与终止原因）**
```bash
source scripts/source_dev_env.sh --full
ROS_DOMAIN_ID=42 ros2 launch cs625_bringup sim_p4_loop.launch.py \
  execute_sim_motion:=true require_confirmation:=false \
  strategy:=nbv_full scene_id:=cs625_real_cell \
  episode_log_directory:=/tmp/cs625_nbv_full
# 目标位姿与 quality 同第 2 步另行发布；如需真值误差，先写 /tmp/cs625_gt.json：
#   gz model -m shielding_module --pose  (用 gazebo_pose 解析成 {"position":{x,y,z}})
#   然后给 coordinator 设 ground_truth_pose_json:=/tmp/cs625_gt.json
ls /tmp/cs625_nbv_full
cat /tmp/cs625_nbv_full/cs625_real_cell_nbv_full_seed17_nbv_metrics.csv
cat /tmp/cs625_nbv_full/cs625_real_cell_nbv_full_seed17_nbv_steps.csv
```
- 验收：`*_p4_loop.json` 存在且含 `nbv_metrics`/`nbv_steps`；`nbv_metrics.csv` 的 `iterations ≤6`、
  `termination_reason ∈ {MAX_ITERATIONS, GAIN_BELOW_THRESHOLD, UNCERTAINTY_BELOW_THRESHOLD}`、
  `final_uncertainty_trace_m2 < initial_uncertainty_trace_m2`；`nbv_steps.csv` 行数 == `iterations` 且
  每行 `expected_information_gain_m2 > 0`；若提供了 gt JSON，`localization_error_mm` 有值。
- 失败含义：`NBV_NO_TARGET_OR_VIEWS` ⇒ 没收到 target_pose/可达候选；`EXECUTION_GATE_CLOSED` ⇒ 门控未开；
  `SENSOR_SETTLE_TIMEOUT` ⇒ 运动后 15 s 无新帧。

离线单测（可随时跑，纯离线）：
```bash
source scripts/source_dev_env.sh --full
python3 -m pytest test/ -q
```
- 验收：全绿（基线 602 + 新增 16 = 618 passed）。

## 7. 未做 / 未验证清单

1. **未运行任何 ROS/Gazebo**：算法与指标代码未在真实闭环里跑过，第 2/3 步数字均为待实测门槛。
2. **"实际降低的不确定度"闭环未接**：`actual_trace_reduction_m2` 目前是模型值；执行后用新
   `/perception/localization_quality` 回填的闭环未实现。
3. **定位误差 mm/deg 的朝向精度未验证**：位置误差 `localization_error_mm` 已实现；朝向误差
   `localization_error_deg` 仅在 `ground_truth_pose_json` 同时提供 `orientation` 时按偏航差计算
   （`nbv_algorithm.yaw_deg_from_quaternion` + `localization_error_mm_deg`），无朝向时该列为 null；
   目标朝向估计本身的精度未在仿真里验证。
4. **`nbv_full` 的 MoveIt 可达性**沿用既有 `reachability_filter`，本轮未改；`full_grid` 下 180 候选中
   实际可达数与 IK 耗时未测。
5. **不确定度模型是工程近似**：深度相机高斯模型（f、sigma_depth、sigma_pixel）为配置值，
   未用实测标定；`pixel_sigma_px` 默认 0.5 属假设，需用仿真/真机重复观测校准（列入后续）。
6. **仿真点云 `valid_points` 未实测**（沿用可行性文档结论：真机同规格 14938，仿真相机同规格大概率
   ≥12000，仍需第 2 步实测确认）。
7. 未改任何 lead 活跃文件；pre-commit 的 docs/contract 检查本代理已本地跑通（`python3 test/contract_checks.py`
   为 PASS），但最终提交由 lead 统一执行。
