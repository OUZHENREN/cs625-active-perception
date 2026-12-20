# 仿真复现真机运动 + NBV 仿真器选择（交接补充，2026-12-19）

> 给"反重力端"的可执行 brief：在**前期工作基础**上，讲清 ①仿真器怎么选、②真机抓取/插入的完整运动过程、
> ③当前仿真夹爪到底到哪一步、④该验证什么。参考现有：`docs/worklogs/2026-12/2026-12-19_HANDOFF_SIM_FORCE_CONTROL_AND_NBV.md`、
> `docs/plans/2026-12_PLAN_FORCE_CONTROL_INSERTION.md`、`docs/plans/2026-12-19_PLAN_SIM_NBV_FULL_ALGORITHM.md`、
> `docs/plans/2026-12-18_SPEC_GAZEBO_FT_SENSOR.md`。

## 0. 一句话现状
真机运动链（抓取→插入→撑紧→插槽）**代码完整实现**，机械臂运动 **plan-only 已验证**；手指在 Gazebo **能撑到 292 mm**；
但 **"外撑撑住扶手内跨 + 重力承托 9.85 kg 并抬升不脱座"在 Gazebo 尚未成功跑成过一次**（见 HANDOFF worklog）。这就是"仿真复现真机难"的症结。

## 1. 仿真器选择（关键回答）
- **NBV（视角/可达性/信息增益）→ 继续 Gazebo（或干脆纯 MoveIt 运动学离线）**。
  理由：NBV 只需要 ①几何/相机感知模型 ②IK/可达性/碰撞 ③TF；**不需要高保真接触**。Gazebo 已 1:1 真机场景 + MoveIt + `reachability_filter`（用 MoveIt IK 做硬约束）。
  **真机"解出来关节位姿很奇怪/危险"是可達性/IK/腕限/碰撞/解连续性 问题，不是仿真器问题**——换 MuJoCo 不解决。解决办法是更强的可达性约束（关节限位、腕部 ±120°/±150°、碰撞、解必须连续、站位表交叉核对），这些真机主线已有（`reachability_filter.py` + `common.yaml:workpiece_views`）。
- **外撑撑住(扶手内跨)+重力承托(form closure) + 1–2 mm 间隙 371 mm 插入（接触丰富）→ MuJoCo 更合适**（接触/摩擦模型远优于 Gazebo 的 ODE/bullet）。
  这正是 Gazebo 难复现真机抓取/力控的根因。
- **推荐分而治之**：NBV/位姿规划用 Gazebo（已集成、成本低）；**承托/接触力用 MuJoCo**（mujoco_ros2_control 或 mujoco+ros2_control 桥）。若不想双栈，则接受"Gazebo 只验几何/运动、不验承托/接触真值"。

## 2. 真机抓取→插入 完整运动过程（load 13 相，反重力照此搭）
坐标系：base_link/world；位姿权威 `config/tasks/common.yaml`。夹爪=外撑式（见 §4）。

| # | 相 | 类型 | 动作 | 关键位姿/夹爪 |
|---|---|---|---|---|
|1|`pre_grasp`|joint|移到抓取点正上方|`pre_grasp`|
|2|`gripper_init`|special|夹爪初始化/回零|—|
|3|`grasp`|joint|下到抓取位（贴工件）|`grasp`（= `grasp_in_workpiece_frame` 由实测工件位姿推导）|
|4|`grip`|special|**外撑撑满扶手内跨** + 重力承托(form closure)；双指 240→292 mm|行程 26 mm/侧|
|5|`lift`|cartesian|持件抬升 ~155 mm|`lift_total_mm`|
|6|`transit`|joint|转到 transit 位|`transit`|
|7|`staging`|joint|到 staging 位|`staging`|
|8|`pre_insert`|cartesian|到插槽正前|`pre_insert [1.0466,-0.0432,0.7423]`|
|9|`insert`|cartesian（tight 0.005 m/s）|插入到插槽内目标|`insert_tcp [1.1574,-0.0479,0.3076]`|
|10|`straighten`|cartesian（tight）|转正（绕插槽枢轴）|—|
|11|`release`|special|松开（外撑收回，需 `--allow-release`）|—|
|12|`withdraw`|cartesian|退让离件|—|
|13|`baseline`|joint|回 baseline|`baseline`|

## 3. 取出（unload）D 系列（place 已改为"放回上次记录工件桌抓取位"）
`d1_staging → d2_init_before_slot → d2a_pre_insert → d2b_entrance_tilted → d2c_straighten`（接近插槽）
`→ d3a_gripper_init → d3b_grip（外撑撑住）→ d3c_pull_test → d3d_pull_check（试拔）→ d3e_return`
`→ d4_tilt_for_removal → d5_extract×N（分段拔出）→ d6a_lift`
`→ d6b_transit → d7_place_target（**推导**：上次记录工件桌抓取位）→ d7a_place_pre_grasp → d7b_place_grasp`
`→ d8_release → d8b_init_before_retreat → d9a_withdraw → d9b_lift → d9c_baseline`

## 4. 夹爪（外撑式）关键几何
- 两支撑臂（58×34×146 mm，位于 y=±103 mm）：闭合 **240 mm** → 撑住/指令 **292 mm**（每侧 **26 mm**，0–30 mm 行程），
  双支撑臂**外撑撑满工件扶手内跨间隙**；工件**靠重力坐在支撑臂上→形状/位置闭合(form closure)**，摩擦仅抗滑/抗转余量；工件 **9.85 kg**（2026-12-05 定案，旧 6.8–7.0 已作废）。**不是内夹。**
- 仿真模型：两 prismatic 关节 + 位置控制；`config/tasks/world_sim.yaml: sim_gripper_stroke_m: 0.0260`；
  用 **gz 原生 JointPositionController** 驱动（`CS625_SIM_FINGER_GZ_DRIVE=1`，commit `05dec14` 实测双指各 +26.00 mm → 跨距 292.0 mm）。
- 已知坑：早期 `gz_ros2_control` 对两 prismatic 指关节"只 claim 不写入"→ 需上述 workaround；支撑臂 mesh 旧导出系与新链路待核（见 `sim_robot_description.py` 注释）。

## 5. 反重力端要做什么（按第 1 节选仿真器）
1. **先证明"外撑撑住 → 抬升 50 mm 不脱座"**（Gazebo 尚未成功；建议用 MuJoCo 试，Gazebo 侧核对承托/接触参数）。
2. 再证明**插入闭环**（1–2 mm 间隙、371 mm 深度、轴向让位不横向滑移）。
3. 指标口径与真机一致：撑住不脱、插入力不超限、成功率。
4. 若只能在 Gazebo：明确"几何/运动可验、承托/接触真值不可信"，只做几何验证。

## 6. NBV 仿真里怎么做（在前期基础上）
- 前期已实现：`LocalizationQuality.msg`、`localization_quality_estimator.py`（发 `/perception/localization_quality`）、`nbv_algorithm.py`、`sim_episode_coordinator` 改动（详见 `2026-12-19_PLAN_SIM_NBV_FULL_ALGORITHM.md`）。
- 要补：估计器**接入 launch**、`/scene/fused_cloud` producer、跑通 P4/P5、指标落盘。
- **安全重点**：真机 NBV 危险来自"解出的关节位姿怪/不可达"——在仿真里要把 `reachability_filter` 的硬约束（关节限位、腕 ±120°/±150°、碰撞、解连续）作为**必须通过**的过滤，任何违反直接判该视角不可用；这才是"仿真帮真机避坑"的关键，而不是靠换物理引擎。

## 7. 为什么"仿真复现真机难"（诊断）
- 真机成功靠的是**外撑撑住(扶手内跨)+重力承托 + 1–2 mm 级间隙 + 371 mm 长插入 + 9.85 kg**；这些是**接触/承托主导**，Gazebo 的刚体接触模型不准 → 撑不住/脱座/插入力失真。
- 结论：**接触类用 MuJoCo 更靠谱**；几何/运动/视觉类 Gazebo 已足够。

## 8. 定稿补充：决策门 / 验收判据 / 技术选型与阈值（2026-12-20 定稿）

### 8.1 决策门（先小后大，禁止一上来整臂移植）
- **Gate-0（先做、必须过）**：MuJoCo 最小场景 spike——只放"外撑夹爪 + 工件(9.85 kg) + 重力"，
  证明 **外撑撑住扶手内跨 → 抬升 50 mm 不脱座/不打滑/不转 >0.5°**。过不了就回查接触参数/几何，别扩整臂。
- **Gate-1**：把 spike 扩到"整臂 + 桌 + 插槽"，验证 1–2 mm 间隙、371 mm 插入。
- **Gate-2（NBV 侧）**：先证明 estimator 出 `/perception/localization_quality` + P4/P5 闭环 + reachability 硬约束 0 违规，再接协调器。
- **引擎决策**：NBV/位姿/视觉 → Gazebo；夹取/接触承托 → MuJoCo。**若反重力无 MuJoCo 能力，则明确"Gazebo 只验几何、不承诺复现抓取"**，不要假装成功。

### 8.2 验收判据（可量化，逐条打勾）
**抓取/承托（MuJoCo spike）**
- 抬升 50 mm 全程，工件相对夹爪**位移 < 1 mm、转动 < 0.5°**（不脱座、不滑移）；
- 抬升时 Σ|关节 effort| 不触发带件保护（< 45 N·m 档）；
- 外撑跨距到 **292 mm**（每侧 26 mm，行程 0–30 mm/侧），过程中不把工件推开。

**插入**
- 1–2 mm 单边间隙、**371 mm 深度**，连续 ≥10 次插入并记录成功率；**轴向力超限保护触发 0 次**；
- 插入段 tight **0.005 m/s**、contact 分段 ≤25°/段。

**NBV**
- `/perception/localization_quality` 运行时有输出（~2 Hz，含 3×3 协方差）；
- P4/P5 循环跑通、指标落盘；**reachability 硬约束违规 = 0**（任何不可达/超限视角直接判不可用）〔仿真用放宽后限值；上真机前用真机限值复筛〕；
- `python3 -m pytest test/ -q` 全绿、`python3 scripts/check_docs.py` PASS。

### 8.3 技术选型与阈值（权威值，禁止自行放宽）
- **MuJoCo 桥**：候选 `mujoco_ros2_control` / `mujoco_ros2` / 自建 gz-like 桥；**须确认与 ROS 2 Jazzy + ros2_control 版本兼容**（选型由反重力落实并回报，不在此硬编具体版本）。
- **可达性硬约束阈值（NBV 过滤必须用）**：
  - 关节绝对限位：shoulder_pan ±110°、shoulder_lift **−135°/+15°**、elbow **−160°/−45°**、wrist_1/2/3 ±160°；
  - 腕绝对 ±150°(J4/J5/J6)；**单次计划相对变化 ≤45°**；**J4 建议 ±120°**；|wrist_3| ≤170°；J2 不得过低（防翻腕构型）；
  - 单关节速度：默认 ≤**0.10 rad/s**，安全换位白名单最多 **0.20 rad/s（硬顶）**，接近类 ≤**0.02 rad/s**；
  - 单段任一关节行程 >**25°（0.44 rad）** 必须分段；
  - `goal_joint_tolerance = 0.002`；
  - 解必须**连续**（相对上一解无翻转/大跳变）、必过碰撞检查、必过"当前状态非接触"。
- **⚠ MuJoCo 仿真：完全放开这些限制（所有者 2026-12-20）**：仿真里不再套工程限值——
  - **关节限位完全放开**（不再用 1.3× 或上述工程值；仅受模型/URDF 物理极限与碰撞约束）；
  - 关节速度 **不限**；
  - 腕相对变化 **≤45° 限制取消**；
  - **单次计划的单关节行程 25°/0.44 rad 分段限制取消**；
  - **但硬性要求：完全连续、流畅**——IK 解必须连续（无翻转、无大跳变），轨迹平滑无突跳；**碰撞检查必过、可达性可行必过**（"能不能做到"的底线不放）。
- **真机：现阶段仍用原严格限值；后续由所有者逐步放开**（每步放宽需另行确认后生效）。仿真搜索/训练出的解上真机前，仍必须按"当时的真机限值"复筛。
- **权威源**：`config/tasks/common.yaml`（位姿/阈值）、`docs/reference/safety_zones_and_gates.md`（限位/速度四档）、`scripts/execute_assembly_chunks.py`（常量）。

### 8.4 交付物
代码 + 验证脚本（`--dry-run`/`--plan-only`/离线单测）+ 一张填好的 8.2 验收勾选表 + 简短回报（改了哪些文件、命令、数字、不确定项）。本机按 `pytest + check_docs + 复跑` 验收。
