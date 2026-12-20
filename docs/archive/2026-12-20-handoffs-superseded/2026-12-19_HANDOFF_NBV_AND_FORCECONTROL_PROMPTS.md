# 外援交接提示词：仿真 NBV + 力控仿真（2026-12-19）

> 用途：本项目两件事在本机因环境/难度卡住，需交给"反重力端"执行。以下 A、B 两段是
> **可直接复制**的自包含提示词。执行方拿到仓库与仿真环境后按段执行；若执行方只能产码、
> 不能跑仿真，则按其"产码 + 验证脚本"模式交付，由本机跑验证。

---

## A. 仿真 NBV（主动定位）——把"打分挑选"换成真 NBV 并跑通 P4/P5

```text
【背景】你在一个 ROS 2 Jazzy + MoveIt 2 + Gazebo Harmonic 的 CS625 主从主动感知/精密装配机器人仓库中工作。
仓库根目录就是当前工作目录；每个命令前必须先 `source scripts/source_dev_env.sh --full`。
严格遵守仓库根 AGENTS.md：任何不确定先问、单一权威源（同一常量只一处权威）、生成文件禁手改、
安全红线不许放松、不新增 package/gate 除非明确要求。

【现状（已存在，部分未提交；务必先 git status 核对）】
- 已有：src/cs625_ap_interfaces/msg/LocalizationQuality.msg（??未提交）、
  src/cs625_view_evaluation/cs625_view_evaluation/localization_quality_estimator.py（发
  /perception/localization_quality）、nbv_algorithm.py、sim_episode_coordinator.py、policy.py 改动。
- 详细设计见：docs/plans/2026-12-19_PLAN_SIM_NBV_FULL_ALGORITHM.md 与
  docs/plans/2026-12-19_PLAN_SIM_NBV_FEASIBILITY.md（先读这两个文件）。
- 卡点：估计器**未接入任何 launch**（"运行时不生效"）；/scene/fused_cloud 仍**无 producer**；
  这些 NBV 文件多数未提交。

【要交付什么（验收标准）】
1. 把 localization_quality_estimator 接入仿真 launch（sim_p4_loop.launch.py 与 sim_view_planning.launch.py），
   使 `/perception/localization_quality` 在运行时真有数据；确认打分/协调器（sim_episode_coordinator）
   订阅并使用它（若没接，接线）。
2. `/scene/fused_cloud`：要么给出最小可用 producer，要么在文档明确"暂缺"并保证依赖它的模块降级不崩。
3. 跑通仿真 P4（baseline 选站）与 P5（joint_score 联合打分）闭环，指标落盘（定位误差/协方差/覆盖率等）。
4. 离线 `python3 -m pytest test/ -q` 全绿；`python3 scripts/check_docs.py` 通过。
5. 提交相关文件（含 LocalizationQuality.msg）到 main（本仓库策略：直接提交 main）。

【起仿真栈 + 验证命令（本机实测可用）】
  source scripts/source_dev_env.sh --full
  # 起干净 headless 仿真（含 gz + ros2_control + moveit）：
  ros2 launch cs625_bringup sim_cell.launch.py headless:=true launch_rviz:=false tool_gravity:=true spawn_gripper_controller:=false
  # 等 /joint_states 有 Publisher（约 10-15 s）后再跑对应 loop / run_task。
  # plan-only 验证（只规划不动）：
  python3 scripts/run_task.py --scope unload --mode efficient --world sim --plan-only

【边界】不改 scripts/run_task.py、scripts/run_pick_and_place.py、config/tasks/*、AGENTS.md、
docs/agent_memory.md；不新增 ROS 2 package；不手改生成物（cs625_real_cell.sdf / *.yaml 由生成器拥有）。

【回报格式】改了哪些文件；跑了哪些命令；关键数字（P4/P5 是否跑通、localization_quality 频率/数值）；
未解决与不确定项。
```

---

## B. 力控仿真（分段位置型导纳插入）——在 Gazebo 里把力控跑通

```text
【背景】同上仓库（CS625，ROS 2 Jazzy + MoveIt 2 + Gazebo）。命令前先 `source scripts/source_dev_env.sh --full`。
严格遵守 AGENTS.md 安全红线（关节速度硬上限 MAX_JOINT_SPEED_RAD_S=0.10、绝对上限 0.20、
行程/工作空间/接触检查不许放松；生成物禁手改；不新增 package/gate）。

【现状】真机力控主线见 docs/plans/2026-12_PLAN_FORCE_CONTROL_INSERTION.md（P1：力控找一条可靠插入路径，
"外层位置控制 + 内层分段位置型导纳"，只 insert/straighten 段启用，轴向低刚度 K_z、横向高 K_x/K_y，
阻尼 B 先定参数）。仿真侧：Gazebo 已有六维力/接触通道（见 docs/plans/2026-12-18_SPEC_GAZEBO_FT_SENSOR.md），
但"分段位置型导纳 + 虚拟六维力反馈"的仿真闭环尚未打通。

【要交付什么（验收标准）】
1. 在 Gazebo 仿真里实现分段位置型导纳（复用真机口径的 K/B 结构），用 Gazebo 的接触力/力传感器做反馈；
2. 仿真里连续 ≥10 次插入，成功率与力不超限达标；指标口径与真机一致（累积力误差 e_s、超调 σ、成功率）；
3. 明确写出"仿真 vs 真机"的差异（接触刚度模型、1–2 mm 单边间隙、371 mm 插入深度、7 kg 工件）；
4. 给出可在真机复现的参数组；离线 pytest 全绿；check_docs 通过。

【起仿真 + 验证】同 A 段的 sim_cell headless 起动方式；插入用 run_task/相应 loop 的 --plan-only 先验证可达，
再在仿真（--world sim --confirm，owner 在旁）跑力控插入。

【边界】安全红线不可放松；不改 scripts/* 的对外契约与 config/tasks 权威值（可新增仿真专用配置）；
不新增 package；生成物禁手改。

【回报格式】改了哪些文件；跑的命令；成功率/力统计数字；仿真-真机差异说明；不确定项。
```

---

## C. 通用说明（给执行方与所有者）

- **仓库与入口**：仓库根即工作目录；所有命令先 `source scripts/source_dev_env.sh --full`（ROS 2 Jazzy 链，
  顺序固定不可打乱）。真机相机驱动在独立 workspace `~/cs625_camport_ws/install/setup.bash`（仅需要时）。
- **若执行方无仿真环境**：退化为"产码 + 验证脚本（--dry-run / --plan-only / 离线单测）"，由本机跑验证。
- **验收由本机复核**：执行方产出的代码，本机必须 `pytest test/ -q` + `scripts/check_docs.py` + 相应
  plan-only/仿真复跑确认后才算通过（不采信转述）。
- 本提示词对应 TODO/台账：`docs/QUESTIONS.md` 的"必需话题/契约缺口"条与 `docs/TODO.md` 视觉计划/力控分组。

> 备注：本文件由主控（lead）编写，仅作为交接提示词，不含运行期指令；执行以对应 PLAN 文档为准。

> 补充：仿真器选择、真机抓取/插入完整运动过程、当前仿真夹爪到哪一步，见
> `docs/plans/2026-12-19_HANDOFF_SIM_REPRODUCTION_BRIEF.md`（本提示词的详细补充件）。
