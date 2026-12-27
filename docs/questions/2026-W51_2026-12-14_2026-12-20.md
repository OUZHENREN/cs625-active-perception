# 问题台账（待扫清）

> **维护规则**
> · 本文件是**唯一"意义不清 / 口径冲突"台账**，独立于 TODO：TODO 记"要做什么"，这里记"哪里说不清、哪里数据打架"。
> · 每条固定四段：**问题 ｜ 证据（`文件:行` / 数值） ｜ 影响 ｜ 处置/结论**。
> · 标记：`- [ ]` 待解决 ｜ `- [?]` 待确认（必须写清卡在哪个口径、要谁拍） ｜ `- [x]` 已扫清。
> · 扫清后移到「九、本周已扫清」；每周 `python3 scripts/question_week.py --rollover` 归档到 `docs/questions/`。
> · **一发现"同一事实多处定义 / 改了没改干净 / 数值打架 / 命令说不清"就登记，不许只留在对话里。**
> · 机器校验：`scripts/check_docs.py` 校验分组与顺序，上方不得残留 `- [x]`。

**本周**：2026-12-14（周一）～ 2026-12-20（周日）

---

## ⚠️ 待扫清（最高优先）

- [ ] **仿真 ROS 2 NBV 栈 10 项运行时缺陷与契约缺口（阶段三统一收口）**
  证据：`/scene/fused_cloud` 缺发布者；`localization_quality_estimator.py` 缺 `import tf2_geometry_msgs` 且对角经验协方差奇异、未接点云；`sim_episode_coordinator.py` 周期 0 离线预选并混写伪收敛指标；`point_cloud_relay` 与 `real_readiness_monitor`、`candidate_generator` 与 `reachability_filter` 存在 QoS 冲突；`view_planning_sim.yaml` 与 `p4_sim_loop.yaml` 仍用 `camera_depth_optical_frame` / `tool0` 且缺 `use_sim_time`。
  影响：ROS 2 NBV 节点尚不能与 MuJoCo 闭环感知直接跑通端到端评估。
  处置：纳入总计划 `docs/plans/2026-12-20_PLAN_MASTER_REFACTOR_MUJOCO_CPP_HMI.md` 阶段三统一修复（已归档旧 12-19 外援交接提示词至 `docs/archive/2026-12-20-handoffs-superseded/2026-12-19_HANDOFF_NBV_AND_FORCECONTROL_PROMPTS.md`），先建 MuJoCo 双相机闭环 NBV 基准并同步修齐 ROS 2 侧 10 项缺陷与 `/scene/fused_cloud` 发布者。

## 一、定义/口径冲突（数值·键名·位姿）

## 二、几何/位姿待确认

## 三、代码↔文档不一致

## 四、契约·运行时·生成文件

## 九、本周已扫清

- [x] **2026-12-20 阶段一深度治理、高危安全与力控漏洞清零**
  证据：6 份运动脚本重复硬编码关节/速度限位、`execute_assembly_chunks.py` 六维力保护用 `any` 替代连续 `hold` 采样且基线分母误用 `len(wrenches)`、`scene_attach_workpiece.py` 漏算 `tool0 → my_end_effector_link` 62.5 mm 偏置、`run_pick_and_place.py` 插装链忽略实时 `slot_origin` 测量且 sim 笛卡尔容差传错、`ft_sensor_node.py` / `ft_sensor_calibration.json` / `ft_latency_probe.py` / `analyze_ft_latency.py` / `force_control_admittance.py` / `force_admittance_stream.py` / `force_control_rules.py` 存在多处单位/方向/时钟/重力基线缺陷、`cs625_task_scene.yaml` 残留旧跨距键与相机质量重复计入、仓库根目录残留 `.dsh-created-plugins/` 与 17 个零引用孤儿脚本。
  影响：真机与仿真存在安全误放行/误停机、碰撞体偏移 62.5 mm、力控方向反转与口径分裂风险。
  处置：**2026-12-20 全部修复并补齐单测**（`scripts/safety_limits.py` 单一真相源、`reference_insert_chain()` 实测 `slot_origin` 优先、力控/FT/附着碰撞体全套修复、17 个孤儿脚本与 3 份废弃配置及 2 份被取代交接归档、7 个论文脚本移入 `scripts/paper_tools/`、`common.yaml` 拆出 `legacy_teaching.yaml`、`AGENTS.md` 瘦身至 10.2 KB 且 `check_docs.py` 加严校验）。


- [x] **工件质量 / 夹持机理 多副本不一致（6.8 / 16.26 / 9.85 kg；摩擦 vs form closure）**
  证据：权威 `docs/reference/post_upgrade_inputs.md:19`（9.85 kg，旧 6.8–7.0 作废）、`sim_fidelity_audit.md`（11/13 行）（9.85 kg；机理=外撑撑满扶手内跨+重力承托 form closure、摩擦仅抗滑/抗转，所有者 2026-12-19 已纠正纯摩擦为误记）。过期副本：`scripts/sim_robot_description.py`（124/175/272 行）(6.8 kg+摩擦)、`scripts/scene_attach_workpiece.py:4`(16.26 kg)、`docs/agent_memory.md:156`(16.26 kg)、`scripts/execute_assembly_chunks.py:172`(16.26 kg)、`scripts/run_pick_and_place.py:170`(16.26 kg)。
  影响：2026-12-19 交接 brief 曾照抄错注释（摩擦+6.8 kg）误导；正是"多套定义"。
  处置：**已修正真·工件质量 6.8→9.85 + 机理(form closure)**（`sim_robot_description.py` 124/175/272、brief）。**16.26 kg 经所有者确认为"带件总重"=工件9.85+末端工具5.897+六维力传感器0.360+上连接法兰0.152≈16.26**；**六维力 159.5 N 只反映传感器下方（工件+末端）重量**，不含传感器/上法兰——故 16.26 保留、仅把"工件"标签改为"带件"；工件本身 9.85；`scene_attach_workpiece.py:4`、`agent_memory.md:156`、`execute_assembly_chunks.py:172`、`run_pick_and_place.py:170` 的 16.26 已**还原原值**，待所有者确认带件口径后统一。**待核**：`16.26` 若本意是"带件总重"（工件+下游工具）需另算（下游 5.897 kg + 工件 9.85 ≈ 15.75），已按"工件质量"记 9.85。 **历史副本**（`docs/worklogs/*`、`docs/archive/*`、`docs/manuals/*` 中的 6.8/16.26 kg）按 AGENTS"日志只追加不改写、archive 不动"**未批量改**，权威仍 9.85 kg（手册如需更正另行确认）。


- [x] **2026-12-19 建立问题台账制度**：`docs/QUESTIONS.md` + `scripts/question_week.py`（--show/--tidy/--rollover）+ `check_docs.py` 结构校验 + 每周归档 `docs/questions/`；把"定义唯一与改干净"写进 `AGENTS.md`/`agent_memory.md`。
- [x] **仿真卸载夹爪跨距静默回退到旧值 246.57**
  证据：`scripts/run_pick_and_place.py:3003-3007` 用 `getattr(ucfg,"gripper_span_max_mm",246.57)` 等，但 `UnloadConfig`（`scripts/run_pick_and_place.py:1732`）无这些字段；`config/tasks/common.yaml:257` 权威 `gripper_span_max_mm: 292.0`。
  影响：`--world sim` 卸载按 246.57/50/240、行程 0 计算，夹不住/撑不住。
  处置：给 `UnloadConfig` 增加 gripper 字段并从 config 读取，删 246.57/50/240 回退。
- [x] **关节限位总表 6 行全错（安全闸门总表）**
  证据：`docs/reference/safety_zones_and_gates.md:98-103` 写 pan ±100 / lift −130~+10 / elbow −160~−60 / wrist ±150；代码权威 `scripts/execute_assembly_chunks.py:217-225` 与 `scripts/plan_pose_ik.py:211-224` 为 pan ±110 / lift −135~+15 / elbow −160~−45 / wrist ±160。
  影响：开工必读的安全表误导，错误认知规划/执行能到的区间。
  处置：按代码值整表重写，并与同文件 §⑤ 对齐。
- [x] **`docs/archive/2026-12-20-scripts-orphan/sim_grasp_seat_test.py` 判据曾是旧值 246.57/244/240（现已归档）**
  证据：脚本判据 246.57（内跨 244→过盈）/240（负对照）；现行为 240→292（26/侧）。
  影响：会测错行程。
  处置：判据改 292/240，数字从 `common.yaml` 读。
- [x] **`agent_memory.md:167/187` 肩/肘安全区间是旧值**
  证据：写肩 (−130,10)、肘 (−160,−60)；代码 `execute_assembly_chunks.py:221-222` / `plan_pose_ik.py:215,221` 为 (−135,15)、(−160,−45)，且与同文件 §⑤ 自相矛盾。
  影响：开工必读表写错。
  处置：改为 (−135,15)、(−160,−45)。
- [x] **夹爪场景生成器读旧键，一重生成就把 292/26 回退成 240/18**
  证据：`src/cs625_bringup/config/cs625_task_scene.yaml:141-142` 新键 `arm_span_contact_m=0.292 / arm_travel_per_side_m=0.026`，同文件 `:162-168` 旧键 `arm_retracted_span_m=0.204 / arm_span_at_contact_m=0.240`；`scripts/grasp_template.py:136-139` 读的是**旧键**；产物 `src/cs625_bringup/config/cs625_grasp_template.yaml:23-25` 现值 0.026/0.292 是手改对的。
  影响：任何人跑一次 `grasp_template.py --write` 就把已定案的 292/26 覆盖回 240/18。
  处置：删旧键，生成器改读新键，`--write` 一次使输入输出自洽。
- [x] **`goal_joint_tolerance` 三处两值、注释与决策记录相反**
  证据：`config/tasks/common.yaml`=0.002（真机）；`config/tasks/world_sim.yaml`=0.02（仿真）；代码默认原 0.02，注释把真假机说反。
  影响：真机运动验收门限不明。
  处置：**2026-12-19 所有者定"以真机为准"→ 真机 = 0.002**。已把 `run_pick_and_place.py` 默认值（4 处）改 0.002，`world_sim.yaml` 保留 0.02 作**仿真明确放宽**并改对注释；`test_sim_plumbing` 断言 sim=0.02 保持、注释改对。
- [x] **工件扶手内跨 = 244（"240"是误改口径）**
  证据：`src/cs625_simulation/assets/cs625_task/shielding_module/model.sdf` 按 **244** 建模（正确）；git HEAD 的 `cs625_grasp_template.yaml` 也为 244（contact −0.3305/−0.0865）；场景 `contact_face_x_m` 曾误改为 240 跨度。
  影响：曾把内跨当 240，导致场景/测试/产物按 240 重生成（做反）。
  处置：**2026-12-19 所有者确认内跨 = 244**；夹爪闭合 240 → 进槽 4 mm 间隙（每侧 2 mm），撑到 292。已把 `cs625_task_scene.yaml`（inner 244 / contact_face −0.3305/−0.0865 / outer 296 / centre 270）、`test_grasp_aperture.py`、`agent_memory.md` 改回 244，并重生成模板（`--check` 一致）。
- [x] **夹爪跨距旧口径散落在多份"当前"参考文档**
  证据：`docs/reference/sim_fidelity_audit.md:107-114`（把关节上限说成 8.425 mm/侧，与 URDF `cs625_parallel_gripper.xacro` 的 0.03 直接矛盾）、`docs/reference/simulation.md:291-330`、`docs/reference/post_upgrade_inputs.md:38`（接触 244）、`docs/reference/flange_interface.md:153`。
  影响：下次改几何会把过期口径当输入。
  处置：**2026-12-19 已统一到 内跨 244 / 闭合 240 / 撑住 292 / 外跨 296 / 26 mm/侧 / 0–30 行程**：`sim_fidelity_audit.md` 整表改对、`post_upgrade_inputs.md` B3 改对、`simulation.md` 旧公式表加"口径已更新·仅存档"横幅（历史工程记录，不重算公式）、`flange_interface.md` 的"244 握距"本就是内跨、保留。
- [x] **插槽位姿两套权威（2026-12-20 最终拍板：存在实测 `slot_origin` 时一律实时推导，静态配置仅作无测量兜底）**
  证据：`scripts/run_pick_and_place.py` 原来在显式键存在时忽略实时 `slot_origin` 测量，导致换插槽位后不能自动跟随；且插装全行程权威为路径 450 mm / ΔZ 444.6 mm。
  影响：插槽有实测偏差时不会修正 `pre_insert`/`insert`/`straighten`。
  处置：**2026-12-20 所有者最终明确**：只要当次有实测 `slot_origin`（`latest_slot_pose()`），一律由实测 `slot_origin` 实时推导 `pre_insert`/`insert`/`straighten`；`config/tasks/common.yaml` 静态位姿仅作为无实时测量时的兜底参考。已反转 `reference_insert_chain()` 优先级并更新 `test/test_insert_chain_authority.py`。
- [x] **手眼标定帧 = color optical，规划/感知帧 = depth optical，相差约 25 mm**
  证据：`config/handeye/tcp_to_camera.json` `camera_color_optical_frame` vs `src/cs625_bringup/config/view_planning_sim.yaml:20` `camera_depth_optical_frame`；两光学帧在 `src/cs625_bringup/config/camera_extrinsics_sim.yaml` 相差约 25 mm。
  影响：点云/投影用哪个帧、换算在哪一步做不明。
  处置：**手眼标定本身已完成**（`tcp_to_camera.json`：T_tcp_cam = inv(T_flange_tcp)·T_flange_cam_color_optical，留出 0.50 mm）。这是"标定用彩色光学系 vs 规划用深度光学系"的**帧一致性**问题，不是没标定。待核实：测量/点云管线是否做了 color↔depth 换算；若无，投影会有 ~25 mm 系统偏差。核实后若只是命名则统一命名，若真则补换算并写 reference。 **2026-12-19 已查明：测量/ICP 走彩色系与手眼一致（无偏），depth optics 未重标；视角规划/质量估计用 depth 属视角级 ~25 mm。已写入 `docs/reference/pose_conventions.md §4.2`。**
- [x] **死键 / 无消费者的配置项**
  证据：`config/tasks/world_sim.yaml` `sim_skip_observe`（原只认环境变量）；`cs625_safe_initial_positions.yaml` 无 launch 引用；`transit_q`。
  影响：改配置不生效，误导。
  处置：**已清（2026-12-19）**：`transit_q` 删除；`sim_skip_observe` 在 `run_task.effective_for_step` 接线（env `CS625_SIM_SKIP_OBSERVE` 显式优先、未设时读配置，实测 true→跳过/ env=0→保留/ false→保留）；`cs625_safe_initial_positions.yaml` 加 DEPRECATED 头。
- [x] **`docs/README.md` 多处陈旧计数/日期**
  证据：`:14` 463 项单测（实为 618）、`:55/:81` 手册 89 条（实为 102）、`:117` VS Code 15 个（实为 23）、`:71` reference 17 份（实为 29）、`:3/:24` 日期 2026-12-05（最新为 12-19）；`agent_memory.md:11` 亦写 12-15。
  影响：入口快照误导。
  处置：**已改（2026-12-19）**：日期 2026-12-05→12-19、463→629、89→102、17→29、15→23；`agent_memory.md` 日期亦改 12-19。
- [x] **`CS625_SIM_FINGER_GZ_DRIVE` 需在两处同时设置才生效**
  证据：`scripts/sim_robot_description.py:569`（注入 gz 驱动）与 `scripts/run_pick_and_place.py:1024`（走 gz 话题），只设一处静默不动作。
  影响：仿真手指模式时灵时不灵。
  处置：**已澄清为"用法坑"而非代码 bug**：`sim_robot_description`（注入驱动）与 `run_pick_and_place`（走 gz 话题）**共读同一个环境变量**，起 sim launch 的 shell 与跑 `run_task.py` 的 shell 都需 `export CS625_SIM_FINGER_GZ_DRIVE=1`。已记入 `docs/reference/simulation.md`。
- [x] **包边界：`apply_task_scene.py` 硬编码 `src/` 路径**
  证据：`src/cs625_bringup/scripts/apply_task_scene.py`（第 55/92 行）用 repo-relative `src/...` 而非 package share。
  影响：跨包读源码树，越界。
  处置：**已核实（2026-12-19）**：该脚本已有 `source_checkout_root()`（源码树兜底）+ `_package_share()`（installed 用 ament share）双解析，并非死硬编码；不改。
- [x] **旧配置 `docs/archive/2026-12-20-deprecated-configs/unload_real.yaml` 的 `slot_origin` 为已作废旧 y（0.181709）**
  证据：权威 `config/tasks/common.yaml:118-121` y=0.150470；旧值原在 `unload_real.yaml`。
  影响：误用旧配置会读到旧 `slot_origin`。
  处置：**2026-12-20 已归档至 `docs/archive/2026-12-20-deprecated-configs/unload_real.yaml`**，不留在活跃 `config/` 目录。
- [x] **遗留 profile `pick_place_real.yaml` / `unload_real.yaml` 带 pre-2026-12-05 旧位姿**
  证据：原 `pick_place_real.yaml` 与 `unload_real.yaml` 含旧 grasp/place 位姿。
  影响：误跑旧位姿。
  处置：**2026-12-20 已全部归档至 `docs/archive/2026-12-20-deprecated-configs/`**；`run_pick_and_place.py` docstring 示例已改用 `runtime/effective_*.yaml`。
- [x] **TCP 偏移 / 相机内参多处副本（当前一致，漂移风险）**
  证据：TCP 偏移权威 `config/tasks/common.yaml` 的 `tool_flange_to_tcp_mm/tool_tcp_in_flange_mm`，副本在 `scripts/teaching/pose_math.py`、`scripts/capture_dataset.py`、`config/handeye/tcp_to_camera.json` 等 6 处；相机内参权威 `config/real/camera_intrinsics.json`。
  影响：改一处漏其它处会造成新的"多套定义"。
  处置：**2026-12-19 已清理**：相机内参归一（`verify_handeye_board.py` 读 `camera_intrinsics.json`）；`capture_dataset.py` 的 `T_FLANGE_TCP` 是**死常量**（全文件无使用）→ 已删。剩余副本在**冻结的示教脚本** `teaching/*`（按冻结规则不改）与 `config/handeye/tcp_to_camera.json` 的 `T_flange_tcp`（手眼标定记录，合理保留）。
- [x] **桌台 xy 边界：`config/cell_tables.yaml` 与生成物 `config/cs625_real_cell_scene.yaml` 不一致**
  证据：`cell_tables.yaml:38,40` vs `cs625_real_cell_scene.yaml:31,36`（workpiece xy_max 0.990 vs 1.115 等）。
  影响：疑为未按生成器重生成。
  处置：**2026-12-19 所有者定：桌子碰撞体固定、不再重生成** → 当前运行场景 `cs625_real_cell_scene.yaml` 为权威；`cell_tables.yaml` 仅在重生成时作近似边界输入（已在文件头注明"如需重生成先确认边界"）。不重生成、不手改。
- [x] **抓取位姿三套定义并存 + 运行时静默覆盖（差 120.3°）**
  证据：`config/tasks/common.yaml:12` 的 `grasp_q`（曾误改为水平 +Y，2026-12-19 已撤回为从上方往下）vs `config/tasks/common.yaml:37` 的 `grasp_in_workpiece_frame`（唯一权威，旧 tool-down）vs `scripts/grasp_from_measurement.py` 的旧 `REFERENCE_GRASP_Q`（2026-10-27）；运行时 `scripts/run_pick_and_place.py:3126-3136` 只要测量文件存在就用 `grasp_in_workpiece_frame` **连姿态一起覆盖** `grasp_q`。
  影响：真机实际拿到的仍是旧抓取姿态，2026-12-19 的姿态修正等于没生效。
  处置：**2026-12-19 已闭环（首个案例）**：① `grasp_q` 撤回为 `[-0.629305,0.777157,0.000727,0.000899]`（从上方往下）；② 新增 `test/test_grasp_pose_consistency.py` 锁 `grasp/grasp_q ↔ grasp_in_workpiece_frame`（消除运行时静默覆盖 120.3°）；③ `scripts/grasp_from_measurement.py` 加**非权威声明**（旧 `PART_POINT` 仅历史常数、不在运行链路、不得据此改配置，不删除以免破坏溯源）。三套定义收敛为：唯一权威 `grasp_in_workpiece_frame` + 历史只读。
- [x] **生成文件被手改 + 两套场景权威 + 旧世界仍可 launch**
  证据：提交 `61429dd` 直接改 `cs625_real_cell.sdf`+`config/cs625_real_cell_scene.yaml`（未改生成器）；旧世界 `cs625_insertion_scene.sdf` 仍被 `src/cs625_bringup/launch/sim_task_scene.launch.py:46-52` 默认启动；`apply_real_cell_scene` 与 `apply_environment_collision` 可能重复发布桌面碰撞体。
  影响：违反"禁止手改生成物 / 单一场景权威"，可能出现两套夹具同时 apply。
  处置：**所有者 2026-12-19：桌子碰撞体已固定、不再改；效率模式默认跳过"环境模型拍摄(model:*)"但保留碰撞体发布（已实现，见 TODO[已完成]）**。**旧手搭世界 `sim_task_scene.launch.py` 已标 DEPRECATED（2026-12-19，勿在新流程启动）**。澄清：`cs625_task_scene.yaml` **不弃用**——它仍是抓取几何（contact_face/arm_span 等）的权威，被 `grasp_template`/contract 使用；"两套场景"实为不同用途。剩余：`apply_real_cell_scene`(启动发桌台) 与 `apply_environment_collision`(运行时发桌台/model.json) 可能**重复发布桌面碰撞体**、以及生成文件曾手改——**已确认重复碰撞发布**：`apply_real_cell_scene` 发 `real_cell_*`（启动侧，`start_real_stack.sh:257 --include-tables`），`apply_environment_collision` 发 `env_voxel_*`（运行时 `run_pick_and_place` 的 `ensure_workpiece_collision`，pre_grasp 触发）；两者都发桌台/夹具、**id 前缀不同 ⇒ 重复碰撞对象**。**所有者 2026-12-19 追问"不删会不会有工件/插槽/桌碰撞"→ 复核结论：保留运行时碰撞发布、不删。** 工件碰撞靠三层：① `run_pick_and_place.sync_attached_workpiece`（`scene_attach_workpiece.py --attach` 把工件挂成 attached object）；② `check_carried_clearance.py` 几何法把 carried 工件盒与场景桌/插槽体（含 `env_voxel_*` 桌面体素）比对（因 MoveIt attached mesh_pose 不可靠）；③ 启动侧 `apply_real_cell_scene` 发 `real_cell_<table>`+`real_cell_slot_fixture`。重复的桌面体素被 ② 当障碍参考用，故**保留、不清理**。**已修（2026-12-19）**：`ensure_workpiece_collision` → `ensure_environment_collision`，docstring/日志改为"桌面体素(env_voxel_)"并注明工件由 attached + check_carried_clearance 保护；行为不变（仍调 `apply_environment_collision` 发桌面体素）。全量 629 passed。 **收口（2026-12-19）**：旧世界 launch 已 DEPRECATED；碰撞按所有者决定**保留**（名实已修）；"两套场景"实为不同用途（`cs625_task_scene.yaml`=抓取几何权威 / `cs625_real_cell_scene.yaml`=运行场景权威）；生成文件手改(`61429dd`)为历史、后续由"生成器owns + check_docs红线"保证（按规则不新增 `--check` gate）。本条关闭。
- [x] **`place_grasp_q` / `transit_q` 旧值与死键**
  证据：`config/tasks/common.yaml:158` `place_grasp_q=[-0.4835,0.8753,0.0075,0.0018]` 与 `grasp_q` 差 108.7°；`transit_q`（`config/tasks/common.yaml:56`）全仓无消费者，transit 姿态实际取 `cfg.grasp_q`（`run_pick_and_place.py:3654`）。
  影响：放置姿态是否与抓取不同需确认；`transit_q` 改了不起作用。
  处置：`transit_q` 已删；抓取姿态=最新(从上方往下)已定。**place 已按所有者澄清实现（2026-12-19）**：place = 放回"上次记录的工件桌抓取位"（D7 注释原本就写 approach the original table pose），用 `workpiece_measurement × grasp_in_workpiece_frame` 推导（与 load 抓取同一套），`place_grasp/place_pre_grasp/place_grasp_q` 降为无记录时的兜底。实现在 `run_pick_and_place.run_unload.place_targets()`。**待验证**：plan-only / 真机跑通后，可再决定是否把 config 里的 place_* 标定值彻底删除（现保留兜底）。全量 629 passed。**plan-only 试跑（2026-12-19）：失败于 `arm_positions(): no /joint_states`——当时在线的是 sensor/clock/ft_page 等部分仿真栈、无完整机械臂 `/joint_states`，未能验证；**plan-only 已验证（2026-12-19）：自起 headless `sim_cell.launch.py` 后跑通——`[d7_place_target] ok=True place=上次记录工件桌抓取位推导(grasp_in_workpiece_frame)`，D6b/D7a/D7b/D9 全 ok，15.3s、exit 0。place 推导链成立；`place_*` 仍留作无记录兜底。**
- [x] **速度被代码常量静默夹紧/覆盖，dry-run 打印的却是 config 值**
  证据：`run_pick_and_place.py:1589` 硬塞 `--max-joint-speed 0.30`（被 `execute_assembly_chunks.py:78` 的 0.20 夹）；`:3405/:3434` `min(velocity,0.02/0.01)`；`:2193` 接触相 `chunks>=4`；`move_tcp_linear.py:166` `min(velocity,0.03)`；dry-run 打 config（`run_task.py:390-391`）。
  影响：日志与真实指令不一致，"设了速度不生效"。
  处置：**2026-12-19 已让"夹紧"可见（不再静默）**：`pre_grasp/grasp` 取 `min` 时 `warn` 打印 `config → 实际`；`move_tcp_linear` 打印 `请求 → 实际`；修正 sim `0.30` 被执行器 `0.20` 夹的注释。**剩余**：dry-run(`run_task.py`) 仍按 config 值打印、接触相 `chunks>=4` 未提示——彻底做法是收敛为唯一上限或超限 REFUSE。**dry-run 也显式打出上限（2026-12-19）**：`run_task` dry-run 末尾加一行"速度上限"说明（approach≤0.08/assembly≤0.03/insert·straighten≤0.005/pre_grasp≤0.02/grasp≤0.01/关节≤0.10(硬0.20)），并注明 `v=` 是 config 规划值、执行时会被夹并打日志——避免 dry-run 的 config 值与真实值混淆。彻底收敛唯一上限仍可后续做，但本条的"静默/误导"已消除。
