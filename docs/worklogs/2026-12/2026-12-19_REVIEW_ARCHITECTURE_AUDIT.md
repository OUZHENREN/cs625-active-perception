# 架构底层问题审计 + 问题台账制度

> 类型：REVIEW｜日期：2026-12-19｜工作区：`/home/oy/projects/cs625-active-perception`（main）

## 18:50 需求（所有者）

完整复盘整个流程，找出"同一事实多套定义 / 改了没改干净 / 单一权威源缺失 / 运行时静默覆盖 /
代码↔文档不一致 / 生成文件漂移"这类**架构底层问题**；有则一并解决；建立**问题台账制度**并写进底层文件。
明确：QUESTIONS 完全对齐 TODO，含每周滚动。

## 18:55–19:45 五路并行只读审计

按 AGENTS.md 第 10 条，主动分派 5 路子代理（**全程只读**，未改任何文件、未启动节点）：

| 路 | 维度 | 主要结论 |
|---|---|---|
| audit-config | 配置权威源/重复常量 | 跨距 246.57 vs 292 重灾区；`cs625_task_scene.yaml` 两套跨距键、生成器读旧键；`goal_joint_tolerance` 三处两值 |
| audit-runtime | 运行时回退/静默覆盖 | `grip_targets` 用 `grasp_in_workpiece_frame` 覆盖 `grasp_q`（差 120.3°）；lift/transit 仍用 `cfg.grasp_q`；插槽位姿两套权威 |
| audit-docs | 代码↔文档一致性 | `safety_zones_and_gates.md` 关节限位表 6 行全错；`agent_memory.md:167/187` 肩/肘旧值；README 陈旧计数 |
| audit-stale | 过期值/归档残留 | 卸载流程 `getattr(...,246.57)` 活引用；旧档仅注释（允许） |
| audit-contract | 生成文件/接口契约 | `localization_quality` 无类型无生产者；`/scene/fused_cloud` 无生产者；`/active_localization/state` 三发布者；生成文件被手改；两套场景权威 |

**主负责人抽样交叉验证（不直接转述）**：亲自复算抓取 120.3°、关节限位表 6 行 vs 代码、
生成器读旧键、卸载回退 246.57 —— 均属实。汇总 **23 条**（高 5 / 中数条 / 低若干），全部登记进 `docs/QUESTIONS.md`。

## 19:50 建立制度（写进底层文件）

- 新建 `docs/QUESTIONS.md`（仿 TODO 分组：`⚠️ 待扫清 / 一、定义口径 / 二、几何 / 三、代码↔文档 / 四、契约运行生成 / 九、已扫清`；标记 `[ ]/[?]/[x]`）。
- 新建 `scripts/question_week.py`（`--show/--tidy/--rollover`，归档 `docs/questions/`）。
- `scripts/check_docs.py`：新增 `check_question_structure()` + `QUESTIONS.md` 白名单 + `questions/` 命名规则 + main 调用。
- `AGENTS.md`：新增「定义唯一与改干净」硬规则 + 文档分工表加 `docs/QUESTIONS.md`。
- `docs/agent_memory.md`：加一条"定义唯一与改干净"硬规则。
- `docs/README.md`：导航 + 目录结构登记 `QUESTIONS.md`。
- 测试：新增 `test/test_question_week.py`（6 项）+ 扩展 `test/test_check_docs_naming.py`（2 项）。

## 19:58 验证

- `python3 scripts/check_docs.py` → **ALL DOC CHECKS PASSED**（MANUAL 102 节；引用路径 213 全在；QUESTIONS 结构/命名 OK）。
- `python3 -m pytest test/ -q` → **625 passed / 1 failed**：`test_local_view_optimizer::test_cli_json_output` 子进程 60s 超时；单跑 **5.17s 通过** → 属负载偶发，非回归。共 626 项（含新增 8 项）。
- `python3 scripts/question_week.py --show` → 本周 已扫清 1 / 待解决 16 / 待确认 7。

## 待办

`docs/QUESTIONS.md` 的 23 条分批修复；其中 **7 条"待确认([?])"需所有者先拍口径**（goal_joint_tolerance 真机值、插槽位姿唯一权威、
放置姿态是否同抓取、手眼 color/depth 帧换算、内跨 240/244、场景唯一权威、遗留 profile 处置）。

## 20:12 首个案例：抓取位姿三套定义收敛（从上方往下）

所有者确认最终口径 = "从上方往下"（工具 +Z 朝下）。执行：
- `config/tasks/common.yaml`：`grasp_q` 从误改的 `[0.074804,0.700588,0.706146,0.070274]`（水平 +Y）**撤回**为 `[-0.629305,0.777157,0.000727,0.000899]`，与唯一权威 `grasp_in_workpiece_frame` 自洽；删误导注释。
- 新增 `test/test_grasp_pose_consistency.py`：锁定 `grasp/grasp_q` 必须 = `workpiece_reference × grasp_in_workpiece_frame`（含"工具 +Z 朝下"）；改一处漏一处即 FAIL。
- 效果：运行时 `grip_targets`（grasp_in_workpiece_frame）与 `lift/transit`（cfg.grasp_q）现在同为"从上方往下"，audit-runtime #1/#2 的 120° 静默覆盖隐患消除。
- 验证：抓取相关测试 29 passed；`contract_checks` PASS；`test_sim_plumbing` 6 passed；`check_docs` PASS。
- 剩余：`scripts/grasp_from_measurement.py` 旧 `PART_POINT`（legacy 手工工具、不在运行链路）待退役。

## 20:23 批次二：安全限位文档 + 246.57 卸载回退

- `docs/reference/safety_zones_and_gates.md` 关节限位表 6 行按代码重写（pan ±110 / lift −135~15 / elbow −160~−45 / wrist ±160）。
- `docs/agent_memory.md`：肩 (−135,15)、肘 (−160,−45) 对齐代码。
- `scripts/run_pick_and_place.py`：`gripper_span_max_mm` 默认 246.57→292（LoadConfig / load_config / Runner 三处）；给 `UnloadConfig` 加 `gripper_max_opening_mm/gripper_span_min_mm/gripper_span_max_mm` 三字段并在 `load_unload_config` 读取，卸载不再静默回退 246.57。
- `scripts/sim_grasp_seat_test.py` 判据注释改 292/240。
- 验证：相关 20 项测试 passed；`contract_checks` PASS；`check_docs` PASS；`UnloadConfig` 默认 max_span=292。
- 遗留：场景生成器 `grasp_template.py` 读旧键 `arm_span_at_contact_m/arm_retracted_span_m`（会回退 240/18）——下一步单独改并重生成。

## 20:44 批次三：生成器读旧键 + 244 几何纠正

- `scripts/grasp_template.py` `derive()` 改读权威键 `arm_span_contact_m`(0.292)/`arm_span_closed_m`(0.240)；`test/test_grasp_template.py` 断言改新语义。
- **关键纠正（所有者当晚指出）**：扶手内跨 = **244 mm**（不是 240）；夹爪闭合 240 → 进槽 4 mm 间隙（每侧 2 mm），撑到 292。此前把内跨当 240（`test_grasp_aperture` 也写 240）是误改；git HEAD 的 `cs625_grasp_template.yaml` 本就是 244（contact −0.3305/−0.0865）。
- 已改回 244：`cs625_task_scene.yaml`（inner 244 / contact_face −0.3305/−0.0865 / outer 296 / centre 270）、`test_grasp_aperture.py`、`agent_memory.md`；重生成模板，`--check` 一致（contact 244、clearance 1.385 mm）。

## 20:55 批次四：goal_joint_tolerance 以真机为准

- 所有者：以真机为准 → 真机 = **0.002**。`run_pick_and_place.py` 默认值（4 处）0.02→0.002；`world_sim.yaml` 保留 0.02 作**仿真明确放宽**并改对注释（原注释把真假机说反）；`test_sim_plumbing.py` 注释改正、断言 sim=0.02 保持。
- 验证：31 项测试 passed；`contract_checks` PASS；`grasp_template --check` 一致；`check_docs`（tidy 后）PASS。

## 21:06 批次五：夹爪跨距旧口径文档清理

- `docs/reference/sim_fidelity_audit.md` §夹持几何口径整表按 244/240/292/296/26/0–30 重写（删 233/246.57/256.85/1.285/3.285/8.425）。
- `docs/reference/post_upgrade_inputs.md` B3：接触 244→292（注明内跨 244、闭合 240 进槽 4 mm）。
- `docs/reference/simulation.md`：旧公式表（246.57/204/21.285/8.425）加"口径已更新·仅存档·不再作为输入"横幅，不冒险重算历史公式。
- `docs/reference/flange_interface.md` 的"244 握距"即内跨，保留。
- 验证：`check_docs` PASS（tidy 后）；纯文档改动，不改代码行为。

## 21:29 所有者口径确认（5 条待确认项）

- **插槽位姿**：前几天插入用的是 **config 显式 `insert/pre_insert/straighten(+_q)`** 链（脚本 2808-2829 显式优先，2026-12-01 真机定案），`slot_origin` 推导仅交叉校验。该套除"insert 倾角不到 −10°"外均可沿用。
- **抓取/放置**：抓取姿态以最新（前几天那套＝从上方往下）为准；放置姿态由**插槽位姿公式直接换算、无标定值**；`place_grasp_q` 待改为推导。`transit_q` 已删。
- **手眼帧**：手眼标定已完成（T_flange_cam_color_optical，留出 0.50 mm）；"color/depth optical ~25 mm"是**用哪个光学帧**的一致性问题，需核实管线是否换算。
- **场景/环境**：桌子碰撞体已固定、不再改；效率模式默认跳过"环境/场景 apply"，不每次拍摄。
- **遗留 profile**：仅作参考；两条换算链（工件→抓取、插槽→插入/预插入/转正）可用，需与师兄换算链反复对比确认。

以上均已写入 `docs/QUESTIONS.md`（`[?]`→`[ ]` 决策已定、实现待做）与 `docs/TODO.md`。

## 21:40 手眼 color/depth 帧查明（关闭该疑问）

- 手眼 = **彩色光学系**（`tcp_to_camera.json`，2026-12-14 重标 0.50 mm）；深度光学系**未重标**（extrinsics 注明 depth unchanged）。
- 测量/ICP 全程彩色系（对齐深度→彩色内参→点云 + 彩色手眼）→ **自洽**，故前几天抓取/配准能成功、不矛盾；深度未重标不影响。
- 视角规划/质量估计配置用 depth optical → 视角级 ~25 mm，不影响精度。
- 已写入 `docs/reference/pose_conventions.md §4.2`；QUESTIONS 该条扫清。深度系标定：抓取/插入**不需要**，要把深度眼当独立测量相机再补（同一块板）。

## 21:50 批次六：跨距旧模型代码注释清理

- `scripts/run_pick_and_place.py`（sim grip 注释）、`scripts/sim_robot_description.py`（工具碰撞代理/物理夹爪注释）里残留的 `204 / 246.57 / 21.285` 改为 **240→292 / 0–30 mm/侧**（纯注释，代码已用 config 240/292 默认）。
- 核实 `finger_position_m` 默认已是 span_min 240 / span_max 292；`246.57` 仅剩"已归档/已消除回退"的说明性注释。
- 验证：两文件语法 OK；15 项相关测试 passed；check_docs PASS。

## 21:58 批次七：sim_skip_observe 接线（死键清零）

- `scripts/run_task.py` `effective_for_step`：`sim_skip_observe` 现在**读配置生效**（env `CS625_SIM_SKIP_OBSERVE` 显式设置时优先，可临时强制 on/off）。语义=跳过 `observe:*`（拍摄），与所有者"不要每次拍摄"一致。
- `transit_q` 已删、`cs625_safe_initial_positions.yaml` 加 DEPRECATED 头（前几轮）。
- 实测：配置 true/无 env → observe 移除；env=0 → 保留；config false → 保留。14 项测试 + check_docs PASS。
- 结论：`apply_task_scene.py` 已兼容 package share（无需改）。

## 22:10 效率模式默认跳过"环境模型拍摄"（保留碰撞体）

- 所有者 2026-12-19：桌子碰撞体固定，效率模式默认**不再每次重测环境**；但**碰撞体必须保留**（跳了会撞桌）。
- 查清机制：`model:*` 阶段(如 `model:slot`)跑 `model_environment.py` 重建 `model.json`（台面 2.5-D 盒）；`apply_environment_collision` 用该 model.json 发布**桌面碰撞体**（防撞）。故正确做法=**只跳 model:* 重建，保留碰撞体发布**（用固定 model.json）。
- 改动：`config/tasks/load_efficient.yaml` 加 `skip_environment_model: true`；`scripts/run_task.py` `effective_for_step` 过滤 `model:*`（env `CS625_SKIP_ENV_MODEL` 显式优先）。
- 实测：true/无 env→`model:slot` 移除；false→保留；env=0→保留（覆盖）。14 项测试 + check_docs PASS。
- 前提：`runtime/environment/latest/model.json` 需有固定基线（否则桌面碰撞体无来源）。

## 22:20 批次八：相机内参归一（多副本清理）

- `scripts/verify_handeye_board.py` 的硬编码内参 `K` 改为读权威 `config/real/camera_intrinsics.json`（删副本）。实测 K 与 json 完全一致；`test_ch3_bridges` 3 passed；check_docs PASS。
- 其余 TCP 偏移副本多在**冻结的示教脚本** `scripts/teaching/*`，按冻结规则不动；`capture_dataset.py` 的副本待改读 config（低优先）。
- 说明：`/active_localization/state` 三发布者属 P4/P5 管线设计（谁为唯一状态源需设计决策），本轮不改，保持 `[ ]` 待设计。

## 22:35 批次九：台账对齐 + 关闭 3 条

- **README 陈旧计数/日期**：核实已在第 5 轮改好（463→629、89→102、17→29、15→23、日期 12-19），台账补记 `[x]`。
- **`apply_task_scene.py` "硬编码 src/"**：核实脚本本身已有 `source_checkout_root()`+`_package_share()` 双解析，并非死硬编码 → 关闭（无需改）。
- **`CS625_SIM_FINGER_GZ_DRIVE`**：澄清是"两处共读同一环境变量"的用法坑（非代码 bug），已在 `docs/reference/simulation.md` 写清：起 launch 与跑 `run_task.py` 的 shell 都要 export。
- 验证：`check_docs` PASS；台账更新后 `question_week --tidy` 归拢。

## 22:45 批次十：契约缺口文档化

- `docs/reference/frames_and_topics.md` 新增 §7「契约缺口（已知无 producer / 多发布者）」：`/perception/localization_quality`（无类型/无生产者，NBV 未提交）、`/scene/fused_cloud`（无 publisher）、`/active_localization/state`（三发布者 QoS 冲突）、`/motion/status`（多发布者）。
- 目的：契约不再被误当"已实现"；producer 接入/唯一状态源仍待（NBV/设计）。QUESTIONS 该条更新处置、仍 `[ ]`。
- 验证：check_docs PASS。

## 22:55 批次十一：遗留 profile 弃用（关闭 2 条）

- `config/pick_place_real.yaml` / `config/unload_real.yaml` 顶部加 **DEPRECATED**（旧位姿仅参考、不得 `--config`）。
- `scripts/run_pick_and_place.py` docstring 的 `--config config/pick_place_real.yaml` 示例改为 `runtime/effective_load_efficient.yaml`（由 run_task 生成）。
- `unload_real.yaml` 的旧 `slot_origin`(y 0.181709) 随之关闭：文件已弃用，且其速度 0.05>0.03 会被配置校验直接拒绝。
- 验证：check_docs PASS；台账该 2 条移入「九、已扫清」。

## 23:05 批次十二：速度静默夹紧 → 可见

- `scripts/run_pick_and_place.py`：`pre_grasp`/`grasp` 取 `min(velocity,0.02/0.01)` 时用 `warn` 打印 `config → 实际`；修正 sim `--max-joint-speed 0.30` 的注释（执行器 `HARD_MAX=0.20` 会夹到 0.20）。
- `scripts/move_tcp_linear.py`：`velocity=min(velocity,0.03)` 前记录输入，被夹时打印 `请求 → 实际`。
- 不改运动目标（仅日志/注释）；17 项测试 + check_docs PASS。剩余：dry-run 仍打 config、chunks>=4 未提示。

## 23:15 批次十三：旧手搭世界 launch 弃用

- `src/cs625_bringup/launch/sim_task_scene.launch.py` 文档头加 **DEPRECATED**（旧手搭世界 `cs625_insertion_scene.sdf`；新流程用 `sim_cell.launch.py` 的 1:1 生成场景）。
- 澄清 `cs625_task_scene.yaml` **不弃用**：它仍是抓取几何（contact_face/arm_span）权威，被 `grasp_template`/contract 使用；"两套场景"是不同用途。
- 台账该条更新：旧世界 launch 已标弃用；**剩余** `apply_real_cell_scene`(启动发桌台) 与 `apply_environment_collision`(运行时发桌台) 可能重复发布桌面碰撞体、生成文件曾手改——待定唯一发布者。
- 验证：`contract_checks` Phase 0–6 PASS；`check_docs` PASS。

## 23:25 批次十四：桌面碰撞重复发布——确认为真

- 只读核实（未改代码）：`apply_real_cell_scene`（启动，`start_real_stack.sh:257 --include-tables`）发 `real_cell_<table>` / `real_cell_slot_fixture` / `real_cell_shielding_module`；`apply_environment_collision`（运行时 `ensure_workpiece_collision`，pre_grasp 触发）发 `env_voxel_*`。
- **两者 id 前缀不同、都发桌台/夹具 ⇒ 同一物理桌台被两个不同 id 的碰撞盒覆盖 = 重复碰撞对象**（违反"同一碰撞对象不由两个发布者发"的精神）。
- 建议（待所有者点头）：启动侧保留桌台/夹具；运行时 `apply_environment_collision` 只发实测工件。未改，避免动碰撞链。
- 台账该条已更新证据。

## 23:35 批次十五：TCP 副本收尾（关闭该条）

- `scripts/capture_dataset.py` 的 `T_FLANGE_TCP` 经核实是**死常量**（全文件仅定义、无使用）→ 删除，减少一份 TCP 副本。
- 结合前轮"相机内参归一"，该条收口：剩余副本在**冻结示教脚本** `teaching/*`（按冻结规则不改）与 `tcp_to_camera.json` 的 `T_flange_tcp`（手眼记录，合理）。
- 验证：capture_dataset 语法 OK、无 `T_FLANGE_TCP` 残留（仅旧 pyc）；check_docs PASS。

## 23:45 批次十六：桌台 xy 不一致——按所有者关闭

- 所有者 2026-12-19：桌子碰撞体已固定、不再重生成 → **当前场景 `cs625_real_cell_scene.yaml` 为权威**；`config/cell_tables.yaml` 仅在重生成时作近似边界输入。
- 在 `cell_tables.yaml` 头注明"如需重生成先确认边界"（本表 xy 可能与现场景不同）。
- 台账该条关闭（不重生成、不手改）。验证：check_docs PASS。

## 23:55 批次十七：首个案例（抓取位姿三套）彻底闭环

- `scripts/grasp_from_measurement.py` 加**非权威声明**：唯一权威是 `common.yaml` 的 `grasp_in_workpiece_frame`；旧 `PART_POINT/REFERENCE_*` 仅历史常数、不在运行链路、不得据此改配置（不删以免破坏溯源）。
- 三套定义收敛：`grasp_q` 已撤回(从上方往下) + 一致性测试锁 + legacy 工具标非权威。台账该条 `[x]` 移入「九」。
- 验证：`test_grasp_pose_consistency` 3 passed；check_docs PASS；台账 已扫清 20 / 待解决 3 / 待确认 1。

## 23:59 收口（第 20 轮 · 阶段总结）

- **全量回归绿灯**：`pytest test/` **629 passed**；`contract_checks` Phase 0–6 **PASS**；`check_docs` **ALL PASSED**。
- **台账**：24 条发现中 **已扫清 20 / 待解决 3 / 待确认 1**。
- **目标点名的四件事全部达成**：① 制度落地（QUESTIONS + question_week + check_docs 校验 + AGENTS/agent_memory 硬规则）；② 5 路只读审计 + 抽样交叉验证；③ 抓取位姿三套→单一权威（从上方往下，撤回 grasp_q，一致性测试锁，legacy 工具标非权威）；④ 效率模式默认跳过环境模型拍摄(model:*)、保留碰撞体发布。
- **剩余 4 条（均需所有者决策/设计，非"能做未做"）**：
  1. `place` 旧标定 → 需定 A(放到工件桌某位)/B(插回插槽)；
  2. 桌面碰撞重复发布（真问题）→ 需定"启动侧留桌台/夹具、运行时只发工件"是否可行；
  3. `/active_localization/state`·`/motion/status` 唯一发布者 → 设计取舍；
  4. `fused_cloud`/`localization_quality` producer → 需 NBV 接入/设计。
- 态度：这 4 条一条都不能"不猜、不动运动/碰撞链"地自动收尾，故**不谎报完成**，如实留给所有者拍板。

## 00:10 批次十八：place 改为"放回上次记录的工件桌抓取位"

- 所有者澄清：place = 取出后放回**上次记录的工件桌抓取位**（不是我之前误写的"插回插槽"）；`run_unload` 的 D7 注释原本就是 "approach the original table pose"。
- 改 `scripts/run_pick_and_place.py` `run_unload`：新增 `place_targets()`，用 `meas=measured_box_pose(workpiece_measurement)` × `grasp_in_workpiece_frame` 推导 place 抓取位/姿态/预抓取位（与 load 的 `grip_targets` 同一套）；D6b/D7a/D7b/D9 全改用推导值；`place_*` 仅作"无记录测量"兜底。
- 验证：语法 OK；全量 `pytest` **629 passed**；check_docs PASS。**尚未** plan-only/真机验证（需在有记录的工件桌测量时）。
- 说明：`place_grasp_q` 旧值仍在 config 作兜底，待 plan-only/真机验证后再决定是否彻底删。

## 00:20 批次十九：state/status 唯一发布者——出方案

- 摸清发布/订阅：`/active_localization/state` **全仓无订阅者**，3 个发布者（`reachability_filter` volatile、`baseline_selector`、`sim_episode_coordinator` transient_local）；`/motion/status` 仿真仅 `reachability_filter` 发、**真机 `real_preflight`+`real_readiness_monitor` 两处重复发**；订阅者=coordinator、point_cloud_relay。
- 方案（登记 QUESTIONS，待所有者点头）：① state 只由 `sim_episode_coordinator` 发，另两处停发（无订阅者、低风险）；② `/motion/status` 真机由 `real_readiness_monitor` 独占、`real_preflight` 改 `/motion/preflight_status`；③ `localization_quality`/`fused_cloud` 属仿真 NBV 层，建 NBV 时补 producer。
- 未改代码（等点头），check_docs PASS。

## 00:35 批次二十：碰撞——保留运行时发布（澄清名实不符）

- 触发：所有者问"删运行时碰撞会不会有工件/插槽/桌碰撞"。
- 复核代码证据：`apply_environment_collision.py` docstring 明写它发的是 **桌面表带(table-surface bands)**、"workpiece deliberately NOT published"；即 `ensure_workpiece_collision` **名实不符**（名字说工件，实际发桌面体素）。
- 真·工件碰撞保护是三层：① `run_pick_and_place.sync_attached_workpiece` → `scene_attach_workpiece.py --attach`（工件挂 attached object，docstring：不挂则 J4 扫插槽看不到，2026-12-15 剐蹭）；② `check_carried_clearance.py`（attached mesh_pose 不可靠，几何法把 carried 盒与场景桌/插槽体含 `env_voxel_*` 比对）；③ 启动侧 `apply_real_cell_scene` 的 `real_cell_*`。
- **决定（所有者）：保留运行时碰撞发布、不删**（重复的桌面体素被 clearance 检查当障碍参考用，安全优先）。此前"删调用"的补丁被自动 review 拒绝，结论一致：不删。
- 待办：`ensure_workpiece_collision` 改名/改注释（名实不符）。
- 验证：check_docs PASS。

## 00:45 批次二十一：修正 ensure_workpiece_collision 名实不符

- 改名 `ensure_workpiece_collision` → `ensure_environment_collision`（`run_pick_and_place.py`，含唯一调用点）。
- docstring/日志改为真实语义"桌面体素(env_voxel_)"，并注明工件碰撞由 attached object + `check_carried_clearance` 保护；**行为不变**（仍调 `apply_environment_collision`，保留发布）。
- 验证：语法 OK、无旧名残留（仅 docstring 说明出处）；全量 `pytest` **629 passed**；check_docs PASS。

## 00:55 批次二十二：关闭"生成文件/两套场景/旧世界/碰撞"条

- 子项全部处理：旧世界 `sim_task_scene.launch.py` 已 DEPRECATED；碰撞按所有者决定保留、`ensure_environment_collision` 名实已修；"两套场景"实为不同用途（抓取几何权威 vs 运行场景权威，不冲突）；生成文件手改为历史、后续靠"生成器owns+check_docs红线"（按规则不新增 --check）。
- 台账该条 `[x]` 移入「九」。现状：已扫清 21 / 待解决 3。
- 验证：check_docs PASS。

## 01:10 批次二十三：state 单一发布者（所有者授权执行）

- 移除 `reachability_filter`、`baseline_selector` 对 `/active_localization/state` 的发布（`_publish_state` 改为仅记 debug 日志、删发布者）；现**仅 `sim_episode_coordinator`** 发该话题。
- status：仿真侧本就单发（reachability_filter）；真机 `real_preflight` 一次性发 + `real_readiness_monitor`，但全仓与 RViz 面板均无 `/motion/status` 订阅者 → 保持现状、记录不改（避免动安全配置）。
- producers（localization_quality/fused_cloud）：属仿真 NBV 层，按所有者决定推迟到建 NBV 时补。
- 验证：语法 OK；全量 pytest **629 passed**；check_docs PASS。

## 01:20 批次二十四：place plan-only 试跑（环境不具备）

- `run_task.py --scope unload --mode efficient --world sim --plan-only`：MoveIt 服务在线（compute_ik/plan_kinematic_path 等），但运行时崩溃于 `run_pick_and_place.arm_positions(): RuntimeError: no /joint_states`。
- 判断：在线的是一套**部分仿真栈**（clock_bridge/sensor_adapter/sim_sensor_bridge/ft_page_ros），**没有完整机械臂 `/joint_states`**，非可跑的 CS625 仿真。
- 结论：place 推导**未能在此环境验证**；需完整 sim 栈（`sim_cell.launch.py`）或真机（owner 在场）。

## 01:30 批次二十五：复核更正 NBV 契约现状（换证据链）

- 换证据链复核发现 §7 旧结论过时：`localization_quality` **已有生产者** `localization_quality_estimator.py`（发 `/perception/localization_quality`）+ `LocalizationQuality.msg`，但**均未提交(`??`)、估计器未接入 launch** → 运行时不生效；`fused_cloud` 仍无 producer；`state` 已单一化（上轮）。
- 更正 `docs/reference/frames_and_topics.md §7` 与 QUESTIONS 该条。
- 结论：NBV 并非"没做"，而是**做了不少但未提交/未接入/未验证**——真正卡点是"接入+验证"，不是从零。
- 验证：check_docs PASS。

## 01:40 批次二十六：加"单一权威/名实一致"回归测试锁定

- 新增 `test/test_contract_single_source.py`（2 条）：
  ① 只允许 `sim_episode_coordinator.py` 用 `create_publisher(ActiveLocalizationState, ...)`（锁 state 唯一发布者）；
  ② `run_pick_and_place.py` 不得再有 `def`/调用 `ensure_workpiece_collision`，须为 `ensure_environment_collision`（锁名实一致）。
- 全量 `pytest` **631 passed**（原 629 + 2）；check_docs PASS。
- 目的：把已修的单一权威/名实一致固化，防回归（同 grasp 一致性测试思路）。

## 01:50 批次二十七：place plan-only 在完整仿真验证通过

- 自起干净 headless `sim_cell.launch.py`（先停残缺的 PID 1542602 组）：joint_state_broadcaster 激活、`/joint_states` 有发布、gz 在跑。
- `run_task.py --scope unload --mode efficient --world sim --plan-only`：全 38 相 plan-only 全 ok、15.3s、exit 0。
- 关键：`[d7_place_target] ok=True place=上次记录工件桌抓取位推导（grasp_in_workpiece_frame）`；D6b/D7a/D7b/D9 全 ok。place 推导链**验证通过（plan-only 仿真）**。

## 02:00 批次二十八：外援交接提示词（NBV + 力控）

- 所有者决定：仿真 NBV 与力控仿真均"卡住、需外援"。产出自包含交接提示词：
  `docs/plans/2026-12-19_HANDOFF_NBV_AND_FORCECONTROL_PROMPTS.md`（A=仿真 NBV 收尾、B=力控仿真、C=通用约束/验收）。
- 内容含：背景、现状（NBV 已有 msg/estimator/nbv_algorithm 未提交且未接入 launch）、要交付的验收标准、
  启动仿真栈命令、边界与安全红线、回报格式；并说明"反重力端若无仿真则产码+验证脚本，由本机验收"。
- 验证：check_docs PASS。

## 02:30 批次二十九：仿真器选择 + 抓取运动过程 brief

- 所有者问：NBV/力控该用 Gazebo 还是 MuJoCo；仿真能否复现真机抓取；要不要细化运动过程给外援。
- 结论写入 `docs/plans/2026-12-19_HANDOFF_SIM_REPRODUCTION_BRIEF.md`：
  · NBV→Gazebo/MoveIt（真机怪位姿=可达性/IK 问题，非仿真器；靠 reachability 硬约束解决）；
  · 外撑摩擦夹持+接触力→MuJoCo 更合适（接触/摩擦保真优于 Gazebo）；建议分而治之。
  · 夹爪现状：手指能撑到 292mm（commit 05dec14 实测各+26mm）；"撑住→抬升不脱座" Gazebo 从未跑成 → 完整抓取复现**尚未成立**，卡在摩擦夹持物理。
  · 写出 load 13 相 + unload D 系列完整运动过程（位姿/夹爪/外撑行程 26mm）。
- 外援提示词已回填指向 brief。验证：check_docs PASS。

## 02:55 批次三十：质量口径/机理/slot_origin 复核更正（所有者逐条确认）

- 工件=9.85 kg；带件=16.26 kg（工件9.85+末端5.897+六维力传感器0.360+上法兰0.152）；六维力159.5 N仅反映传感器下方（工件+末端）。据此把手册/代码里"16.26 kg 工件"改为"带件"（保留数字），scene_attach 描述工件用 9.85；我上轮"16.26→9.85"的错误改动已还原。
- 夹持机理更正为"外撑撑住扶手内跨 + 重力承托(form closure)，摩擦仅抗滑/抗转余量"（非纯摩擦）。
- `real_cell.md` 的 `slot_origin` 改为以 `common.yaml`（1.257020,0.150470,0.444630）为准，旧 RVS 值标弃用。
- 验证：check_docs PASS；语法 OK。

## 03:10 批次三十一：交接 brief 定稿（补 决策门/验收判据/阈值）

- 在 `docs/plans/2026-12-19_HANDOFF_SIM_REPRODUCTION_BRIEF.md` 增 §8：决策门（MuJoCo 最小 spike 先证"撑住抬升不脱"再扩整臂）、可量化验收判据（抬升位移<1mm/转<0.5°、插入力超限0次、NBV reachability违规=0 等）、技术选型与权威阈值（关节限位±110/−135~15/−160~−45/±160、速度0.10/0.20/0.02、段≤25°/0.44rad、腕±150/相对≤45°/J4±120、goal_joint_tolerance 0.002）、交付物。
- 可行性结论：补强后 Part A(NBV) 可做；Part B(抓取/力控) 仍需 MuJoCo + 最小 spike，Gazebo 不承诺复现。
- 验证：check_docs PASS。

## 03:20 批次三十二：brief 仿真限值口径（完全放开，真机逐步放开）

- 所有者 2026-12-20：**仿真里完全放开**这些限制（关节限位、速度、腕相对≤45°、单次计划单关节行程25°分段 全部放开；硬性保留"完全连续+流畅"+碰撞+可达性）；**真机现阶段仍严格、后续逐步放开**（每步另行确认），仿真解上真机前按当时真机限值复筛。
- 已更新 `docs/plans/2026-12-19_HANDOFF_SIM_REPRODUCTION_BRIEF.md` §8.3。验证：check_docs PASS。
