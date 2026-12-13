# CS625 视触融合精密装配 — 文档导航

> 更新：**2026-12-05**。本页是**唯一入口**，其余文档按"现在有效 / 历史归档"分区。
> 旧文档一律保留在 `archive/`，只读，不再维护。

---

## 一句话状态

```text
硬件：Elite CS625 真机（J4 抱闸已修复）+ 图漾 PS800-E1 + KWR75D；新夹爪与双法兰已于 2026-12-05 下单（预计下周周中到货）
主线：效率模式（run_task.py + run_pick_and_place.py + load_efficient.yaml，面板只在 EfficiencyTab 改动）
冻结：示教模式（scripts/teaching/*、SafeTab、RVS 链路）、六模式（cs625_ui.py、cs625_rviz_panel）与纯视觉取出试凑实验均已冻结（新 TCP/URDF 已同步至双模式）
已完成：效率模式抓取链（0.01 mm 到位）、插入/转正位目视定案、纯视觉 47 段/15 有效任务基线重洗、第 3 章离线基线与采集桥、2026-12-05 新末端 URDF/6-STL 接入 + 示教/效率双模式全量同步 + 1:1 仿真 21 阶段 --plan-only 全通过 + 冗余归档、463 项离线单测
未完成：下周周中到货前力控 SIL 代码与台架零漂；到货后装机/新夹爪开合标定/手眼重标定/D1–D4/P1–P2（详见 docs/TODO.md）
```

---

## 下次开工先看

| 文档 | 用途 |
|---|---|
| [`worklogs/2026-12/2026-12-05_WORKLOG_URDF_UPGRADE_AND_SIM_DIAGNOSIS.md`](worklogs/2026-12/2026-12-05_WORKLOG_URDF_UPGRADE_AND_SIM_DIAGNOSIS.md) | **最新日志**：2026-12-05 新末端 URDF/6-STL 接入审计修复与 `sim_base` Gazebo 报错根因定位 |
| [`worklogs/2026-12/2026-12-01_WORKLOG_J4_POST_REPAIR_AND_A1.md`](worklogs/2026-12/2026-12-01_WORKLOG_J4_POST_REPAIR_AND_A1.md) | J4 探针、插入/转正定案、纯视觉 47 段重洗、第 3 章工具与晚间审计纠偏 |
| [`decisions/ADR-006-efficiency-mainline-and-single-authority.md`](decisions/ADR-006-efficiency-mainline-and-single-authority.md) | **最新架构决策**：效率唯一主线与冻结边界 |
| [`worklogs/2026-11/2026-11-13_HANDOFF_VISION_MILESTONE.md`](worklogs/2026-11/2026-11-13_HANDOFF_VISION_MILESTONE.md) | **视觉里程碑交接**：可用能力表与未完成项基线 |
| [`plans/2026-12_PLAN_FORCE_CONTROL_INSERTION.md`](plans/2026-12_PLAN_FORCE_CONTROL_INSERTION.md) | **本月做什么（12 月）**：KWR75 装机、P1 力控找路径与 P2 配对对照 |
| [`plans/2026-12_PLAN_CH3_VISION_DATA.md`](plans/2026-12_PLAN_CH3_VISION_DATA.md) | **第 3 章视觉数据协议**：D1/D2/D3 采集清单、工具缺口与 3.1 纠偏记录 |
| [`plans/2026-11-29_THESIS_OUTLINE_V2_REVISED.md`](plans/2026-11-29_THESIS_OUTLINE_V2_REVISED.md) | **大论文纲要 V2 修订版（现行）**：6 章学术骨架与十二月工时排期 |

## 先看这几份（按顺序）

| 顺序 | 文档 | 什么时候看 |
|---|---|---|
| 0a | [`TODO.md`](TODO.md) | **当前周待办（唯一入口）**：开工先看、完成即勾；每周 `scripts/todo_week.py --rollover` 归档到 `todos/` |
| 0b | [`plans/2026-11-29_THESIS_OUTLINE_V2_REVISED.md`](plans/2026-11-29_THESIS_OUTLINE_V2_REVISED.md) | **大论文纲要 V2 修订版（现行）**：收敛实验口径与十二月力控主线（原 [V2](plans/2026-11-26_THESIS_OUTLINE_V2.md) 保留作基线） |
| 0c | [`plans/2026-12_PLAN_FORCE_CONTROL_INSERTION.md`](plans/2026-12_PLAN_FORCE_CONTROL_INSERTION.md) | **12 月力控计划（现行）**：力控找可靠插入路径 + A/B 配对对照实验 |
| 0d | [`plans/2026-12_PLAN_CH3_VISION_DATA.md`](plans/2026-12_PLAN_CH3_VISION_DATA.md) | **第 3 章数据采集协议**：D1/D2/D3/D4 升级采集协议（含 [离线基线总表](reference/ch3_offline_baselines.md)） |
| 0b | [`reference/flange_interface.md`](reference/flange_interface.md) | **★ 末端法兰接口规范**：法兰坐标系（销孔在 −Y）、图纸尺寸、KWR75 接口、转接盘约束、M6 旋入深度红线 |
| 0c | [`plans/2026-12_PLAN_POST_RETROFIT_VALIDATION.md`](plans/2026-12_PLAN_POST_RETROFIT_VALIDATION.md) | **改装后收尾路线**：误差修复 → 传感器标定 → 手眼重标定 → 抓取与力控复验 |
| 0a | [`reference/safety_zones_and_gates.md`](reference/safety_zones_and_gates.md) | **★★ 安全区间与闸门总表**：9 道闸、4 个工作空间分区、速度四档、逃生开关、"我想做什么会被哪道闸拦"速查表 |
| 0e | [`reference/post_upgrade_inputs.md`](reference/post_upgrade_inputs.md) | **加装 KWR75 后的输入清单**：6 项阻塞输入（3D TCP+示教器同步 / 传感器位姿 / 新手眼 / URDF / 质量 / 相机安装侧） |
| 0f | [`plans/2026-11-26_PLAN_INSERTION_PROCESS.md`](plans/2026-11-26_PLAN_INSERTION_PROCESS.md) | **插入流程设计**（5 段：测量→接近→入口视觉→深插力觉→转正） |
| 0g | [`reference/pose_trust_hierarchy.md`](reference/pose_trust_hierarchy.md) | **位姿可信度层级**：观测输出（会话内可信）vs 参考位姿（会过期） |
| 0h | [`reference/slot_measurement_verdict.md`](reference/slot_measurement_verdict.md) | **插槽识别可用性判定**（同会话重复性 0.07 mm / 跨会话漂移 3.4 mm） |
| 0i | [`reference/insertion_craft_to_force_control.md`](reference/insertion_craft_to_force_control.md) | **插入工艺 → 力控实验设计**（手册第 23 条六条经验的力信号映射，第 5 章实验用） |
| 0j | [`literature/RESEARCH_GAPS.md`](literature/RESEARCH_GAPS.md) | **文献空白与我们的增量点**（手眼残差 / 接触误判率 / 停走节拍）——写论文直接用 |
| 0k | [`reference/paper_data_pure_vision_index.md`](reference/paper_data_pure_vision_index.md) | **纯视觉基线数据总索引**（47 段 / 15 有效完整任务；含 [方法](reference/paper_data_pure_vision_method.md)） |
| 0l | [`reference/senior_dataset_assessment.md`](reference/senior_dataset_assessment.md) | **师兄历史数据集评估**：纯视觉对照臂的时间/力矩数据可用性与限制 |
| 0m | [`reference/milestones.md`](reference/milestones.md) | **里程碑**：M1 = 2026-10-22 第一次完整跑通装入（24 个过程目录，无力矩） |
| 0n | [`reference/data_map.md`](reference/data_map.md) | **我有哪些数据、放在哪里、怎么读**——一条命令：`python3 scripts/data_report.py` |
| 1 | [`agent_memory.md`](agent_memory.md) | **每次开工先扫一遍**：硬规则、当前权威值、安全红线（≤300 行；历史条目见 [`agent_memory_history.md`](agent_memory_history.md)） |
| 2 | [`reference/architecture_current.md`](reference/architecture_current.md) | 想知道代码怎么分层、12 个包现状与效率/冻结边界 |
| 3 | [`manuals/2026-11-03_MANUAL_REAL_MACHINE_EXPERIENCE.md`](manuals/2026-11-03_MANUAL_REAL_MACHINE_EXPERIENCE.md) | **上真机前**：89 条实机经验（含装配工艺、断联排障、效率模式抓取与插入链、安全看门狗） |
| 4 | [`reference/experiment_metrics.md`](reference/experiment_metrics.md) | 要做实验、要出数据之前 |
| 5 | [`reference/real_cell.md`](reference/real_cell.md) | 换场地、网络异常、开工就绪检查 |
| 6 | [`manuals/debug/README.md`](manuals/debug/README.md) | **看不到数据时**：相机/ROS 图的常用调试命令，正常输出与失败含义 |
| 7 | [`reference/pose_conventions.md`](reference/pose_conventions.md) | **动位姿之前**：相机系/对象系/内参分辨率/模板单位与原点，全部带实测证据 |
| 8 | [`reference/robot_status_codes.md`](reference/robot_status_codes.md) | **机器人不动时**：safety_mode / robot_mode 全部取值、常见组合与处置顺序 |

---

## 目录结构

```text
docs/
├── README.md               ← 本页
├── agent_memory.md         ← 当前权威值 + 硬规则（精简版，开工必读）
├── agent_memory_history.md ← 历史条目存档（只读溯源，不必每轮读）
├── reference/              ← 现在有效的技术参考（17 份，常用 8 份列在这里）
│   ├── architecture_current.md      架构 + 12 包诚实现状 + 主线/冻结边界
│   ├── experiment_metrics.md        六类 18 项指标体系
│   ├── real_cell.md                 真机工位 + 就绪检查 + 网络排障
│   ├── simulation.md                仿真环境（总述/场景生成/保真度）
│   ├── pose_conventions.md          相机系/对象系/内参/模板单位（§4.1 手眼已验明）
│   ├── robot_status_codes.md        safety_mode / robot_mode 取值与处置
│   ├── frames_and_topics.md         TF 链与话题契约
│   ├── task_pose_derivation.md      任务位姿推导（插槽/插入链）
│   └── 其余：interfaces / dependencies / project_layout / file_viewer 等
├── manuals/                ← 实机经验手册（89 条）+ debug/ 调试命令分册
├── plans/                  ← 月度计划（YYYY-MM.md，一个月一份；旧月份不重写）
├── decisions/              ← ADR（含 ADR-005 历史记录、ADR-006 效率单一主线）
├── worklogs/               ← 工作日志，按月份分目录
│   ├── 2026-08/  2026-09/  2026-10/  2026-11/  2026-12/
├── evidence/               ← 实验证据（P7 的 129 项已于 11-13 随 P7 归档；
│                              现留 P4 矩阵 + 视频出处图，不整理）
└── archive/                ← 历史归档（只读）
    ├── 2026-11-07-pre-reorg/   11-07 文档重整前的原件 + MANIFEST
    ├── 2026-10-24-pre-six-modes/  六模式之前的阶段性文档
    └── 2026-11-13-p7-nbv-legacy-code/  P7 旧仿真流水线（代码 + 运行证据 + YCB 资产）
```

---

## 效率模式主线与冻结说明（ADR-006）

### 效率模式（唯一活跃开发主线）

```bash
source scripts/source_dev_env.sh --full
python3 scripts/run_task.py --world real --mode efficient --scope load --phases <阶段列表>
# 或启动控制面板（只在 EfficiencyTab 效率页更新与下发）：
python3 scripts/cs625_panel.py
```

每步按需分阶段执行，配置单一权威源位于 `config/tasks/common.yaml` 与 `config/tasks/load_efficient.yaml`。
每次运行自动记录至 `runtime/experiments/<时间戳>/`（归档到 `~/cs625_experiment_archive`）。

### 已冻结路径（不再修改）

- **示教模式**：`scripts/resume_teaching.sh` / `scripts/teaching/teaching_debug.py` / `teaching_sequence.py` / `cs625_panel.py` `SafeTab`（底层使用 RVS，不再改代码）。
- **六模式**：`scripts/cs625_ui.py` / `src/cs625_rviz_panel/`（按 ADR-005 冻结保留，不再作为入口）。

---

## VS Code 任务（15 个）

| # | 任务 | 说明 |
|---|---|---|
| ① | 开工 · 真机 | 驱动栈 + MoveIt + 四项门 |
| ② | 安全模式 · 示教 | `resume_teaching.sh`（已冻结） |
| ③ | 效率模式 · 调试 | `teaching_debug.py --interactive`（旧示教调试外壳，已冻结） |
| ④ | `④ 面板 · 两模式（4K）` | `cs625_panel.py`（默认效率页，后续仅在 `EfficiencyTab` 改动；示教页已冻结） |
| ⑤ | 自检 · 离线 | pytest + 文档一致性 + 环境 |
| ⑥ | DSH · 启动/打开界面 | 复用已在跑的 dsh web 实例 |
| ⑦ | 相机 · 查看/换档 | `camera_view.py`（只碰相机，不碰机械臂/夹爪） |
| ⑧ | 收工 · 关闭所有驱动 | `stop_all_drivers.sh` |
| ⑨ | 提交前检查 · 三连 | `pre_commit_check.sh`（--fast 跳过 pytest） |
| ⑩ | 续跑 · 效率入口 | `resume_task.sh`（读 run_task_resume.json） |
| ⑪ | 回停车位姿 · J4 安全位 | `goto_park_pose.py --execute` |
| ⑫ | 记录停车位姿 | `goto_park_pose.py --record` |
| ⑬ | 回工件粗观测位 · 效率模式起点 | `goto_workpiece_coarse.py --execute` |
| ⑭ | 切回远程后：校正记忆 + 重挂为运动中（`rehang_after_manual.py`） | 示教器切本地 + 手拖过之后的必做动作（需时带 `--apply --accept-drift`） |
| ⑮ | 到插槽精观测位 · 示教 S0（`goto_slot_fine.py`，安全区间内不分段） | 粗→精观测换位 |

---

## 常用命令

```bash
# 环境（任何 ROS 命令前必须先 source）
source scripts/source_dev_env.sh --full

# 动臂前的四项门
python3 scripts/control_health.py
python3 scripts/preflight_motion.py

# 离线测试与文档一致性
python3 -m pytest test/ -q
python3 scripts/check_docs.py

# 工作日志同步到 Obsidian（写完后必须做）
scripts/sync_worklog.sh docs/worklogs/2026-11/<file>.md
```

---

## 文档规则

1. **只追加、不覆盖**：`agent_memory.md`（当前规则）与手册只增条目、不改历史结论；
   历史条目已移入 `agent_memory_history.md`，新增条目仍写在 `agent_memory.md`。
2. **归档要批准**：把文档移进 `archive/` 属于所有者决策，需明确同意；本次重整已获批准。
3. **计划逐月一份**：`plans/` 下文件名就是月份（`YYYY-MM.md`），当月方案只写当月文件；
   旧月份文件不重写、不覆盖（2026-11-08 所有者决定，见 `docs/plans/2026-10.md` 头部）。
4. **新日期取代旧日期**：新版另起日期文件名，不覆盖旧版。
5. **实验数据不动**：`evidence/` 与 `runtime/` 下的实验产物一律不整理、不删除。
6. **文档也要自检**：`scripts/check_docs.py` 会检查章节编号、索引一致性、路径与提交哈希。
