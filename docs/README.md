# CS625 视触融合精密装配 — 文档导航

> 更新：**2026-12-20**。本页是**唯一入口**，其余文档按"现在有效 / 历史归档"分区。
> 旧文档一律保留在 `archive/`，只读，不再维护。

---

## 一句话状态

```text
硬件：Elite CS625 真机（J4 抱闸已修复）+ 图漾 PS800-E1 + KWR75D 六维力 + 2026-12-05 新夹爪（均已装机完成手眼 0.50 mm 与重力补偿标定）
主线：效率模式（run_task.py --mode efficient + run_pick_and_place.py + load_efficient.yaml）+ 统一 MuJoCo 4.1 仿真（sim_mujoco/）+ C++17 实时核心与统一 Web 控制台（见 2026-12-20 总方案）
归档/停用：示教模式（scripts/teaching/*、SafeTab、RVS 链路）与六模式（safe / cs625_ui.py / cs625_rviz_panel）已停用不再迭代；Gazebo 退居接口兼容回归
验证基线：动态校验命令见文末（不再在导航页手写易过期计数）
```

---

## 下次开工先看

| 文档 | 用途 |
|---|---|
| [`plans/2026-12-20_PLAN_MASTER_REFACTOR_MUJOCO_CPP_HMI.md`](plans/2026-12-20_PLAN_MASTER_REFACTOR_MUJOCO_CPP_HMI.md) | **六阶段总实施方案（现行权威）**：深度重构 → MuJoCo 抓取/力控/拖拽 → 双相机 NBV → C++17 实时核与数字孪生 → 统一 Web 工业控制台 → 5.5 节选做 RL |
| [`plans/2026-12-20_SPEC_UNIFIED_MUJOCO_SIM_AND_REAL_TRANSFER.md`](plans/2026-12-20_SPEC_UNIFIED_MUJOCO_SIM_AND_REAL_TRANSFER.md) | **统一仿真与真机迁移权威规格（现行）**：取代 2026-12-19 三份冲突交接文档 |
| [`reference/real_transfer_and_speedup_guide.md`](reference/real_transfer_and_speedup_guide.md) | **真机迁移、实时监测与效率提速操作手册**：C++17 节点、MuJoCo 数字孪生、Web HMI `:7800`、阶梯提速与空载拖拽上机规程 |
| [`decisions/ADR-006-efficiency-mainline-and-single-authority.md`](decisions/ADR-006-efficiency-mainline-and-single-authority.md) | **架构决策**：效率唯一主线与单一权威源 |
| [`plans/2026-11-29_THESIS_OUTLINE_V2_REVISED.md`](plans/2026-11-29_THESIS_OUTLINE_V2_REVISED.md) | **大论文纲要 V2 修订版（现行）**：6 章学术骨架与实验矩阵 |
| [`plans/2026-12_PLAN_FORCE_CONTROL_INSERTION.md`](plans/2026-12_PLAN_FORCE_CONTROL_INSERTION.md) | **12 月力控计划**：P1 力控路径与 P2 A/B 配对对照 |
| [`plans/2026-12_PLAN_CH3_VISION_DATA.md`](plans/2026-12_PLAN_CH3_VISION_DATA.md) | **第 3 章视觉数据协议**：D1/D2/D3/D4 采集清单 |

## 先看这几份（按顺序）

| 顺序 | 文档 | 什么时候看 |
|---|---|---|
| 1 | [`TODO.md`](TODO.md) | **当前周待办（唯一入口）**：开工先看、完成即勾；每周 `scripts/todo_week.py --rollover` 归档到 `todos/` |
| 2 | [`QUESTIONS.md`](QUESTIONS.md) | **问题台账（唯一入口）**：口径冲突／数据打架／命令不清，逐条登记并扫清 |
| 3 | [`agent_memory.md`](agent_memory.md) | **每次开工必读**：硬规则、当前权威值、安全红线（≤300 行；历史条目见 [`agent_memory_history.md`](agent_memory_history.md)） |
| 4 | [`reference/safety_zones_and_gates.md`](reference/safety_zones_and_gates.md) | **安全区间与闸门总表**：关节绝对限位、速度档位、作业分区、力矩看门狗与恢复步骤 |
| 5 | [`reference/flange_interface.md`](reference/flange_interface.md) | **末端法兰接口规范**：法兰坐标系、KWR75 接口与机械约束 |
| 6 | [`reference/post_upgrade_inputs.md`](reference/post_upgrade_inputs.md) | **改装后硬件几何与质量口径**：TCP `(-30.5,0,99.5)`、旋转枢轴 `(-46,0,375.5)`、9.85/16.26 kg |
| 7 | [`reference/insertion_craft_to_force_control.md`](reference/insertion_craft_to_force_control.md) | **插入工艺 → 力控映射**：手册第 23 条六条经验与 444.6 mm 边转边插判据 |
| 8 | [`reference/pose_conventions.md`](reference/pose_conventions.md) | **坐标系与手眼口径**：相机彩色/深度光学系与对象系约定 |
| 9 | [`reference/architecture_current.md`](reference/architecture_current.md) | 代码分层、12 个 ROS 2 包边界与文档分工（[`reference/doc_governance.md`](reference/doc_governance.md)） |
| 10 | [`manuals/2026-11-03_MANUAL_REAL_MACHINE_EXPERIENCE.md`](manuals/2026-11-03_MANUAL_REAL_MACHINE_EXPERIENCE.md) | **上真机前**：实机经验与事故预防手册 |
| 11 | [`manuals/debug/README.md`](manuals/debug/README.md) | **看不到数据时**：相机/ROS 图速查命令 |
| 12 | [`reference/robot_status_codes.md`](reference/robot_status_codes.md) | **机器人不动时**：safety_mode / robot_mode 状态码与处置顺序 |
| 13 | [`reference/real_cell.md`](reference/real_cell.md) | 真机工位、就绪检查与网络排障 |
| 14 | [`reference/data_map.md`](reference/data_map.md) | 测量/实验归档路径（`python3 scripts/data_report.py`） |
| 15 | [`literature/RESEARCH_GAPS.md`](literature/RESEARCH_GAPS.md) | 文献空白与论文创新增量 |
| 16 | [`reference/paper_data_pure_vision_index.md`](reference/paper_data_pure_vision_index.md) | 纯视觉基线数据总索引（含 [方法](reference/paper_data_pure_vision_method.md)） |

---

## 目录结构

```text
docs/
├── README.md               ← 本页
├── agent_memory.md         ← 当前权威值 + 硬规则（精简版，开工必读）
├── agent_memory_history.md ← 历史条目存档（只读溯源，不必每轮读）
├── QUESTIONS.md            ← 问题台账（口径冲突/待扫清，每周滚动）
├── reference/              ← 现在有效的技术参考（常用列于上方，不再手工维护计数）
│   ├── doc_governance.md            文档分工、写入边界与归档规范
│   ├── architecture_current.md      架构 + 12 包现状 + 主线边界
│   ├── experiment_metrics.md        实验指标体系
│   ├── real_cell.md                 真机工位 + 就绪检查 + 网络排障
│   ├── real_transfer_and_speedup_guide.md 真机迁移、C++17 节点、数字孪生、HMI 与提速手册
│   ├── simulation.md                仿真环境说明（历史 Gazebo 说明与 MuJoCo 切换记录）
│   ├── pose_conventions.md          相机系/对象系/内参/模板单位
│   ├── robot_status_codes.md        safety_mode / robot_mode 取值与处置
│   ├── frames_and_topics.md         TF 链与话题契约
│   └── task_pose_derivation.md      任务位姿推导（插槽/插入链）
├── manuals/                ← 实机经验手册 + debug/ 调试命令分册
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
python3 -m cs625_hmi.server --port 7800
```

每步按需分阶段执行，配置单一权威源位于 `config/tasks/common.yaml` 与 `config/tasks/load_efficient.yaml`。
每次运行自动记录至 `runtime/experiments/<时间戳>/`（归档到 `~/cs625_experiment_archive`）。

### 已冻结路径（不再修改）

- **示教模式**：`scripts/resume_teaching.sh` / `scripts/teaching/teaching_debug.py` / `teaching_sequence.py`（底层使用 RVS，不再改代码）。
- **历史旧 UI**：原 5 套分裂界面已归档至 `docs/archive/2026-12-20-legacy-uis/`，`src/cs625_rviz_panel/` 仅保留包边界，不再作为入口。

---

## VS Code 任务（以 `.vscode/tasks.json` 为唯一权威，共 10 项高频分组；低频维护位姿收归 Web 控制台「夹爪与维护」页）

| 分组 | 任务名称 | 说明 |
|---|---|---|
| `[真机]` | `[真机] 开工启动驱动栈` | 驱动栈 + MoveIt + 相机 + 四项健康检查（默认构建任务） |
| `[真机]` | `[真机] 收工关闭所有驱动` | 按顺序安全关闭驱动、相机与查看器 |
| `[真机]` | `[真机] 切回远程重挂` | `rehang_after_manual.py --apply --accept-drift`（示教器/手拖后重挂） |
| `[控制台]` | `[控制台] 启动统一 Web 控制台（仿真/真机共用 :7800）` | `cs625_hmi.server`（同页切换仿真/真机、实时三维视口、六轴力矩预警与 Studio :8766） |
| `[任务]` | `[任务] 效率主线配置检查（dry-run）` | `run_task.py --scope load --mode efficient --world real --dry-run` |
| `[任务]` | `[任务] 效率主线确认执行（真机）` | `run_task.py --scope load --mode efficient --world real --confirm` |
| `[任务]` | `[任务] 效率主线断点续跑` | `resume_task.sh`（读取 `runtime/run_task_resume.json`） |
| `[仿真]` | `[仿真] MuJoCo 端到端全流程离线基准` | `sim_mujoco/run_full_pipeline_demo.py` |
| `[工具]` | `[工具] DSH 启动/打开界面` | 复用或启动本地 DSH Web 实例 |
| `[开发]` | `[开发] 提交前离线全量自检` | `bash scripts/pre_commit_check.sh`（pytest + 文档 + 合同） |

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
scripts/sync_worklog.sh docs/worklogs/2026-12/<file>.md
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
