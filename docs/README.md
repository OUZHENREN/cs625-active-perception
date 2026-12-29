# CS625 视触融合精密装配 — 文档导航

> 更新：**2026-12-29**（里程碑收口：新版 220 ms 伺服滞后 `C_RL` 连续真机 `SEATED` `61.3–63.3 s`、全链路提效稳态 ~`127 s`、单进程无缝退槽回桌与空载 `30.0 N·m` 单源统一，同步落地大论文 V4 规范细纲与新脱敏双夹具重构蓝图）。本页是**唯一入口**，其余文档按「现行有效 / 历史只读归档」分区，旧文档一律保留在 `docs/archive/` 不再维护。

---

## 一句话状态

```text
硬件：Elite CS625 真机（J4 抱闸已修复）+ 图漾 PS800-E1 + KWR75D 六维力（12-26 零漂重校 0.947 N RMS）+ 2026-12-05 外撑夹爪 + 顶置 60 fps USB 全局相机（系统任务免 UAC 断电）
主线：效率模式（run_task.py --mode efficient + run_pick_and_place.py + load_efficient.yaml）+ MuJoCo 4.1 统一仿真（sim_mujoco/）+ C++17 实时执行/感知核 + 统一 Web 控制台（cs625_hmi/ :7800）
里程碑：12-28 跨 52 cm 摆位 4/4 `SEATED` + 全 220 ms 滞后 24 核 `C_RL` 重训（6 组配对 178/180 = 98.9%）；12-29 真机 `C_RL` 连续 `SEATED`（`61.30 s`，较 `B` 快 15.2%）、全链路提效稳态 ~127 s（现拍 2 组插槽 `14.3 s`、`pre_grasp 15.15 s`）、单进程无缝【一键退槽回桌撤爪】+ MoveIt 场景清零 + 空载力矩上限 `30.0 N·m` Python/C++17 单源收口（748+ 离线与真编译回归全绿）
停用归档：示教模式（scripts/teaching/*）、旧开环 unload 真机入口（已硬拦截）、历史旧 UI（docs/archive/2026-12-20-legacy-uis/）、7 份旧计划/V2 大纲（docs/archive/2026-12-27-superseded-plans/）
```

---

## 下次开工先看

| 文档 | 用途 |
|---|---|
| [`plans/2026-12-29_PLAN_THESIS_V4_BLUEPRINT_AND_FIGURES.md`](plans/2026-12-29_PLAN_THESIS_V4_BLUEPRINT_AND_FIGURES.md) | **大论文 V4 终版六章蓝图、规范术语与图表清册（现行最高权威）**：逐字锚定 93 篇 Zotero 硕博库、与杨非凡师兄论文差异矩阵、三层虚实实验方案与 46 图/14 表排布标准 |
| [`plans/2026-12-29_PLAN_SCENE_REFACTOR_TWO_FIXTURES_AND_LIGHT_BOX.md`](plans/2026-12-29_PLAN_SCENE_REFACTOR_TWO_FIXTURES_AND_LIGHT_BOX.md) | **新脱敏场景重构与双夹具初设蓝图（本周 SW 建模与加工依据）**：方案 A（绕 Y 轴分度侧插，含 `480–520 mm` IK 抬高纠偏）与方案 B（445 mm 竖立书架侧插）MuJoCo 全行程可达验证、暗色 4040 工件台、2–2.5 kg 轻壳体极简 BOM |
| [`plans/2026-12-28_PLAN_WEEKLY_EXPERIMENTS_PATENTS_AND_SCENE.md`](plans/2026-12-28_PLAN_WEEKLY_EXPERIMENTS_PATENTS_AND_SCENE.md) | **本周逐日硬排期（12-28～01-03）**：半天旧台 15 次重载基线 → 周四发白清顺老师 2 篇专利交底书 → 周六前新工装 SW 建模校核（1 月 6 日前发 CNC） |
| [`plans/2026-12-25_PLAN_THESIS_V3.md`](plans/2026-12-25_PLAN_THESIS_V3.md) | 大论文 V3 前序总计划与资产盘点（细节以 V4 终版蓝图为准） |
| [`plans/2026-12-25_PLAN_CAREER_ROADMAP.md`](plans/2026-12-25_PLAN_CAREER_ROADMAP.md) | **场景结构重构、灵巧手接力、求职定位与寒假 8 周基础补课路线** |
| [`plans/2026-12-20_PLAN_MASTER_REFACTOR_MUJOCO_CPP_HMI.md`](plans/2026-12-20_PLAN_MASTER_REFACTOR_MUJOCO_CPP_HMI.md) | **六阶段架构总重构蓝图（12-20～27 主体落地）** |
| [`plans/2026-12-20_SPEC_UNIFIED_MUJOCO_SIM_AND_REAL_TRANSFER.md`](plans/2026-12-20_SPEC_UNIFIED_MUJOCO_SIM_AND_REAL_TRANSFER.md) | **统一 MuJoCo 仿真与真机迁移规格** |
| [`plans/2026-12_PLAN_CH3_VISION_DATA.md`](plans/2026-12_PLAN_CH3_VISION_DATA.md) | **第 3 章视觉实验协议**：D1 留出 / D2 主动 NBV / D3 Gage R&R / D4 遮挡 |
| [`plans/2026-12_PLAN_FORCE_CONTROL_INSERTION.md`](plans/2026-12_PLAN_FORCE_CONTROL_INSERTION.md) | **第 5 章力控实验协议**：P1 稳定路径与 P2 A/B/`C_RL` 配对对照 |
| [`decisions/ADR-006-efficiency-mainline-and-single-authority.md`](decisions/ADR-006-efficiency-mainline-and-single-authority.md) | **架构决策**：效率唯一主线与单一权威源 |

## 常用权威参考（按需查阅）

| 顺序 | 文档 | 什么时候看 |
|---|---|---|
| 1 | [`TODO.md`](TODO.md) | **当前周唯一待办入口**（每周 `scripts/todo_week.py --rollover` 归档至 `todos/`） |
| 2 | [`QUESTIONS.md`](QUESTIONS.md) | **唯一口径冲突/待扫清台账**（每周 `scripts/question_week.py --rollover` 归档至 `questions/`） |
| 3 | [`agent_memory.md`](agent_memory.md) | **每次开工必读**：精简版唯一现行口径、安全红线与高频踩坑（历史见 [`agent_memory_history.md`](agent_memory_history.md)） |
| 4 | [`reference/milestones.md`](reference/milestones.md) | **里程碑总览**：M1 首次真机装入（10-22）与 M2 架构重构/视触力控/效率跃升（12-20～27） |
| 5 | [`reference/safety_zones_and_gates.md`](reference/safety_zones_and_gates.md) | **安全区间与闸门总表**：分层关节限位、速度/加速度档、物理防掉件与力矩看门狗 |
| 6 | [`reference/real_transfer_and_speedup_guide.md`](reference/real_transfer_and_speedup_guide.md) | **真机迁移、C++17 实时节点、数字孪生与提速操作手册** |
| 7 | [`reference/force_control_and_rl_training_guide.md`](reference/force_control_and_rl_training_guide.md) | **力控算法与强化学习训练原理及 18 维特征说明文档（入门与论文第 5 章对照）** |
| 8 | [`reference/architecture_current.md`](reference/architecture_current.md) | **现行架构与 12 包分工**（文档分工细则见 [`reference/doc_governance.md`](reference/doc_governance.md)） |
| 9 | [`reference/post_upgrade_inputs.md`](reference/post_upgrade_inputs.md) | **硬件几何与质量口径**：TCP `(-30.5,0,99.5)`、旋转枢轴 `(-46,0,375.5)`、9.85/16.26 kg |
| 10 | [`reference/pose_conventions.md`](reference/pose_conventions.md) | **坐标系与手眼口径**：彩色光学系 `0.50 mm` 手眼标定与对象系约定 |
| 11 | [`manuals/2026-11-03_MANUAL_REAL_MACHINE_EXPERIENCE.md`](manuals/2026-11-03_MANUAL_REAL_MACHINE_EXPERIENCE.md) | **上真机前必查**：108 条实机经验与事故预防手册（速查命令见 [`manuals/debug/README.md`](manuals/debug/README.md)） |
| 12 | [`reference/robot_status_codes.md`](reference/robot_status_codes.md) | **机器人不动时**：`safety_mode / robot_mode` 状态码与恢复顺序 |
| 13 | [`reference/real_cell.md`](reference/real_cell.md) | 真机工位、就绪检查与网络排障 |
| 14 | [`reference/data_map.md`](reference/data_map.md) | 测量/实验归档路径（`python3 scripts/data_report.py`） |
| 15 | [`literature/RESEARCH_GAPS.md`](literature/RESEARCH_GAPS.md) | 文献空白与论文创新增量 |

---

## 目录结构

```text
docs/
├── README.md               ← 本页（唯一导航）
├── agent_memory.md         ← 现行唯一权威口径与安全红线（开工必读）
├── agent_memory_history.md ← 10-21～12-26 历史条目只读存档
├── TODO.md / QUESTIONS.md  ← 当前周唯一待办与问题台账（归档于 todos/ 与 questions/）
├── plans/                  ← 现行活跃计划（V3 论文、下周排期、职业/结构规划、第3/5章协议 + 历史月度计划）
├── reference/              ← 现行技术参考（架构、安全总表、迁移手册、里程碑、手眼/坐标/数据索引）
├── manuals/                ← 实机经验手册（108 条）+ debug/ 速查
├── decisions/              ← 架构决策记录（ADR-001..ADR-006）
├── worklogs/YYYY-MM/       ← 按月分目录的工作日志（镜像至 Obsidian）
├── evidence/               ← 论文仿真/真机基准证据与 experiment_index.md
└── archive/                ← 只读历史归档（含 2026-12-27-superseded-plans/ 等）
```

---

## 常用命令

```bash
# 固定环境入口（任何 ROS 2 / Python 命令前必须先 source）
source scripts/source_dev_env.sh --full

# 动臂前体检
python3 scripts/control_health.py
python3 scripts/preflight_motion.py

# 启动统一 Web 工业控制台（:7800）
python3 -m cs625_hmi.server --source ros2 --port 7800

# 提交前四步全量自检（pyflakes + pytest + check_docs + contract_checks）
bash scripts/pre_commit_check.sh

# 工作日志同步至 Obsidian（支持置顶星标 --stars 0|1|2|3，写完同轮必跑）
scripts/sync_worklog.sh docs/worklogs/2026-12/<file>.md --stars 3
```
