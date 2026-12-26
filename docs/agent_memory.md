# Agent Memory（精简版：每次开工必读的当前权威值 + 硬规则）

本文件只保留**每次开工都要看**的当前权威值与硬规则。2026-10-21 至 2026-11-13 的
历史条目、一次性调试流水与事故复盘，已按"只追加、不改历史条目"的约定原样存档到
`docs/agent_memory_history.md`（只读溯源，不必每轮读；两份文件冲突时以本文为准）。

- 正文全部提取自 2026-11-13 版原文（原 §1–§139），只做摘取与重排，没有新编
  规则和数值；每个数字都能在原文件对应小节里查到。
- 需要看某条旧结论的完整上下文、事故经过或旧口径写法时，按小节编号去 history 里查，
  原编号与标题保持不变。
最后更新：2026-12-26


## 夹爪跨距口径（所有者 2026-12-19 定案）

- **工件扶手内跨 244.0 mm**；夹爪**闭合 240.0 mm**（进槽 **4 mm 间隙**，每侧 2 mm）→ **撑住/指令跨距 292.0 mm**（每侧 26 mm，指令 52 mm / 2）；关节可动 **0–30 mm/侧**。
- 旧的 246.57 / 1.285 / 3.285 / 8.425 全部作废，已归档 `docs/archive/2026-12-19-stale-grasp-spans.md`，**不得再作为任何计算输入**。

## 任务模式（所有者 2026-12-19 定）

- **今后一律用 `--mode efficient`**（效率模式）：真机、仿真都是。`safe`/示教模式已冻结，只在复现历史问题时才用。
- 效率模式 = 每相一段、无 dwell；`safe` 模式的多段+停顿是"涩、慢"的原因。

## 操作前先确认（所有者 2026-12-19 定，优先级最高）

**任何不确定的东西，都必须先向所有者明确提出并得到确认，然后才执行。**
不许自己假设、不许"先做了再说"、不许用近似口径蒙混过关。

具体要求：
1. 动手前先自查"我这条结论有哪些不明确的地方"，把**具体问题**列出来问，一次只问一个。
2. 涉及几何/尺寸/机构/参数（跨距、行程、装配基准、位姿、量程）时，**先量或先读权威源**；
   量不出或读不到，就问，不要推。
3. 同一个数在不同文件里不一致时，先报告冲突并确认哪个是当前口径，再改代码。
4. 汇报时明确区分"已实测/已读权威源"与"尚不确定"，后者必须标注并列入待确认。

## 1. 铁律 / 工作方式

原 §1 的规则（全部照旧）：

- 先 plan-only，确认后再执行。
- 不跑 100% 速度；低速、分段、每段看 feedback/TCP。
- 急停后人工确认安全，再恢复；不自动续跑。
- 不用未文档化的 raw TCP 运动；能用官方/师兄接口就用。
- 保留有意的 120 mm pre-grasp 偏移。
- 装配动作（抓取、插入、取出）：以 `execute_assembly_chunks.py` 非白名单 `MAX_JOINT_SPEED_RAD_S = 0.10` rad/s、默认安全换位上限 `HARD_MAX_JOINT_SPEED_RAD_S = 0.20` rad/s（带件搬运 C++17 同样硬锁 `≤ 0.20 rad/s` / 加速度 `≤ 0.20 rad/s²`；空载手动提速 `0.30 rad/s` 须显式 `--allow-fast-unloaded` 或控制台切档），预抓取单条轨迹连续三段减速 `0.20 → 0.10 → 0.045 rad/s`，插入段走 125 Hz 导纳连续滞后预算（空域 28 / 入口 18 / 槽内 6 mm/s 遇阻平滑降速）；`--time-scale` 自 2026-11-20 起不再叠加到速度。
- 效率模式已取消自由空间 25° 强制拆段，保留 `MAX_JOINT_DELTA_RAD = 0.44` rad 作为非白名单防飞车保护；自由空间直飞前必须经过双引擎自碰撞（SRDF + MuJoCo + C++17 20 点 FK 间隙 `≥ 20 mm`）与静/动障碍校验。
- 现场执行与离线重构严格隔离（`AGENTS.md` §2-8）：连着真机只做执行、观测、止损与记录，跨文件大修一律回到离线主对话完整验证后再上真机。

所有者工作方式要求（原 §4，2026-11-04，必须遵守）：

- **所有者工作方式要求（2026-11-04，必须遵守）**：所有者明确指出"需要改代码"的漏洞，
  当轮就要顺手修掉并提交，不要记到待办里延后——延后必然遗忘，且会让所有者重复提同一条。
  已经因此重复过的例子：预抓取竖直接近（只手工做过、没写进代码）、抓取段速度过快、
  抓取位到位容差过松、门检失败不纠偏。凡是"质量标准"类要求（速度、容差、核验），
  都要同时写进本文件或 manuals 手册，避免只存在于代码注释里。

## 1.5 2026-11-20 新增的两条铁律

```text
① 运动脚本不得有"重新武装机器人"的副作用
   执行器曾经在 NO_MOTION 时自动重发 external_control，导致控制器回放旧目标、
   机械臂全速冲出去两次（一次跳 240 mm，一次 J6 越过 ±150° 被急停）。
   现在执行器只报告，不恢复；恢复必须由所有者确认臂位后手工执行。

② 下运动指令前先确认系统时钟稳定
   WSL 时钟曾反复倒退最多 5.5 秒，控制器按时间戳推进轨迹 → 中途停住"等时间追上"
   → 表现为卡顿、越界、以及测量结果随机变差（帧配对靠时间戳）。
   检查：dmesg | grep -c "Time jumped backwards" 不增长；30 秒探针最大倒退 0 ms。
   WSL 里只保留 Hyper-V 主机同步：sudo systemctl disable --now systemd-timesyncd
   详见手册第 36、37 条。
```

## 2. 安全红线（原 §132–§138 的核心；事故经过与原文见 history）

> 事故代价（原 §135 开头）：夹爪与机械臂碰撞导致 J4 轴信号中断、机器人无法重启；
> 另一次夹爪撞到机械臂本体，机器人进入 safety_mode=9(FAULT) / robot_mode=3(POWER_OFF)。
> 这不是"一次失败的规划"，是可能损坏设备、危及人员的事故。

**① 抓取前看自碰撞，抓取后看附着工件（原 §132）**

- 未抓取到工件之前：TCP 基本不需要用来判断碰撞；这个阶段最容易碰撞的是**自碰撞**——
  夹爪的电机保护座末端与机械臂自身伸出的夹爪。
- 抓取到工件之后：主要考虑**附着在夹爪上的工件**会不会撞到环境/夹具；这时 TCP 才需要认真检查。
- 之前把"自碰撞"错记成抓取之后的风险，实际顺序相反。

**② 绝不为"让规划通过"而屏蔽碰撞信号（原 §134 / §135-1）**

- 任何接触对都不允许忽略；检查到接触就拒绝该轨迹，不管它看起来多像"邻接造成的假阳性"。
- 怀疑是模型邻接问题，正确做法是改 URDF/碰撞矩阵的 disable_collisions，而不是在运行时的
  检查里放过——前者是配置修正，后者是拿安全换通过率。
- 自碰撞多发生在：夹爪电机保护座末端 ↔ 机械臂本体、手腕大角度时的法兰 ↔ 前臂。

**③ 已接触不许动（原 §135-2）**

- 移动前必须先检查【当前状态本身】：`/check_state_validity` 若报告任何接触 →
  立刻停手并报告所有者，不得规划任何移动。
- 这次就是"当前状态已接触"被当成假阳性继续规划，才酿成碰撞。

**④ 禁止翻转构型（原 §133 / §139⑥）**

- 选 IK 解时不能只看"腕部变化最小"，必须看整条手臂的关节变化——取"离当前构型最近"的解。
- 明确拒绝：`|wrist_3| > 170°`；J2 过低且肘伸展 >100°；shoulder_lift 低于 5° 且 elbow
  大角度伸展（即"手臂横伸到桌面高度"这一类）。
- 任何大幅改变构型的移动（腕部 >45°、肩转变化 >30°、或整臂关节变化 >1.5 rad）：
  必须先打印 6 个目标关节角与预计轨迹时长，得到所有者明确同意后才执行。
- 一次运行中最多做 1 次"试探性移动"；失败即停，不得连续试错。
- 腕部接近 ±45°、手臂接近折叠、或 TCP 距离本体 <0.25 m 的构型，视为危险，执行前必须人工确认。

**⑤ 各关节分层安全区间（真机，2026-12-25 重构，单一权威 `config/tasks/common.yaml:safety_limits`）**

| 关节 | `loaded` 带载/常规区间 | `unloaded_observe` 空载观测区间 | 约束要点 |
|---|---|---|---|
| J1 肩转 | **−110° … +150°** | **−110° … +150°** | 非对称放开 `+J1` 覆盖木桌右侧 3/4 左区，插槽/后侧守死 `−110°` |
| J2 肩抬 | **−135° … +15°** | **−135° … +15°** | 严禁手臂横伸桌面高度 |
| J3 肘 | **−160° … −45°** | **−160° … −45°** | 严禁过度折叠或直伸奇异 |
| J4 腕1 | **−120° … +120°**（硬区 ±160°） | **−165° … +165°** | 配合 20 mm 实体自间隙硬校验 |
| J5 腕2 | **−120° … +120°**（带载防翻腕） | **−150° … +150°** | SRDF 已移除 `tool0↔wrist_1/2` 盲区 |
| J6 腕3 | **−160° … +160°** | **−165° … +165°** | `\|J6\|>170°` 禁止翻转以防绞线 |
| 双引擎自间隙 | **≥ 20.0 mm** | **≥ 20.0 mm** | MoveIt SRDF + MuJoCo + C++17 20 点 FK 三重拦阻 |

- 抓取前必须先向 MoveIt 注入实测木桌静态工件碰撞体 `real_cell_workpiece_static` 防侧扫；抓紧后改挂附着工件盒。任何移动前必须确认当前状态无接触、不在 60 s 急停冷却期内且通过四方负载对账。

**⑥ TCP 是虚拟点：空载约束工具实体前端（原 §4，2026-11-03）**

- **2026-12-19 更正（原条目用的是师兄旧工具的 353/207/146 mm 口径，已作废）**：
  当前法兰→TCP = **(-0.0305, 0, +0.0995) m ≈ 104.1 mm**；工具实体最前端约 **法兰 + 229.5 mm**
  （tool0 网格 z −7…+184.5 叠加 45 mm 传感器段）。两者差 ≈ **125 mm**，不再是 146 mm。
- 空载摆位/观测的约束对象是**工具实体前端**，不是 TCP；用 TCP 卡碰撞会白让出这段高度。
  已抓件时才按 TCP + 携带盒约束。

**⑦ 示教链历史持件速度上限（已冻结，仅示教链参考，原 §139②）**

- 示教链夹爪夹着工件时，巡航速度受 `CARRY_SPEED_CAP = 0.013` m/s 硬约束
  （代码在 `scripts/teaching/teaching_sequence.py:212`，已随示教模式冻结）。
- 示教链历史 SPEED 表：lift 0.012、transit/staging 0.013、pre_insert/withdraw 0.012，
  插入段 0.002，straighten 0.1；效率主线改由 `execute_assembly_chunks.py` + `load_efficient.yaml` 控制。

**⑧ 工件附近必须先抬升/后撤（原 §4，2026-11-05 险情）**

- 低高度时禁止"横向为主"的移动，必须先竖直抬到 `SAFE_HEIGHT_Z = 0.53` 或沿工具轴后撤。
- 关节空间直线不等于笛卡尔直线，关节插值会让末端走弧线并扫过工件；
  代码已用 `lift_before_lateral()` 强制，勿绕过。

## 3. 当前权威值（带出处）

| 项目 | 当前权威值 | 出处 |
|---|---|---|
| 插槽与插入位姿权威 | **预插入 / 插入 / 转正一律以当次实测 `slot_origin` 实时推导为准**（所有者 2026-12-20 最终拍板）；`config/tasks/common.yaml` 静态位姿仅作无当次实测兜底参考，不再硬复制旧坐标 | `config/tasks/common.yaml`、`scripts/run_pick_and_place.py`、`pose_trust_hierarchy.md` |
| 插入行程与枢轴 | 451.46 mm 纯 `−10°` 通道延伸线 / **ΔZ = 444.6 mm**（`pre_insert` 自 `insert` 沿 `−10°` 工具 Z 纯回退 `451.46 mm`，前 100 mm 空域 `5 mm/s` + 槽内 `3 mm/s` 6-DOF 双滚轮轴导纳 → 槽底绕独立枢轴 `(-46.0, 0.0, 375.5) mm` 转 `+10°` 至 `straighten`）；`INSERT_TOOL_X_BACKOFF_M = 0.0` | `config/tasks/common.yaml`、`scripts/run_pick_and_place.py`、`scripts/real_roller_admittance_insert.py` |
| 持件与插入限速 | 2026-12-26 现行安全档（经所有者确认）：空载感知（`observe:*`/`nbv:*`/`baseline`）默认 **`0.30 rad/s`**，带件搬运与抓取严格硬锁 **`≤ 0.20 rad/s`**（加速度 `≤ 0.20 rad/s²`，手动低速调试档 `0.05/0.10/0.15` 全阶段服从）；近工件零圆角 3 mm 直线 `0.06→0.045 m/s`，插装采用延迟稳定基线 `B_xyz=[3000,3000,1500]` / `16/10/4.0 mm/s` + 转正 `10.0 s`（遇阻自动降慢） | `scripts/run_pick_and_place.py`、`persistent_planner_executor.cpp`、`config/tasks/load_efficient.yaml`、`config/tasks/common.yaml` |
| 安全高度 | `SAFE_HEIGHT_Z = 0.53` | 原 §4（2026-11-05 险情），代码 `lift_before_lateral()` |
| 手眼链 | `T_base_cam = T_base_tcp @ T_tcp_cam`（**2026-12-14 彩色光学系重标：留出 0.50 mm / 0.043°，三解法互差 ≤0.54 mm**；`T_tcp_cam = [125.74, 43.01, 18.44] mm`） | `docs/reference/pose_conventions.md` §4.1、`docs/reference/handeye_20261214_result.md` |
| 当前主线 | **唯一活跃主线 = 效率模式**（`scripts/run_task.py --mode efficient` + `scripts/run_pick_and_place.py` + `config/tasks/load_efficient.yaml`）+ 统一 MuJoCo 4.1 仿真（`sim_mujoco/`）+ C++17 实时核心与统一 Web 控制台（见 `docs/plans/2026-12-20_PLAN_MASTER_REFACTOR_MUJOCO_CPP_HMI.md`） | ADR-006、2026-12-20 总计划 |
| 工件粗观测基准点 | 以 `config/tasks/common.yaml:observe.workpiece_coarse_efficient` 为单一权威（不在此手写坐标） | `config/tasks/common.yaml` |
| 力矩绝对上限（分档） | 空载 **25** / 带件 **45** N·m（`--payload-profile empty|workpiece`；带件 35→45 为 **2026-12-18 所有者批准（永久）**，机器人自身保护 46，余量仅 1 N·m）；带件 16.26 kg 抬升实测 Σ|τ| 达 35.0+ | `scripts/execute_assembly_chunks.py`、`scripts/set_payload.py` |
| 粗观测阈值（从宽） | 覆盖率 ≥**0.50**、中心重复性 ≤**40 mm**、姿态重复性 ≤**40°**、**1 组**出位姿即可（2026-12-15 所有者：粗观测只做先验，不卡细节）；精观测保持 0.90/0.95 覆盖与 1 mm/1° 级 | `scripts/measure_object.py`、`config/tasks/load_efficient.yaml` |
| 关节速度硬上限 | `MAX_JOINT_SPEED_RAD_S = 0.10` rad/s（非白名单近件默认）、`HARD_MAX_JOINT_SPEED_RAD_S = 0.20` rad/s（永久默认安全上限，2026-12-25 所有者定案；空载手动切档上限 `EXPLICIT_FAST_UNLOADED_MAX_RAD_S = 0.30`） | `scripts/execute_assembly_chunks.py`、手册第 34 条 |
| 非自然构型规则 | 腕部**奇异不拒绝**（垂直抓取天然 w2≈90°，已验证 pre_grasp 就是 90.8°）；拒绝的是腕部翻转（wrist_1/wrist_3 行程 >90°，需 `--allow-flip`）与离已验证姿态 >60° 的解 | `scripts/plan_pose_ik.py`、手册第 42 条 |
| 预抓取位定义 | 抓取位 + **150 mm 垂直 + 10 mm 侧向（2026-11-24 实测取 −Y，+Y 会撞）**；纯垂直下降会让电机保护座蹭工件 | `config/tasks/common.yaml` 的 `pre_grasp`、手册第 44 条 |
| 接近段减速 | 预抓取单条 C++17 轨迹三级连续减速 `[0.28, 0.10, 0.045] rad/s`（高位口 `Z ≥ 0.625 m`），消除段间停顿与侧扫风险 | `config/tasks/common.yaml:approach_motion`、`scripts/pipeline/grasp_and_transit.py` |
| 笛卡尔接近的步长 | `move_tcp_linear.py` 的 `step_mm` 是**每次规划的直线长度**（默认 300 mm），不是安全限制；`dwell` 默认 0.05 s。内部 `max_step=0.003` 保证 3 mm 插值 | 手册第 49 条 |
| 接近工件的运动方式 | **必须用 `scripts/move_tcp_linear.py`（笛卡尔直线）**；关节空间插值只用于远离工件的换位；<200 mm 内禁用关节空间运动 | 手册第 48 条 |
| 规划场景现状 | **真实单元开机脚本已默认发布桌台/夹具碰撞体**（`apply_real_cell_scene.py --include-tables --table-margin-mm 20`，相机连杆已在 URDF 建模）；工件本体贴近动作仍用点云最近距离判断 | `scripts/start_real_stack.sh`、手册第 45 条 |
| 抓取点权威定义 | `grasp = T_工件实测 @ grasp_in_workpiece_frame`（2026-12-26 切换为 `弹仓_装配导出.STL` 双扶手严格对称中心 `[-208.500, +12.464, -99.000] mm` + 正交零倾角 `[0, 0, -0.707107, 0.707107]`，双侧间隙严格 `2.000 / 2.000 mm`；单点微调对账见 `scripts/calibrate_grasp_trim.py`） | `config/tasks/common.yaml` 的 `grasp_in_workpiece_frame`、`scripts/calibrate_grasp_trim.py` |
| 定义唯一与改干净 | 任何常量/位姿/键全仓只允许**一处权威定义**；改定义必须全仓 grep 引用→更新每个消费方→归档旧值→退役旧定义，**禁止新旧并存**；生成器键改后要重生成；歧义登记 `docs/QUESTIONS.md` 并每周 `scripts/question_week.py --rollover` | `AGENTS.md`「定义唯一与改干净」、`scripts/check_docs.py` |
| 肩部安全区间 | **(−135, 15)**（2026-12-18 重标定；旧 −130/+10 作废，与 `execute_assembly_chunks`/`plan_pose_ik` 一致） | `scripts/plan_pose_ik.py` 与 `SAFE_JOINT_LIMITS` |
| TCP 作业空间框 | 分段 `workspace_bounds.zones`（覆盖工件/插槽/停放/拆装区，具体数值单一权威见 `config/tasks/common.yaml`） | `config/tasks/common.yaml` 的 `workspace_bounds` |
| 数据在哪 | **先看 `docs/reference/data_map.md`**；一条命令 `python3 scripts/data_report.py` 列出全部数据产品（测量 JSON / 点云数据集 / 实验归档 timeseries.csv / 环境模型 / 标定）。关节力矩在归档 `timeseries.csv` 的 `joint_effort_1..6`（驱动器电流反推，没有单独 effort.csv）；六维力列 `fx fy fz tx ty tz` 已预留，接上 KWR75 后自动填充 | 手册第 70 条 |
| 测量结果与数据集 | 测量 JSON 的 `dataset` 字段才是采集目录（目录名取采集时刻，**与 `stamp` 不同**）；按测量找数据集一律读该字段。`measure_object` 现在会顺带写 `metadata.jsonl` + 毫米深度，数据集可直接用于环境建模 | 手册第 62/64 条 |
| 日期归属 | 连续跨零点的工作（晚上做到凌晨）**一律算到开始那一天**；00:00–06:00 新建日志默认沿用前一天 | `AGENTS.md` 第 13 条 |
| 待办在哪 | **`docs/TODO.md`（当前周）是唯一待办入口**，独立于工作日志；每周 `python3 scripts/todo_week.py --rollover` 归档到 `docs/todos/`；开工先看、完成即勾；**不同步 Obsidian**（Obsidian 只放工作日志） | `AGENTS.md` 第 14 条 |
| 真机执行的节奏 | **一次调用一件事；真机动作一律后台跑 + 立刻回"已下发" + 跑完立刻报数字；超 1 分钟无反馈必须停；回复只给结论与数字（指标表 + 下一步一句）** | `AGENTS.md` 可理解开发模式第 12 条 |
| 真机动作的等待上限 | 任何与机械臂真机有关的动作，**超过 1 分钟没有反馈就必须停下来报告**，不允许继续空等；我自己的推理延迟（每轮 1–2 分钟）与机械臂无关，必须如实区分 | 所有者 2026-11-25、工作日志 2026-11-25 §2 |
| 末端实体的口径（**高频错误，已犯三次**） | 2026-12-05 URDF 升级后：新 TCP 在夹爪扶手中心 `(-30.5, 0.0, 99.5) mm`；`tool0` 固定主体占法兰前 Z `38.0..229.5 mm`（`tool_body_forward_from_flange_mm = 229.5`）、左右手指占 `26.5..172.5 mm`（`240.0 mm` 闭合基准）、工件旋转枢轴在 `(-46.0, 0.0, 375.5) mm`。`common.yaml` 全部位姿、包络脚本、示教与效率模式已按新 TCP 同步换算（旧版留档于 `docs/archive/2026-12-05-pre-kwr75-upgrade/`） | `config/tasks/common.yaml` 两个 tool 键 + `tool_safety_note`、`scripts/check_tool_envelope.py`、手册第 56 条 |
| 停车位 ↔ 粗观测位 | 两套位姿之间 **wrist_1 必然差 94°**（停车位就是"只把 J4 转到 −80.5°"设计的）→ 超过 90° 翻转闸。这是所有者设计并批准的标准路径：`goto_workpiece_coarse.py` 与 VS Code 任务 ⑬ 内置 `--allow-flip`，放行时打印六关节表；同分支、单轴、终点安全区间内、轨迹无接触 | `config/tasks/common.yaml` 的 `j4_park_pose`、手册第 57 条 |
| TCP 位姿口径 | 末端是 **`my_end_effector_link`**（2026-12-05 已随新 URDF 改为夹爪扶手中心 `(-30.5, 0.0, 99.5) mm`，`tool_flange_to_tcp_mm = 99.5`），与装机同步后的 `/tcp_pose_broadcaster/pose` 一致；**`tool0` 位于 KWR75 工具端面（Z=+45 mm）**，不可代替 TCP。工件旋转枢轴独立保留在 `(-46.0, 0.0, 375.5) mm` | `config/tasks/common.yaml`、`docs/reference/frames_and_topics.md`、手册第 50 条 |
| 效率模式的跑法 | **每次开跑前先把阶段清单列给所有者，确认这次要哪几步**（面板效率页同样可勾选；命令行用 `run_task.py ... --phases a,b,c` 或 `--until x`）。不允许不确认就整条流程跑 | 所有者 2026-11-24 要求；`scripts/run_task.py --phases/--until` |
| 常驻与长期停机位 | `standby_dual_table = [35, -55, -115, -70, 115, 75]°`（`TCP=[0.3836, 0.1855, 0.8574] m`，覆盖真实 3/4 木桌 `80.4%`，16.48° 顶置零遮挡 `+60.4 px`，自间隙 `83.3 mm`，KWR75 `2.34 N·m`）；长期需垫块停机 `long_term = [78, -116, -117, -37, 90, 78]°`（开阔木桌 `TCP Y=0.809 m`、工具底距木桌 `155.7 mm` 适配 `530×767×150 mm` 白色海绵托盘、距底座 8.5 cm 银色配重块 `248.5 mm`、KWR75 `0.0°`、自间隙 `94.7 mm`、支持 `--pad-height-cm` 重算）、免垫块悬空 `suspended = [35, -80, -135, -75, 90, 35]°` | `config/tasks/common.yaml`、`scripts/goto_park_pose.py` |
| 三张真实桌台与四窗预规划 | `config/cell_tables.yaml` 为三桌平面尺寸与实测高度（`workpiece -0.10472 / slot -0.03981 / base 0.00000 m`）单一源；`MoveItPrefetcher` 在真机 4 个静止窗并行预规划，C/D 窗免疫带载/卸件弹性挠曲且强制分层关节限位 | `config/cell_tables.yaml`、`scripts/build_sim_world.py`、`scripts/pipeline/moveit_prefetch.py` |
| 顶置 USB 与主动 NBV | 60 fps `LRCP 1080P` 眼在手外粗定位（三桌 3D 投影多边形 ROI + 8.5 cm 配重块屏蔽 + 灰度世界白平衡中和 + 走廊 FK 臂体自遮蔽 + 实时 `slot_origin` 订阅）+ 腕部 C++17 `obs→vis_CAD` 半球一致解析法线亚毫米 ICP（WP `1.13 mm / 2.87 px`，Slot `0.95 mm / 2.87 px`，3 组重复 `<0.06 mm`）+ OpenMP 黄金锥 NBV；收工由 SYSTEM 计划任务 `CS625_OverheadCam_Off` 免 UAC 断电 | `overhead_usb_observer_node.cpp`、`fast_cad_icp_capi.cpp`、`scripts/overhead_usb_power.sh` |
| 安全换位段提速 | `SAFE_TRANSIT_PHASES` 白名单（observe:* / baseline / pre_grasp 关节腿 / goto_park_pose / goto_workpiece_coarse）：默认 **`HARD_MAX_JOINT_SPEED_RAD_S = 0.20` rad/s（11.5°/s）、单段执行不自动分段、时间戳地板 0.05 s**（显式 `--allow-fast-unloaded` 放行空载至 `0.30`）；非白名单近件段守 `MAX_JOINT_SPEED_RAD_S = 0.10` rad/s | `scripts/execute_assembly_chunks.py`、手册第 55 条 |
| 一键回粗观测位 | `scripts/goto_workpiece_coarse.py`（VS Code 任务 ⑬）：回 config `observe.workpiece_coarse_efficient`（效率模式起点）；规划走 `plan_pose_ik`，执行走换位白名单；默认只规划，`--execute` 才动臂 | 手册第 55 条 |
| `--time-scale` 现状 | 自 2026-11-20 起**不再叠加**到速度（治理器只取 max(计划时间戳, dq/上限)）；传 >1.0 会打印提示。要慢：改计划时间戳（速度缩放因子）或 `--max-joint-speed` | `scripts/execute_assembly_chunks.py` 的 `govern_timestamps`、手册第 44 条 |
| 每阶段的固定开销 | `control_health.py --fix` 6.8 s（现缓存 30 s）、执行器子进程 4.2 s、`sync_command_position` 1.1 s、静置 10 s（现 3 s）——这些叠加就是"发命令一两分钟才动" | 手册第 54 条 |
| 效率模式粗观测的先验 | 先验 = `runtime/measurements/workpiece_prior.json`（**一个工件位姿** + 时间戳，任何 OK 测量都会写回）。阶段命令为 `--prior auto --prior-max-age-min 0`（**2026-11-24 由 30 改为 0**）：先验只作配准引导，粗观测**一律实拍**（约 46 s）；万一再被顶替，占位记录写 `coverage_median = None` + `measured = false`，不再编造 0.97 | `config/tasks/{load,full}_efficient.yaml` 的 `observe_checks`、`scripts/measure_object.py` 的 `prior_stub_payload`、手册第 53 条 |
| 真实桌面高度 | base 系 **z ≈ −0.11**（不是 0.12）；判断"低于桌面"前先看 `[table] 桌面在 base z=` | 手册第 43 条 |
| 肘部安全区间 | **(−160, −45)**（2026-12-18 上限 −60→−45；转运 IK 解 elbow −59.3°；与 `execute_assembly_chunks`/`plan_pose_ik` 一致） | `scripts/plan_pose_ik.py` 两处限位表、手册第 41 条 |
| 预抓取位口径 | 示教链 = `pose_math.APPROACH_HEIGHT_M` 正上方 150 mm；效率模式 = config `pre_grasp`（= 抓取点 +150 mm 垂直 −10 mm 侧向，`grip_targets` 直接使用它并随实测工件位姿平移） | `scripts/teaching/pose_math.py`、`scripts/run_pick_and_place.py` 的 `grip_targets`、手册第 44 条 |
| 示教位覆盖率门槛 | **0.95**（测量硬底线 0.90；0.90–0.95 只算"可接受但证据偏弱"，不得登记为示教位） | `scripts/add_station_from_measurement.py --min-coverage`、手册第 38 条 |
| 新示教位（tier 1） | **10 个**：+27 / +23 / +18 / +13 / 0 / −9 / −19 / −29 / −36 / −44（实测 yaw，覆盖率均 ≥0.95）；旧站位为 tier 2 兜底 | `config/tasks/common.yaml` 的 `workpiece_views` |
| 速度滑块设置 | 默认设 **100%**（`DEFAULT_FRACTION = 1.00`，2026-12-22 所有者定：软件双端已硬锁速度，消除 50% 滑块二次折半与 125 Hz 伺服滞后；临时降速用 `--fraction`） | `scripts/set_speed_slider.py:44`、手册第 39 条 |

- （已冻结示教链的插入目标顺序：`slot_reference_verified.json` → `teaching_slot_reference` → R1；**效率主线改以 `common.yaml` 为唯一权威，见 ADR-006**。）
- 2026-10-22 的插槽固定标定已完全偏离、不可用，不要再当作权威，也不要再在代码或对话里
  拿它与实时测量做对比（原 §4，2026-11-04）。
- 手眼复现：`python3 scripts/verify_handeye.py --draw`；两姿态一致性 0.19 mm / 0.013° 与
  0.71 mm / 0.038°（误差上界 ≈2.7 mm）（原 §131）。

## 4. 相机与视角约束（架构级，原 §137；观测位定调原 §138）

- 相机安装位置（2026-12-14 重标定）：彩色光学系相对新 TCP（`my_end_effector_link`）为 `[125.74, 43.01, 18.44] mm`（欧氏距离 `134.1 mm`，相对旋转枢轴约 `0.30 m`；工具实体前伸至法兰 `+229.5 mm`）。
- 转动手腕时，相机与重型夹爪本体扫掠半径大，容易碰桌、碰插槽或绞线。
- 换视角优先【平移】（前三轴带整臂移动），保持工具姿态基本不变。
- 禁止为了"凑视角"去转 J6 或大幅度转 J5：相机扫过的空间比你想的大得多，而且转腕本身对视角的
  贡献很小（真正改变可见性的是相机的位置）。
- 需要改变观察方向时，改变量应等于工件的转角（例如工件转 +13°，相机方向也只转 13°），
  而不是让 IK 去挑一个"另一个分支"的解。
- 判断依据：若某个视角的 IK 解需要 J5/J6 变化 > 30°，说明视角推导或站位有问题，应先停。
- 腕部接近 ±45° 视为危险构型（原 §135-4）；`|J4| > 180°` 会线缆缠绕（本次事故即 J4 信号中断），
  `|J6| > 170°` 会电机/相机线缆缠绕（原 §136）。

观测位策略的最终定调（原 §138，所有者决定）：

- 工件粗观测位：沿用当前固定位姿（示教 workpiece_coarse），不再为它做 NBV 或重新标定。
- 插槽观测位：粗观测与精观测位置基本固定，**插槽不需要 NBV**；插槽测出的位姿主要用于"比对"
  （判断夹具是否变化），不直接参与后续运动。
- NBV 的适用范围收窄为：仅在"工件精观测视角不合适"时使用，并且只做小幅平移微调（不转腕、
  不改构型），大幅调整交人工。

### 硬件损伤事故（2026-11-13 → 11-14 确认；2026-11-29 抱闸已修复）

```text
自动转动机械臂 → 夹爪与 J4 部位自碰撞并卡死 → 拆夹爪才取出。
历史教训：当时曾造成 J4 抱闸失效（断电后自由摆动）；已于 2026-11-29 完成硬件修复，不再阻塞实机测试。
⇒ 规则：自动换位/大幅改构型前仍必须确认"工具与腕部不会自碰撞"；
  **规划能过 ≠ 不会撞（规划场景不含工具与腕部的精细碰撞体）**；收工尽量回 j4_park_pose。
⇒ 详情见真机手册第 30 条。
```

### 执行速度与行程（2026-11-19，硬闸）

```text
· 执行器不信任计划时间戳：按非白名单 MAX_JOINT_SPEED_RAD_S = 0.10 rad/s / 默认白名单 HARD_MAX_JOINT_SPEED_RAD_S = 0.20 rad/s（显式手动切档空载 0.30）重新配时，只会更慢。
· 任一关节单段行程超过 25°（MAX_JOINT_DELTA_RAD = 0.44 rad）的计划在非白名单阶段触发自动分段（每段 ≤25°）；放行大位移前须打印 6 个关节角并经所有者同意。
· 每次执行前打印：治理后时长、最大关节速度、各关节行程。
· 事故来源：2026-11-18 的 47.6° 腕部计划 → 臂停在 2 倍指令位移、越界（J1 128.7/J6 156.8）。
```

## 5. 口径更正索引（读旧条目时先看这条，原 §139；现以 ADR-006 为准）

旧条目原文存放在 `docs/agent_memory_history.md`，但下面六条口径已经更正；与旧条目冲突时按本节与 `docs/decisions/ADR-006-efficiency-mainline-and-single-authority.md`。

```text
① 插入位姿与序列（2026-12-20 最终拍板，取代旧 RVS / 371 mm 口径）：
   全行程 450 mm / ΔZ = 444.6 mm；INSERT_TOOL_X_BACKOFF_M = 0.0；
   运行时只要存在当次实测 slot_origin，预插入/插入/转正一律实时推导，common.yaml 静态位姿仅作无实测兜底参考。

② 速度与滑块（2026-12-25 效率与分级减速口径）：
   execute_assembly_chunks.py 非白名单上限 MAX_JOINT_SPEED_RAD_S = 0.10 rad/s（默认安全换位上限 HARD_MAX_JOINT_SPEED_RAD_S = 0.20 rad/s，显式 --allow-fast-unloaded 空载可至 0.30），
   非白名单单段角位移保护 MAX_JOINT_DELTA_RAD = 0.44 rad（25°）；预抓取采用高位单条三段连续减速 [0.28, 0.10, 0.045] rad/s；
   set_speed_slider.py 默认 DEFAULT_FRACTION = 1.00（100%，2026-12-22 所有者定）。

③ 手眼口径（取代各 reference 的"未验明、差 0.16 m"）：
   2026-11-10 验明：T_base_cam = T_base_tcp @ T_tcp_cam（两姿态 0.19 mm / 0.71 mm，
   误差上界 ≈2.7 mm）。0.16 m 是法兰系安装位 vs TCP 系 T_tcp_cam 的记账差。
   **2026-12-14 已完成文档要求的多姿态最小二乘重标（28 组标定 + 6 留出）：
   T_tcp_cam 平移 [125.74, 43.01, 18.44] mm、旋转 90.67°，留出 0.50 mm，
   与 2026-12-05 旧标定吻合 3 mm / 0.1°。已写入 config/handeye/tcp_to_camera.json。**
   见原 §131 与 docs/reference/pose_conventions.md §4.1。

④ 当前主线（取代原双模式与教学/六模式描述）：
   唯一活跃主线 = 效率模式（run_task.py + run_pick_and_place.py + load_efficient.yaml + EfficiencyTab）。
   示教模式（scripts/teaching/*）与原 5 套分裂旧 UI（已归档至 `docs/archive/2026-12-20-legacy-uis/`）及 `cs625_rviz_panel` 均已停用，统一使用 `cs625_hmi/` Web 工业控制台。

⑤ 工件粗观测位：单一权威见 config/tasks/common.yaml:observe.workpiece_coarse_efficient；
   精观测视角见 config/tasks/common.yaml:workpiece_views（引入眼在手外 USB 相机后可解除固定角落限制）。

⑥ 禁止构型：执行硬区间 ±160°（common.yaml:safety_limits，|wrist_3|>170° 禁止翻转）；J2 过低且肘伸展 >100° 禁止；
   大幅改构型前必须打印 6 个关节角并经所有者同意；手拖/切本地后走 rehang_after_manual.py --apply --accept-drift。
```

---

历史条目（§10–§62 等一次性调试记录）见 docs/agent_memory_history.md

**2026-12-25 晚间至跨夜全栈安全与算法升级现行口径**：① 永久默认 `0.20 rad/s`（保留显式 `--allow-fast-unloaded` / 手动 `0.30` 空载档，带件 C++17 速度 `≤0.20 rad/s` / 加速度 `≤0.20 rad/s²`），C++17 接入完整 `465 mm` 携带工件包络、MoveIt 同步发布 `8.5 cm` 配重块、高位走廊 `[0.76,0.48,0.90]`、L 型防擦碰入把（`+10 mm` 竖降→`+1.5 mm` 滑入，电机罩间隙 `+2.35 mm`）与 `+10 mm` 拔爪退让，`carry_trace` 重试防瞬移截断 + 触桌即止（杜绝二次抬升）；② 腕部 C++17 亚毫米 `obs→vis_CAD` 解析法线 ICP 已压进 `< 250 ms`（冷启动 WP `234.6 ms / 1.17 mm`、Slot `154.2 ms / 1.00 mm`，先验快路径 `141.8 / 117.6 ms`），顶置 C++17 含三桌 3D ROI + 8.5 cm 配重顶沿（`Y≤0.495 m`）排除 + 严重绿偏背景主导通道降级（`BG_TINT` 提示、实拍 `Edge 2.2 px`、空桌 0 误锁/0 误报）并接入双流压缩录制归档；③ 仿真/真机全对齐（`0.20 rad/s` 默认 + 三步真机工作台「① 感知并预演 → ② PASS 解锁执行 → ③ 全流程直跑」 + 15 cm 白色海绵托盘停机位 `[78,-116,-117,-37,90,78]°` + 进程内秒级负载切换 + 腕部 `RELIABLE` QoS）；④ 槽内偏 Y 挤阻双机制（中段 `[140,360) mm` 0.5 mm/步 `±2.0 mm` 居中 + `STRAIGHTEN` 解冻 Y + `B_y=1400`）与 423 参 X/Y 解耦无源 `C_RL_v6`（6 组 180 试 `177/180` 全套降 `M_raw`，C++17 推理误差 `2.9e-11`）。

**2026-12-26 真机联调与晚间 4 切片整改现行口径（`c628113..666bc61` + `508a94b / 61181e3 / d5c40da / a68e9f6`）**：① C++17 执行器（`persistent_planner_executor.cpp`）统一切入 `launch_hold_sec=1.2 s`、`header.stamp=(0,0)`、纯 `positions+velocities`、`path_tolerance=0.20/0.25 rad` 与分段坠件护卫 `drop_guard_until_seg`（放回桌面着台段平滑卸重不写急停冷却），单节点连续串联放回与桌上 L 型退把（恢复 `skip_collision_check=False`、槽口退槽门槛 `15 mm`）；② 抓取中心 `common.yaml:grasp_in_workpiece_frame`（`z=-96.751 mm`，同步 C++17 `kCarriedWpPtsTcp`）与 `pose_math.py:T_S_TCP` 解析联动，插装恢复延迟稳定基线 `B_xyz=[3000,3000,1500]`、`-9.5°`、`in_slot_y_center=false`、`rim_search<=110 mm` 与 `16/10/4.0 mm/s + 10 s straighten`；③ 常规启动切入进程内健康检查/环境体更新/125 Hz 导纳与异步录制，修通窗口 A（`workpiece_fine`）与复用插槽窗口 B 预规划，单源速度分级锁定空载感知 `0.30 rad/s` / 带件 `≤0.20 rad/s` / 手动低速档全阶段服从（整圈挂钟由 `160–210 s` 压至 `120–130 s` 复用 / `140–152 s` 不复用）；④ 顶置 USB（`overhead_usb_observer_node.cpp`）`AUTO_WB=1`、`upright / 30 fps`、`BG_TINT` 禁障、臂遮挡 `HOLD [ARM_OCCL]`、`IN-HAND FK` 与 `carrying true→false` 下降沿清零重锁；⑤ KWR75 校正 11 天零点漂移 `zero_force_n=[-5.01,-39.81,+2.41] N` / `zero_torque_nm=[-2.041,-0.105,+0.366] N·m`（保留 `6.353 kg` 标定质量，7 姿态残差 `0.947 N RMS`，`ft_sensor_node.py` 预留 `mount_rz_deg`）；⑥ Web 控制台无锁 50 Hz 孪生同步 + 私有 `MjData` 预演校验，直出三步流（新增默认不勾选的 Step ② `#chkStep2AllowRelease`）、快捷双停机位与手动松爪状态广播。
