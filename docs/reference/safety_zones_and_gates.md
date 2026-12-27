# 安全区间与闸门总表

> 所有者 2026-12-02："当前我们设置了哪些安全区间了，这似乎对我来说还是个黑盒？"
> 本文把系统里所有会**拦截运动**的机制集中成一张表：各自是什么、值多少、在哪改、
> 谁在用。**新增/修改任何一条，必须同时改本文与对应测试。**

## 0. 总览：一条轨迹要过几道校验（2026-12-27 分层安全与柔顺闭环版）

```text
用户/脚本给目标位姿
   ↓
① 启动前状态核查 ──────────────── 四方负载对账 + 60 s 急停冷却 + 安全文件脏工作树提示
   ↓
② 工作空间分区 zones ──────────── plan_pose_ik：TCP 必须落在合法 zone 内
   ↓
③ 分层关节区间 ────────────────── loaded（带载/常规）vs unloaded_observe（空载观测/高空预抓）
   ↓
④ 三重碰撞与自间隙校验 ────────── MoveIt SRDF（无 tool0↔wrist 盲区）+ MuJoCo + C++17 20点 FK (≥20 mm) + 静态工件盒 + 8.5 cm 配重块
   ↓
⑤ 单条多段速度与加速度治理 ────── 装入空载 ≤0.30 / 带件硬锁 ≤0.20 (accel ≤0.12 rad/s²) / 取出 ≤0.20 / 预抓单发 [0.30, 0.12, 0.045] rad/s
   ↓
⑥ 夹爪物理防掉件与两段慢撑 ────── safety_guards.py 四重拒闭爪 + 0.0 mm 贴壁两段慢撑对中（6 mm@10 mm/s → 52 mm@35 mm/s）
   ↓
⑦ 125 Hz 力矩与六维力看门狗 ───── EFFORT_DEAD / FIRST_POINT_FAR / 分段 DROP_DETECTED / 50 ms 零回摆刹停 / 退槽 25 N·m·60 N 防死等
   ↓
⑧ 停止后恢复 ──────────────────── 60 s 冷却 + 禁自动重试 + 单节点放回脱困 / rehang_after_manual
```

---

## ① 工作空间分区（`config/tasks/common.yaml: workspace_bounds.zones`）

TCP 必须落在**至少一个**分区内，否则规划直接拒绝（退出码 7）。

| 分区 | x (m) | y (m) | z (m) | 覆盖什么 |
|---|---|---|---|---|
| `workpiece` | 0.22 – 1.10 | −0.02 – 0.90 | 0.00 – 0.98 | 工件桌、粗/精观测位、抓取 |
| `slot` | 0.52 – 1.25 | −0.28 – 0.16 | 0.20 – 0.98 | 插槽侧：S0 精观测、pre_insert、insert、straighten |
| `park` | 0.10 – 0.40 | −0.10 – 0.20 | 0.00 – 0.45 | 停车位 |
| **`tool_change`** | 0.60 – 1.00 | −0.45 – 0.05 | **0.11 – 0.55** | **任务 ⑯ 装法兰**（2026-12-13 下界 0.15→0.11，所有者批准） |
| **`tool_install`** | 0.60 – 0.95 | −0.45 – 0.02 | **0.085 – 0.40** | **任务 ⑰ 装夹爪/末端工具**（2026-12-13 新增；z 下界由几何推导，见下） |

> **2026-12-13 `tool_install` 新增，z 下界 0.085 由几何推导**：工具最低点（电机保护座）
> = 法兰z − 0.2295，法兰z = TCP z + 0.0995，与 `slot_table`(z=−0.048) 的间隙 = TCP_z − 0.082；
> 取 0.085 ⇒ 约 3 mm 间隙。**该姿态再低就会压桌面**，不是随手取的数。
>
> **2026-12-13 `tool_change` z 下界 0.15 → 0.11**：末端工具安装位 TCP z=0.114，
> 原下界 0.15 会把它判为越界。所有者明确同意放宽 4 cm（TCP 模式现在也能回该位）。
>
> **2026-12-05 全部 z 下界上调**：装配 KWR75 后 TCP 由法兰 +353 mm 改为 +99.5 mm
> （`tool_flange_to_tcp_mm: 99.5`），同一个物理姿态的 TCP 坐标整体抬高约 253 mm，
> 因此四个分区的 z 区间同步上移。**改工具链必须同步改这里，否则"一键回位"会被
> 自己的工作空间闸拒绝**（2026-12-05 实际发生过）。

**2026-12-02 新增 `tool_change` 的原因**：所有者亲手摆放的拆装位姿是
TCP [0.7906, −0.2442, 0.0761]（旧 353 mm TCP 口径），y 为负、z 很低，
落在原有三个分区之外，"一键回位"会被这道闸拒绝。
2026-12-05 换工具后该姿态按新口径折算为 TCP [0.7649, −0.2310, 0.3284]；
**关节角才是物理真值**，TCP 坐标随工具链变。

**改动方式**：直接改 `zones` 下的区间；注意 YAML 缩进——`tool_change` 必须是
`zones` 的**子节点**（4 空格），写成兄弟节点会静默失效（2026-12-02 踩过）。

---

## ② 安全换位白名单（`scripts/execute_assembly_chunks.py: SAFE_TRANSIT_PHASES`）

这个白名单决定两件事：
1. **是否按 25° 自动分段**（在白名单里 → 不分段，一次性执行）；
2. **是否允许提速到 0.30 rad/s**（在白名单里 → `resolve_speed_cap` 才放行）。

| 阶段名 | 用途 | 备注 |
|---|---|---|
| `observe:workpiece_coarse_efficient` | 工件粗观测位换位 | 高位自由空间 |
| `observe:tables` | 桌面观测 | |
| `observe:slot_coarse` | 插槽粗观测 | |
| `observe:slot_fine` | 插槽精观测（S0） | |
| `baseline` | 已验证中间换位点（z≈0.73） | |
| `pre_grasp` | 到预抓取位上方 200 mm 那段 | 最后 200 mm 由 `move_tcp_linear` 执行，仍是 0.10 |
| `goto_park_pose` | 一键回停车位 | |
| `goto_workpiece_coarse` | 一键回工件粗观测位 | |
| **`goto_tool_change_pose`** | **一键回易拆装位（2026-12-02 新增）** | 纯自由空间，无槽内动作 |

**明确不在白名单的（含槽内动作，必须保留 25° 分段与速度硬顶）**：
`goto_slot_insert`、`insert`、`straighten`、`pre_insert`、`withdraw`、`staging`、`transit`。

> 2026-12-01 我曾把 `goto_slot_insert` 加进白名单，2026-12-01 审计已移除——
> 它包含**槽内下降与转平**，不属于"安全换位"。

---

## ③ 分层绝对关节区间与双引擎自间隙（2026-12-25 更新）

| 关节 | `loaded`（带载/常规） | `unloaded_observe`（空载观测） | 说明 |
|---|---:|---:|---|
| shoulder_pan | **−110° … +150°** | **−110° … +150°** | 非对称放开 `+J1` 覆盖木桌右侧 3/4 左区，插槽/后侧守死 `−110°` |
| shoulder_lift | **−135° … +15°** | **−135° … +15°** | 防止横伸压桌 |
| elbow | **−160° … −45°** | **−160° … −45°** | 防止过度折叠或奇异 |
| wrist_1 | −120° … +120°（硬限 ±160°） | **−165° … +165°** | 受 20 mm 实体自间隙与防绞线约束 |
| wrist_2 | **−120° … +120°** | **−150° … +150°** | 2026-12-25 移除 SRDF `tool0↔wrist_1/2` 盲区 |
| wrist_3 | −160° … +160° | **−165° … +165°** | `|J6| > 170°` 禁止翻转 |
| **工具—臂体最小自间隙** | **≥ 20.0 mm** | **≥ 20.0 mm** | `common.yaml:safety_limits.min_self_clearance_mm`；C++17 20 点 FK（`<3 µs`）与 MuJoCo 共同把关 |

**单一权威**：`config/tasks/common.yaml:safety_limits`，由 `scripts/safety_limits.py`（`profile="loaded"|"unloaded_observe"`）与 `admittance_math.hpp`（`SafetyProfile`）统一读取。

---

## ④ 速度与加速度上限体系（2026-12-27 实机定版）

| 场景 | 速度 / 加速度上限 | 依据 |
|---|---:|---|
| **装入空载安全换位白名单** | **`0.30 rad/s`**（17.2°/s） | `HARD_MAX_JOINT_SPEED_RAD_S = 0.30`（`observe:*`/`nbv:*`/`baseline`/高空 `pre_grasp`） |
| **带件常规搬运（`transit`/`staging`）** | **`0.20 rad/s`**，`≤ 0.12 rad/s²` | `common.yaml:safety_limits`（硬锁 `0.20`，柔顺加速度 `0.12` 消除发飘微振） |
| **取出任务全段（`unload`）** | **`0.20 rad/s`** | `unload_max_joint_speed_rad_s = 0.20` |
| **预抓取高位单条三级减速** | **`0.30 → 0.12 → 0.045 rad/s`** | `approach_motion.graded_speed_caps_rad_s`，高位入口 `Z ≥ 0.625 m` + L 型 `+10 → 0.0 mm` 贴壁滑入 |
| **125 Hz 延迟稳定柔顺插装** | **`12 / 16 / 2.5 mm/s`**（≥412 mm 软着陆） | `B_xyz=[3000,3000,1600]`、`K_xyz=[19.5,19.5,0]`、连续滞后预算 `τ=0.22 s`、槽内关节速限 `0.07 rad/s` |
| **非白名单近件默认** | **`0.10 rad/s`** | `MAX_JOINT_SPEED_RAD_S = 0.10`；手动低速调试档（`0.05/0.10/0.15`）全阶段服从 |

⚠ **`--time-scale` 自 2026-11-20 起不叠加**；超过档位上限的请求一律夹断并打印。

## ④.5 物理防掉件硬锁、四方对账与 50 ms 抢占急停（2026-12-25 新增）

- **物理防掉件硬锁（`scripts/pipeline/safety_guards.py`）**：覆盖 `run_pick_and_place.py`、`gripper_delayed_close.py` 与 `cs625_hmi` 全入口；以下四条任一命中即拒绝对夹爪执行 `close` / `init` / `grip(0)`：① 逻辑持件态 `carrying`；② KWR75 实测载荷 `|F| > 110 N`；③ 夹爪张开度 `≥ 35 mm`；④ 机械臂关节运动中（`|qd| > 0.015 rad/s`）。放件必须走 `safe_release_workpiece_verified()` 四重闭环。
- **四方负载启动对账**：启动静止时联合核对「控制器 payload 档 / KWR75 实测受力 / 夹爪开度 / 顶置 USB 状态」，仅在物理无冲突的静止态自动纠偏残留负载档；运行中或物理矛盾时立即拦停。
- **50 ms 抢占急停与 60 s 冷却**：`persistent_planner_executor.cpp` 收到取消或触发 `EFFORT_DEAD` / `FIRST_POINT_FAR` / `DROP_DETECTED` 时 50 ms 内锁死当前实测关节角（零回摆），写入 `/tmp/teaching_estop_marker.json` 强制 60 s 冷却并禁止一切自动重试。

---

## ⑤ 25° 行程闸与自动分段

- 单段任一关节行程 > **25°（0.44 rad）** → 自动切成多段，每段 ≤25°；
- 相邻段共享边界点，拼起来与原轨迹完全重合；
- 阶段在 `SAFE_TRANSIT_PHASES` 里 → **不分段**；
- 需要一次走完大行程：`--allow-large-move`（**需所有者显式同意**，会打印六轴角度）。

---

## ⑥ 腕部限制（防线缆缠绕）

| 限制 | 值 | 出处 |
|---|---|---|
| 执行硬区间 | **±160°**（J4/J5/J6，见 `common.yaml:safety_limits`） | 与上表 §③ 一致（`|J6|>170°` 禁止翻转） |
| **单次计划相对变化** | **≤45°**（`--max-wrist-delta`，规划软限制） | 后置相机偏置 `T_tcp_cam=[125.7,43.0,18.4] mm`（工具前端 229.5 mm），大幅摆腕易扫障 |
| J4 规划建议 | ±120° | 线缆最敏感 |

---

## ⑦ 力矩看门狗（2026-12-01 新增，2026-12-18 更新）

| 参数 | 默认 | 作用 |
|---|---:|---|
| `--max-effort` | 按 `--payload-profile` 取（空载 **25** / 带件 **45** N·m） | 六轴 Σ\|τ\| 绝对上限；正常换位 10–20，硬件保护 46 |
| `--payload-profile` | `empty` | 负载工况分档：空载 6.409 kg 取 25 N·m；带件 16.259 kg 静态 Σ\|τ\|≈23.6、抬升峰值 >35 → 2026-12-18 所有者批准永久调整为 **45 N·m**；显式给 `--max-effort` 仍以显式值为准 |
| `--max-effort-rise` | 0（关） | 相对基线的增量上限；姿态本身静态力矩高时用（倾斜姿态基线 21.8） |

判定：**连续 3 个采样**都超阈值才取消；退出码 **20**（15 已被 REFUSED_CONTACT 占用）。
两者同时开启时取**较严者**，相对阈值不能屏蔽绝对红线。

---

## ⑧ 四项门（下发前 + 执行中）

| 检查 | 合格值 | 工具 |
|---|---|---|
| safety_mode | 1 (NORMAL) | `control_health.py` |
| robot_mode | 7 (RUNNING) | 同上 |
| arm_controller | active | 同上 |
| joint_states | 有数据流 | 同上 |
| **robot_task_running** | **true** | 同上（2026-12-01 新增） |

⚠ `robot_mode=7` **不代表外部程序在跑**——必须查 `robot_task_running`，
否则下发会"被接受但不动"（NO_MOTION）。

---

## ⑨ 停止后的恢复流程

```text
急停/保护停止后：
  ① 示教器复位安全模式
  ② bash scripts/recover_control.sh          # 重发外部程序 + 恢复速度滑条
  ③ python3 scripts/ensure_robot_ready.py --force
  ④ python3 scripts/control_health.py         # 五项全 True 才能继续
手拖过（记忆偏差 >2°）：
  python3 scripts/rehang_after_manual.py --apply --accept-drift   # 任务 ⑭
  严禁手拖后直接 --force
```

---

## ⑩ 逃生开关（都有代价，慎用）

| 开关 | 作用 | 现状 |
|---|---|---|
| `--allow-outside-tcp-box` | 允许 TCP 落在所有 zone 之外 | 2026-11-29 扩 zone 后**正常换位已不需要** |
| `--allow-large-move` | 允许单段 >25° | 需所有者显式同意，会打印六轴角度 |
| `--max-wrist-delta` | 放宽腕部相对变化 | 默认 45°，慎调 |
| `--max-effort` / `--max-effort-rise` | 力矩阈值 | 只应放宽到有依据的值 |

---

## ⑪ 已定义的关键位姿（统一以 `config/tasks/common.yaml` 为权威）

> 2026-12-20 起不再在本表手工复制 XYZ 坐标（避免 TCP 升级后留出 270 mm 过期数值）；下表仅列配置键与运行口径。

| 名称 | 配置键 / 来源 | 运行口径 |
|---|---|---|
| **常驻双桌待机位** `standby_dual_table` | `common.yaml:observe.standby_dual_table` | 关节真值 `[35, -55, -115, -70, 115, 75]°`（`TCP=[0.3836, 0.1855, 0.8574] m`，实测自间隙 `83.3 mm`，覆盖真实 3/4 木桌 `80.4%`，16.48° 顶置零遮挡 `+60.4 px`，KWR75 `2.34 N·m`） |
| **长期停机位（木桌需垫块）** `long_term_park_pose` | `common.yaml:long_term_park_pose` | 关节真值 `[90, -105, -148, -17, 90, 90]°`；位于平坦木桌正中上方（离插槽 `785 mm`、收肘 J3 抱闸 `43.3 N·m`、KWR75 `0° / 0.24 N·m`、夹爪底距木桌 `107.8 mm`，适配约 10 cm 软海绵/木块并支持 `--pad-height-cm` 微调） |
| **长期悬空停机位（免垫块）** `long_term_suspended_pose` | `common.yaml:long_term_suspended_pose` | 关节真值 `[35, -80, -135, -75, 90, 35]°`；不便放垫块时的长期断电折中位（`\|τ_J4\|=6.48 N·m`、KWR75 `1.66 N·m`） |
| **旧停车位** `j4_park_pose` | `common.yaml:j4_park_pose` | 关节真值 `[34.29, −69.94, −148.29, −80.53, 104.75, 78.41]°`；历史 J4 重力中性兼容档 |
| **末端工具安装位** `tool_install_pose` | `common.yaml:tool_install_pose` | 关节模式（`tool_install` 分区），法兰 Z 竖直向下 |
| **易拆装位** `tool_change_pose` | `common.yaml:tool_change_pose` | 关节真值 `[−2.69, −101.78, −120.65, −43.84, 90.00, 140.70]°` |
| 插槽精观测 `observe.slot_fine` | `common.yaml:observe.slot_fine` | 对应当前 TCP 口径（2026-12-05 同步） |
| 预插入 / 插入 / 转正 | **当次实测 `slot_origin` 实时推导优先**（`common.yaml:pre_insert / insert / straighten` 仅作无实测兜底参考） | 450 mm 路径 / ΔZ = 444.6 mm（−10° 斜插 → 绕枢轴 `(-46,0,375.5) mm` 转正 +10°） |

---

## ⑫ 速查：我想做什么 → 哪道闸会拦我

| 我想… | 可能被拦在 | 怎么办 |
|---|---|---|
| 去一个新区 | ① zones（退出码 7） | 加 zone，或临时 `--allow-outside-tcp-box` |
| 一次走完大行程 | ⑥ 25° 闸 | 让阶段进白名单（仅限纯自由空间），或 `--allow-large-move` |
| 跑快一点 | ⑤ 速度治理 | 只有白名单阶段能到 0.30（带件常规上限 0.20） |
| 摆腕超过 45° | ⑥ 腕限 | `--max-wrist-delta`，但要考虑线缆 |
| 执行时顶住 | ⑦ 力矩看门狗（退出码 20） | 先查是否真卡住；姿态静态力矩高时改用 `--max-effort-rise` |
| 下发后不动 | ⑧ robot_task_running | `recover_control.sh` |
| 规划说"超出全部安全分区" | ① zones | 同上 |

---

## ⑬ 维护规则

```text
新增一个安全区间，必须同时做四件事：
  ① 改代码/配置（zones 或 SAFE_TRANSIT_PHASES）
  ② 在本文件补一行，写清"为什么它可以被信任"
  ③ 加/改测试（zones 有 test_plan_pose_workspace_bounds_fail_closed；
     白名单有 test_safety_audit_fixes）
  ④ 若涉及位姿，记录到 runtime/*.json 并在 ⑪ 表里登记

判断"能否进 SAFE_TRANSIT_PHASES"的硬标准：
  · 该段全程是否**不含**槽内下降、转平、接触类动作？
  · 是否有**真机实走记录**（不是仅规划通过）？
  · 起点与终点是否都远离夹具与桌面？
  三条都"是"才可以进；任一不确定就不进。
```
