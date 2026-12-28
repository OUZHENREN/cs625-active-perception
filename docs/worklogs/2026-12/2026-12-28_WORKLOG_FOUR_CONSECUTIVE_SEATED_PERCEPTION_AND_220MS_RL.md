# 2026-12-28 工作日志：真机 4/4 连续平稳落座、四模块离线系统加固与 220 ms 全滞后 C_RL 重训落地

- **日期**：2026-12-28
- **仓库分支与提交链**：`main` `cdbc15f` → `5023bf8`（模块 1 力控基线与 3 处隐患修复）→ `4a47928`（模块 2 顶置 USB 防红布粘连与假锁拒收）→ `9198c5b`（模块 3 C++17 联合 RGB-D 6-DOF 精定升级）→ `3c78bfa`（模块 4 全 220 ms 滞后与 24 核 `C_RL` 重训）→ 模块 5 学习文档与台账收口（未 `git push`）
- **核心成果**：① 现场短对话 `e2b7ed5f` 跑出 **4/4 连续顺滑 `SEATED`**（跨 52 cm 工件摆位，复测插槽复用下全流程 `123.8 s`，`peak_mraw = 12.59–13.18 N·m`）；② 回离线主对话逐段审计并修复今日力控补丁的 3 处隐蔽边界漏洞，建立 `PivotAdmittanceParams.from_common_yaml()` 单一源对齐；③ 彻底解决顶置 USB 红布杂物粘连（今日真实失败帧 `oh_now.jpg` 从 `SEARCHING` 恢复锁定 `Edge = 1.61 px`）与 `ARM_OCCL` 假锁幽灵接管；④ 在 C++17 算法层升级联合 RGB-D 6-DOF 精定（`measure_20261228_125412` 边残差 `4.44 px → 2.74 px`，双扶手与外轮廓亚像素吻合且 `< 250 ms`）；⑤ 清零全仓 3 处 `0 ms` 无滞后代码并修复 `74.4 mm` 仿真出生点错位、槽底软着陆 `β_v ≤ 1.0` 与滚转 `α_rx ∈ [0.70, 2.50]`，完成 24 核 3-seed 全 `220 ms` 滞后从头重训（6 组 `N=30` 留出配对总成功率 **`178/180 (98.9%)`** vs `B` `177/180 (98.3%)`，0 套件退化、全 6 组耗时降 `8.6%–11.7%` 且回报全升、`M_raw = 12.1–14.5 N·m` 贴合真机、C++17 逐比特误差 **`4.80e-11`**），同步交付《CS625 力控算法与强化学习训练原理及特征说明文档》。

---

## 上午真机调试突破与暴露问题（短对话 `e2b7ed5f`）

- **突破进展**：基于 12-27 晚间回归的解析导纳 `B` 与 `0.0 mm` 归零贴壁+两段慢撑，在现场将导纳阻尼与底段策略进一步微调定版为 `B_xyz = [4000, 3000, 1600]`、`B_rx/ry/rz = 450/380/500`、`deadband_m = 0.85 N·m` 与 11 节点无过冲样条（含 `0→80 mm` `-0.75 mm` 工装 Y 补偿），并锁定 `BOTTOM_CONTACT` 侧向偏移与 `≤ 0.15 mm` 上抬。跨越木桌 52 cm 摆位连续跑出 **4/4 顺滑 `SEATED`**（`440.8–440.9 mm`、倾角 `-0.86°..-0.94°`、`peak_mraw = 12.59–13.18 N·m`，插槽复用时端到端 `123.8 s`）。
- **现场暴露的三类问题**：
  1. 顶置 USB 粗定位在木桌后缘红布紧贴工件时连通粘连成大前景块导致 `SEARCHING` 失锁，同时出现过 `ARM_OCCL` 过期残留框在无有效 `IoU` 下被误接管；
  2. 第 2 轮工件精测 `measure_20261228_125412` 在掠射角下出现弱轴偏左漂移（`edge_residual_px = 4.65 px`），却因早停未校核边残差而直接放行导致抓取偏左拖拽；
  3. 现场新增的 `STRAIGHTEN` 双向 Z 泄荷在离线代码审计时暴露 `36 N → 35.9 N` 向下阶跃猛压隐患，且 `C_RL` 仍停留在旧 `12-25` 软阻尼无滞后权重。

---

## 离线主对话五模块系统加固与全量回归

### 模块 1：力控 12-28 定版基线入库与 3 处代码隐患修复（`5023bf8`）

- 正式提交 12-28 真机 4/4 `SEATED` 的 `config/tasks/common.yaml:insert_admittance` 权威参数与 11 点样条。
- 同步修复 Python（`sim_mujoco/force_control_core.py`）与 C++17（`admittance_math.hpp`）三处隐患：① `STRAIGHTEN` 压力从 `> 36 N` 回落到 `< 36 N` 时用 `max(e_z, min(cap, 0.20 mm))` 替代硬截断，消除向下阶跃冲击；② C++17 `v_rx` 滚转护栏深度从 `438 mm` 对齐至 `rim_search_max_depth_m = 110 mm`；③ 新增单源工厂 `PivotAdmittanceParams.from_common_yaml(include_bench_y_bias=...)` 统一真机（保留 `-0.75 mm` 工装偏置）与仿真（置零工装偏置、保留 11 点 `dx/tilt`）。
- 验证：`test_admittance_cpp`（含新增 6g）PASS，MuJoCo 220–240 ms 滞后 6 场景 `6/6 SEATED`，全量 `pre-commit` 通过（`738 passed, 1 skipped`）。

### 模块 2：顶置 USB 抗红布粘连与假锁彻底清零（`4a47928`）

- `overhead_usb_observer_node.cpp` 落地四项加固：① 仅对 `wp_mask` 施加金属低饱和度过滤（`HSV S ≤ 95` 且剔除红/品红织物阴影边缘 `S > 65 & H ∈ [0..14] ∪ [162..180]`，以实时帧 `cur_cast_ratio ≤ 1.60` 门控、绝不削弱走廊障碍检测）；② 收紧木桌有效 3D 边界 `Y ∈ [0.46, 1.22]`、候选中心 `Y ∈ [0.54, 1.16]`；③ `ARM_OCCL` 保持期间彻底禁止发布 `/overhead_usb/workpiece_coarse_pose` 并设 `8.0 s` 超时自动清空；④ 收到任何 `workpiece_detached / release` 事件无条件清零追踪器。
- `scripts/run_pick_and_place.py` 新增 `validate_overhead_coarse_takeover()` 联合校验 `PoseStamped + obstacle_alert`（2.5 s 同步窗），一律拒收 `arm_occl_hold`、`in_hand`、`IoU < 0.45`、未锁定或桌外位姿。
- 实测验证：今日现场失锁原图 `oh_now.jpg` 恢复稳定锁定（`[488.5, 950.8, 127.8] mm`、`Edge = 1.61 px`）；编译后 C++17 真实节点测试 `10/10` 通过，全量 `pre-commit` 通过（`740 passed, 1 skipped`）。

### 模块 3：C++17 联合 RGB-D 6-DOF 算法升级与早停边残差闸门（`9198c5b`）

- 直接在 C++17 引擎 `src/cs625_target_perception/src/fast_cad_icp_capi.cpp` 升级 Stage-3 与 Stage-4：① Stage-3 增加仅对重度缺轴正视图（`ratio > 4.0`）在 `it == 0` 生效的平稳观察法向 Fisher 配平（零损 `155036` 重复性）；② Stage-4 新增 42 mm 深跳变 Z-buffer 轮廓提取（`extract_zbuffer_silhouette_points`，精准捕获外轮廓与双突伸扶手、自动滤除 20 mm 浅铣槽）+ 迹归一化（trace-balanced）2D/3D 联合 `SE(3)` Gauss-Newton 优化（`edge > 3.1 px` 时触发，干净视图零额外耗时）。
- `scripts/measure_object.py:row_passes_early_stop()` 收紧 `fast_6dof` 早停条件，要求工件 `edge_residual_px ≤ 3.0 px`、插槽 `≤ 3.5 px`，防止漂移单组绕过多组中位融合。
- 实测验证：今日最差工件采集 `measure_20261228_125412` 边残差由 `4.44 px` 降至 **`2.74 px`**（肉眼核查覆盖图双扶手、顶旋钮与四边轮廓全亚像素贴合），`180542` 冷中位 `< 250 ms`、`155036` 三组重复性 `< 0.20 mm`、全部 10 项感知回归与 `741 passed` 全量通过。

### 模块 4：清零全部 0 ms 无滞后路径、修复 74.4 mm 出生点错位与 24 核全 220 ms 滞后 `C_RL` 重训（`3c78bfa` + 复训定版）

- 同步清除 `sim_mujoco/rl_variable_damping.py`（Stage 1/留出集 `std/ood/wide`/基线寻优）、`sim_mujoco/benchmarks/run_insertion_suite.py`（单回合与端到端演示）及 `sim_mujoco/run_full_pipeline_demo.py` 中所有 `0 ms` 无滞后默认路径，全面对齐 12-28 实机定版 `B`（`from_common_yaml(include_bench_y_bias=False)`）。
- 逐例回放首轮失败日志定位并根治四项隐蔽问题：① 修复 `cell_env.py` 及 3 处调用入口把样条第 0 节点偏移 `0 mm` 误当绝对坐标引发的 `+74.4 mm` 出生点撞后倒角漏洞（`M_raw` 立刻回落至 `12.1–14.5 N·m` 贴合真机）；② Python 与 C++17 同步把槽底软着陆区（`≥ 412 mm`）的 `β_v` 硬锁 `≤ 1.0`，防抬高底板超速撞底；③ 保持平移/俯仰/偏航阻尼 `[0.85, 2.50]`（`B_y,eff ≥ 2550`），仅对解耦的双滚轮滚转轴放宽至 `[0.70, 2.50]`；④ NES 改用信任域 Adam + 余弦退火 + 每 2 代密采 `cur_val_reward` 双曲线评估。
- 24 核 3-seed 从恒等起点完成 28 代全量定版重训（`6,048` 训练回合 + `6 × N=30` 独立留出配对 CRN 评测，耗时 `83.6 min`），成果归档于 `docs/evidence/thesis_mujoco_benchmarks_20261228/`：
  - **三随机种子干净收敛**：固定 `B` 验证分 `-22.55` → 三种子最优均值 **`-16.09 ± 1.15`**、末代实时均值 **`-17.83`**，Gen 20–28 进入清晰平台期，0 种子掉队；
  - **6 组总成功率**：`B` `177/180 (98.3%)` → **`C_RL` `178/180 (98.9%)`**（Std / OOD / Real-Lag / Ecc-Y 四组全 `30/30 = 100%`，Wide `29/30`，Rim+Roll `28/30 → 29/30` 且 `Mx` 下降，0 套件退化）；
  - **全 6 组节拍与回报双优**：平均插入时间全降 `5.6–9.2 s`（`-8.6%` 至 `-11.7%`），6 组回报全升 `+7.6` 至 `+34.9`，`α ∈ [0.760, 2.211]`、`max |dα/dt| = 4.00 / s` 100% 通过无源性校验，`Mz` 翻转 0 次；
  - **零 Mock C++17 逐比特一致**：`test_admittance_cpp --eval-json` 与 Python 最大误差 **`4.80e-11`（`< 1e-8`）**；全量 `pre-commit` 通过。

### 模块 5：力控与强化学习基础说明文档及全仓台账收口

- 新建 [`docs/reference/force_control_and_rl_training_guide.md`](../../reference/force_control_and_rl_training_guide.md)，完整梳理 220 ms 滞后稳定下界推导、解析导纳 `B`、18 维特征表与权重敏感度、7 维无源输出、Antithetic NES vs PPO/SAC 对比、16 项奖励拆解及 12-28 实测表与收敛图。
- 同步更新 `docs/README.md`、`docs/agent_memory.md`、`docs/TODO.md` 与 `docs/QUESTIONS.md`（清零旧 `C_RL` 不匹配与 0 ms 滞后问题项），运行 `scripts/sync_worklog.sh` 镜像至 Obsidian，并跑通全量终验。
