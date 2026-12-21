# 工作日志：高刚度铝槽物理升级、3 种子无源 MLP 变阻尼 RL 训练与上机前终检

> 类型：WORKLOG｜日期：2026-12-21｜工作区：`/home/oy/projects/cs625-active-perception`（分支 `main`）｜硬件：纯离线/仿真与 C++17 构建，零真机运动

## 09:12 阶段 1：抓取下垂消除、电机保护座实体防碰与高刚度铝合金插槽升级

- **抓取发飘根因定位与修复**：
  - 实测发现 `sim_mujoco/cell_env.py` 原 `qfrc_bias` 未包含自由体 9.85 kg 工件重力，提举时臂端 TCP 静差下垂 `12.77 mm`；在 `cell_env.py` 新增与真机 `set_payload --profile workpiece` 对应的 6 轴持件重力雅可比前馈（仅作用于臂关节驱动侧，KWR75 读数 100% 保持物理真实），同时在 `geometry_extract.py` 将 6 轴伺服刚度提高 2.5 倍并匹配临界阻尼；提举 9.85 kg 工件 TCP 下垂静差由 `12.77 mm` 降至 **`0.16 mm`**，KWR75 增量力 `96.61 N`（理论 `96.63 N`）。
- **电机保护座实体碰撞体与预抓取 10 mm 工具 X 错开复现**：
  - 逐三角面核对 `tool0_20261205_visual.stl` 确认保护座下探至 `tool0 Z = 184.5 mm`（法兰下 `229.5 mm`），原始抓取位距工件前板仅 `0.9 mm`；在 `geometry_extract.py` 补建 `tool0_motor_guard_col`（`contype=4, conaffinity=3`，与工件和插槽双碰）；
  - `run_full_pipeline_demo.py` 复现工具 `+X` 远离工件 `+10 mm` 垂直接近（保护座余量 `+10.84 mm`）→ 水平靠进至 `+1.5 mm` 安全抓取位（余量 `+2.35 mm`）→ 外撑 292 mm + 6 mm 预紧提拉；负例 `−5 mm` 实测触发 `collision=True`，方案 1 与真机斜插方案 3 均通过零干涉验证。
- **高刚度铝合金插槽与真实底面高度对齐**：
  - 核对 `slot_fixture_collision.stl` 与真机示教 `straighten` 位姿，将硬底面由 `−461.50 mm` 精确对齐至 `−459.64 mm`（有效插深 `449.64 mm` / `ΔZ = 444.6 mm`），支持可调 `floor_dz_mm` 未知底面高度测试；四侧导壁与底面全部升级为高刚度铝合金接触（`solref = 0.0012, impratio = 20, iterations = 100, noslip = 6`），9.85 kg 静压入仅 **`0.002 mm`**。

## 09:20 阶段 2：解析导纳 B 自迭代与 C++17 真机核心 1:1 同步

- **自主探底 + 硬底面转正 Z 轴卸力**（`sim_mujoco/force_control_core.py`）：
  - 放宽下探上限至 `0.4536 m`（不写死名义底深），将触底门槛修正为 `depth >= 0.432 m` 且正向轴力 `+Fz >= 13.0 N` 持续 3 步，彻底消除中段 `407 mm` 侧壁摩擦误触底；
  - 在 `BOTTOM_CONTACT / Y_RELIEF / STRAIGHTEN` 全程开启 `K_z = 0` 硬底面轴向卸力与转正后平面贴底收尾，消除绕枢轴转正时的硬底反力尖峰。
- **无条件稳定半隐式欧拉 + C++17 核心同步**：
  - 训练探索高阻尼（`α > 1.8`）时暴露显式欧拉积分在 `(B·α/M)·Δt > 2` 下的数值溢出，已同步将 Python `force_control_core.py` 与真机 C++17 头文件 `src/cs625_motion_adapter/include/cs625_motion_adapter/admittance_math.hpp` 的四轴导纳积分全部改为半隐式欧拉（`α = 3.0` 连续 200 步满压测试零溢出），同时清除 C++17 旧版 `fx_bias = 6.0` 并重编 `cs625_motion_adapter`，三项 C++17 离线基准全通。

## 09:35 阶段 3：24 核 3 种子 × 55 代无源受限 MLP 变阻尼 RL 训练（第 5.5 节）

- 重构 `sim_mujoco/rl_variable_damping.py` 为两层无源受限 MLP（`14 → 16 tanh → 4 tanh`，308 参数），输出 `[α_xy, α_z, α_ry] ∈ [0.35, 3.00]` 与有界进给率 `β_v ∈ [0.35, 1.35]`，保持 `K_z = 0` 与 `|dα/dt| ≤ 4.0 / s`（Kronander & Billard 2016 无源性验证通过）。
- 采用反向镜像采样 NES + Adam + 两阶段课程域随机化（`±3 mm / ±1° / Δz_floor ∈ [−4, +4] mm / μ ∈ [0.10, 0.30] / solref 0.0010–0.0018 / 延迟 20–60 ms`），24 核全速训练 3 组独立种子 × 55 代共 **15,840 回合**（29 分 53 秒），3 组种子在 16 场景混合验证锚点上均从解析基线 B 的 `−60.95`（68.8%）收敛至 **`+37.06 ~ +42.19`（全部 100.0%）**；权重与曲线保存于 `runtime/sim_mujoco/rl_passive_mlp_policy.npz` 与 `rl_training_curves.json`。

## 10:09 阶段 4–5：全套同尺度配对基准、16 组实拍回放、Web HMI 接入与全仓终检

- **基准 1（高刚度铝槽标准 N=30 配对 CRN）**：
  - `A1`：0/30（0.0%，`Fz = 64.1 N`）；`A2`：2/30（6.7%，`Fz = 42.5 N`）；
  - `B`：**30/30（100.0%）**，`Fz = 21.9 N`，`t = 17.1 s`，接触分类准确率 `88.7%`；
  - `B_klat0`：**30/30（100.0%）**，`Fz = 21.1 N`，`t = 17.1 s`，准确率 `89.5%`；
  - `C_RL`：**30/30（100.0%）**，`Fz = 22.6 N`，底面误差 `0.006 mm`，倾角 `0.008°`，**`t = 13.3 s`（较 B 提速 22.4%）**。
- **基准 2（恶劣未知底面 `±4 mm` + 高摩擦 `μ=0.26` + 60 ms 延迟 N=30）**：
  - 定参 `B`：24/30（80.0%），底面误差 `1.65 mm`，最坏峰值 `Fz = 62.40 N`，均值 `Fy = 11.80 N`，`t = 17.13 s`；
  - 无源 MLP `C_RL`：**27/30（90.0%，+10.0%）**，底面误差 **`0.35 mm`（−78.9%）**，最坏峰值 `Fz` **`36.83 N`（−41.0%）**，均值 `Fy` **`7.09 N`（−39.9%）**，终态倾角 **`0.475°`**，**`t = 13.47 s`（−21.4%）**，全程无源性核验 `True`。
- **基准 3（16 组真机实拍工件位姿 `−34.1°..+33.5°` + 装入取出全流程）**：
  - `16/16（100.0%）` 通过，电机保护座 0 碰撞（最小余量 `+0.6..+3.0 mm`），提举下垂 `0.11–0.15 mm`，全部落深 `449.6 mm` 且终态倾角 **`0.00°`**；
  - 完整 `full`（装入→取出）双循环 **`84.85 s`** 通过（放回台面偏差 `3.75 mm`、竖直度 `0.001°`）。
- **Web 控制台 `:7800` 接入与全仓终检**：
  - 首页、全屏 3D 浮层与 Tab 02 力控页支持一键切换 `解析导纳 B` / `RL 变阻尼 C`，Tab 05 同步展示标准高刚度五策略与未知底面压力集对照；
  - 保持恰好 12 个 ROS 2 功能包、5 个 C++17 节点全部新鲜编入 `install/`，全仓零硬编码 `/home/` 与零过期 `451.5` 残留，全量 `pytest`、`check_docs.py`、`contract_checks.py`、`run_task.py`（sim/real dry-run & sim plan-only）、`freedrive_guard.py --dry-run`、`ft_latency_probe.py --dry-run` 及 `pre_commit_check.sh` 全部通过。


## 11:45 阶段 6：真实 −10° 斜向插装、纯 +10° 锁枢轴转正、RL 30/30 重训与 NBV 四项核心升级

- **插装轨迹与纯转正根因修正（MuJoCo + C++17 1:1 同步）**：
  - 排查真机 `common.yaml`（`pre_insert → insert → insert_tcp`）与 `slot_fixture_collision.stl` 点云切片，定位原仿真三处偏差：（1）原 `_compose_tcp_from_pivot` 沿竖直 `ΔX=0` 下插且过早将名义倾角由 `−10°` 压平至 `−1.5°`，误解了《手动操作手册 §23 ②》中“末段保留 `1.5°` 转动空间”为名义倾角而非柔顺活动余量；（2）原插槽前导翼覆盖至 `Y=−325/−65 mm`，而真实 CAD 前面在 `Y∈[−390, −20] mm` 为通透开口让位把手与夹爪；（3）`STRAIGHTEN` 阶段未完全锁死 X/Y 横向导纳导致槽内发生水平滑移。
  - 修复实现：`force_control_core.py` 与 `admittance_math.hpp` 同步改为恒定 `−10°` 斜向基线轨迹（`ΔX=+78.4 mm, ΔZ=−444.6 mm`，柔顺角余量随深度收窄至 `±1.5°`），进入 `STRAIGHTEN` 后 **100% 锁定 X/Y 横向导纳（`Δcorr_x = 0.00 mm`）**，仅绕底部枢轴 `(-46, 0, 375.5) mm` 执行完整 **`+10.0°`（`−10° → 0.00°`）纯转正**（顶部纯摆 `+70.1 mm`）；`geometry_extract.py` 将插槽前导翼对齐真实 CAD 开口 `Y ≤ −388 / ≥ −17 mm` 并补齐 `48 mm` 底部转正避让窝；`run_full_pipeline_demo.py` 同步将取出改写为严格镜像逆过程（槽底纯 `−10°` 锁枢轴后倾 → 沿 `−10°` 斜向轴线柔顺斜拔 → 槽口上方悬空回正）。
- **24 核 3 种子无源 MLP RL 重训（14,400 回合）与全套力控回归**：
  - 3 组种子（`20261221–20261223`，50 代 × 24 种群 × 4 场景）验证奖励均由基线 `+32.17` 升至 `+50.04 ~ +52.91`（验证成功率全部 `100%`）；
  - 标准刚性铝槽 `N=30`：`A1` 0/30、`A2` 26/30、`B/B_klat0` 30/30（`Fz=22.8 N, t=18.5 s`）、**`C_RL` 30/30（`Fz=23.9 N, t=14.4 s`，提速 22.4%）**；
  - 未知槽底 `±4 mm` 恶劣 OOD `N=30`：`B` 28/30 → **`C_RL` 30/30（100.0%，0 中止）**，底面误差 `1.606 → 0.064 mm（−96.0%）`、终态倾角 `0.697° → 0.098°`、均值 `Fy` `13.30 → 4.65 N（−65.0%）`、最坏峰值 `Fz` `40.53 → 33.87 N`、耗时 `18.65 → 14.54 s`；
  - 16 组真机实拍工件位姿 **`16/16` 全通过**（`mean_tilt=0.00°`，零保护座碰撞），完整装取往返 **`91.86 s`** 通过。
- **NBV 四项算法升级（`sim_mujoco/nbv_perception.py` & `run_nbv_suite.py`）**：
  - 新增 `48×36` 角向 Z-buffer 自遮挡与环境/障碍遮挡预测、物理尺度归一化 D+E 最优 Fisher 增益（直击最弱特征向量 `v_min` + Top-2 局部连续精调 + 实时重定心与 `≥28 cm / ≥22°` 水平视差约束）、平移优先腕部保护代价（`w=[1,1,1,3,5,6]`，优先 `real_strict` 选池）与 PS800-E1 工作距离权重 / 轻度离群过滤；
  - 实测：标准扰动双相机误差由 `1.35 mm` 降至 **`0.75 mm`**（`4.7 s`，单腕部 `station_local_nbv` 降至 `0.78 mm / 4.3 s`）；大范围自由摆放（`200 mm / ±45°`）误差降至 **`0.70 mm`**（超越固定表 `0.78 mm`），耗时由 `9.66 s` 压至 **`4.49 s`**，`real_strict` 通过率由 `50%` 升至 **`100%`**；新增前向遮挡压测集双相机达 **`0.54 mm`**（全场最优，腕部转角 `31.1°` 远低于纯可见面积法的 `64.1°`）。
- **C++17 重编验证**：重编 `cs625_motion_adapter` 并新增 `-10°` 倾角基线与深度收窄余量断言，三项 C++17 单测全通（`test_admittance_cpp p50=0.08 µs / p99=0.106 µs`、`test_kwr75_protocol_cpp 1.62 ms`、`test_fast_cad_icp_cpp 4.48 ms`）。

## 18:10 阶段 7：四项真实滚轮/凸耳/楔形槽机械配合、6-DOF 滚轮轴柔顺、真机局部 Fisher NBV 与 HMI 回放升级

- **CAD 实测四项真实机械配合（`sim_mujoco/geometry_extract.py`）**：
  - 逐面射线复核 `shielding_module.stl` 与 `slot_fixture_collision.stl`，拆解并补全真实四重机械约束：（1）工件底部双侧外凸 `Ø26.2 mm × 6.0 mm` 低摩擦滚轮（`mod_roller_{left,right}`, `μ=0.04`）匹配插槽左右真实 `12.62°` 前壁 / `5.004°` 后壁收敛楔形导槽（`slot_groove_{left,right}_{front,back}`，上口 `88 mm` 喇叭延伸区）及底部对称水平滚轮枢轴窝（`slot_groove_{left,right}_seat`）；（2）保留工件 `Y_mod∈[40, 96] mm` 侧向通槽，建立中部限位凸耳（`mod_mid_lug_{left,right}`）与插槽上滚轮（`slot_upper_roller_{left,right}`）互锁——就位 `0°` 时竖直上拔被上滚轮物理锁死（实测仅抬升 `5.89 mm`、反力 `694.3 N`，1:1 复现真机手册 #72），斜倾 `−10°` 时顺利避让；（3）建立下侧挡板（`mod_lower_side_{left,right}`）与外侧斜坡限位（`slot_outer_ramp_{left,right}`）同步到底止停；（4）补齐左右 Y 导壁 `27 mm` 槽口引导倒角（`slot_wall_y_{neg,pos}_chamfer`）与左右导槽对称间隙（`3.8 mm` 肋板余量）。
  - 同步将 `run_full_pipeline_demo.py` 取出段 `d3c_pull_test` 改为 `+2.0 mm` 微张紧预检，避免触碰上滚轮，先纯绕底滚轮轴后倾 `−10°` 再沿楔形槽斜拔。
- **6-DOF 滚轮轴水平对称柔顺与 Nyquist 阻尼校核（Python + C++17 1:1 同步）**：
  - 在 `sim_mujoco/force_control_core.py` 与 `src/cs625_motion_adapter/include/cs625_motion_adapter/admittance_math.hpp` 升级完整 6-DOF 绕底部双滚轮轴柔顺（`X/Y/Z(K_z=0)/Rx(滚轮轴水平调平)/Ry(贴合侧槽斜率)/Rz(前后对称偏航，转正段锁定)`），并通过精确 `R_tcp_slot @ R_slot_rot @ R_tcp_slot.T` 消除 TCP 坐标系符号翻转，加入防早转正互锁（`depth < 432 mm` 时限制 `tilt ≤ -6.5°`）；
  - 通过 24 核失败案例接触对追踪，按 `450 mm` 刚性铝板在 `40–60 ms` 延迟下的 Nyquist 稳定条件把滚转/偏航阻尼整定为临界阻尼（`M_rx=3.0, B_rx=160, K_rx=35`；`M_rz=2.0, B_rz=90, K_rz=25`；`max_corr_x=+3.5 mm`），并将入口倒角段侧向柔顺下限 `blend` 由 `0.35` 提至 `0.75`。
- **24 核全套力控基准与 3-seed RL 热启动微调**：
  - 24 核 3 种子 × 25 代热启动微调（`--init-policy`）完成；在四机制新插槽上：
    - 标准刚性铝槽 `N=30`：`A1` 0/30、`A2` 26/30、`B/B_klat0` **30/30（100.0%，`Fz=22.4 N, Fy=2.9 N, t=18.5 s`）**、**`C_RL` 30/30（100.0%，`Fz=22.7 N, Fy=3.0 N, t=14.5 s`，提速 21.6%）**；
    - 未知槽底 `±4 mm + μ=0.26 + 60 ms` 恶劣 OOD `N=30`：`B` **30/30（100.0%，0 中止，`botErr=0.238 mm, Fz=26.37 N (max 40.5 N), t=19.08 s`）**、**`C_RL` 30/30（100.0%，0 中止，`botErr=0.308 mm, max Fz=39.9 N, t=15.28 s`，提速 19.9%，无源性 `True`）**；
    - 16 组真机实拍工件位姿 **`16/16` 全通过**（`mean_tilt=0.00°`，零保护座碰撞），完整装取往返 **`94.39 s`** 通过。
- **真机安全接入局部 Fisher NBV（`--nbv-mode fisher_local`）与 Web HMI `:7800` 回放升级**：
  - 在 `scripts/nbv_from_reference.py`、`scripts/run_pick_and_place.py` 与 `scripts/run_task.py` 新增 `--nbv-mode {station,fisher_local}`（默认保持 `station` 兼容）；`fisher_local` 在已验证站位邻域（`ΔTCP ≤ 180 mm`、`r ∈ [0.58, 0.78] m`、`z ≥ 0.45 m`、`real_strict` IK 与 `|ΔJ5/J6| ≤ 30°`）执行 Z-buffer D+E Fisher 寻优，MoveIt 规划不通过或增益 `< 2%` 自动回退已验证站位；实拍 `eff2_coarse.json` 离线 `0.32 s` 求解得 `Δlogdet=+0.736`、`λ_min ×1.19`、`ΔJ5/6=27.2°`。
  - 升级 `sim_mujoco/nbv_perception.py`、`run_full_pipeline_demo.py` 与 `cs625_hmi/sim_runtime.py` 实时回放：粗观测驻留 `0.5 s`，各 NBV 视角平滑摆位 + `0.8 s` 拍摄/ICP 驻留并实时打印 `λ_min/σ_yaw/Δ腕/定位误差`，新增 `observe:slot_fine` 插槽复核动画（无头基准保持全速）。
- **C++17 重编与全仓验收**：重编 `cs625_motion_adapter` 并将 `test_admittance_cpp` 改为 Release 生效断言（含防早转正与 `Rx/Rz` 符号验证），三项 C++17 测试全通（`p50=0.118 µs, p99=0.126 µs`、`1.54 ms`、`4.32 ms`）；新增四机制/手册 #72 互锁单测与 `fisher_local` 单测，`pytest test/ -q` **594 passed**、`check_docs.py`、`contract_checks.py`、`run_task.py`（sim 与 real `fisher_local` dry-run）及 `colcon list == 12` 全部通过。
