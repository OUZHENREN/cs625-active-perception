# 问题台账（待扫清）

> **维护规则**
> · 本文件是**唯一"意义不清 / 口径冲突"台账**，独立于 TODO：TODO 记"要做什么"，这里记"哪里说不清、哪里数据打架"。
> · 每条固定四段：**问题 ｜ 证据（`文件:行` / 数值） ｜ 影响 ｜ 处置/结论**。
> · 标记：`- [ ]` 待解决 ｜ `- [?]` 待确认（必须写清卡在哪个口径、要谁拍） ｜ `- [x]` 已扫清。
> · 扫清后移到「九、本周已扫清」；每周 `python3 scripts/question_week.py --rollover` 归档到 `docs/questions/`。
> · **一发现"同一事实多处定义 / 改了没改干净 / 数值打架 / 命令说不清"就登记，不许只留在对话里。**
> · 机器校验：`scripts/check_docs.py` 校验分组与顺序，上方不得残留 `- [x]`。

**本周**：2026-12-28（周一）～ 2027-01-03（周日）

---

## ⚠️ 待扫清（最高优先）

- [ ] **`C_RL` 离线权重与 12-27 现行延迟稳定解析导纳 `B` 基线不匹配，且训练/评估链路残留 3 处 `0 ms` 无滞后工况**
  证据：① `scripts/real_roller_admittance_insert.py:52` 优先加载 `docs/evidence/thesis_mujoco_benchmarks_20261225/rl_passive_mlp_policy.npz`（基于 12-25 激进参数 `B_y=1400` 训练且 `alpha_y` 下限低至 `0.35`），而现行真机基线已回归 `B_xyz=[3000,3000,1600]` + `-9.5°` + `T_S_TCP=diag(-1,1,-1)`；② `sim_mujoco/rl_variable_damping.py` 的 Stage 1 课程（L776–816）、`build_heldout_suites()`（`std/ood/wide`）及 `optimize_baseline_b()` 仍混入 `servo_tau_s=0.0` 且默认 `PivotAdmittanceParams` 未对齐 12-27 基线 `B`；③ `sim_mujoco/benchmarks/run_insertion_suite.py`（`run_insertion_trial` / 端到端演示）尚未注入 `0.22 s` 关节伺服滞后；④ 收紧 `alpha_x/alpha_y ≥ 0.85` 时须同步保持 C++17 `src/cs625_motion_adapter/include/cs625_motion_adapter/admittance_math.hpp`（`PassiveMlpPolicy`）逐比特一致。
  影响：真机切旧 `C_RL` 会把阻尼拉低于 `0.22 s` 滞后稳定下界；若不清零 0 ms 无滞后工况直接重训，策略会在理想无滞后与真机 220 ms 滞后之间学偏。
  处置：现阶段真机默认严格使用解析导纳 `B`；**待明天现场跑稳连续 5 次落座后**，回离线对话先同步清理上述 3 处 `0 ms` 无滞后代码并对齐定版 `B` + C++17 `alpha_x/alpha_y ≥ 0.85`（全链路贯彻围绕 `0.22 s` 的伺服滞后域随机化），再重训 `C_RL` 并在全部力控 RL 训练完成后输出《CS625 力控算法与强化学习训练原理及特征说明文档》。

- [ ] **仿真 ROS 2 NBV 栈 10 项历史契约缺口（仅限旧 ROS 2 仿真评估包，不影响真机与 MuJoCo 4.1 主线）**
  证据：`/scene/fused_cloud` 缺发布者；`localization_quality_estimator.py`、`sim_episode_coordinator.py`、`view_planning_sim.yaml` 与 `p4_sim_loop.yaml` 仍留 Gazebo 时代旧帧与 QoS 缺口。
  影响：当前论文 NBV 与真机感知均走 C++17 `fast_nbv_capi` + MuJoCo 4.1 闭环，不受影响；仅在需要启动旧 ROS 2 仿真评估包时需补齐。
  处置：低优先级登记跟踪，若论文不需要旧 Gazebo ROS 2 NBV 评估包则后续归档，避免与 MuJoCo 4.1 主线重复维护。

## 一、定义/口径冲突（数值·键名·位姿）

## 二、几何/位姿待确认

## 三、代码↔文档不一致

## 四、契约·运行时·生成文件

## 九、本周已扫清
