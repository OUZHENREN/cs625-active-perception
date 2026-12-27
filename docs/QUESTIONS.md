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

- [ ] **`C_RL` 离线权重与 12-27 现行延迟稳定解析导纳 `B` 基线不匹配**
  证据：`scripts/real_roller_admittance_insert.py:52` 优先加载 `docs/evidence/thesis_mujoco_benchmarks_20261225/rl_passive_mlp_policy.npz`（基于 12-25 激进参数 `B_y=1400` 训练且 `alpha_y` 下限低至 `0.35`），而现行真机基线已回归 `B_xyz=[3000,3000,1600]` + `-9.5°` + `T_S_TCP=diag(-1,1,-1)`。
  影响：真机切 `C_RL` 会把阻尼拉低于 `0.22 s` 滞后稳定下界。
  处置：现阶段真机默认严格使用解析导纳 `B`；周二 `B` 连续稳坐后离线基于现行 `B` 重训 `C_RL`（同步将 `alpha_x/alpha_y` 下限收紧至 `≥ 0.85` 并带 `220 ms` 伺服滞后训练）后再切换真机配对实验。

- [ ] **仿真 ROS 2 NBV 栈 10 项历史契约缺口（仅限旧 ROS 2 仿真评估包，不影响真机与 MuJoCo 4.1 主线）**
  证据：`/scene/fused_cloud` 缺发布者；`localization_quality_estimator.py`、`sim_episode_coordinator.py`、`view_planning_sim.yaml` 与 `p4_sim_loop.yaml` 仍留 Gazebo 时代旧帧与 QoS 缺口。
  影响：当前论文 NBV 与真机感知均走 C++17 `fast_nbv_capi` + MuJoCo 4.1 闭环，不受影响；仅在需要启动旧 ROS 2 仿真评估包时需补齐。
  处置：低优先级登记跟踪，若论文不需要旧 Gazebo ROS 2 NBV 评估包则后续归档，避免与 MuJoCo 4.1 主线重复维护。

## 一、定义/口径冲突（数值·键名·位姿）

## 二、几何/位姿待确认

## 三、代码↔文档不一致

## 四、契约·运行时·生成文件

## 九、本周已扫清
