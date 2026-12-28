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

- [ ] **仿真 ROS 2 NBV 栈 10 项历史契约缺口（仅限旧 ROS 2 仿真评估包，不影响真机与 MuJoCo 4.1 主线）**
  证据：`/scene/fused_cloud` 缺发布者；`localization_quality_estimator.py`、`sim_episode_coordinator.py`、`view_planning_sim.yaml` 与 `p4_sim_loop.yaml` 仍留 Gazebo 时代旧帧与 QoS 缺口。
  影响：当前论文 NBV 与真机感知均走 C++17 `fast_nbv_capi` + MuJoCo 4.1 闭环，不受影响；仅在需要启动旧 ROS 2 仿真评估包时需补齐。
  处置：低优先级登记跟踪，若论文不需要旧 Gazebo ROS 2 NBV 评估包则后续归档，避免与 MuJoCo 4.1 主线重复维护。

## 一、定义/口径冲突（数值·键名·位姿）

## 二、几何/位姿待确认

## 三、代码↔文档不一致

## 四、契约·运行时·生成文件

## 九、本周已扫清

- [x] **`C_RL` 离线权重与定版 `B` 基线不匹配及 3 处 `0 ms` 无滞后训练/评估链路缺口（2026-12-28 已清零并完成 24 核重训）**
  证据：提交 `5023bf8`、`3c78bfa` 及后续定版复训已清零 `rl_variable_damping.py`、`run_insertion_suite.py`、`run_full_pipeline_demo.py` 中全部 `0 ms` 无滞后路径并修复 `74.4 mm` 出生点错位，对齐 12-28 实机 4/4 `SEATED` 定版 `B`（`from_common_yaml`），同步设置 Python/C++17 阻尼下限（平移/俯仰/偏航 `0.85`、滚转 `0.70`）与触底 `β_v ≤ 1.0`；24 核 3-seed 重训产物归档至 `docs/evidence/thesis_mujoco_benchmarks_20261228/`（6 组配对 **`178/180 = 98.9%`** vs `B` `177/180`，0 套件退化，C++17 逐比特误差 `4.80e-11`），各执行脚本已切为第一优先加载源，并交付 `docs/reference/force_control_and_rl_training_guide.md`。
  影响：彻底消除旧软阻尼权重拉低延迟稳定裕度的隐患，现行 `C_RL` 可安全用于周三第 5 章 P2 真机配对对照。
  处置：已扫清闭环。
