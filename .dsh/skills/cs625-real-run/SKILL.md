---
name: cs625-real-run
description: CS625 真机作业剧本：开工四门体检、环境模型门禁、dry-run→plan-only→real 阶梯、运行中的速度/接触红线、实验记录与归档、失败判读。只要涉及真机启动、跑装配/抓取/卸载、或判断"能不能下发 motion"就先加载。
whenToUse: 用户要启动真机、跑一次装配/抓取/卸载任务、或问"现在能不能动/为什么被门禁拒绝"时。
---

# CS625 真机作业剧本

先加载 `cs625-robot-debug` 做基础体检；本文件只写真机特有的开工、门槛与收尾。
权威值仍以 `docs/agent_memory.md`、`config/tasks/`、`scripts/` 常量为准。

## 1. 开工四门（缺一不动）

```bash
source scripts/source_dev_env.sh --full
source ~/cs625_camport_ws/install/setup.bash        # 需要相机时
python3 scripts/control_health.py                   # sockets/controller/joint_states 全 True
timeout 8 ros2 topic echo /io_and_status_controller/safety_mode --once  # 1 NORMAL
timeout 8 ros2 topic echo /io_and_status_controller/robot_mode --once   # 7 RUNNING
ros2 topic info /sensors/camera/points               # publisher >0
timeout 8 ros2 topic echo /sensors/camera/status --once  # fresh: true
```
判读：**半死驱动会继续发陈旧状态**（数值看着对但没刷新）→ 只要任一不满足，先重启驱动栈再复检，绝不动臂。
启动入口用 `.vscode/tasks.json` 的「① 开工·真机」，再执行 A2 激活 `arm_controller`；不要手拼零散 launch。

## 2. 环境模型门禁（运动前必须新鲜）

```bash
ls -lt runtime/environment/*/model.json | head -1     # 看最新模型与时间戳
python3 scripts/run_task.py --scope full --mode safe --world real --dry-run   # 打印模型路径/年龄/偏差与判决
```
- 门禁：槽位 >1 mm/0.5°、工件 >3 mm/1°、点数 <20k、模型超过 2 h → **退出码 2 = 拒动**；
- 退出码 2 的处理：重跑 `scripts/model_environment.py` 建模，不许手改 `model.json`、不许绕过。

## 3. 验证阶梯（真机只走最后两级）

```bash
python3 scripts/teaching/teaching_debug.py --dry-run          # 主线：打印不动
python3 scripts/run_task.py ... --plan-only                    # 只规划，不执行
python3 scripts/run_task.py ... --world real --confirm         # 真机，所有者必须在场
```
- 默认 `execute:=false`、`require_confirmation:=true`、保守速度；`--confirm` 只能由所有者发起；
- 计划/执行都走工作空间、碰撞、当前状态接触与安全构型检查；**不许为了过规划放宽限位或忽略碰撞对**。

## 4. 运行中的硬红线

- 执行器重定时：单关节 ≤ `0.10 rad/s`，单次 ≤ `0.44 rad`（25°）；超过需拆段或 MoveIt 重规划；
- 当前状态已接触 → 立即停止并交回所有者；
- 大重配置（J2 过低、|wrist_3|>170°、单关节 >25°）先打印 6 个关节角并取得明确同意；
- 停止用 SIGINT 停 launch 进程组或 kill 已验证的具体 PID；不用 `pkill ros2`/通配 kill；
- 不用陈旧点云/关节状态；不重复发布同一 TF/碰撞物体；不改生成器产出的 SDF/场景 YAML。

## 5. 汇报节奏

- 下发后立刻回「已下发」，跑完立刻报数字；**超过 1 分钟无反馈必须停下报告**；
- 只给结论与数字，解释单独一段 ≤5 行；固定格式：指标表 + 下一步一句话。

## 6. 收尾（自动实验记录）

```bash
python3 scripts/archive_experiment.py --help     # 按脚本参数归档最新一次实验
```
- 原始数据在 `runtime/experiments/<id>/`，归档到 `~/cs625_experiment_archive/<id>/`；
- 每条归档在 `docs/evidence/experiment_index.md` 记一行；summary 缺失通道写「未采集」，不写 0；
- 当班工作日志补一节（含实测数字、是否真机、是否发生运动），并 `scripts/sync_worklog.sh` 镜像 Obsidian。

## 7. 常见失败 → 先查

| 现象 | 先查 | 判读 |
|---|---|---|
| 没有 safety_mode/robot_mode 话题 | 驱动是否启动 | 驱动没起，不能动 |
| `control_health` controller=False | 是否执行 A2 激活 | 控制器未激活 |
| `run_task --dry-run` 退出码 2 | 模型年龄/偏差 | 重跑建模，不许绕过 |
| MoveIt 规划失败 | 碰撞对、关节限位、IK 翻转 | 不改限位/不忽略碰撞 |
| 关节走多了一倍 | 执行器是否信任计划时间戳 | 执行层必须重定时并限速 |
| 相机 status.fresh=false | 数据是否在更新 | 陈旧数据禁止用于规划 |
