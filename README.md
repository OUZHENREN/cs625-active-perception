# CS625 主动感知与精密装配

> 课题：**面向遮挡光学元件精密装配的可达观测规划与视触柔顺控制研究**（2026-12-29 里程碑：全链路提效 + 220 ms 滞后 `C_RL` 实机落座 + 单进程无缝退槽闭环）
>
> 状态表、开工清单、文档导航、VS Code 任务表的**唯一权威入口是 [`docs/README.md`](docs/README.md)**。
> 本文件只保留课题定位、三分钟上手与安全红线摘要，权威数值以 `config/tasks/common.yaml`、`docs/agent_memory.md` 与 `docs/README.md` 为准。

## 三分钟上手

```bash
source scripts/source_dev_env.sh --full     # 唯一环境入口（ROS 2 Jazzy + 本仓库 overlay）
bash scripts/pre_commit_check.sh            # 提交前四步全检（pyflakes + pytest + 文档 + 合同）
python3 -m cs625_hmi.server --port 7800     # 统一 Web 工业控制台（仿真/真机切换、3D 预演、六维力监测）
python3 scripts/data_report.py              # 数据与归档盘点
python3 scripts/todo_week.py --show         # 当前周待办（唯一入口 docs/TODO.md）
```

真机动作一律走 `scripts/` 与 C++17 执行器工具链（四项健康体检 → 分层安全区间与三重自碰撞 → 速度/加速度治理），**默认 dry-run / require_confirmation，绝不裸跑**。

## 安全红线摘要（完整版见 `docs/agent_memory.md` 与 `AGENTS.md`）

```text
1. 安全限位由单一真相源 config/tasks/common.yaml:safety_limits 代码强制：
   装入空载 0.30 / 带件硬锁 0.20 rad/s（柔顺加速度 0.12 rad/s²），取出全段 0.20 rad/s；
   J1 [-110°,+150°]、J2 [-135°,+15°]、J3 [-160°,-45°]、J4/J6 ±160°、J5 ±120°(带载)/±150°(空载观测)，
   三重自碰撞间隙 ≥20 mm，物理防掉件硬锁与空载 30 / 带件 45 N·m 力矩看门狗不可绕过（Python/C++17 统一读取 common.yaml）。
2. 动臂前四项体检全真：safety_mode=1、robot_mode=7、arm_controller active、control_health 全 True。
3. 真机动作一律后台执行；超过 1 分钟无反馈必须停机报告；手拖/中止后人工执行 rehang_after_manual.py。
4. 不删历史：旧代码/文档/实验数据只读归档于 docs/archive/；归档与替代须经所有者同意。
5. 提交走 .git/hooks/pre-commit（四步全检；新机器运行 bash scripts/install_hooks.sh）。
```

## 仓库结构（速览）

```text
docs/            唯一导航 docs/README.md；当前权威 docs/agent_memory.md；待办 docs/TODO.md；计划 docs/plans/
scripts/         任务主线、感知/NBV/插装/恢复脚本与 scripts/pipeline/ 模块化管线
src/             12 个 ROS 2 包（含 C++17 实时执行器、顶置 USB 观测节点与亚毫米 ICP/NBV 库）
sim_mujoco/      统一 MuJoCo 4.1 物理/视觉/NBV/双滚轮轴力控/数字孪生栈
cs625_hmi/       统一 Web 工业控制台（:7800）
config/tasks/    任务常量与安全限位唯一权威源（common.yaml / load_efficient.yaml）
```
