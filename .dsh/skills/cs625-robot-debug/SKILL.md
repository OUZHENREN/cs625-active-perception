---
name: cs625-robot-debug
description: CS625 主动感知/精密装配项目的机器人调试剧本：环境入口、60 秒体检（节点/话题/TF/驱动状态）、验证阶梯（离线→dry-run→plan-only→仿真→真机）、日志与产物位置、常见症状判读、安全红线。调试 ROS 2、MoveIt、相机、观测规划或真机任务时先加载本技能。
whenToUse: 用户要求排查 CS625 的 ROS 2/MoveIt/相机/观测/真机问题，或要在改代码后选择验证命令、看日志、判断"能不能动"时。
---

# CS625 机器人调试剧本

**先读**：`docs/README.md`（导航）、`docs/agent_memory.md`（权威值与红线）、`docs/TODO.md`（本周要做什么）。
本文件只给"怎么查、怎么验"，权威数字以 `docs/agent_memory.md` 与代码常量为准；两者冲突时先报告冲突。

## 1. 环境入口（每个新 shell 必做）

```bash
source scripts/source_dev_env.sh --full        # Jazzy → 厂商 underlay → 本仓库 overlay
# 首次构建 install/ 不存在时：source scripts/source_dev_env.sh --no-overlay
# 需要相机驱动时，再加载：source ~/cs625_camport_ws/install/setup.bash
```
判读：脚本打印 OK / 版本链才继续；报错就是环境链断了，不要绕过。

## 2. 60 秒体检（只读，不动机器人）

**通道优先**：只读查询（节点/话题/参数/服务/状态）优先用 **ROS MCP 工具**
（`get_nodes`、`list_topics`、`get_topic_info`、`echo_topic`、`get_parameter`、`list_services`），
它们结构化且不用先 source；需要管道过滤、`ros2 topic hz`、launch、跑脚本时才用 shell。
（2026-12-19 已修 `list_topics/list_services/list_actions` 的空参数 bug，可正常用。）

**一键汇总（推荐先跑）**：

```bash
python3 scripts/diagnose_robot.py snapshot --window 2     # 节点/关键话题/joint_states/FT/TF 一次输出
python3 scripts/diagnose_robot.py tf base_link camera_depth_optical_frame
python3 scripts/diagnose_robot.py hz /joint_states
python3 scripts/diagnose_robot.py bag <bag路径>
```
四项均为只读：只订阅/查图/`ros2 bag info`，不发布、不调控制器、不启动节点。

```bash
ros2 node list | grep -E 'eli_ros2_control_node|move_group|cs625_sensor_adapter|/camera'
python3 scripts/control_health.py                       # sockets / controller / joint_states 三项应为 True
timeout 8 ros2 topic echo /io_and_status_controller/safety_mode --once   # 期望 1 (NORMAL)
timeout 8 ros2 topic echo /io_and_status_controller/robot_mode  --once   # 期望 7 (RUNNING)
ros2 topic info /sensors/camera/points                  # Publisher count 必须 >0
timeout 8 ros2 topic echo /sensors/camera/status --once # fresh: true 才可用
ros2 run tf2_ros tf2_echo base_link camera_depth_optical_frame | head -8
```
判读：状态话题"看起来正常"不等于驱动活着（半死驱动会发陈旧值）；四项任一不满足都不许动臂。

## 3. 验证阶梯（从便宜到贵，先用能回答问题的最低一级）

```bash
python3 -m pytest test/ -q                              # 离线
python3 scripts/check_docs.py                           # 文档一致性
python3 scripts/teaching/teaching_debug.py --dry-run    # 主线：只打印不动
python3 scripts/run_task.py --scope <load|unload|full> --mode <safe|efficient> --world <real|sim> --dry-run
python3 scripts/run_task.py ... --plan-only             # 只规划，不动臂
python3 scripts/run_task.py ... --world sim --confirm   # Gazebo
python3 scripts/run_task.py ... --world real --confirm  # 真机，所有者必须在场
```
- `run_task.py` 退出码 **2** = 环境模型过期/偏差超阈值 → 重跑建模（`scripts/model_environment.py`），不要绕过。
- 真机动作一律：`execute:=false`、`require_confirmation:=true`、保守速度。

## 4. 日志与产物在哪

| 内容 | 路径 |
|---|---|
| 驱动/MoveIt/传感器启动日志 | `runtime/logs/*.log` |
| 环境模型（含门禁） | `runtime/environment/<ts>/model.json` |
| 实验原始数据 | `runtime/experiments/<id>/{timeseries.csv,phases.json,images/}` |
| 归档 | `~/cs625_experiment_archive/<id>/` |
| 实验索引 | `docs/evidence/experiment_index.md` |
| 工作日志 | `docs/worklogs/YYYY-MM/YYYY-MM-DD_*.md` |

## 5. 常见症状 → 先查什么

| 症状 | 先查 | 判读 |
|---|---|---|
| `ros2 topic list` 空 | 是否 source 了环境；DDS/网络 | 环境没加载或跨机 DDS 不通 |
| `/sensors/camera/points` publisher=0 | 相机任务（P3/⑦a）是否启动 | 相机没起，观测/点云都无意义 |
| `status.fresh=false` | 相机帧是否在更新 | 陈旧数据禁止用于规划 |
| `run_task --dry-run` 退出码 2 | `model.json` 的 timestamp/偏差 | 模型过期或门禁拒绝，重跑建模 |
| MoveIt 规划失败 | `plan_pose_ik.py` 输出的碰撞对、关节限位、IK 翻转 | 不要为了过规划放宽限位/忽略碰撞 |
| 关节"走多了一倍" | 执行器是否信任了计划时间戳 | 执行层必须重新定时，单关节 ≤0.10 rad/s、单次 ≤25° |
| TF 找不到目标帧 | `ros2 run tf2_ros tf2_monitor` | 帧名/发布者缺失，不要猜变换 |

## 6. 安全红线（永不放宽）

- 不用 `pkill ros2`/通配 kill；用 SIGINT 停 launch 进程组，或 kill 验证过的具体 PID。
- 当前状态已接触 → 停止，交回所有者。
- 大重配置（J2 过低、|wrist_3|>170°、单关节 >25°）必须先打印 6 个关节角并取得所有者明确同意。
- 不改厂商包；不改生成器产出的 `cs625_real_cell.sdf` / `cs625_real_cell_scene.yaml`。
- 同一 TF/碰撞物体不要多节点重复发布。

## 7. 工作方式（本项目强制）

- 改代码前先用中文说清：问题是什么、涉及哪一层、数据流、为什么改、预计改哪些文件。
- 一轮只解决一个明确问题；不擅自新增 gate/contract/新 package/新抽象层。
- **任何不确定的事先向所有者提出并确认，再执行**（不确定的数值先量或先读权威源）。
- 真机动作后台跑：下发后立刻报"已下发"，跑完立刻报数字；超过 1 分钟无反馈必须停下来报告。
- 每完成一个可交付动作，就在当天工作日志补 `## HH:MM` 一节并镜像到 Obsidian。
