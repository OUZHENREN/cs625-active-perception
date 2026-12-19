---
name: cs625-experiment
description: CS625 实验数据剧本：录制（20 Hz timeseries/阶段/图像）、裁剪归档、实验索引、summary.md 指标解读、策略/矩阵对比。需要复盘一次运行、比较多次实验、或给论文整理数据时加载。
whenToUse: 用户要查看某次实验数据、归档一次运行、比较不同策略/种子结果、或从实验里提取指标时。
---

# CS625 实验数据剧本

数据分两处，**只看不改**：

```text
runtime/experiments/<id>/          原始录制（timeseries.csv / phases.json / images/ / run.json）
~/cs625_experiment_archive/<id>/   裁剪归档（README.md / summary.md / timeseries.csv / images/）
docs/evidence/experiment_index.md  每次归档一行（自动生成）
```

## 1. 找一次运行

```bash
ls -lt runtime/experiments | head -5                 # 最近一次原始运行
ls -lt ~/cs625_experiment_archive | head -5          # 最近一次归档
python3 scripts/experiment_recorder.py status         # 录制器是否在跑
```
判读：`--confirm` 真机运行会自动启动录制器；没有 id 就先确认运行是否真的发生。

## 2. 归档（裁剪 + 索引）

```bash
python3 scripts/archive_experiment.py --run-dir runtime/experiments/<id> --dry-run   # 先看会裁掉什么
python3 scripts/archive_experiment.py --run-dir runtime/experiments/<id>
```
- 默认归档根 `~/cs625_experiment_archive`（可用 `CS625_EXPERIMENT_ARCHIVE` 覆盖）；
- 自动追加 `docs/evidence/experiment_index.md` 一行；`--no-index` 可跳过；
- **不要删除归档数据**；同一 id 不允许静默覆盖（除非 `--force` 且所有者同意）。

## 3. 读指标（先看 summary.md，再碰 CSV）

归档目录里：

| 文件 | 内容 |
|---|---|
| `summary.md` | 中文摘要：结果码、总时长、TCP 行程、最大速度/力矩、每阶段时长 |
| `README.md` | 数据字典与读取示例 |
| `phases.json` | 阶段边界（tag/phase/boundary/t_wall/row） |
| `timeseries.csv` | 20 Hz 一行：`t_wall,t_ros,joint_pos_1..6,joint_vel_1..6,joint_effort_1..6,tcp_x..tcp_qw,fx..tz,phase` |
| `images.jsonl` | 图像索引（每阶段进/出 + 每 30 s） |

判读要点：
- 力矩列若为空，写「未采集」，**不要当 0**；
- `summary.md` 的结果码与 `run.json.result` 必须一致，不一致先报告；
- 比较两次运行先对齐 scope/mode/world 与 git commit，再比数字。

## 4. 策略/矩阵对比（研究用）

```bash
python3 -m cs625_experiment_tools.paired_experiment --help    # 配对策略比较（输入候选快照）
python3 -m cs625_experiment_tools.p4_matrix_summary --help    # 3 场景 × 种子 × 基线矩阵汇总
```
- 输入是**候选快照**，不是仿真器；输出的 data_source/validity 标签必须原样保留；
- 不要用接口 fixture 冒充研究结果。

## 5. 汇报格式

固定给：**指标表（结果/时长/TCP 行程/最大速度/最大力矩/失败阶段）+ 一句话结论 + 下一步**；
缺失通道写「未采集」，不写 0；真机与仿真必须标明。

## 6. 收尾

- 实验索引已由归档脚本维护，不手改；
- 当班工作日志补一节（含实测数字与实验 id），并 `scripts/sync_worklog.sh` 镜像；
- 需要写进论文的数字，从 `summary.md` 与 `timeseries.csv` 复算一次再引用。
