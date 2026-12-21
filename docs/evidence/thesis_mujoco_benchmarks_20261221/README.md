# CS625 论文仿真与大规模 RL / NBV 实验归档（2026-12-21）

- **代码版本**：`main` 分支 `0200852`
- **物理环境**：MuJoCo 4.1.0，四机制高刚度铝合金插槽（底部 `Ø26.2 mm` 双滚轮 + 左右 `12.62°/5.004°` 收敛楔形导槽 + 中部凸耳/上滚轮手册 #72 互锁 + 下侧斜坡限位 + `27 mm` 槽口 Y 倒角，`solref=0.0012, impratio=20`），40–60 ms 延迟与 KWR75 噪声。
- **离线全量备份位置**：`~/cs625_experiment_archive/2026-12-21_thesis_mujoco_rl_nbv_archive/`（含全部原始 JSON、权重 `.npz`、`force_control_curves.html` 与论文 CSV 表）。

## 可直接导入 Origin / Matplotlib / MATLAB / Word / LaTeX 的 CSV 数据表（`paper_csv/`）

| 文件名 | 对应论文章节 | 内容说明 |
|---|---|---|
| `table_ch4_nbv_comparison.csv` | 第 4 章（主动观测与 NBV） | 标准扰动、200 mm/±45° 自由摆放、前向遮挡压测三套配对 NBV 对比（位置/偏航误差、腕部 ΔJ5/6、耗时与真机限位通过率） |
| `table_ch5_insertion_std_n30.csv` | 第 5 章（视触柔顺插装） | 四机制刚性铝槽 N=30 配对 CRN 汇总（A1/A2/B/B_klat0/C_RL 成功率、Wilson 95% CI、峰值 Fz/Fy/My、耗时、接触分类准确率与 Macro-F1） |
| `table_ch5_insertion_std_trials_raw.csv` | 第 5 章（箱线图 / 配对显著性检验） | N=30 × 5 策略共 150 次逐回合原始记录（含逐次扰动、深度、终态倾角、峰值力与耗时） |
| `table_ch5_rl_std_and_harsh_ood_n30.csv` | 第 5.5 节（无源受限变阻尼 RL） | 标准刚性铝槽与未知槽底 ±4 mm + μ=0.26 + 60 ms 延迟恶劣集 N=30 对比（B 与 C_RL 均 30/30，含无源性边界与提速数据） |
| `table_ch5_rl_3seed_learning_curves.csv` | 第 5.5 节（3 种子收敛曲线） | 3 组独立种子逐代训练奖励、成功率、峰值力与验证锚点曲线 |
| `table_ch5_recorded_poses_16.csv` | 第 5 章（真机实拍位姿批量回放） | 16 组真机实拍工件位姿（−34.1°..+33.5°）完整 NBV→抓取→转运→插装 16/16 全通记录 |
| `table_ch5_speedup_tiers.csv` | 第 5 章（效率模式阶梯提速） | 0.10 → 0.70 rad/s 五档长距离转运耗时与 `real_strict` 复筛结果 |

## 原始权重与复现命令

- 308 参数两层无源受限 MLP 策略权重：`rl_passive_mlp_policy.npz`（`14 -> 16 tanh -> 4 tanh`，`α∈[0.35, 3.00]`，`β∈[0.35, 1.35]`，`K_z=0`，`|dα/dt|≤4.0/s`）
- 复现全部基准：
  ```bash
  source scripts/source_dev_env.sh --full
  MUJOCO_GL=osmesa python3 sim_mujoco/benchmarks/run_insertion_suite.py --trials 30 --workers 24
  MUJOCO_GL=osmesa python3 sim_mujoco/benchmarks/run_nbv_suite.py
  MUJOCO_GL=osmesa python3 sim_mujoco/benchmarks/run_recorded_poses_suite.py --scope load --controller C_RL
  ```
