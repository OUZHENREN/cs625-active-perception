# 工作日志：深度仓库重构与统一 MuJoCo / C++17 / HMI 六阶段落地

> 类型：WORKLOG｜日期：2026-12-20｜工作区：`/home/oy/projects/cs625-active-perception`（分支 `main`）｜硬件：纯离线/仿真，零真机运动

## 16:05 审计收口与六阶段总方案审批落盘

- 完成了对近十天（2026-12-10～12-19）提交与 65 项未提交脏改动的四路并行审计（论文口径、抓取/力控物理、NBV 架构、仓库结构与制度）并交叉核验关键源码。
- 定位核心根因：
  - `AGENTS.md` 达 32.1 KB 超出 24 KB 截断线导致安全红线被截断；
  - Gazebo 抓不起工件的三重硬伤（`shielding_module/model.sdf` 封死 D 型扶手空腔、手指 6-box AABB 抹平阶梯舌片、`sim_robot_description.py` 指力锁死 `±1 N`、`run_pick_and_place.py` `_sim_gripper("status")` 返 `None`）；
  - 力控与安全代码致命缺陷（`execute_assembly_chunks.py` 六维力卫士单帧误触与基线除 200 缩水、`scene_attach_workpiece.py` 62.5 mm 错位、`force_control_admittance.py` `-tool_z` 反向拔出、`force_admittance_stream.py` 时间基准死循环、`ft_sensor_node.py` 漏传 `raw_unit`、`ft_latency_probe.py` `NameError`）；
  - NBV 缺陷（`localization_quality_estimator.py` 缺 `tf2_geometry_msgs` 首帧崩溃、`nbv_algorithm.py` 无遮挡 3D 质点占位与周期 0 开环）。
- 经所有者逐项对齐并书面审批，将六阶段总方案落盘为 `docs/plans/2026-12-20_PLAN_MASTER_REFACTOR_MUJOCO_CPP_HMI.md`，同步创建唯一权威规格 `docs/plans/2026-12-20_SPEC_UNIFIED_MUJOCO_SIM_AND_REAL_TRANSFER.md`，启动阶段一执行。


## 16:18 阶段一收口：深度仓库治理与高危安全/力控漏洞清零

- **仓库瘦身与归档**：
  - 移除根目录 `.dsh-created-plugins/`、`.dsh-vision-toolkit/`（备份至 `/home/oy/.dsh/archived_from_cs625/2026-12-20/` 并写入 `.gitignore`），将 `.dsh/skills/*` 瘦身为无冗余常量的指针文件；
  - 归档 17 个零引用孤儿脚本至 `docs/archive/2026-12-20-scripts-orphan/`、3 份废弃配置至 `docs/archive/2026-12-20-deprecated-configs/`、2 份被取代 12-19 交接文档至 `docs/archive/2026-12-20-handoffs-superseded/`，均配齐 `MANIFEST.md`；
  - 7 个文献/Zotero 工具移入 `scripts/paper_tools/` 并同步更新相对路径与文档引用；
  - 从 `config/tasks/common.yaml` 拆分 235 行历史示教键至 `config/tasks/legacy_teaching.yaml`（保留 `teaching_slot_reference` 供 `check_slot_reference.py`）；
  - 新建 `docs/reference/doc_governance.md`，将 `AGENTS.md` 从 32.1 KB 精简至 10,440 bytes（10.2 KB），强化 `scripts/check_docs.py` 的 `AGENTS.md <= 18 KB` 与活文档断链校验。
- **高危安全与力控漏洞修复**：
  - 建立 `scripts/safety_limits.py` + `config/tasks/common.yaml:safety_limits` 单一真相源，6 份运动脚本统一读取；
  - 修复 `execute_assembly_chunks.py` 六维力保护 `any -> all(hold)` 与静态基线分母 `len(wrenches) -> len(tail)`；
  - 修复 `scene_attach_workpiece.py` 漏算 `tool0 -> my_end_effector_link` 62.5 mm 碰撞体偏移；
  - 按所有者 2026-12-20 裁定反转 `run_pick_and_place.py:reference_insert_chain()` 优先级：存在实时 `slot_origin` 测量时一律实时推导 `pre_insert/insert/straighten`，静态配置仅作无测量兜底；同时修复 sim 笛卡尔容差传参、过期默认回退与 `full_efficient.yaml` 补齐 `skip_environment_model: true`；
  - 修复 `ft_sensor_node.py` `raw_unit` 漏传并新增重力补偿，`ft_sensor_calibration.json` 统一 `cog_m == cog_sensor_m`，`ft_latency_probe.py` 补 `_tcp_lever_mm()` 与 `--out-csv`，`analyze_ft_latency.py` 支持负相关峰值，`force_control_admittance.py` 修正默认初始化、`+tool_z` 插入方向与 `DONE` 不退回，`force_admittance_stream.py` 修复时钟基准死循环并扣除空载重力静态基线，`force_control_rules.py` 支持旋转参考系盒检；
  - 清除 `src/cs625_bringup/config/cs625_task_scene.yaml` 4 项旧跨距键并对齐 `gripper_kg=6.409` / `camera_kg_placeholder=0.0` / `total_kg=16.259`。
- **验收**：`python3 -m pytest test/ -q` **638 passed**，`python3 test/contract_checks.py` **PASS**，`python3 scripts/check_docs.py` **0 problems**，`ft_latency_probe.py --dry-run` 与 `run_task.py --scope load --mode efficient --world sim --dry-run` 均通过。


## 16:38 阶段二收口：MuJoCo 4.1 1:1 形锁抓取、绕枢轴 444.6 mm 导纳插装、提速预演与空载拖拽

- **单源 MuJoCo 4.1 场景与 Gate-0 形锁验证**（`sim_mujoco/geometry_extract.py`、`sim_mujoco/gate0_grasp_spike.py`）：
  - CS625 全臂正运动学对齐 ROS 实测位姿误差 **0.104 mm / 0.009°**；
  - 保留工件双 D 型扶手真实贯通空腔与双指 24 mm 阶梯舌片，完成 Gate-0 最小验证：正常 PTFE 摩擦（$\mu=0.10$）与极低摩擦纯形锁对照（$\mu=0.02$）抬升 155 mm 后稳定滑移 **0.003 mm**、倾角 **0.001°**、KWR75 负载读数 **-154.47 N**（与理论 $-(9.85+5.897)\times 9.81=-154.48\text{ N}$ 吻合至 0.01 N）；未撑开负对照（$q=0$）工件留在桌面（$\Delta Z=0.000\text{ mm}$、空载 **-57.85 N**）。
- **整机 444.6 mm 绕独立枢轴 `(-46, 0, 375.5) mm` 分段导纳与 24 核 N=30 配对基准**（`sim_mujoco/cell_env.py`、`sim_mujoco/ik_trajectory.py`、`sim_mujoco/force_control_core.py`、`sim_mujoco/benchmarks/run_insertion_suite.py`）：
  - 全臂端到端物理抓—快运—插—松手—撤出一次性跑通（无虚拟附着）：撑开 **290.23 mm**、抬升 **140.2 mm**、444.6 mm 渐进转角导纳插装到底（实测深度 **451.5 mm**）、松手自稳垂直度误差 **0.003°**、整周期 **32.56 s**；
  - 24 核 N=30 组配对 Common Random Numbers 扰动基准（$\Delta x/\Delta y \in \pm 2.5\text{ mm}$、$\Delta\text{yaw}/\Delta\text{pitch} \in \pm 0.8^\circ$，叠加 40 ms 延迟与 KWR75 噪声，总耗时 **9.31 s**）：
    - **A1**（固定位姿开环直插 `-10°`）：**0/30 (0.0%)**，平均深度 251.4 mm，峰值 $F_z=45.2\text{ N}$；
    - **A2**（视觉引导开环渐进转角，无力控）：**0/30 (0.0%)**，平均深度 444.8 mm，窄端卡阻峰值 $M_y=5.91\text{ N}\cdot\text{m}$；
    - **B**（KWR75 重力补偿 + 状态机 + 枢轴导纳，$K_z=0$ + 中等对中刚度 $K_{x,y}$）：**26/30 (86.7%, 95% CI [0.70, 0.95])**，平均深度 450.4 mm，峰值 $F_z=36.0\text{ N}$；
    - **B_klat0**（横向零刚度限幅消融 $K_x=K_y=K_z=0$）：**29/30 (96.7%, 95% CI [0.83, 0.99])**，平均深度 450.4 mm，峰值 $F_z=36.2\text{ N}$。
- **效率模式提速预演与柔顺拖拽**（`sim_mujoco/test_hand_guide.py`、`scripts/freedrive_guard.py`、`sim_mujoco/studio_viewer.py`、`sim_mujoco/ros2_bridge.py`）：
  - 长距离转运从保守分段 `0.10 rad/s`（17.86 s）→ 连续 `0.20 / 0.35 / 0.50 / 0.70 rad/s`（7.03 / 4.01 / 2.82 / 2.03 s），全部通过 `real_strict` 限位/无翻腕/零碰撞复筛；
  - 空载 KWR75 导纳拖拽通过零漂移（0.0 mm）、随动（118.5 mm）、硬限速（$\le 0.08\text{ m/s}$）、虚拟墙限幅、死人开关急停及带件互锁拒动验证；落地官方 `freedrive_controller` 安全封装 `scripts/freedrive_guard.py`（默认 `--dry-run`）。
