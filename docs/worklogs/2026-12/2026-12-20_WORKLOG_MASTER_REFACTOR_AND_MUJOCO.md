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


## 16:48 阶段三收口：MuJoCo 4.1 双相机闭环 NBV 与 ROS 2 NBV 栈 10 项漏洞修复

- **眼在手外 60 fps USB 粗定位与动态避障**（`sim_mujoco/overhead_vision.py`）：
  - 在 `overhead_usb` 俯视相机上实现工件桌任意摆放/偏航角粗定位（点云质心 + PCA 主轴，暖帧耗时 `<20 ms`）与跨桌走廊动态障碍物实时检测（不依赖颜色的深度走廊占空 + 色度融合），并预留真机 OpenCV `PhysicalUSBObserver` 接入类。
- **MuJoCo 4.1 真实遮挡/炫光闭环 6-DOF NBV 基准与端到端全流程演示**（`sim_mujoco/nbv_perception.py`、`sim_mujoco/benchmarks/run_nbv_suite.py`、`sim_mujoco/run_full_pipeline_demo.py`）：
  - 基于校准 `camera_color_optical_frame` 与 PS800-E1 内参渲染带 Z-buffer 遮挡和 12° 同轴金属炫光缺洞的点云，采用正确方向（观测局部点云 → 8,000 点完整 CAD 模板）的 Open3D 三阶段点对面 ICP 与精确 6×6 Fisher 信息矩阵求逆，消除假常量 `yaw_sigma_deg`；
  - 5 方案配对基准（常规扰动 $\pm 25\text{ mm}/\pm 10^\circ$，$N=6$，总耗时 20.16 s）：
    - `fixed_station`：3.28 mm / 0.13° / 3.0 视角 / 8.0 s；
    - `visible_area_nbv`：3.80 mm / 0.05° / 2.0 视角 / 11.2 s；
    - `global_nbv_reachable`：**3.18 mm / 0.14° / 2.0 视角 / 3.8 s**（耗时缩减 52%）；
    - `station_local_nbv`：**3.12 mm / 0.15° / 2.0 视角 / 4.6 s / 100% `real_strict`**；
    - `dual_cam_free_nbv`：**3.27 mm / 0.15° / 2.0 视角 / 3.8 s / 100% `real_strict`**。
  - **端到端全流程演示**（工件离位 `+45 mm, -35 mm, +18°` + 动态障碍物注入）：`dual_cam_free_nbv` 2 视角收敛至 **3.58 mm / 0.062°**（4.49 s）→ 物理撑开 290.42 mm 抬升 143.01 mm → 实时识别动态障碍物并自动抬高绕行 → 444.6 mm 绕枢轴导纳插装到底（深度 **449.38 mm**、峰值 $F_z=30.17\text{ N}$、松手垂直度 **1.369°**），**全流程总耗时 39.08 s（远低于 120 s 目标）**。
- **ROS 2 NBV 栈 10 项漏洞全部修复并编译验收**：
  - `localization_quality_estimator.py` 补 `import tf2_geometry_msgs`、改用 `camera_color_optical_frame` 与 `camera_intrinsics.json`、经验协方差加 `1e-8` 下限防奇异、订阅 `/sensors/camera/points` 输出几何相关 `yaw_sigma_deg`；
  - `nbv_algorithm.py` 与 `sim_episode_coordinator.py` 改为真正逐拍在线闭环重选（失败不伪造收敛、回退目标落盘）；
  - `point_cloud_relay.py` 修复 `/sensors/camera/status` `TRANSIENT_LOCAL` QoS 并补齐 `/scene/fused_cloud` 发布者；
  - `reachability_filter.py` 修复 `raw_candidates` `TRANSIENT_LOCAL` QoS 并增加真机关节限位与防翻腕硬滤；
  - `view_planning_sim.yaml`、`p4_sim_loop.yaml`、`paired_experiment.py`、`test/contract_checks.py` 统一对齐 `camera_color_optical_frame` / `my_end_effector_link` / `use_sim_time: true` 与真机限位。


## 16:56 阶段四收口：C++17 实时运行时核心与 25 kHz MuJoCo 实时数字孪生监测

- **在原有 12 个功能包边界内完成 3 个核心包混合 C++17 + Eigen 3.4 + OpenCV 4 改造**（`ament_cmake` + `ament_cmake_python`，原有全部 Python 模块与命令行入口零破坏保留）：
  - `cs625_motion_adapter`：`include/cs625_motion_adapter/admittance_math.hpp`、`cs625_realtime_admittance_node`（125–1000 Hz 绕枢轴导纳 + 空载拖拽 + 虚拟墙 + 死人开关，默认 `execute:=false`）、`cs625_persistent_planner_executor`（常驻 MoveIt `/compute_ik` + 真机安全限位/防翻腕校验 + 五次多项式速度治理，消除 19 处 Python 子进程冷启）；实测 `test_admittance_cpp` 10,000 步 **`p50 = 0.062 µs / p99 = 0.065 µs`**；
  - `cs625_sensor_adapter`：`include/cs625_sensor_adapter/kwr75_protocol.hpp`、`kwr75_rt_driver_node`（1 kHz KWR75 28 字节解析 + 在线重力补偿 + 归零服务）、`overhead_usb_observer_node`（60 fps OpenCV 4 眼在手外粗定位与障碍告警）；实测 `test_kwr75_protocol_cpp` 10 万帧解析 **`1.76 ms`**；
  - `cs625_target_perception`：`include/cs625_target_perception/fast_cad_icp.hpp`（纯 C++17+Eigen 3.4 体素下采样 + 3D KD-tree + Huber 点对面 ICP + 6×6 Fisher 协方差，零 PCL 依赖）、`fast_cad_icp_node`；实测 `test_fast_cad_icp_cpp`（`+30 mm / +12°` 初始偏差）**`2.34 ms` 收敛至 `4.3e-13 mm / 5.3e-14°`**，`lambda_min = 454,211`。
- **MuJoCo 4.1 实时数字孪生监测器**（`sim_mujoco/digital_twin_monitor.py`）：支持订阅真机 `/joint_states` 与 `/ft_sensor/wrench_compensated` 实时镜像至 `mujoco.studio`、实时碰撞距离与限位体检、运动前幽灵臂预演筛选；无头实测吞吐 **`25,137.2 Hz`**（远超 100 Hz 目标）。


## 17:04 阶段五收口：统一 Web 工业控制台（`cs625_hmi/` :7800）重构与 5 套旧 UI 归档

- **统一 Web 工业控制台**（`cs625_hmi/server.py` + `cs625_hmi/static/{index.html,styles.css,app.js}`）：
  - Starlette + Uvicorn + WebSockets（20 Hz 实时流），浅色工业仪表（默认）与深色 SCADA 双主题自由切换，严格四档字号体系（`11/13/15/22px`）与 `tabular-nums` 等宽数字，无渐变/霓虹装饰；
  - 顶部常驻 48 px 四门健康灯 + 带件互锁徽标 + 全局急停 `STOP`（支持 `Esc` 快捷键）；
  - 5 大统一工作区：① 任务总控（Dry-Run 校验、速度档位、六轴安全限位条、TCP/枢轴坐标、事件日志）② 力控与拖拽（60 fps Canvas 双示波器 + 归零/暂停/CSV 导出 + 死人开关按住拖拽）③ 夹爪与互锁（240→292 mm 标尺 + 带 9.85 kg 工件松爪服务端 HTTP 403 硬拦截 + 未归零/带件拖拽 HTTP 409 拒动）④ 双相机 NBV（直读 MuJoCo 5 方案基准与动态避障指标）⑤ MuJoCo 4.1 数字孪生与运动前幽灵臂预筛。
- **历史旧 UI 归档与入口更新**：
  - 将原 8 份分裂旧 UI 脚本与 4 份纯旧 UI 单测完整归档至 `docs/archive/2026-12-20-legacy-uis/`（配齐 `MANIFEST.md`），保留 `src/cs625_rviz_panel` 以维持 12 包 ROS 边界；
  - 同步更新 `.vscode/tasks.json`、`scripts/README.md`、`docs/README.md`、`docs/reference/architecture_current.md`、`docs/reference/project_layout.md`、`docs/agent_memory.md`、`test/test_safety_audit_fixes.py`，新增 `test/test_cs625_hmi.py` 全部通过。


## 17:10 阶段六收口：论文 5.5 节被动变阻尼 RL 消融、真机迁移手册与全仓终验

- **论文 5.5 节被动变阻尼 RL 消融**（`sim_mujoco/rl_variable_damping.py`、`test/test_phase6_rl_ablation.py`）：
  - 严格保持惯量 $M$ 与刚度 $K$（含 $K_z=0$）固定，以 8 参数可解释物理特征策略（`f_xy_norm, f_z_abs, m_y_abs, depth_ratio, v_xy_norm, v_ry_abs, deep_f_xy, bias`）输出受被动性边界 $\alpha_t \in [0.40, 2.50]$ 与速率限幅 $|\dot{\alpha}_t| \le 4.0\text{ s}^{-1}$ 约束的阻尼缩放系数；
  - 24 核 CPU 分层 8 样本 CEM 训练 6 代 + N=30 留出配对 Common Random Numbers 评估（总耗时 **68.04 s**，保存 `runtime/sim_mujoco/rl_var_damping_policy.npz` 与 `runtime/sim_mujoco/rl_variable_damping_report.json`）：
    - `B_fixed_damping`（固定阻尼解析基线）：**29/30 (96.7%, 95% CI [0.8333, 0.9941])**，平均深度 450.44 mm，峰值 $F_z=36.25\text{ N}$ / $F_y=3.53\text{ N}$ / $M_y=4.055\text{ N}\cdot\text{m}$；
    - `C_rl_variable_damping`（被动变阻尼 RL）：**27/30 (90.0%, 95% CI [0.7438, 0.9654])**，平均深度 450.37 mm，峰值 $F_z=36.34\text{ N}$ / $F_y=3.41\text{ N}$ / $M_y=4.024\text{ N}\cdot\text{m}$，实际运行区间 $\alpha_t \in [0.916, 1.396]$；
  - 实证结论：RL 自动学到了“浅口低阻尼、深槽大接触力增阻尼”的物理直觉（`depth_ratio=+0.199`、`f_z_abs=+0.176`、`bias=-0.142`）并略微压低侧向力与俯仰力矩峰值，但在解析基线已达 96.7% 的留出扰动集上，固定阻尼解析导纳方差更小、成功率更高，仍作为真机上机主方案，变阻尼 RL 如实定位为第 5.5 节消融与扩展。
- **真机迁移、数字孪生与阶梯提速操作手册**（`docs/reference/real_transfer_and_speedup_guide.md`）：
  - 明确列出「仿真/C++17 已实测通过」与「仍需现场实机确认」边界表，给出四项就绪检查、Web HMI (`:7800`)、MuJoCo 数字孪生 (`:8766`)、5 个 C++17 实时节点、`0.10 → 0.70 rad/s` 五档阶梯提速、空载拖拽（`freedrive_guard.py` 与 KWR75 导纳）及未来 60 fps USB 相机四点单应标定的完整上机步骤。
- **全仓终验与同步**：更新 `docs/TODO.md` 与 `docs/README.md`，通过 `scripts/sync_worklog.sh` 镜像日志至 Obsidian，并跑通全量 `pytest`、`check_docs.py`、`contract_checks.py` 与 12 包 ROS 边界核验。
