# CS625 项目深度重构、统一 MuJoCo 仿真、C++17 实时重构与工业控制台实施方案

> **审批状态**：所有者 2026-12-20 审批通过并启动执行；同期唯一权威技术规格见 [2026-12-20_SPEC_UNIFIED_MUJOCO_SIM_AND_REAL_TRANSFER.md](2026-12-20_SPEC_UNIFIED_MUJOCO_SIM_AND_REAL_TRANSFER.md)。

## 目标与总体蓝图

本方案将硕士论文主线（**《面向遮挡光学元件精密装配的可达观测规划与视触柔顺控制研究》**）与高含金量机器人工程作品集（**双栈架构：C++17 实时运行时 + MuJoCo 4.1 统一仿真与数字孪生 + 工业级 Web 上位机**）整合为六阶段落地路径，保持既有 12 个 ROS 2 包边界不膨胀、不新增多余 MCP/插件，核心目标：

- **彻底清理仓库与漏洞**：修复全部真机高危安全缺陷，将 `AGENTS.md` 压至 ≤15 KB 防止安全红线被截断，归档历史孤儿与冲突交接，收敛单一权威源。
- **MuJoCo 4.1 统一物理与视觉仿真**：攻克外撑形锁抓取（9.85 kg、244 mm 扶手空腔、阶梯 L 型手指）、绕独立旋转枢轴 `(-46, 0, 375.5) mm` 的 444.6 mm 边转边插分段导纳（含随深度递减倾角包络 $\theta_{\max}(z)$ 与触底 1.5° 检验）、空载六维力导纳拖拽与虚拟墙、以及**眼在手外（USB 全局粗定位 + 动态避障）+ 眼在手上（6-DOF 真实遮挡闭环 NBV）双相机协同**。
- **榨干硬件性能（目标全流程从 ~4 分钟压进 2 分钟内）**：用 **C++17 + Eigen 3.4 + MoveIt C++** 重构常驻规划执行器、125–1000 Hz 实时导纳/拖拽与 KWR75 重力补偿、以及高速点到面 ICP 配准，消除 19 处 `subprocess.run` 冷启动；先在 MuJoCo 验证长距离不分段高速轨迹（`0.5–0.8 rad/s`，仅关键接触区减速），为真机阶梯提速做好准备。
- **MuJoCo 真机实时数字孪生监测 + 统一 Web 工业控制台**：在真机调试时像 RViz 一样实时 100+ Hz 同步镜像真机状态、六维力箭头、碰撞高亮与运动前轨迹碰撞预演；以单一端口 `:7800` 的工业仪器/SCADA 控制台全面替代 5 套割裂旧 UI。

---

## 一、已批准的文件归档与目录重构清单

| 阶段 | 操作 | 源路径 | 目标路径 | 理由 |
|---|---|---|---|---|
| 阶段一 | 迁移 | `scripts/{zotero_attach_pdfs.js,zotero_import.js,zotero_import_notes.py,lit_triage.py,literature_index.py,citation_matrix.py,outline_inject_refs.py}` | `scripts/paper_tools/` | 非机器人运行脚本与真机控制脚本分离 |
| 阶段一 | 归档 | 零代码引用孤儿脚本（二次 `grep` 确认零活引用；保留 `slot_corner_anchor.py`、`board_capture.py`、`camera_census.py`、`camera_probe.py`） | `docs/archive/2026-12-20-scripts-orphan/`（附 `MANIFEST.md`） | 消除 `scripts/` 根目录平铺堆叠，保留只读溯源 |
| 阶段一 | 归档 | 旧配置 `pick_place_real.yaml`、`unload_real.yaml`、`cs625_safe_initial_positions.yaml` | `docs/archive/2026-12-20-deprecated-configs/` | 已标 `DEPRECATED` 且含旧坐标，防止误用 |
| 阶段一 | 拆分 | `config/tasks/common.yaml` 旧示教/RVS 键（L285–519） | `config/tasks/legacy_teaching.yaml` | 瘦身 `common.yaml`，隔离历史配置 |
| 阶段一 | 清理 | `.dsh-created-plugins/`、`.dsh-vision-toolkit/`、`.dsh/skills/` | 前两项加入 `.gitignore` 并移至 `~/.dsh/archived_from_cs625/`；精简 `.dsh/skills/` | 消除第三方插件污染与多副本规则漂移 |
| 阶段一 | 替代 | 3 份冲突 12-19 交接文档 | 计划类归档至 `docs/archive/2026-12-20-handoffs-superseded/`，日志原位加过时横幅；由 `2026-12-20_SPEC_UNIFIED_MUJOCO_SIM_AND_REAL_TRANSFER.md` 替代 | 消除三份同日交接冲突 |
| 阶段五 | 归档 | 旧 5 套 UI 脚本：`scripts/{cs625_panel,cs625_ui,force_control_panel,ft_page,gripper_page,panel_camera,panel_status,ui_plots}.py` | `docs/archive/2026-12-20-legacy-uis/` | 彻底收敛为单一现代 Web 工业控制台 |

---

## 二、六阶段实施路线

### 阶段一：仓库深度重构、单一权威源收敛与高危缺陷修复
1. 清理 `.dsh*` 并按 `chore(repo)` / `fix(safety,runtime)` / `docs(governance)` / `feat(nbv)` 拆分提交 65 项历史脏改动。
2. 精简 `AGENTS.md` 从 32.1 KB 至 ≤15 KB（真机执行安全红线与禁令置顶），外移详尽文档规范表至 `docs/reference/doc_governance.md`；清理 `docs/README.md`、`docs/agent_memory.md`、`docs/reference/safety_zones_and_gates.md`、`docs/reference/pose_conventions.md`、`docs/TODO.md`、`docs/QUESTIONS.md`；强化 `scripts/check_docs.py`（移除活跃文档向 `docs/archive/` 的静默回退，新增 `AGENTS.md ≤ 18 KB` 检查）。
3. 修复全量已定位代码/安全缺陷：统一 6 处运动脚本读取单一 `common.yaml:safety_limits`；`run_pick_and_place.py` 改为实测 `slot_origin` 优先推导、静态仅兜底；修复 `execute_assembly_chunks.py` 六维力卫士连续超限与基线分母 bug、`scene_attach_workpiece.py` 62.5 mm 错位、`ft_sensor_node.py` 单位参数与重力补偿、`ft_latency_probe.py` 崩溃、`analyze_ft_latency.py` 负相关、`force_control_admittance.py` 方向与退出码、`force_admittance_stream.py` 时间基准死循环、`force_control_rules.py` 参考系错误、`full_efficient.yaml` `skip_environment_model` 与 `cs625_task_scene.yaml` 旧键。

### 阶段二：MuJoCo 4.1 形锁抓取、绕枢轴 444.6 mm 力控插装、效率提速与柔顺拖拽
1. 在独立 `sim_mujoco/` 目录以 `MjSpec` 构建精确多子几何体模型（工件 D 型扶手空腔 + 244 mm 内跨 + 顶部圆弧横梁；双指阶梯 L 型止位凸缘 + 24 mm 突出舌片 + ±250 N 驱动；平滑多平面 1–2 mm 间隙 444.6 mm 斜插槽；CS625 6R + 1 kHz KWR75 FT + 眼在手上与眼在手外双相机）。
2. 先过 `gate0_grasp_spike.py`（外撑 240→292 mm 抬升 50/155 mm，位移 `<1.0 mm`、倾角 `<0.5°`，含不外撑与 `μ=0.02` 对照）。
3. 扩至整机 1:1 单元与连续无碰撞 DLS-IK + 平滑高速不分段轨迹规划（验证 `0.50–0.80 rad/s` 长距离提速与仅近接触区减速）。
4. 落地与真机共用的绕枢轴 `(-46.0, 0.0, 375.5) mm` 边转边插分段位置型导纳（$K_z=0$、弱弹性对中 $K_x/K_y$ + 紧行程限幅 + $K_{\text{lat}}=0$ 消融开关、$\theta_{\max}(z)$ 递减包络、触底 1.5° 余量检验）与接触状态机混淆矩阵，在 24 核 CPU 完成 A1/A2/B 批量扰动评测。
5. 落地柔顺拖拽双路线：空载 KWR75 六维力导纳拖拽（重力补偿 + 3–5 N 死区 + 虚拟墙 + 死人开关，在 MuJoCo 充分验稳）与官方 `freedrive_controller` 安全封装 `freedrive_guard.py`（阶段二落盘至 `scripts/`）。

### 阶段三：全链路 MuJoCo 双相机闭环 NBV（眼在手外 + 眼在手上）与 ROS 2 包修复
1. `sim_mujoco/overhead_vision.py`：在 MuJoCo 60 fps 眼在手外相机实现毫秒级任意位置/转角工件粗定位与动态障碍物监测（预留真实 USB 相机与外参标定接口）。
2. `sim_mujoco/nbv_perception.py` 与 `nbv_algorithm.py`：升级为真正基于 MuJoCo 遮挡深度渲染 + 结构光 12° 高光/噪声退化 + 多视角点云融合（`/scene/fused_cloud`）+ Open3D 点到面 CAD ICP 真实 6×6 Hessian 协方差（`/perception/localization_quality`）的每步在线闭环 NBV；覆盖论文 3.4/3.5 全四组对照策略并输出仿真放开与真机严格限值复筛率。
3. 串联全论文端到端闭环演示 `run_full_pipeline_demo.py`（目标周期 `<120 s`），并彻底修复 ROS 2 NBV 包全部 10 处缺陷（含 `localization_quality_estimator.py` 缺失 `tf2_geometry_msgs` 崩溃、QoS 冲突、`camera_color_optical_frame` 与 `my_end_effector_link` 帧对齐、`use_sim_time`、`/scene/fused_cloud` 发布器）。

### 阶段四：C++17 实时运行时核心重构 + MuJoCo 真机实时数字孪生监测
1. 在既有 ROS 2 包内以 `ament_cmake` + `ament_cmake_python` 混合构建 C++17 + Eigen 3.4 实时核心：
   - `cs625_motion_adapter`：常驻 MoveIt 规划执行服务（消除 19 处 `subprocess` 冷启动，单段 `<0.2 s`）+ 125–1000 Hz 实时 6-DOF 导纳插装/拖拽节点；
   - `cs625_sensor_adapter`：1 kHz C++17 KWR75 串口驱动与在线重力补偿 + 60 fps 眼在手外 USB 感知节点；
   - `cs625_target_perception`：纯 C++17 + Eigen 3.4 高速点到面 CAD ICP 与 6×6 Hessian 协方差节点（`<150 ms`）。
2. `sim_mujoco/digital_twin_monitor.py`：100+ Hz 订阅真机 `/joint_states`、夹爪、位姿与六维力，驱动 `mujoco.studio` 实时镜像真机姿态、六维力箭头、碰撞高亮与运动前轨迹碰撞预演。

### 阶段五：统一 Web 工业控制台（`cs625_hmi`，单端口 `:7800`）
1. Starlette + Uvicorn + WebSockets 后端 + 原生模块化前端（浅灰工业仪器 / 深岩灰 SCADA 一键切换、严格 4 档字号 `11/13/15/22px`、`tabular-nums` 防抖数字、60 fps Canvas 示波器、常驻安全互锁与急停顶栏）。
2. 单窗口整合 5 个工程工作区（作业主控 / 力控与拖拽 / 夹爪与外设 / 双相机 NBV / 数字孪生与 MuJoCo 仿真），验收后归档旧 5 套 UI 并精简 `.vscode/tasks.json`。

### 阶段六：论文 5.5 节选做扩展（24 核 CPU 低维状态变阻尼 RL 消融）
1. 仅在阶段二解析导纳全达标后执行；18-D 低维状态 → 3–6 D 无源有界正定阻尼缩放 $B_t = \text{diag}(\alpha_t) B_0$，24 核 CPU 训练 50k–150k 步，与阶段二定参数导纳同随机种子配对消融比较。

---

## 三、分阶段量化验收标准

| 阶段 | 核心判据 |
|---|---|
| 阶段一 | `AGENTS.md ≤ 15 KB`；`pytest` / `check_docs.py` / `contract_checks.py` 全绿；`ft_latency_probe --dry-run` 正常退出；工作区零 `.dsh*` 残留 |
| 阶段二 | Gate-0 外撑 240→292 mm 抬升位移 `<1.0 mm`、倾角 `<0.5°`（负对照留桌）；Gate-1 绕枢轴 444.6 mm 插入 30 次导纳显著优于开环、保护触发 = 0、产出接触混淆矩阵与高速轨迹节拍；导纳拖拽虚拟墙与死人开关有效 |
| 阶段三 | 眼在手外任意位置粗定位 + 动态避障生效；6-DOF 遮挡 NBV 真实 ICP 误差严格收敛、IK/碰撞违规 = 0、输出真机限值复筛率；全流程一镜到底 `<120 s`；ROS 2 NBV 包编译与测试全绿 |
| 阶段四 | C++17 常驻规划执行器 `<0.2 s`；实时导纳循环 `≥125 Hz`；C++17 Eigen ICP `<150 ms`；数字孪生镜像 `≥60–100 Hz` 含轨迹碰撞预演 |
| 阶段五 | 双工业主题切换、4 档统一字号、60 fps 示波器、带件硬锁与双重确认拦截全部测试通过，5 个工作区接真数据 |
| 阶段六 | 同种子配对消融报告产出，无源界违规 = 0，主线解析导纳零回归 |
