# Agent Memory（精简权威版：每次开工必读的现行唯一口径 + 硬规则）

> 最后更新：**2026-12-29**（里程碑收口：新版 220 ms `C_RL` 连续真机 `SEATED` `61.30–63.31 s`、全链路提效稳态 ~`127 s`、单进程无缝退槽回桌与 MoveIt `"workpiece"` 卸载清零、空载力矩上限 `30.0 N·m` Python/C++17 单源收口、置顶星标日志制度落地；2026-10-21 ～ 12-26 历史条目存档于 `docs/agent_memory_history.md`）。

---

## 一、工作铁律与边界

- **先确认后执行**：几何尺寸、位姿、速度档、参数冲突不确定时先读权威源，仍不明则向所有者明确提问，禁止自行假设或静默覆盖。
- **单一真相源与改干净**：任何常量/位姿/键全仓只有一处权威定义（`config/tasks/common.yaml`、`config/handeye/tcp_to_camera.json`、`config/real/camera_intrinsics.json`、`config/cell_tables.yaml`）；改定义必须全仓 grep 消费方并同步单测与文档。
- **现场与离线分级隔离**：真机现场用独立短对话聚焦执行、观数、止损与记录；单文件孤立小修（单个阈值、提示文案、局部止损）可现场改完最小验收后继续；跨多文件状态、安全区间、运动/力控核心或 URDF/SRDF 改动必须停机回离线主对话分片回归。
- **反自证 Mock 集成验收与同类排查**：改动轨迹导出、执行器 JSON、安全包络、防呆/恢复逻辑或跨进程接口，必须喂给真实消费端、编译后 C++17 节点与 MuJoCo 闭环测试（配合 `pyflakes` 静态检查），查出一处缺陷必须横向扫清全部同类分支。
- **真机节奏与等待上限**：一次调用干一件事；真机运动后台执行、下发即报、完成即报数字；任何真机动作超过 1 分钟无反馈必须停机报告；不自动重挂 `external_control`（手拖/中止后人工执行 `scripts/rehang_after_manual.py --apply --accept-drift`）；动臂前核查 WSL 时钟无倒退（`dmesg | grep -c "Time jumped backwards"`）。
- **日期、待办与台账**：跨零点（00:00–06:00）工作归开始那天；唯一待办在 `docs/TODO.md`（不同步 Obsidian）；唯一口径冲突台账在 `docs/QUESTIONS.md`；工作日志在 `docs/worklogs/YYYY-MM/` 并经 `scripts/sync_worklog.sh [--stars 0|1|2|3]` 以置顶星标（`⭐⭐⭐YYYY-MM-DD_标题.md`）镜像至 Obsidian。

---

## 二、安全红线（最高优先级，全部由代码强制）

1. **动臂前四项体检全真**：`safety_mode = 1 (NORMAL)`、`robot_mode = 7 (RUNNING)`、`arm_controller` active、`python3 scripts/control_health.py` 四项全 True；当前状态 `/check_state_validity` 若报告任何接触严禁规划或运动，严禁屏蔽碰撞对。
2. **抓取前防自碰撞与前端撞桌，抓取后防携带工件撞环境**：
   - 未抓件前检查物理前端 `tool0_motor_guard`（法兰前 `+229.5 mm`，高于虚拟 TCP `+99.5 mm` 约 `125 mm`）与三重自碰撞（MoveIt SRDF + MuJoCo + C++17 20 点 FK 间隙 `≥ 20 mm`）；抓取前须向 MoveIt 注入实测静态工件盒 `real_cell_workpiece_static`。
   - 抓件后切换 `workpiece` 负载并校验 C++17 完整 `454.6 × 131 × 465 mm` 携带工件包络与底座 `8.5 cm` 银色配重块禁区。
3. **分层关节安全区间（`config/tasks/common.yaml:safety_limits`，`scripts/safety_limits.py` 单一加载）**：

| 关节 | `loaded` 带载/常规 | `unloaded_observe` 空载观测/高空预抓 | 约束要点 |
|---|---:|---:|---|
| J1 肩转 | `−110° … +150°` | `−110° … +150°` | 非对称放开 `+J1` 覆盖右 3/4 木桌，插槽侧守死 `−110°` |
| J2 肩抬 | `−135° … +15°` | `−135° … +15°` | 禁手臂横伸桌面高度 |
| J3 肘 | `−160° … −45°` | `−160° … −45°` | 禁过度折叠与直伸奇异 |
| J4 腕1 | `−120° … +120°`（硬 ±160°） | `−165° … +165°` | 规划建议 ±120° 防绞线 |
| J5 腕2 | `−120° … +120°` | `−150° … +150°` | SRDF 已清除 `tool0↔wrist_1/2` 盲区，配合 ≥20 mm 自间隙 |
| J6 腕3 | `−160° … +160°` | `−165° … +165°` | `\|J6\| > 170°` 禁止翻转分支 |

4. **速度、加速度与行程硬闸**：
   - 非白名单近件默认 `MAX_JOINT_SPEED_RAD_S = 0.10` rad/s；单段行程保护 `MAX_JOINT_DELTA_RAD = 0.44` rad（25°，白名单自由空间换位除外，大幅改构型需打印 6 轴角并获同意）；速度滑块默认 `DEFAULT_FRACTION = 1.00`（100%，`--time-scale` 不再叠加速度）。
   - **2026-12-27 现行分级速度**：装入空载安全换位与高空预抓默认 `HARD_MAX_JOINT_SPEED_RAD_S = 0.30` rad/s（`17.2 °/s`）；带件搬运硬锁 **`≤ 0.20 rad/s`** 且平滑加速度 **`≤ 0.12 rad/s²`**（消除发飘微振）；取出任务全段降档 **`≤ 0.20 rad/s`**；手动低速调试档（`0.05/0.10/0.15`）全阶段服从。
   - **低空防侧扫**：工件附近先竖直抬至 `SAFE_HEIGHT_Z = 0.53` m（`lift_before_lateral()`）或走高位走廊 `[0.76, 0.48, 0.90]` m；`< 200 mm` 近件禁用关节空间直插。
5. **物理防掉件与急停**：`scripts/pipeline/safety_guards.py` 在持件、`KWR75 > 110 N`、夹爪开度 `≥ 35 mm` 或臂动时一律拒闭爪/归零；释放 9.85 kg 工件须显式 `--allow-release` 走四重闭环校验；力矩上限空载 **30** / 带件 **45** N·m（`common.yaml` 单一来源，Python 与 C++17 同步读取，连续 3 帧）；执行器触发 `EFFORT_DEAD` / `FIRST_POINT_FAR` / `DROP_DETECTED` 50 ms 零回摆锁停并写入 60 s 急停冷却（放回桌面落桌末段通过 `drop_guard_until_seg` 豁免正常卸重）。

---

## 三、物理真值与算法权威口径（2026-12-29 现行）

| 项目 | 现行唯一权威值 | 权威源 |
|---|---|---|
| **主线架构** | 效率主线（`run_task.py --mode efficient` + `run_pick_and_place.py` + `load_efficient.yaml`）+ MuJoCo 4.1 统一仿真（`sim_mujoco/`）+ C++17 实时核 + Web 控制台（`cs625_hmi/` `:7800`）；示教与旧 UI 已停用归档 | ADR-006、`docs/README.md` |
| **坐标系与末端实体** | `tool0` = 法兰 `+45 mm`；TCP `my_end_effector_link` = 法兰 `(-30.5, 0, +99.5) mm`；工件底部双滚轮旋转枢轴 = 法兰 `(-46.0, 0, +375.5) mm`（相对 TCP `(-15.5, 0, +276.0) mm`）；`tool0` 保护座前伸至法兰 `+229.5 mm` | `config/tasks/common.yaml`、`docs/reference/post_upgrade_inputs.md` |
| **质量与形锁夹持** | 工件 **9.85 kg** / 下游工具 **5.897 kg** / 空载 **6.409 kg** / 带件 **16.259 kg**；扶手内跨 **244.0 mm**，闭合 **240.0 mm**（单侧间隙 `2.00 mm`），撑紧指令 `52.0 mm` = 外跨 **292.0 mm**（行程 `0–30 mm/侧`） | `config/tasks/common.yaml` |
| **对称抓取与防拖拽** | `grasp_in_workpiece_frame` = `[-208.500, +12.464, -96.751] mm`、零倾角 `[0, 0, -0.707107, 0.707107]`（同步 C++17 `kCarriedWpPtsTcp`）；L 型防擦碰入把：`+10 mm` 纯竖直下降 → 水平滑入至 **`grasp_final_backoff_tool_x_m = 0.0 mm`**（STL 实测保护座净空 `+1.04 mm`、双指背面缝隙 `2.04 mm`）→ 两段慢撑对中（先 `10 mm/s` 轻撑至 `6.0 mm` = `246 mm` 停 `0.20 s`，再 `35 mm/s` 涨紧至 `292 mm`） | `config/tasks/common.yaml`、`scripts/calibrate_grasp_trim.py`、`scripts/run_pick_and_place.py` |
| **手眼与 KWR75 标定** | 手眼 `T_tcp_cam = [125.74, 43.01, 18.44] mm`（彩色光学系，留出 **0.50 mm / 0.043°**）；KWR75 重力质心空载 `6.353 kg` / 带件 `15.747 kg @ [-50, -6, 83] mm`，12-26 重校零偏 `[-5.01, -39.81, +2.41] N`（7 姿态 RMS `0.947 N`），每次力控实验前仍静止 tare | `config/handeye/tcp_to_camera.json`、`config/real/ft_sensor_calibration.json` |
| **异构双视觉感知** | **眼在手外**：60 fps 顶置 USB（`VID_0C45&PID_6370`，三桌 3D ROI + 金属低饱和度 `S≤95`/红边 `S≤65` 防红布粘连 + 木桌 `Y∈[0.46,1.38]`/`R≤1.42 m` 物理可达边界 + 核心桌面 WB 隔离 + 干净空桌持久化 `runtime/overhead_empty_bg.png` + `ARM_OCCL` 禁发位姿与 `8 s` 超时 + 卸件无条件清零 + 原子 `track_locked` + 联合接管校验）。**眼在手内**：C++17 `< 250 ms` 联合 RGB-D 6-DOF（木桌三维围栏 `Y∈[0.42,1.55]` 防插槽台误锁 + 42 mm 深跳变 Z-buffer 轮廓 + 迹归一化 2D/3D `SE(3)` Gauss-Newton + 早停 `edge≤3.0/3.5 px`）+ 固定插槽近距 `slot_fine`（2 组中位数进程内共享采集 + `1.5 s` 停稳 + RGB 端板定向梯度 Y 融合） | `overhead_usb_observer_node.cpp`、`fast_cad_icp_capi.cpp`、`scripts/measure_object.py`、`scripts/perception_6dof.py`、`scripts/pipeline/perception_nbv.py` |
| **插装位姿与 125 Hz 力控** | 实时实测 `slot_origin` 为 `pre_insert / insert / straighten` 唯一推导权威；`T_S_TCP = diag(-1, 1, -1)`、`INSERT_TOOL_X_BACKOFF_M = 0.0`、行程 `450 mm / ΔZ = 444.6 mm`。**定版解析导纳 `B`**：`B_xyz = [4000, 3000, 1600]`、`K_xyz = [19.5, 19.5, 0]`、`B_rx/ry/rz = 450/380/500`、`K_rx = 3.0`、`deadband = 2.0 N / 0.85 N·m`、`entry_tilt = -9.5°`、进给 `12 / 16 / 2.5 mm/s`、11 节点 PCHIP 样条（深槽 `dy` 渐收至 `-0.25 mm`）、`BOTTOM_CONTACT` 单边让位与 `≤0.40 mm` 上抬、`abort_force_n = 50.0 N`、`wrench_stale_ms = 150 ms`、`STRAIGHTEN` 软上限双向泄荷（`11.5 s`）、`RIM_SEARCH ≤ 110 mm`、单源 `PivotAdmittanceParams.from_common_yaml()`。**2026-12-28/29 全 220 ms 滞后 `C_RL`**：MuJoCo 6 组配对 **`178/180 (98.9%)`**（全 6 组 `-8.6%–11.7%`），**2026-12-29 真机首次完整 `SEATED`（`121722`：`63.31 s` vs `B 72.25 s` 快 `12.4%`，`peak_fz = 30.72 N` vs `B 33.20 N`，终角 `-0.91°`）** | `config/tasks/common.yaml:insert_admittance`、`sim_mujoco/force_control_core.py`、`sim_mujoco/rl_variable_damping.py`、`admittance_math.hpp`、`scripts/real_roller_admittance_insert.py` |
| **异常恢复与停机位** | 插槽内退槽 `retreat_from_insert_trace.py` 默认 **`25.0 N·m / 60.0 N`** + 浅槽顶部（`≤80 mm`）无卡顿重力静差放行 + `--chain-return` 单进程无缝直连 `return_workpiece_to_table.py` + `release_on_table_and_exit.py`（同步 `/apply_planning_scene` 卸载权威 `"workpiece"` + 清除 `real_cell_workpiece_static`，保留避碰）；真机已硬拦截旧开环 `unload`（`run_task.py` + `cs625_hmi` 双重拦截）并加 `run_task` 单实例 `flock` 锁与录数器归属保护。常驻位 `standby_dual_table = [35, -55, -115, -70, 115, 75]°`；15 cm 白色海绵托盘长期停机位 `[78, -116, -117, -37, 90, 78]°`；免垫块悬空 `[35, -80, -135, -75, 90, 35]°` | `scripts/retreat_from_insert_trace.py`、`scripts/return_workpiece_to_table.py`、`scripts/release_on_table_and_exit.py`、`scripts/run_task.py`、`scripts/goto_park_pose.py` |
| **三张实测桌台与换视角** | `config/cell_tables.yaml` 单一源（`workpiece -0.10472 / slot -0.03981 / base 0.00000 m`）；换视角优先前三轴平移、禁止无谓大转腕（J5/J6 变化 `> 30°` 须停查） | `config/cell_tables.yaml`、`scripts/nbv_from_reference.py` |

---

## 四、高频踩坑速查（详见真机手册 108 条）

1. **绝不直接把 `corr_x/corr_y` 叠回 `nominal_spline_knots`**：会引发三次样条过冲与 `ry` 耦合导致 421 mm 槽底楔紧；重拟样条必须走 `scripts/fit_spline_from_seated_trace.py` 精确 FK 逆解 + MuJoCo CRN 对照验证。
2. **绝不把旧 2026-11-24 抓取快照注入 `T_S_TCP`**：会引入 `-0.412°` ZX 滚转与 `-5.3 mm` Y 偏，直接导致 417 mm 同向撞壁。
3. **固定竖直插槽勿拉远拍摄**：远至 `0.91 m` 会让结构光噪声放大 2.15×、Y 向漂移 1.4–2.2 mm；保持近距 `common.yaml:slot_fine`（`[0.888, +0.082, 0.807]`），仅在多角度/移位插槽下自动切近距动态 NBV。
4. **C++17 执行器轨迹契约**：冷启首段 `launch_hold_sec = 1.0 s`、连续热段（≤20 s 闲置）自动 `warm_launch_hold_sec = 0.5 s`（中止后复位回冷启）、`header.stamp = (0, 0)`、纯 `positions + velocities`、`path_tolerance = 0.20 / 0.25 rad`；空载力矩兜底上限已由 `common.yaml` 统一收敛至 **`30.0 N·m`**（`safety_limits.load_effort_limits()` → Python 执行器 + `start_real_stack.sh` 注入 C++17，保留 KWR75 / `J4≤10.5` / 带件 `45.0` 不变），`on_table_smooth_l_exit` 加速度 `0.15 rad/s²`、`withdraw -> standby` 空载返程保持柔顺 `0.22 rad/s` & `0.22 rad/s²`；执行前由 `sync_command_position` 同步控制起点。
5. **离线 pytest 跨进程 FastDDS**：由 `test/conftest.py` 自动隔离 `ROS_DOMAIN_ID=101` 并绑定单网卡 `SHM + UDPv4`，既规避 WSL2 多网卡发现偶发超时，也绝不串扰在线真机或覆写 `runtime/overhead_empty_bg.png`。
