# 工作日志：真机短窗排障（20261226_152058）与执行器冷启动、顶置相机、控制台分流、KWR75 归零 4 切片整改

> 类型：WORKLOG｜日期：2026-12-26｜工作区：`/home/oy/projects/cs625-active-perception`（分支 `main`）｜硬件：14:54–15:26 为独立短窗真机上电复核（留存归档 `20261226_152058_real_load_efficient`，期间未发生碰撞，发现异常后即时停机关驱动）；15:32 起全部为全离线重构、C++17 编译与真实二进制集成测试、浏览器真点核验（零真机运动，顶置 USB 保持断电）。

## 14:54 阶段 1：短窗真机联调复核与 5 类真实根因定位（`20261226_152058`）

- **现场现象**：拉起真机驱动与控制台后，在 `真机 ROS 2` 模式点击 `① 感知并预演`（15:20:58），`observe:workpiece_coarse_efficient` 耗时 `7.4 s` 通过；随后进入 `nbv:workpiece` 时 C++17 规划执行器下发轨迹后机械臂无有效位移并迅速中止（`result_code=1`）。同步暴露出控制台预演按钮是否动臂含义不清、顶置 USB 画面明显偏青绿且空桌时把后侧窗帘褶皱误锁为工件、KWR75 节点缺少 `/ft_sensor/tare` 导致仅前端本地归零，以及归档 `summary.md` 在失败运行中打印 `结果：ok（结果码 1）`。
- **日志溯源定位的 5 条底层根因**：
  1. **C++17 执行器缺冷启动停驻与非零时间戳**（`driver_145440.log:309-313`）：`arm_controller` 在 `1798269674.5064 s` 接单后 `1.281 s` 内以 `State tolerances failed for joint 3: Position Error: 0.150299 > 0.150000` 中止，`timeseries.csv` 全程位移 `0.00000 rad`。原因是 Elite CS625 冷启动伺服唤醒约需 `1.0–1.5 s`，而 `persistent_planner_executor.cpp` 未像 `execute_assembly_chunks.py` 那样插入 `1.2 s` 首段静止锚点 `launch_hold`，且在异步 `/check_state_validity` 之前就把 `header.stamp` 设成 `now()`，并填写了与分段三次样条不一致的 `accelerations`；同时未在首动前检查命令/实测位置漂移，MoveIt 规划请求在 `start_positions is None` 时未设 `is_diff = True`。
  2. **顶置 USB 手动色温与 60 fps 过载**：`overhead_usb_observer_node.cpp` 硬编码 `CAP_PROP_AUTO_WB=0 / 4600K` 导致 LED 照明下整帧偏绿；`60 fps` 经 `usbipd` 转发持续出现 `Corrupt JPEG data`；桌区多边形延伸至 `Y=1.35 m` 吃进后侧窗帘，单帧放宽锁定把窗帘误判成空桌工件，且 `/capture_background` 直接覆写被 git 跟踪的 `config/real/overhead_empty_bg.png`。
  3. **Web 控制台真机按钮意图混杂**：顶栏旧的 `模式: 3D 预演 | 确认执行` 分段开关与三步流并行存在，用户误以为 `① 感知并预演` 完全不动臂，且缺乏明确的「纯离线 3D 预演（不动真机）」入口。
  4. **KWR75 Windows/串口桥缺 `/ft_sensor/tare` 与 `/ft_sensor/wrench_compensated`**：`scripts/ft_sensor_node.py` 只发 `/ft_sensor/wrench`，点击控制台归零时只能走面板局部软件偏置，C++17 导纳节点收不到补偿力矩流。
  5. **录制器 `cmd_stop` 未同步 `result` 字段**：`experiment_recorder.py` 在 `--result-code 1` 时只更新了 `result_code` 与 `status`，漏改 `result` 与 `summary.md`，连带 `docs/evidence/experiment_index.md` 将本次失败运行记成了 `ok`。

## 15:35 阶段 2：Slice 1 — C++17 执行器 1.2 s 冷启动停驻与零模拟 ROS 2 实测（`c628113`）

- **改动文件**：`src/cs625_motion_adapter/src/persistent_planner_executor.cpp`、`scripts/start_real_stack.sh`、`scripts/run_pick_and_place.py`、`test/test_cpp_executor_launch_hold_and_parity.py`。
- **关键改动**：
  - `persistent_planner_executor.cpp` 新增 `launch_hold_sec`（默认 `1.2 s`），在每条轨迹首部锚定 `q_live` 静止停驻，全部 3 处 `FollowJointTrajectory` 下发点改为 `header.stamp = (0, 0)`、仅填 `positions + velocities`（清空不一致的 piecewise `accelerations`，由控制器做精确 $C^1$ 三次埃尔米特插值）、默认 `max_joint_accel_rad_s2 = 0.35`、`path_tolerance = 0.20 / 0.25 rad`、`goal_tolerance = 0.015 rad`；
  - `scripts/start_real_stack.sh` 同步传参 `-p max_joint_speed_rad_s:=0.20 -p max_joint_accel_rad_s2:=0.35 -p launch_hold_sec:=1.2`；
  - `scripts/run_pick_and_place.py` 首动前执行一次 `sync_command_position.py` 对齐检查，修复 MoveIt `start_state.is_diff = True` 空关节消息警告，并显式下传 `launch_hold_sec: 1.2`。
- **实测验收**：重新编译 `cs625_motion_adapter`，新增 `test/test_cpp_executor_launch_hold_and_parity.py` 直接启动编译后 C++17 可执行文件对接真实 ROS 2 ActionServer 与延迟 `/check_state_validity`，验证零时间戳、1.2 s 静止停驻、空 `accelerations` 与路径容差全部吻合（`2 passed in 2.12s`）；全量回归 `689 passed, 1 skipped` 后提交 `c628113`。

## 15:44 阶段 3：Slice 2 — 顶置 USB 恢复自动白平衡、30 fps 稳流与防窗帘误锁（`4042f0a`）

- **改动文件**：`src/cs625_sensor_adapter/src/overhead_usb_observer_node.cpp`、`scripts/start_real_stack.sh`、`test/test_overhead_live_frames_cpp.py`、`test/test_slice2_perception_and_overhead_roi.py`（并还原被覆写的 `config/real/overhead_empty_bg.png`）。
- **关键改动**：
  - 取消手动 `4600K`，切回 `CAP_PROP_AUTO_WB = 1` + 15 帧启动 AWB 稳定窗口与 ROI BGR/偏色日志；默认 `placement_mode="upright"`、`fps=30.0`（消除 `usbipd` MJPEG 丢帧坏包并与 `30 Hz` 主循环对齐；硬件 60 fps 需原生 USB 带宽且当前任务 30 Hz 已远超运动节拍）；
  - 收紧桌区投影多边形 `Y <= 1.24 m` 与有效工件中心 `Y ∈ [0.42, 1.16] m`，彻底剔除后侧窗帘；初锁须同时满足 `IoU >= 0.48 && Edge <= 4.5 px` 且连续 3 帧空间一致（`<= 35 mm, <= 10°`），失锁采用 4 帧迟滞（`IoU < 0.30 || Edge > 9.0 px`）；
  - 运行时背景采集仅写入 gitignore 保护的 `runtime/overhead_empty_bg.png`（启动读取时若不存在再回落到 `config/real/overhead_empty_bg.png`），不再弄脏工作树；顺手修复了非新帧 `tick()` 中 `last_wp_iou` / `last_edge_px` 局部变量重置导致的告警 JSON 闪烁。
- **实测验收**：重编 `cs625_sensor_adapter`，通过 `test/test_overhead_live_frames_cpp.py` 直接启动编译后 C++17 节点推流真实帧（含实拍工件、空桌加窗帘扰动与 `/capture_background`），确认工件稳定锁定、窗帘扰动零误锁、仓库跟踪背景文件零修改（`2 passed in 9.90s`）；全量回归 `691 passed, 1 skipped` 后提交 `4042f0a`。

## 15:52 阶段 4：Slice 3 — Web 控制台真机三操作清晰分流与 1440 px 浏览器逐按钮真点验收（`9c6c5f5`）

- **改动文件**：`cs625_hmi/server.py`、`cs625_hmi/static/index.html`、`cs625_hmi/static/styles.css`、`cs625_hmi/static/app.js`、`test/test_hmi_real_preview_isolation.py`。
- **关键改动**：
  - 移除真机模式顶栏易混淆的 `模式: 3D 预演 | 确认执行` 分段开关（`#actionGroup`），并在真机待命态隐藏底部 `#missionPrimaryBar`；
  - 新增 `POST /api/mission/plan_preview_only`（严格只下发 `--plan-only`，绝不带 `--confirm`，`moves_robot: False`，MoveIt 离线 `< 100 ms` 返回 HTTP 503）；
  - 主面板直出三枚带明确动作徽章的独立按钮：**纯离线 3D 预演 `[不动真机]`**、**① 动臂拍照并预演 `[仅拍照]`**、**② 确认执行抓插 `[动臂抓插]`**（未通过预演默认禁用）；原阶段勾选表折叠进 `<details id="rosAdvancedPhases">`（`高级：按勾选阶段直跑`），并拆分明确按钮「预演所选（不动真机）」与「确认执行所选（动真机）」；
  - 浏览器截图复核顺手发现并修复：1440 px 顶栏环境/负载徽章裁切（改为紧凑 `环境 14.9k/196h` 并调窄间距）、3 列栅格断行点由 `1400 px` 调整至 `1320 px`、视觉页顶置标签由 `60fps` 同步为 `30fps`。
- **实测验收**：16 项 HMI 单测通过；在真实浏览器（`1440×900`）对 `http://127.0.0.1:7802/` 逐个实点仿真启动/停止/复位、切真机、点【纯离线 3D 预演】（637–694 ms 快错弹出红字提示）、展开高级阶段表并点【预演所选（不动真机）】（670 ms 快错）、切换力控与视觉页，全程 0 JS 报错并亲眼复核截图确认 1440 px 顶栏零裁切、三列并排；全量回归 `693 passed, 1 skipped` 后提交 `9c6c5f5`。

## 16:02 阶段 5：Slice 4 — KWR75 `/ft_sensor/tare` 物理隔离归零、录制器失败口径统一与全仓收口

- **改动文件**：`scripts/ft_sensor_node.py`、`scripts/experiment_recorder.py`、`docs/evidence/experiment_index.md`、`docs/agent_memory.md`、`test/test_ft_tare_and_recorder_status.py` 与本日工作日志。
- **关键改动**：
  - `scripts/ft_sensor_node.py` 在串口与 Windows COM7 两种数据源均接入 `SessionTareState`（最近 10 帧均值会话归零），新增发布 `/ft_sensor/wrench_compensated`（RELIABLE depth 50，兼容 `SensorDataQoS` 与 RELIABLE 订阅端）与 `/ft_sensor/tare`（`std_srvs/srv/Trigger`）；**严格保持 `/ft_sensor/wrench` 原样物理重力输出**，确保 C++17 `DROP_DETECTED >= 120 N` 与控制台带件迟滞检测不受归零影响；
  - `scripts/experiment_recorder.py` 在 `cmd_stop --result-code` 时同步写回 `result`（`ok`/`failed`）、`status`（`OK`/`FAIL`）并就地修正 `summary.md` 结果行，`render_summary()` 同步增加非零结果码防御归一；更正 `docs/evidence/experiment_index.md` 中 `20261226_152058_real_load_efficient` 状态为 `failed`。
- **实测验收**：`scripts/ft_sensor_node.py --self-test` 通过，新增 `test/test_ft_tare_and_recorder_status.py` 通过真实 ROS 2 `Trigger` 服务调用与 `SensorDataQoS` 订阅验证（归零后 `/ft_sensor/wrench` 保留 `-47.8 N` 物理重力，`/ft_sensor/wrench_compensated` 精准输出 `+15.0 N` 净接触力；录制器失败运行 `run.json` 与 `summary.md` 一致输出 `failed / 结果码 1`），相关测试 `33 passed in 0.78s`。

## 16:48 阶段 6：16:12 / 16:15 真机归档 4 切片离线整改与逐片验收（`0b57ffb` / `21701e7` / `332bb75` / `666bc61`）

针对 16:12–16:16 两轮真机联调（`20261226_161205_real_load_efficient` 感知段 `52.42 s` 全绿、`20261226_161528_real_load_efficient` 抓取段暴露 9 项缺陷），全程离线完成 4 个独立可回滚切片并经 `pre-commit` 全仓测试与浏览器真点验收：

1. **Slice A — STL 双扶手严格对称抓点与微调工具（`0b57ffb`）**：
   - 改动：`config/tasks/common.yaml`、`src/cs625_motion_adapter/include/cs625_motion_adapter/admittance_math.hpp`、`sim_mujoco/gate0_grasp_spike.py`、`scripts/calibrate_grasp_trim.py`、`test/test_stl_grasp_symmetry_and_trim.py`。
   - 结论：将 `grasp_in_workpiece_frame` 由 `2026-11-24` 偏左旧示教快照（+Y_tcp 左指干涉 `-0.127 mm`）切换为 `弹仓_装配导出.STL` 严格对称中心 `[-208.500, +12.464, -99.000] mm` 与正交零倾角 `[0, 0, -0.707107, 0.707107]`（`source: cad_stl_handle_symmetry_20261226`），同步重算 `grasp` / `pre_grasp` / `grasp_q` / `joints_deg_at_verification` 与 C++17 `kCarriedWpPtsTcp`（严格 Y 对称 `±0.2280 m`）。实测左右间隙恢复 `2.000 / 2.000 mm`（不对称度 `0.000 mm`），重编 `cs625_motion_adapter` + `test_admittance_cpp` + MuJoCo 进槽 0 初始接触，全仓 `700 passed`。
2. **Slice B — 顶置 USB `BG_TINT` 禁障、臂遮挡冻结与在爪 FK 投影（`21701e7`）**：
   - 改动：`src/cs625_sensor_adapter/src/overhead_usb_observer_node.cpp`、`scripts/pipeline/grasp_and_transit.py`、`cs625_hmi/ros_bridge.py`、`cs625_hmi/server.py`、`cs625_hmi/static/index.html`、`cs625_hmi/static/app.js`、`test/test_overhead_live_frames_cpp.py`。
   - 结论：`bg_tinted==true` 或 `!enable_corridor_obstacle` 时硬静音走廊障碍并显示 `BG_TINT · OBS_MUTED`；缩窄纯空中走廊 ROI 并扣除铝桌前沿/桌缝带 + 3 帧 `≤80 mm` 防抖；机械臂遮挡木桌时保持 `HOLD [ARM_OCCL]` 不掉锁；收到在爪事件切换 `IN-HAND FK` 实时投影 465 mm 工件轮廓并算 `in_hand_edge_px`；`grasp_and_transit.py` 双保险检查 `bg_tinted`，控制台补齐【采空桌背景】与【走廊避障】开关。重编 `cs625_sensor_adapter` 并经编译版 C++17 二进制实测（`7 passed`），全仓 `702 passed`。
3. **Slice C — KWR75 姿态随动实时重力补偿、`< 1 ms` 进程内同步与 `9/5` 续跑修复（`332bb75`）**：
   - 改动：`scripts/ft_sensor_node.py`、`scripts/run_pick_and_place.py`、`scripts/run_task.py`、`test/test_ft_gravity_comp_and_fast_sync.py`。
   - 结论：`ft_sensor_node.py` 双模式接入单源 `cs625_fk(q)` 实时重力补偿（空载 `6.353 kg` / 带件 `16.203 kg` + 组合质心）及 `/ft_sensor/set_carrying`，`/ft_sensor/tare` 对重力补偿后近 10 帧残差归零，`/ft_sensor/wrench` 保持原样物理重力；`run_pick_and_place.py` 用进程内 `< 1 ms` `fast_check_command_position_sync()` 取代 `12.67 s` 子进程并消去 `grip` 冗余状态查询；`run_task.py` 修复局部 `--phases` 的 `9/5` 续跑总数。ROS 2 真实链路验证大角度转腕补偿误差 `< 0.05 N`，全仓 `705 passed`。
4. **Slice D — 桌上 L 型逆退脱困、报错可读化与 3D 预演自动收口（`666bc61`）**：
   - 改动：`scripts/release_on_table_and_exit.py`、`cs625_hmi/task_catalog.py`、`cs625_hmi/sim_runtime.py`、`cs625_hmi/server.py`、`cs625_hmi/static/index.html`、`cs625_hmi/static/app.js`、`test/test_on_table_recovery_and_hmi_ux.py`。
   - 结论：新增桌上未离桌安全脱困脚本（槽内/悬空拒止 `REFUSED_NOT_ON_TABLE`，木桌落座区松爪 `≤242 mm` → 切空载卸附着 → `+tool_X +8.5 mm` 退把 → `+260 mm` 竖抬 → 回 `standby_dual_table`，输出 chunk 经真实 `execute_assembly_chunks.py` 解析验收）；控制台恢复区加入【⓪ 桌上未离桌脱困】并按三种工况分流提示；规划完立即同步校核 `PASS/BLOCK`、回放不阻塞左侧面板并在播完停留 `2.5 s`（`DONE_AUTO_RETURN`）后自动恢复实时数字孪生；失败报错优先读取 `phase_log_*.json` 真实 `phase: detail`。经 `1440×900` 真实浏览器逐按钮实点（仿真启停复位、真机模式走廊避障/采空桌背景/纯离线预演快错、带件急停恢复区 `#btnRecReleaseOnTable` 确认框及视觉页采背景），0 JS 报错、零裁切，全仓 `709 passed, 1 skipped`。

## 21:14 阶段 7：晚间真机实测排障（`211442`–`220951`）与 4 切片离线整改（`508a94b` / `61181e3` / `d5c40da` / `a68e9f6`）

- **晚间现场实测与深挖出的隐蔽缺陷**：晚间完成 5 轮真机试验（`20261226_211442` 感知 48.69 s 通过，`211951` / `213058` / `215007` / `220951` 完整跑通感知、抓取、高位搬运至 `pre_insert` 并切入柔顺插装），实证主流程整体可行，同时定位出 12-25 激进调参引入的插装延迟振荡（`B_xy=1400 < 2 K_env τ / π ≈ 2800 N·s/m`、`12-26` 新抓点未同步到 `pose_math.py:T_S_TCP` 引发 `+0.41°` 槽内斜卡）、`20–24 s` 冷启动子进程空耗、窗口 A 死分支（检查 `"workpiece"` 而非 `"workpiece_fine"`）与复用插槽缺窗口 B、放回桌面落桌卸重触发 C++17 `DROP_DETECTED` 写 60 s 急停冷却锁死后续松爪、HMI 50 Hz `/joint_states` 与 `self._lock` 互斥引发 `120–150 s` 抖动、顶置相机在 `carrying true→false` 后滞留 `IN-HAND FK`、Step ② 缺 `--allow-release` 可选放行，以及 KWR75 11 天零点漂移（`Fy` 漂移 `+30.70 N` 抬高空载 `|F|` 至 `67–71 N`）。
- **离线 4 切片逐片实施与零模拟实测提交**（全程零真机运动，未 push）：
  1. **Slice 1 — 抓点/`T_S_TCP` 解析对齐与 12-24 延迟稳定插装基线（`508a94b`）**：同步 `common.yaml:grasp_in_workpiece_frame`（`z=-0.096751 m`）与 C++17 `kCarriedWpPtsTcp`；`pose_math.py:T_S_TCP` 改为从 `common.yaml` 解析换算，消除槽内 `3.35 mm` 对角斜卡；恢复 `B_xyz=[3000,3000,1500]`、`-9.5°`、`entry_slot_x_offset_mm=0.0`、`in_slot_y_center_enabled=false`、`rim_search<=110 mm` 与稳态进给 `16/10/4.0 mm/s + 10 s straighten`；补齐 `ext_w` 修复、槽区 AABB `margin_z_m=0.015` 与 `pre-commit` `pyflakes` 未定义名静态检查。重编 `cs625_motion_adapter` + `test_admittance_cpp`（`FK_err=0.00875 mm`），全仓 `713 passed, 1 skipped`。
  2. **Slice 2 — 消除冷启动/段间空耗、修通窗口 A/B 预规划与速度分层（`61181e3`）**：新增进程内 `< 0.35 s` `check_control_health_inproc`、`< 0.25 s` `apply_environment_collision_inproc`、进程内 125 Hz `run_real_with_summary(..., external_node=node)` 与异步 `experiment_recorder.py start`，常规运行省去重复冷启动 `ensure_robot_ready.py`；修通窗口 A（`workpiece_fine`）并在 `--reuse-slot-pose` 跳过插槽观测时立即触发窗口 B `pre_grasp` 预规划；单源 `resolve_real_phase_speed_rad_s` 落实空载感知默认 `0.30 rad/s`（所有者 2026-12-26 批准）、带件搬运硬锁 `≤ 0.20 rad/s`、手动低速调试档（`0.05/0.10/0.15`）全阶段严格服从。全仓 `728 passed, 1 skipped`。
  3. **Slice 3 — C++17 `drop_guard_until_seg` 与单节点连续放回+退出链（`d5c40da`）**：`persistent_planner_executor.cpp` 新增 `drop_guard_until_seg`（空中段 0 保持 100% 125 Hz 坠件急停，末段 1 垂直着台卸重平缓解除坠件误报且不写 `/tmp/teaching_estop_marker.json`，关节/力/力矩护卫全开）；`cpp_smooth_client.py` 支持复用共享 ROS 2 节点；`return_workpiece_to_table.py` 收紧槽口退槽门槛 `25→15 mm` 并单节点进程内直调 `release_on_table_and_exit.execute_on_table_release_and_exit`；严格先闭合确认 `≤242 mm` → 等待进程内切空载 + 卸 MoveIt 附着与世界残留体双完成 → 恢复 `skip_collision_check=False` 执行单条 L 型平滑退把。重编 `cs625_motion_adapter`，真机编译二进制 DDS 测试验证着台不写急停标记、空中坠件立即中止（`16 passed`），全仓 `730 passed, 1 skipped`。
  4. **Slice 4 — HMI 无锁孪生同步、顶置放件清零、KWR75 零点重校与 Step ② `--allow-release`（`a68e9f6`）**：`sim_runtime.py` 将 `sync_from_ros_joints` 改为微秒级 `_state_lock` 投递由渲染线程私有 `rdata` 消费，`verify_plan_file` 改用私有 `MjData` 零锁争用（50 Hz 并发压测中位 `< 1 ms`）；`overhead_usb_observer_node.cpp` 检测 `carrying` 下降沿（`true→false`）立即清除 `IN-HAND FK` 并重锁木桌工件（重编 `cs625_sensor_adapter` 并通过编译版二进制实测）；基于晚间 3 轮 2,205 帧 7 姿态跨竖直到大倾角实测数据（保留 12-15 标定质量 `6.353 kg` 与质心 `[3.5, 1.7, 68.5] mm`，轴向偏角 `Rz=0.225°≈0°`），校正 11 天零点漂移 `zero_force_n=[-5.01, -39.81, +2.41] N` / `zero_torque_nm=[-2.041, -0.105, +0.366] N·m`（7 姿态力残差 `0.947 N RMS`、力矩 `0.059 N·m RMS`，空载 `|F|` 回归 `60.66–63.26 N` 物理真值，并向 `ft_sensor_node.py` 预留可选 `mount_rz_deg`）；控制台新增默认不勾选的 `#chkStep2AllowRelease`、快捷双停机位按钮、恢复区换行排版及手动松爪 `/cs625/carrying_state=False` 广播。经 `1440×900` 真实浏览器逐按钮实点验收（0 JS 报错、零裁切），全仓 `734 passed, 1 skipped`。

### 真机锚定整圈节拍对照表（实测 vs 4 切片后预估，2026-12-26）

| 阶段 / 口径 | 整改前实测（复用插槽） | 整改前实测（不复用插槽） | 4 切片后预估（复用插槽） | 4 切片后预估（不复用插槽） | 主要变化来源 |
|---|---:|---:|---:|---:|---|
| 启动前空等（脚本+健康+录制） | 20–24 s | 20–24 s | **3–4 s** | **3–4 s** | 去掉冷启 `ensure_robot_ready`、异步录制、进程内四项健康（省 ~18 s） |
| 工件粗/精观测 + NBV + 建模 | ~30 s | ~30 s | **~22–24 s** | **~22–24 s** | 感知默认 `0.30 rad/s` + 进程内环境体更新 + 窗口 A 修通 |
| 插槽精测（`observe/measure:slot_fine`） | 0 s（跳过） | 26–30 s | **0 s（跳过）** | **~20–22 s** | 复用 60 min 内实测可省 ~20–22 s；不复用也受益于 `0.30 rad/s` |
| 抓取 + 抬升 + 高位搬运至 `pre_insert` | ~43–45 s | ~43–45 s | **~30–32 s** | **~31–33 s** | 窗口 B 预规划命中 + 消除段间冷启动；**带件仍严守 `≤ 0.20 rad/s`** |
| **到达 `pre_insert` 累计（阶段内）** | **~73–75 s** | **~102 s** | **~52–56 s** | **~73–78 s** | 到槽口前立省 ~20–26 s |
| 125 Hz 导纳插装（444.6 mm）+ 转正 + 释放 | ~67–80 s（含延迟震荡+冷启动） | ~67–80 s | **~64–70 s**（含 53 s 稳态插装+10 s 转正） | **~64–70 s** | 省去 4–5 s 导纳冷启动；恢复 12-24 稳态 `16/10/4 mm/s + 10 s` 防震荡 |
| **阶段总计（`phases.json` 口径）** | **~140–155 s** | **~168–185 s** | **~116–126 s** | **~137–148 s** | — |
| **挂钟总耗时（点击→落座完成）** | **~160–180 s** | **~190–210 s** | **~120–130 s** | **~140–152 s** | 较晚间实测整圈立省 **~45–58 s** |

- **为何早先理论估算提到约 `60 s`、当前安全基线落在 `120–130 s`**：拆开共差约 `60 s`：① 稳态防延迟震荡的保守插装（`16/10/4 mm/s + 10 s straighten ≈ 53 s`）比早先激进目标（`~24 s`）多留 **+26–30 s** 安全裕度；② 带件搬运当前严格锁在 **`≤ 0.20 rad/s`**（相比后续理论 `0.35–0.50 rad/s` 多用 **+20–24 s**）；③ 实机腕部相机曝光/点云同步与夹爪物理动作固定 **+7 s**；④ 启动准备 **+3–4 s**。
- **后续提速约定（所有者 2026-12-26 明确）**：当前阶段严禁提前把带件搬运速度上调至 `0.35–0.50 rad/s`，先在 `≤ 0.20 rad/s` + 稳态插装基线下跑通多轮真机完整落座；待后续上机稳定验收后，再逐级评审是否放开提速档位。
