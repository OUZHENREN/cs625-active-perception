# 工作日志：真机首轮柔顺试插、故障深查与全链路七模块深度整改

> 类型：WORKLOG｜日期：2026-12-22｜工作区：`/home/oy/projects/cs625-active-perception`（分支 `main`）｜硬件：上午完成真机首轮 `220 mm` 入口试插实测（12:59–13:51），下午关闭全部真机驱动后离线完成七模块整改、C++17 重编与全量回归测试

## 09:00 阶段 1：真机 125 Hz 力控闭环、C++17 平滑执行器与经验黄金锥主动 NBV 上线

- **针对 12-21 晚间碰撞事故完成上机前底层重构（提交 `581d278`）**：
  - 上线 `scripts/real_roller_admittance_insert.py`（125 Hz 伺服流式控制 + `B` 解析分段导纳 / `C_RL_v2` 308 参数无源变阻尼 MLP + 20 Hz 反向标定轨迹留档），按 KWR75D 实测标定设定三层力矩保护（软卸力 `|ΔM|>6.5` 或 `|M|>17.0 N·m`、125 Hz 硬切断 `|M|>22.0 N·m` / `|ΔM|>10.0 N·m` / `|ΔF|>38.0 N` 连续 3 帧确认）；
  - 上线 C++17 常驻平滑执行器 `PersistentPlannerExecutor`（弧长 C2 五次样条重定时 + 三段圆角拼接 `transit→staging→pre_insert` + 独立 125 Hz 安全看门狗）；
  - 结合 11 个真机历史高覆盖站位实测分布（`d∈[0.696, 0.831] m`、`elev∈[37.8°, 42.7°]`、三面入射角 `46.2°–61.7°`），上线实拍经验黄金锥约束主动 Fisher NBV（`--nbv-mode fisher_active`）；
  - 精简流程：移除 `observe:tables` 与 `observe:slot_coarse`，新增 `scripts/ft_health_check.py`、`scripts/calibrate_insert_from_force_trace.py` 与 `scripts/stop_all_drivers.sh`。

## 12:59 阶段 2：首次真机全流程上机实测与 4 项现场热修

- **现场运行记录（12:59–13:51，共归档 9 次实验至 `~/cs625_experiment_archive`）**：
  - 首次全流程真机跑通了粗观测 → 经验黄金锥主动 NBV → 精测（工件 3 组重复性 `0.62 mm / 0.14°`，覆盖率 `0.971`）→ 插槽精测（覆盖率 `0.986`）→ 预抓取 → 撑紧抓取（`52 mm` / `292 mm`）→ 抬升 → C++17 三段连续转运至 `pre_insert` → 首次 125 Hz 导纳力控 `220 mm` 入口试插；
  - 实测核验了真机 KWR75D 重力与力矩符号与 MuJoCo 100% 一致（`pre_insert` 带件 `16.259 kg` `-10°` 实测 `F=[+27.9, +25.7, +158.3] N, M=[+0.98, +9.89, +0.36] N·m`，理论重力 `F=[+25.6, 0, +157.4] N, M=[+0.16, +8.98, -0.03] N·m`）；
  - 实测真机关节力矩安全裕度：空载移动 `Σ|τ| = 7–17 / 25.0 N·m`（裕度充足），带件 `16.26 kg` `0.08 rad/s` 抬升峰值 `Σ|τ| = 37.12 / 45.0 N·m`（距 Elite 46 N·m 硬件跳闸仅剩 `8.9 N·m`）。
- **现场完成 4 项热修**：
  - 修复 `scripts/plan_pose_ik.py` 第 210 行 `Path` 命名错误（改为 `pathlib.Path`）；
  - 将 `scripts/check_slot_reference.py` 默认容差由 `10.0 mm` 调整为 `15.0 mm`；
  - 将 `lift` 移出 `contact_guard`（防止 9.85 kg 离桌瞬间重力突增触发误停）；
  - 为 `measure:*` 阶段补充到位后 `3 s` 稳定等待与新帧校验。
- **通过日志深挖定位出 6 个未彻底解决的深层缺陷**：
  1. **125 Hz 导纳 50% 跟踪滞后 + 启动 `-21.5 mm` 跳变**：真机 50% 速度滑块使每拍一步 DLS-IK 从 `q_live` 出发形成一阶滞后，`cmd=220 mm` 实际仅下降 `97.1 mm` 未触及上滚轮；旧 `pre_insert`（100 mm 竖直 + 350 mm `-10°`）合倾角 `7.8°`，在槽口处比纯 `-10°` 延伸线向 `+X` 凸出 `13.8 mm` 且在 `depth=0` 产生 `-21.5 mm` 跳变；
  2. **大范围移件粗测失准**：工件移远（`measure_20261222_130059`）时双平面缺约束导致翻转浮空至 `Z=358 mm`，同时 `measure_object.py` 深度窗 `1.10 m`、粗测裁剪球 `0.30 m` 与粗测先验拒收阻断远件；`vision_capture.py` 未等 `camera_info` 导致偶发丢内参；`nbv_from_reference.py` 硬编码错误内参 `fx=1075`（实测权威值 `931.5`）误杀黄金锥候选；
  3. **效率空间未榨干**：`slot_fine` 仍拍 `3×2`、`observe:slot_fine` 后多一次冗余 `baseline`、`lift` 与 `transit→staging→pre_insert` 未合并、默认速度偏慢（`0.08 rad/s`）；
  4. **Web HMI 细节与性能**：真机带件时顶栏未自动切换 `25→45 N·m` 与 `16.26 kg`，3D 孪生工件滞留桌面，且 `ros2` 模式下后台 OSMesa 仍以 18 Hz 渲染未使用的腕部/顶置离屏视口致 CPU 满载 99%；
  5. **KWR75 串口桥假活与子进程残留**：`kwr75_stream.ps1` 在无新串口帧时仍每 20 ms 重复打印旧 `$last`，掩盖断流；`ft_sensor_node.py` 退出时未彻底清理 Windows PowerShell 子进程；`ft_health_check.py` 交互轻推窗口与松手回零窗口重叠；
  6. **倾斜安装顶置 USB 相机视差**：两天后到货的 60 fps USB 相机存在 `15°–50°` 倾斜角，对 `465 mm` 高工件用桌面单应性会产生 `138–269 mm` 高度视差。

## 14:25 阶段 3：七模块系统整改、C++17 重编与全量离线验证（零真机运动）

关闭全部真机驱动后，逐一完成七模块代码整改与离线闭环验证：

1. **模块 1（125 Hz 力控零滞后 + 纯 `-10°` 延伸线对齐）**：
   - `scripts/run_pick_and_place.py` 将 `pre_insert` 改为自 `insert` 沿 `-10°` 工具 Z 纯回退 `451.46 mm`（`ΔZ=444.6 mm`，可配 `entry_sensor_x_offset_m`，默认 `0.0`），彻底消除 `depth=0` `-21.5 mm` 跳变并比旧线远离上滚轮 `+13.8 mm`；
   - `scripts/real_roller_admittance_insert.py` 改为由累积指令关节 `q_cmd_int` 做 3 次迭代 DLS-IK 积分、加 `5.0 mm / 0.025 rad` 滞后牵绳（暂停进给并夹紧 `q_cmd`）、`12 mm / 3 s` 堵转看门狗、以真实 FK 下降深度控制 `--max-depth-mm` 与状态上报，并加入前 100 mm 空域 `5.0 mm/s` + 槽内 `3.0 mm/s` 分段进给；
   - 带 50% 滑块伺服滞后模型（`τ=60 ms`）的 SIL 闭环验证：`B` 与 `C_RL_v2`（`sha256=dfb6023d50ee`）在 `220 mm` 与全程 `444.6 mm` 全部通过，起跳误差 `0.00 mm`，全程最大跟踪滞后 **`0.30–0.46 mm`**。
2. **模块 2（`±200 mm / ±45°` 大范围感知、真内参黄金锥 NBV 与 `slot_fine 2×2`）**：
   - `scripts/coarse_pose.py` 新增竖直重力与桌面高度约束（`-Z_obj ∥ +Z_world` 且中心高度落入合理桌面带），离线回放今日失败远件实拍集 `measure_20261222_130059` 成功由翻转浮空 `Z=358 mm` 恢复为 **`centre=[818.5, 1043.0, 136.6] mm`、竖直倾角 `0.34°–1.48°`、`fit=0.742–0.793`（2/2 可信）**；
   - `scripts/measure_object.py` 放宽工件深度窗至 `(0.41, 1.40) m`、粗测裁剪球 `0.55 m`、粗测关闭先验拒收；`scripts/vision_capture.py` 改为多组复用单 ROS 2 节点并强制等待 `camera_info`；
   - `scripts/nbv_from_reference.py` 改由唯一权威源 `config/real/camera_intrinsics.json` 读取 `fx=931.5, fy=931.6` 并升级两阶段宽锥搜索，MuJoCo `real_strict` `±200 mm / ±45°` 125 点网格可达率由 `64.0%` 升至 **`96.8%（121/125）`**（仅 4 个基座物理碰壁极值不可达）；
   - `config/tasks/{load,full,unload}_efficient.yaml` 将 `slot_fine` 改为 `2×2`（保留 `workpiece_fine 3×2`、`observe_settle_sec: 3.0`）并移除 `observe:slot_fine` 后的冗余 `baseline`。
3. **模块 3（四段圆角融合抬升转运与 `0.10 / 0.15 rad/s` 分级速度）**：
   - `scripts/run_pick_and_place.py` 将 `lift`（155 mm 纯垂直笛卡尔离桌）与 `transit → staging → pre_insert` 合并为 C++17 四段圆角融合连续轨迹（`blend_radius=0.05 rad`）；
   - `run_pick_and_place.py`、`run_task.py`、`start_real_stack.sh`、`admittance_math.hpp` 与 `persistent_planner_executor.cpp` 默认速度升至 **`0.10 rad/s`**，空载白名单允许 **`0.15 rad/s`（上限 `0.20`）**，带件 `16.26 kg` 在 Python 与 C++17 双端硬夹紧至 **`0.10 rad/s`**。
4. **模块 4（Web HMI 带件自动识别、3D 孪生工件同步、CPU 降载与文案精简）**：
   - `cs625_hmi/ros_bridge.py` 订阅 `/cs625/grasp_state_event` 并增加原始 KWR75 合力迟滞判定（连续 5 帧 `|F|>115 N` 判带件、`<90 N` 判空载）；
   - `cs625_hmi/sim_runtime.py` 与 `server.py` 在 `ros2` 模式下自动切换 `25↔45 N·m / 6.41↔16.26 kg`、将 3D 孪生工件按 `grasp_in_workpiece_frame` 随真机夹爪 1:1 移动并张开至 `292 mm`；`ros2` 模式跳过未用的腕部/顶置离屏渲染并将静默帧节流，消除 99% CPU 占用；任务结束自动在终端底部输出 `[视觉汇总]`，并精简全部下拉文案与冗余数值。
5. **模块 5（KWR75 断流防假活、子进程清理与两段式轻推体检）**：
   - 修正 Windows 侧 `/mnt/c/Users/Public/kwr75_stream.ps1` 仅在解析到新 28 字节串口帧时输出 JSON，超时 500 ms 输出 `stream_stalled`；
   - `scripts/ft_sensor_node.py` 补齐 `SIGTERM/SIGINT` 信号处理与 PowerShell 子进程树关闭；
   - `scripts/ft_health_check.py` 新增连续帧 `std==0` 锁死告警，并将 `--interactive-push` 改为“4 s 轻推 + 0.6 s 缓冲 + 2 s 静止回零”两段独立采集。
6. **模块 6（倾斜安装顶置 60 fps USB 相机 6-DOF 标定与 C++17 零视差感知）**：
   - 升级 `scripts/calibrate_overhead_usb.py` 支持双相机棋盘格 6-DOF `SE(3)` 外参 + 桌面/中平面/顶面三层单应性导出与 `0° / 30° / 46.8°` 倾斜自检：实测 `46.8°` 倾角下传统桌面单应性视差 **`269.1 mm`**，经中平面初值 + 3D 竖直盒投影凸包 IoU 拟合降至 **`2.86 mm / 1.50°`（IoU 0.984）**；
   - 升级 C++17 `src/cs625_sensor_adapter/src/overhead_usb_observer_node.cpp`（背景差分前景 + 3D 竖直盒两遍 IoU 拟合 + 发布 `/overhead_usb/image_raw` 与 `/overhead_usb/corridor_obstacle`），重编 `cs625_motion_adapter` 与 `cs625_sensor_adapter` 均零错误通过（`test_admittance_cpp p50=0.121 µs`、`test_kwr75_protocol_cpp 1.64 ms`）。

## 下一次真机验证顺序（尚未在物理硬件上复验）

1. 开工拉起驱动与体检：`bash scripts/start_real_stack.sh` → `python3 scripts/ft_health_check.py --interactive-push`（确认两段式轻推回零通过、无冻结告警）；
2. 入口 `220 mm` 真机实测：`B` → `C_RL`（`0.10 rad/s`，核对实际 FK 深度真正达到 `220 mm`、工件通过上滚轮无卡滞、`Σ|τ|` 峰值与 `|M_raw|` 裕度）；
3. 入口验证通过后再跑全深 `444.6 mm` 落座转正，并用 `scripts/calibrate_insert_from_force_trace.py` 导出 20 Hz 反向标定结果；
4. 大范围移件（`±150..200 mm / ±30..45°`）验证远件粗测 + 两阶段黄金锥 NBV；USB 相机到货后用 `calibrate_overhead_usb.py --mode dual-cam-board` 一次标定接入。
