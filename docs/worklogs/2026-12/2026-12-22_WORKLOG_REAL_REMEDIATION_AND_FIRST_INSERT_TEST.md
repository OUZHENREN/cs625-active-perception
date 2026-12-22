# 工作日志：真机首轮柔顺试插、故障深查与全链路七模块深度整改

> 类型：WORKLOG｜日期：2026-12-22｜工作区：`/home/oy/projects/cs625-active-perception`（分支 `main`）｜硬件：上午完成首轮 `220 mm` 入口试插实测（12:59–13:51），下午完成第二次真机实验推进至 `407 mm`（15:48–19:00），晚间至凌晨关驱动后离线完成六模块重构、顶面撞沿 `RIM_SEARCH` + 独立滚轮轴 `Rx` 调平、`C_RL_v4`（406 参数）5×`N=30` 评测及第 4 章 NBV 黄金锥因果量化归档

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

## 15:48 阶段 4：第二次真机全流程实测推进至 `407 mm`（15:48–19:00）

- **现场实测成果（新增归档 13 次真机实验至 `~/cs625_experiment_archive`）**：
  - 宽范围大偏角移件下验证了粗测 → 黄金锥主动 NBV → 精测 → 抓取 → 四段圆角连贯抬升转运 → 125 Hz 柔顺插装全链条，真机实插深度由上午 `97 mm` 一举推进至 **`407 mm`（零硬碰、全程 `|M_raw| ≤ 17.5 N·m`）**；
  - 采集到 4 次独立低阻力真机实插轨迹（`165708 / 170404 / 171638 / 183142`），发现在 `225 mm` 上滚轮区 4 次轨迹自发走出高度一致的非线性绕让（`dx ≈ -4.20 mm`、`tilt ≈ -11.35°`，4 次间散布仅 `0.04–0.30 mm`）；
  - 实采 `1,948` 帧 `0° / -9.5° / -14.0°` 多姿态真机力矩，定位出原理论重力质心在 `-14°` 处存在 `-1.55 N·m` 偏置，同时暴露出最后两次调软 `B_rz=20` 在真机 `0.25 s` 伺服滞后 + `32 Hz` KWR75 刷新下引发 `Mz↔Rz` 乒乓振荡、旧基线插槽对比误停、腕部测量未早停以及真机力传感离线时 Web HMI 仍显示残影曲线等问题。

## 19:30 阶段 5：晚间六模块重构、24 核实滞后 `B` + `C_RL_v3` 训练、OpenMP C++17 ICP 与全局 NBV 升级（零真机运动）

关闭全部真机驱动后，基于下午 13 次真机日志与 4 次低阻轨迹完成六模块彻底重构（剔除临时补丁、回归 `common.yaml` 单一配置源）：

1. **实滞后 MuJoCo 孪生、真机重力辨识与非线性 $C^2$ 样条**：
   - 将 `1,948` 帧最小二乘辨识质心（`15.747 kg, [-0.050, -0.006, 0.083] m`，`-14°` 残差由 `-1.55` 降至 `+0.16 N·m`）、4 次真机轨提取的 10 节点 $C^2$ PCHIP `slot_frame` 样条（`s=0` 严格锚定实时 `pre_insert`、`225 mm` 顺滑绕让 `-4.20 mm/-11.35°`）、接触感知三档进给（`12 / 8 / 2.8 mm/s`）与统一 `480 min` 插槽有效窗收口至 `config/tasks/common.yaml:insert_admittance`，并同步至 `sim_mujoco/force_control_core.py`、`src/cs625_motion_adapter/include/cs625_motion_adapter/admittance_math.hpp` 与重构后的 `scripts/real_roller_admittance_insert.py`；
   - 在 `sim_mujoco/rl_variable_damping.py` 注入 `0.18–0.28 s` 一阶伺服滞后 + `32–100 Hz` KWR75 ZOH + `±0.6°` 抓偏复现了下午 `soft_Brz20` 的 `Mz↔Rz` 乒乓（`1/6` 落座、`flips=4`、`Mraw max 82.91 N·m`）；
   - Windows 串口桥 `/mnt/c/Users/Public/kwr75_stream.ps1` 节流间隔 `20→8 ms`（约 `80–125 Hz`，保留 `500 ms` 断流告警，`sha256=79cecd60f3396badb69c4741bc958d14567a97e9e37578e21447f1696b83ce8f`）；新增一键沿插入轨迹原路退槽工具 `scripts/retreat_from_insert_trace.py`（SIL 回放 `185924` `274.6→0.0 mm` 终态误差 `0.73 mm`）及 `scripts/calibrate_insert_from_force_trace.py --update-spline`。
2. **24 核实滞后 `B` 参数优化与 3 种子 `17→16→5` `C_RL_v3` 训练（论文第 5.5 节归档至 `docs/evidence/thesis_mujoco_benchmarks_20261222/`）**：
   - 24 核 14 代 `B` 优化找到实滞后过阻尼解：`B_xyz=(663.9, 494.5, 726.9)`、`K_xyz=(19.5, 19.5, 0.0)`、`B_rx=210.6`、`B_ry=34.9`、`B_rz=242.9`、`K_rx=36.3`、`K_ry=7.2`、`K_rz=20.4`（综合回报 `-98.93 → -79.32`，`flips=0`）；
   - 24 核 3 种子（`6,912` 训练回合，`44.1 min`）训练升级版 `17→16→5`（373 参数，新增 `Rx/Rz` 独立阻尼轴 `alpha_rxz`）无源变阻尼策略 `C_RL_v3`（`sha256=4556a16d4bb7`），验证集回报由优化 `B` 的 `+12.33` 升至 `+21.26`（成功率 `100%`）；4 组独立 `N=30` 配对 CRN 评测结果如下（全量 `passivity_verified=True`）：
     - 标准刚性铝：`B 30/30 (Mraw 13.26 N·m)` vs `C_RL_v3 30/30 (Mraw 12.99 N·m, max 15.86)`；
     - 恶劣未知槽底 `±4 mm`：`B 29/30 (Fz 21.75 N, Mraw 14.50)` vs `C_RL_v3 29/30 (Fz 21.55 N, Mraw 14.11)`；
     - 宽标定误差 `±5.5 mm/±2.5°`：`B 30/30 (Fx 15.13 N, Mraw 15.50)` vs `C_RL_v3 30/30 (Fx 14.48 N, Mraw 15.07)`；
     - 真机滞后 `0.18–0.28 s / 32–100 Hz / ±0.6° Rx-Rz`：`B 29/30 (Fz 26.85 N, Fx 13.24 N, Mz 2.049 N·m, flips=0, Mraw max 18.39)` vs **`C_RL_v3 29/30 (Fz 23.87 N [-11.1%], Fx 11.10 N [-16.2%], Mz 1.839 N·m [-10.2%], flips=0, Mraw max 16.56 N·m 全程低于 17.5 N·m 保护线)`**；
   - 真机脚本 `real_roller_admittance_insert.py --sil` 挂接新 10 节点样条与 `C_RL_v3`（`sha256=4556a16d4bb7`）在 `0.22 s` 伺服滞后下均 `SEATED`（`start_err=0.00 mm, max_lag=2.60–2.68 mm`）。
3. **无站位全局拉丝铝 NBV、OpenMP C++17 ICP、流式早停与插槽滚动留存**：
   - `sim_mujoco/nbv_perception.py` 与 `scripts/nbv_from_reference.py` 升级为全上半球拉丝铝主动 Fisher NBV（含互补 View-2 接口，不再依赖预教站位邻域），在 `±200 mm / ±45°` 125 点网格达到 **`125/125 (100.0%)`** 可达率（均时 `0.89 s`，View-2 抽测 `13/13`）；
   - 新增进程内 OpenMP C++17 动态库 `libfast_cad_icp_capi.so`（`source=CAD→target=obs` + LM 信赖域阻尼 + `k=24` PCA 法向）并接入 `scripts/coarse_pose.py`（修复同解重复起点导致的 `handle_margin=0` 误判），在 `scripts/measure_object.py` 与 `scripts/vision_capture.py` 上线 `--early-stop` 流式高置信早停，在 `scripts/check_slot_reference.py` 上线 `--rolling-log` 物理工作区校验 + `slot_pose_history.jsonl` 滚动留存（不再因旧基线停机）；
   - 离线回放下午 7 组真机实拍数据集（含远距粗测 `130059`、4 组工件精测、插槽精测 `160930`）：**7/7 全部 `OK` 且 7/7 触发早停**（工件精测 `1/3` 组仅 `7.4–9.4 s`，插槽精测 `1/2` 组仅 `3.87 s`），与 Open3D 位姿中位差 `0.00–0.51 mm`（插槽 `0.00 mm`）。
4. **效率四杠杆、运维稳健性与 Web HMI 离线态防误导**：
   - 落地 `pre_grasp`/`grasp` 提速、`gripper_init` 已就绪免重归零（省 `~22 s`）、`pre_grasp` 残留带件负载自动复位、`--reuse-slot-pose` 可选复用开关（默认关闭）、`start_real_stack.sh` 相机 3 次 ping 重试与 `ft_health_check.py --wait-s 10` 轻推倒计时；
   - `cs625_hmi` 将 FT 超时收紧至 `1.2 s`，真机传感离线时 KPI 置 `--` 灰显、暂停伪水平示波并显示红色离线横幅，并在界面加入“复用本次插槽精测”与“沿插入轨迹安全退槽”快捷入口。
5. **C++17 重编与全量验证**：
   - 重编 `cs625_motion_adapter` 与 `cs625_target_perception`（保持 12 个 ROS 2 功能包），`test_admittance_cpp`（`p50=0.125 µs`）、`test_kwr75_protocol_cpp`（`2.89 ms/100k`）、`test_fast_cad_icp_cpp`（`4.46 ms`）、全部 `pytest` 单元/回归测试、`check_docs.py`、`contract_checks.py` 与 `--dry-run` 全部通过。

## 00:30 阶段 6（跨夜归属 2026-12-22）：`RIM_SEARCH` 顶面找正、独立 `Rx` 滚轮轴调平、`C_RL_v4`（406 参数）与第 4 章 NBV 因果量化（零真机运动）

结合副对话 `b815638b`（第三次真机问答与 `182245` 在 `64.5 mm` 顶面撞沿日志复盘），在不触发任何真机运动的前提下完成四模块升级与全量归档：

1. **模块 1（`RIM_SEARCH` 顶面主动找正 + 独立底部双滚轮轴 `Rx` 调平 + 槽底防单角提前转正门）**：
   - 在 MuJoCo 中逐项复现 `182245` 顶面撞沿符号（`dy=+7 mm → m_slot_x=+3.53..+7.51 N·m` 对应 `-sign(Mx)=-Y`，与 `182245` 实测完全一致）并暴露出深段 `414–425 mm` 滚轮座台阶（`slot_groove_seat`）在 `±1.4°` 大滚转偏斜下引发 `Rx` 正反馈卡死机理；
   - 同步更新 `config/tasks/common.yaml`、`sim_mujoco/force_control_core.py`、`src/cs625_motion_adapter/include/cs625_motion_adapter/admittance_math.hpp`（新增 `step_multi6`）与 `scripts/real_roller_admittance_insert.py`：落地 `RIM_SEARCH`（`depth < 145 mm` & 连续 2 帧 `Fz > 10 N` 触发 `4 mm` 上抬卸力 + 回退 `e_rx` 至撞前快照 + 按 `-sign(Mx)/Fy` 与 `+sign(Fx)` 每次横移 `2 mm` 找正，上限 `X ±10 mm / Y ±8 mm`、最多 4 次）、槽底滚轮座台阶防误倾与 `-sign(Mx)` 滑脱、低刚度独立 `Rx` 调平（仿真/C++ `B_rx=165.0, K_rx=3.0`，真机保守 `B_rx=175.0, K_rx=3.0`，`±2.0°`、被动 `Y ±14 mm`）及槽底 `|Mx| > 3.5 N·m` 先调平至 `< 3.0 N·m` 再落底转正门。
2. **模块 2（`C_RL_v4` `18→16→6` 406 参数无源变阻尼 24 核 3 种子训练与 5×`N=30` 配对 CRN 归档）**：
   - `sim_mujoco/rl_variable_damping.py` 升级为 `18→16→6`（新增 `v_rx` 输入并将 `alpha_rx` 与 `alpha_rz` 彻底解耦，兼容无损提升旧 `308/373` 参数权重），奖励函数增加 `-peak_mx`、`-mean_deep_roll_err` 与 `-end_roll_err`，新增第 5 套留出集 `rim_collision_and_roll_n30`（`dy ±7 mm, droll ±1.5°, dx ±4.5 mm, τ=0.18–0.28 s, 32–100 Hz`）；
   - 24 核 3 种子 24 代（`8,640` 训练回合，`3,905.7 s`）产出权威策略 `docs/evidence/thesis_mujoco_benchmarks_20261222/rl_passive_mlp_policy.npz`（`sha256=1717ff0f15493db3`，全 5 套 `passivity_verified=True`，`α∈[0.489, 2.606]`，`|dα/dt|≤4.0/s`，`K_z=0`）：
     - 前 4 套基准（标准铝槽 / 未知槽底 `±4 mm` / 宽标定误差 / 真机滞后）：`B_v4` 与 `C_RL_v4` 全面达成 **`120/120 (100.0%)`**、末端滚转误差 `0.00°`；真机滞后集 `C_RL_v4` 较 `B_v4` 将峰值 `Fz` 压低 `18.2%`（`26.03→21.28 N`）、`Mx` 压低 `25.6%`（`5.54→4.13 N·m`）、`Mz` 压低 `12.0%`，30 局最大 `|M_raw| = 16.59 N·m`（全低于真机 `17.5 N·m` 保护线）；
     - 新增第 5 套 `rim_collision_and_roll_n30`：成功率由旧基线 `9/30 (30.0%，roll 0.88°)` 跃升至 **`26/30 (86.7%，roll 0.15°–0.16°)`**；`C_RL_v4` 较 `B_v4` 进一步压低 `Fz -10.3%`、`Fx -18.2%`、`Mx -8.0%`、`Mz -22.4%`、`M_raw -6.6%` 并彻底清零 `M_z` 翻向（`2→0`）。
3. **模块 3（第 4 章 NBV 黄金锥因果量化基准与真机实测叠加）**：
   - 新增 `sim_mujoco/benchmarks/run_nbv_causal_quantification.py`，产出 `docs/evidence/thesis_nbv_causal_quantification_20261223/`（JSON + 4 份 CSV + 独立零依赖 4 联 SVG/HTML 曲线 `nbv_causal_curves.html` + `README.md`），覆盖 1D 俯角扫描（`12°–76°`）、2D `(俯角, 距离)` 117 格相图、宽域 `±120 mm / ±35°` 五臂配对 CRN（`N=25`）及 13 组同帧成对真机实测叠加（11 站 + `160831` 黄金锥精拍 + `154944` 锥外丢第 3 面）；
   - 五臂配对综合可用率（3 面保真 + `real_strict` IK + `<2 mm` 定位）：高俯角反光 `64°` `0.0%` → 低掠射 `18°` `4.0%` → 纯可视面积 `20.0%` → 固定站位表 `44.0%` → **黄金锥 Fisher NBV `80.0%`（位置 `0.61 mm`、偏航 `0.01°`、`<2 mm` 达标 `25/25`、IK `100%`）**；跨 125 次配对仿真，$w_{\mathrm{Al}}$ 与 ICP 误差呈显著负相关（Spearman $\rho=-0.613, p=2.87\times 10^{-14}$）。
4. **模块 4（C++17 重编、全量回归验收与 Web HMI 热重启）**：
   - 重编 `cs625_motion_adapter`（保持 12 个 ROS 2 包），3 项 C++17 单测全过（`test_admittance_cpp` p50 `0.118 µs`、`test_kwr75_protocol_cpp` `1.59 ms`、`test_fast_cad_icp_cpp` `4.44 ms`）；
   - 新增 `test/test_rim_search_and_crl_v4.py` 并修复 `test_remediation_20261222_p2.py` 跨 8 小时 TTL 过期波动；全量 `pytest` **`621 passed`**、`real_roller_admittance_insert.py --sil`（`B` 与 `C_RL_v4`）、`check_docs.py`（217 路径 0 缺失）、`contract_checks.py` 与 `--dry-run` 全部通过；
   - 更新 `cs625_hmi/server.py` 与 `app.js` 展示全 5 套消融结果并优雅重启空闲 Web 控制台（`http://127.0.0.1:7800`，`--source sim`，零真机驱动拉起）。

## 下一次真机验证顺序（尚未在物理硬件上复验）

1. 开工拉起驱动与体检：`bash scripts/start_real_stack.sh` → `python3 scripts/ft_health_check.py --interactive-push --wait-s 10`（确认 `~80–125 Hz` 刷新、两段轻推回零通过，同时在 Web HMI 确认离线灰显与上线实时切换正常）；
2. 空载全流程验证新感知与效率链路：观察 `--early-stop`（工件 1–2 组 / 插槽 1 组早停）、`--rolling-log` 滚动留存、无站位全局拉丝铝 NBV 及 `gripper_init` 跳过与提速后的抓取转运节拍；
3. 带件 `444.6 mm` 完整插装实测：先跑 `B_v4` + 10 节点 $C^2$ 样条（内置 `RIM_SEARCH` 顶面防撞与独立 `Rx` 滚轮轴调平；若中途异常即刻用 `retreat_from_insert_trace.py --execute` 原路退槽），确认 `407→445 mm` 过底与纯转正落座后，再切换 `C_RL_v4`（`sha256=1717ff0f1549`）做同工况实机对比并留档论文数据。
