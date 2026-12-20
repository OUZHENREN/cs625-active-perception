# CS625 真机迁移、实时监测与效率提速操作手册

> 日期：2026-12-20｜适用分支：`main`｜所有真机指令默认不触发物理运动（`execute:=false` / `--dry-run`），任何实机动作均需所有者在场确认。

本手册把已在 MuJoCo 4.1 仿真与 C++17 离线基准中调通的五套核心能力（实时控制与感知节点、100+ Hz MuJoCo 数字孪生镜像、统一 Web 工业控制台、效率模式阶梯提速、空载柔顺拖拽与眼在手外 USB 相机扩展）整理成可直接上机执行的步骤、验收判据与边界说明。

---

## 1. 仿真已实测 vs 尚需真机实测边界

| 模块 | 已在 MuJoCo / C++17 实测通过 | 上机时仍需在物理现场确认 |
|---|---|---|
| 形锁抓持（9.85 kg） | 外撑 240→292 mm 抬升 155 mm，滑移 0.003 mm、倾角 0.001°、KWR75 `-154.47 N`（含 $\mu=0.02$ 纯形锁对照） | 新夹爪实机开合跨距重复性与向下脱座余量 |
| 绕枢轴 444.6 mm 导纳插装 | 24 核 N=30 配对扰动（±2.5 mm / ±0.8° + 40 ms 延迟）：开环 A1/A2 为 0/30，解析导纳 B 为 26/30（86.7%），横向零刚度消融 `B_klat0` 为 29/30（96.7%） | 真机控制环实测延迟与铝槽薄壁接触刚度 $k_c$（运行 `scripts/ft_latency_probe.py --apply` 与 `scripts/ft_contact_test.py`） |
| 效率模式阶梯提速 | `0.10 → 0.20 → 0.35 → 0.50 → 0.70 rad/s` 长距离转运全部通过 `real_strict` 限位/无翻腕/零碰撞复筛，2.03 s 完成跨桌转运 | 实机在 16.259 kg 满载下的惯性启停抑振与关节力矩峰值，必须按档位逐级放开 |
| 双相机闭环 NBV | 眼在手外粗定位 + 2 视角腕部 NBV 3.8–4.6 s 收敛至 3.12–3.27 mm / 0.14–0.15°，全流程端到端 39.08 s | 眼在手外 USB 相机固定架安装与 4 点平面单应性标定；PS800-E1 实测点云配准复核 |
| C++17 实时节点 | 导纳步长 `p50 = 0.062 µs`、KWR75 10 万帧 1.76 ms、CAD-ICP 2.34 ms（4.3e-13 mm） | 接通真机串口 `/dev/ttyUSB0`、`/compute_ik` 与 `/scaled_joint_trajectory_controller` 联调 |
| 空载柔顺拖拽 | MuJoCo 零漂移（0.0 mm）、随动 118.5 mm、硬限速 ≤0.08 m/s、虚拟墙限幅、带件拒动 | 官方 `freedrive_controller` 与 KWR75 实时导纳拖拽空载手感验收 |

---

## 2. 真机环境初始化与四项就绪检查

任何终端执行 ROS 2 或 Python 脚本前，必须先按固定顺序加载环境：

```bash
source scripts/source_dev_env.sh --full
# 仅在需要图漾 PS800-E1 相机驱动时追加：
# source ~/cs625_camport_ws/install/setup.bash
```

动臂前必须运行四项检查并全部返回正常（`safety_mode = 1 NORMAL`、`robot_mode = 7 RUNNING`、`arm_controller` 激活、`control_health.py` 四项全 True）：

```bash
python3 scripts/control_health.py
python3 scripts/preflight_motion.py
```

异常说明：若某项为 False 或刚在示教器切回远程控制，先执行 `python3 scripts/rehang_after_manual.py --apply --accept-drift`（手拖恢复）或 `python3 scripts/ensure_robot_ready.py --force`，确认四项全绿后再继续。切勿使用 `pkill ros2` 杀进程，应使用 `bash scripts/stop_all_drivers.sh` 或向对应启动进程组发送 `SIGINT`。

---

## 3. 启动 C++17 实时节点、MuJoCo 数字孪生与统一 Web HMI

### 3.1 统一 Web 工业控制台（单端口 `:7800`）

```bash
source scripts/source_dev_env.sh --full
# 离线仿真/联调预览模式（默认）：
python3 -m cs625_hmi.server --source sim --port 7800
# 连接真机 ROS 2 实时话题模式（只读遥测 + 服务端安全互锁）：
python3 -m cs625_hmi.server --source ros2 --port 7800 --studio-port 8766
```

- 正常现象：终端打印 `Uvicorn running on http://127.0.0.1:7800`，浏览器打开后顶部 48 px 状态栏持续刷新 20 Hz 遥测，右侧可一键切换浅色工业仪表 / 深色 SCADA 主题，按 `Esc` 或点击红色 `STOP` 立即触发全局急停。
- 服务端硬互锁：携带 9.85 kg 工件时，松开夹爪接口（`/api/gripper/command`）在服务端强制返回 HTTP `403`；未静止归零或携带工件时，启用柔顺拖拽（`/api/hand_guide/arm`）返回 HTTP `409`。

### 3.2 MuJoCo 4.1 真机实时数字孪生监测器（`:8766`）

```bash
source scripts/source_dev_env.sh --full
# 先跑 1000 帧无头吞吐与运动前幽灵臂预筛自检（正常 >100 Hz，本机实测 25,137 Hz）：
python3 sim_mujoco/digital_twin_monitor.py --bench-hz
# 真机运行时同步启动实时 3D 镜像监测（订阅 /joint_states 与 /ft_sensor/wrench_compensated）：
python3 sim_mujoco/digital_twin_monitor.py --ros2 --port 8766
```

- 正常现象：浏览器访问 `http://127.0.0.1:8766`（或通过 Web HMI 第 5 工作区「数字孪生」直连），机械臂姿态与真机实时同步，同时监测任意两碰撞体最小距离与六轴限位裕度。

### 3.3 C++17 实时控制与感知节点（位于既有 3 个 ROS 2 包内）

所有 C++17 节点均已编入 `install/`，不新增 ROS 2 功能包，默认处于安全观测/干跑态（`execute:=false`）：

```bash
source scripts/source_dev_env.sh --full

# 1. KWR75 1 kHz 实时六维力驱动与在线重力补偿（串口设备默认 /dev/ttyUSB0）
ros2 run cs625_sensor_adapter kwr75_rt_driver_node --ros-args -p serial_port:=/dev/ttyUSB0

# 2. C++17 常驻 MoveIt 规划/限位/速度治理执行器（消除 Python 子进程冷启）
ros2 run cs625_motion_adapter cs625_persistent_planner_executor --ros-args -p execute:=false

# 3. C++17 125–1000 Hz 绕枢轴实时导纳与空载拖拽节点（默认干跑 execute:=false）
ros2 run cs625_motion_adapter cs625_realtime_admittance_node --ros-args -p execute:=false -p mode:=admittance

# 4. C++17 + Eigen 3.4 快速点对面 CAD-ICP + 6×6 Fisher 协方差节点（<5 ms）
ros2 run cs625_target_perception fast_cad_icp_node

# 5. 可选：C++17 + OpenCV 4 60 fps 眼在手外 USB 粗定位与障碍监测节点
ros2 run cs625_sensor_adapter overhead_usb_observer_node --ros-args -p device_index:=0
```

离线 C++17 基准自检命令（随时可复跑确认零退化）：

```bash
install/cs625_motion_adapter/lib/cs625_motion_adapter/test_admittance_cpp
install/cs625_sensor_adapter/lib/cs625_sensor_adapter/test_kwr75_protocol_cpp
install/cs625_target_perception/lib/cs625_target_perception/test_fast_cad_icp_cpp
```

---

## 4. 效率模式阶梯提速与分段放开操作规程

权威安全参数统一由 `config/tasks/common.yaml` 的 `safety_limits` 段与 `scripts/safety_limits.py` 加载，任何提速前先完成 MuJoCo 数字孪生幽灵臂预演（`real_strict` 零碰撞、六轴留裕度、无翻腕）。

| 档位 | 空载长距离转运上限 | 负载转运上限 | 自由空间分段策略 | 近工件/插槽区 | 紧配合 444.6 mm 插入区 | 上机放行条件 |
|---|---|---|---|---|---|---|
| T0（基线） | `0.10 rad/s` | `0.10 rad/s` | 单段 ≤ 25° | `0.02 rad/s` | `0.005 m/s` | 当前默认保守配置 |
| T1（空载白名单） | `0.20 rad/s` | `0.10 rad/s` | 自由空间整段连续 | `0.02 rad/s` | `0.005 m/s` | 连续 3 次空载 `--plan-only` 与实机无抖动 |
| T2（中速效率） | `0.35 rad/s` | `0.20 rad/s` | 自由空间整段连续 | `0.02 rad/s` | `0.005 m/s` | T1 通过 + KWR75 空/满载加速度惯性峰值 < 18 N |
| T3（高速效率） | `0.50 rad/s` | `0.30 rad/s` | 自由空间整段连续 | `0.02 rad/s` | `0.005 m/s` | T2 通过 + 满载关节力矩 P90 < 28 N·m（红线 45 N·m） |
| T4（极限提速） | `0.70 rad/s` | `0.40 rad/s` | 自由空间整段连续 | `0.02 rad/s` | `0.005 m/s` | T3 稳定 5 次且所有者在场确认 |

关键纪律：
- **只在自由空间长距离转运段提速并取消 25° 强切段**；进入工件抓取包络、插槽口引导区与 444.6 mm 紧配合插装区时，速度与导纳限幅绝不放宽。
- 每次提速先跑预演检查：
  ```bash
  python3 scripts/run_task.py --scope load --mode efficient --world real --plan-only
  ```
- 实时实测的 `slot_origin` 始终为 `pre_insert / insert / straighten` 的推导权威（`scripts/run_pick_and_place.py:reference_insert_chain`），静态配置仅作无测量时的兜底参考。

---

## 5. 空载柔顺拖拽上机验收流程

两条方案均强制限定**空载工具（严禁携带 9.85 kg 工件）**、**开始前必须静止归零**、**心跳 > 1 Hz**、**笛卡尔限速 ≤ 0.08 m/s** 与**代码级虚拟墙/关节限位**：

1. **方案 A（优先）：Elite 官方 `freedrive_controller` 安全封装**
   ```bash
   # 第一步：干跑打印切换与监控计划（默认不操作控制器）
   python3 scripts/freedrive_guard.py --dry-run
   # 第二步：确认空载（夹爪跨距 ≤ 245 mm）且四门全绿后，由所有者在场启用（30 s 自动退出，Ctrl-C 立即切回）
   python3 scripts/freedrive_guard.py --apply --duration-s 30
   ```
2. **方案 B：基于 KWR75 末端六维力的 C++17 实时导纳拖拽**
   - 先通过 Web HMI「力控与拖拽」页执行静止归零（`/api/ft/tare`），确认空载残余力 `< 0.5 N`、力矩 `< 0.05 N·m`；
   - 按住 HMI 死人开关按钮（持续发送 > 1 Hz 心跳），轻推末端即可在虚拟墙内以 ≤ 0.08 m/s 柔顺跟随；松手、超时或越界立即清零速度；
   - 拖拽结束后若发生位置偏移，按常规流程运行 `python3 scripts/rehang_after_manual.py --apply --accept-drift` 恢复运动状态。

---

## 6. 眼在手外 60 fps USB 相机接入与标定步骤（可选硬件扩展）

软件接口已在 `sim_mujoco/overhead_vision.py:PhysicalUSBObserver` 与 `src/cs625_sensor_adapter/src/overhead_usb_observer_node.cpp` 预留完成，后续购入任意百元级 60 fps 免驱 USB 广角相机（720p/1080p MJPG）按 4 步接入：

1. **架设安装**：将 USB 相机固定于工位上方约 1.3–1.6 m 处，俯视覆盖整张工件桌与跨桌转运走廊，避免与机械臂包络干涉。
2. **桌面四点单应性标定**：在工件桌台面平面（已知 $Z_{\text{table}}$）摆放 4 个已知基坐标系 $(X_i, Y_i)$ 标定角点（或用机械臂 TCP 依次轻触台面 4 个标记点记录基系坐标），使用 OpenCV `cv2.findHomography` 计算像素→台面 $(X, Y)$ 的 $3\times 3$ 单应矩阵并写入配置。
3. **启动 C++17 60 fps 观测节点**：运行 `ros2 run cs625_sensor_adapter overhead_usb_observer_node --ros-args -p device_index:=0`，检查 `/perception/overhead_coarse_pose` 与 `/safety/dynamic_obstacle_alert` 刷新频率是否稳定 ≥ 30–60 Hz。
4. **接入闭环 NBV 与动态避障**：工件不再需要摆放于固定小范围内——粗定位直接将工件 $(x, y, \text{yaw})$ 送入局部 6-DOF NBV 候选生成器，机械臂仅用 2 个腕部精选视角即可在 5 秒内完成毫米级精配准；跨桌转运时若走廊内出现手部/工具等异物，障碍告警立即触发抬高绕行或暂停。
