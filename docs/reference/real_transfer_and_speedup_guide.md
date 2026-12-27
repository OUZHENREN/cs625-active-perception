# CS625 真机迁移、实时监测与效率提速操作手册

> 更新：**2026-12-27**（首版 2026-12-20）｜适用分支：`main`｜所有真机指令默认不触发物理运动（`execute:=false` / `--dry-run`），任何实机动作均需所有者在场确认。
> **2026-12-27 现行已实机验证档位**：装入空载默认 **`0.30 rad/s`**、带件硬锁 **`0.20 rad/s`（加速度 `≤ 0.12 rad/s²`）**、取出全段 **`0.20 rad/s`**；插装采用解析导纳 `B`（`B_xyz=[3000,3000,1600]`、`-9.5°`、纯 `diag(-1,1,-1)` `T_S_TCP`、`12/16/2.5 mm/s`）；固定竖直插槽使用近距 `common.yaml:slot_fine` + RGB 端板定向梯度 Y 融合；`0.0 mm` 贴壁 + 两段慢撑对中；退槽保护默认 `25.0 N·m / 60.0 N`。更高带件提速档（T3/T4）须待真机连续稳坐与数据采集完成后经所有者现场确认再逐步放开。

本手册把已在 MuJoCo 4.1 仿真与 C++17 离线基准中调通的五套核心能力（实时控制与感知节点、100+ Hz MuJoCo 数字孪生镜像、统一 Web 工业控制台、效率模式阶梯提速、空载柔顺拖拽与眼在手外 USB 相机扩展）整理成可直接上机执行的步骤、验收判据与边界说明。

---

## 1. 仿真已实测 vs 尚需真机实测边界

| 模块 | 已在 MuJoCo / C++17 实测通过 | 上机时仍需在物理现场确认 |
|---|---|---|
| 形锁抓持（9.85 kg） | 外撑 240→292 mm 抬升，补齐 `tool0` 电机保护座碰撞体与预抓取工具 +X 10 mm 错位防碰（下降余量 +10.84 mm、抓取余量 +2.35 mm、零干涉），持件重力前馈将 9.85 kg 提举臂端下垂由 12.77 mm 压至 0.16 mm（KWR75 增量力 96.61 N） | 新夹爪实机开合跨距重复性与向下脱座余量 |
| 绕枢轴 444.6 mm 导纳插装 | 高刚度铝合金四机制真实插槽（底部 `Ø26.2 mm` 双滚轮 + 左右 `12.62°/5.004°` 收敛楔形导槽 + 底部滚轮枢轴窝 + 中部限位凸耳与插槽上滚轮互锁 + 下侧斜坡限位 + 槽口 Y 倒角；`solref=0.0012, impratio=20`），0° 竖直上拔被上滚轮物理锁死（抬升 5.89 mm、反力 694 N，1:1 复现手册 #72）；6-DOF 滚轮轴水平对称导纳（`X/Y/Z(K_z=0)/Rx/Ry/Rz`）：N=30 标准集 `A1` 0/30、`A2` 26/30、`B/B_klat0` **30/30**（`Fz=22.4 N, Fy=2.9 N, t=18.5 s`）、`C_RL` **30/30**（`Fz=22.7 N, t=14.5 s`，提速 21.6%）；未知底面 `±4 mm` + `μ=0.26` + `60 ms` 延迟恶劣集 `B` 与 `C_RL` 均达 **30/30（100.0%，0 中止）**（`C_RL` `15.28 s` 提速 19.9%、最坏峰值 Fz 39.9 N < B 的 40.5 N） | 真机控制环实测延迟与铝槽薄壁接触刚度 $k_c$（运行 `scripts/ft_latency_probe.py --apply` 与 `scripts/ft_contact_test.py`） |
| 效率模式阶梯提速 | `0.10 → 0.20 → 0.35 → 0.50 → 0.70 rad/s` 长距离转运全部通过 `real_strict` 限位/无翻腕/零碰撞复筛，2.03 s 完成跨桌转运；16 组真机实拍工件位姿（`−34.1°..+33.5°`）批量回放 **16/16 全通过**（零保护座碰撞、倾角 0.00°）；装入+对称 −10° 斜拔取出完整双循环 94.39 s | 实机在 16.259 kg 满载下的惯性启停抑振与关节力矩峰值，必须按档位逐级放开 |
| 双相机闭环 NBV 与真机局部 Fisher 模式 | 48×36 角向 Z-buffer 自遮挡/环境遮挡预测 + 物理尺度归一化 D+E 最优 Fisher（直击最弱特征向量 `v_min` + Top-2 局部连续精调）+ 平移优先腕部保护代价（`w=[1,1,1,3,5,6]`）：2 视角 4.3–5.6 s 收敛（0.54–0.75 mm，`real_strict` 100% 通过）；真机 `run_task.py / run_pick_and_place.py / nbv_from_reference.py` 已接入 `--nbv-mode {station,fisher_local}`（默认 `station`，`fisher_local` 0.32 s 在站位 ±180 mm / 腕部 ≤30° 内寻优，实拍 `eff2_coarse.json` 获 `Δlogdet=+0.736`、`λ_min ×1.19`，规划失败自动回退已验证站位） | 顶置 2.8 mm 110° 无畸变 USB 相机吊装与双相机共拍标定板（`scripts/calibrate_overhead_usb.py`）；真机先用 `--nbv-mode fisher_local --plan-only` 对比站位与优化视角后再上臂 |
| C++17 实时节点 | 导纳步长 `p50 = 0.118 µs, p99 = 0.126 µs`（1:1 同步 6-DOF 滚轮轴水平对称柔顺、防早转正互锁 `depth<432 mm -> tilt≤-6.5°`、精确 `R_tcp_slot` 旋转映射与入口倒角柔顺权重，Release 断言全通，FK 对齐 0.00875 mm）、KWR75 10 万帧 1.54 ms、真实 k-NN PCA 法向 CAD-ICP 4.32 ms | 接通真机串口 `/dev/ttyUSB0`、`/compute_ik`、`/check_state_validity` 与 `/scaled_joint_trajectory_controller` 联调 |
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

- 正常现象：终端打印 `Uvicorn running on http://127.0.0.1:7800`，浏览器打开后默认深色 SCADA 主题，顶部 48 px 状态栏持续刷新 20 Hz 遥测并可一键切换 `MuJoCo 仿真` / `真机 ROS 2` 与浅色工业主题；首页内置多视角实时三维/相机画面、六轴独立关节力矩曲线（`★ J4 腕1` 重点监视 + `Σ|τ|` 25/45 N·m 急停预警）及可一键拉起独立 MuJoCo Studio `:8766`；按 `Esc` 或点击红色 `STOP` 立即触发全局急停。
- 服务端硬互锁：携带 9.85 kg 工件时，松开夹爪或夹爪初始化（`/api/gripper/command`）在服务端强制返回 HTTP `403`；未静止归零或携带工件时，启用柔顺拖拽（`/api/hand_guide/arm`）返回 HTTP `409`。

### 3.2 MuJoCo 4.1 真机实时数字孪生监测器（`:8766`）

```bash
source scripts/source_dev_env.sh --full
# 先跑 1000 帧无头吞吐与运动前轨迹碰撞预演自检（正常 >100 Hz，本机实测 25,137 Hz）：
python3 sim_mujoco/digital_twin_monitor.py --bench-hz
# 真机运行时同步启动实时 3D 镜像监测（或直接在 :7800 控制台点击“启动独立 3D 窗口”）：
python3 sim_mujoco/digital_twin_monitor.py --ros2 --port 8766
```

- 正常现象：浏览器访问 `http://127.0.0.1:8766`（或通过 Web HMI 第 5 工作区「数字孪生」直连），机械臂姿态与真机实时同步，同时监测任意两碰撞体最小距离与六轴限位裕度。

### 3.3 C++17 实时控制与感知节点（位于既有 3 个 ROS 2 包内）

所有 C++17 节点均已编入 `install/`，不新增 ROS 2 功能包，默认处于安全观测/干跑态（`execute:=false`），支持一键 launch 或单节点启停：

```bash
source scripts/source_dev_env.sh --full

# 推荐：一键拉起全部 5 个 C++17 节点（默认安全干跑 execute:=false，KWR75 与 USB 按需填写真实设备）
ros2 launch cs625_bringup cs625_cpp_realtime.launch.py execute:=false kwr75_port:=/dev/ttyUSB0 usb_device:=0

# 也可按需单节点启动：
ros2 run cs625_sensor_adapter kwr75_rt_driver_node --ros-args -p serial_port:=/dev/ttyUSB0
ros2 run cs625_motion_adapter cs625_persistent_planner_executor --ros-args -p execute:=false
ros2 run cs625_motion_adapter cs625_realtime_admittance_node --ros-args -p execute:=false -p mode:=admittance
ros2 run cs625_target_perception fast_cad_icp_node
ros2 run cs625_sensor_adapter overhead_usb_observer_node --ros-args -p device_index:=0 -p homography_yaml:=config/real/overhead_usb_homography.yaml
```

离线 C++17 基准自检命令（随时可复跑确认零退化）：

```bash
install/cs625_motion_adapter/lib/cs625_motion_adapter/test_admittance_cpp
install/cs625_sensor_adapter/lib/cs625_sensor_adapter/test_kwr75_protocol_cpp
install/cs625_target_perception/lib/cs625_target_perception/test_fast_cad_icp_cpp
```

---

## 4. 效率模式阶梯提速与分段放开操作规程

权威安全参数统一由 `config/tasks/common.yaml` 的 `safety_limits` 段与 `scripts/safety_limits.py` 加载，任何提速前先完成 MuJoCo 数字孪生运动前轨迹碰撞预演（`real_strict` 零碰撞、六轴留裕度、无翻腕）。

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

软件接口已在 `sim_mujoco/overhead_vision.py:PhysicalUSBObserver`、`scripts/calibrate_overhead_usb.py` 与 `src/cs625_sensor_adapter/src/overhead_usb_observer_node.cpp` 完备落地，推荐选用 **2.8 mm 110° 无畸变 UVC 广角相机（720p/1080p MJPG 60 fps）+ 2.8 m 悬臂支架 + 5 m/10 m 带芯片有源 USB 2.0 延长线**，按 4 步接入：

1. **架设安装**：将 USB 相机悬挑固定于工位上方约 2.0–2.4 m 处（距离台面约 1.3–1.6 m），俯视覆盖整张工件桌与跨桌转运走廊，避免进入机械臂运动包络。
2. **双相机共拍静止标定板一键外参标定**（无需 TCP 逐点轻触）：在台面放置棋盘格/ChArUco 标定板，由已标定手眼（0.50 mm）的腕部 PS800-E1 与顶置 USB 相机静止共拍，经共同标定板坐标系直接求解顶置相机到 `base_link` 的全 6-DOF 外参 `T_base_overhead` 与桌面 3×3 单应矩阵：
   ```bash
   # 先做离线闭环自检（验证外参与台面投影误差为 0.0 mm）：
   python3 scripts/calibrate_overhead_usb.py --self-test
   # 上机实际标定输出 config/real/overhead_usb_extrinsics.json 与 config/real/overhead_usb_homography.yaml：
   python3 scripts/calibrate_overhead_usb.py --dual-board --usb-device 0 --pattern 9x6 --square-mm 25
   ```
3. **启动 C++17 60 fps 观测节点与背景采集**：运行 `ros2 run cs625_sensor_adapter overhead_usb_observer_node --ros-args -p device_index:=0 -p homography_yaml:=config/real/overhead_usb_homography.yaml`，清空转运走廊后调用 `/overhead_usb/capture_background` 采集参考背景，检查 `/overhead_usb/workpiece_coarse_pose` 与 `/overhead_usb/obstacle_alert` 刷新频率是否稳定 ≥ 30–60 Hz。
4. **接入闭环 NBV 与动态避障**：工件不再需要摆放于固定小范围内——粗定位直接将工件 $(x, y, \text{yaw})$ 注入 `fast_cad_icp_node` 与局部 6-DOF NBV 候选生成器，机械臂仅用 2 个腕部精选视角即可在 4–5 s 内完成毫米级精配准；跨桌转运时若走廊内出现手部/工具等异物，障碍告警立即触发抬高绕行或暂停。

---

## 7. 首轮真机分级跑通核对清单（推荐上机顺序，零盲动）

按以下 4 步逐级推进；任一步异常立即中止并按第 2 节恢复，**暂不开启 `>0.20 rad/s` 提速与带件实插**，直至第 1–4 步全部过关。

### 第 1 步：只读联调与实时监控（不动臂）
```bash
source scripts/source_dev_env.sh --full
python3 scripts/control_health.py
python3 scripts/preflight_motion.py
# 另开终端启动真机模式控制台（打开 http://127.0.0.1:7800，检查顶栏四灯全绿、驱动通道 3/3、腕部相机与六维力实时刷新）
python3 -m cs625_hmi.server --source ros2 --port 7800
```
- **验收**：四项健康全 `True`；控制台 `Σ|Δτ|` 静止空载 `< 3 N·m`、`★ J4 腕1` 在安全占比内；手动轻碰末端时首页 `Fx/Fy/Fz/My` 立刻响应；可选另开终端启动 `ros2 launch cs625_bringup cs625_cpp_realtime.launch.py execute:=false kwr75_port:=/dev/ttyUSB0 usb_device:=-1` 对照观测 C++17 `fast_cad_icp_node` 与 `measure_object.py` 定位偏差（`< 1 mm` 后再切换主流程调用）。

### 第 2 步：真机控制延迟与薄壁接触刚度实测（微小幅度，需操作者在场）
```bash
source scripts/source_dev_env.sh --full
python3 scripts/ft_latency_probe.py --dry-run
# 确认参数无误且周边清空后实测：
python3 scripts/ft_latency_probe.py --apply --out-csv runtime/ft_latency.csv
python3 scripts/ft_contact_test.py --profile identify
```
- **验收**：产出 `runtime/ft_latency.csv`（记录真机真实控制环延迟毫秒数）与铝槽接触刚度 $k_c$ 估计值，作为后续将 MuJoCo 导纳阻尼参数映射到真机的实测依据。

### 第 3 步：效率主线纯规划核验与实测 `slot_origin` 推导一致性（不动臂）
```bash
source scripts/source_dev_env.sh --full
python3 scripts/run_task.py --scope load --mode efficient --world real --dry-run
python3 scripts/run_task.py --scope load --mode efficient --world real --plan-only
# 可选：离线/纯规划对比局部 Fisher NBV 与已验证站位（含自动回退站位，不动臂）
python3 scripts/run_task.py --scope load --mode efficient --world real --nbv-mode fisher_local --plan-only
```
- **验收**：确认粗观测仅拍一次（已删除重复 `measure:workpiece_coarse`，节省 30–46 s）；核对 `pre_insert / insert / straighten` 均由实时 `slot_origin` 推导且 3 次规划落点重复性 `< 1 mm`、六轴无翻腕且全在安全限位内；开启 `--nbv-mode fisher_local` 时核对输出 `ΔTCP ≤ 180 mm`、`ΔJ5/6 ≤ 30°` 与 `λ_min` 提升，若 MoveIt 规划未过会自动回退已验证站位。

### 第 4 步：空载柔顺拖拽验收（强制空载 `6.409 kg`、夹爪 `≤ 245 mm`）
```bash
source scripts/source_dev_env.sh --full
# 方案 A（官方 freedrive_controller）：先干跑再限时 30 s 实测
python3 scripts/freedrive_guard.py --dry-run
python3 scripts/freedrive_guard.py --apply --duration-s 30
# 拖拽结束后必做：校准控制器记忆并重挂外部控制
python3 scripts/rehang_after_manual.py --apply --accept-drift
```
- **验收**：空载拖拽过程零漂移、松手或超时即刹停、越界由虚拟墙拦住；重挂后 `python3 scripts/control_health.py` 四项恢复全 `True`。第 1–4 步全部通过后，再安排下一次带件 `0.20 rad/s` 抓放与力控插装实测。
