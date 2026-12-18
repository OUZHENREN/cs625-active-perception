# 2026-12-18 工作日志：相机 fast 档换档修复、效率模式复跑

日期：2026-12-18（周五）｜真机：Elite CS625 + KWR75 + Percipio PS800-E1

## 11:05 换档"连开三次"定位：候选顺序错，已改为 1 次

**实测数字**（本次机器，网线直连）：
- 带 depth（含注册+点云）任意分辨率 → **≈1.0 fps**（modeling 0.997、640x480+depth 0.994）；
- 只开 color 640x480 → **23.5–25.1 fps**；
- 320x240 → 设备拒绝：`Unsupported Texture stream resolution: 320x240`。

**原因**：`FAST_CANDIDATES` 原顺序是 ①640x480 color+depth（1 fps，低于 `FAST_MIN_FPS=10` 被拒）
②320x240（设备不支持）③640x480 彩色单流（通过）。所以每次换档固定白跑两次。

**修复**：候选重排为 ①彩色单流 ②640x480 color+depth，删除 320x240。
**验证**：`camera_mode.py fast` → `candidate 1/2` 直接 `color_fps=25.09`，
`runtime/camera_switches.log` 只增 **1** 行；`modeling` 恢复同样 1 行。

**说明**：昨天"没彻底解决"的部分正是这条——当时只加了换档审计（能查原因），
没有改候选顺序（少重启）。今天补上。

## 11:10 手册 §94

症状/真因/确认命令/处置/预防 已按编号写入真机手册，索引表同步补行。

## 11:42 效率模式第二次跑到 lift 失败：真因是载荷档没切过去（不是规划）

阶段：`grasp True 96.7s` / `grip True 19.2s`（52 mm）/ **`lift False 70.9s`**，
`plan_secs 0.05`、`exec_secs 23.98` → 规划没问题，是**执行被力矩保护拦下**：

```
chunk executor failed (rc=20): EFFORT_LIMIT: 连续 3 次采样 Σ|effort| [25.2, 25.2, 25.4] 超过阈值 25.0
```

同时刻日志：`failed to send response to /io_and_status_controller/set_payload (timeout)`（11:37:19）
→ 载荷档仍是 `empty`（25 N·m），带 16.26 kg 工件抬升需要 `workpiece`（35 N·m）。

**修复**：`switch_payload()` 失败重试 3 次（间隔 2 s），仍失败明确告警；
`plan_joint` 现在填 `workspace_parameters`（取 `config/tasks/common.yaml:workspace_bounds`），
验证：带 workspace 的规划请求返回 code=1，之后 **20 行内 0 条** `planning volume` 告警。

## 11:45 相机"25 fps 是假的"实测

| 档位 | 实测 |
|---|---|
| fast（彩色单流 640×480）| 消息率 23.5–25.1 fps |
| modeling（带 depth+注册+点云）| **1.2 fps**（6 s 只收到 3 帧，唯一画面 3 个，帧间隔 1248 ms）|

结论：25 fps 不假，但**只有彩色单流才有**；测量链路带深度就只有 ≈1 fps。流程大部分时间在
modeling（粗/精观测、模型重建），所以主观感受是"帧率很低"。

## 12:16 效率模式第三次停在 lift：笛卡尔起点用了"滞后状态"

**现象**：`grasp True 84.2s` / `grip True 19.3s` / **`lift False 45.4s`**，
`plan_secs 0.05`、`exec_secs 0.0` → 规划阶段就返回空（不是力矩、不是 touch_links）。

**定位实验**（同一位姿，只改 `start_state`）：

| 实验 | 结果 |
|---|---|
| A：`start_state` 留空（代码原状）| `fraction 0.0`，1 个点 ❌ |
| B：`start_state` = 当前实测关节 | `fraction 1.0`，7 个点 ✅ |
| 当前状态碰撞校验 | `valid=True`，接触对 `[]` |
| `plan_pose_ik` 到抬升点（同姿态）| `code 1`，25 点 / 6 s ✅ |

**真因**：`plan_cartesian` 为防"跳回旧位置"故意不填起点，MoveIt 用它自己的监控状态；
该位姿下监控状态滞后，笛卡尔第一步就失败（与 2026-12-18 首次 lift 同一签名）。

**修复**：`plan_cartesian` 失败后，用**刚读到的**实测关节（`arm_positions()`，现读不缓存）
作为 `start_state` **重试一次**，成功则打一条 WARN 说明。不改变成功路径的行为。

**另修**：`execute_assembly_chunks` 的 `--payload-profile` 默认不再写死 `empty`，
改为按控制器实际负载自动判定（≥10 kg 判带件）；测试同步更新（492 通过）。

## 12:29 面板"视觉流程"新增"更新"列（所有者要求）

六列：`步骤 / 状态 / 输入 / 输出 / 更新 / 耗时`，更新列显示该行最后一次刷新的
`HH:MM:SS`；超过 **120 s** 未刷新自动标成 `（旧）` 并转橙色——这样上一次运行的残留
数据不会再被误看成实时（所有者看到"卡在这里/耗时涨到 2383 s"就是残留数据）。
窄窗口改为按需横向滚动 + 省略号 + tooltip，不再把列悄悄裁掉。

## 12:32 重新复核"25 帧"

`camera_mode.py fast`：候选 1/2 直接通过，`color_fps=25.093`，
`runtime/camera_switches.log` **只增 1 行**（换档 1 次）；随后已恢复 `modeling`
（0.997 fps，深度流 ≈1 fps 属该机型特性）。**当前相机在 modeling 档，未在运行。**

## 12:45 面板列宽微调（所有者要求）

"更新"列左移：给"输入/输出"设上限（132 / 182 px），不再吃满整行，
`更新`紧贴`输出`之后，`耗时`不再被挤；窄窗口才出横向滚动条。

## 12:48 抬升失败的最终真因：世界工件与 attached 工件同时存在

`get_planning_scene` 读回：世界碰撞体 23 个，**含 `workpiece`**；同时 attached 也有
`workpiece` → 当前状态 `valid=False`，接触对是
`forearm_link / ft_sensor / 两指 / tool0 ↔ workpiece`（夹爪确实夹着它，所以判"碰撞"）。
对照实验：`avoid_collisions=True → fraction 0.0`；`avoid_collisions=False → 1.0（55 点）`。

**修复**：`scene_attach_workpiece.py --attach` 先删世界同名对象再挂载（两次服务分别送），
`TOUCH_LINKS` 扩到 10 个（含 `forearm_link`、`wrist_1/2_link`），并加**读回校验**。
修复后：`valid=True`、接触 `[]`、避碰笛卡尔抬升 **fraction 1.0 / 55 点**。
（注：MoveIt 对含删除项的 diff 场景偶尔回 `success=False` 但实际已应用，故以读回为准。）

## 12:50 相机 fast 档帧率复验（三次独立测量）

| 方法 | 结果 |
|---|---|
| `camera_mode.py fast` 自测 | `color_fps = 25.091` |
| 独立 10 s 订阅计数 | **206 帧 / 8.20 s = 25.12 fps** |
| 帧间隔 | 中位 **40.0 ms**、最大 40 ms、>80 ms 丢帧 **0** |

结论：**25 fps 是真的**（40 ms 严格等间隔、零丢帧）；只有彩色单流如此，
带深度链路恒 ≈1 fps。已恢复 modeling。

## 12:56 续跑前补两处（都会直接影响成功率）

**① 续跑时的力矩档**：续跑从 `lift` 开始，但 `Runner` 的 `_PAYLOAD` 从 `"empty"` 起步，
会把 25 N·m 传给执行器（实测抬升 Σ|effort|≈25.2）。现在启动时按控制器实际负载初始化
（≥10 kg 判 `workpiece`，今天读到 16.259 kg → 35 N·m）。

**② 孤儿相机容器**：`health` 出现 `color_pubs=2 / depth_pubs=2`，`ros2 node list` 有
**两个** `/camera/camera`。查明 pid 446684 是旧 launch 的 `component_container`
（父进程已变成 systemd 用户实例，即孤儿），仍在发布 `/camera/*`。
精确匹配（cmdline 同时含 `component_container` 与 `camera_container`）后 SIGTERM 清理，
`color_pubs` 回到 **1**。`camera_mode.start_camera` 现在每次启动前自动清理同类孤儿。

> 这条对"帧率到底准不准"很关键：两个相机节点同时发图时，采样会看起来忽快忽慢。

## 13:09 续跑：先失败于"三份驱动栈"，修好后 lift 仍被力矩拦（35.0）

续跑先报 `channels=0/3 超时`：查明**三份 cs625_bringup 同时在跑**（旧的 2h 未退 + recover 新起 + spawner），
端口冲突导致机器人不回连。逐份 SIGINT→TERM→KILL 清到 0 后，单份启动 `PREFLIGHT_OK`。

再续跑，`lift` 这次**能规划也能执行**（`exec_secs 59.0`、碰撞校验 43/102 点全无接触），
但三次都停在力矩：`EFFORT_LIMIT [35.0,35.0,35.0] 超过阈值 35.0，effort_peak=28.0`。
抬升过程中 TCP 从 0.2168 升到 **0.3217**（已抬起约 105 mm）才被取消。

## 13:12 所有者决定：带件力矩上限临时放宽到 45 N·m

`EFFORT_ABS_LIMIT_NM["workpiece"] = 45.0`（空载仍 25.0）。**机器人自身保护 46，余量 1 N·m**，
已在手册 §97 写明"这是临时值，勿再上调；45 仍触发就是真卡住"。
测试同步：`test_effort_payload_profile` / `test_effort_watchdog` 上限放到 45（492 通过）。

## 13:20 lift 通过（45 N·m 生效），transit 被关节安全区间拦下

`lift ok=True 35.9s`：TCP `0.2168 → 0.4767`（抬起 260 mm），带件力 101.5 N。
紧接着 `transit` 失败：`REFUSED_OUT_OF_RANGE_PLAN: 计划第 7 点 elbow_joint=-59.6° 超出安全区间`（rc=19）。

## 13:24 所有者批准：安全关节区间按"转运 + 插入"重新标定

用 40 个随机种子对该位姿枚举 IK，实测解：
`pan=+33.3° lift=-110.0° elbow=-59.3° w1=-100.4° w2=+90.8° w3=+65.4°`
→ 只差 **0.7°** 就越过旧肘上限 −60°，却卡死整条转运。

**新区间**（两处表必须一致：`execute_assembly_chunks.SAFE_JOINT_LIMITS` 与 `plan_pose_ik.ABSOLUTE_LIMITS`）：

| 关节 | 旧 | 新 |
|---|---|---|
| 底座 | ±100 | **±110** |
| 肩 | −130..+10 | **−135..+15** |
| 肘 | −160..−60 | **−160..−45** |
| 腕 1/2/3 | ±150 | **±160** |

测试同步（4 处硬编码期望值），492 通过；手册 §98 + agent_memory 关节表同批更新。

## 13:40 续跑反复"挂不上控制器"的真因（脚本默认值）+ 修复

`resume_task.sh` 默认 `RESTART=1`，**每次续跑都重启驱动栈**。今天驱动栈本来健康，
我却连续调用它 → 重启与在跑的栈抢端口 → `channels=0/3` 空等 120 s；更糟的是有两份
`recover_driver_stack.sh` 同时在跑（864744/865666）互相覆盖。

**修复**：默认改成"先查四项门，健康就跳过重启"（新增 `--restart` 强制、保留 `--no-restart`），
并用 `flock` 串行化重启，两个恢复同时跑会直接拒绝。
清理后单份启动 → `四项门 True/True/True/True`，`arm_controller: active`。

## 13:45 面板：视觉流程下方新增"关节力矩 Σ|τ| 实时"曲线

- 位置：视觉流程表 + 视觉实验数据**下方的空白区**（`tail_layout`，伸缩权重 1）；
- 数据：只读订阅 `/joint_states`，六轴 `Σ|effort|`（N·m），100 ms 刷新，保留 900 点；
- 画面：绿色曲线 + **红色虚线 = 当前负载档上限**（带件 45 / 空载 25，按控制器实际负载自动选），
  顶部一行读数 `Σ|τ| = X.X N·m ｜ 余量 +Y.Y N·m ｜ 峰值 Z.Z`；>80% 转黄、超限转红；
- 实测渲染：`Σ|τ| = 27.9 N·m ｜ 余量 +17.1 N·m ｜ 峰值 29.8`，上限线 45 清晰可见。

## 13:46 力矩上限 45 与新区间改为**永久值**

手册 §97 的"临时放宽"措辞已改为"2026-12-18 所有者批准，永久生效"；
agent_memory 仍写"临时"的地方同步改为"永久"。§98 的关节区间本身即按新工况永久标定。

## 13:50 六维力正式接入插入段（接触卫士）+ 插入段只规划体检

**为什么之前"买了没用"**：`force_control_admittance.py`（186 行，12-16 写好、5 项测试）
**一直没有接进** `run_pick_and_place` 的插入链，所以插入实际是纯位置控制。

**本次接线（3）**：`execute_assembly_chunks.py` 新增**六维力接触卫士**
（`--force-guard-n / --force-guard-fz-n / --force-guard-hold`）：
相对"动作前基线"的 |ΔF|>25 N 或 |ΔFz|>15 N 连续 2 个采样即取消轨迹（退出码 21），
`run_pick_and_place` 只在 `pre_insert / insert / straighten` 传这组参数（阈值在
`config/tasks/common.yaml:insert_guard`）。纯判定函数 `force_violation()` 有 6 项测试。

**体检（2）**：新增 `scripts/check_insert_path.py`（只规划、不动臂）：IK+安全区间+工作空间、
点云距离、**逐段开避碰的笛卡尔可达比例**。结果见手册 §99：
`insert` 11 点全可达；**`straighten` 被拒**——`tool0` 与槽夹具接触，x/z 各方向挪 10–60 mm 仍拒。

**同时**：挂载工件的碰撞体新增 `--mesh`（STL 12644 面）选项，盒子会把 465 mm 包围体算实心。

## 14:18 续跑：transit/staging/pre_insert 通过，insert 触发 45 N·m 并被保护

| 阶段 | 结果 |
|---|---|
| transit | OK 30.1 s |
| staging | OK 70.0 s |
| pre_insert | OK 38.2 s |
| **insert** | **FAIL 217.4 s**：`EFFORT_LIMIT [45.2,45.3,45.1] 超过 45.0`，碰撞校验 211 点全无接触 |

随后重试时机器人**自身故障断电**：`safety_mode=9(FAULT)`、`robot_mode=3(POWER_OFF)`，
驱动日志 `[EliteCSPositionHardwareInterface]: Power off`。**当前机器人仍未上电**。

**两处必须更正的认识**：
1. **"机器人自身保护 46 N·m"是错的**：`/robot_description` 实际力矩上限为
   **肩 730 / 肘 430 / 腕 100 N·m**。46 是 2026-12-01 卡死时**观测到的 Σ|effort|**，
   被误当成配置限值 → 手册 §97 已作废该说法。
2. **我的监测有漏**：14:18:15 那条 `refusing to move: safety_mode=9 / robot_mode=3`
   其实已进入 `rosout_watch` 日志，但我在汇报时只看了阶段日志、没主动 grep ALERT，
   等于"没监测到"。已新增 `scripts/watch_run.py`：把 /rosout 的 WARN+ **与
   safety/robot 模式变化**一起落盘，非 NORMAL 一律 ALERT。

**结论（所有者）**：插入必须做力控；纯位置控制在 16.26 kg / 270 mm 力臂下成功率极低。
力控解决对中与接触，但**重力矩**要另靠姿态（减小力臂）或改变插入方向。

## 14:25 新增"延迟 20 s 闭合夹爪"任务（一个人取卡住工件用）

`scripts/gripper_delayed_close.py` + VS Code 任务 **⑱ 夹爪 · 延迟20秒闭合**：
倒计时 20 s（每秒打印，最后 5 s 加重提醒）→ 到点用 **`pos 52`** 闭合
（**不用** `init/close`：12-15 事故就是它们全闭导致掉件）。
安全：必须 `--unlock` 显式解除"工件在位"锁；随时可 `Ctrl-C` 或
`touch runtime/gripper_close_cancel` 取消；闭合前读到已 <10 mm 则拒绝重复闭合。
3 项测试（倒计时继续/取消/Ctrl-C）通过。

## 14:28 45 N·m 的定位再校正 + 插入段改力控

- 所有者确认：**45–46 这个量级对该姿态是真实的**（45.2 后一点就进保护），
  所以 45 作为软件闸合理（比真正触发保护低约 1 N·m）；手册 §97 已按此改口径。
- **插入段改为力控**（手册 §100）：`run_pick_and_place` 的 `insert` 调
  `force_control_admittance.py`（目标 ΔFz=5 N、20 µm 步长、预算 30 mm、硬面减半步长），
  开关在 `config/tasks/common.yaml:insert_admittance`（默认 enabled）。
- 离线自检：97/20/300 N/mm 三种刚度全部 DONE，终值 4.7–4.8 N，峰值 ≤6.0 N。

## 14:40 修正：延迟闭合的默认值错了（52 → 0 mm）

所有者实测发现：脚本默认 `--width 52` 正是**当前张开量**，闭合等于没动。
夹住卡在槽里的工件应该**全闭到 0 mm**（指爪合拢夹住工件）。
已把脚本默认改 `0.0`（`--width 0`），VS Code 任务 ⑱ 同步改为 `--width 0`；
`--width >0` 仍可用于"只合到某个宽度"。3 项测试仍通过。

**教训**：这类"辅助动作"的默认值必须按**目标物理效果**定（夹住=全闭），
不能沿用"带件夹持宽度"这种任务参数。

## 14:55 三个结论 + 两处补强

**① 指令角确认**：14:17 那次"最后指令"关节角的 FK = **9.98°**（配置 `insert_q` = 10.01°），
而实测姿态 **8.4°** → **不是命令给错了，是执行只到 8.4°（1.6° 伺服下垂）**。
所有者确认以 **−10° 为准**。

**② 插入前姿态前验（新增，硬性）**：`run_pick_and_place` 在 insert 之前
`apply_tilt_correction()`：读实测姿态 → `corrected_quat()` 反推指令角 → **原地慢速纠姿**
（v=0.02）→ 复核；偏差 >0.8° 就**停，不许下压**。5 项几何测试通过
（含"1.6° 下垂 → 8.4° 读数"与"纠正后残差 ≈0"）。

**③ 插入链权威改为最新实测**：`reference_insert_chain()` 优先读
`runtime/measurements/slot_latest.json`（verdict=OK 且 <120 min）；今天那份已 164 min
→ 明确打印"回退 config slot_origin（历史值）"，**逼着重测**再插。

**④ 单关节力矩闸（补 14:18 漏检的 wrist_1 过载）**：`execute_assembly_chunks`
新增 `--joint-effort-frac`（默认 0.70；上限 肩 730 / 肘 430 / **腕 100** N·m），
任一轴连续 2 采样超 70% 即取消（退出码 22），并打印各轴峰值。
原因：Σ|effort| 是总量，单轴过载会被其它轴余量稀释。

**⑤ 手册 §101**：把插入全流程（准备→抓取→搬送→**姿态前验**→力控插入→扶正→释放→退出）
逐步骤写清，附判据速查表。

## 16:35 按批准的计划做三项（全部离线，未碰真机）

**A1 把三条力矩保护重写进 125 Hz 流式循环**（`force_admittance_stream.py`）
- 新增 `SafetyLimits`（Σ|τ|45、单关节 70%、工作空间/深度/横向 1.5 mm、力 25 N、力矩 5 N·m、力龄 50 ms）
  与纯函数 `check_cycle()`；常量 `SAFE_JOINT_LIMITS`、`JOINT_EFFORT_LIMIT_NM` 与执行器同口径。
- 原因：这三条原本只在 `execute_assembly_chunks.py` 里，切到 `forward_position_controller`
  的力控路径**根本不经过它**，保护等于不存在。
- `--hold-test` 改为"零位移保持 + 全保护"：每周期跑完整包络，任一触发即 `PROTECT_ABORT`。

**A3 控制器切换全成或回滚**：新增 `switch_controllers_safe()` —— 切后立即
`list_controllers` 复核，不满足"目标 active 且原控制器 inactive"就立刻反向切回并报告；
`--hold-test` 用 `try/finally` 保证异常/中止也切回 `arm_controller`。

**C1 两个教学脚本改绕枢轴**
- `straighten_in_slot.py` / `assembly_search.py` 原来是 `R(quat) * R_y(θ)` **右乘**（绕夹爪中心，
  与工件枢轴差 276 mm），改为 `pose_math.rotate_around_pivot()`；因为枢轴固定 ⇒ **TCP 位置随动**，
  两脚本的 `plan_and_run` 现在同时传位置与姿态。
- 离线校验：枢轴世界坐标漂移 **0.000 µm**；转 1.5° 时 TCP 位移 **7.237 mm**（理论 276.4·sin1.5°=7.235 mm）。

全量测试：**513 passed**（新增 7 项流式安全/枢轴单测由子代理编写）。

## 16:40 子代理审计结果与同源修正（全部离线）

**审计（只读）发现**：全仓"对末端/工件旋转"的代码共 3 类，
真正的 y 轴倾斜/转正链路（`insert_from_slot` / `lock_from_insert` / `goto_slot_insert` /
`record_slot_reference` / 两条链的调用方）**全部已绕枢轴**，无残留；
但仍有 **2 处"原地绕工具 z 右乘"**：`teaching/fine_adjust.py:142`、`move_tcp_linear.py:207`
（空载可用，带件在槽内会扫壁）→ 已登记 TODO 待所有者定夺。
另发现 `ft_latency_probe.py` 仍用 **353 mm** 力臂估算（旧 TCP），已改为读 config 的 99.5。

**修正（同一提交内）**
1. `pose_math.TCP_TO_PIVOT_XYZ` 改为**读 config** `workpiece_pivot_in_tcp_mm`
   （此前硬编码 [-15.5,0,276]，与 config 重复权威；数值不变）。
2. 单关节力矩闸改为**绝对上限优先**：腕 35 / 肘 250 / 肩 500 N·m（均低于 Σ 45），
   这样单轴过载**先被抓到并报出关节名**——这正是"腕 1 过载没报出来"的根因
   （原顺序先判 Σ|τ|，而 70%×100=70 > 45，单关节分支永远不可达）。

## 17:15 力控状态机独立监视窗（D 项，只读）

新增 `scripts/force_control_panel.py`（PyQt5，**只读**）+ VS Code 任务 **⑲ 力控 · 状态机监视（只读）**
（任务总数 23）。数据来自新话题 **`/force_control/state`**（JSON，由
`force_admittance_stream.ForceStateBroadcaster` 发布）。

**六个区块**（`--smoke` 离屏出图已验证 1200×760）
1. 状态机带：APPROACH→ENTRY→ALIGN→SLIDE→BOTTOM→STRAIGHTEN→RELAX→DONE，当前态高亮 + 停留秒数；
2. 六维力/力矩条形图，每轴带阈值线（Fx/Fy 8 N、F 25 N、M 5 N·m）；
3. 判据灯 8 项：**保护在生效**（直指"切控制器后保护是否失效"）、Σ|τ|、Fz 平台化、
   θ vs θ_max、X 偏移、Y 偏移、深度、腕1(J4) 占比；
4. 关键量：深度/目标、θ/θ_max、X/Y 偏移、循环性能（Hz · 雅可比龄 · 端到端延迟）；
5. 事件日志（首次接触/顶壁回退/横移/转正遇阻/ABORT，带时间戳）；
6. `--demo` 可用假数据走一遍状态机，无需 ROS 与机器人。

`--hold-test` 现在每周期同时广播真实状态（state=HOLD（零位移）、F/M、effort），
所以"机器人不上电也能先看界面"。
新增 5 项面板逻辑单测（灯色按比值、缺数据显示 na 而非 0、字段缺省不崩）。

## 17:25 阈值表单一化（B1/B4）

新增 `scripts/force_control_rules.py` + `config/tasks/common.yaml:force_control`：
- **所有** 目标/通过/回退/ABORT 阈值只在这一个 config 段里定义，代码不许再写魔法数字；
- 判据一律 **接触门控 + 相对阈值（带噪声地板 2.0 N）**：
  ALIGN 必须同时满足 视觉残差 ≤0.5 mm、ΔFz≥3 N（确有接触）、`|Fx|,|Fy| ≤ max(0.35·ΔFz, 2 N)`、
  X/Y 累计修正 ≤5 mm；预算将尽仍无接触 → 上抬 3 mm 重搜；超预算 → ABORT。
- SLIDE 用 `dFz/dz ≤20 N/mm`（平台化）+ `|ΔMy|>1.0 N·m` 回退 + 槽内横向 >1.5 mm ABORT。
- BOTTOM 用 `ΔFz≥8 N` 且 `|dFz/dz|≤10 N/mm` 连续 3 次 + `θ_max` 与 **1.5°±0.5°** 比对。
- 流式包络 `SafetyLimits.from_rules()` 也从这张表构造（力/力矩/深度/横向/力龄一个来源）。
- `python3 scripts/force_control_rules.py --check` 打印人看的阈值表 + 自检
  （噪声地板、ratio×contact 是否被地板吃掉、包络力是否低于找正压力）。
新增 9 项单测：**"悬空 F=0 不许判对中"**、**"ΔFz=3 N 时阈值用 2 N 地板而不是 1.05 N"**、
SLIDE 三条回退/中止、BOTTOM 连续次数与 θ 比对、包络首越界。

## 17:30 A2 位置流安全包络（槽系盒 + 限速 + 看门狗）

位置流没有 MoveIt 避碰、也没有控制器限速，所以三件事自己做：
1. **槽系包络盒**（`config/tasks/common.yaml:force_control.envelope.workspace_box`）：
   以槽口中心为原点，X/Y 各 ±6 mm、槽口以上 40 mm、以下 35 mm；`tcp_box_violation()`
   越界即返回具体原因（"X 偏槽口 −7.0 mm 超出 ±6 mm"）。
2. **速度截断** `speed_limited_step()`：把"想去的位置"按最大 5 mm/s 截断并返回实际速度
   （5 mm/s × 8 ms = 40 µm/周期，实测一致；小步不放大）。
3. **力数据龄看门狗**：>50 ms 直接判不安全（已有，`check_cycle` 第一项）。
包络检查顺序：力龄 → 力/力矩 → 速度 → 深度 → 槽系盒；`--hold-test` 在有槽口/TCP 数据时也会跑盒检查。
新增 4 项单测（盒内/四向越界/无位姿不许通过/限速截断）。全量 **548 passed**。

## 18:45 A4 端到端延迟：先做**离线估计器**（不动臂）

`scripts/analyze_ft_latency.py`：
- `estimate_delay(t_force, force_z, t_pos, pos_z)` → 重采样到公共网格后做互相关，
  返回位置滞后于力的 **lag_ms**、峰值相关、零延迟相关；
- `--selftest`：合成"固定 18 ms 延迟 + 噪声"→ 估计 **18.0 ms**、相关 0.9999（PASS）；
- `--csv`：读 `t,force_z,tcp_z` 三列（`ft_latency_probe.py --apply` 或实验归档）；
  相关 <0.6 直接判"激励不足、不能据此定阻尼"（返回码 2），不硬给数字。
**自己踩的坑并已修正**：第一版 selftest 给位置加了 0.15 一阶低通，结果 18 ms 被估成 30 ms——
那是**测试模型**引入了额外相位延迟，不是估计器错误；改为纯延迟模型后精确还原。
4 项单测（0/8/18/40 ms 还原、零延迟优先、退化输入不返回假结论、常量信号相关为 0）。

**真机部分（未执行）**：需 `ft_latency_probe.py --apply`（0.3°/约 0.5 mm 微动，四项门 + 你在场）
采一次数据，再用本工具出数字；按规则我不会自行执行。

## 19:10 6 维导纳 + 工艺状态机 + SIL（全离线）

新增 `scripts/force_admittance_core.py`：`Admittance6D`（轴向恒力 + 进给、X/Y 柔顺/视觉伺服、
绕枢轴往复、绕 x 力矩自对齐）+ `SpringPlant`（SIL 被控对象：轴向带**摩擦饱和**、
横向带**间隙**、力矩弹簧）+ `Machine`（APPROACH→ALIGN→SLIDE→BOTTOM→STRAIGHTEN→RELAX→DONE）。

**SIL 结果（三档表面刚度 × 五个初始偏差）**
| 表面 k | 0.3 mm | 2.0 mm | 4.0 mm | 10 mm | 20 mm |
|---|---|---|---|---|---|
| 20 N/mm | DONE 0.34 mm | DONE 0.49 | DONE 0.50 | **ABORT** | **ABORT** |
| 97 N/mm | DONE 0.52 mm | DONE 0.49 | DONE 0.50 | **ABORT** | **ABORT** |
| 300 N/mm | DONE 0.55 mm | DONE 0.49 | DONE 0.50 | **ABORT** | **ABORT** |
（DONE 时 |θ| ≤0.01°、峰值力 12 N < 25 N 包络、用时 13.6 s = 24 mm ÷ 2 mm/s 进给）

**SIL 过程中查出的 5 个设计错误（都已改，不是"调参"）**
1. **纯力跟踪在摩擦 > 目标力时一动不动**（Fz 到 5 N 就 dz=0）→ 必须加**进给前馈**，
   力只负责限幅与接触判断；这也是"边转边插"能持续下压的前提。
2. **间隙内没有接触力**（|offset| < 1.5 mm 时 F=0）→ 横向不可能靠力找正，
   ALIGN 必须用**视觉伺服**，力只作接触确认（与判据表一致）。
3. 我最初把"控制器以为的偏差"当真值 → 回退时清零就把 10 mm 误差"改没了"；
   改成**真值模型**（真值 = 初始偏差 + 实际执行量）后，10 mm 立刻如实判 ABORT。
4. 斜率判据拿单周期 ΔFz/Δz 用，刚接触的弹性段（97 N/mm）会被误判"顶壁" →
   改为**跨 0.3 mm 行程**且**越过 1 mm 弹性段**才判平台化。
5. `BOTTOM` 要求 ΔFz≥8 N，而 SLIDE 目标力只有 5 N → 永远到不了；
   现在到 BOTTOM 段把目标力提到 `fz_n+2`（仍是力控，不是位置硬顶）。
新增 15 项 SIL 单测（3 刚度 × 3 偏差收敛、10/20 mm 拒绝、纯力项保目标、进给下有界、
单周期限速、深度预算中止）。

## 19:15 真实时钟 125 Hz 闭环联调（`--sim`）

**先查证一个缺口**：仿真里**没有力传感器**。`cs625_ap_description` 只对 `ft_sensor` 写了
`<gazebo><gravity>false</gravity></gazebo>`，**没有 `sensor type="force_torque"`**，
也没有 gz→ROS 的 wrench 桥 → **Gazebo 目前无法验证力控**（不是"没跑"，是"物理上给不出力"）。
已登记 TODO（下一步）。

因此先做能做的：`force_admittance_stream.py --sim`——用 `SpringPlant` 当接触模型，
按**真实时钟**跑 125 Hz，把"控制律 → 状态机 → `/force_control/state` → 监视窗"整条链走通，
**不发布任何关节命令**（`/forward_position_controller/commands` 在 sim 路径里根本不存在）。

实测（25 s）：**125.1 Hz**，周期中位 **8.0 ms**、最大 **9.1 ms**、**>12 ms 占比 0.0%**；
状态序列 `ALIGN → SLIDE → BOTTOM → DONE`；末态 深度 24.07 mm、残余横偏 **0.49 mm**、θ **+0.00°**。

## 19:40 仿真力传感器：第 0 步通过并落库（两个关键发现）

**发现 1（决定可行性）**：单独 `<preserveFixedJoint>true</preserveFixedJoint>` **无效**，关节仍被合并成 `<frame>`。
必须**同时**在**关节**上写：
```xml
<gazebo reference="upper_to_ft_joint">
  <disableFixedJointLumping>true</disableFixedJointLumping>
  <preserveFixedJoint>true</preserveFixedJoint>
  <sensor name="ft_sensor_wrench" type="force_torque">…</sensor>
</gazebo>
```
实测转换后 SDF 里：`<joint name='upper_to_ft_joint' type='fixed'>`（第 489 行）内含
`<sensor name='ft_sensor_wrench' type='force_torque'>`（512 行），`<link name='ft_sensor'>` 保留。

**发现 2（会改变验收判据）**：本仿真对**所有机器人 link** 写了 `<gravity>false</gravity>`
（源码注释原文："仿真只验证几何与控制器一致性，不验证力精度"）。
→ 仿真力传感器静态读数应 ≈**0 N**，**不会有 62.8 N**；62.8 N 的重力校验只对真机成立。
规格第 4 条已改。另：`ft_sensor` link 质量被合并成 **5.152 kg**（= 0.360 传感器 + 4.7921 工具体），
说明它和真实 KWR75 一样**量的是下游全部**（工具体 + 双指 + 工件）。

**已落库**：`cs625_active_perception.urdf.xacro`（关节豁免 + 传感器，在 `sim_ignition` 分支内）、
`sim_gz_bridge.yaml`（`/world/cs625_real_cell/model/cs/joint/upper_to_ft_joint/sensor/ft_sensor_wrench/force_torque`
→ `/ft_sensor/wrench`，`WrenchStamped`，frame `ft_sensor`）。尚未启动 Gazebo 验证活数据。

## 21:15 开工失败真因：camera_mode.py NameError + 拓展坞换了 COM 口

**开工在相机步骤崩**：`scripts/camera_mode.py:521` 调 `pathlib.Path("/proc")`，但文件只
`from pathlib import Path` → `NameError: name 'pathlib' is not defined` → 开工 exit 5
（驱动/四项门/effort 流都正常，机械臂无关）。已改用 `Path`，全量 567 测试通过；
`camera_mode.py modeling` 复跑成功起相机（1280×960，已出帧）。

**拓展坞导致端口号变化（usbipd list）**：`2-1 1a86:7523 CH340 (COM12)` = 夹爪；
`2-2 0403:6001 FTDI` = KWR75 力传感器（COM7）。
- 夹爪：现在 **COM12** 不在 COM9 → 脚本里 COM9 硬编码（gripper_link.sh / gripper_page.py /
  cs625_ui.py / start_real_stack.sh / gripper_delayed_close.py / stop_all_drivers.sh）；
  用临时副本改 COM12 读 status 成功（`ok:true, position_mm:0`）→ 硬件正常。
- 六维力：COM7 能读，`/ft_sensor/wrench` 有数据 F=[4.91, 24.98, 60.75] N（空载 ~62.8 N 合理）。

**性能下降（关键）**：/ft_sensor/wrench **交付 32 Hz**（中位周期 31.1 ms，均匀），而节点
`/ft_sensor/diagnostics` 报采样 `rate_hz=1002.4` → 慢在 **Windows PowerShell 流**：
`--source auto` 找不到 `/dev/ttyUSB*` 就回落 windows 路径（此前 996.8 Hz 是 WSL 串口路径）。
恢复 1 kHz：管理员 `usbipd bind/attach --busid 2-2` + `latency_timer=1` + 重启 ft node。
32 Hz 对 125 Hz 力控不够（8 ms 周期要新力，31 ms 才来一条）。

## 21:35 力传感器恢复到 ~900 Hz 交付（走 WSL 串口）

所有者以管理员执行 `usbipd bind --busid 2-2` 后 `attach --wsl --busid 2-2` 报
`Device busy (exported)` —— **真因是我们的 ft_sensor_node 正占着 COM7**（Windows 流）。
停掉节点再 attach → `/dev/ttyUSB0` 出现；重启 `ft_sensor_node --source auto`（改走串口）：
- 节点内部：**1045–1090 Hz**，坏帧 4、重同步 5（8k 帧）
- ROS 交付：**892 Hz**（8 s 收 7137 条，周期中位 0.07 ms、max 17.9 ms）
- 对比修复前：**32 Hz** → 恢复约 28 倍；对 125 Hz 力控循环足够。
- `latency_timer` 仍是 16（设置需 root，已告知所有者执行）
夹爪端：所有者选择方案 A（设备管理器把 CH340 改回 COM9，不改脚本）。
手册已加 §102（症状/真因/确认命令/处置/预防）。

## 22:05 坏帧/重同步改为"变化率 + 告警"，写进诊断与主面板

**原因分辨**：累计值从 4 → 16 看着涨，其实是跑得久；按 286 s 折算 ≈ 5.6 次/分（0.009% 帧），
属拓展坞 + usbip 的正常抖动水平，**不影响力控**（每次仅丢 1–2 帧 = 1–2 ms，125 Hz 循环只取
最新有效值，50 ms 看门狗远大于此）。
**改动**
- `ft_sensor_node.py`：诊断 JSON 增 `bad_per_min / resync_per_min / warn`；
  阈值 `BAD_EVENTS_WARN_PER_MIN=30`（=0.05% 帧，正常 3–6/min）；超阈用 `warning` 日志并提示查拓展坞/线路/usbip；
  新增纯函数 `event_rates()`。
- 主面板六维力组下方新增一行：`力传感器 1015 Hz ｜ 坏帧 3（0.0/min）｜ 重同步 4（0.0/min）`，
  `warn` 时整行转红。
- 4 项单测（每分钟口径、突增告警、零增量不告警、span=0 不炸）。
**关于"一直插着会不会伤传感器"**：节点退出时（finally）会发 `stop_cmd`（0x43 AA 0D 0A）停流再关串口
（已有行为）；所以"不用时停节点"就等于停采。每天拔插拓展坞比拔插传感器端 USB 口更保护接头——这个思路没问题。

## 22:20 停机核查（所有者：真机与驱动均已关闭）

**结论：机械臂与驱动确实全停，但留下了 6 个孤儿进程，已清理。**

| 检查 | 结果 |
|---|---|
| 驱动端口 30001–30004 | **全部关闭**（0 个监听）✅ |
| `eli_ros2_control` / `ros2 launch cs625*` 进程 | **0 个** ✅ |
| `/dev/ttyUSB*` | **不存在**（usbipd 已 detach 或传感器断电）✅ |
| `/ft_sensor/wrench` 发布者 | 0（ft 节点已随停机停止）✅ |
| 四项门 | sockets/controller/joint_states 全 **False**（符合停机）|

**清理的孤儿（父进程都是 systemd 用户实例 381，启动它的 launch 已退出）**
1. `camera_container` pid 1072534（47 min，仍占着 /camera/*）
2. `controller_stopper` ×4（9 h，属于早期驱动 launch）
3. `cs625_sensor_adapter` pid 1042909（2 h17，属于那次仿真 launch）
4. `robot_state_publisher` ×3、`move_group` ×1（9 h / 2 h28，同上）
5. `/tmp/rosout_watch.py` pid 709302（11 h，早前会话的看门狗）

**一点说明**：`control_health` 里 `robot_program: True` 是**误导**——该函数在话题不可用时返回
`None`，而汇总把 `None` 当作"未知→不判失败"，所以停机时它也显示 True。看
`sockets/controller/joint_states` 三项全 False 才是准确的停机判据。

**未清理**：`ft_page.py`（1 天 6 h 的六维力网页 UI，属所有者工具，不是驱动残留）。

## 23:10 仿真力传感器打通（两个坑，均已修）

**① gz 话题名是 `forcetorque`（无下划线）**
`gz topic -l` 同时列出 `.../sensor/ft_sensor_wrench/forcetorque` 和 `.../force_torque`，
但**只有 `forcetorque` 有数据**；桥接写成 `force_torque` 会"创建成功但永远收不到"。
实测 `gz topic -e` 在 forcetorque 上拿到 force/torque 全字段。已改 `sim_gz_bridge.yaml` 并注释说明。

**② 单独重启桥接必须带 `GZ_PARTITION`**
`sim_cell.launch.py` 会给自己的所有进程注入 `GZ_PARTITION=cs625_<epoch>`；我单独起
`sim_sensor_bridge.launch.py` 时没带，桥接连的是**另一个 GZ 分区**，于是 gz 有数据、ROS 没有。
带上同一分区重启后立刻通。

**验收结果（规格第 3 节）**
| 项 | 结果 |
|---|---|
| SDF 有 joint + sensor | ✅ `upper_to_ft_joint` 固定关节内含 `force_torque` |
| gz 话题 | ✅ `.../sensor/ft_sensor_wrench/forcetorque` |
| ROS 收到 | ✅ `/ft_sensor/wrench`，`frame_id=ft_sensor` |
| 速率 | ✅ **979 Hz**（10000 消息窗口，max 间隔 39 ms）|
| 静态读数 | **≈0 N**（1e-12 量级）← 因为机器人 link 全关了重力（见下）|

## 23:40 力精度模式（tool_gravity）实测：力对了，但腕部力矩顶到上限

**改动**：`cs625_active_perception.urdf.xacro` 新增 `tool_gravity`（默认 **false**），
为 true 时**只给工具侧 4 个 link**（ft_sensor 0.360 + tool0 4.7921 + 双指 2×0.5524 = **6.257 kg**）
恢复重力；臂身 8 个 link 仍无重力。`sim_control.launch.py` 加同名参数并转发。
（第一版漏了 tool0 → 只读到 10.8 N；补上后 61.3 N，验证了"少 47 N"就是工具体。）

**实测（tool_gravity:=true，静止 6 s）**
| 项 | 结果 | 判读 |
|---|---|---|
| 静态 \|F\| | **61.32 N**（期望 6.257×9.81=**61.4 N**）| ✅ 差 0.1 N |
| \|F\| 标准差 | **0.000 N** | ✅ 仿真无噪声 |
| 关节位置漂移 6 s | **0.0 mrad** | ✅ 位置控制没下沉 |
| Σ\|τ\| | **657.1 N·m** | ❌ 远超真机 45 N·m 门槛 |
| 其中 腕1 / 腕2 | **−100.00 N·m = 额上限** | ❌ **腕部顶死** |

**结论（重要）**：仿真的**力**可以当真（61.3 N），但**关节力矩不能与真机比较**——
臂身无重力 + 合成惯量使腕部一直骑在 100 N·m 上限。
所以：
- `tool_gravity` **只用于**验证重力投影、零点漂移、绝对力阈值；
- **闭环跑的时候不要开**：用 `tool_gravity:=false` + 在力反馈上**数值叠加 61 N 基线**，
  这样力基线与真机一致，而 Σ\|τ\| 检查仍按真机 45 N·m 口径（不会被仿真假力矩误触发）。

## 23:55 力矩诊断收尾：gz 的 effort 不可信，但**我们自己的观测器可信**（已校验）

**更正我先前的两个判断**
1. ❌ 我说"生成模型丢了 `<inertial><origin>`"——**错**。真实块是
   `<inertial><origin rpy=... xyz=...>`，我正则按 `xyz=` 在前的顺序匹配才误判。
   实测 5 个 link 都有 CoG（tool0=0.075345、ft_sensor=−0.016931、指=−0.0215/0.0715/0.0549）。
2. ✅ 保留的结论：**gz 的 joint effort 在位置接口下会被限额截断**（wrist_1/2 恰好 −100.00
   = URDF 限额），所以不能用它判 Σ|τ|。这不是物理错，是**通道选择**问题。

**新增 `scripts/sim_torque_observer_check.py`（只读）**：用「URDF 质量 + CoG + `/compute_fk`」
自己算重力在 ft_sensor 系的力与力矩，与实测 `/ft_sensor/wrench` 对比。
**实测（tool_gravity:=true，静止）**
| 量 | 预测 | 实测 | 差 |
|---|---|---|---|
| Fx | 58.87 N | 58.81 N | 0.06 |
| Fy | 0.56 N | 0.56 N | 0.00 |
| Fz | 17.37 N | 17.35 N | 0.02 |
| \|F\| | 61.38 N | 61.32 N | **0.06 N** |
| M | [−0.04, +3.79, +0.02] | [−0.04, +3.78, +0.02] | 0.01 N·m |

→ 判定 **PASS（最大偏差 0.06 N / 容差 2 N）**。**结论：模型的质量/CoG 是对的，
观测器也是对的；不能用的只是 gz 报的 joint effort。**
4 项单测（解析质量/CoG、总重量、r×w 力臂、缺帧报错）。

## 00:05（12-19 记于 12-18 日志，按起点日期归属）L1 辨识器 + 一个真实教训

新增 `scripts/identify_contact_params.py`：从"深度 vs 轴向力"记录里辨识
**接触刚度 k**、**摩擦平台力**、**末段是否已平台化**；延迟继续用 `analyze_ft_latency.py`。

**第一版错了并被自检抓住**：把平台段也算进刚度回归 → k=97 N/mm 被拟合成 **0.61 N/mm（R²=0.10）**。
原因是饱和后斜率为 0，点又多，把回归拉平。修正：先用尾段中位数求平台力，再**只用
`contact_n ≤ F ≤ 0.8×平台` 的弹性点**做回归 → 复原 **k=97.00 N/mm，R²=1.0000**。
这个错误在真机上会直接表现为"该退不退、一路下压"，所以专门留了一条反证测试。

4 项单测：带上界复原真值、不带被低估（反证，防退化）、平台/末段判定、点数不足返回 None。

## 00:10 用 12-15 真机接触数据跑辨识：只有 1 条可用，k≈92.9–96.6 N/mm

用 `runtime/ft_contact_test_20261215_*.csv`（5 条）实跑，暴露出三个必须写进判据的坑：

| 文件 | 结果 | 原因 |
|---|---|---|
| 135845 | **k = 92.86 N/mm，R² = 0.998**（扣基线后）| ✅ 唯一可用：加载腿、ΔF 到 38 N |
| 134715 | 拒绝：有效接触点 0 | fz 58.7→61.0 N 几乎不动 → 那是**工具自重 60 N**，不是接触 |
| 140152 / 134003 / 135721 | 拒绝：不是加载腿 | 力随深度**递减**（34.8→4.8 N），是释放/预载段；直接拟合会得 **−79.8 N/mm** 的负刚度 |

**therefore 三条新判据（已写进工具）**：
1. **扣重力基线**——工具自重约 60 N，不扣会把重力当接触力（134715 就因此算出 0.95 N/mm）；
2. **只取加载腿**（`direction=down` 且力随深度递增 ≥70%）——否则得负刚度；
3. **弹性段上界 0.8×平台力**——否则 97 N/mm 被平台拉成 0.61。

**结论**：12-15 那批试验**不是为辨识设计的**（行程只有 0.3–0.5 mm、无双腿对照、有些起始已受力）。
L1 需要一条专用协议：**接触前记 1 s 基线 → 0.1 mm/步 → 行程 3 mm → 每步停 1 s → 上下各一遍并标注方向**。
工具已能直接读 `ft_contact_test` 的 CSV 格式，协议定了就能一键出 k。

## 00:20 停下来自查（所有者提醒"别一股脑往前死推"）

**先改一处我自己的隐患**：`--profile identify` 原先把力上限设成 **25 N**，而力卫士阈值也是 25 N
→ 任何 overshoot 直接撞护栏。已改为 **15 N**（辨识只需要"弹性段 + 平台起点"，
97 N/mm × 0.15 mm、平台 ~12 N 都在 15 N 内够用）。

**当前我认为"不靠谱、必须停下来想清楚"的 7 条**
1. **仿真工件是假的**：19.0 kg（真 9.85）、碰撞体长度只有真实 **50%** → 我这几轮在仿真里得到的
   一切"插入力/刚度"其实只反映工具自重，**不能外推**。
2. **夹爪在仿真是"运动学焊接"**：DetachableJoint，不是摩擦夹持 → "仿真夹住了"不能证明真机能夹。
3. **gz effort 不可信**（位置接口截断）→ 力矩只能靠观测器，而观测器是**准静态**假设，
   运动过程中（有加速度）会偏低/偏高，必须标注适用范围。
4. **k≈92.9 N/mm 只有 1 条记录、5 个点、0.4 mm 行程**支撑 → 只能说"量级对"，不能当定值。
5. **阈值表里的 0.35 / 8 N / 5 mm / θ_max 全部没有实测依据** → 仍是先验。
6. **SIL 用的 SpringPlant（clearance 1.5 mm、k=97）不是真机参数** → SIL 通过 ≠ 真机通过。
7. **延迟没测过**（有工具没数据）→ 阻尼 b=8/12/30 目前是占位数。

**结论**：在 P0（工件质量与外形）与 L1（辨识协议实跑）完成前，仿真只能当"流程验证台"，
不能用来定任何力阈值；真机又处于停机状态。所以要选**不依赖这两件事**的工作来做。

## 00:35 审计自我纠错 + P0 只改质量（不改碰撞体）

**纠错**：我上一版审计说"工件碰撞体是两个方块、长度只有真实 50%"——**错**。
读了 `model.sdf` 注释并实测外轮廓：`body` 盒 x∈[−0.207, +0.0188]、`rail` 盒 x∈[−0.4358, −0.4308]，
**外轮廓跨度 0.4546 m = 真实长度**，中间 **223.8 mm 是夹爪夹持槽**（有意建模；改成一整块会导致
抓取物理上不可能——2026-10-25 有事故记录：实心盒挡槽、臂顶到 effort 上限、RTF 0.09）。
高度 0.4502 = 底面抬高 14.8 mm 的桌面沉陷补偿，也在注释里写明。
→ **结论：碰撞体不改。** 审计文档已加"我犯的错"一节。

**P0 只做质量**：19.0 kg 是 2026-09 按 SolidWorks 体积 3084 cm³ × 6.16 g/cm³ 算的旧口径；
2026-12-05 已定案实测 **9.85 kg**（`docs/reference/post_upgrade_inputs.md`）。
已把 `shielding_module/model.sdf` 改为 **9.85 kg**，惯量按同一质量分布**等比 ×0.518421**
（ixx 0.399→0.207、iyy 0.789→0.409、izz 0.435→0.225），并在注释里写明依据与"只改数量不改分布"。

## 00:45 P0 收尾：改质量触发契约失败 → 契约按质量口径缩放（这才是正确修法）

改 9.85 kg 后 `test/contract_checks.py` 立刻失败：
`shielding_module ixx is 0.2070 but the recorded positive-tensor Lxx implies 0.3994`。
原因：契约拿 **19.0 kg 时的 SolidWorks 原始张量** 比对新值。

**修法（不是把契约放宽，而是把口径写清）**：
- `cs625_task_scene.yaml` 增 `mass_kg: 9.85` + **`mass_kg_at_tensor: 19.0`**（说明原始张量是 19 kg 导出的）；
- 契约按 `mass_kg / mass_kg_at_tensor` 缩放期望值再比对 → **原始导出值仍保留、符号约定仍被机器校验**，
  只是承认质量口径更新。以后若再改质量，只需改这两个数，契约自动跟上。
全量 **580 passed**，`contract_checks` PASS，`check_docs` PASS。

## 01:00 P1 夹爪/工具碰撞体：先量再改（两个真发现 + 一次测试自身的问题）

**发现 1（夹爪臂）**：支撑臂网格 **82.9 cm³**，包围盒 **287.9 cm³（填充 28.8%）**。
横截面实测：**中段只有 10 mm 厚、两端 34 mm** → 单个包围盒把中段放大了 3.4 倍。
新增 `scripts/fit_collision_boxes.py`：沿最长轴每 24.3 mm 切 6 层，取**中平面真实横截面**
生成盒。左/右各 6 盒，合计 **92.6 cm³（误差 12%）**，写进 `sim_robot_description.GRIPPER_BLOCK`。
（第一版按"整层顶点包络"拟合只得 259 cm³、几乎等于包围盒——已作为反例写进工具的 docstring。）

**发现 2（默认工具代理更严重）**：默认仿真用的是"闭合态工具盒" `0.060 × 0.140 × 0.214`，
但实测两条支撑臂外跨 **0.204 m** → 旧值**少 64 mm**，等于仿真里工具比真实**窄**，
会"钻过"真机钻不过的缝（把碰撞判成不碰撞，危险方向）。已改为 `0.060 × 0.204 × 0.214`，
tool0 专用深度仍用 2026-12-05 实测的 0.1915。
新增 2 项测试（代理宽度必须覆盖支撑臂外跨、深度覆盖臂长）。

**测试自身的问题**：两个旧测试把 `0.060 0.140 0.214` 写死在调用里，改默认值后
tool0 专用分支不再命中 → 假失败。已改为从 `injector.DEFAULT_PROXY_SIZE` 取值，
避免"改默认值就得改测试"的耦合。全量 **585 passed**。

## 01:10 P3 摩擦口径 + 把"运动学焊接"写成不可验证项（附影响分层）

**摩擦**：夹持副是 **PTFE 手指 vs 铝/钢导轨**，文献静摩擦 ≈0.1。旧值 **0.6**（橡胶对橡胶）
会让"夹得住吗"的结论完全失真。已改 **0.10**：夹爪接触面 12 处 + 工件导轨/本体 2 处，
新增常量 `GRIPPER_FRICTION="0.10"` 与 2 项防回退测试。

**不可验证项专节**（写进 `docs/reference/sim_fidelity_audit.md`）：`DetachableJoint` 把工件与腕部
**刚性绑定** → 零滑移、零微滑、永不滑脱。因此仿真**无法回答**：①夹得住吗（PTFE 摩擦余量）
②重复夹持的姿态散布（真机 0.2–0.5 mm / 0.2°，仿真恒 0）③夹持界面微滑 ④失效边界。
**影响分层**：控制律/状态机逻辑影响**小**；力的量级**小→中**；**横向偏差与姿态误差影响大**
（SIL 的"找正"被系统性简化，成功率偏乐观）；夹持/掉落类结论**完全无效**。
补救方案：把焊接换成 **6 维弹性连接**（k≈50–200 N/mm、阻尼 0.7 临界）+ 随机初值注入，
可模拟柔顺与散布，但仍**不能**模拟"滑脱"。

## 01:25 柔顺附着：机制打通，但吞吐不够（诚实记录）

新增 `scripts/sim_elastic_attach.py`：附着时注入一次性**散布**（默认 σ=0.3 mm / 0.15°），
之后让工件按**一阶滞后**（τ=15 ms）跟随工具位姿——目的是让 SIL 看到"夹持重复性 + 界面柔顺"，
而不是刚性焊接那种"永远同一个位姿"。

**实测（仿真里的真跑）**
| 项 | 结果 |
|---|---|
| `gz service set_pose` 单次调用 | ~600 ms → **实测 1.5 Hz** |
| 工件是否真的动了 | ✅ 从 `(-0.510, -0.810)` 移到 `(-0.447, -0.788)`（跟而未到，滞后可见）|
| ROS 侧 `/world/<w>/set_pose` 服务 | ❌ **未桥接**（`ros_gz_bridge` 只配了话题）|

**结论**：机制可用作"散布注入 + 演示"，但 **1.5 Hz 复现不了 15 ms 柔顺**；
要到 ≥50 Hz 必须把 set_pose 桥接成 ROS 服务（已登记 TODO）。
**且仍然不是摩擦夹持**：位置由我们写入，工件不会"夹不住而滑脱"。

**过程中修掉的两个自己的错**：①场景 yaml 根是 `cs625_task_scene: ros__parameters:`（我按 `task:` 取，KeyError）；
②工件位姿是 (x,y,z,r,p,y) **弧度**不是四元数（直接把 3 个数当四元数，scipy 报 shape 错）。
4 项单测（相对变换往返、σ=0 恒等、散布量级、滞后单调无超调）。

## 01:35 桥接走不通 → 改用"一次性散布"（已实测生效）

**桥接结论**：`ros_gz_bridge` 支持服务桥接（`service@ros_srv@ign_req@ign_rep`），但
**没有 `ros_gz_interfaces/srv/SetEntityPose` 的转换器**（库里搜不到），也没有 Python gz transport
（`gz.transport13` 不可用）→ **高频 set_pose 这条路暂时走不通**。

**改用 `--scatter-only`**：附着**之前**把工件位姿按 σ 挪一次（只需 1 次 set_pose，~600 ms 可接受）。
为什么有效：`DetachableJoint` 的刚性连接是**按附着瞬间的相对位姿**建立的，所以附着前挪动工件
= 改变"工具-工件"相对关系 = **每次抓取都有不同散布**，正是 SIL 需要的效应。

**实测**（仿真里真跑两次）：
| 次 | 设定 Δ | 实测工件 x 变化 |
|---|---|---|
| seed 3 | (+0.03, +0.38, −0.28) mm | 约 +0.003 mm（后被摩擦稳住）|
| seed 7 | (−0.08, +0.15, −0.07) mm | **+0.108 mm** ✅ 与设定同量级 |

**遗留**：`--scatter-only` 只给"散布"，**不给接触中的柔顺**（那需要 ≥50 Hz 跟随，当前被桥接卡住）；
要同时拿到"散布 + 滑脱"，正路是打开 **`CS625_SIM_GRIPPER=1`（物理摩擦夹爪）**，
代价是工具与法兰之间有 146 mm 未建模支架的视觉空隙。已登记 TODO。

## 01:45 追查"夹持 effort 300 N"的来源：**是仿真占位，不是真机数据**

所有者问到这个数从哪来。查证结果：

| 值 | 出处 | 性质 |
|---|---|---|
| 80 N/侧 | 早期 URDF | **假定**（`docs/reference/simulation.md:299`、`real_cell.md:154` 都写 UNKNOWN/未测）|
| 300 N/侧 | `sim_robot_description.py` 注释：按"工件 6.8 kg、μ=0.6 ⇒ 需 ≥155 N/侧"取余量 | **同样是仿真占位** |
| 真机夹持力 | —— | **从未测过**（资料原话："夹持力与闭合/张开速度 未测/UNKNOWN"）|

**重新算（输入已变）**：工件 **9.85 kg**、PTFE 对铝/钢 **μ≈0.1**
→ 所需法向力 `m·g/(2μ) = 9.85×9.81/(2×0.1) = **483 N/侧**`；1.5 倍余量 → **725 N/侧**。

**已改**：`GRIPPER_EFFORT = 725.0` 并加 `GRIPPER_EFFORT_IS_PLACEHOLDER = True`，注释写明
"目的是让物理夹爪模式在数值上成立，**不代表真机能力**"。`simulation.md` 与 TODO 同步，
新增 TODO：用 KWR75 做"夹住→沿导轨缓慢拉"试验测滑脱力。

## 01:55 纠正夹持机构模型：**form closure（撑满 + 重力靠座）**，不是纯摩擦

所有者指出我把机构搞错了，并质疑 725 N 离谱——**他对我错了**。

**我原来的错误推导**：把夹持当成"两条支撑臂压住导轨内侧面、全靠摩擦"，
于是用 `N_req = m·g/(2μ) = 9.85×9.81/(2×0.1) ≈ 483 N/侧`（×1.5 → 725 N）。

**实际机构（所有者口述）**：外撑把工件扶手**撑满、消除间隙**，工件**靠重力坐在支撑臂上**，
承力路径是**形状/位置闭合**——竖向载荷由支撑面**承压**，摩擦只提供抗滑/抗转余量。
所以 `m·g/(2μ)` **不适用**，725 N 作废。

**已改**：
- `GRIPPER_EFFORT` 回退 **300 N（明确标注占位）**，新增 `GRIPPER_LOAD_PATH = "form-closure"`；
- 审计文档、TODO 同步更正；TODO 的实测项改为两条更有意义的：
  ① **撑满行程**（撑到无间隙需要多少指令行程/实际间隙）② **向下加载的脱座/滑脱载荷**。

**这条对仿真意味着什么**：如果承力是 form closure，那么用"两个 prismatic 手指对夹"
本身也**不是**正确机构——仿真应当建模**支撑面（工件扶手坐在臂上）**，
而不是靠摩擦系数去"夹住"。这是比我先前设想更大的改动，需要按 CAD 的真实接触面重做。

## 02:00 夹持几何的 CAD 实测：确认"撑两侧 + 托下面，且以托为主"

**所有者口述**：两种都有——外撑撑住扶手**内侧斜面**，同时**托住扶手内部上表面**，**以托住为主**。
并反问"仿真动作里看不到吗"——确实看不到，原因查清：

| 仿真路径 | 为什么看不到 |
|---|---|
| 默认 `DetachableJoint`（运动学焊接）| **完全无接触几何**，工件与腕部刚性绑定 |
| 可选 `CS625_SIM_GRIPPER=1`（两指对夹）| 机构建错（对夹 ≠ 承托），**且 `gripper_controller` 加载就失败**（`Failed loading controller gripper_controller`）|

**CAD 法向面积统计（`gripper_arm_left.stl`）** —— 与口述一致：
| 面 | 面积 | 位置 |
|---|---|---|
| **向上 +z（托住）** | **33.2 cm²** | z −0.322 … −0.203 m（臂上端面）|
| 侧向 ±y（撑两侧）| **111.7 cm²** | 沿臂长 |
| 斜面（内侧斜面）| 29.6 cm² | — |
| 前后 ±x | 30.6 cm² | — |

**下一步（已登记 TODO）**：把承托面（+z 面）作为碰撞体建进去 + 修 `gripper_controller` 接口，
验收 = **抬升 50 mm 工件仍坐在臂上不滑落**，再向下加载测脱座力。

## 02:05 严重更正：我引用的是**师兄旧工具口径**（353 mm），早已被 12-05/12-14 取代

所有者指出我还在说"法兰→TCP 353 mm"。查证：**他说得对，这是 2026-10 的旧口径**。

| 项 | 我引用的旧值 | **当前权威值** | 出处 |
|---|---|---|---|
| 法兰→TCP | 353 mm（师兄工具）| **(−0.0305, 0, +0.0995) m ≈ 104.1 mm** | `config/handeye/tcp_to_camera.json`（2026-12-14 重标定）|
| 工具链 | 厂商 CAD 只到 207 mm，缺 146 mm 支架 | `flange → upper_adapter_link → ft_sensor → tool0 → 双指`，**全段有 CAD** | `cs625_active_perception.urdf.xacro`（2026-12-05 升级）|

**连带作废的结论**：
1. "缺 146 mm 支架、需要外移 203 mm" → **不成立**（`GRIPPER_MOUNT_Z=0.203` 的推导依据是旧口径）；
2. 我说的"打开物理夹爪模式的代价是 146 mm 视觉空隙" → **不成立**；
3. 但**支撑臂网格坐标仍是旧导出系**（z −0.203…−0.349），与新链路对不上 →
   `CS625_SIM_GRIPPER=1` 的几何**仍然是错的**，必须按当前 URDF 重新导出后再打开。

**已改**：`sim_robot_description.py` 的 GRIPPER_MOUNT_Z 段加"过期"警示并列出当前值；
`simulation.md` 的 353 mm 段落标注过期；TODO 新增"按当前工具链重做仿真夹爪几何"。
全量 591 passed。

## 02:10 修 ROS 日志报错：两个 ros2_control 系统 → 两个同名 controller_manager

**现象（所有者："ROS 日志还一直在报错"）**，`/tmp/sim_el.log` 里 4 条 ERROR/FATAL：
```
[FATAL] spawner_joint_state_broadcaster: Failed loading controller joint_state_broadcaster
[FATAL] spawner_gripper_controller:     Failed loading controller gripper_controller
[ERROR] spawner_joint_trajectory_controller: Failed to configure controller
[ERROR] controller_manager: Could not configure 'joint_trajectory_controller' … no controller with this name exists
```

**根因**：URDF 里有**两个 `<ros2_control>` 系统**——机械臂 `cs`（vendor `cs_macro.xacro` 生成）
+ `cs625_parallel_gripper`（我们的夹爪宏）。gz_ros2_control 为每个系统各起一个
**同名 `/controller_manager`**（实测 `ros2 node list` 里出现两个），spawner 连错对象 → 全部失败。

**修法（两处）**
1. `cs625_parallel_gripper.xacro`：新增 `gripper_actuated`（**默认 false**）。默认下双指用
   **fixed 关节**固定在 240 mm 闭合基准，**不再生成第二个 ros2_control 系统**
   （`is_sim` 的 fixed 分支条件同步改成 `grip_movable`，否则默认会连 joint 都没有）。
2. `sim_control.launch.py`：新增 `spawn_gripper_controller`（**默认 false**），不再 spawn 夹爪控制器。

**验证（重新启动仿真）**
| 项 | 结果 |
|---|---|
| ERROR/FATAL 条数 | **0**（修前 4） |
| `/controller_manager` 节点数 | **1**（修前 2） |
| 控制器状态 | `joint_state_broadcaster` **active**、`joint_trajectory_controller` **active** |
| `/ft_sensor/wrench` | **843.8 Hz**，正常 |

**同时清掉 2 个孤儿进程**（`rgbd_sensor_adapter` 跑了 3h12m / 2h40m，导致节点名重复），
`/cs625_sensor_adapter` 重复已消失。

**顺带修掉的隐患**（审计发现，我引入的）：`inject_gripper()` 里我加的 `print()` 会污染 stdout，
而 `prepare_gazebo_model.py` 用 `ElementTree.fromstring(stdout)` 解析 → 一旦 `CS625_SIM_GRIPPER=1`
就 XML ParseError。已改为**完全静默早退**。

## 02:20 三个并行审计（描述层/仿真层/配置文档层）结论

**描述层（`src/cs625_ap_description`）：0 处过期数值**，与 12-05/12-14 口径完全一致；
`353` 只出现在已标注"原…"的历史注释里。

**仿真层**：默认路径已走"xacro 真手指 + tool0 本体代理盒 + DetachableJoint"，`inject_gripper` 默认关闭。
⚠️ 两条实质问题：①**dartsim 丢 URDF 网格碰撞**，Gazebo 里双指**没有碰撞**，工具物理宽度只有
tool0 本体 205 mm < 真实闭合 240 mm（"该碰没碰"的危险方向）；②`CS625_SIM_GRIPPER=1` 会因 stdout 污染
让 URDF 生成失败（已修）。

**配置/文档层：发现并已修**
| 文件 | 旧值 | 改为 |
|---|---|---|
| `cs625_task_scene.yaml` payload | module 19.0 / total 23.64 / 94.6% | **9.85 / 14.49 / 58.0%** |
| `docs/agent_memory.md` §⑥ | 法兰→TCP 353、工具前端 207、差 146 | **104.1 / 229.5 / ≈125** |
| `docs/reference/pose_conventions.md:80` | 0.356 m ≈ 353 mm | **≈0.104 m（104.1 mm）** |
| `docs/reference/simulation.md:115` | 模块质量 19.0 kg | **9.85 kg** |
| `docs/reference/simulation.md:299` | `effort=725 N/侧`（摩擦反算）| **300 N/侧，标注占位/UNKNOWN** |

## 02:45 双指碰撞代理落地 + 夹持机理的定量证据（含一处口径冲突）

**改了什么**：`cs625_parallel_gripper.xacro` 里双指的 `<collision>` 由**网格**改为
`fit_collision_boxes.py` 生成的 **6 段盒**（每指 6 个，合计 384.4 cm³ vs 网格 229.1 cm³）。
原因：dartsim 丢弃 URDF 网格碰撞 → 物理里双指无碰撞，工具宽度只有 tool0 本体 205 mm，
真实闭合外跨 **240 mm**（差 35 mm，"该碰没碰"）。

**验证（重启仿真）**
| 项 | 结果 |
|---|---|
| ERROR/FATAL | **0** |
| 控制器 | jtb / jtc 都 **active** |
| `/ft_sensor/wrench` | **1010 Hz** |
| URDF→SDF 转换 | 每指 **6 个 box**、**0 个 mesh**（双指各 6，共 12）✅ |
| 静置接触 | 无多余接触（工件未被误碰）|

**夹持机理的 CAD 定量证据（新手指 `finger_left_20261205.stl`，总面积 649.8 cm²）**
| 面 | 面积 | 位置/含义 |
|---|---|---|
| **上 (+z) 面** | **132.8 cm²** | z +0.036…+0.128 m，**承托面（托住）** |
| 侧 (±y) 面 | **233.0 cm²** | 沿臂长，**楔紧面（撑住两侧）** |
| 前/后 (±x) 面 | 150.8 cm² | 侧向限位 |
| 下 (−z) 面 | 133.0 cm² | 背面 |

→ 与所有者口述一致：**托为主 + 撑定位**，摩擦只作抗滑/抗转余量。

**⚠️ 尚未对上的口径**：手指**闭合外跨 240 mm**，而 `shielding_module/model.sdf` 注释写
"导轨内侧面自由跨距 **233 mm**"。若槽宽真是 233 mm，240 mm 的闭合跨距**进不去**。
需要所有者确认：233 mm 是哪个方向/哪个截面量的？（还是手指入槽时并非 240 闭合）

## 03:00 所有者确认扶手口径 → 暴露一个必须定夺的建模问题

**确认**：233 mm 是**最窄处（含斜面）净跨**；扶手**最宽处约 240 mm**。

**矛盾点**：关节 `lower=0.0 / upper=0.03` ⇒ 跨距只能 **≥240 mm**。
- 如果实物入槽时跨距需要 **<233 mm**，那当前关节模型**表达不了**这个动作（下限就是 240），
  必须把"闭合跨距"放宽到 240 以下；
- 如果实物是"**240 贴最宽处进入，再由斜面自定心**"，那模型可用，只需把斜面接触建进去。

已写入 `sim_fidelity_audit.md`，**在所有者回答前不改代码**（避免又按错的假设重建）。
