# 待办（当前周）

> **维护规则**
> · 本文件是**唯一待办入口**，独立于工作日志：日志记"发生了什么"，这里记"要做什么"。
> · 每周 `python3 scripts/todo_week.py --rollover` 归档到 `docs/todos/`，本文件只留未完成项。
> · 标记：`- [ ]` 未完成 ｜ `- [x]` 本周完成 ｜ `- [!]` 阻塞（必须写清原因）
> · 已完成归拢：勾掉 `- [x]` 后统一移至底部「九、本周已完成」（可运行 `python3 scripts/todo_week.py --tidy` 自动归拢），上方只留未完成与阻塞项。
> · 日期归属：跨零点连续工作一律归到**开始那一天**。
> · 需求即时登记：所有者提出任何需求，当场写进这里再动手。

**本周**：2026-12-01（周一）～ 2026-12-06（周日）

---

## ⚠️ 下一步就做（2026-12 第 2 周：周中到货前先力控 SIL + 仿真，到货后装机标定）

- [ ] **1. 下周周中硬件到货前（离线/仿真，不依赖真机）**：搭建轻量级模拟 `/ft_sensor/wrench` 软件在环（SIL）测试发布器（支持零漂/噪声/接触阶跃/卡阻超阈注入），编写并离线跑通 **6 姿重力补偿标定 + 接触状态机 + `K_z=0` 分段位置型导纳控制器 + 超阈退让** 全链逻辑（验收：SIL 仿真闭环单测与录波验证通过；不做 Gazebo 物理 RL 与 NBV 仿真）
- [ ] **2. 下周周中硬件到货前（台架）**：跑 KWR75 台架自检 `ft_sensor_node.py --self-test` 与 `ft_sensor_record.py --duration 60 --plot` 记录 60 s 零漂与噪声基线
- [ ] **3. 下周周中夹爪与双法兰到货后：装机 + 新夹爪开合标定**（**所有者 2026-12-05 新增要求**）：实测新夹爪指令开度 `position_mm` 与左右指尖物理外跨距（`mm`）对照标定表（确认闭合基准 `240.0 mm`、接触 `244.0 mm`、满开预压与重复性），回填 `common.yaml` / `run_pick_and_place.py` / `world_sim.yaml`
- [ ] **4. 装机标定闭环**：同步示教器激活 TCP 为 `(-30.5, 0.0, 99.5) mm` → 实测复核 `T_flange_ft` 与 6 姿重力补偿 → 重做真实 RVS 手眼标定并用 `sync_real_handeye.py` / `camera_extrinsics.py` 刷新今日 CAD 预平移值 → 实机复核 `insert/straighten` J2 余量（仿真已确认 `+7.9° / +4.4°`）
- [ ] **5. 重标定完成后采 D1 + D2/D3/D4**：D1 手眼留出验证（≥15 标定 + 15–20 留出）→ D2 站位对照（30 次）→ D3 双会话 Gage R&R（30 次）→ D4 外部遮挡（9 次）
- [ ] **6. 进入第 5 章 P1/P2 力控真机实验**：P1 力控找可靠插入路径（≥10 次，成功率 ≥80%）→ P2 A/B 配对对照（各 ≥10 次）

---

## 一、12 月硬件主线（拆 → 设计 → 装机 → 标定）

      若残差恒定→可作为固定补偿写入；若随姿态变化→需核对 URDF 链长/关节零位。
      **2 mm 级间隙插入前必须解决**。


- [ ] 拆除夹爪与相机（所有者 2026-12-02 起）
- [ ] **新夹爪开合标定（所有者 2026-12-05 新增，到货装机时执行）**：标定新夹爪驱动指令 `position_mm` 与实际指尖外跨距 `mm` 的对应曲线（闭合基准 / 244 mm 接触 / 满开预压 / 重复性），更新 `common.yaml`、`run_pick_and_place.py` 与 `world_sim.yaml`（验收：标定表误差 ≤0.3 mm 且单测通过）
- [ ] **装机后闭环（下周周中到货后）**：硬件装机（实测 `T_flange_ft` 与 6 姿重力补偿）→ 同步示教器 TCP `(-30.5, 0.0, 99.5)` → **手眼重标定**（用实测 RVS 刷新 CAD 预平移后的 `tcp_to_camera.json` / `camera_extrinsics_sim.yaml`）→ 实机 IK 复核新 TCP 位姿与 `straighten` J2 余量 → 采 D1
- [ ] 重算并实测确认 KWR75 量程与夹持防滑（2026-12-05 新口径：下游工具 `5.90 kg` + 工件 **`9.85 kg`** → 轴向力约 `154.5 N` vs `700 N` 额定；静态弯矩约 `4.06 N·m`、10° 斜插约 `7.3 N·m` vs `18 N·m` 额定；到货后实测 PTFE 手指夹持 `9.85 kg` 防滑摩擦余量）
- [ ] 力控代码软件在环（SIL）搭建（下周周中硬件到货前）：模拟 `/ft_sensor/wrench` 发布器 + 6 姿重力补偿 + 接触状态机 + `K_z=0` 分段位置型导纳 + 超阈退让离线联调
- [ ] 力控真机三项：① 示教器看力控菜单 ② 读 `tcp_fts_sensor` 看响应 ③ `ft_latency_probe.py` 测 goal 延迟
- [ ] 台架熟悉（不装机）：`ft_sensor_node.py --self-test` → `ft_sensor_record.py --duration 60 --plot`

- [ ] **按 `docs/plans/2026-12_PLAN_POST_RETROFIT_VALIDATION.md` 推进收尾**：
      阶段1 误差项（物理测重心 / 相机装回 / T_flange_ft 复核 / 关键位姿复核 / 包络更新）
      → 阶段2 传感器标定（通信 / tare / 噪声 / 轴向符号 / 温漂 / 力矩参考点）
      → 阶段3 手眼重标定 → 阶段4 抓取复验 → 阶段5 插入力控 P1/P2
- [ ] **抓取/释放时切换负载**：抓后用 `python3 scripts/set_payload.py --profile workpiece`，
      释放后用 `--profile empty`（脚本已就绪，待接入抓取流程）

- [ ] **落点偏差验证与位姿常数修正（关键）**：手眼重标定完成后，用塞尺/慢速接近在 3–5 个位置
      验证 insert/straighten/pre_insert 的实际落点；若存在恒定偏差，把差值直接写进位姿常量并复验。
      验收：同一位置重复 3 次，落点散布 <1 mm，且无需人工 nudge。
- [ ] **⑦c 夹爪电机操作页面**（`scripts/gripper_page.py`，127.0.0.1:7811）：状态/初始化/全开/全闭/到位 0–80 mm/夹持；验收=页面能读到 init/state/position 且四个动作都成功一次（与 KWR75 串口互不干扰）

## 二、第 3 章数据采集（D1/D2/D3/D4）

- [ ] **D2 站位对照**：5 独立 TCP 站位（`-44/-29/-9/0/+18`）× 2 模式 × 3 重复 = 30 次 → `runtime/ch3_station_compare.csv`
- [ ] **D3 双会话 Gage R&R**：5 位置 × 2 独立会话 × 3 重复 = 30 次 → `runtime/ch3_rr.csv`，跑 `rr_analysis.py`
- [ ] **D4 简化外部遮挡（O2-mini）**：`0@20261120` × `{0%, 30%, 50%}` × 3 次 = 9 次 → `runtime/ch3_occlusion.csv`
- [ ] **D1 手眼标定与留出验证**（重标定后）：≥15 标定 + 15–20 留出位姿 → `runtime/ch3_handeye_holdout.csv`

- [ ] **确认 KWR75 串口在哪一侧**（明天第一件事）：插上 USB-RS485 后，Windows 侧
      `[System.IO.Ports.SerialPort]::GetPortNames()` 与 WSL 侧 `ls /dev/ttyUSB*` 各看一次；
      若只有 COMx → 需 `usbipd attach --wsl --busid <X-Y>`（管理员）；
      注意 SenserLinker 会独占串口，跑脚本前必须关闭。

## 三、六维力与力控（装机后的 P1/P2 实验）

- [ ] **P1 力控找可靠插入路径**（≥10 次，成功率 ≥80%，无保护停止）→ 见 `docs/plans/2026-12_PLAN_FORCE_CONTROL_INSERTION.md`
- [ ] **P2 配对对照**：A 组位置控制（KWR75 仅记录）/ B 组力控闭环，各 ≥10 次，交替执行
- [ ] 用 `scripts/paper_figures/trial_record.py --new/--summarize` 记录与汇总
- [ ] 力控参数：分段位置型导纳，轴向刚度低（$K_z=0$）、横向刚度高（2026-11-26 定稿口径）

## 四、数据通道

- [ ] ① 夹爪位置/电流（Windows 串口桥，20 Hz）——接触的间接证据

## 五、论文与文献

- [ ] **论文口径（必须遵守）**：
      ① 插槽只能写**同会话重复性**，不能写“绝对定位精度”（面内弱约束 + 无外部绝对真值，手册 68/88）；
      ② 师兄历史关节力矩只写中位/P90/RMS，不能写“冲击峰值”（9.6 Hz 采样 + 0.744 N·m 量化步长 + 非接触力）；
      ③ 分组样本 n<10 时不得使用“显著”；
      ④ 真实手眼外参 `config/handeye/tcp_to_camera.json` 等效旋转角为 **90.74°（绕 −Z）**，并非 180° 倒装，经典 Tsai–Lenz 完全良态；论文 3.1 直接对比经典 Tsai–Lenz、四元数两步法与 Daniilidis 对偶四元数，并联合报告方程残差 `e_R/e_T` 与留出 `R_ae`
- [ ] 3.6 R&R 补文献：已精读 arXiv:2501.18037 并勘误 `9ZH947GV`；仅余 AIAG MSA 第 4 版与 ISO 9283 商业标准全文待手动补挂
- [ ] T3：正文引用到的 T2 文献按需升精读
- [ ] 10-30 版总方案不覆盖不改写（Obsidian 原件保持），V2 只做纲要对照
- [ ] 暂缓（所有者 2026-11-14）：O1 自遮挡、O2 外部遮挡扩展实验（若答辩要求“遮挡”强实证，需在 3.5/3.4 至少补一组挡板遮挡小样本或仿真定量对比）
- [ ] I2 局部视角真机对照（约 4 h，与 D2 合并推进）

## 六、遗留缺口与待决策

- [ ] 相机面板修复后**重启面板复核出图**
- [ ] 方案④（未在三个里）：导向倒角/弹性顺应件/被动柔顺腕——机械改动，需与导师确认是否在课题范围
- [ ] 仿真训练 sim2real（策略③）：等力传感器到位后再评估，非本月主线
- [ ] `config/tasks/common.yaml` 卸料键 `insert_tcp`/`entrance_q` 仍为 11-29 旧值（与 12-01 新 `straighten`/`insert_q` 差 7.87 mm / 0.49°），待装机重定案时统一同步

## 八、已定稿（只读，避免重复讨论）

```text
· 题目：《面向遮挡光学元件精密装配的可达观测规划与视触柔顺控制研究》
· 六维力 KWR75D 量程够用（静态弯矩 2.9 N·m vs 额定 18；轴向 114 N vs Fz 700）
· 插槽精观测位 = 示教 S0 [1.084404, 0.04897, 0.614883]（离插槽 0.252 m）；粗观测位不变
· 插槽测量：同会话重复性可用（0.07 mm / 0.018°）；12-01 目视定案 x=1.1706 印证测量链，绝对精度无外部真值
· 手腕限位：绝对 ±150° / 单次相对 45° / 执行层 25° / J4 建议 ±120°
· 接近类运动一律慢速：`--max-joint-speed 0.02`（`--time-scale` 不叠加）
· 中止或手拖后恢复：`python3 scripts/rehang_after_manual.py --apply --accept-drift`
· 示教模式已冻结（那侧用 RVS），只开发效率模式
· 跨零点工作归开始那天
```

## 九、本周已完成

- [x] **KWR75 力传感器标定（2026-12-15）**：零点偏置 F0=[0.05,−70.51,1.29] N、M0=[−2.79,0.02,0.11] N·m；
      工具质量 6.353 kg（配置 6.409）；CoG 法兰系 [3.5,1.7,113.5] mm（与配置差 6.0 mm）；
      单位确认为 **N/N·m**（非手册的 kg）；符号在 0–70° 验证通过（力矩残差 ≤0.074 N·m）。
      配置：`config/real/ft_sensor_calibration.json`；页面：任务 ⑦b（7810）


- [x] **易拆装位/末端工具安装位一键回位（2026-12-13）**：新增 `goto_tool_change_pose.py` 关节模式（TCP 坐标随工具链变化、关节角才是物理真值）；记录 `tool_change_pose.json` / `tool_install_pose.json`；新增 VS Code 任务 ⑯⑰，实测到位偏差 0.00°
- [x] **安全区间扩充（2026-12-13）**：新增 `tool_install` 分区（z 下界 0.085 = 约 3 mm 间隙，几何推导）；`tool_change` 下界 0.15→0.11
- [x] **末端负载定值与切换（2026-12-13）**：空载 6.409 kg / cog (6.9,−0.2,108.9) mm；带件 16.259 kg / (−25.1,−0.1,270.4) mm；`scripts/set_payload.py` 双向实测切换；控制器由 23.58 kg 纠正后试动 effort 15.9→14.01
- [x] **"6 mm 误差"定性（2026-12-13）**：控制器 FK 用圆整 DH 偏 ~6 mm；URDF 与物理差 <1 mm（塞尺 6 vs 5.3）；执行走 `FollowJointTrajectory`（关节角），该偏差不进入运动
- [x] **相机/夹爪连通性与初始化（2026-12-13）**：相机 1280×960 出图；夹爪 COM9 连通并初始化成功
- [x] **收尾路线文档（2026-12-13）**：`docs/plans/2026-12_PLAN_POST_RETROFIT_VALIDATION.md`（5 阶段 + 关键路径）
- [x] **J4 探针验证**：精确走 2.00°、其余五轴漂移 0.000°，effort 仅 7.35
- [x] **插入位/转正位目视定案**：insert [1.1706, −0.0450, 0.0285] 斜 10.00°；straighten [1.16492, −0.04413, 0.02850] 平放（退让 ΔX=−5.68 mm / ΔY=+0.87 mm）
- [x] **位姿落盘 + 旧值归档**：config 更新，S03 设为 active，S01/S02 标 superseded
- [x] **力矩看门狗（含审计修复）**：`--max-effort` 与 `--max-effort-rise` 取较严者、清空发包前缓存、取消后等待回执、独立退出码 20，移除 `goto_slot_insert` 白名单
- [x] **四项门补 `robot_task_running`（含审计修复）**：补齐 `rclpy.init()/shutdown()` 与 `TRANSIENT_LOCAL` QoS，避免静默误报 True
- [x] **纯视觉数据整理（含审计重洗）**：47 段原始记录（`C_Robot_Data` 经 MD5 确认为装动作副本）→ E 盘 `00_⭐⭐_202612_纯视觉部分数据整理`
- [x] **纯视觉基线图（含审计重出）**：9 面板 (a)–(i) 300 dpi，15 段有效完整任务（插入 10 / 拔出 5；排除零力矩虚拟机与静止段），ddof=1，色标 ±500 N·m
- [x] **第 3 章分析工具（含审计修复）**：`rr_analysis.py`（补齐 b=1 减 MS_err / AIAG 池化 / 95% CI / 均衡校验）、`station_compare.py`、`collect_ch3.py`
- [x] **手眼解法对比（含审计纠偏）**：`handeye_compare.py`（经典 Tsai–Lenz + 四元数两步法 + Daniilidis 正交二次方程），更正"180° 倒装"误判为真实 90.74°
- [x] **12 月计划两份**：力控插入 P1/P2、第 3 章数据采集协议（已对齐时间线与口径）
- [x] **交接清单**：`post_upgrade_inputs.md`（已校正 URDF link/3D TCP/弯矩 2.9 N·m/影响文件清单）
- [x] **文档全仓命名规范化、冗余归档与每日巡检脚本（所有者 2026-12-05 要求）**：2 份 8 月创库日志规范归位至 `docs/worklogs/2026-08/`，3 份 `docs/reference/` 活跃参考规范为全小写下划线并更新反向链接，5 份过期/错位文件归档至 `docs/archive/2026-12-05-*`；`scripts/check_docs.py` 新增全仓文档命名/目录规范检查（接入 pre-commit），并补充每日巡检脚本 `scripts/daily_doc_audit.sh` 与回归单测（验收：`pre_commit_check.sh` 全绿 + `daily_doc_audit.sh` 退出码 0）
- [x] **法兰设计与新夹爪/双法兰采购完成（2026-12-05）**：六维力传感器 + 转接法兰净长定案 **68.0 mm**（已剔除 J6 重合 `6.5 mm`）、转接顶板到转轴固定 **307.5 mm**、工件旋转枢轴 `(-46.0, 0.0, 375.5) mm`、新 TCP `(-30.5, 0.0, 99.5) mm`；**新夹爪与上下两块转接法兰已于 2026-12-05 完成购买，预计下周周中到货**
- [x] **URDF 接入与活体 MoveIt/仿真复检完成（2026-12-05）**：`夹持机构_20261205`（6 份 STL 均米制有效）+ 新 TCP + `240.0 mm` 闭合基准接入 `cs625_ap_description` 与 SRDF；MoveIt 活体自碰撞 `valid=True`、14/14 关键位姿 IK 全过（`insert` J2=−122.1°/+7.9°、`straighten` J2=−125.6°/+4.4°）；仿真 MoveIt 控制器名对齐 `joint_trajectory_controller`
- [x] **历史文件/模型留档 + 新模型与 TCP 全量同步至示教模式与效率模式（所有者 2026-12-05 要求）**：4 份旧 STL 原位保留不删除，升级前配置/URDF/SRDF/示教数学快照留档于 `docs/archive/2026-12-05-pre-kwr75-upgrade/`；5 份过期 11 月专题计划归档至 `docs/plans/archive/2026-11_superseded_plans/`；新 URDF、新 TCP、旋转枢轴共轭旋转、工具包络/附着/手眼 CAD 预平移与仿真夹爪行程已同步至示教模式、效率模式及全部 launch 默认值
- [x] 第 3 章分析脚本 + 采集桥 + 离线基线全部就绪（2026-12-01）：`rr_analysis.py`、`station_compare.py`、`collect_ch3.py`（含 `--log-d2/--log-d3`）、`handeye_compare.py`、`local_view_optimizer.py --workpiece-pose-json`、`verify_handeye_board.py --export-csv` 与 [ch3_offline_baselines.md](reference/ch3_offline_baselines.md)（E4 站位表 / 真 CAD 全站优化 / 49 次 O1 自遮挡汇总）
- [x] **示教器 TCP 改为新口径**（2026-12-13 18:16 所有者完成）：差异 247.9 → 6.3 mm，定义已对上；
      重启后仍需再跑一次 `check_tcp_definition.py` 确认持久化。
- [x] **6.3 mm 残差已定案（2026-12-13）**：塞尺估读 ≈6 mm vs 推算 5.3 mm（差约 0.7 mm，估读级别）
      → **我们的 URDF/模型是对的，偏的是控制器 FK 读数**；不要改 URDF 去迁就控制器。
      详见 `docs/reference/flange_interface.md` §8.5。
- [x] **传感器离线工具链已就绪（2026-12-14）**：`ft_sensor_node.py --self-test` 通过（28 字节帧、
      kg→N 换算 ×9.80665、重同步）；`test_ft_sensor_protocol.py` + `test_force_resync_guard.py` 共 10 项通过
- [x] **⑦b 六维力检测页面**（`scripts/ft_page.py`，127.0.0.1:7810）：实时 6 分量（N 为主+kg）、帧率/坏帧、偏移归零、自重基线、CSV；验收=上电后能读到 1 kHz 级稳定数值、归零后静置漂移 <0.1 N（待实测）
