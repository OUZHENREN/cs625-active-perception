# 待办（当前周）

> **维护规则**
> · 本文件是**唯一待办入口**，独立于工作日志：日志记"发生了什么"，这里记"要做什么"。
> · 每周 `python3 scripts/todo_week.py --rollover` 归档到 `docs/todos/`，本文件只留未完成项。
> · 标记：`- [ ]` 未完成 ｜ `- [x]` 本周完成 ｜ `- [!]` 阻塞（必须写清原因）
> · 已完成归拢：勾掉后运行 `python3 scripts/todo_week.py --tidy` 移至底部「九、本周已完成」。
> · 日期归属：跨零点连续工作一律归到**开始那一天**。
> · 需求即时登记：所有者提出任何需求，当场写进这里再动手。

**本周**：2026-12-14（周一）～ 2026-12-20（周日）

---

## ⚠️ 下一步就做

- [ ] **离线联调确认 Web 工业控制台与数字孪生监测器**（见 `docs/reference/real_transfer_and_speedup_guide.md`）：启动 `python3 -m cs625_hmi.server --source sim --port 7800` 与 `python3 sim_mujoco/digital_twin_monitor.py --port 8766` 确认界面、急停、示波器与幽灵臂预演符合操作习惯
- [ ] **上机第一步（零运动只读/标定）**：真机四门全绿后接入 `cs625_hmi --source ros2` 与 `digital_twin_monitor.py --ros2`，并运行已修复的 `scripts/ft_latency_probe.py --apply --out-csv runtime/ft_latency.csv` 与 `scripts/ft_contact_test.py --profile identify` 标定真机控制延迟与薄壁接触刚度 $k_c$
- [ ] **上机第二步（实测推导 `--plan-only` + 空载拖拽）**：验证实测 `slot_origin` 推导链在 3–5 位置的重复性（`<1 mm`），并按 `scripts/freedrive_guard.py --dry-run` → `--apply` 验收空载柔顺拖拽
- [ ] **上机第三步（阶梯提速 + 力控 P1/P2）**：在所有者在场确认下按 `0.20 → 0.35 → 0.50 → 0.70 rad/s` 阶梯验证自由空间转运提速，随后开展 P1/P2 实机力控与第 3 章 D1–D4 数据采集

---

## 一、真机主线（仿真调优完成后的上机验收清单）

- [ ] **真机指令延迟与接触刚度实测**：运行已修复的 `scripts/ft_latency_probe.py --apply --out-csv runtime/ft_latency.csv` 与 `scripts/ft_contact_test.py --profile identify`，标定真机控制延迟与薄壁接触刚度 $k_c$
- [ ] **真机落点偏差复核与实测 `slot_origin` 推导链 `--plan-only` 验收**：在 3–5 个位置验证 `pre_insert / insert / straighten` 实时推导落点（重复性 `<1 mm`）
- [ ] **新夹爪开合跨距与形锁承载复核**：记录指令宽度 ↔ 实测外跨（240→292 mm）与向下慢载脱座余量
- [ ] **效率模式阶梯提速上机验证**（每步需所有者在场确认）：按 MuJoCo 预验证结果阶梯放开 `0.20 → 0.35 → 0.50 → 0.70 rad/s` 并取消自由空间 25° 强切段，冲刺全流程 `<2 min`
- [ ] **空载柔顺拖拽上机试跑**：验证官方 `freedrive_guard.py` 封装与 C++ `KWR75` 实时导纳拖拽（含归零、死区、虚拟墙与死人开关）
- [ ] **可选扩展：采购百元级 60 fps USB 眼在手外相机并标定接入**：利用阶段三/四预留的 OpenCV 眼在手外标定口解除工件摆放小范围限制并开启实时动态避障

## 二、第 3 章真机数据采集（D1/D2/D3/D4）

- [ ] **D1 手眼留出台账**：现有 34 组（28 标定 + 6 留出，留出 0.50 mm）扩到 ≥15 标定 + 15–20 留出 → `runtime/ch3_handeye_holdout.csv`
- [ ] **D2 站位对照**：5 独立 TCP 站位（`-44/-29/-9/0/+18`）× 2 模式 × 3 重复 = 30 次 → `runtime/ch3_station_compare.csv`
- [ ] **D3 双会话 Gage R&R**：5 位置 × 2 会话 × 3 重复 = 30 次 → `runtime/ch3_rr.csv`，跑 `rr_analysis.py`
- [ ] **D4 简化外部遮挡（O2-mini）**：`0@20261120` × `{0%,30%,50%}` × 3 次 = 9 次 → `runtime/ch3_occlusion.csv`

## 三、力控真机实验（P1/P2）

- [ ] **P1 力控找可靠插入路径**（≥10 次，成功率 ≥80%，无保护停止）→ `docs/plans/2026-12_PLAN_FORCE_CONTROL_INSERTION.md`
- [ ] **P2 配对对照**：A 组位置控制（KWR75 仅记录）/ B 组分段位置型导纳闭环，各 ≥10 次交替执行，配套人工标注 5.3 节接触状态混淆矩阵
- [ ] **每次实验前必须重新静止归零（tare）**（40 min 零漂约 1.5 N，存盘值仅作起点）

## 五、论文与文献

- [ ] **论文口径纪律**：① 插槽只写同会话重复性不写绝对精度；② 关节力矩只写中位/P90/RMS；③ 样本 `n<10` 不写显著；④ 统一更新大论文质量为 `9.85 kg` 工件 / `5.897 kg` 下游 / `16.259 kg` 带件、行程 `ΔZ = 444.6 mm`
- [ ] 3.6 R&R 补齐 AIAG MSA 第 4 版与 ISO 9283 全文挂接

## 七、遗留与低优先级跟踪

- [ ] **`config/tasks/common.yaml` 卸料 `insert_tcp` / `entrance_q` 参考键同步**（待真机卸料复验后与 `straighten` / `insert_q` 统一）
- [ ] **与师兄换算链对比核查**：工件→抓取、插槽→插入/转正两条链留档复核
- [ ] **环境模型台面高度异常告警**：多视角建模型时与固定基线比对防异常跳变

## 八、已定稿（只读，避免重复讨论）

```text
· 题目：《面向遮挡光学元件精密装配的可达观测规划与视触柔顺控制研究》
· 总方案与规格：docs/plans/2026-12-20_PLAN_MASTER_REFACTOR_MUJOCO_CPP_HMI.md & 2026-12-20_SPEC_UNIFIED_MUJOCO_SIM_AND_REAL_TRANSFER.md
· TCP 与旋转枢轴：TCP = (-30.5, 0.0, 99.5) mm；独立旋转枢轴 = (-46.0, 0.0, 375.5) mm（相对 TCP (-15.5, 0.0, 276.0) mm）
· 质量与夹持：工件 9.85 kg / 下游 5.897 kg / 空载 6.409 kg / 带件 16.259 kg；外撑形锁（内跨 244 / 闭合 240 / 撑住 292 mm）
· 插入行程与位姿权威：路径 450 mm / ΔZ = 444.6 mm；预插入/插入/转正一律以当次实测 slot_origin 推导为准，静态仅兜底参考
· 手眼外参（2026-12-14）：彩色光学系 camera_color_optical_frame，T_tcp_cam=[125.74, 43.01, 18.44] mm，留出 0.50 mm
· KWR75 标定（2026-12-15）：单位 N/N·m，CoG=[3.5, 1.7, 68.5] mm（传感器系），量程 500/500/700 N、18 N·m
· 串口：KWR75 = COM7 (460800) / WSL usbipd /dev/ttyUSB0 (1 kHz)；夹爪 = COM9 (115200)
· 统一安全限位：config/tasks/common.yaml:safety_limits（执行硬限 ±110 / -135..+15 / -160..-45 / ±160°，规划建议 J4 ±120°）
· 手拖/中止恢复：python3 scripts/rehang_after_manual.py --apply --accept-drift
· 跨零点工作归开始那天
```

## 九、本周已完成

- [x] **阶段六收口：论文 5.5 节被动变阻尼 RL 消融与真机迁移提速手册（2026-12-20）**：`sim_mujoco/rl_variable_damping.py` 完成 24 核可解释 8 参数被动变阻尼策略训练与 N=30 留出配对对照（固定阻尼 `B_klat0` 29/30 = 96.7%，被动变阻尼 RL 27/30 = 90.0%、$\alpha_t \in [0.916, 1.396]$、峰值侧力/俯仰力矩小幅下降）；落地真机迁移与阶梯提速操作手册 `docs/reference/real_transfer_and_speedup_guide.md`
- [x] **阶段五收口：统一 Web 工业控制台（`cs625_hmi/` :7800）与 5 套旧 UI 归档（2026-12-20）**：Starlette+Uvicorn+WebSockets 20 Hz 遥测、浅色工业/深色 SCADA 双主题、4 档字号、60 fps Canvas 双示波器、带 9.85 kg 工件松爪 HTTP 403 / 未归零拖拽 HTTP 409 服务端硬互锁；8 份旧 UI 脚本与 6 份纯旧 UI 单测归档至 `docs/archive/2026-12-20-legacy-uis/`
- [x] **阶段四收口：C++17 实时核心与 25 kHz MuJoCo 实时数字孪生监测（2026-12-20）**：不新增 ROS 2 包（保持 12 包边界），在 `cs625_motion_adapter`/`cs625_sensor_adapter`/`cs625_target_perception` 落地 5 个 C++17+Eigen 3.4+OpenCV 4 实时节点（导纳 `p50=0.062 µs`、KWR75 10 万帧 1.75 ms、CAD-ICP 2.44 ms）与 `sim_mujoco/digital_twin_monitor.py`（无头 25,137 Hz、支持真机 `/joint_states` 镜像与运动前幽灵臂预演）
- [x] **阶段三收口：MuJoCo 双相机闭环 NBV、端到端 39.08 s 演示与 ROS 2 NBV 10 项修复（2026-12-20）**：眼在手外 60 fps USB 粗定位/动态避障 + 腕部真实遮挡/12° 炫光 6-DOF Fisher NBV（5 方案对照，2 视角 3.8–4.6 s 收敛至 3.12–3.27 mm / 0.14–0.15°，100% 通过 `real_strict`）；全流程端到端含动态障碍绕行耗时 39.08 s（`<120 s` 目标）；修复 ROS 2 NBV 栈 10 处缺陷
- [x] **阶段二收口：MuJoCo 4.1 形锁抓取、444.6 mm 绕枢轴导纳插装、提速预演与空载拖拽（2026-12-20）**：FK 对齐 ROS 0.104 mm / 0.009°；Gate-0 9.85 kg 形锁抬升滑移 0.003 mm / `-154.47 N`（含 $\mu=0.02$ 纯形锁与未撑开负对照）；全臂物理抓—运—插—放 32.56 s；24 核 N=30 配对基准 A1/A2 0/30 vs 解析导纳 B 26/30（86.7%）vs `B_klat0` 29/30（96.7%）；`0.10→0.70 rad/s` 五档全部通过 `real_strict`；空载拖拽与 `scripts/freedrive_guard.py` 通过验证
- [x] **阶段一深度重构与高危安全漏洞修复（2026-12-20）**：总方案与统一规格落盘；`AGENTS.md` 瘦身至 ≤15 KB 且安全红线置顶；清理 `.dsh*` 污染并归档 17 个孤儿脚本、3 份弃用配置与 2 份冲突交接；7 个论文工具迁至 `scripts/paper_tools/`；拆分 `common.yaml` 235 行旧示教键至 `legacy_teaching.yaml`；统一 6 处运动脚本读取 `common.yaml:safety_limits`；修复 `run_pick_and_place.py` 实测 `slot_origin` 优先与仿真容差、`execute_assembly_chunks.py` 六维力卫士连续帧与基线分母、`scene_attach_workpiece.py` 62.5 mm 错位、`ft_sensor_node.py` 单位参数与重力补偿、`ft_latency_probe.py` 崩溃、`force_control_admittance.py` 方向与退出码、`force_admittance_stream.py` 死循环与重力扣除；清理全部核心文档过期坐标与 `check_docs.py` 加固
- [x] **手眼重标定（2026-12-14）**：留出 0.50 mm / 0.043°，三解法互差 ≤0.54 mm，写入 `config/handeye/tcp_to_camera.json`
- [x] **KWR75 力传感器标定（2026-12-15）**：零点/质量/CoG/符号/温漂/大角度全部完成，写入 `config/real/ft_sensor_calibration.json`
- [x] **抓取/释放接负载切换（2026-12-15）**：`set_payload --profile workpiece|empty` 已接入主流程
- [x] **效率模式默认跳过环境模型重建 `model:*`（2026-12-19/20）**：`load_efficient.yaml` 与 `full_efficient.yaml` 均已补齐 `skip_environment_model: true`，保留桌面碰撞体发布
- [x] **建立问题台账与架构审计（2026-12-19）**：`docs/QUESTIONS.md`、`scripts/question_week.py` 与 32 批清理基础落地
