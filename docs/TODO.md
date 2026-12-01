# 待办（当前周）

> **维护规则**
> · 本文件是**唯一待办入口**，独立于工作日志：日志记"发生了什么"，这里记"要做什么"。
> · 每周 `python3 scripts/todo_week.py --rollover` 归档到 `docs/todos/`，本文件只留未完成项。
> · 标记：`- [ ]` 未完成 ｜ `- [x]` 本周完成 ｜ `- [!]` 阻塞（必须写清原因）
> · 日期归属：跨零点连续工作一律归到**开始那一天**。
> · 需求即时登记：所有者提出任何需求，当场写进这里再动手。

**本周**：2026-12-01（周一）～ 2026-12-06（周日）

---

## ⚠️ 下一步就做（2026-12 第 1 周，按此顺序）

- [ ] **1. 明天上午：采 D2 站位对照**（5 独立 TCP 站位 `-44/-29/-9/0/+18` × 2 模式 × 3 重复 = **30 次**，约 1.5–2 h）
      已就绪采集桥：`local_view_optimizer.py --workpiece-pose-json` + `collect_ch3.py --log-d2`；输出 `runtime/ch3_station_compare.csv`
- [ ] **2. 明天中午：采 D3 双会话 Gage R&R**（**5 位置 × 2 独立会话 × 3 重复 = 30 次**，约 1.5–2 h，同时出重复性与再现性）
      用 `collect_ch3.py --log-d3` 自动入表 → `runtime/ch3_rr.csv`；跑 `scripts/rr_analysis.py` 出 `%GRR` / `PTR` / `NDC` 与 95% CI
- [ ] **3. 顺手采 D4 简化外部遮挡 O2-mini**（`0@20261120` × `{0,30,50}%` × 3 = **9 次**，约 20 min，与 49 次 O1 自遮挡汇总共同坐实题目“遮挡”）
- [ ] **4. 采完拍一张相机安装位照**（拆除后装回要比对是否被碰动，确认相机相对法兰还是夹爪侧）
- [ ] **5. 拆除夹爪 + 相机** → 进入法兰设计与手眼重标定阶段
- [ ] **6. 装机后按 `docs/reference/post_upgrade_inputs.md` 提供 6 项阻塞输入**
      （新 TCP 3D 偏置与示教器同步 / KWR75 安装方向、绕 Z 角与厚度 / 新手眼 / 新 URDF / 末端质量质心 / 相机安装侧与状态）
- [ ] **7. 重标定完成后采 D1 手眼标定与留出验证**（≥15 标定 + 15–20 留出，`verify_handeye_board.py --record/--export-csv` → `handeye_compare.py --method all`）

---

## 一、12 月硬件主线（拆 → 设计 → 装机 → 标定）

- [ ] 拆除夹爪与相机（所有者 2026-12-02 起）
- [ ] **法兰设计**：核心约束是新增厚度会改变 `flange → my_end_effector_link`（现 `xyz = (-46, 0, 353) mm, rpy = (0,0,0)`）及实体前伸 `207 mm`；KWR75 厚度 + 转接法兰厚度需精确，并复核插入位肩关节余量（现 −123° 距 −130° 硬限仅 7°）
- [ ] 装机：传感器 → 厂商 URDF (`eli_cs_robot_description`) 与本仓库 URDF 加 FT frame → 同步示教器与 ROS TCP → **手眼重标定** → 采 D1
- [ ] 拿到新 TCP 后确认示教器 TCP 是否同步更新：若同步更新，base 系任务位姿不变但需复核 IK 与安全余量；若沿用旧 TCP 才沿工具 Z 平移并打印差值复核
- [ ] 重算 KWR75 量程复核（此前静态弯矩 **2.9 N·m** vs 18 N·m 额定，见手册第 71 条；末端质量与偏心变化后需更新）
- [ ] 力控真机三项：① 示教器看力控菜单 ② 读 `tcp_fts_sensor` 看响应 ③ `ft_latency_probe.py` 测 goal 延迟
- [ ] 台架熟悉（不装机）：`ft_sensor_node.py --self-test` → `ft_sensor_record.py --duration 10 --plot`

## 二、第 3 章数据采集（D1/D2/D3/D4）

- [ ] **D2 站位对照**：5 独立 TCP 站位（`-44/-29/-9/0/+18`）× 2 模式 × 3 重复 = 30 次 → `runtime/ch3_station_compare.csv`
- [ ] **D3 双会话 Gage R&R**：5 位置 × 2 独立会话 × 3 重复 = 30 次 → `runtime/ch3_rr.csv`，跑 `rr_analysis.py`
- [ ] **D4 简化外部遮挡（O2-mini）**：`0@20261120` × `{0%, 30%, 50%}` × 3 次 = 9 次 → `runtime/ch3_occlusion.csv`
- [ ] **D1 手眼标定与留出验证**（重标定后）：≥15 标定 + 15–20 留出位姿 → `runtime/ch3_handeye_holdout.csv`
- [x] 第 3 章分析脚本 + 采集桥 + 离线基线全部就绪（2026-12-01）：`rr_analysis.py`、`station_compare.py`、`collect_ch3.py`（含 `--log-d2/--log-d3`）、`handeye_compare.py`、`local_view_optimizer.py --workpiece-pose-json`、`verify_handeye_board.py --export-csv` 与 [ch3_offline_baselines.md](reference/ch3_offline_baselines.md)（E4 站位表 / 真 CAD 全站优化 / 49 次 O1 自遮挡汇总）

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
