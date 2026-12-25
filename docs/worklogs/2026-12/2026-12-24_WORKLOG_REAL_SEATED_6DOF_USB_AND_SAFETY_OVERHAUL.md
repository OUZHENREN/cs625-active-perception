# 工作日志：真机首次完整入槽转正、`C_RL_v5`、全 6-DOF 感知与顶置 USB 联调安全大修

> 类型：WORKLOG｜日期：2026-12-24｜工作区：`/home/oy/projects/cs625-active-perception`（分支 `main`，基线 `c41493c`，全天联调改动暂未提交，留待全局审查收口后统一提交）｜硬件：上午 11:16–12:56 完成真机首次 `B` / `C_RL` / `-36°` 刁钻位姿三次完整 `SEATED (0°)` 闭环；下午完成安全提速、`C_RL_v5` 12,600 回合训练与全 6-DOF 感知重构；晚间 18:28–22:24 完成顶置 60 fps USB 相机接入、内外参标定、防掉件三层互锁与 50 ms 毫秒急停实测，22:24 后全栈安全收工（共归档 15 次真机实验至 `~/cs625_experiment_archive/20261224_*`）。

## 11:16 阶段 1：全 6 轴阻尼匹配与真机首次完整 `SEATED (0°)` 闭环（B vs C_RL 配对 + `-36°` 刁钻位姿）

- **上午试插与全 6 轴阻尼逐轴收敛（11:16–12:06）**：
  - `20261224_111634`（`B`，`0.10 rad/s`，357 s）：0–425 mm 零阻力滑行至 `429.0 mm`，在 `428.4 mm` 处因 `B_ry=60 / B_x=2000` 与真机 `~0.22 s` 伺服滞后耦合引发 `1.28 Hz` `Fx↔cx / My↔ry` 振荡停机（`|M_raw|=18.62 > 17.5 N·m`），同时暴露出 2 平面早停引入的 `~2 mm` 精测偏置（`RMSE=3.38 mm`）；
  - 逐次调大过阻尼并补齐退槽 3 轴回正：`114948`（`B_x=3200, B_ry=160`）推进至 `446.8 mm BOTTOM_CONTACT`；`115454` 在 `444.2 mm` 暴露 `Mz↔Rz` 1.5 Hz 拍击，升级 `B_rz=900 / B_rx=350`；`120338` 首次进入 `STRAIGHTEN`，但 `B_z=726.9` 叠加 `[-8, +18] mm/s` 卸力在硬铝槽底引发 Z 向弹跳（`Fz=-50.73 N`）；将 `B_z` 升至 `3500.0` 并收紧 `STRAIGHTEN` 竖向速度至 `[-2, +5] mm/s` 后彻底消除回弹。
- **三次真机完整 `SEATED` 里程碑实测（12:07–12:38）**：
  - **首次真机完整落座 `B`**（`compliant_insert_B_20261224_120719.json`）：`FREE → ENTRY_GUIDE → WEDGE_SLIDE → BOTTOM_CONTACT (446.0 mm) → STRAIGHTEN → SEATED`，全程 `70.0 s`（转正 `10.5 s`），终态倾角 `-0.71°`，峰值 `|Fz|=28.66 N`、`|Fy|=8.6 N`、`RMS(|F|)=5.45 N`、`|M_raw|=12.59 N·m`（转正段 `11.41 N·m`）；
  - **同工位真机配对 `C_RL_v4`**（`compliant_insert_C_RL_20261224_121355.json`）：一次跑通 `SEATED (-1.03°)`，全指标大幅压低——峰值 `|Fz|=12.92 N`（相对 `B` **`-55.1%`**）、`|Fy|=4.2 N`（**`-51.2%`**，转正段 `2.5 N` **`-70.9%`**）、`RMS(|F|)=4.01 N`（**`-26.4%`**）、峰值 `|M_raw|=12.44 N·m`（转正段 `10.65 N·m`），与 `B` 终态 TCP 重复性仅差 `0.22 mm`，耗时 `94.9 s`；
  - **刁钻位姿端到端全流程**（`20261224_122857` + `compliant_insert_C_RL_20261224_123800.json`）：工件大离位 `+130 mm` / 偏航 **`-36.0°`**，经主动 Fisher NBV + 3 组 4 平面精测（重复性 `0.68 mm / 0.149°`）→ 抓取 → C++17 四段圆角连续直达 `pre_insert` → 提速版 `C_RL` 一次落座 **`SEATED (-0.54°)`**，耗时 `81.9 s`，`peak_fz=18.63 N`、`peak_mraw=12.495 N·m`，Z 向终态误差 `0.0 mm`（期间修复了 `scene_attach_workpiece.py --detach` 遗留浮空碰撞体、`load_efficient.yaml` 观测段 `velocity_scale` 停留在 `0.05` 以及旧 `unload` 斜向放件拖桌和把手腔内触发 `init` 勾倒工件的问题）。

## 12:46 阶段 2：事故 #1（非阻塞松爪挂件）与安全/提速/`C_RL_v5`/三栏 HMI 改造

- **安全事故 #1（12:46–12:56，`unload` 放件撤离挂件，无物理损伤）**：
  - `d8_release` 误用非阻塞 `node.gripper("grip", 0.0); time.sleep(0.8)`（物理闭合需 `5.2 s`）且未在松爪后切回空载负载档，`d9a_withdraw` 上提时夹爪仍未闭合到位，直接钩住 9.85 kg 工件；同时查出旧配置 `place_pre_grasp Z=0.2163 m` 与 `place_grasp=0.2175 m` 几乎同高。
- **系统整改与 `C_RL_v5` 24 核训练（13:00–15:55）**：
  - 实现 `safe_release_workpiece_verified()` 四重闭环松爪互锁（强制 `--allow-release` → 闭合到位位置回读 `≤ 2.0 mm` → KWR75 空载确认 `< 90 N` → 切回 `empty` 负载档）；
  - 升级 Windows 夹爪桥 `hitbot_cmd.ps1` / `hitbot_bridge.ps1`（闭合 `45 mm/s` / 撑紧 `25 mm/s`）；C++17 轨迹提速至空载 `0.30 rad/s` / 带件 `0.20 rad/s`；修复 `calibrate_insert_from_force_trace.py` 漏叠加 `nom_spline(d)` 的公式错误并拟合 3 条低阻真机轨样条；
  - 重构 Web HMI 为 3 标签页（`01 运行总控 / 02 力控与夹爪 / 03 视觉与孪生`），加入 1 分钟全局可选波形时间窗与色盲友好线型；
  - 24 核 3 种子 × 35 代 × 24 种群（**12,600 回合**，`5,994 s`）训练 `C_RL_v5`（`18→16→6`，406 参数，`sha256=7fa67b131def`，归档至 `docs/evidence/thesis_mujoco_benchmarks_20261224/`）：
    - 极限压力集 `stress_rim_roll_20261224.json`（`±8 mm Y + ±2.5° Roll + 220 ms` 滞后）：`C_RL_v5` 达到 **`27/30 (90.0%)`**，明显高于 `B_upgraded` `20/30 (66.7%)` 与 `C_RL_v4` `17/30 (56.7%)`，端面残余滚转角 `0.195°`（vs `0.644° / 0.840°`），`M_raw` 均值 `13.89 N·m`；`real_hardware_lag_n30` `30/30`（`Fz 19.25` vs `25.91 N`，`Mx 3.59` vs `5.00 N·m`，`M_raw max 17.03`）；
    - **复盘暴露出的 `C_RL_v5` 缺陷（尚未在真机实测）**：① `wide_calib_error_n30` 由 `v4` 的 `30/30` 回退至 `29/30`；② 策略过度压低 `beta_v` 换力控，标准/OOD/宽标定套件耗时拉长 `+80%`（`37.54 s` vs `B 20.88 s`，`v4` 为 `28.46 s`），标准套件综合回报反低于 `B`（`60.27` vs `76.99`）；③ `rim_collision_and_roll_n30` 出现 `3` 次 `Mz` 符号翻转（`v4` 与 `B` 均为 `0`）；④ 晚间又改动了 `force_control_core.py` 触底与进给逻辑，且实机阻尼仍为 `B_xyz=(3200, 3200, 3500)`，与训练基线 `(820, 1250, 726.9)` 存在偏差。

## 16:01 阶段 3：`160124` 偏角误杀复盘与全 6-DOF 快速感知重构

- **`20261224_160124` 失败根因（耗时 `163.7 s`）**：
  - 远距 `workpiece_coarse` 仅见 2 个面且未约束姿态，误配准为横躺 `90°` 假分支；随后 `measure:workpiece_fine` 第 1 组其实已精准认出工件（`cov=0.974, handle=0.880`），却被 `measure_object.py:503` 的弱粗测硬否决闸 `prior_rejected=True` 连续误杀 3 轮（浪费 `93.9 s`）；同时 `nbv:workpiece` 仍走三层冷启动子进程耗掉 `31.2 s`。
- **全 6-DOF 感知与纯槽体 STL 重构（16:05–18:10）**：
  - 新增 `scripts/perception_6dof.py` 与 C++17 OpenMP 批量多候选接口 `cs625_icp_eval_batch`（`fast_cad_icp_capi.cpp`），以 24 八面体 3D PCA 旋转 + 支撑面多姿态候选替代脆弱的三平面 RANSAC，取消 `prior_rejected` 弱先验一票否决，加入 CAD 轮廓投影与 Canny 边残差复核图，并将 `nbv:workpiece` / `measure_object.py` 改为进程内热调用；
  - 新增 `scripts/build_slot_body_mesh.py` 生成纯主体模板 `slot_body_only.stl`（剔除底板、压块与 10 颗螺栓共 50 个实体 / 33,970 面）；
  - 在 `scripts/safety_limits.py` 新增 KWR75D 静态重力弯矩预检（红线 `14.5 N·m` / 额定 `18 N·m`），定量证明 9.85 kg 真件做 90° 水平悬臂会产生 `36–39 N·m`（超额定 `200%–215%`），严禁真件直接侧插。

## 18:28 阶段 4：顶置 60 fps USB 相机接入、内外参标定与连续安全事件处置

- **顶置 USB 相机（`LRCP 1080P-60fps`, `0c45:6370`）硬件贯通与标定（18:28–20:06）**：
  - 通过 `usbipd`（`BUSID 3-1`）挂入 WSL2 `/dev/video0`，实测 `1280×720 MJPG` 经 10 m 有源延长线可达 `59.4 fps`；
  - 新增 `scripts/calibrate_overhead_intrinsics_live.py` 完成 22 帧全三桌覆盖内参标定（`RMS = 0.1391 px`，`fx/fy = 627.11/625.07`，写入 `config/real/overhead_usb_intrinsics.json`）；
  - 完成腕部 PS800-E1（`0.045 px`）+ 顶置 USB（`0.160 px`）双摄棋盘格外参交接标定（相机位于 `base_link [0.976, 0.111, 2.173] m`，光轴倾角 `16.48°`，五点反投全部命中实体，写入 `config/real/overhead_usb_homography.yaml`）。
- **晚间 5 起真机安全事故/险情与底层大修（20:10–22:24）**：
  1. **事故 #2（20:11，`J5 = +141.36°` 近自碰撞）**：空桌背景未锁导致顶置把插槽台误检为工件，`nbv:workpiece` 将 `J5` 折至 `+141.36°` 逼近 `J4` 壳体；收紧全局 `J5` 至 `±120°` 并为 C++17 下发前补上全航点限位与碰撞检查（但误将组名写为 `"arm"` 而非 `"cs625_arm"`）；
  2. **事故 #3（20:18，`20261224_201824` `pre_grasp` 急停）**：`measured_box_pose()` 误读 `per_group[0]` 中被剔除的浮空野值（`+55.6 mm`）而非融合位姿 `pose_base_template`，已修复；
  3. **事故 #4（20:25–20:34，`20261224_202516` / `203325` 提前转正卡滞）**：`COM7` 瞬断导致力传感器退出（安全阻断），重拉后 `insert` 在 `443.2 mm` 未触底即触发 `STRAIGHTEN`（`-5.97°`）撞出 `Mx=19.06 N·m` `JAM_ABORT`；同时暴露 `persistent_planner_executor` 意外退出后静默退回慢速分相执行、`resume_task.sh` 丢失 `--max-joint-speed 0.30`；
  4. **事故 #5（20:48–20:53，`20261224_204849` / `205304` 9.85 kg 空中掉件 + 急停回摆）**：`run_unload()` 主体忽略 `--phases`（仅检查 `--skip`），跳回 `d2_init_before_slot` 在空中对携带 9.85 kg 工件的夹爪执行闭合归零导致工件坠落；系统既未从 KWR75 `159→63.7 N` 突降检出掉件，且按停止后因 HMI 未调 `/cs625/executor/cancel`、脚本内置 3 次自动重试及硬取消伺服回弹导致机械臂来回摇晃；另暴露 `apply_real_cell_scene.py` 加载 60k 面 STL 超时被 `start_real_stack.sh` 仅报警告放过。
     - **21:00–21:49 安全大修并实测验收**：落地三层带载防闭合硬互锁与 125 Hz C++17 `DROP_DETECTED` 掉件监控；删掉 `run_unload` 自动重试并修复 `--phases` 过滤；上线 `50 ms` 抢占式零速锁定急停 + Web HMI 顶部超大红色 `■ 紧急中止 (Esc)`（21:31 真机点动实测毫秒级零回摆刹停且不触发保护停）；生成 4,800 面减面碰撞网格 `slot_fixture_collision_fast.stl`（`234 KB`）并将碰撞场景加载升级为开工硬门槛；为 `overhead_usb_observer_node` 新增 4 缓冲独立采集线程（实跑 `59.4 FPS`）、3D 木桌体包络 ROI 并锁定存盘纯空桌背景 `config/real/overhead_empty_bg.png`；收紧槽底转正门（`bottom_depth_min=438 mm`、`Fz ≥ 15.5 N` 连续 6 帧、`observe_settle_sec=1.8 s` 消除 PS800-E1 运动拖影）。
  5. **事故 #6（22:11，`20261224_221149` `pre_grasp` 侧扫险蹭工件）**：在 `220755` 首次跑通顶置 USB → 光轴滚转 NBV → 腕部精测（`31.8 s`，`Cov=98.8%, RMSE=3.60 mm, Edge=2.32 px`）及 `221149` 插槽精测（`Cov=93.8%, RMSE=2.59 mm, Edge=3.1 px`）后，`can_fuse_grasp` 将高位过渡点设为 `pre + 70 mm`（`Z=0.448 m`），MoveIt 规划场景又缺失实测木桌工件静态碰撞体，且直接以 `0.30 rad/s` 斜扫工件侧上方，被 125 Hz 力矩护卫（`sum|effort|=26.09 > 25.0 N·m`）50 ms 抢占拦住；临时改高至 `pre + 250 mm` 与三级减速（`0.20→0.06→0.035 rad/s`），但静态工件碰撞体与段间无停顿减速尚未落地。
  6. **22:23 收官测试（`20261224_222335`）暴露剩余缺陷**：顶置检出 `[357.1, 926.2, 127.8] mm, yaw=-25.9°`，但 `nbv:workpiece` 被刚性 `|J5| ≤ 120°` 拦住退回旧站位表 `station_moved (code=6)`，`run_pick_and_place.py:4754` 将 `code=6` 吞成 `ok=True` 原地盲拍失败；同时发现 Web HMI 顶栏/左栏仿真真机切换冲突、MuJoCo 仿真腕部/顶置双视口退化为全局 3D、`world_sim.yaml` `sim_skip_observe: true` 屏蔽仿真视觉闭环、以及 `stop_all_drivers.sh` 非管理员调 `pnputil /disable-device` 静默失效（顶置 USB 仍在 Windows 通电）。

## 00:35 阶段 5（跨夜归属 2026-12-24）：底层安全闭环、C++17 全链路加速、`C_RL_v5.1`、HMI 精简与论文 V3 定稿

- **底层规则与课题/职业规划双轨定稿（00:35–01:30）**：
  - 将「现场执行与离线重构隔离原则 + 主动提醒机制」写入全局 `~/.gemini/config/plugins/user-rules/rules/AGENTS.md`（`4.86 KB`）与仓库 `AGENTS.md` §2-8（`12.0 KB`）；
  - 新建精简短命名计划文档 `docs/plans/2026-12-25_PLAN_THESIS_V3.md`（修正纯视觉对照实验口径：补入先导力控反向标定轨迹对照，贴合 `1.20` 前后三天回家节点）与 `docs/plans/2026-12-25_PLAN_CAREER_ROADMAP.md`，均已镜像至 Obsidian `01_研究规划`。
- **M6 顶置 USB 免 UAC 断电与并行开工（实测闭环）**：
  - 新增 `scripts/install_overhead_usb_power_tasks.ps1`（经所有者管理员运行，注册 Windows SYSTEM 计划任务 `CS625_OverheadCam_Off/On`），升级 `scripts/overhead_usb_power.sh`（支持 GBK/GB18030 解码与 `pnputil` 回读核验，实测 `off -> DISABLED`、`on -> OK`，收工保持 `DISABLED`）；升级 `scripts/start_real_stack.sh` 并行拉起 PS800-E1 并在开工前校验安全文件脏工作树。
- **M0 双引擎自碰撞封口与物理防掉件硬锁**：
  - 移除 `src/cs625_bringup/config/cs625_active_perception.srdf` 中 `tool0↔wrist_1/2`、`upper_adapter_link↔wrist_1`、`ft_sensor↔wrist_1` 4 条危险豁免并重编 `cs625_bringup`；
  - 在 MuJoCo（`sim_mujoco/geometry_extract.py` + `ik_trajectory.py`）与 C++17 执行器（`admittance_math.hpp` 20 点 Eigen FK，`<3 µs`）统一落实 `≥ 20.0 mm` 工具—臂体最小实体自间隙（对抗测试验证 `J5=+141.36°` 被拦、`standby_dual_table` 自间隙 `94.7 mm`）；
  - C++17 `persistent_planner_executor.cpp` 补齐 `EFFORT_DEAD`、`FIRST_POINT_FAR`、60 s `/tmp/teaching_estop_marker.json` 急停冷却、单条多段弧长减速与原子 `runtime/last_commanded_pose.json`；
  - 新建单一权威模块 `scripts/pipeline/safety_guards.py`（物理防掉件夹爪锁、四方负载启动自动对账、60 s 急停冷却、安全文件脏工作树检测），统一接入 `run_pick_and_place.py`、`gripper_delayed_close.py`、`run_task.py` 与 `cs625_hmi/server.py`。
- **M1 分层安全区间、7 ms C++17 NBV 与 `common.yaml` 注释还原**：
  - 还原被误删注释的 `config/tasks/common.yaml`，新增 `loaded` / `unloaded_observe` 分层关节区间、`min_self_clearance_mm: 20.0`、双桌常驻位 `standby_dual_table`（`[40, -65, -145, 10, 92, 85]°`，不遮顶置视野）与 `approach_motion`；
  - 在 `src/cs625_target_perception/` 新增 24 核 OpenMP 库 `libnbv_fast_capi.so`（`fast_nbv_solver.hpp` / `fast_nbv_capi.cpp`），工件全局 NBV 约 `7 ms`、动态 `slot_fine` 约 `4 ms`，删除 `fisher_active -> station_plan (code=6)` 静默跳过盲拍漏洞。
- **M2 两锚点 60 s 轨迹连续化与 `scripts/pipeline/` 模块拆分**：
  - 抽离 `scripts/pipeline/{perception_nbv,grasp_and_transit,insertion_and_unload}.py`：修复顶置 6-DOF 旋转对 `flat_xy/side_xz` 倒置的坐标 bug；以 `/joint_states` 零速判稳替代盲等；抓前动态注入 `real_cell_workpiece_static` 静态碰撞体并改为高位 `Z ≥ 0.625 m` 单条三段连续减速 `[0.28, 0.10, 0.045] rad/s`；取件后改为 `80 mm` 离桌 + 两锚点最短样条直飞 `pre_insert`；槽系入口精修 `-3.0 mm / -10.5°`（保持 `straighten` 零位不变）；退槽纯直线 `≥ 150 mm` 后直返 `standby_dual_table`；修复 `run_pick_and_place.py:1981` `"arm"->"cs625_arm"`。
- **M3 C++17 125 Hz 力控节点、冲击区滞后收敛与 `C_RL_v5.1`（5,184 回合）**：
  - 排查并修复全自由空间过宽滞后导致的 `414 mm` 滚轮座台阶冲击问题：在 Python 仿真/真机与 C++17 `realtime_admittance_node.cpp` 同步落地「槽口 `<95 mm` 与深段 `≥390 mm` 冲击区紧滞后 `2.6/2.8 mm` + 中段无接触巡航前馈滞后 `4.8 mm` + `410 mm` 滚轮座前置减速 + `2.0–5.0 N` 平滑力速曲线」；C++17 `test_admittance_cpp` 通过（`FK_err=0.00875 mm`, `p50=0.119 µs`, `p99=0.142 µs`）；
  - 22 核 3 种子 × 18 代 × 24 种群 × 4 批（5,184 回合）训练 `C_RL_v5.1`（归档至 `docs/evidence/thesis_mujoco_benchmarks_20261224/`，`npz sha256=5b8c371d0188e817`, `json sha256=eab63bd81e63388a`）：
    - 5 套 $N=30$ 留出配对 CRN 合计 **`149/150 (99.3%)`**（`standard 30/30 21.03 s` 较 `v5` 提速 **44.0%**、`harsh_ood 30/30 21.52 s`、`wide_calib 30/30 23.43 s` 修复 `v5` 的 `29/30` 回退、`real_lag 30/30 37.34 s` 提速 **20.9 s** 且前四套 120 局 `0` 次 $M_z$ 翻号、`rim+roll` 创纪录 **`29/30 (96.7%)`**, `roll=0.032°`）；极限压力集同物理下 `21/30 (70.0%)` 优于 `B` `18/30 (60.0%)`；
    - SIL `C_RL_v5.1` 耗时由 `61.6 s (beta=0.58)` 压回 **`41.6 s (beta=0.97)`**；MuJoCo 完整装入+取出端到端演示 `passed=true`（`load 63.24 s + unload 36.95 s = 100.19 s`, `insert_peak_fz=17.76 N`）；C++17 `PassiveMlpPolicy::load_json_file()` 与 Python 推理误差 `< 1e-10`。
- **M4 C++17 全 6-DOF 感知与顶置 USB 升级**：
  - `fast_cad_icp_capi.cpp` 新增 `<5 ms` C++17 RANSAC 去桌面 + 3D PCA；`overhead_usb_observer_node.cpp` 升级为二进制倒角 STL 外轮廓投影、`/perception/slot_origin` 实时订阅、`/joint_states` 走廊 FK 臂体自遮蔽、CLAHE 自适应曝光与直出 `CompressedImage` JPEG 流；`test_fast_cad_icp_cpp`（`8.14 ms`）与 `test_kwr75_protocol_cpp`（10 万帧 `2.87 ms`）全部通过。
- **M5 Web HMI 极简重构与仿真视觉闭环同构（浏览器实测通过）**：
  - `world_sim.yaml` 置 `sim_skip_observe: false`；修复 `sim_runtime.py` 切回仿真未重置 `_rendered_version` 导致的双相机视口退化；`ros_bridge.py` 升至 4 线程 `MultiThreadedExecutor` + `stop()` 线程 `join` 消除退出段错误；前端合并为单一顶栏环境切换与唯一顶栏红急停键，接入脏工作树横幅；浏览器实测 `:7801` 全部 3 个标签页与 `sim -> ros2 -> sim` 往返三视口互异且 0 控制台报错。
- **M7 仓库卫生、文档收口与全量回归验收**：
  - 归档 8 个零依赖历史脚本至 `docs/archive/2026-12-25-legacy-scripts/`（附 `MANIFEST.md`），删除残影图 `config/real/overhead_empty_bg.jpg` 与 `/tmp` 残留，修复 `experiment_recorder.py` / `run_task.py` 写实退出码；
  - 同步更新 `docs/agent_memory.md`（275 行）、`docs/reference/safety_zones_and_gates.md`、`scripts/README.md`、`docs/evidence/thesis_mujoco_benchmarks_20261224/README.md` 与真机经验手册 `#103–#108`；保持 `src/` 精确 `12` 个 ROS 2 包；全量回归 **`645 passed, 0 failed, 1 skipped`**、`check_docs.py` 与 `contract_checks.py` 全过。

## 遗留问题与下阶段上机验证清单

1. **短对话真机首测闭环**：另开真机独立短对话，确认 `git status` 洁净与顶置 USB 唤醒后，按 `--plan-only` 预演验证 `standby_dual_table` → 顶置 60 fps 粗定位 → 7 ms C++17 NBV → 静态工件防侧扫单条三段减速 `pre_grasp` → 两锚点直飞 → `C_RL_v5.1` 真机入槽落座与 `withdraw -> standby_dual_table` 全流程；
2. **数据实测补齐**：在真机记录 `C_RL_v5.1` 相对 `B` 与 `C_RL_v4` 的实机耗时、力矩峰值与 60 s 节拍实测，并补录纯视觉先导轨迹对照实验与第 3 章 `D1–D4` 台账。
