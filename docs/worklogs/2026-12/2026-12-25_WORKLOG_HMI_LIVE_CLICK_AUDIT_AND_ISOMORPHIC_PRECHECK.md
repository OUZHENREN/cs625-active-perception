# 工作日志：Web 控制台仿真/真机分流大修、真机同构 3D 预演与全量安全重构提交收口

> 类型：WORKLOG｜日期：2026-12-25（含跨夜至 2026-12-26 01:21 收口）｜工作区：`/home/oy/projects/cs625-active-perception`（分支 `main`，终点提交 `e1258dc`）｜硬件：早午（11:10–14:38）与晚间整改/深夜（19:00–01:21）为全离线重构、仿真、C++17 实拍数据集验收与浏览器真点测试（零真机运动，顶置 USB 保持 `DISABLED`）；18:02–18:12 有 1 轮短暂真机实测并留存 4 组归档（`180255 / 180525 / 181018 / 181223`）。

## 11:10 阶段 1：Web 控制台按钮实测暴露缺陷与 6 项底层隐患排查

- **现象定位**：早间实测 Web 控制台（`:7800`）在 `MuJoCo 仿真` 模式下点击【运行装入 3D 预演】，前端误将 `sim + plan-only` 发往 `/api/mission/dry_run` → `run_task.py --world sim --plan-only`，等待未启动的 MoveIt `/compute_ik` 20 秒后 `exit=1` 失败，且底部绿字反馈卡死不刷新；左侧 `.phase-row` 4 列 CSS 网格塞入 5 个元素导致分组标签（`感知`/`抓取`）竖向折成两行，速度下拉框被截断，同时旧 `runtime/phase_log_load.json` 残影在刚开机就标绿。
- **扩大深查新增发现 3 处真机隐患与真机 `--plan-only` 脱节**：
  1. `grasp_and_transit.py` 构造的静态工件障碍字典未接入 `_try_cpp_smooth_execute()`，且格式与 C++17 `extract_aabb_obstacles()` 期望的 6 元组数组不匹配；
  2. 降级执行器 `scripts/execute_assembly_chunks.py` 未接入 `unloaded_observe` 分层限位，在 C++17 执行器离线时会拦掉 `J5 ∈ (120°, 135°]` 的合法 NBV 视角；
  3. `run_pick_and_place.py` 原本在 `grasp` 结束（`grip` 撑紧 52 mm 之前）就提前调用 `switch_payload("workpiece")`；
  4. 真机 `--plan-only` 预演仍走旧分相分支（缺 `nbv:workpiece` 规划、缺高位静态工件盒预抓取、缺两锚点直飞与退返 `standby_dual_table`），且回放未按分层限位与 `≥ 20 mm` 自间隙校验。
- **底层规则固化**：将「前端/控制台改后必须在真实浏览器逐个实际点击核心主操作按钮并亲眼复核截图」写入全局 `~/.gemini/config/plugins/user-rules/rules/AGENTS.md` 与仓库 `AGENTS.md` §5。

## 11:20 阶段 2：全量修复、浏览器逐按钮实点验收与本地规范提交

- **真机与 C++17 同构修复**：
  - `persistent_planner_executor.cpp` 新增 `static_obstacles_until_seg` 弧长分段包络校验；`grasp_and_transit.py` 对齐 6 元组 AABB 格式并接入 `plan_only=True`；`insertion_and_unload.py` 与 `run_pick_and_place.py` 将 `nbv:workpiece`、高位单条预抓取、两锚点直飞与 `withdraw -> standby_dual_table` 全部做成执行/预演同构，并将 `PAYLOAD_SWITCH_PHASES` 改为 `{"grip": "workpiece", "release": "empty"}`；`execute_assembly_chunks.py` 接入 `_resolve_limit_profile()` 分层区间；
  - 重编 `cs625_motion_adapter`，`test_admittance_cpp` 通过（`FK_err=0.00875 mm`，`p50=0.119 µs / p99=0.142 µs`）。
- **Web 控制台分流与排版修复**：
  - 彻底区分 `MuJoCo 仿真`（隐藏 ROS/MoveIt 专属控件，主按钮【运行 MuJoCo 装入/取出/全流程仿真】直连内置 MuJoCo 闭环物理引擎，停止不触发假急停锁死）与 `真机 ROS 2`（MoveIt `<100 ms` 在线预检离线快拒 HTTP 503，不空等 20 s；忽略启动前旧 `phase_log`，子进程结束自动刷新红/绿反馈栏）；
  - `.phase-row` 改 5 列网格（单行高度 `29 px` 零折行），更新 `task_catalog.py` 融合后 60–76 s 节拍预估，并将 Tab 03 轮廓复核标签挪至底部避免遮挡图像顶栏；`sim_runtime.py` 3D 预演回放接入分层限位与实时 `compute_tool_arm_min_clearance_mm()` 自间隙检测。
- **真实浏览器逐按钮点击验收（`:7801` 实测并亲眼复核截图）**：
  - 仿真模式实点【运行 MuJoCo 装入仿真】：`3.5 s` 内 `TCP Z` 由 `0.466 m → 0.764 m`，`NBV 视角 1/3 定位误差 0.62 mm`，三视口同步运动无报错；
  - 切至真机模式：17 项阶段单行 `29 px` 无折行、无旧绿字残影、下拉无截断；实点【运行装入 3D 预演】在 **`521 ms`** 内弹出红字快拒提示（`真机 MoveIt 服务未在线...`）；切回仿真模式反馈自动清零且三视口互异，控制台 `0` JS 报错。
- **全量回归与规范收口**：跑通 `check_docs.py`、`contract_checks.py` 与全量 pytest（`646 passed, 0 failed, 1 skipped`），镜像工作日志至 Obsidian，并在本地 `main` 规范提交单一干净 commit（未 push），真机脏工作树提醒归零。

## 12:15 阶段 3：真机/仿真全对齐、四层防擦槽、长期停机位与 4K 控制台重构（`f129f77`）

- **单源限速与防傻重拍**：`execute_assembly_chunks.py` 改由 `safety_limits.load_speed_limits()` 读取 `0.20 / 0.30 rad/s` 单源限速；`run_pick_and_place.py` `MEASURE_ATTEMPTS` 收口为 `1`（内层 `measure_object.py` 已有 `3×2` / `2×2` 早停，消除外层 `3×3` 重复拍摄）。
- **带件四层防擦槽 + 逆向回桌**：`grasp_and_transit.py` 在 `lift → pre_insert` 强制增加 `120 mm` 离桌、`+80 mm` 槽顶门廊（后在阶段 4 优化为 `+50 mm / blend_r=0.03 / 0.12 rad/s`）与 C++17 插槽体 AABB 静障；补齐真机带件中断后的安全逆向放回桌面链路（`d299fff`）与 `long_term` / `suspended` / `standby` 三档停机位（`scripts/goto_park_pose.py`）。
- **扰动力矩物理重写与 4K 控制台优化**：`sim_runtime.py` `Σ|Δτ|` 改为仅统计非惯性外接触扰动（`transit` 峰值 `< 12 N·m`，消除 200+ N·m 虚高）；4K 控制台将六维力指标与夹爪置顶、明细表默认折叠、视觉页按 65%/35% 突出顶置 USB 视口，并补齐中断续跑/重跑/清屏与全按钮真点验收。

## 13:05 阶段 4：16.48° 顶置实机同构、50 mm 入槽门廊与真机 4 窗口并行预规划（`73f2599`）

- **顶置 USB 1:1 实机对齐**：将 MuJoCo `overhead_usb` 相机参数与 `config/real/overhead_usb_homography.yaml` 实测 `16.48°` 倾角和 `16:9`（`960×540`）画面完全同步，消除仿真俯视与真机视角偏差。
- **真机 4 窗口并行 MoveIt 预规划**：新增 `scripts/pipeline/moveit_prefetch.py`（独立线程 + 独立只读 ROS 2 节点，Fail-Closed 起动漂移 `≤ 0.015 rad` 与签名校验），在 `measure:workpiece_fine`、`observe:slot_fine`、`grip`、`release` 四个真实静止期并行预规划下阶段轨迹，预计节省真机规划等待 `16–25 s` 冲刺 60 s 周期。

## 13:40 阶段 5：三张真实桌台重建模、非对称 J1 `[-110°, +150°]` 与 54 组边界位姿满贯（`a80228f`）

- **三桌单一源几何重建**：在 `config/cell_tables.yaml` 按真机 `16.48°` 标定实测重建全部三张桌台平面尺寸并严格保留实测顶面高度（`workpiece_table` `2.42×1.10 m, top_z=-0.10472 m`；`slot_table` `1.23×0.84 m, top_z=-0.03981 m`；`robot_base_table` `0.70×0.81 m, top_z=0.00000 m`），经 `scripts/build_sim_world.py` 重生成 SDF / scene YAML，并将 `apply_real_cell_scene.py` 底座桌顶面微调改为叠加式 `+5 mm`。
- **非对称 J1 放宽与常驻位重选优**：全栈同步 `shoulder_pan_joint [-110°, +150°]` 与 `workspace_bounds.workpiece`（`x: [-0.35, 1.35], y: [-0.02, 1.35]`）覆盖木桌右侧 3/4 全区，同步更新 C++17 `admittance_math.hpp` 与 `overhead_usb_observer_node.cpp` 并重编；重选优 `standby_dual_table = [35, -55, -115, -70, 115, 75]°`（覆盖 3/4 真实木桌 `80.4%`，16.48° 顶置零遮挡 `+60.4 px`，自间隙 `83.3 mm`，KWR75 `2.34 N·m`）。
- **54 组真机+边界位姿批测**：新增左桌 `J1 > 110°` IK 种子（实测 `dx=-900 mm` 闭环 `66.41 s`），扩充非示教实拍 18 组 + 3/4 桌边界 36 组共 **54/54（100%）** 通过，并在 4K 浏览器完成真点复核。

## 14:08 阶段 6：最终全栈对抗复查与 8 项隐藏缺陷清零

- **复查实测暴露并现场修复的 8 项真实问题**：
  1. **MuJoCo `scope="full"` 取出段卡滞**：`_run_unload_stage` 原 `d1_staging` 在 `Z=0.558 m` 无 `+10 mm` 工具 X 退让且带 `−8°` 倾角，导致从 `load` 撤爪直转 `unload` 时 `tool0_motor_guard_col` 顶住直立工件顶面（`Z=0.451 m`）卡在 `Z=0.58 m`；改为 `grasp_backoff + 300 mm` 竖直无倾角高位口（保护座净空 `31.6 mm`）垂直下降（`≥12.2 mm`）后横切进槽（`3.96 mm`），并在取出返程同步接入动态障碍高度自抬升，修复后 `load / unload / full` 三模式全部通过。
  2. **真机预规划窗口 C/D 弹性挠曲误判未命中**：`run_pick_and_place.py` 原把微米级 `here_z` / `here` 哈希进窗口 C/D 目标签名，夹紧/松开 9.85 kg 工件时 `1–3 mm` 弹性回弹会导致必然 `MISS_TARGET_CHANGED`；移除微米级起点哈希（保留 `max_joint_drift_rad=0.015 rad` 硬校验），同时在 `moveit_prefetch.py` 对齐 `MAX_IK_BRANCH_JUMP=2.6` 并接入分层关节限位校验。
  3. **`config/tasks/full_efficient.yaml` 速度落后**：仍停留在旧版 `velocity_scale=0.05 / transit=0.12`，同步对齐 `load_efficient.yaml` + `unload_efficient.yaml`（`0.35 / 0.045 / 0.20`）。
  4. **C++17 NBV 求解器陈旧种子**：更新 `fast_nbv_solver.hpp` 首位种子至新 `standby_dual_table` 并新增左桌 `J1>110°` 种子，重编 `cs625_target_perception` 并通过 `test_fast_cad_icp_cpp` 与 `test_admittance_cpp`。
  5. **HMI 初始遥测姿态滞后**：同步 `cs625_hmi/sim_runtime.py` 初始关节角与 TCP 坐标至 `[35, -55, -115, -70, 115, 75]°`。
  6. **权威文档与日志同步**：对齐 `docs/agent_memory.md`、`docs/reference/safety_zones_and_gates.md` 并追加收口日志镜像 Obsidian。

## 14:35 阶段 7：木桌垫块长期停机位重算与严格两段退槽/放回桌面底层加固

- **木桌垫块停机位物理最优重选**：发现三桌重建后原 `long_term_park_pose`（`[35,-95,-150,-25,90,35]°`）悬在三桌间隙上方、下方无桌面放垫块；经 MuJoCo 对比铝桌左前与木桌正中，将 `long_term_park_pose` 更新为木桌上方 **`[90, -105, -148, -17, 90, 90]°`**（`TCP=[0.1711, 0.5348, 0.1331] m`，夹爪底距平坦木桌 **`107.8 mm`** 适配约 10 cm 垫块，收肘 J3 抱闸静矩 `43.3 N·m` 较铝桌轻 `35.5%`，离硬钢插槽 `785 mm`，KWR75 `0° / 0.24 N·m`）；`goto_park_pose.py` 新增 `--pad-height-cm` 支持现场不同高度垫块自动重算，HMI 按钮改为【回长期停机位(需垫块)】与【回长期悬空停机位(免垫块)】清晰对照。
- **退槽与放回桌面严格两段分工及 4 项硬缺陷加固**：
  1. `real_roller_admittance_insert.py` 改为首帧+每 `0.5 s` 原子增量落盘 `compliant_insert_*.json`，并写入精确 6 轴实测关节角 `q`（强杀/急停不丢轨迹）；
  2. `retreat_from_insert_trace.py` 升级为精确 6 轴关节线段投影倒放（旧轨迹自动回退 TCP-IK），补齐急停冷却、陈旧轨迹拒止与 `verify_carrying_workpiece_for_retreat()` 空爪防倾转物理互锁；
  3. `carry_trace.py` 升级为连续关节线段投影匹配，消除急停在 MoveIt 稀疏航点中段时的误拒；
  4. `return_workpiece_to_table.py` 与 HMI 按严格两段分工落地：槽内（`depth > 5 mm`）误点【② 沿原轨迹放回桌面】直接返回 `BLOCKED_IN_SLOT`（exit 11）提示先点【① 沿插入轨迹安全退槽】退至 `pre_insert` 目视确认脱槽，再放回桌面。

## 20:00 阶段 8：晚间 4 组真机事故复盘、5 切片全栈整改与 C_RL_v6 24 核重训收口

- **晚间真机 4 组归档（`180255 / 180525 / 181018 / 181223`）暴露的根因**：默认速度抬升至 `0.30 rad/s` 过快、C++17 执行器只检工具前端漏检 `465 mm` 携带工件在低空扫掠插槽、`carry_trace` 跨次重试拼出 `1263 mm` 瞬移跳变致落桌后二次强抬、非定向 STL 反向法线拉低单次 ICP 精度（WP `3.41 mm` / Slot `2.84 mm`）、顶置绿偏置 AWB 误报障碍、槽内偏 Y 挤阻叠加 `STRAIGHTEN` 锁死 Y 及 `B_y=3200` 过硬，以及底座银色配重块实际高度约 `8 cm`（原 `30 cm` 建模过高）。按「小步可回滚独立提交 + 零自证 mock 终验」原则拆为 5 个切片逐片提交验收：
- **Slice 1（`5d0f75d`）速度安全、465 mm 携带包络与零二次抬升退回**：全仓默认恢复 `0.20 rad/s`（保留显式 `--allow-fast-unloaded` / 手动 `0.30` 空载档，带件 C++17 速度 `≤0.20 rad/s` / 加速度 `≤0.20 rad/s²`）；C++17 `admittance_math.hpp` 与 `persistent_planner_executor.cpp` 补齐 `465 mm` 携带工件包络、分层 125 Hz 看门狗与共享高位走廊 `[0.76,0.48,0.90]`；`carry_trace.py` 改为重试前向截断 + 触桌即止并通过真实 `execute_assembly_chunks.py` 解析器终验。
- **Slice 2（`3adce4a`）亚毫米 C++17 感知与顶置三桌 ROI**：在 `fast_cad_icp_capi.cpp` 上线 Stage-3 `obs→vis_CAD` 半球一致解析法线 RGB-D ICP（WP `180542` 由 `3.41 mm → 1.13 mm / 2.87 px`，平壁中值 `0.45 mm`；Slot `180554` 由 `2.84 mm → 0.95 mm / 2.87 px`；3 组实拍重复性 `<0.06 mm`）；`overhead_usb_observer_node.cpp` 升级三桌 3D 投影多边形 ROI + 灰度世界 WB 中和（绿偏置 `FP=0`，走廊纸箱 `3979 px` 正检）。
- **Slice 3（`a0181b4`）仿真/真机全对齐、三步工作台与 15 cm 停机位**：全栈同步 `0.20 rad/s` 默认与 `8.5 cm`（`z_max=0.085 m`）底座银色配重块碰撞体；Web HMI 上线真机三步流（`① 感知并预演 → ② 确认执行抓插 [409 PASS 互锁] → ③ 全流程直跑`）、`verify_plan_file()` 完整 `465 mm` 碰撞判定、`:8766` 实时强制同步、`switch_payload` 进程内秒级切换及腕部 `RELIABLE` QoS；重算开阔木桌 15 cm 白色海绵托盘长期停机位 `[78,-116,-117,-37,90,78]°`（距木桌 `155.7 mm`、距 8.5 cm 配重 `248.5 mm`、KWR75 `0.0°`、自间隙 `94.7 mm`），并完成真实浏览器逐按钮点击验收。
- **Slice 4（`3577cf9`）槽内偏 Y 居中微调与 423 参 `C_RL_v6` 24 核重训**：`common.yaml` 降 `B_y: 3200→1400`；Python 与 C++17 同步落地中段 `[140,360) mm` 偏 Y 居中（`0.5 mm/步, ±2.0 mm` 上限，含防双推 `|Fy|≤9 N` 与防滚转串扰 `|Mx|≤2.2 N·m` 闸）+ `STRAIGHTEN` 解冻 Y 与紧化 `back_wall_flush`（`≤1.2°`）；升级 X/Y 解耦 7 输出 `C_RL_v6`（423 参），24 核 3 种子重训并归档 `docs/evidence/thesis_mujoco_benchmarks_20261225/`：
  - 6 组独立配对 CRN 基准（`180` 次试跑）总通过 **`177/180 (98.3%)`**，全部 6 组平均腕力矩 `M_raw` 均低于 `B_v6`（`13.01 / 14.15 / 15.08 / 12.81 / 13.73 / 13.86 N·m`），新增 `eccentric_y_binding_n30`（1.3–1.8 mm 侧隙 + 高摩擦 + 真机滞后）`30/30` 且 `My` 较旧锁 Y 版下降 `12.3%`（`3.82 → 3.35 N·m`）；
  - `±8 mm / ±2.5° + 220 ms` 极限压力 `N=30` 达 **`24/30 (80.0%)` vs `B_v6 18/30 (60.0%)`**（`±8 mm Y-Rim 10/10`、`±2.5° Roll 9/10`）；编译版 `test_admittance_cpp --eval-json` 与 Python 实测最大偏差 **`2.895×10⁻¹¹`**。
- **Slice 5（`d17a593`，收口终验）今晚真机场景 6 闸端到端预演**：新增 `scripts/rehearse_real_scene_e2e.py` 直接消费 `180542 / 180554` 实拍数据集与 `overhead_sync.jpg`，`21.83 s` 全通过 6 项无 mock 实测并生成 6 张实景核验图（`docs/evidence/rehearsal_20261225/`，全部目视复核通过），清理 `/tmp` 临时文件并通过全量 `pytest` / `check_docs.py` / `contract_checks.py` 本地提交。

## 23:08 阶段 9：上机前 3 处安全隐患清零（`280f78c`，全离线零真机运动）

- **改动文件**：`scripts/apply_real_cell_scene.py`、`scripts/pipeline/insertion_and_unload.py`、`scripts/pipeline/moveit_prefetch.py`、`cs625_hmi/sim_runtime.py`、`test/test_safety_audit_fixes.py`、`test/test_slice3_hmi_alignment_and_park.py`。
- **核心修复**：
  1. `apply_real_cell_scene.py` 向 MoveIt 规划场景正式发布底座 `8.5 cm` 银色配重块静态碰撞盒（`z_max=0.085 m`），消除 MoveIt 规划与 MuJoCo/C++17 碰撞体口径差；
  2. `insertion_and_unload.py` 与 Window D 并行预规划（`moveit_prefetch.py`）在 `withdraw` 拔爪前统一加入 `+10 mm tool_X` 脱把退让，确保电机保护座撤爪零擦碰且预规划签名 1:1 对齐；
  3. `cs625_hmi/sim_runtime.py` 修复 `withdraw` 3D 预演对已松爪脱离的插槽工件误报 `BLOCK` 的假碰撞；
  4. 新增回归单测并全绿提交 `280f78c`。

## 00:12 阶段 10（跨夜归属 2026-12-25）：C++17 6-DOF 亚毫米感知压进 `< 250 ms`、顶置双流录制与 W52 结转（`080f196`，全离线零真机运动）

- **改动文件**：`src/cs625_target_perception/include/cs625_target_perception/fast_cad_icp.hpp`、`src/cs625_target_perception/src/fast_cad_icp_capi.cpp`、`scripts/perception_6dof.py`、`scripts/coarse_pose.py`、`scripts/experiment_recorder.py`、`scripts/archive_experiment.py`、`docs/TODO.md`、`docs/todos/2026-W51_2026-12-14_2026-12-20.md`、`docs/evidence/rehearsal_20261225/*`、`test/test_perception_250ms_and_overhead_recorder.py`。
- **核心改造与实测数据**：
  1. **C++17 亚毫米感知 `< 250 ms` 重构**：在 `fast_cad_icp.hpp` / `fast_cad_icp_capi.cpp` 引入 OpenMP 多线程并行、表面可见性预筛与先验快路径；实拍 `WP_180542` 冷启动 **`234.6 ms`**（先验快路径 **`141.8 ms`**，端到端预演 `242.6 ms`）、`RMSE 1.17 mm`（平壁中值 `0.45 mm`、`Edge 2.87 px`）；`SLOT_180554` 冷启动 **`154.2 ms`**（先验快路径 **`117.6 ms`**，端到端预演 `158.2 ms`）、`RMSE 1.00 mm`（`Edge 2.87 px`）；12-21～25 全量 72 组实拍批测均耗 `WP 225.3 ms / 1.18 mm`、`Slot 145.3 ms / 0.71 mm` 零精度回退；
  2. **顶置 USB 双流压缩录制归档**：`experiment_recorder.py` 与 `archive_experiment.py` 接入 `/overhead_usb/image_raw/compressed` + `/overhead_usb/image_overlay/compressed` 双流实时落盘归档，为后续真机实验留存完整顶置证据；
  3. **验收与台账结转**：重跑 `scripts/rehearse_real_scene_e2e.py`（`18.8 s` 6/6 PASS，更新 `docs/evidence/rehearsal_20261225/rehearsal_report.json` 与 4 张核验图），全量 `pytest`（`686 passed, 1 skipped`）、`check_docs.py`、`contract_checks.py` 全绿；`docs/TODO.md` 按周结转归档 W51（`2026-12-14 ~ 12-20`）至 `docs/todos/2026-W51_2026-12-14_2026-12-20.md`。

## 01:21 阶段 11（跨夜归属 2026-12-25）：L 型防擦碰入把统一与顶置 C++17 实拍看图三连修（`e1258dc`，全离线零真机运动）

- **改动文件**：`config/tasks/common.yaml`、`scripts/pipeline/grasp_and_transit.py`、`scripts/pipeline/moveit_prefetch.py`、`scripts/run_pick_and_place.py`、`sim_mujoco/run_full_pipeline_demo.py`、`src/cs625_sensor_adapter/src/overhead_usb_observer_node.cpp`、`test/test_carry_trace_and_safety_real_parser.py`、`docs/TODO.md`。
- **L 型防擦碰入把统一（保持手校 `grasp_in_workpiece_frame` 不变）**：
  - 在 `common.yaml` 新增单源参数 `grasp_final_backoff_tool_x_m: 0.0015`、`grasp_slide_velocity: 0.025`；`grasp_and_transit.py` 抽出唯一权威函数 `compute_l_shaped_grasp_waypoints()`，供真机执行、`plan_only=True` 3D 预演、Window B 并行预规划与 MuJoCo 仿真 1:1 共用；
  - 轨迹改为：高位安全口（`Z ≥ 0.625 m`）→ `pre_l`（`+10 mm tool_X, 0 mm tool_Y, -150 mm tool_Z`，消除旧斜插 `-2.08 mm` 横漂）→ 纯竖降落底（`0.045 rad/s`，全程电机罩间隙 `≥ +7.0 mm`）→ 水平滑入终抓位（`+1.5 mm tool_X, 0.025 m/s`）；在 12-25 实拍位姿 `180542` 上经 MuJoCo `mj_geomDistance` 实测，电机罩最小间隙从旧斜插 `+0.85 mm` 增至 **`+2.35 mm`**、挡肩 **`+2.81 mm`**，新增单测 `test_l_shaped_grasp_clearance_and_prefetch_parity_on_180542` 覆盖。
- **顶置 USB C++17 实拍直接看图发现并当场修复 3 处真实缺陷**：
  - 直接驱动编译版 `install/cs625_sensor_adapter/lib/cs625_sensor_adapter/overhead_usb_observer_node` 通过本地 MJPEG 推流跑 12-24 实拍帧（`overhead_slot_sync.jpg` / `overhead_sync.jpg` / `overhead_empty_bg.png`）并目视核查 `/overhead_usb/image_overlay/compressed` 输出，发现并立即修复 3 处问题：
    1. 12-24 遗留冷启动绿偏空背景（木桌均值 `B=23.0, G=147.9, R=66.9`）导致 3 通道灰世界增益在 `2.2×` 处饱和爆炸——新增 `bg_cast_ratio > 1.80` 判据，自动切入曝光正常的主导通道做 ROI 亮度匹配差分并在 HUD 顶栏追加 `BG_TINT` 提醒重采干净背景；
    2. 实测反投影配重块顶沿（`Z=0.085 m`）达 `Y=0.487 m` 露出原排除框（`Y=0.43 m`）——将 `counterweight_poly_uv_` 修正为 `X∈[-0.15,0.32], Y∈[0.08,0.495], Z∈[0,0.095]`，同时收紧插槽桌台面 WB ROI 与木桌合法中心 `X ≤ 1.38 m`；
    3. 候选轮廓按面积降序第 1 个过阈即 `break` 的贪心截断——改为评估前 5 个轮廓全部得分（`iou - 0.055 * min(edge_px, 15)`）后锁定最优解。
  - 重编 `cs625_sensor_adapter` 复测：`overhead_slot_sync.jpg` 即使叠加旧绿偏背景也精准锁定木桌银色工件（`WP [747, 811] mm, -0°`，`IoU 78.1%`，边缘残差由 **`13.7 px → 2.2 px`**）；空桌绿偏图保持 **0 误锁 / 0 走廊误报**。
- **全量验收与次日上机前两项提醒**：执行 `python3 scripts/check_docs.py`、`python3 test/contract_checks.py` 与 `pre-commit` 全量 `pytest test/ -q`（**`687 passed, 1 skipped`**）后本地提交 `e1258dc`（未 push）；在 `docs/TODO.md` 置顶记入下次独立真机短对话开场两项确认：① 停 `standby_dual_table` 清空木桌通电 1 s 后点击「采集空背景」替换绿偏 `overhead_empty_bg.png`；② 首次 L 型入把现场肉眼核对左右夹指相对扶手内壁对称性，再决定是否微调 `±1 mm`。
