# 工作日志：Web 控制台仿真/真机分流大修、真机同构 3D 预演与全量安全重构提交收口

> 类型：WORKLOG｜日期：2026-12-25｜工作区：`/home/oy/projects/cs625-active-perception`（分支 `main`）｜硬件：全离线审查、修复、真实浏览器逐按钮点击验收与规范本地提交（零真机动作，顶置 USB 保持 `DISABLED`）。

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
