# ⭐⭐⭐ 2026-12-29 全链路提效闭环、220 ms 滞后 C_RL 真机连成、单进程无缝退槽与新场景/大论文 V4 里程碑

> **里程碑评级**：`⭐⭐⭐`（项目全链路真机高效打通 + 6 批缺陷清零与单源安全收口 + 大论文 V4 规范细纲与新脱敏双夹具 MuJoCo 全行程验证 + 远端里程碑推送）
> **代码提交链**：`b1fbb5c`（Slice 1）→ `0717b0a`（Slices 2–5）→ `1217d60`（空载 `30.0 N·m` 单源）→ 本日里程碑收口提交（推送 `origin/main`）

---

## 11:32 真机重启排障与新版 220 ms 滞后 `C_RL` 首次完整 `SEATED`

- **做了什么**：
  - 排查昨日/今早现场暴露的 4 类问题：重复 `/robot_description` 引发 MoveIt 解析警告、深槽触底单边凸耳蹭壁与 `40 N` 过紧截停、顶置 USB 窗帘误锁与 `bg_tinted` 色偏、腕部木桌外误锁插槽台及离线 `pytest` 串扰真机 FastDDS 域。
  - 落地 Slice 1（`b1fbb5c`，19 文件，`743 passed`）并重启真机栈，使用新版全 `220 ms` 滞后 `C_RL` 策略跑通实机完整落座（归档 `20261229_121722_real_load_efficient`）。
- **结果**：
  - **220 ms 滞后 `C_RL` 真机首次完整 `SEATED`**：插入耗时 **`63.31 s`**（较定版解析导纳 `B` 的 `72.25 s` 快 **`12.4%`**），峰值接触力 **`30.72 N`**（较 `B` 的 `33.20 N` 降 `7.5%`），终角 **`-0.91°`**，全过程零保护停机。
  - 现场同期捕获 3 处剩余隐患：冷子进程 `verify_pose.py` 偶发 `NO_POSE`、`wrench_stale_ms = 80 ms` 裕度不足偶发力数据超时、以及 `release_on_table_and_exit.py` 误按旧名 `"shielding_module"` 卸附着导致残留 `ATTACHED OBJS: ['workpiece']` 与 `lift` 起点被 `real_cell_workpiece_static` 阻断。

## 12:35 五切片全链路缺陷清零、安全提效与 Web HMI 真实浏览器真点终验

- **做了什么**：
  - 按 `/plan` 落地 Slices 2–5（`0717b0a`，22 文件，C++17 Release 重编，`747 passed`）：
    1. **MoveIt 场景完整性**：`publish_static_workpiece_collision` 升级为同步 `/apply_planning_scene` 服务调用；`sync_attached_workpiece` 附着时同步删除 `real_cell_workpiece_static`；修复 `release_on_table_and_exit.py` 卸载权威 ID 为 `scene_attach_workpiece.ID ("workpiece")`。
    2. **消除槽顶卡顿与单进程无缝退槽回桌**：`retreat_from_insert_trace.py` 浅槽顶段（`depth <= 80 mm`）引入重力静差顺滑放行（`<= 0.024 rad`）并新增 `--chain-return` 复用同一 `rclpy` 节点直连 `return_workpiece_to_table.execute_return_inproc(...)`；Web HMI `:7800` 新增【一键退槽并放回桌面撤爪】按钮并完成真实浏览器逐按钮真点验收。
    3. **非力控段安全提效**：`measure_object.py --no-early-stop` 走进程内共享相机采集、`check_slot_reference` 与 `verify_stage` 改为进程内直读（彻底消除 `NO_POSE`）、`wrench_stale_ms` 放宽至 `150 ms`、C++17 执行器支持冷/热自适应 `launch_hold = 1.0 / 0.5 s`（20 s 热窗口）。
    4. **安全硬拦截**：`run_task.py`（exit 12）与 `cs625_hmi/server.py`（HTTP 400）双重硬阻断真机旧开环 `unload`；新增 `run_task` 单实例 `flock` 锁与录数器 PID 归属保护。
- **结果**：离线与真编译回归 `747 passed`，Web HMI 真点与截图复核全部通过。

## 13:18 新版提效全链路真机复验 + 单进程无缝退槽实测

- **做了什么**：
  - 全新拉起真机驱动栈（7 子系统一次全绿，常驻空桌干净底图 `bg_tinted=false`），先运行提效版装入主线（`20261229_131844_real_load_efficient`，`C_RL` + 现拍 2 组插槽，不传 `--allow-release` 保留夹持于 `SEATED`），再串联执行单进程无缝退槽回桌撤爪（`retreat_from_insert_trace.py --execute --chain-return --allow-release --release-and-exit`）。
- **结果**：
  - **装入主线一次完整 `SEATED`（`C_RL` 真机连续第 2 次落座）**：
    - `observe:slot_fine`（现拍 2 组中位数，`cov=0.984`，重复精度 `0.6 mm / 0.08°`）：**`14.30 s`**（较前 `18.5–19.8 s` 省 `4.2–5.5 s`）；
    - `pre_grasp`（L 型 + 进程内校验）：**`15.15 s`**（较前 `19.25–20.9 s` 省 `4.1–5.75 s`，零 `NO_POSE`）；
    - `lift`：**`16.35 s`**（零 `real_cell_workpiece_static` 碰撞阻断，`start_err=0.03 mm`）；
    - `insert (C_RL)`：**`61.30 s`**（`441.4 mm / -0.92°`，峰值 `39.0 N / 12.53 N·m`，较 `B` 快 **`15.2%`**，零力超时）；
    - 全程合计 **`134.51 s`**（扣除开机首次 `11°` 同步对齐 `~7.5 s` 后稳态约 **`127 s`**，含现拍 2 组插槽，较前 `150.7 s` 快约 `24 s`）。
  - **单进程无缝退槽回桌撤爪实测（`56.33 s`）**：
    - 6 轴精确退槽 `441.4 → 5.8 mm`（约 `25 s`，**槽顶零停顿**）→ 同进程无缝衔接回运木桌（`Δq=0.51° / ΔTCP=5.9 mm`，C++17 平滑 `20.50 s`，落桌偏差 **`1.52 mm`**）→ 闭合松爪（`0.56 mm`）+ 切空载 `6.409 kg` + MoveIt 同步摘除（实测 **`ATTACHED OBJS = []`** 且 `real_cell_workpiece_static` 已清零）→ 抬升 `+266 mm` 完全脱出扶手。
    - 在木桌最里侧远伸展（`R = 1.08 m`，静态 `Σ|effort| = 19.02`）段 2→3 向上回撤时，`0.05 rad/s` 准静态下 6 轴起动摩擦叠加触及 `25.02–25.10 > 25.0 N·m`（经 KWR75 `[-2.2, -0.2, 61.5 N]` 与顶置画面确认完全零接触）；先用单轴 `J2 +15°` 缩力臂（`3.27 s`, `effort_peak=19.03`）→ 平滑回 `standby_dual_table`（`9.39 s`），顶置 USB 立即恢复锁定（`IoU = 90.1% / Edge = 1.6 px`）。

## 13:40 空载力矩上限 `30.0 N·m` Python/C++17 单一来源收口（真机已全断电）

- **做了什么**：
  - 经 `/grill-me` 对齐采用“空载上限由 `25.0 → 30.0 N·m` + 保留柔顺回撤加速度（`0.15–0.22 rad/s²`）+ 保持 KWR75 六维力 / `J4≤10.5` / 带件 `45.0` 不动”，消除 `common.yaml`、`execute_assembly_chunks.py` 与 `admittance_math.hpp` 三份硬编码：
    - `safety_limits.load_effort_limits()` 统一读取 `common.yaml`，供 Python 执行器与 `start_real_stack.sh` 注入 C++17 执行器（新增 ROS 参数 `total_effort_empty_limit / total_effort_loaded_limit`）。
- **结果**：C++17 Release 重编、`test_admittance_cpp` PASS、真实二进制暖启动日志实测打印 `eff=30.0/45.0`、`pytest` `748 passed`，独立提交 `1217d60`。

## 14:20 新脱敏双夹具 MuJoCo 4.1 全行程仿真验证、大论文 V4 规范蓝图、置顶星标日志制度与远端里程碑推送

- **做了什么**：
  1. **1:1 MuJoCo 4.1 新夹具全行程验证**：基于真实 CS625 + `gripper_0228.stl` + `slot_fixture` + `2.5 kg` 轻壳体，验证方案 A（`30° / 75° / 90°` 绕 Y 轴分度侧插）与方案 B（`445 mm` 竖立书架侧插）全部完成 `444.6 mm + -10° → 0°` 全行程 `real_strict` 物理入槽（`0` 关节越限、`0` 碰撞、自碰净空 `104.5–105.3 mm`），并发现并纠偏了网页文档枢轴高度过低（需抬高立柱使方案 A 枢轴离台 `580–620 mm`）及配重靠前布置将 `90°` KWR75 静态弯矩由旧件 `36.0 N·m` 压至 `10.3 N·m` 的关键工程参数。
  2. **定稿两份权威蓝图并同步 Obsidian `01_研究规划/`**：
     - `docs/plans/2026-12-29_PLAN_SCENE_REFACTOR_TWO_FIXTURES_AND_LIGHT_BOX.md`（双夹具初设、暗色 4040 工件台、2–2.5 kg 铝板拼箱轻壳体、背胶 PTFE 胶带平替铣沉槽、4 步采购与加工清单）；
     - `docs/plans/2026-12-29_PLAN_THESIS_V4_BLUEPRINT_AND_FIGURES.md`（逐字锚定 93 篇 Zotero 硕博库术语、与杨非凡师兄 7 维区分矩阵、46 图/14 表排布法则与三层虚实实验方案 A）。
  3. **全仓缺陷清理与置顶星标工作日志制度**：修复 `scripts/sync_worklog.sh` `--stars 0|1|2|3` 与去重清理（附真实脚本测试 `test/test_sync_worklog_stars.py`）、清理 `teaching_sequence.py` 2 处 `pathlib` 未定义名与 `diagnose_robot.py` 重复导入、更新 `README.md` / `docs/README.md` / `AGENTS.md` / `docs/agent_memory.md` / `docs/TODO.md` / `obsidian_and_notes.md`，同步执行里程碑提交并推送至远端 `origin/main`。
- **结果**：详见全量验证通过记录与远端 `origin/main` 同步回执。
