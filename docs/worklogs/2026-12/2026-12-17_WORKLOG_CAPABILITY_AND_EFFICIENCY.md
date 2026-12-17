# 2026-12-17 工作日志：python 能力冲突、全任务体检、效率模式首跑

日期：2026-12-17（周四）｜真机：Elite CS625 + KWR75 + Percipio PS800-E1

> 本文件为 2026-12-17 的当天时间线。此前这些条目被误写进 12-15 的日志，现按“一天一份、日期在前”的约定拆出，内容未改动。

## 2026-12-17 15:20 开工失败定位：python file capability 导致 rclpy 全崩

**现象**：开工任务在 `set_speed_slider.py`/控制器激活时崩：
`ImportError: librcl_action.so: cannot open shared object file`；且日志有
`CS625 dev env already loaded (chain unchanged); not re-sourcing`。

**诊断链**（关键证据）：
1. 库文件存在且 `ldd` 可解析；`ldconfig -p | grep -c rcl` = **0**（ROS 库只靠 LD_LIBRARY_PATH）；
2. shell 里 `$LD_LIBRARY_PATH` 含 `/opt/ros/jazzy/lib`，**但 python 的 `os.environ` 里没有**；
3. `getcap -r /usr/bin` → `/usr/bin/python3.12 cap_net_raw=ep`；
4. `grep setcap /var/log/auth.log`：
   `2026-12-16T14:58:15 sudo: oy : PWD=/home/oy/omnihand-o10-bench COMMAND=/usr/sbin/setcap cap_net_raw+ep /usr/bin/python3.12`
   —— 与昨天 15:14 开工失败时间吻合（加能力 16 分钟后）。

**真因**：file capability → 内核 secure-execution → 动态链接器忽略 `LD_LIBRARY_PATH`、
glibc 剥离 `LD_*` → rclpy 找不到 ROS 库。

**处置**：所有者执行 `sudo setcap -r /usr/bin/python3.12`；验证 `python3 -c "import rclpy"` → **OK**（LD 也重新可见）。

**加固**：`start_real_stack.sh` 新增 `python_capability_check`（`readlink -f` 解析真实路径后 `getcap`），
开工/`--check-only` 都会先检查，命中即打印修复命令并 exit 4。手册新增 §93。

## 2026-12-17 15:45 CAN 灵巧手与 ROS 的能力互斥（已写入手册 §93 补充）

- 系统 python **不能**带 `cap_net_raw`（会让 rclpy 全崩）；能力只装在
  `~/omnihand-o10-bench/.venv/bin/python3-cap`（独立副本），venv 的 python3 指向它。
- 该工程新增 `canpy`（无能力时直接警告+给修复命令）与 `scripts/fix_can_capability.sh`（重建 venv 后一条复原）。
- 实测：`getcap` 显示 `cap_net_raw=ep`、`canpy -c "import omnihand"` → OK；
  `bringup_can.sh` 仍报"usbipd 看不到 CAN 适配器"——那是**适配器没 attach 进 WSL**，与本次改动无关。

## 2026-12-17 16:05 开工复检：ROS 能起，力传感器/夹爪因 PATH 缺 /mnt 失败

`start_real_stack.sh` 结果：**驱动=OK 四项门=OK（PREFLIGHT_OK） 相机=OK(modeling 0.991 fps)**，
但 **力传感器=启动失败**、夹爪 `no powershell`。

**真因**：当前 shell 的 `PATH` 里**没有任何 `/mnt/c/...`**（`echo $PATH | grep -c ^/mnt/` = 0），
`powershell.exe` 解析不到；而 `powershell.exe` 与 COM7 都正常（COM3/COM9/COM7 都在）。

**修复**：新增 `scripts/wsl_win.py:powershell_path()`（先 `shutil.which`，再兜底
`/mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe`）；`ft_sensor_node.py` 用它启动流式读取；
`gripper_link.sh` 同样加 PATH→绝对路径兜底（`PSH` 变量）。
**验证**：`ft_sensor_node.py --source windows --duration 6` → **176 帧 / 996.8 Hz / 坏帧 0**。

## 2026-12-17 16:20 全任务链体检（19 个任务 + 全部入口脚本）

**体检方式**：解析 `.vscode/tasks.json` 逐条校验脚本存在性/语法；对 19 个 python 入口跑 `--help`；
跑 `run_task --dry-run`、`teaching_debug --stage 0 --dry-run`、面板 `--smoke`、`pre_commit_check`、
`stop_all_drivers --dry-run`、`resume_task`（无续跑点分支）；实起 ⑦b/⑦c 页面并读 API。

**发现并修掉的问题（同一个根因：PATH 无 `/mnt/c/...`）**
| 文件 | 问题 |
|---|---|
| `ft_sensor_node.py` | `powershell.exe` 裸调用 → 力传感器启动失败 |
| `gripper_link.sh` | 同上（`have_powershell` 也测裸名）|
| `gripper_page.py` / `ft_page.py` / `run_pick_and_place.py` / `ft_axis_check.py` / `ft_gravity_identify.py` | 同上 |
| `stop_all_drivers.sh` / `sync_worklog.sh` | 同上 |

统一方案：`scripts/wsl_win.py:powershell_path()`（`shutil.which` → `/mnt/c/Windows/System32/WindowsPowerShell/v1.0` 兜底），
python 侧 `PS_EXE`、shell 侧 `PSH`。

**体检结果**：19 个任务全部可启动；入口 `--help` 19/19 OK；`run_task` 效率 dry-run 打印完整阶段与速度
（`insert 0.005` 等），`dry run: no motion`；面板 smoke 退出码 0；⑨ 三连通过；⑧ dry-run 只列进程不动；
⑩ 无续跑点时给出正确提示；⑦b `ok=True adj=[-2.3,20.7,61.9,…]`、⑦c `ok=True pos=0`。

**仍存的两个非阻断项**：① 任务 ③ 名字写"效率模式"但实际调 `teaching_debug --interactive`（示教链）；
② 场景 apply 时 `workpiece_table` 与模型差 70.2 mm（应用的是 config 值，仅告警）。

## 2026-12-17 16:30 任务③改名 + 台面高度改用本次测量

**① 任务③名实不符已修正**（`.vscode/tasks.json`，19→21 个任务）：
- `③ 效率模式 · 全流程（先 dry-run）` → `run_task.py --scope load --mode efficient --world real --dry-run`
- `③a 效率模式 · 实际执行（会动臂）` → 同上加 `--confirm`
- `③t 示教链 · 交互调试（插槽优先）` → 原 `teaching_debug.py --interactive`，名字里写明是示教链

**② 工件台面 70 mm 告警按本次拍摄结果修正**：
`build_sim_world.py` 默认取 `runtime/environment/latest`（今天是 20261215_081525），
重新生成后 `workpiece_table.top_z = -0.036360`（原 -0.106600），`slot_table = -0.042000`。
`apply_real_cell_scene.py` 的交叉核对现在 **Δ 0.0 mm / Δ 0.0 mm**，告警消失。
生成物（`cs625_real_cell.sdf` / `cs625_real_cell_scene.yaml`）由生成器产出，未手改。

## 2026-12-17 16:40 新增环境模型对比工具（等下一次拍摄用）

`scripts/compare_env_model.py`：对比两次 `model.json`，一张表给出
**两张台面高度 / 插槽位移+转角 / 工件位移+转角**，并按仓库既有口径下结论：
台面 ≤20 mm、插槽 ≤10 mm & ≤2°、工件 ≤40 mm & ≤15°；超限就提示"必须重生成场景/world"。

- `--record` 已把今天这次（20261215_081525，场景即由此生成）记为基线 `runtime/environment/baseline.json`；
- 自检：基线 vs 自身 → 全 0、结论"一致"；
- 自测历史两模型（075259 → 081525）→ 正确复现 70.2 mm 台面差并判定"需重建"。

## 2026-12-17 16:55 效率模式跑到 lift 失败：根因是 attached 的 touch_links 太窄

**现象**：抓取/夹持都 OK（`grasp True`、`grip True` 52 mm），`lift` **三次即时失败**
（`plan_secs 0.05`、`exec_secs 0.0`），流程按设计停在 lift。

**排查**：
- 相机没问题：日志里的"重启"是 **grasp 阶段主动切 fast 档**（`[camera] 切到 fast 档 成功`），
  以及驱动每 5 s 的 `Frame rate: 25 FPS` 心跳；
- 不是几何干涉：attached 盒世界 AABB 底 **z=0.0717**，本次台面顶 **−0.0343**，相距 106 mm；
- 不是夹持：`|F| ≈ 76.7 N` 说明工件仍在台面支撑，夹爪本身正常（所有者目视确认无间隙）；
- **真因**：`scene_attach_workpiece.py` 只给了 `touch_links=['tool0']`，而工件实际贴着
  `ft_sensor` 与左右手指 → MoveIt 判"当前状态自碰撞"→ 笛卡尔规划**瞬间返回空**
  （`compute_cartesian_path` 对起始状态做有效性检查）。

**修复**：`TOUCH_LINKS = (tool0, ft_sensor, upper_adapter_link, flange,
gripper_left_finger_link, gripper_right_finger_link, wrist_3_link)`，摘挂重挂后验证：
`当前状态碰撞判定 ok=True`；抬升 150 mm 规划 **exit=0**。

## 2026-12-17 17:16 相机"反复重启"的真实情况 + 增加换档审计

**为什么看起来在反复重启**：
1. `camera.log` 每次启动都用 `"wb"` **截断**，历史被覆盖 → 看不到"上一次为什么重启"；
2. 每次拉起 `percipio_camera` 会打 ~15 行设备枚举 INFO，加上驱动 **每 5 s 一条 `Frame rate: 25 FPS`**，
   在右侧 ROS 日志里就像"停不下来"；
3. 换档（fast ↔ modeling）本身就是**杀进程 + 重新 launch**，属于设计行为不是崩溃。

**确认到的重启原因**：16:45 `[camera] 切到 fast 档 成功`（抓取阶段主动换高帧率）；
17:16 我自己为验证审计做过一次 `modeling` 切换（如实记录，之后不再为此动相机）。

**改进**：`camera_mode.py` 新增**只追加**的 `runtime/camera_switches.log`，每次启动记录
`时间 / 模式 / 上一个 pid / 触发者命令行`。实测写入：
`2026-12-17T17:16:29 mode=color=1280x960 depth=1280x960 point_cloud=on caller=... camera_mode.py modeling`。
以后"为什么又重启"直接查这一行，不用猜。

## 2026-12-17 17:25 用 ROS 日志复盘相机：5 次启动全部有因，atexit 恢复已验证

按 `/rosout` 时间线逐条对：

| 时间 | 事件 | 原因 |
|---|---|---|
| 16:44:02 / 16:44:45 / 16:45:19 | percipio 连开三次 | `camera_mode.py fast` 在**探测候选档位**（每个候选都要重启一次），最后 16:45:31 打印 `[camera] 切到 fast 档 成功` |
| 16:47:37 | 再开一次 | 流程 16:47:22 失败退出 → **`atexit` 把相机恢复 modeling**（说明恢复机制本身有效）|
| 17:16:32 | 再开一次 | 我手工切 modeling（多余操作，已如实记录）|

每次启动都走到 `Device opened by IP fallback: 192.168.1.120`，**没有一次是设备掉线/崩溃**。

**lift 失败的日志签名**：`Computed Cartesian path with 1 points (followed 0.000000% of requested trajectory)`
→ 笛卡尔规划 0% 成功、返回空 → 与"起始状态自碰撞（touch_links 太少）"完全吻合；修复后当前状态校验 ok=True、抬升可规划。
另：每个笛卡尔请求前都有 `ERR Found empty JointState message`（成功的 69 点/100% 也有），属 MoveIt 的无害告警。

**关于"自动切回 modeling"**：代码本来就有 `atexit` 恢复。我先前误判它没生效，做了两处多余改动
（`run_task.py` 里加收尾、`run_pick_and_place.py` 里加标记文件），被
`test_task_entry_no_longer_restarts_the_camera` 拦下（任务入口不得碰相机），现已**全部撤回**，
并用实验验证：`switch_camera_mode("fast")` → 进程正常退出 → 相机回到 `modeling 1280x960`。

## 21:01 日志归档修正：今天的条目从 12-15 拆出

**问题**：今天（12-17）的 9 条记录被写进了 `2026-12-15_WORKLOG_FT_SENSOR_CALIBRATION.md`，
导致"今天没有日志"、也违反了"一天一份、日期在前"的约定。

**处置**：拆出 `2026-12-17_WORKLOG_CAPABILITY_AND_EFFICIENCY.md`（内容原样搬移，未改写），
12-15 那份只留一行指针；时间戳 15:20→17:25 单调、无重复；`check_docs.py` 通过。
