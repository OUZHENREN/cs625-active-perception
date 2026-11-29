# ADR-006：效率模式单一主线、插入链单一权威与示教/六模式冻结记录

- **日期**：2026-11-29
- **状态**：已采纳（替代 [ADR-005](ADR-005-two-modes-and-insert-authority.md) 中关于双模式并进与示教入口的章节）
- **决策主体**：项目所有者 + 离线安全加固与清理（2026-11-29）

## 1. 背景

自 2026-11-26 起，示教模式与六模式均已冻结，日常真机联调、视觉测量与插装链路开发已全部收敛到效率模式一条主线：

1. [ADR-005](ADR-005-two-modes-and-insert-authority.md) 仍将“六模式冻结 + 两模式并进（`scripts/teaching/teaching_debug.py` 效率与 `scripts/resume_teaching.sh` 示教）”写成现状；
2. 控制面板 `scripts/cs625_panel.py` 中，`SafeTab`（示教模式）和旧 `scripts/cs625_ui.py` / `src/cs625_rviz_panel/`（六模式）均已冻结，所有新功能与夹爪/流程控制只在 `EfficiencyTab`（效率模式页）改动；
3. 插入链曾在代码与配置中同时存在 `INSERT_TOOL_X_BACKOFF_M = 0.010` 覆盖与多种倾斜/转正口径，与 2026-11-27 手摆基准及物理“4 步顺序”冲突；
4. J4 抱闸机械故障已于 2026-11-29 完成硬件修复，不再作为当前工程阻塞项，但保留历史碰撞教训及回停放位 `j4_park_pose` 的操作习惯。

## 2. 决策内容

### 2.1 单一开发主线与冻结边界

- **唯一活跃开发主线（效率模式）**：
  - 入口脚本与编排：`scripts/run_task.py` + `scripts/run_pick_and_place.py` + `config/tasks/load_efficient.yaml` + `config/tasks/common.yaml`
  - 控制面板：`scripts/cs625_panel.py` 中的 `EfficiencyTab`（默认打开标签页）
  - 视觉感知：ROS 2 相机驱动 + `scripts/measure_object.py`（工件） + `scripts/slot_corner_anchor.py`（插槽角点锚定）
- **明确冻结（不再修改功能逻辑）**：
  - **示教模式**：`scripts/teaching/*`、`scripts/resume_teaching.sh`、`scripts/cs625_panel.py` 中的 `SafeTab`
  - **六模式**：`scripts/cs625_ui.py`、`src/cs625_rviz_panel/`、`load_safe.yaml` / `unload_*` 旧流程仅保留兼容性运行，不再作为日常入口

### 2.2 插入链单一权威（配置优先，代码零隐式覆盖）

- `scripts/run_pick_and_place.py`：`INSERT_TOOL_X_BACKOFF_M = 0.0`（取消 10 mm 隐式偏置）；代码当前通过 `pre_insert` / `insert` / `straighten` 三段执行（对应 `reference_insert_chain()` 三键），而物理目标四步工艺为 `pre_insert(-10°) → 竖直降 100 mm 到 P0(-10°) → 沿工具轴降 350 mm 到 insert(-10°) → 原地转 +10° 到 straighten/insert_tcp(平)`（待后续拆出显式 `P0` 分段）。
- 基准坐标写入 `config/tasks/common.yaml` 唯一权威源：`insert_tcp_q` 与 `insert_q` 同为水平转正姿态；`A1`（`[1.17059, -0.048674, 0.031519]`，视觉推导）与 `B`（`[1.1625, -0.0450, 0.0284]`，手摆真值）两组坐标的最终真机二选一验证通过后，再按实测更新 `slot_origin`（本次不擅自改动 `slot_origin`）。

### 2.3 安全闸与恢复入口统一口径

- 速度滑块默认值以 `scripts/set_speed_slider.py` `DEFAULT_FRACTION = 0.50`（50%）为准（实测 14.3% 易跟不上导致 `PATH_TOLERANCE_VIOLATED`）。
- 单段速度上限：`MAX_JOINT_SPEED_RAD_S = 0.10` rad/s（安全空载换位白名单 `SAFE_TRANSIT_PHASES` 为 `HARD_MAX_JOINT_SPEED_RAD_S = 0.20` rad/s）；单次行程上限 `MAX_JOINT_DELTA_RAD = 0.44` rad（25°）。
- 人工拖动或切换本地/远程后统一使用 `scripts/rehang_after_manual.py`（需要时带 `--apply --accept-drift`，内部调用 `sync_command_position.py --apply [--force]`，会失活并重激活控制器、存在伺服瞬间释放下坠风险，须有人工监护；`--hold-only` 仅用于 `execute_assembly_chunks.py` 尾部自动同步），严禁在存在位置漂移时直接 `--force` 重挂。
- 作业空间与软限位：以 `scripts/execute_assembly_chunks.py` 中的 `SAFE_JOINT_LIMITS`（J2 `-130..10°`、J3 `-160..-60°`、J4/J5/J6 `±150°`）与 `config/tasks/common.yaml` 的分段 `workspace_bounds.zones`（覆盖工件区、插槽区、停放区）为准。

## 3. 影响与执行

- 不删除或迁移 [ADR-005](ADR-005-two-modes-and-insert-authority.md)，保留作为历史决策存档；在 `docs/agent_memory.md`、`docs/README.md`、`docs/reference/architecture_current.md` 中链接至本 ADR。
- 文档一致性检查器 `scripts/check_docs.py` 自动核对 `docs/agent_memory.md` 与 `execute_assembly_chunks.py` / `set_speed_slider.py` 的关键安全常量一致。
