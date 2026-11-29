# 当前架构（2026-11-29 更新）

> 取代已归档的 `architecture.md`（P3/P4 时代的分层描述）。
> 本文只写**现在真实存在的东西与边界**：12 个 ROS 2 包的真实使用状态、效率模式单一主线，以及已冻结的示教/六模式链路（见 `docs/decisions/ADR-006-efficiency-mainline-and-single-authority.md`）。

---

## 1. 三层结构与诚实现状

```text
┌──────────────────────────────────────────────────────────────┐
│ 任务与UI层（scripts/，当前唯一活跃主线 = 效率模式）           │
│   效率主入口  scripts/run_task.py + scripts/run_pick_and_place.py │
│   面板（活跃） scripts/cs625_panel.py → EfficiencyTab（默认页） │
│   已冻结接口  resume_teaching.sh / teaching_debug.py / SafeTab / │
│              scripts/cs625_ui.py（不再修改）                  │
├──────────────────────────────────────────────────────────────┤
│ 执行与视觉脚本核心（scripts/）                                │
│   measure_object.py        粗/精点云配准（工件+先验）         │
│   slot_corner_anchor.py    插槽角点+法向锚定                  │
│   nbv_from_reference.py    已验证站位查表 + 0°交叉核对         │
│   plan_pose_ik.py / move_tcp_linear.py / execute_assembly_chunks.py │
│   rehang_after_manual.py / sync_command_position.py / control_health.py │
│   compliant_insert.py / ft_sensor_node.py / ft_sensor_record.py（KWR75 联调） │
├──────────────────────────────────────────────────────────────┤
│ ROS 2 包（src/，12 个，功能状态诚实分级）                      │
│   [真机活跃使用] interfaces / description / bringup /         │
│                  motion_adapter                               │
│   [仿真或工具层] simulation / experiment_tools                │
│   [离线算法/冻结/未接真实闭环] sensor_adapter(real_stack关闭) / │
│     target_perception / view_generation / view_evaluation /   │
│     task_orchestrator / rviz_panel（随六模式冻结）             │
└──────────────────────────────────────────────────────────────┘
```

**边界规则**：任务层只拼装配置与脚本调用，安全限速/行程闸统一由 `execute_assembly_chunks.py` 与 `plan_pose_ik.py` 执行；`real` 真机启动时相机直接订阅 `/camera/*`（`launch_sensor_adapter:=false`），传感器抽象包在纯算法/仿真对比链路使用。

---

## 2. 开发主线与冻结边界（ADR-006）

| 路线 | 入口 | 当前状态 | 说明 |
|---|---|---|---|
| **效率模式（主线）** | `scripts/run_task.py` + `scripts/run_pick_and_place.py` + `EfficiencyTab` | **活跃开发中** | 使用 `config/tasks/load_efficient.yaml` + `common.yaml` + ROS 相机；支持 `--phases`/`--until` 分段确认运行 |
| **示教模式** | `scripts/resume_teaching.sh` / `scripts/teaching/teaching_debug.py` / `SafeTab` | **已冻结** | 底层跑 `scripts/teaching/teaching_sequence.py`（0–18 步 + RVS）；仅作兼容性保留，不再改代码 |
| **六模式旧界面** | `scripts/cs625_ui.py` / `src/cs625_rviz_panel/` | **已冻结** | ADR-005 后不再作为主入口 |

---

## 3. 示教链路 0–18 步（编号 2 已删除：插槽粗观测省略）

| 步 | 名称 | 关键动作与守卫 |
|---|---|---|
| 0 | 环境模型 | `model_environment.py` 生成 `runtime/environment/latest/model.json` |
| 1 | 插槽精观测 | 到教学 S0 → 静置 15 s → T1（fitness ≥0.9，帧间 30 mm/3°）→ 位姿库比对 |
| 3 | 工件粗观测 | 基线 A→B→C 依次尝试，T2 只决定相机站位（fitness ≥0.8，帧间 60 mm/8°，60 s 等待预算） |
| 4 | 工件精观测 | 到 S2 视角 → 静置 → T3（fitness ≥0.9）→ 成功后把该视角提升为基线 B |
| 5 | 预抓取 | 抓取位上方 150 mm；**5b 门** 1.5 mm / 0.4° |
| 6 | 进入抓取 | 竖直下降（姿态强制竖直，`GRASP_SNAP_VERTICAL`）；**6b 门** |
| 7 | 张爪夹持 | 夹爪 init + 闭合到位；**7b** 挂载工件到规划场景 |
| 8 | 抬升 | 0.15 m，持件速度上限 0.013 m/s |
| 9 | 抬到安全高度 | z = 0.53 |
| 10 | transit | 持件转运（环境场景已清空） |
| 11 | staging | 槽前分级位 |
| 12 | 旋转 | 绕工具 RPY 转到插入入口姿态（−10° 倾斜） |
| 13 | 下降到预插入 | **13b 位姿门** 1.0 mm / 0.10° + 目标正确性检查 |
| 14 | 插入 | `compliant_insert.py`：0.002 m/s、6 段、effort 监督 |
| 15 | 转平 | `straighten_in_slot.py`：绕 TCP 自身 Y 轴 0.5°/步，遇阻回退，报告自由转动空间 |
| 16 | 释放 | 需 `--allow-release`，默认拒绝 |

**示教链历史守卫（已随示教模式冻结；现行效率主线见 ADR-006 与 `agent_memory.md` §1.5）**：

```text
· 保护停止后不自动重试；发生 NO_MOTION 或恢复需求交由人类决策与 recover_driver_stack.sh / rehang_after_manual.py
· 工件附近（低于安全高度）禁止横向移动，必须先竖直抬升（LIFT_FIRST_LATERAL_M = 20 mm）
· 速度契约：计划的 max|dq|/dt 不得超过请求速度的 1.5 倍，否则拒绝出计划；执行层硬上限由 execute_assembly_chunks.py 强制
· 示教链历史巡航速度上限 CARRY_SPEED_CAP = 0.013 m/s（已冻结）
```

---

## 4. 插入权威与位姿固化（效率主线以 `common.yaml` 为准，见 ADR-006）

```text
· 现行效率主线（ADR-006）：唯一权威源为 `config/tasks/common.yaml` 与 `load_efficient.yaml`（当前候选 A1/B 待定案后同步 `slot_origin`）。
· 已冻结示教链历史顺序：runtime/slot_reference_verified.json
      → config/tasks/common.yaml 的 teaching_slot_reference（备份）
      → 当天 R1（11-05 实测与已验证位姿差 33 mm，只作对比不参与计算）
```

---

## 5. 数据与运行产物

```text
runtime/environment/latest/model.json   环境模型（门禁要求 <2 h）
runtime/rvs_teaching/*.json             RVS 采集（T1/T2/T3）
runtime/slot_reference_verified.json    已验证槽位姿（插入权威）
runtime/pose_library.json               工件/插槽位姿库（fitness ≥0.9 才入库）
runtime/teaching_run_state.json         最后成功阶段（供 --resume）
runtime/debug_runs/<stamp>/             效率模式每次运行的完整归档
```

---

## 6. 尚未完成（诚实记录，2026-11-29）

```text
✗ 插入端到端自动完成待验证：四步插入链已对齐手摆 A1/B，真机尚待 A1/B 二选一与 KWR75 闭环
✓ J4 抱闸硬件已于 2026-11-29 修复完成，不再阻塞实机测试（仍保留停放回 j4_park_pose 习惯）
✗ 六维力传感器（KWR75）尚未完成实装后装入实验，十二月推进重力补偿 + 接触状态机 + 分段导纳
✓ 自研视觉测量链（工件 0.14–0.5 mm + 插槽角点锚定）与离线安全闸均已接通并通过 432 项单元测试
! 保护停止或手拖切换后统一走 rehang_after_manual.py --apply --accept-drift（不直接 --force 重挂）
```
