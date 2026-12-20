# 工作日志：深度仓库重构与统一 MuJoCo / C++17 / HMI 六阶段落地

> 类型：WORKLOG｜日期：2026-12-20｜工作区：`/home/oy/projects/cs625-active-perception`（分支 `main`）｜硬件：纯离线/仿真，零真机运动

## 16:05 审计收口与六阶段总方案审批落盘

- 完成了对近十天（2026-12-10～12-19）提交与 65 项未提交脏改动的四路并行审计（论文口径、抓取/力控物理、NBV 架构、仓库结构与制度）并交叉核验关键源码。
- 定位核心根因：
  - `AGENTS.md` 达 32.1 KB 超出 24 KB 截断线导致安全红线被截断；
  - Gazebo 抓不起工件的三重硬伤（`shielding_module/model.sdf` 封死 D 型扶手空腔、手指 6-box AABB 抹平阶梯舌片、`sim_robot_description.py` 指力锁死 `±1 N`、`run_pick_and_place.py` `_sim_gripper("status")` 返 `None`）；
  - 力控与安全代码致命缺陷（`execute_assembly_chunks.py` 六维力卫士单帧误触与基线除 200 缩水、`scene_attach_workpiece.py` 62.5 mm 错位、`force_control_admittance.py` `-tool_z` 反向拔出、`force_admittance_stream.py` 时间基准死循环、`ft_sensor_node.py` 漏传 `raw_unit`、`ft_latency_probe.py` `NameError`）；
  - NBV 缺陷（`localization_quality_estimator.py` 缺 `tf2_geometry_msgs` 首帧崩溃、`nbv_algorithm.py` 无遮挡 3D 质点占位与周期 0 开环）。
- 经所有者逐项对齐并书面审批，将六阶段总方案落盘为 `docs/plans/2026-12-20_PLAN_MASTER_REFACTOR_MUJOCO_CPP_HMI.md`，同步创建唯一权威规格 `docs/plans/2026-12-20_SPEC_UNIFIED_MUJOCO_SIM_AND_REAL_TRANSFER.md`，启动阶段一执行。


## 16:18 阶段一收口：深度仓库治理与高危安全/力控漏洞清零

- **仓库瘦身与归档**：
  - 移除根目录 `.dsh-created-plugins/`、`.dsh-vision-toolkit/`（备份至 `/home/oy/.dsh/archived_from_cs625/2026-12-20/` 并写入 `.gitignore`），将 `.dsh/skills/*` 瘦身为无冗余常量的指针文件；
  - 归档 17 个零引用孤儿脚本至 `docs/archive/2026-12-20-scripts-orphan/`、3 份废弃配置至 `docs/archive/2026-12-20-deprecated-configs/`、2 份被取代 12-19 交接文档至 `docs/archive/2026-12-20-handoffs-superseded/`，均配齐 `MANIFEST.md`；
  - 7 个文献/Zotero 工具移入 `scripts/paper_tools/` 并同步更新相对路径与文档引用；
  - 从 `config/tasks/common.yaml` 拆分 235 行历史示教键至 `config/tasks/legacy_teaching.yaml`（保留 `teaching_slot_reference` 供 `check_slot_reference.py`）；
  - 新建 `docs/reference/doc_governance.md`，将 `AGENTS.md` 从 32.1 KB 精简至 10,440 bytes（10.2 KB），强化 `scripts/check_docs.py` 的 `AGENTS.md <= 18 KB` 与活文档断链校验。
- **高危安全与力控漏洞修复**：
  - 建立 `scripts/safety_limits.py` + `config/tasks/common.yaml:safety_limits` 单一真相源，6 份运动脚本统一读取；
  - 修复 `execute_assembly_chunks.py` 六维力保护 `any -> all(hold)` 与静态基线分母 `len(wrenches) -> len(tail)`；
  - 修复 `scene_attach_workpiece.py` 漏算 `tool0 -> my_end_effector_link` 62.5 mm 碰撞体偏移；
  - 按所有者 2026-12-20 裁定反转 `run_pick_and_place.py:reference_insert_chain()` 优先级：存在实时 `slot_origin` 测量时一律实时推导 `pre_insert/insert/straighten`，静态配置仅作无测量兜底；同时修复 sim 笛卡尔容差传参、过期默认回退与 `full_efficient.yaml` 补齐 `skip_environment_model: true`；
  - 修复 `ft_sensor_node.py` `raw_unit` 漏传并新增重力补偿，`ft_sensor_calibration.json` 统一 `cog_m == cog_sensor_m`，`ft_latency_probe.py` 补 `_tcp_lever_mm()` 与 `--out-csv`，`analyze_ft_latency.py` 支持负相关峰值，`force_control_admittance.py` 修正默认初始化、`+tool_z` 插入方向与 `DONE` 不退回，`force_admittance_stream.py` 修复时钟基准死循环并扣除空载重力静态基线，`force_control_rules.py` 支持旋转参考系盒检；
  - 清除 `src/cs625_bringup/config/cs625_task_scene.yaml` 4 项旧跨距键并对齐 `gripper_kg=6.409` / `camera_kg_placeholder=0.0` / `total_kg=16.259`。
- **验收**：`python3 -m pytest test/ -q` **638 passed**，`python3 test/contract_checks.py` **PASS**，`python3 scripts/check_docs.py` **0 problems**，`ft_latency_probe.py --dry-run` 与 `run_task.py --scope load --mode efficient --world sim --dry-run` 均通过。
