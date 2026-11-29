# 工作日志 2026-11-29：全仓离线安全加固与代码/文档清理

- **环境声明**：全程离线执行，**未使用 Gazebo、未使用真机、未发生任何真机运动（零真机运动）**。
- **硬件与界面边界确认（所有者 2026-11-29）**：J4 抱闸机械故障已修复，不再作为当前阻塞项；后续面板变更仅在效率模式页（`EfficiencyTab`）进行，示教模式（`SafeTab`、`scripts/teaching/*`）与六模式（`cs625_ui.py`、`src/cs625_rviz_panel/`）均已冻结。

---

## 11:30 Batch 1 — 运动安全闸、探针、效率面板与恢复脚本（commit `8471080`）

**改动物**：`docs/TODO.md`、`scripts/sync_command_position.py`、`scripts/execute_assembly_chunks.py`、`scripts/preflight_motion.py`、`scripts/ft_latency_probe.py`、`scripts/compliant_insert.py`、`scripts/cs625_panel.py`、`scripts/recover_driver_stack.sh`、`scripts/recover_control.sh`、`scripts/recover_control_full.sh`、`scripts/resume_task.sh`。

- **核心修改**：
  - `sync_command_position.py` 新增 `--hold-only` 且 `ports_up()` 强检 3 条反控端口（`50001/50003/50004`）；`execute_assembly_chunks.py` 合并 `SAFE_JOINT_LIMITS` 实时看门狗到执行等待循环并在超限时 `cancel_goal_async()`，删除死循环（907–922 行），修正尾部降速 `scaled_total` 计算顺序并切到 `--apply --hold-only`。
  - `ft_latency_probe.py` 按关节名索引重排，加入 `validate_probe_step()`、`math.radians(0.2)` 步长、持久化 `/joint_states` 订阅与 `preflight_motion.py` 四项门联动。
  - `compliant_insert.py` 新增按当前工具 `-Z` 退回函数 `compute_retreat_target()`，`safety_now` 在退避或 `communicate()` 前先取消 goal，接触降速改用 `--max-joint-speed`（由 `0.04` 阶梯降至 `0.015` rad/s）。
  - `cs625_panel.py` 仅在 `EfficiencyTab` 新增夹爪控制与交互确认、`--phases` 子集勾选逻辑，并设效率页为默认页、退出停止管线（不动冻结的 `SafeTab`）。
  - 恢复脚本族统一读取 `.cs625_local.env`、改用 `setsid` + `driver.pgid`、`--activate`、`ESTAB == 3`、`source_dev_env.sh --full` 与先停稳/对齐记忆再重挂顺序。
- **验证**：`pre_commit_check.sh` 全三联通过（`pytest`: `418 passed`、`check_docs.py` PASS、`contract_checks.py` PASS）；`cs625_panel.py --smoke` OK；`ft_latency_probe.py --dry-run` OK。

---

## 13:10 Batch 2 — 视觉配准、NBV 与插入链单一权威（commit `05821d5`）

**改动物**：`scripts/measure_object.py`、`scripts/coarse_pose.py`、`scripts/nbv_from_reference.py`、`scripts/run_pick_and_place.py`、`config/tasks/common.yaml`、`test/test_insert_chain_authority.py`、`scripts/model_environment.py`、`scripts/move_tcp_linear.py`、`scripts/view_scan.py`。

- **核心修改**：
  - `measure_object.py` 抽出 `aggregate_template_pose()` 修复均值类型错误，并将 `workpiece_prior.json` 写出限定在 `args.preset == "workpiece"`。
  - `coarse_pose.py` 在精修循环中提前计算 `overall` 再判定句柄，在 `solve_pose_multistart()` + `symmetry_check` 恢复 >45° 分支歧义 `ambiguous` 标记并用可写 `np.array(..., copy=True)`，`_coverage()` 中先对实测点云施以 `inv(transformation)`。
  - `nbv_from_reference.py` 抽出 `compute_translated_tcp()` 修复 `-` 变 `+` 导致的 592 mm 符号错误，增加 `current_tcp is None` 与 `0.25 m` 跳变门限。
  - 插入链：代码 `INSERT_TOOL_X_BACKOFF_M = 0.0`（取消隐式偏移），`config/tasks/common.yaml` 对齐四步链（`pre_insert`、`insert`、`insert_tcp`、`insert_q`/`insert_tcp_q` 水平转正，暂不动 `slot_origin` 待真机 A1/B 二选一定案），`test/test_insert_chain_authority.py` 同步断言。
  - `model_environment.py` 改为读取 `common.yaml` `slot_origin`；`move_tcp_linear.py` 优先读 `workpiece_latest.json`、`wait_for_service(10.0)`、拒绝 `fraction < 0.98` 并加 50 步循环上限。
  - `view_scan.py` 修复 `look_at()` 为右手系 `det=+1`、补正 `names` 六轴顺序、先过滤 `inside` 再做 `bin_px=4` 栅格化 z-buffer。
- **验证**：`pre_commit_check.sh` 通过（`419 passed`、`check_docs.py` PASS、`contract_checks.py` PASS）。

---

## 13:45 Batch 3 — 真实单元碰撞、分段工作空间与仿真口径（commit `a814a71`）

**改动物**：`scripts/apply_real_cell_scene.py`、`scripts/start_real_stack.sh`、`src/cs625_ap_description/urdf/cs625_camera_extension.xacro`、`src/cs625_bringup/config/cs625_active_perception.srdf`、`config/tasks/common.yaml`、`scripts/plan_pose_ik.py`、`scripts/plan_pose_once.py`、`scripts/move_tcp_linear.py`、`scripts/goto_slot_fine.py`、`scripts/sim_robot_description.py`、`src/cs625_bringup/config/sim_gz_bridge.yaml`、`src/cs625_ap_description/urdf/cs625_parallel_gripper.xacro`。

- **核心修改**：
  - `apply_real_cell_scene.py` 新增 `--table-margin-mm`，`start_real_stack.sh` 自动默认下发 `--include-tables --table-margin-mm 20`，将 `set_speed_slider.py` 后移至驱动起播后且健康时跳过 `sleep 45`。
  - 真机 URDF 仅在 `<xacro:unless value="${sim_ignition}">` 下恢复 `camera_link` 碰撞盒（`0.030 0.080 0.030`），SRDF 增加自碰撞豁免。
  - `common.yaml` 新增覆盖工件/插槽/停放三区的 `workspace_bounds.zones`；`plan_pose_ik.py` 增加 `canonicalize_joint_state()`、按关节名索引的 `acceptable()`、`zones` 校验与 8 点采样 `trajectory_ok()`；`plan_pose_once.py`/`move_tcp_linear.py` 接入 `zones`；`goto_slot_fine.py` 移除 `--allow-outside-tcp-box`。
  - 修复仿真 `tool0` 代理偏移 `0 0 0.100`、`sim_gz_bridge.yaml` 的 `camera_color_optical_frame` 及左侧夹爪手指 `command_interface`。
- **验证**：`pre_commit_check.sh` 通过（`419 passed`、`check_docs.py` PASS、`contract_checks.py` PASS）；XML 解析通过；`apply_real_cell_scene.py --include-tables --table-margin-mm 20 --dry-run` OK。

---

## 14:10 Batch 4 — 测试补齐、无损 TODO 工具、孤儿脚本归档与钩子（commit `95c5590`）

**改动物**：`scripts/todo_week.py`、`scripts/pre-commit.hook`、`.vscode/tasks.json`、`scripts/README.md`、8 个单测文件（含新增 `test/test_safety_audit_fixes.py`）、`git mv` 归档 14 个零调用脚本至 `docs/archive/2026-11-29-scripts-orphan/`。

- **核心修改**：`todo_week.py` 改为无损 `parse`/`render`（完整保留缩进续行与原始代码块）；`pre-commit.hook` 增补 `sh|json` 变更触发全检并重装至 `.git/hooks/pre-commit`；Task ⑤ 改用 `&&` 串接。
- **验证**：`pre_commit_check.sh` 通过（`432 passed`、`check_docs.py` PASS、`contract_checks.py` PASS）；`todo_week.py --show` 与往返测试 OK。

---

## 17:35 Batch 5 — 参考文档对齐、手册与检查脚本升级、论文大纲修订

- **`view_scan.py` 修复后 CAD 离线实测**（`src/cs625_simulation/assets/cs625_task/shielding_module/meshes/shielding_module.stl`，30,000 点，`az=[-30,0,30,60]` × `el=[25,45]`）：
  - `az=0, el=25`: `score=0.008`, `combo=['+x', '-y', '-z']`, `px={'-x': 11, '-y': 83, '-z': 640, '+x': 24, '+y': 2188, '+z': 130}`
  - `az=0, el=45`: `score=0.008`, `combo=['+x', '-y', '-z']`, `px={'-x': 17, '-y': 75, '-z': 648, '+x': 25, '+y': 2134, '+z': 230}`
  - `az=-30, el=25/45`: `0.006`/`0.005`；`az=30, el=25/45`: `0.006`/`0.006`；`az=60, el=45/25`: `0.005`/`0.004`。因替用件距外包络 `±x` 面 4 mm 点数稀疏，第 3.4 节正式表须在真机前用 `弹仓_装配导出.STL` 重跑。
- **架构与决策对齐**：新增 `docs/decisions/ADR-006-efficiency-mainline-and-single-authority.md`，同步更新 `docs/agent_memory.md`（254 行，≤300 行）、`docs/README.md` 与 `docs/reference/architecture_current.md`（效率单一主线、`EfficiencyTab`、冻结示教/六模式、J4 已于 2026-11-29 修复、12 包诚实现状）。
- **6 份参考文档纠错**：修正 `force_control_interface.md`（`startForceMode`、KWR75 `0.09 N·m` 精度）、`insertion_craft_to_force_control.md`（`M_y` 转正力矩、空气间隙 0 力、清理失效 TODO 引用）、`2026-11-23_ELITE_CS625_MANUAL_SPEC.md`（Modified/Craig DH、J4 已修）、`simulation.md`（历史基准注解与 `camera_link` 恢复记录）、`frames_and_topics.md`（真实 TF 分叉与 `launch_sensor_adapter:=false`）、`slot_measurement_verdict.md`（区分同会话 0.07 mm 与跨天 3.4 mm 漂移，候选位姿对齐 A1/B）。
- **经验手册修复**（`docs/manuals/2026-11-03_MANUAL_REAL_MACHINE_EXPERIENCE.md`）：闭合第 29 条未闭合代码块；将第 74 条调回第 75 条前；索引 71–87 行升序重排；修正第 72/85 条错引并记录 J4 已于 2026-11-29 修复；更新开工清单第 9 项为 `rehang_after_manual.py --apply --accept-drift`；在第 4/28/31/34/41/46/58/86 条末尾追加取代指针。
- **检查器与大纲**：升级 `scripts/check_docs.py`（手册严格递增、代码围栏闭合、防 `agent_memory` 超 300 行及与 `execute_assembly_chunks.py`/`set_speed_slider.py` 常量交叉核对、工作日志跨零点兼容与 `APPEND_STYLE_GROUP` `[a-zA-Z]`），运行输出 `ALL DOC CHECKS PASSED`；新建 `docs/plans/2026-11-29_THESIS_OUTLINE_V2_REVISED.md`（保留 `2026-11-26_THESIS_OUTLINE_V2.md` 不动）；更新 `docs/TODO.md` 将本轮清理项勾选 `[x]`。
- **仍存限制**：Batch 1–4 对真机驱动、MoveIt、KWR75 物理延迟和插装闭环的逻辑仅完成离线单测与 `--dry-run` / `--smoke` 校验；`A1`/`B` 二选一、KWR75 法兰后手眼重标定、`ft_latency_probe.py` 实测及 `弹仓_装配导出.STL` 重跑均需在后续上真机窗口完成。

## 20:26 反向审计修复（`056f863`）与全章节文献/大纲补齐

- **触发**：所有者要求排查今日各批次工作是否存在逻辑错误或遗漏细节，并确认论文大纲每一章节均有真实学位论文/期刊页面支撑，将缺失 T2 文献精读补入 Zotero 与 `docs/literature/notes/`。
- **Stage 1（已提交 `056f863`，23 个文件）**：
  - 修复代码与脚本安全缺陷：`cs625_panel.py`（仅 `EfficiencyTab`：空选回落全量 `--phases` 兜底与夹爪并发锁）、`ft_latency_probe.py`（每轮探测重置起始时间）、`recover_driver_stack.sh`（ESTAB 端口精确匹配、`activated=1` 状态门控及重载 `apply_real_cell_scene.py`）、`compliant_insert.py`（二次超时保护及废弃 `--time-scale`）、`move_tcp_linear.py`（纯旋转轨迹检测 `fraction < 0.98`）、`recover_control*.sh`（校验服务返回 `success`）、`plan_pose_ik.py` / `plan_pose_once.py`（工作空间校验闭锁 fail-closed）、`todo_week.py`（修复 `**本周**` 与 `---` 次序）、`check_docs.py`（跨午夜时间回卷、精确常量匹配与浮点正则修复），并于 `test/test_safety_audit_fixes.py` 新增 4 条单测。
  - 统一文档口径：同步修正 `ADR-006`、`agent_memory.md`、`architecture_current.md`、`frames_and_topics.md`、`simulation.md`、`insertion_craft_to_force_control.md`、`2026-11-23_ELITE_CS625_MANUAL_SPEC.md`、`docs/README.md`、`observation_poses_recorded.yaml`、`2026-11-03_MANUAL_REAL_MACHINE_EXPERIENCE.md` 及 `docs/TODO.md`。
  - Stage 1 校验：`pre_commit_check.sh` 输出 `436 passed in 16.07s`，`check_docs.py` `ALL DOC CHECKS PASSED`，`contract_checks.py` 通过。
- **Stage 2（全章节文献支撑 + 第四章重构 + 大纲修复）**：
  - 使用 `pymupdf` 从本地 Zotero PDF 抽取全文，新增 **10 篇 T1 全文精读**（每条 `[原文证据] p.X` 均经 PDF 原文核验）：`ELN57VBQ`（王通 2019，复合孔装配）、`T5UBQKXC`（Burusa 2024 ICRA，梯度局部 NBV）、`LMP8ZKRH`（Ramanagopal 2018 T-ASE，主动视觉运动规划）、`38GH7XHZ`（Dai 2022 ECCV，高反光深度恢复）、`XC9T2JMS`（Bayro-Corrochano 2000 JMIV，马达代数手眼标定）、`UMG97GT5`（Xu 2019 Sensors，RGB-D 分割配准）、`XSM2KUHX`（李锦 2025 齐鲁工大，模糊变导纳）、`EPYYZ7Y8`（Chen 2026 RA-L，视触导纳动态插孔）、`P7YA6Z4D`（Bonanno 2004 SPIE，NIF LRU）、`H6NUD24B`（刘小波 2017，NIF 放大器装校）。核实 `RGPQ2B72`（Goswami & Peshkin 1991）为无文本层扫描件，仅标注需 OCR 并以 `EPYYZ7Y8` 等替代支撑。
  - 新增外部缺失权威引用清单 `docs/literature/2026-11-29_missing_refs_to_zotero.ris`（24 条 DOI 核验条目，覆盖 Whitney 1982、Sturges 1996、Gelfand 2003、Censi 2007、Zhang 2016、Zeng 2020、Kronander 2016、Johannink 2019、Daniilidis 1999、Rusinkiewicz 2001、Vahrenkamp 2015、Macenski 2022 及 ISO/MSA/GUM 规范等）。
  - 更新 `scripts/citation_matrix.py` 与 `scripts/outline_inject_refs.py`，重新生成 `NOTES_INDEX.md`（103 篇精读）与 `CITATION_MATRIX.md`（覆盖第 1–6 章共 25 节、103 篇精读，当前唯一本地全文缺口为 `3.6` 重复测量 R&R/MSA，已由 `.ris` 补单）。
  - 按「方案 1（精密插装误差传递建模与装配可行性分析）」重构 `docs/plans/2026-11-29_THESIS_OUTLINE_V2_REVISED.md` 第 4 章并恢复完整 6 章及实验设计（`A1/A2/A3 + B`、`3.4`、`3.6`、`5.3`–`5.5`），回注 25 节引用附录。
  - 导出 Zotero 笔记清单元数据：`python3 scripts/zotero_import_notes.py --db "/mnt/g/我的云端硬盘/Zotero/zotero.sqlite" --emit-manifest`（103 条，同步写入 Windows Temp；因 `/mnt/g/` 挂载盘 `shutil.copy2` 权限限制未直接修改 sqlite，改由用户在 Zotero GUI 内运行 `scripts/zotero_import.js` 安全导入）。
- **执行模式声明**：本轮全部为离线静态核查、文献抽取与文档/代码修订，**未连接真机，未启动 Gazebo，零真机运动**。

## 21:14 DOI 勘误、OA 全文补齐、I2 离线光线投射评分器与收尾推送准备

- **触发**：所有者确认 Zotero 两步导入完成，要求推进第 1 项（TODO 收尾与推送远端）与第 2 项（OA PDF 补充、I2 离线评分器、提示词 v3 与降级门槛收敛），真机项（第 3 项）明日推进。
- **DOI 勘误与 8 篇新增精读（`110` 篇 T1 + `1` 篇 arXiv OA 笔记）**：
  - 核实 `9ZH947GV`（向量喷管多目视觉测量 MSA）实为 MDPI *Sensors* 2026, 26(1):93，DOI 为 `10.3390/s26010093`，勘误 `.ris`、`2026-11-29_THESIS_OUTLINE_V2_REVISED.md` 并于 `scripts/zotero_attach_pdfs.js` 自动修正 Zotero 字段。
  - 逐页视觉直读 6 页扫描 PDF `RGPQ2B72`（Goswami & Peshkin 1991）写出 T1 精读；通过官方公开仓储合法下载并通过 `pymupdf` 文本校验 `6` 篇对应已有 Zotero key 的 OA 全文（`BX9DBMSU` 134p GUM、`RKJM3H62` 90p GUM-S1、`UNK2TDF7` 8p Gelfand 2003、`UVEEZPPI` 8p Zhang 2016、`ELBAAQL9` 8p Johannink 2019、`YGB62J3X` 13p Macenski 2022）及 33 页 `arXiv:2501.18037`（Lashkari & Chenouri 2025 自动化测量系统 MSA 统计推断），分别写出原文页码核验精读笔记；同步增补 `arXiv:2501.18037` 至 `.ris`（总计 25 条）。诚实记录 `9ZH947GV`（MDPI）与 `VQEIKP4Q`（Springer/SciOpen）因反爬返回 `curl_rc=22`/HTML 拦截未强行绕过、已清除无效下载；当前 `NOTES_INDEX.md` 共 `110` 篇、`CITATION_MATRIX.md` 覆盖 25 节、Windows Temp 已导出 `110` 条笔记清单与 `6+1` 份 OA PDF（`scripts/zotero_attach_pdfs.js` 待 Zotero Run JavaScript 一键挂接）。
- **I2 局部视角离线光线投射评分器（零真机）**：
  - 新增 `scripts/local_view_optimizer.py` 与 `test/test_local_view_optimizer.py`（6 项单测 `6 passed in 1.17s`）：基于 Open3D `RaycastingScene`、归一化 6D 点到面 ICP 信息矩阵 $\lambda_{\min}(J^T J)$ + $\log\det$、结构光正垂高光（`<12°`）惩罚、`move_cost` 与 `workspace_bounds.zones` 硬边界检查，默认使用 `弹仓_装配导出.STL` 并在缺失时回落 `shielding_module.stl`。
  - 实跑全站位离线基准 `python3 scripts/local_view_optimizer.py --all-stations --out /tmp/local_view_bench.json`（11 个 `validated: true` 站位）：旧试拍 `0@20261119` 可见面积最高（`26.4%`）但名义 `λmin` 仅 `3.052`（最低），验证了面积打分失效；局部优化后 `0@20261120` `λmin` 从 `4.959` 升至 `6.036`、`+23@20261120` 从 `4.722` 升至 `5.848`、`+27@20261120` 从 `5.459` 升至 `6.308`，`-44@20261120` 与 `0@20261119` 分别按工作空间边界拒绝 1 个和 2 个越界候选。
- **提示词 v3 与大纲/TODO 收敛**：
  - 新增 `docs/literature/templates/2026-11-29_PAPER_READING_PROMPT_V3.md` 并镜像至 Obsidian `精密光学模块_论文阅读提示词_v3.md`（保留 `v2` 原件）；更新 `PAPER_NOTE_TEMPLATE.md`；在 `2026-11-29_THESIS_OUTLINE_V2_REVISED.md` 明确写入手眼 2 解法、KWR75 法兰 `>6 周` 未到位触发第 5 章降级及 ANSYS 选做三项收敛；更新 `docs/TODO.md` 对应完成状态（不执行 `--rollover`）。
- **执行模式声明**：本轮全程离线执行，**未连接真机，未启动 Gazebo，零真机运动**。


