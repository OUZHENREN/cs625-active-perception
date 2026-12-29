# 仓库文档分工、写入边界与归档规范

> 本文件承接自 `AGENTS.md` 外移的文档治理细则，避免规则文件超过 18 KB 触发上下文截断。所有规则仍由 `scripts/check_docs.py` 强制校验。

## 1. 文档唯一归属表

| 文件 | 只放什么 | 不放什么 |
|---|---|---|
| `docs/README.md` | 唯一导航入口：当前状态、下次开工先看、目录结构、常用命令 | 具体事故经过、易过期的手工数量统计 |
| `docs/agent_memory.md` | 每次开工必读的当前权威值 + 硬规则 + 安全红线（≤300 行） | 调试流水、历史口径（归 `docs/agent_memory_history.md`） |
| `docs/TODO.md` | 当前周唯一待办入口（固定分组：`⚠️ 下一步就做 → 一..八 → 九、本周已完成`，禁追加式编号，不同步 Obsidian）；每周 `scripts/todo_week.py --rollover` 归档至 `docs/todos/` | 工作流水、口径冲突 |
| `docs/QUESTIONS.md` | 唯一口径冲突/歧义台账（`问题｜证据｜影响｜处置`）；每周 `scripts/question_week.py --rollover` 归档至 `docs/questions/` | 待办、工作流水 |
| `docs/manuals/2026-11-03_MANUAL_REAL_MACHINE_EXPERIENCE.md` | 可复用真机经验，编号永久占用：`症状 → 真因 → 确认命令 → 处置 → 预防` | 逐日流水、未查明真因的草稿 |
| `docs/manuals/debug/` | 看不到数据时的相机与 ROS 图速查命令 | 系统性经验 |
| `docs/worklogs/YYYY-MM/YYYY-MM-DD_<TYPE>_<TOPIC>.md` | 当天时间线（每节 `## HH:MM` 递增，跨零点 00:00–06:00 归开始那天），写完后用 `scripts/sync_worklog.sh` 镜像到 Obsidian | 长期规则 |
| `docs/plans/` | 专题/月度计划与权威规格（`YYYY-MM.md` 或 `YYYY-MM[-DD]_UPPER_TOPIC.md`） | 已完成事实流水 |
| `docs/decisions/ADR-NNN-*.md` | 架构与范围决策（背景、选项、结论、日期） | 详细实现代码 |
| `docs/reference/` | 小写 `snake_case.md` 技术参考（坐标系、位姿、安全闸、接口等） | 未核验猜想 |
| `docs/evidence/experiment_index.md` | 每次归档实验一行索引 | 详细分析 |
| `docs/archive/` | 历史只读存档（经所有者批准移入并附 `MANIFEST.md`） | 新开发内容 |

## 2. 自动写入与归档纪律

1. **事故闭环**：查明真因后在真机手册追加下一编号条目并更新索引表，同时记入当天工作日志。
2. **变更同步**：常量、安全限位、恢复步骤变化时，代码、单测、手册与 `agent_memory.md` 在同一提交里同步更新。
3. **归档审批**：把计划、日志、评审或设计文档移入 `docs/archive/` 或替代旧版，须列出源路径、目标路径、理由与影响范围并取得所有者明确同意。
4. **日志镜像与置顶星标分级**：保存工作日志后同轮执行 `scripts/sync_worklog.sh docs/worklogs/<YYYY-MM>/<file>.md [--stars 0|1|2|3]`（失败必报）；Obsidian 镜像统一按重要度前置星标（`⭐⭐⭐YYYY-MM-DD_中文标题.md` 里程碑 / `⭐⭐` 关键突破 / `⭐` 重要排障或标定 / 无星 普通日常），星标一律置于日期最前面方便分类速筛，仓内仍保持 ASCII 文件名。
5. **分支与提交**：唯一活跃分支为 `main`，直接提交并经 `.git/hooks/pre-commit`（`scripts/pre_commit_check.sh`）校验；`teaching-rvs-mode` 只读保留不再提交。
