# 2026-12-19 DSH 社区插件筛选与安装（文章《DeepSeek Harness 最实用的 8个神级插件来了！》）

## 11:40 读文章 + 逐个核对 npm 包真实性

文章链接：https://mp.weixin.qq.com/s/MLmF6V7Uqz83rEmOpAji8g
（微信直连返回验证页；用移动端 UA 抓取正文成功，正文 6.3 KB）

文章列了 8 款工具。逐个在 npm 上核对存在性、版本、下载量与 dsh 兼容声明：

| 文章名称 | npm 包 | 版本 | 周下载 | dsh 兼容 | 结论 |
|---|---|---|---|---|---|
| 插件市场 | `dshmarket` | 1.88.5 | 433k | peer 允许 0.3 系 | ✅ 安装 |
| 开发工作台侧边栏 | `dsh-better-sidebar` | 0.35.1 | 126k | engines `>=0.3.0-rc.1 <0.4.0` | ✅ 安装 |
| Token 诊断 | `dsh-context` | 0.97.0 | 185k | 明示支持 0.3.0-rc.2 | ✅ 安装 |
| 上下文压缩 | `billion-context` | 0.1.219 | 402k | 无声明；patch 会**接管核心压缩**（compaction-basic auto:false、禁用 /compact） | ⚠️ 未装，风险高 |
| 长期记忆 | `dsh-mnemon` | 0.5.72 | 56k | engines `>=0.3.0-alpha.1 <0.4.0` | 可选，未装 |
| 视觉工具包 | `@anionex/dsh-vision-toolkit` | 0.1.55 | 3.2k | peer 明示 0.3.0-rc.2 | 可选，需配视觉模型凭据 |
| IM 机器人 | `@xmanrui/dsh-im` | 5.14.1 | 42k | `dsh.compatibility` 只列到 0.2.3-alpha.3 | ⛔ 与 0.3.0-rc.2 不匹配 |
| 歸藏设计 | `dsh-guizang-design` | 0.1.4 | 4.3k | engines `<0.3.0` | ⛔ 与 0.3 不兼容 |
| 手机客户端 dsh-Go | GitHub Releases（非插件） | — | — | — | 跳过（不是插件） |
| 远程接入 | `ds-harness-remote` | 0.6.11 | 54k | 面向 desktop profile | 暂不需要 |
| 图片生成 | `dsh-image-gen` | 0.13.0 | 32k | 需图片模型 API/ComfyUI | 暂不需要 |

**关键判断**：`billion-context` 虽然下载量最高，但它的 bundle patch 会改 `compaction-basic`（auto:false）
并 `disabled: true` 掉 `command-compact`，属于接管核心压缩链路；当前优先稳定性，未安装。

## 11:42 安装（plugin_manager install_bundle，热应用）

```
plugin_manager install_bundle target=dshmarket            → 1.88.4，application=applied
plugin_manager install_bundle target=dsh-context          → 0.97.0，application=applied
plugin_manager install_bundle target=dsh-better-sidebar   → 0.35.1，application=applied
```
- profile `dsh.profile.bundles` 末尾已自动追加三个包；依赖写入 `^版本`；
- 运行中实例已热挂载：`cordis_inspect Config` 能看到 `include:dsh-market`、`include:dsh-context`、`include:better-sidebar`；
- 浏览器端需硬刷新（Ctrl+Shift+R）加载新的 client bundle。

**冷启动验证**（3099 临时实例，新运行时 Node 24.24.0 / dsh 0.3.0-rc.2）：
`skipping profile bundle` = 0，`disabling profile plugin row` = 0，服务正常监听并打印 token。

**备份**：安装前 profile 清单存于 `/tmp/web-package.before-plugins.json`（如需回滚）。

## 11:48 追加 dsh-mnemon（长期记忆）

**兼容性判定依据（读 dsh-app-boot 源码确认，不是猜）**：
`evaluatePluginCompatibility` → `unmetRequirements`：**package.json 有 `engines.dsh` 时，只用它判定，
peerDependencies 全部忽略**。dsh-mnemon 的 `engines.dsh = >=0.2.0-rc.2 <0.2.1-0 || >=0.2.1-rc.1 <0.3.0-0
|| >=0.3.0-alpha.1 <0.4.0-0`，对 0.3.0-rc.2 成立；其 peer 里的 0.2.x 范围因此不参与判定。

安装：`plugin_manager install_bundle target=dsh-mnemon` → **0.5.71**，`application=applied`；
profile `dsh.profile.bundles` 末尾追加 `dsh-mnemon`；`cordis_inspect Config` 可见 `include:mnemon`。

冷启动验证（3099 临时实例，dsh 0.3.0-rc.2 / Node 24.24.0）：
`skipping profile bundle` = 0、`disabling profile plugin row` = 0，服务正常监听并打印 token。
浏览器端需再 Ctrl+Shift+R 硬刷新才会出现「回合记忆栏」等界面。

**备注**：pnpm 安装时提示 peers 未满足（它的 peer 仍是 0.2.x 口径），但按上面的判定规则不影响加载；
profile 里 `@deepseek-ai/dsh-typert-protocol` 仍是 0.2.2-rc.5（原有，非本次引入），冷启动无异常。
备份：`/tmp/web-package.before-mnemon.json`。

## 11:51 MNEMON CLI 与运行状态

- 安装 `@mnemon-dev/mnemon@0.2.15`（全局，Node 24.24.0）：`mnemon_status.commandFound` 由 false → true；
- `mnemon_runtime_memory` 实测写入成功（target=memory，receipt=committed），运行时记忆可用；
- `mnemon_status` 仍显示 `memorySpaces.total=0`、`providers=[]`：本地 Mnemon Native Provider 未注册。
  本会话的 View 不开放 `memory-spaces/manage-spaces`，`mnemon_memory_body_create` 被拒
  （`memory View Route call budget is exhausted` / 能力未提供）。
- 结论：**记忆空间（跨会话长期证据）需要在 Plugins → dsh-mnemon 页面新建并激活**（页面在硬刷新后出现）；
  若页面仍不显示 Provider，需要重启一次 DSH 让 Provider 在激活时注册。运行时记忆（USER.md/MEMORY.md）不受影响。

## 12:00 加装 vision-toolkit / ds-harness-remote，并接通视觉模型与记忆空间

**安装（plugin_manager install_bundle，均热应用）**
- `@anionex/dsh-vision-toolkit` **0.1.55**（peer 明示支持 0.3.0-rc.2）
- `ds-harness-remote` **0.6.11**（远程接入；日志提示 `ACCOUNT_AUTH_REQUIRED`，需在 Remote 设置/客户端授权后才能用）
- `@deepseek-ai/dsh-session-auto-resume`：上一轮卡片已启用，profile bundles 已含（官方包，从安装目录解析）

**视觉模型选择（实测对比）**
- 插件内置免费服务 `https://vision.anionex.me/v1` + `gemini-3.7-flash`：本机请求返回 **502**，不可用；
- 本机已有 `xiaohongshu-dots`（`dots3-note-prev`，支持图片，OpenAI 兼容）：直接调用 200，识图正常。
- 决定：`~/.dsh/profiles/web/cordis.patch.yml` 增加 `vision-toolkit` 配置：
  `baseUrl=https://note3-prev-api.askdiandian.com/v1`、`credential=XIAOHONGSHU_DOTS_API_KEY`、
  `model=dots3-note-prev`、`protocol=openai`、`language=zh`。
- 端到端验证：`vision_toolkit_activate` 后 `vision_glance` 对一张 800×900 截图返回
  “模型目录设置界面……可见模型名称 dots3-note-prev（点点）”，与实际一致。

**记忆空间**
`mnemon_memory_body_create` 创建「CS625 项目记忆」（id=default），`mnemon_memory_body_update active=true`；
`mnemon_status` 现为 total=1 / active=1 / healthy=1，库大小 94 KB。

**冷启动终验**（3099 临时实例）：`skipping profile bundle` = 0、`disabling profile plugin row` = 0，
日志无 error/failed，服务正常监听。

**备份**：`/tmp/web-package.before-mnemon.json`、`/tmp/web-cordis.before-vision.yml`。

## 12:05 建项目技能 cs625-robot-debug（模型侧调试剧本）

按所有者同意，新建项目级技能：`.dsh/skills/cs625-robot-debug/SKILL.md`（目录包 + YAML frontmatter，
项目根 `.git` 下的 `.dsh/skills` 是 skill-filesystem 的首选扫描根，rank 100，改动即时进目录，无需重启）。

内容只写"已验证的命令与判读"，不新增流程：
1. 环境入口（`source scripts/source_dev_env.sh --full`，相机 underlay 顺序）；
2. 60 秒体检（节点、control_health、safety_mode=1 / robot_mode=7、points publisher>0、status fresh、TF base_link→camera_depth_optical_frame）；
3. 验证阶梯（pytest → check_docs → teaching_debug --dry-run → run_task --dry-run/--plan-only → sim → real；退出码 2 = 门禁拒绝）；
4. 日志与产物路径；5. 常见症状→先查什么；6. 安全红线；7. 工作方式与先确认规则。

验证：写入后技能目录即时刷新，会话技能目录已出现 `cs625-robot-debug`。

## 12:07 关于"反重力（Antigravity）端"

- 系统里确实有：`/home/oy/.gemini/bin/agy` 正在运行
  `agy --hub --hub-port=46641 --app_data_dir=antigravity --add-dir=/home/oy/projects/cs625-active-perception …`；
- `ds-harness-remote` 日志：`Pi/Claude ACP communication failed (BINARY_UNAVAILABLE)`，但 **`Antigravity ACP ready`**；
- 结论：Antigravity 可作为 ACP 目标被远程插件识别；但**远程访问需先在 Remote 侧栏登录账号**
  （日志 `ACCOUNT_AUTH_REQUIRED`），它是"远程打开 Antigravity 工作区"的通道，不是给本会话当模型/子代理用。

## 12:13 用 cs625-robot-debug 技能做只读体检（真机未动）

`source scripts/source_dev_env.sh --full` 正常（Jazzy → 厂商 underlay → 本仓库 overlay → elite sdk）。

| 检查项 | 实测 | 判读 |
|---|---|---|
| 关键节点 | `/cs625_sensor_adapter`、`/move_group` 在；**无 `/eli_ros2_control_node`** | 驱动栈没起 |
| `control_health.py` | sockets=False、controller=False、joint_states=True、robot_program=True；arm_controller=unknown | 控制器未激活（管理器不在） |
| `/io_and_status_controller/safety_mode` | 话题不存在 | 驱动未运行，无法确认 safety_mode=1 |
| `/io_and_status_controller/robot_mode` | 话题不存在 | 同上 |
| `/sensors/camera/points` | Publisher count = **6** | 相机链路正常 |
| `/sensors/camera/status` | connected=true、fresh=true、received_count=1852 | 新鲜可用 |
| TF `base_link → camera_depth_optical_frame` | Translation [0.326, 0.098, 0.513] m；RPY [-110.9°, -0.4°, -38.6°] | TF 链存在 |

结论：**MoveIt + 感知适配器 + 相机在；机器人驱动没起，当前不准动臂**。要动真机先跑任务 ①（开工·真机），
且需要所有者在场；本次只读，没有任何运动。

## 12:15 启用官方 inspector-profile（并修掉一次版本错装）

- 先误用 `install_bundle`：它给 profile 装了 **0.2.1-alpha.1** 的副本（官方 bundle 由安装目录提供 0.3.0-rc.2），
  `restartReason=package-moved`；
- 纠正：`dsh plugin --profile web remove @deepseek-ai/dsh-experimental-inspector-profile` 删掉 profile 副本，
  再 `plugin_manager set_bundle enabled=true` 从**安装目录的 0.3.0-rc.2** 启用；
- 现状：deps 无 inspector 副本，bundles 末尾含它；冷启动 3099：`skipping`=0、`disabling`=0；会话技能目录新增 `inspector-trace`；
- 使用：浏览器硬刷新后出现 Session log / Statistics / Slots 等开发工具页。

## 12:32 手机远程模式排查 + 记忆空间实测

**Remote（B 方案）现状**：`ds-harness-remote` 已加载；本机到 https://dsh.r2049.cn 可达（http 200）；
但 `[ds-harness-remote] ACCOUNT_AUTH_REQUIRED / credentials_missing`，`remote_list_hosts` 报
`REMOTE_DISCOVERY_FAILED` → **电脑端还没登录 Remote**，所以手机切远程也连不上。
下一步需所有者本人在电脑侧栏 Remote 登录（浏览器授权），再让手机用同一账号切"远程主机"。

**记忆空间实测**（回应"好像没用"）：
- `mnemon_status`：space 1 / active 1 / healthy 1，insights **0** —— 空间是空的，不是坏了；
- 写入一条真实决策并 `mnemon_recall` 命中：
  “本机 DSH 运行时固定为 Node v24.24.0 + dsh 0.3.0-rc.2；升级需同时重装全局包、改 CS625_DSH_VERSION、
  同步 LSP bundle 依赖与 pyright 路径。” → recall 返回同一 id；
- 提示 `unembedded`：未配 embedding 服务，语义向量缺失，关键词/图谱/最近仍可召回；
- 另把"手机端用远程模式"写入 USER.md（用户偏好）。

## 12:50 远程模式已连通 + 记忆改成"空闲自动整理"

**Remote**：电脑端登录后，日志出现连续 `host rpc ok`（session/list、session/follow、settings/describe、
pluginManager/listBundles、models/catalog、skills/list…），`host/trusted-peers.json` 12:41 更新，
说明手机客户端已经连到本机 DSH 并正常取会话/模型/技能；12:47 有一条 peer disconnected（手机端退出/切后台），属正常。
`remote_list_hosts` 返回空是"没有其他远程主机可发现"，不代表没连上。

**记忆写入模式（B）**：读源码确认 mnemon 的 `writebackMode` 只有 **guided / off**，没有 literal 的"自动"；
真正的自动行为是 **空闲审查（idleReview）**：会话空闲时由任务 Agent 整理并写入。
之前它被暂停的原因：**Agent Teams 工具在役时 `idleReview.agentTeams=pause` 会暂停审查**。
已在 profile patch 增加 `- id: mnemon` 覆盖：
`lifecycleEnabled: true`、`confirmWrites: false`、`idleReview: {enabled: true, silent: true, agentTeams: scoped}`。
验证：`dsh --profile web --dump-config` 能看到该段；`mnemon_status.idleReviewAccess` 由 `unchecked` → **available**；
记忆空间 1 个 active，已有 1 条（DSH 运行时决策），`oplog_count=5`。

**遗留**：embedding 未配置（写入回执里 `unembedded`），语义相似检索弱；关键词/实体/图关系正常。

## 13:40 视觉切免费多模态 + ROS MCP 修复 + CS625 Robot 预设

**视觉**：AIHUBMIX Key 可用（`/v1/models` 200），但付费 `gemini-3.7-flash` 报 403 余额不足；
改为免费 `xiaomi-mimo-v2.6-flash-free`（`https://api.inferera.com/v1`，凭据名 `AIHUBMIX_API_KEY`，
Key 只存 `~/.dsh/.credentials.yaml`，权限 600）。实测 `vision_glance` 自报"我是小米的MiMo"，配置已热生效。
付费 3.7-flash 留作必要时的临时切换。

**ROS MCP**：`rde_mcp_ros2/server.py` 的 `list_topics/list_services/list_actions` 把
`"-t" if show_types else ""` 直接塞进 argv，空字符串导致 `ros2` argparse 失败。
改为按条件 append；重启 MCP guard 子进程（旧 79280/79307 → 新 1411759/1411792）后，
`mcp__ros__list_topics` 正常返回 48 个话题（含 `/sensors/camera/points`、`/tf`）。

**预设**：新建 bundle `@local/dsh-cs625-preset`（`~/dsh-plugins/dsh-cs625-preset`），
声明 presets：`id=cs625`、名称 `CS625 Robot`、24 个 plugins（standard 同构 + persona 写项目规则：
先确认/安全红线/每轮四样）。`plugin_manager install_bundle` applied；临时 3099 启动无 preset 错误。
**不改项目仓库、AGENTS.md、agent_memory**；只进 DSH profile，现有会话不受影响。

## 13:44 gemini-3.7-flash 充值后复测

同一 Key、同一接口 `https://api.inferera.com/v1/chat/completions`，带图请求返回 **HTTP 200**，
图片内容识别正常；但响应体 `model` 字段为 **`gemini-3.8-flash`**（上游把 3.7 的请求路由/升级到了 3.8，
名称与计费口径需以控制台为准）。默认视觉仍保持免费的 `xiaomi-mimo-v2.6-flash-free`，付费模型按需临时切换。

## 13:50 第二个技能 cs625-real-run + 调试技能补 MCP 通道

- `cs625-robot-debug` 第 2 节加了"通道优先"：只读查询优先 ROS MCP（get_nodes/list_topics/get_topic_info/
  echo_topic/get_parameter/list_services），管道过滤/launch/脚本才用 shell；注明 2026-12-19 已修 list 系列空参数 bug。
- 新建 `.dsh/skills/cs625-real-run/SKILL.md`：开工四门（health + safety=1 + robot=7 + 相机 fresh）、
  环境模型门禁（>1mm/0.5°、>3mm/1°、<20k、2h → 退出码 2）、dry-run→plan-only→real 阶梯、
  速度/接触红线（0.10 rad/s、0.44 rad/plan）、汇报节奏、收尾归档与实验索引、失败判读表。
- 技能目录即时刷新，会话技能列表已出现 `cs625-real-run`；两条技能均为纯文本，不改代码。

## 13:55 第三个技能 cs625-experiment（实验数据剧本）

新建 `.dsh/skills/cs625-experiment/SKILL.md`，按仓库真实路径/命令写：
- 原始 `runtime/experiments/<id>/`、归档 `~/cs625_experiment_archive/<id>/`、索引 `docs/evidence/experiment_index.md`；
- 录制器 `scripts/experiment_recorder.py status|start|stop|set-phase`；
- 归档 `scripts/archive_experiment.py --run-dir ... [--dry-run]`（自动追加索引行，不删数据）；
- 指标读法：`summary.md`（结果码/时长/TCP 行程/最大速度/力矩/阶段时长）+ `timeseries.csv` 列定义
  （joint_pos/vel/effort、tcp pose、fx..tz、phase）；缺失通道写「未采集」不写 0；
- 研究对比：`python3 -m cs625_experiment_tools.paired_experiment --help`、`p4_matrix_summary --help`；
- 汇报固定格式与收尾要求。技能目录即时刷新，已出现在会话列表。

## 14:05 状态页加"六维力 + 夹爪"（原页修改，不新建副本）

- 修改已安装页面插件 `~/.dsh/profiles/web/created-plugins/d42e47c6…`：
  `status_probe.py` 增加 `/ft_sensor/wrench`（WrenchStamped）订阅，输出 |F|/|T|/各轴/年龄/发布者；
  增加夹爪段：`/joint_states` 的 `gripper_*_finger_joint` 位移（仅 `gripper_actuated=true` 时存在）
  与 `/script_sender/script_command` 命令通道（node + publisher 数）。
- `client.js` 增加"六维力传感器 / 夹爪"两节与中英文案；`node --check` 通过，`py_compile` 通过。
- 重启 `status_probe.py`（旧 1426137 → 新 1432577，host 插件自动拉起）；单独运行确认快照含 `ft`/`gripper` 字段。
- 现状：仿真控制器已停（`ros2 control list_controllers` = No controllers loaded），所以 FT 当前无发布者、
  夹爪无反馈；真机夹爪本身只有脚本命令通道，没有电流/温度/堵转反馈（数据源不存在，不臆造）。

## 14:10 L2 只读诊断工具 scripts/diagnose_robot.py

新增 `scripts/diagnose_robot.py`（只读）：`snapshot`（节点/关键话题/joint_states/FT/TF 汇总）、
`tf <parent> <child>`（四元数+RPY）、`hz <topic>`（窗口频率/发布者/最后时刻）、`bag <path>`（`ros2 bag info`）。
只订阅与查图，不发布、不调控制器、不启动节点。附 `test/test_diagnose_robot.py`（3 个纯函数/参数测试）。

实测（仿真在跑）：`snapshot` 显示 `/sensors/camera/points` 3 发布者、`/ft_sensor/wrench` 5 发布者且
|F|=61.32 N / |T|=3.64 N·m / 422 Hz；TF `base_link→camera_depth_optical_frame` =
[0.3261, 0.0984, 0.5133] m, RPY [-110.9, -0.4, -38.6]°；`hz /joint_states` 38.5 Hz。
`tf base_link tool0` 当时不可用（该帧未发布），脚本按"数据"报告而不崩溃。

## 14:18 状态页 v2：FT 近 60 s 曲线 + 最近 3 次实验

- `status_probe.py`：`_on_ft` 按 0.5 s 降采样维护 60 s 环形历史（force_n/torque_nm），快照新增 `ft.history`；
  新增 `read_recent_experiments()` 解析 `docs/evidence/experiment_index.md` 最后 3 行，快照新增 `experiments`。
- `client.js`：六维力节内用 SVG polyline 画近 60 s |F| 趋势（含 min–max 标注）；新增「最近 3 次实验」节。
- 验证：`py_compile`/`node --check` 通过；探针重启（1432577 → 1439838）；
  单独运行快照 `experiments` = 3 条（20261219_132711 / 132327 / 130716，均 ok）。
  当前 FT 历史点数为 0，是仿真又停下、`/ft_sensor/wrench` 暂无新帧所致；有负载时会自动累积。
