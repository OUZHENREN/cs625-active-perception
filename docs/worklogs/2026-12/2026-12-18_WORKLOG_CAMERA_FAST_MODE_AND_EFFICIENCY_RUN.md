# 2026-12-18 工作日志：相机 fast 档换档修复、效率模式复跑

日期：2026-12-18（周五）｜真机：Elite CS625 + KWR75 + Percipio PS800-E1

## 11:05 换档"连开三次"定位：候选顺序错，已改为 1 次

**实测数字**（本次机器，网线直连）：
- 带 depth（含注册+点云）任意分辨率 → **≈1.0 fps**（modeling 0.997、640x480+depth 0.994）；
- 只开 color 640x480 → **23.5–25.1 fps**；
- 320x240 → 设备拒绝：`Unsupported Texture stream resolution: 320x240`。

**原因**：`FAST_CANDIDATES` 原顺序是 ①640x480 color+depth（1 fps，低于 `FAST_MIN_FPS=10` 被拒）
②320x240（设备不支持）③640x480 彩色单流（通过）。所以每次换档固定白跑两次。

**修复**：候选重排为 ①彩色单流 ②640x480 color+depth，删除 320x240。
**验证**：`camera_mode.py fast` → `candidate 1/2` 直接 `color_fps=25.09`，
`runtime/camera_switches.log` 只增 **1** 行；`modeling` 恢复同样 1 行。

**说明**：昨天"没彻底解决"的部分正是这条——当时只加了换档审计（能查原因），
没有改候选顺序（少重启）。今天补上。

## 11:10 手册 §94

症状/真因/确认命令/处置/预防 已按编号写入真机手册，索引表同步补行。

## 11:42 效率模式第二次跑到 lift 失败：真因是载荷档没切过去（不是规划）

阶段：`grasp True 96.7s` / `grip True 19.2s`（52 mm）/ **`lift False 70.9s`**，
`plan_secs 0.05`、`exec_secs 23.98` → 规划没问题，是**执行被力矩保护拦下**：

```
chunk executor failed (rc=20): EFFORT_LIMIT: 连续 3 次采样 Σ|effort| [25.2, 25.2, 25.4] 超过阈值 25.0
```

同时刻日志：`failed to send response to /io_and_status_controller/set_payload (timeout)`（11:37:19）
→ 载荷档仍是 `empty`（25 N·m），带 16.26 kg 工件抬升需要 `workpiece`（35 N·m）。

**修复**：`switch_payload()` 失败重试 3 次（间隔 2 s），仍失败明确告警；
`plan_joint` 现在填 `workspace_parameters`（取 `config/tasks/common.yaml:workspace_bounds`），
验证：带 workspace 的规划请求返回 code=1，之后 **20 行内 0 条** `planning volume` 告警。

## 11:45 相机"25 fps 是假的"实测

| 档位 | 实测 |
|---|---|
| fast（彩色单流 640×480）| 消息率 23.5–25.1 fps |
| modeling（带 depth+注册+点云）| **1.2 fps**（6 s 只收到 3 帧，唯一画面 3 个，帧间隔 1248 ms）|

结论：25 fps 不假，但**只有彩色单流才有**；测量链路带深度就只有 ≈1 fps。流程大部分时间在
modeling（粗/精观测、模型重建），所以主观感受是"帧率很低"。
