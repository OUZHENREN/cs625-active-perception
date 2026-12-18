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
