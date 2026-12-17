# 2026-12-16 工作日志：ROS 实时日志页面、开工失败（python 能力冲突的前夜）

日期：2026-12-16（周三）

> 本文件为补记：当天只留下上面这些可核对的事实，时间来自插件目录、`/var/log/auth.log`
> 与任务终端输出，不凭记忆补细节。

## 13:11 右侧"ROS 实时日志"页面安装完成

- 个人化页面 `ROS 实时日志（右侧）` 安装到 profile（目录时间 13:11）：宿主侧起只读
  `ros_bridge.py` 订阅 `/rosout`（带级别）与 `/task_log`，SSE 推给右侧栏；
- 无 ROS 时显示"等待 ROS 连接"，断线自动重启；**不发布任何消息**。

## 14:58 另一项目给系统 python 加了 file capability

`/var/log/auth.log`：
```
2026-12-16T14:58:15 sudo: oy : PWD=/home/oy/omnihand-o10-bench
  COMMAND=/usr/sbin/setcap cap_net_raw+ep /usr/bin/python3.12   （同时给 candump/cansend）
```
这是次日 ROS python 全面失效的根因（12-17 定位，见当天日志 15:20）。

## 15:14 开工失败：rclpy 报 librcl_action.so 找不到

形态：`ImportError: librcl_action.so: cannot open shared object file` +
`extension ... failed to be imported while being present on the system`。
**当天未定位**（误以为是环境未加载/控制器问题），次日查明是 file capability → secure-exec →
`LD_LIBRARY_PATH` 被忽略。记录在这里是为了让"故障发生时间"可追溯。
