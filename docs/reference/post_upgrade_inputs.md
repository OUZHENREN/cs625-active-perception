# 加装 KWR75 后需要所有者提供的信息清单

> 用途：法兰换新 + 六维力传感器装机 + 手眼重标定之后，需要哪些精确输入才能把 URDF、TCP、手眼、碰撞包络与力控符号全部改对。
> 所有者 2026-12-01：三维模型都有，测量记录不必做；关键是“更新后要给哪些东西”。（2026-12-01 晚经审计核对 URDF/源码后校正）

## A. 阻塞项（缺了就没法继续，共 6 项）

| # | 需要的东西 | 格式 | 用它做什么 |
|---|---|---|---|
| **A1** | **新 TCP 3D 偏置与示教器同步状态**：`flange → my_end_effector_link` 的完整 3D 平移与朝向（当前为 **`xyz = (-46.0, 0.0, 353.0) mm, rpy = (0, 0, 0)`**，并非仅一维 Z 距离，也不是 180° 绕 X），以及**示教器/控制器内置激活 TCP 是否同步修改** | `[dx, dy, dz] mm` + `rpy/quat` + “示教器已同步/未同步” | 更新 `config/tasks/common.yaml`、URDF `flange → my_end_effector_link`（注意真机 MoveIt 读的是厂商包 `eli_cs_robot_description/urdf/cs625.urdf.xacro`）以及 5 处硬编码 `(-0.046, 0, 353)` 的脚本；保证 FK 与 `/tcp_pose_broadcaster/pose` 一致 |
| **A2** | **KWR75 相对法兰的完整安装位姿与厚度**：传感器原点在哪一侧（法兰侧/工具侧）、厚度 mm、以及**绕法兰 Z 轴的安装转角（`R_flange_ft`）与 Fx/Fy/Fz 正方向定义** | 3D 装配图/数值（厚度 + 绕 Z 角 + 轴向） | 算新工具链、在 URDF 中挂 `ft_sensor` frame，并决定重力补偿与导纳控制的坐标投影符号（符号错会把“压紧”当“松开”） |
| **A3** | **新 hand-eye 结果与口径**：`T_flange_cam` 还是 `T_tcp_cam`、`color_optical` 还是 `depth_optical`（若继续用 RVS 标定，同步提供新版 `HandEyeTool.ini` / `ColorToRobotTCP.txt` / `DepthToRobotTCP.txt`） | 4×4 矩阵或 RVS 标定文件 | 覆盖 `config/handeye/tcp_to_camera.json`；所有点云→基座变换 |
| **A4** | **新 URDF / xacro 与实体工具包络**：含 FT frame、新夹爪/法兰几何、以及新工具实体前伸长度（当前 `tool_body_forward_from_flange_mm = 207.0`） | 文件路径 / 三维模型 | 更新本仓库与厂商 URDF、MoveIt 规划场景、空载工具实体碰撞盒（`scripts/check_tool_envelope.py`）并复核插入位肩关节余量（现 −123° 距 −130° 硬限仅 7°） |
| **A5** | **末端工具质量与质心**（夹爪 + 新法兰 + KWR75 + 工件；当前 URDF 夹爪质量 `4.580 kg`） | kg 与相对 FT 原点的质心 mm（或三维模型路径） | 在线重力补偿初值、重算 KWR75 静态弯矩量程复核（此前按手册第 71 条计算为 **2.9 N·m** vs 18 N·m 额定） |
| **A6** | **相机安装侧与是否移动**：相机装在 KWR75 **上游（法兰侧）** 还是 **下游（夹爪侧）** + 安装位照 | 一句话 + 照片 | 若装在下游，相对夹爪未动但 `T_flange_cam` 会随厚度前移；若装在上游，则 `T_tcp_cam` 会改变；据此决定 D2/D3 是否需要复测 |

## B. 强需要（不影响基本接线，但直接影响论文与力控精度）

| # | 需要的东西 | 用途 |
|---|---|---|
| B1 | 传感器**零漂与噪声基线**（装机后静置 60 s 记录） | 论文第 5 章传感器指标 + 力控阈值基底 |
| B2 | 通信参数是否变更（现 `config/ft_sensor/kwr75.yaml` 已配 RS485 / 460800 / `/dev/ttyUSB0` / `/ft_sensor/wrench`） | 确认 `ft_sensor_node.py` 与 `ft_sensor_record.py` 无需改配置 |
| B3 | 新夹爪（若有）的开合行程与指尖几何 | 抓取宽度与抓取位姿复核 |
| B4 | RVS / MoveIt 场景是否同步更新 | 避免仿真与真机规划场景漂移 |

## C. 拿到输入后的更新清单（必须同步改全，不留残留硬编码）

```text
拿到 A1/A2 → ① 更新 config/tasks/common.yaml（tool_flange_to_tcp_mm、tool_body_forward_from_flange_mm）、
                本仓库 xacro 与真机 MoveIt 实际加载的 eli_cs_robot_description/urdf/cs625.urdf.xacro；
             ② 同步更新 5 处硬编码 (-0.046, 0, 353) 的源码：
                scripts/sync_real_handeye.py、scripts/capture_dataset.py、
                scripts/teaching/rvs_pose_client.py（只读参考）、scripts/check_tool_envelope.py、
                scripts/sim_robot_description.py、src/cs625_task_orchestrator/.../p4_pose_source.py；
             ③ 位姿换算原则：若示教器激活 TCP 与 URDF 同步更新，物理抓取/插入点的 base_link 坐标不变
                （须用 plan_pose_ik 复核 IK 可达性与 J2 ≥ -130° 余量）；
                仅当控制器沿用旧 TCP 时才按新旧 TCP 差值平移 insert/straighten/pre_insert 并打印差值确认。
拿到 A3     → 覆盖 config/handeye/tcp_to_camera.json，跑 scripts/verify_handeye.py 与 scripts/verify_handeye_board.py 复核残差，
              并采 D1 留出位姿跑 scripts/handeye_compare.py --method all。
拿到 A4     → 用 scripts/build_sim_world.py 重生成仿真/MoveIt 场景（不手改生成物）。
拿到 A5     → 重算 KWR75 量程复核表（更新手册第 71 条与 docs/TODO.md 已定稿区）。
拿到 B1     → 写入论文第 5.1 节传感器基线，设定分段导纳力阈值。
```

## D. 一句话版本的交接单（可直接复制填写）

```text
新 TCP：flange→TCP = [___, ___, ___] mm，rpy = [___, ___, ___]，示教器 TCP = 已同步 / 未同步
传感器：原点在 法兰侧/工具侧，厚度 = ___ mm，绕法兰 Z 转角 = ___°，Fx/Fy/Fz 方向见图
手眼：已重标定（口径 T_flange_cam / T_tcp_cam），文件在 ___
URDF / 模型：路径 ___，新工具实体前伸 = ___ mm
末端质量：___ kg，质心相对 FT 原点 = [___, ___, ___] mm
相机：装在 KWR75 上游(法兰侧) / 下游(夹爪侧)，相对原支架 未动 / 动过（附照片）
传感器零点：静置 ___ s，零漂 ___ N / ___ N·m，噪声 σ = ___
```

## E. 明确不需要的东西

```text
· 法兰的手工测量记录（三维模型已足够，所有者 2026-12-01 说明）
· 拆装过程的逐步记录
· 既有位姿常量的手工复测（按示教器 TCP 同步情况自动复核 IK 或换算）
```
