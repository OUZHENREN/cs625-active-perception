# 加装 KWR75 后需要所有者提供的信息清单

> 用途：法兰换新 + 六维力传感器装机 + 手眼重标定之后，需要哪些精确输入才能把 URDF、TCP、手眼、碰撞包络与力控符号全部改对。
> 所有者 2026-12-01：三维模型都有，测量记录不必做；关键是“更新后要给哪些东西”。（2026-12-01 晚经审计核对 URDF/源码后校正；**2026-12-05 更新**：记录双法兰+KWR75 实测 Z 向尺寸、最新旋转枢轴 `(-46, 0, 375.5) mm`，并定案系统 TCP 与旋转枢轴分离、由 SolidWorks 直接拼好导出末端 URDF）

## 0. 已定案的硬件几何口径（2026-12-05 所有者确认）

| 项目 | 数值（Z 向） | 说明 |
|---|---|---|
| 六维力传感器 + 转接法兰净长度 | **68.0 mm** | 已剔除机械臂末端 J6 重合部分 **6.5 mm** |
| 转接顶板 → 工件旋转枢轴（转轴） | **307.5 mm** | 固定结构长度 |
| **最新工件旋转枢轴点（`flange` 系）** | **`(-46.0, 0.0, 375.5) mm`** | `68.0 + 307.5 = 375.5 mm`（相对原 `353.0 mm` 净增 `22.5 mm`）；**仅作独立旋转枢轴常量（用于插入/转正共轭旋转与力控中心），不再作为系统 TCP** |
| **新系统 TCP（`my_end_effector_link`）** | **`(-30.5, 0.0, 99.5) mm`** | 已随 2026-12-05 URDF 接入；示教器激活 TCP 装机时须同步对齐此夹爪扶手中心 |
| **新上法兰（`末端转接法兰_04`）质量** | **0.1522 kg**（裸盘） | 6061 铝 STEP/SW 体积 `56.19–56.36 cm³`（含螺钉约 `0.18 kg`）；传感器上游，不进重力补偿 |
| **KWR75D 本体质量** | **0.360 kg** | 手册规格；`ft_sensor` 原点在工具侧端面 `flange + (0,0,45) mm`，+X/+Y/+Z 已核对对齐手册 |
| **新下法兰（`执行器连接法兰_06`）质量** | **0.447 kg**（裸盘） | 6061 铝 STEP 积分体积 `165.524 cm³`（质心距底面 `14.32 mm`）；已并入 `tool0` |
| **左右手指活动组件质量** | **0.5524 kg × 2 = 1.105 kg** | 含 PTFE 手臂 `0.2912 kg` + 滑块连接件 `0.2612 kg`（`229.13 cm³`/侧）；闭合跨距 `240.0 mm` |
| **下游固定主体 `tool0` 净重** | **4.7921 kg** | = 实秤 `5.450 kg` + 新下法兰 `0.447 kg` - 双侧手指 `1.1048 kg`；下游总负载 **`5.897 kg`** |
| **最新工件质量（2026-12-05 定案）** | **9.85 kg** | 取代旧口径 `6.8–7.0 kg`；下游+工件总轴向力约 `154.5 N`（vs Fz 700 N），静态弯矩约 `4.06 N·m`（按 42 mm 水平偏心；10° 斜插再加 ~`3.2 N·m`） |

## A. 阻塞项（共 6 项；2026-12-05 CAD/URDF 离线项已基本定案，余项待装机后回填）

| # | 需要的东西 | 当前状态（2026-12-05） | 用它做什么 |
|---|---|---|---|
| **A1** | **新 TCP（夹爪中心）3D 偏置与示教器同步状态**：`flange → my_end_effector_link`（已定为 `xyz = (-30.5, 0.0, 99.5) mm, rpy = (0, 0, 0)`；旋转枢轴独立记为 `(-46.0, 0.0, 375.5) mm`），以及**示教器/控制器内置激活 TCP 是否同步修改** | **部分完成**：URDF 与 `common.yaml` 已更新；**仍待装机后同步示教器激活 TCP** 并换算旧位姿/包络脚本 | 保证 FK 与 `/tcp_pose_broadcaster/pose` 一致，并推导出 `T_tcp_pivot = (-15.5, 0.0, 276.0) mm` |
| **A2** | **KWR75 相对法兰的完整安装位姿与测量中心**：传感器原点与绕法兰 Z 轴转角（`R_flange_ft`） | **CAD 已定，待实装复核**：URDF 中 `ft_sensor` 原点在工具侧端面 `flange + (0, 0, 45.0) mm`，航插角向（+29.9°）核对与手册 +X/+Y/+Z 一致；装机后复核 `T_flange_ft` | 决定重力补偿与导纳控制的坐标投影符号（符号错会把“压紧”当“松开”） |
| **A3** | **新 hand-eye 结果与口径**：`T_flange_cam` 还是 `T_tcp_cam`、`color_optical` 还是 `depth_optical`（若继续用 RVS 标定，同步提供新版 `HandEyeTool.ini` / `ColorToRobotTCP.txt` / `DepthToRobotTCP.txt`） | **待装机后重标定** | 覆盖 `config/handeye/tcp_to_camera.json` 与 `camera_extrinsics_sim.yaml`；所有点云→基座变换 |
| **A4** | **SolidWorks 拼好导出的末端 URDF + STL（`flange` 之后）**：保持 `ft_sensor` 测量坐标系与下游受载刚体可区分 | **已完成（2026-12-05）**：`夹持机构_20261205` 6 份 STL 已接入 `cs625_ap_description` 与 SRDF | 已嫁接到 `cs625_active_perception.urdf.xacro` 的 `flange` 后（J6 之前机械臂宏不变） |
| **A5** | **末端工具质量与质心**（传感器下游负载：下法兰 + 夹爪 + 相机 + 支架） | **已完成（2026-12-05）**：下游总负载 `5.897 kg`（`tool0` `4.7921 kg` + 双指 `1.1048 kg`），最新工件 `9.85 kg`，静态弯矩重算约 `4.06 N·m`（10° 斜插约 `7.3 N·m` vs `18 N·m` 额定） | 在线重力补偿初值与 KWR75 量程复核 |
| **A6** | **相机安装侧与是否移动**：相机装在 KWR75 上游还是下游 | **已确认在下游**：相机与支架实体已并入 `tool0`（装在 KWR75 下游），`T_flange_cam` 会随总净长前移，**装机后必须重做 A3 手眼标定** | 决定手眼与 D2/D3 是否需要复测 |

## B. 强需要（不影响基本接线，但直接影响论文与力控精度）

| # | 需要的东西 | 用途 |
|---|---|---|
| B1 | 传感器**零漂与噪声基线**（装机后静置 60 s 记录） | 论文第 5 章传感器指标 + 力控阈值基底 |
| B2 | 通信参数是否变更（现 `config/ft_sensor/kwr75.yaml` 已配 RS485 / 460800 / `/dev/ttyUSB0` / `/ft_sensor/wrench`） | 确认 `ft_sensor_node.py` 与 `ft_sensor_record.py` 无需改配置 |
| B3 | **新夹爪开合标定表（所有者 2026-12-05 明确要求，新夹爪下周周中到货后必做）**：指令开度 `position_mm` ↔ 实测左右指尖外跨距 `mm`（闭合 `240.0 mm` / 接触·撑住 `292.0 mm`（内跨 244，闭合 240 → 进槽 4 mm 间隙）/ 满开预压与重复性） | 回填 `common.yaml` / `run_pick_and_place.py` / `world_sim.yaml`，消除驱动显示位置与实际开度偏置 |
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
