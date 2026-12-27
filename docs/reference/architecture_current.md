# 当前架构（2026-12-27 里程碑版）

> 取代已归档的早期 `architecture.md` 与 2026-11-29 示教过渡版。
> 本文描述 **2026-12-20 ～ 12-27 深度重构后现行真实的系统分层、12 个 ROS 2 包状态与数据/控制流**（架构决策见 `docs/decisions/ADR-006-efficiency-mainline-and-single-authority.md`）。

---

## 1. 四层现行架构

```text
┌─────────────────────────────────────────────────────────────────────────┐
│ 1. 统一工业交互与任务编排层                                               │
│   cs625_hmi/server.py (:7800)   三页工业 Web 控制台（运行总控/力控夹爪/视觉孪生）│
│   scripts/run_task.py           配置合成、速度档校验与断点续跑入口         │
│   scripts/run_pick_and_place.py 效率主线状态机（进程内健康/碰撞/导纳/录制）  │
│   scripts/pipeline/             模块化管线：perception_nbv / moveit_prefetch│
│                                 / grasp_and_transit / insertion_and_unload│
│                                 / carry_trace / safety_guards / cpp_smooth │
├─────────────────────────────────────────────────────────────────────────┤
│ 2. C++17 实时执行、传感与感知核（位于既有 3 个 ROS 2 包内，不增新包）       │
│   cs625_motion_adapter          cs625_persistent_planner_executor（单发多段│
│                                 平滑、launch_hold=1.2s、465mm 带件包络、    │
│                                 20点 FK 自碰撞、分段 drop_guard_until_seg） │
│                                 cs625_realtime_admittance_node（125 Hz 核）│
│   cs625_sensor_adapter          overhead_usb_observer_node（60fps 三桌 ROI │
│                                 + 8.5cm 配重排除 + 臂遮挡保持 + IN-HAND FK）│
│                                 kwr75_rt_driver_node（1 kHz 六维力串口）    │
│   cs625_target_perception       libfast_cad_icp_capi.so（<250 ms 预处理+   │
│                                 各向异性法向加权 obs→vis_CAD 亚毫米 ICP）   │
│                                 libfast_nbv_capi.so（OpenMP 6-DOF NBV/槽位）│
├─────────────────────────────────────────────────────────────────────────┤
│ 3. 统一物理/视觉仿真与离线分析层                                           │
│   sim_mujoco/                   MuJoCo 4.1 真实四机制插槽/外撑形锁/双相机   │
│                                 闭环/125 Hz 双滚轮轴导纳/RL 训练/25k Hz 孪生│
│   scripts/                      measure_object / perception_6dof(含 RGB 端边│
│                                 Y 融合) / real_roller_admittance_insert /  │
│                                 retreat_from_insert_trace / return_to_table│
│                                 / release_on_table_and_exit / fit_spline   │
├─────────────────────────────────────────────────────────────────────────┤
│ 4. ROS 2 包边界（src/，固定 12 包，匹配 colcon list）                      │
│   [真机活跃] interfaces / description / bringup / motion_adapter /         │
│             sensor_adapter / target_perception                            │
│   [仿真/工具] simulation / experiment_tools                                │
│   [保留边界/未接真机闭环] view_generation / view_evaluation /               │
│                          task_orchestrator / rviz_panel（已由 HMI 取代）   │
└─────────────────────────────────────────────────────────────────────────┘
```

---

## 2. 开发主线与单一真相源

| 层级 | 唯一权威源 | 说明 |
|---|---|---|
| 任务与安全常量 | `config/tasks/common.yaml` + `scripts/safety_limits.py` | 关节分层区间、速度/加速度档、抓插几何、导纳参数与配重块 AABB |
| 效率阶段与速度表 | `config/tasks/load_efficient.yaml` / `full_efficient.yaml` | 效率主线阶段清单与观测命令（`observe:slot_fine` 固定竖直插槽使用近距 `common.yaml:slot_fine`） |
| 标定与桌台几何 | `config/handeye/tcp_to_camera.json`、`config/real/camera_intrinsics.json`、`config/real/ft_sensor_calibration.json`、`config/cell_tables.yaml` | 0.50 mm 手眼、PS800-E1 内参、KWR75 12-26 零偏与三张实测桌台高度 |
| 停用与归档路径 | `scripts/teaching/*`（仅 `pose_math.py` 作为 `T_S_TCP` 数学模块被复用）、`docs/archive/2026-12-20-legacy-uis/`、`docs/archive/2026-12-27-superseded-plans/` | 只读留存，不再迭代 |

---

## 3. 运行数据与归档约定

```text
runtime/measurements/{workpiece,slot}_latest.json   当次实测位姿（运行时插装推导权威）
runtime/vision_dataset/measure_<stamp>/g00_m/       原始点云 cloud.npy + 彩色图 color.png + metadata.jsonl
runtime/calibration/compliant_insert_*.json         125 Hz 柔顺插装全量 6-DOF 力/位/关节录波（供退槽与 FK 样条逆解）
runtime/last_carry_trace.json                       最近一次带件搬运轨迹（供平滑放回桌面）
~/cs625_experiment_archive/<stamp>_real_*/          20 Hz 全量实验归档（含 timeseries.csv / phases.json / 顶置双流视频）
```
