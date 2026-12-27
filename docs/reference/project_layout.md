# 仓库结构（2026-12-27 更新）

> 描述 2026-12-27 现行目录边界与职责划分；历史旧目录均归档于 `docs/archive/`。

## 1. ROS 2 包（`src/`，固定 12 个）

| 包 | 职责与现行状态 |
|---|---|
| `cs625_ap_interfaces` | 自定义消息/服务/动作定义（活跃） |
| `cs625_ap_description` | CS625 + KWR75 + 2026-12-05 夹爪与相机 URDF/SRDF/网格（活跃，已消除腕部盲区） |
| `cs625_sensor_adapter` | C++17 `overhead_usb_observer_node`（60 fps 全局相机）与 `kwr75_rt_driver_node`（活跃） |
| `cs625_target_perception` | C++17 `libfast_cad_icp_capi.so`（`<250 ms` 亚毫米 ICP）与 `libfast_nbv_capi.so`（主动 NBV）（活跃） |
| `cs625_motion_adapter` | C++17 `cs625_persistent_planner_executor`（平滑执行+465 mm 包络+防坠件）与 `cs625_realtime_admittance_node`（活跃） |
| `cs625_bringup` | 真机/仿真 launch、MoveIt 场景与 C++ 实时栈配置（活跃） |
| `cs625_simulation` | 真实工位 CAD 资产（`slot_body_only.stl`、`shielding_module.stl` 等）与历史 Gazebo 兼容层 |
| `cs625_experiment_tools` | 实验汇总与指标脚本包 |
| `cs625_view_generation` / `cs625_view_evaluation` / `cs625_task_orchestrator` | 保留 ROS 2 仿真评估包边界（算法主线已下沉至 C++17 库与 `sim_mujoco/`） |
| `cs625_rviz_panel` | 历史 RViz 面板（已由 `cs625_hmi/` 取代，仅保留包边界） |

## 2. 核心非包代码层

```text
cs625_hmi/                          统一 Web 工业控制台（server.py / sim_runtime.py / ros_bridge.py / task_catalog.py / static/）
sim_mujoco/                         统一 MuJoCo 4.1 仿真/力控核心/RL 训练/数字孪生栈（cell_env / force_control_core / rl_variable_damping / digital_twin_monitor）
config/                             权威配置：tasks/{common,load_efficient,full_efficient}.yaml、handeye/、real/、cell_tables.yaml

scripts/                            真机与离线工具链
  ├── run_task.py / run_pick_and_place.py        效率主线入口与阶段执行器
  ├── pipeline/                                  模块化管线（perception_nbv / moveit_prefetch / grasp_and_transit /
  │                                              insertion_and_unload / carry_trace / safety_guards / cpp_smooth_client / gripper_bridge）
  ├── measure_object.py / coarse_pose.py / perception_6dof.py / nbv_from_reference.py   视觉测量、RGB 端板 Y 融合与主动 NBV
  ├── real_roller_admittance_insert.py / force_admittance_stream.py / ft_sensor_node.py 125 Hz 双滚轮轴导纳与 KWR75 驱动
  ├── retreat_from_insert_trace.py / return_workpiece_to_table.py / release_on_table_and_exit.py  异常退槽/放回/桌上脱困
  ├── calibrate_grasp_trim.py / fit_spline_from_seated_trace.py                  STL 抓取对称审计与精确 FK 样条逆解工具
  ├── safety_limits.py / execute_assembly_chunks.py / plan_pose_ik.py / control_health.py / rehang_after_manual.py
  ├── experiment_recorder.py / archive_experiment.py / pre_commit_check.sh / check_docs.py / sync_worklog.sh
  ├── paper_tools/                               大论文/小论文文献矩阵与图表脚本
  └── teaching/                                  已停用历史示教目录（仅 pose_math.py 供 T_S_TCP 几何换算复用）

test/                               737+ 离线与真编译 C++17 / MuJoCo / ROS 2 集成回归测试（含 conftest.py）
```

## 3. 运行产物与不可改动外部目录

```text
runtime/                                  运行态缓存/测量/插装录波/日志（不入 Git）
~/cs625_experiment_archive/               20 Hz 完整实验归档与顶置双流视频
~/cs625_legacy_underlay_jazzy/            师兄只读栈（不可修改）
docs/archive/                             只读历史文档与归档方案
```
