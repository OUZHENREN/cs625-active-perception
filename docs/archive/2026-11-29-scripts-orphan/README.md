# 2026-11-29 归档：14 个零活跃调用的孤儿脚本

经全仓库交叉检索（`scripts/`、`config/`、`.vscode/tasks.json`、`src/`、`test/` 均零引用；仅存在于历史日志或无任何引用），于 2026-11-29 按所有者审批归档至此，保持只读溯源。

| 原路径 | 归档路径 | 原因 |
|---|---|---|
| `scripts/plan_station_for_angle.py` | `docs/archive/2026-11-29-scripts-orphan/plan_station_for_angle.py` | 全库 0 引用，被 `nbv_from_reference.py --auto-station` 取代 |
| `scripts/auto_label_four_class.py` | `docs/archive/2026-11-29-scripts-orphan/auto_label_four_class.py` | 历史 YOLO 自动标注工具，全库 0 代码/测试引用 |
| `scripts/calibrate_workpiece_frame.py` | `docs/archive/2026-11-29-scripts-orphan/calibrate_workpiece_frame.py` | 被 `common.yaml:grasp_in_workpiece_frame` 取代 |
| `scripts/capture_environment.py` | `docs/archive/2026-11-29-scripts-orphan/capture_environment.py` | 早期环境采样脚本，0 代码/测试引用 |
| `scripts/insertion_configuration_sweep.py` | `docs/archive/2026-11-29-scripts-orphan/insertion_configuration_sweep.py` | 一次性构型扫描，0 代码/测试引用 |
| `scripts/live_status_page.py` | `docs/archive/2026-11-29-scripts-orphan/live_status_page.py` | 早期网页状态页，被 `cs625_panel.py` 取代 |
| `scripts/measure_effort_baseline.py` | `docs/archive/2026-11-29-scripts-orphan/measure_effort_baseline.py` | 早期一次性力矩基线脚本，存在未完成往返路径 |
| `scripts/record_frames.py` | `docs/archive/2026-11-29-scripts-orphan/record_frames.py` | 旧版 1 Hz 录像，被 `experiment_recorder.py` 取代 |
| `scripts/record_pose.py` | `docs/archive/2026-11-29-scripts-orphan/record_pose.py` | 早期手工录点脚本，被 `common.yaml:workpiece_views` 取代 |
| `scripts/record_sim_screen.sh` | `docs/archive/2026-11-29-scripts-orphan/record_sim_screen.sh` | 早期仿真录屏，0 代码/测试引用 |
| `scripts/ros_rgb_observer.py` | `docs/archive/2026-11-29-scripts-orphan/ros_rgb_observer.py` | 早期 RGB 观察器，被 `measure_object.py` 取代 |
| `scripts/show_targets_in_scene.py` | `docs/archive/2026-11-29-scripts-orphan/show_targets_in_scene.py` | 早期目标可视化脚本，0 代码/测试引用 |
| `scripts/ui_plots_demo.py` | `docs/archive/2026-11-29-scripts-orphan/ui_plots_demo.py` | 控件独立演示脚本，0 代码/测试引用 |
| `scripts/validate_carried_pose.py` | `docs/archive/2026-11-29-scripts-orphan/validate_carried_pose.py` | 被 `check_carried_clearance.py` / `check_tool_envelope.py` 取代 |
