# 归档清单：2026-12-25 废弃旧脚本（8 项零依赖归档）

归档日期：2026-12-25  
归档理由：被统一 Web HMI (`cs625_hmi/`)、C++17 全 6-DOF 感知 (`perception_6dof.py` + `fast_cad_icp_capi.cpp`)、MuJoCo 4.1 预演及 C++17 `nbv_fast_capi` 全面取代；经全仓 `grep` 确认零运行期导入依赖。

| 文件 | 原用途 | 替代主线 |
|---|---|---|
| `open_rviz.sh` | 旧 RViz 启动脚本 | Web HMI (`cs625_hmi/`) + MuJoCo Studio (`:8766`) |
| `rviz_efficiency.sh` | 旧效率模式 RViz 启动脚本 | Web HMI (`cs625_hmi/`) |
| `camera_view.py` | 独立 OpenCV 腕部相机弹窗查看器 | Web HMI 三视口 + `overhead_usb_observer_node` JPEG 流 |
| `visual_mesh_publisher.py` | 旧 RViz 可视网格发布器 | `apply_real_cell_scene.py` + MuJoCo 孪生 |
| `slot_corner_anchor.py` | 旧插槽角点手工锚定原型 | `perception_6dof.py` + `slot_body_only.stl` |
| `depth_pose_once.py` | 单帧深度掩膜 6D 位姿老路径 | `measure_object.py` + `perception_6dof.py` |
| `coarse_to_fine_pose.py` | 早期粗→精单脚本流水线 | `run_pick_and_place.py` + `scripts/pipeline/perception_nbv.py` |
| `check_insert_path.py` | 旧纯位置插入路径检查脚本 | `real_roller_admittance_insert.py --sil` + MuJoCo 预演 |

> 说明：`force_admittance_stream.py`、`force_admittance_core.py`、`force_control_admittance.py` 与 `fine_view.py` 仍被 `real_roller_admittance_insert.py`、`retreat_from_insert_trace.py`、`view_scan.py` 及历史回归单测直接导入，暂保留在 `scripts/` 作为兼容辅助库，待真机全面切至 C++17 `realtime_admittance_node` 后再统一移出。
