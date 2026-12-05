# 2026-12-05 KWR75 末端升级前留档（只读）

> 归档日期：2026-12-05（应所有者要求保留升级前旧模型与旧 TCP 口径留档）
> 来源提交：`47f08ba8029ff43a2d8ad401f0fa1ce32572f88f`（升级前 `main` HEAD）
> 旧末端口径：`T_flange_tcp_old = (-46.0, 0.0, 353.0) mm`、`tool_body_forward = 207.0 mm`、闭合跨距 `204.0 mm`、夹爪质量 `4.580 kg`

## 1. 历史三维模型文件（原位保留，未删除）

为避免二进制重复膨胀并保持历史引用不断裂，4 份旧 STL 模型原位保留在 `src/cs625_ap_description/meshes/tool/` 中（只读留档）：

| 文件路径 | 留档方式 | 大小 | SHA-256 (前16位) |
|---|---|---|---|
| `src/cs625_ap_description/meshes/tool/gripper_0920.stl` | 原位保留（未删除） | 1394234 B | `3bd360ce3cbec591` |
| `src/cs625_ap_description/meshes/tool/tool0_vision_body.stl` | 原位保留（未删除） | 9030534 B | `8ae6e95a10699d09` |
| `src/cs625_ap_description/meshes/tool/gripper_arm_left.stl` | 原位保留（未删除） | 69184 B | `d233e9b0722b4ec9` |
| `src/cs625_ap_description/meshes/tool/gripper_arm_right.stl` | 原位保留（未删除） | 69184 B | `f0705b787ec66aaf` |

## 2. 升级前配置、URDF/SRDF 与示教/效率口径快照（`HEAD=47f08ba`）

| 原路径 | 本目录留档文件 | 大小 | SHA-256 (前16位) |
|---|---|---|---|
| `config/tasks/common.yaml` | `common.yaml` | 30021 B | `c09c9af1056bd94f` |
| `config/tasks/world_sim.yaml` | `world_sim.yaml` | 2639 B | `d93f9d3d43dddc77` |
| `config/handeye/tcp_to_camera.json` | `tcp_to_camera.json` | 2138 B | `402892eeefbc2737` |
| `src/cs625_bringup/config/camera_extrinsics_sim.yaml` | `camera_extrinsics_sim.yaml` | 1729 B | `732ece3ec88d7d9c` |
| `src/cs625_ap_description/urdf/cs625_active_perception.urdf.xacro` | `cs625_active_perception.urdf.xacro` | 19406 B | `af9b3df70c9c9081` |
| `src/cs625_ap_description/urdf/cs625_camera_extension.xacro` | `cs625_camera_extension.xacro` | 9750 B | `bfbbbf0157c727c3` |
| `src/cs625_ap_description/urdf/cs625_parallel_gripper.xacro` | `cs625_parallel_gripper.xacro` | 11615 B | `f0cc77d28efa6f68` |
| `src/cs625_bringup/config/cs625_active_perception.srdf` | `cs625_active_perception.srdf` | 4551 B | `4b3294a67fa4faad` |
| `scripts/teaching/pose_math.py` | `pose_math.py` | 9623 B | `b82cf4340790250d` |
| `scripts/teaching/rvs_pose_client.py` | `rvs_pose_client.py` | 17553 B | `045867e0ad663031` |
| `scripts/teaching/teaching_sequence.py` | `teaching_sequence.py` | 93558 B | `d2738fd0c2734ab1` |
| `scripts/check_tool_envelope.py` | `check_tool_envelope.py` | 10821 B | `592b01f7fc4861ef` |
| `scripts/flange_thickness_impact.py` | `flange_thickness_impact.py`（已从 `scripts/` 归档移入） | 4306 B | `6295df102d31529c` |
| `docs/reference/observation_poses_recorded.yaml` | `observation_poses_recorded.yaml`（已从 `docs/reference/` 归档移入） | 1311 B | `4a4b8ebac9590589` |
