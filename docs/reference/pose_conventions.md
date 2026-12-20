# 位姿口径（相机系 / 对象系 / 内参 / 模板）

> 建立：2026-11-10。目的：把"位姿到底相对什么、内参是哪个分辨率、模板是什么单位"
> 这三件事写成**带证据的约定**，避免重犯六模式那类"原点/中心混用"的系统偏差
> （历史上那一处是约 160 mm 的错误，见 `docs/worklogs/2026-10/2026-10-20_WORKLOG_P4_REALTIME_TCP_POSE.md`）。

## 1. 相机坐标系

```text
frame:  camera_color_optical_frame（ROS 光学惯例：+X 向右、+Y 向下、+Z 沿光轴向前）
单位：   米
来源：   /camera/color/camera_info 的 header.frame_id
```

## 2. 内参（按分辨率！）

2026-11-10 实测（1280×960，modeling 档）：

```text
camera_info: width=1280 height=960  distortion_model=plumb_bob  D 全为 0
K = [931.473, 0, 648.695, 0, 931.595, 449.319, 0, 0, 1]
config/real/camera_intrinsics.json 与之一致（fx 931.473 / fy 931.595 / cx 648.695 / cy 449.319）
数据集 runtime/vision_dataset/*/g*/meta.json 里的 K 也一致
```

**约定**：

- 本月的所有计算只用 **1280×960** 这一档，内参就是上面这组；深度是 `16UC1` 毫米，
  已 register 到彩色，所以**深度和彩色共用同一套 K**（实测两者 `camera_info` 的 K 相同）。
- 畸变全零，反投影时不加畸变校正。
- **换分辨率必须重读 `camera_info`**：640×480 的 fx 约为一半、2560×1920 约为两倍，
  绝不能把 1280 的 K 套到别的分辨率上（尺度会差 2× 或 0.5×）。

## 3. 对象坐标系与模板 STL

模板：`~/cs625_rvs_archive/models_20261023/弹仓_装配导出.STL`（不在 git 里，14 MB）

```text
三角面 276642；顶点坐标是【米】（外形 0.4546 x 0.1310 x 0.4650）
外形   455 x 131 x 465 mm（含扶手：投影图里能看到凸出的 U 形）
bbox    min [-0.4358, -0.0220, -0.2400]  max [0.0188, 0.1090, 0.2250]
bbox 中心相对于【STL 原点】 = (-208.5, +43.5, -7.5) mm
网格不是闭合实体（Open3D 报 not watertight），不能算体积
```

**约定**：

- **对象坐标系 = STL 自己的坐标系**，不做任何重定心；位姿写成 `T_camera_object`。
- 需要几何中心时，用 `bbox 中心 = T_camera_object * (-0.2085, 0.0435, -0.0075, 1)` 换算，
  **不要**假设"位姿原点就是几何中心"。
- 同目录下 `弹仓_aligned_senior.sTL` 的轴被重排过（外形 131 × 454.6 × 465），
  **不要和 `弹仓_装配导出.STL` 混用**；`弹仓.STL` 是同尺寸的降采样版，可用于配准但精度较低。

## 4. 位姿的含义（本项目的定义）

```text
位姿 = T_camera_object：把对象系（STL 系）里的点变换到相机光学系
输出：4×4 齐次矩阵，平移单位米
```

**明确不继承 RVS 的约定**：RVS 输出的是**几何中心**，而旧代码把它当成**模型原点**用，
造成过约 160 mm 的系统偏差。我们自己定义 `T_camera_object`，谁是中心、谁是原点一目了然。

当前 D2 粗测量（`scripts/coarse_pose.py`）输出的是**三平面交点（角点）**，它是中间量，
还不是上面定义的位姿——D2 v1 要做的是把这个角点映射成 `T_camera_object`：

```text
1. 三个可见面的法向 → 旋转 R（Gram-Schmidt，右手系）
2. 交点在对象系里对应某个 bbox 角点（取决于哪三个面可见）
3. 用 bbox 角点在对象系中的已知坐标反解平移 t
```

## 4.1 手眼口径：**已验明（2026-11-10）**

文档里长期挂着"`T_tcp_cam` vs `T_flange_cam` 未验证、差约 0.16 m"。现在有两条独立证据：

```text
① 2026-11-10 旧工具（353 mm 虚拟 TCP）现场校验：
     base → flange  = [0.322, 0.072, 0.921]
     base → tcp_old = [0.563, 0.297, 0.787]
     欧氏距离 0.3559 m ≈ 旧工具 353 mm TCP（已于 2026-12-05 换装后退役）。
   2026-12-05 新末端 URDF 现行口径：
     flange → tool0 = (0, 0, +45.0) mm（KWR75 工具端面）
     flange → my_end_effector_link (TCP) = (-30.5, 0, +99.5) mm（欧氏距离 104.1 mm）
   ⇒ /tcp_pose_broadcaster/pose 报的是【TCP】，tool0 位于 KWR75 工具端面（+45 mm），不是法兰原点。

② 投影（实时图像 + model.json 的已知点）：
   A. T_base_tcp @ T_tcp_cam       → 工件中心投到 (581, 737)，落在工件表面上 ✅
   B. T_base_tcp @ T_flange_cam    → 工件中心投到 (543,1018)，落在画面外 ❌

⇒ 正确链路是 **A：T_base_cam = T_base_tcp @ T_tcp_cam**
  （与 JSON 里 frame_chain 字段写的一致）。
  之前那个"0.16 m"是把【法兰系下的相机安装位】和【TCP 系下的 T_tcp_cam】直接相比造成的记账错误。
```

复现：`python3 scripts/verify_handeye.py --draw`（只读，不动机械臂），标注图写到
`runtime/handeye_projection.png`。

**精度已实测（2026-11-10 16:2x，棋盘格 Q12-340-25，25 mm 格距）**：两姿态一致性

```text
纯平移 50 mm：残差 0.19 mm / 0.013°
原地旋转 15°：残差 0.71 mm / 0.038°   ← 这一组才是手眼验证（旋转才能暴露 T_tc 的误差）
换算：|δ| ≈ 0.71 / (2·sin(7.5°)) ≈ 2.7 mm（手眼平移误差上界）
```

所以：**链路可用，差分量级 ≤3 mm / ≲0.05°**；若要亚毫米需多姿态最小二乘重标（未做）。

> **2026-12-14 已补做**：多姿态最小二乘重标（棋盘格 34 组，留出 6），
> 留出重建 **0.50 mm / 0.043°**，三解法互差 ≤0.54 mm / 0.02°，与旧标定吻合 3 mm / 0.1°。
> 详见 `docs/reference/handeye_20261214_result.md`；配置已更新 `config/handeye/tcp_to_camera.json`。
复现：`scripts/verify_handeye_board.py --record A` → 移动/旋转 → `--record C` → `--consistency`。

## 4.2 彩色 vs 深度光学帧（2026-12-19 澄清）

相机是双目：`camera_link`（ROS 机体惯例）在**深度眼**，所以 `camera_depth_optical_frame`
= 深度光学系；`camera_color_optical_frame` = 另一只彩色眼，二者物理相差约 **25 mm**。

- **手眼标定 = 彩色光学系**：`config/handeye/tcp_to_camera.json` 的
  `T_tcp_cam = inv(T_flange_tcp)·T_flange_cam_color_optical`，2026-12-14 重标（留出 0.50 mm）。
- **深度光学系未随 2026-12-14 重标**（`camera_extrinsics_sim.yaml` 注明 depth optics unchanged）。
- **测量/ICP 走彩色系且一致**：`icp_pose_once.py` 用 `/camera/color/image_raw` + 对齐深度 +
  `/camera/color/camera_info`，点云在彩色光学系，配彩色系手眼 → **无 25 mm 偏差**。
- **视角规划/定位质量估计**（`view_planning_sim.yaml`、`p6_readiness.yaml`、
  `localization_quality_estimator.py`）配 `camera_frame = camera_depth_optical_frame`：
  属**视角瞄准/质量估计**级，最多带来 ~25 mm 取景偏差，**不影响测量/抓取/插入精度**；
  若要"全程统一彩色系"，把这几个配置改成 `camera_color_optical_frame` 即可（注意 sim 的
  `camera_link` 就是深度眼）。

**结论**：手眼没有"未完成"，这是"用哪个光学帧"的命名口径；测量链已一致，其余为视角级。

**为什么前几天抓取/配准仍能成功（不矛盾）**：测量链从 mask → 点云 → 手眼**全程用同一个彩色光学系**
（对齐深度经彩色内参投影成点云），内部自洽，所以 ICP 配准和抓取都对；"深度系没重标"不影响它，
因为这条链**根本没拿深度光学系当位姿基准**。

**要不要补深度系标定**：抓取/插入**不需要**。只有当你要把深度眼当**独立测量相机**、或把整条链
换到深度光学系时，才用**同一块标定板**对深度眼单独做一次多姿态标定（得到
`T_flange_cam_depth_optical`），与现有彩色系标定互不覆盖。

## 5. 禁止事项

```text
· 不要用别的分辨率的 K 配这一档图像
· 不要把 bbox 中心当原点，也不要把原点当中心
· 不要混用 弹仓_装配导出.STL 与 弹仓_aligned_senior.sTL
· 不要把 RVS 输出的中心位姿直接当 T_camera_object 用
```
