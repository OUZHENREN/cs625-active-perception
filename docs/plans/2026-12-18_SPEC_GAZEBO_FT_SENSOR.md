# 规格：给 Gazebo 加力/力矩传感器（仿真力闭环的前置）

日期：2026-12-18　状态：**待批准**（改描述层与仿真层，暂未动手）

## 1. 为什么需要它

`force_admittance_stream.py --sim` 现在只能用 `SpringPlant` 当接触模型，因为**仿真里没有力传感器**。
查证结果（只读）：

| 事实 | 证据 |
|---|---|
| URDF 只对 `ft_sensor` 关了重力，**没有 `sensor type="force_torque"`** | `cs625_ap_description/urdf/cs625_active_perception.urdf.xacro:200` |
| 全仓无 `force_torque` 传感器插件、无 wrench 桥 | `grep -rn "force_torque" src/` 只命中重力那行 |
| gz-sim 8.11 **具备**力/力矩系统 | `/opt/ros/jazzy/opt/gz_sim_vendor/lib/libgz-sim8-forcetorque-system.so` |
| **固定关节会被合并**：`upper_to_ft_joint` 在 SDF 里变成 `<frame>`，`ft_sensor` 也是 frame | 实测 `gz sdf -p`（xacro 输出）→ `line 505/508` 均为 `<frame>` |
| 世界名 / 实体名 | `world=cs625_real_cell`、`create -name cs`（`sim_control.launch.py:139`）|

**结论**：想在 `ft_sensor` 上装力传感器，必须先阻止固定关节合并，否则那个关节在仿真里根本不存在，
传感器无处可挂。这是本规格的核心难点，也是唯一需要先做验证的地方。

## 2. 方案（首选 A，兜底 B）

### A. URDF 扩展（改动 1 个文件）
`src/cs625_ap_description/urdf/cs625_active_perception.urdf.xacro`：

1. 保留 `ft_sensor` 的固定关节：
```xml
<gazebo reference="$(arg prefix)ft_sensor">
  <gravity>false</gravity>
  <preserveFixedJoint>true</preserveFixedJoint>
</gazebo>
```
2. 在关节 `upper_to_ft_joint` 上挂传感器（gz 的力/力矩传感器属于**关节**）：
```xml
<gazebo reference="$(arg prefix)upper_to_ft_joint">
  <sensor name="ft_sensor_wrench" type="force_torque">
    <always_on>1</always_on>
    <update_rate>1000</update_rate>
    <visualize>false</visualize>
    <force_torque>
      <frame>child</frame>
      <measure_direction>child_to_parent</measure_direction>
    </force_torque>
  </sensor>
</gazebo>
```
3. 若 gz 未默认加载力/力矩系统，在模型级加插件（URDF 顶层 `<gazebo>` 可带 `<plugin>`）：
```xml
<gazebo>
  <plugin filename="gz-sim-forcetorque-system" name="gz::sim::systems::ForceTorque"/>
</gazebo>
```

### B. 兜底：在生成链里插入（不手改生成物）
若 A 的第 1 步不被 sdformat 的 URDF 解析器接受（`preserveFixedJoint` 是 sdformat 扩展，
不同版本支持不一致），则在 `src/cs625_bringup/scripts/prepare_gazebo_model.py` 生成模型时，
用脚本**确定性地**把 `<joint name="upper_to_ft_joint">` 与 `<sensor type="force_torque">`
写入生成的 SDF（幂等：已存在则跳过；带自检：插入后解析一遍并断言关节存在）。
**仍然遵守"不手改生成物"的规则**——改的是生成器。

### C. 桥接到 ROS（1 个文件）
`src/cs625_bringup/config/sim_gz_bridge.yaml` 增一条：
```yaml
- ros_topic_name: "/ft_sensor/wrench"
  gz_topic_name: "/world/cs625_real_cell/model/cs/joint/upper_to_ft_joint/sensor/ft_sensor_wrench/force_torque"
  ros_type_name: "geometry_msgs/msg/WrenchStamped"
  gz_type_name: "gz.msgs.Wrench"
  direction: GZ_TO_ROS
  frame_id: "ft_sensor"
```
（gz 侧话题名以 `gz topic -l | grep force_torque` 实测为准，路径随实体名变化。）

## 3. 验收判据（必须给数字，不看"能跑"）

| # | 检查 | 通过标准 |
|---|---|---|
| 1 | SDF 里关节与传感器存在 | `gz sdf -p` 输出含 `<joint name='upper_to_ft_joint'` 与 `type="force_torque"` |
| 2 | gz 话题存在 | `gz topic -l \| grep force_torque` 有 1 条 |
| 3 | ROS 侧收到 | `ros2 topic echo /ft_sensor/wrench --once` 有数据，`frame_id=ft_sensor` |
| 4 | 静态零位（**仿真版**） | 静止 `\|F\| ≤ 0.5 N`（**本仿真对所有机器人 link 关了重力，不会有 62.8 N**；62.8 N 只在真机成立，见 §4.2） |
| 5 | 零偏与噪声 | 静止 10 s 的 RMS ≤0.5 N（仿真应远好于真实 1.5 N 漂移） |
| 6 | 速率 | `ros2 topic hz /ft_sensor/wrench` ≥200 Hz |
| 7 | 闭环联调 | `force_admittance_stream.py --sim-gz` 走完 ALIGN→SLIDE→BOTTOM→DONE，残余横偏 ≤0.6 mm |

## 4. 风险与边界（先说清，避免误判）

1. **固定关节合并**：已实测解决 —— 单独 `preserveFixedJoint` **无效**，必须
   `<disableFixedJointLumping>true</disableFixedJointLumping>` + `<preserveFixedJoint>true</preserveFixedJoint>`
   放在**关节**上；之后 SDF 里 `<joint name='upper_to_ft_joint' type='fixed'>` 与其内的
   `<sensor type='force_torque'>` 都存在（2026-12-18 实测，已落到 `cs625_active_perception.urdf.xacro`）。
2. **本仿真是无重力的**：`cs625_active_perception.urdf.xacro` 对所有机器人 link 写了
   `<gravity>false</gravity>`，注释说明"仿真只验证几何与控制器一致性，不验证力精度"。
   所以仿真里力传感器静态读数是 **0**，不是 62.8 N；62.8 N 的静态校验只能对**真机**做。
3. **仿真验证不了真实传感器的噪声与漂移**（仿真理想、真实 40 min 漂 1.5 N）→ 阈值在仿真里通过，
   不代表真机通过；真机仍以 `ft_sensor/wrench` 实测为准。
4. **不能替代真机延时**：仿真里传输/伺服延迟与真机不同，阻尼仍须用
   `scripts/analyze_ft_latency.py` 对真机数据定值。
5. 传感器坐标系符号（`child_to_parent`）必须先过第 4 条重力校验，否则力控符号全反。
6. 仿真步长与 `update_rate` 不匹配会丢样本：物理步长默认 1 ms，传感器 1000 Hz 合适。

## 5. 明确不做

- 不改真机链路（真实 KWR75 走 Windows COM7，与本规格无关）；
- 不改相机/观测链；
- 不改控制器配置与安全阈值；
- 不在仿真里伪造"真实噪声"来凑阈值。

## 6. 工作量与顺序

| 步 | 内容 | 预计 |
|---|---|---|
| 0 | **可行性验证**：只改 `preserveFixedJoint`，`gz sdf -p` 确认关节保留（不改仓库，用 /tmp 副本） | 0.5 h |
| 1 | 加传感器 + 插件（按 A 或 B） | 1–2 h |
| 2 | 桥接一条 wrench | 0.5 h |
| 3 | 验收 1–6 条（含静态重力 62.8 N） | 1 h |
| 4 | `--sim-gz` 闭环联调（复用现有 `Machine`） | 1–2 h |

合计约半天到一天；**第 0 步就能判定 A 方案是否可行**，避免白做。
