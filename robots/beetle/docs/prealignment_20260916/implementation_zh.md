# 合体流程与相对位置修正

## 使用

在运行合体脚本的电脑启动：

```bash
roslaunch beetle assembly_motion.launch module_ids:=2,3 real_machine:=true
```

仿真使用 `real_machine:=false`，模块编号按实际场景填写。Python 和 YAML 修改无需编译飞控或 C++；重启脚本即可使用。配置位于 `robots/beetle/config/DockingConfig.yaml`，可通过 `docking_config:=...` 指定替代文件。

地面合体时，把未解锁的模块按编号顺序摆在对接轴上。默认接口在各自 root 的 ±0.26 m，水平且朝向相同时，相邻 root 间距 0.52 m 对应零间隙。Gazebo 可用 `roslaunch beetle n_module_test.launch module_ids:=1,2,3 dx:=0.52` 初始化这一布局，再启动合体脚本。地面流程读取两机相对 TF，等待实际摆放到位。空中主动对接则由两机在 HOVER 后执行导航。

## 当前行为

1. **Standby** 在地面等待实际接口满足预对齐或最终对接条件，在空中等待双方报告 HOVER，然后准备连接机构。
2. **PreAlign** 当接口间隙小于 17 cm、插入深度不超过 5 cm、Y/Z 误差各 <2 cm、接口相对姿态各轴 <3° 时进入 Approach。已满足最终对接容差的模块也可直接进入 Approach。空中从远处接近时，轴向目标间隙为 15 cm；已进入该间距的模块保持轴向目标，等待横向、高度和姿态对齐。
3. **Approach：接近。** 进入本阶段时，用当前 leader 接口位置确定一次 X 终点，终点位于名义接触点内侧 5 cm，后续不追随 leader 的 X 波动。Y/Z 继续根据实际相对误差缓慢修正；首次进入 5 cm 接触区时记录高度目标，此后额外高度调整限制在该目标的 ±1 cm 内。名义间隙进入 5 cm 内、且 Y/Z 和姿态已满足最终对齐阈值时，一次性锁定 Y/Z 目标，X 继续向固定终点推进。锁定后不重新开启相对修正。
4. **Assembly：锁扣。** 实际名义接口间隙在 [-5 cm, 2 cm)、Y 误差 <2 cm、Z 误差 <1.5 cm、双方接口相对姿态各轴 <8.6° 时，执行锁扣和 `assembly_flag` 交接。

预对齐的轴向目标速度上限为 **0.1 m/s**。接近阶段根据实际接口间隙降低上限：间隙 ≥30 cm 时为 0.1 m/s，15～30 cm 内连续降低到 0.05 m/s，15 cm 内为 **0.05 m/s**；靠近固定 X 终点时仍按剩余目标距离进一步减速。对应配置为 `approach_speed`、`near_approach_speed`、`approach_slowdown_distance`，速度上限公式为 `min(approach_speed, near_approach_speed * max(1, 实测间隙 / approach_slowdown_distance))`。这里限制的是目标轨迹速度，实际飞机速度取决于控制跟踪。

X/Y 相对位置修正由 `RelativePositionCorrection` 类完成：目标速度为 `-relative_correction_gain * 相对误差`，先限速，再按控制周期积分到上次目标。增益保持 **0.5 /s**，Y 限速保持 **0.02 m/s**（`correction_speed`）；预对齐 X 限速为 `approach_speed`。

Z 使用独立的 `DampedHeightCorrection`，在预对齐和接近阶段采用相同控制律：`v_z = clip(-height_correction_gain * e_z - height_velocity_damping * filtered_relative_vz, ±height_correction_speed)`，其中 `e_z` 为 follower 接口高度减 leader 接口高度。根据相邻高度误差和本地控制周期求相对速度，再做一阶低通平滑。例如静止的 follower 接口低 4 cm 时，默认 Z 目标以 0.8 cm/s 向上移动；若 follower 正快速上升，速度阻尼会提前减小或反转目标速度。不把瞬时实测位置直接复制为目标。导航消息同时发布 XYZ 目标位置和实际施加的目标速度前馈。

| Z 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `height_correction_gain` | 0.2 /s | 高度误差修正增益 |
| `height_correction_speed` | 0.01 m/s | 高度目标速度上限 |
| `height_velocity_damping` | 0.4 | 相对垂直速度阻尼，允许设为 0 作对照 |
| `height_velocity_filter_time` | 0.25 s | 相对速度低通时间常数 |
| `height_tracking_error_limit` | 0.03 m | 目标与实测 follower 接口高度的跟踪偏差限制 |
| `contact_height_correction_limit` | 0.01 m | 首次进入接触区后，目标相对当时高度的额外调整范围 ±1 cm |

高度采用条件积分：若本次修正会继续扩大超出 3 cm 的目标跟踪偏差，就停止该方向的累积；靠近边界时只允许剩余可用的增量，反向修正仍可执行。反馈移动导致旧目标已在边界外时，不直接裁剪或拖动旧目标，避免重新引入“实测位置变化带着保持目标移动”的问题。

单机跟踪偏差小不代表接口误差在减小：接触受阻时，两机可能一起升降。因此首次进入 `contact_lock_gap` 范围还会记录高度目标，之后的高度修正被限制在其 ±1 cm 内；即使暂时离开再进入该范围，也不会刷新调整额度。

`contact_lock_gap` 默认为 0.05 m，用于上述 Y/Z 一次性锁定；锁定条件复用最终 Y/Z 与姿态阈值，不增加停稳时间或速度门槛。X 终点从进入 Approach 起就固定。满足最终合体几何条件时保持当前实测位姿，并执行锁扣。

共同参考系在首次有效 TF 时捕获：参考姿态为水平接口姿态和初始 leader 接口 yaw，原点考虑 leader FC 到接口的几何偏移。leader 保留原悬停位置目标，只更新姿态；follower 的位置修正在这一固定坐标系中进行，不重新捕获原点或旋转对接轴。姿态以 10°/s 平滑调整到共同目标。相对几何同时用于位置修正、阶段到位判断和接近速度限制。

默认接口坐标为 root±0.26 m，不代表实测插接面。可配置双方 `connector_xyz/rpy`；完全对齐时两个接口坐标系的轴应平行。持续的定位偏差仍可能使基本到位条件不满足，应结合标定与实际控制误差分析。

## 中断与诊断

人工触发 `/emergency_assembly_interuption` 会停止合体。空中对接开始后任一模块退出 HOVER，或地面对接开始后任一模块报告解锁、起飞等状态，也会中断。地面流程在锁扣交接时复查接口位姿。空中 TF 查询失败或数据非有限数时，发送最后有效实测位姿的零速保持。TF 恢复后在原阶段从当前实测位置继续生成轨迹，保留本次固定 X 终点、Y/Z 锁定状态及接触区高度基准，重置高度差分与速度滤波历史。

TF 仍按同一共同时间查询；轨迹步长使用本地 ROS 控制时钟，不比较机载 TF 时间与地面时间，也不使用 TF 时间差作为状态转换条件。

日志输出 `phase`、`gap`、`yz`、`relative_rpy_deg`、`target_xyz`（固定参考系中的轨迹目标）、`axial_cmd`、`target_fc_z`（世界坐标中的导航高度目标）、`correction_locked`（Y/Z 是否已锁定）、`relative_vz`（滤波后的接口相对垂直速度）及 `height_limited`（本周期高度积分是否受限）。可检查目标修正是否减速，以及受阻时是否停止继续累积。

## 模块职责与验证

| 文件 | 职责 |
| --- | --- |
| `docking_guidance.py` | X/Y 相对位置修正、Z 阻尼与条件积分、预对齐/接近轨迹及到位判断 |
| `docking_reference.py` | 固定坐标转换、共同姿态平滑 |
| `assembly_alignment.py` | TF 与飞行状态读取、导航消息、人工中断 |
| `assembly_hardware.py` | 舵机准备、锁扣及合体交接 |
| `assembly_api.py` | 四个 SMACH 状态的组合 |
| `task/assembly_motion.py` | 按 module_ids 组织模块对 |

```bash
PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -m unittest discover \
  -s robots/beetle/test -p 'test_docking_*.py' -v
```

离线测试使用 ROS 替身，覆盖左右镜像、阶段转换、TF 恢复、相对高度修正、人工中断和锁扣交接。
