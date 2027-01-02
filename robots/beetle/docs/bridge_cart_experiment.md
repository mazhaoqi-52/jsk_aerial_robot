# BEETLE 移动载荷实验

## 两端落座过桥

### Gazebo

`bridge_sim.launch` 在同一世界中启动三台标准 Beetle，生成两岸支座，在相邻模块之间连接有刚度和阻尼的 pitch 关节。模块落座后，场景通过原有 assembly flag 接口告知飞控合体关系。旋翼由每台模块原有的 Spinal 和 Gazebo 控制器驱动。

```bash
roslaunch beetle bridge_sim.launch module_ids:=1,2,3
rosrun beetle set_unified_mode.py true --ids 1,2,3 --allocation qp
```

1. 两端落座后按 Arming，等待各模块的普通 Spinal `ARM_ON` 确认（ACK 0）。Arming 记录当前的位置和 yaw。
2. 按 Takeoff 进入支撑 `HOVER`，等待 `/beetle_bridge/diagnostics` 中的 `bridge_allocation` 报告 `active`。空桥阶段使用零小车载荷。
3. 启动小车载荷输入，然后启动小车。两个 launch 中的质量与轴距使用相同数值。

```bash
roslaunch beetle beetle_bridge.launch mass:=2.00 wheelbase:=0.24
roslaunch beetle bridge_cart.launch module_ids:=1,2,3 mass:=2.00 wheelbase:=0.24 speed:=0.10
```

`mass` 为小车及四轮总质量，`speed` 为目标行驶速度，`speed:=0` 可做静态加载实验。小车沿模块正 X 方向行驶，在末端刹车。`bridge_cart.launch` 的 observer 选项用于后文的悬空实验。

### 真机

各模块启动时给 `bringup.launch` 传入 `real_machine:=true simulation:=false bridge_mode:=true`，使用实际的 `robot_id` 与配置。桥模式使用现有 Spinal 固件的 `ARM_ON`、`ARM_OFF` 和四轴推力接口。手动完成合体、通过原有 assembly flag 流程登记成员，再使用同一 `set_unified_mode.py`，让两端外侧脚落座后进行 Arming 和 Takeoff。确认空桥 `bridge_allocation` 为 `active` 后，启动小车动捕和载荷输入。

```bash
roslaunch beetle beetle_bridge.launch real_machine:=true simulation:=false cart_id:=96 mass:=3.6
```

这条命令已包含 `load_pos.launch load_id:=96`，从 `/load/mocap/pose` 接收 `world` 中的 `geometry_msgs/PoseStamped`，将修正后的轴间中点发布到 `/beetle_bridge/load`。用遥控器驾驶实车，无需启动 `bridge_cart.launch`。若已有动捕节点，传入 `start_mocap:=false`，也可以用 `cart_pose_topic` 指定其他话题。

- 真机默认采用[初代 myAGV](https://docs.elephantrobotics.com/docs/myagv-en/2-serialproduct/2.5-myAGV.html) 的标称空车质量 3.6 kg，实验时请传入含配重、标记架的实测总质量。前轴静载占比 `front_axle_fraction` 默认 0.5。
- 按[初代 STEP](https://download.elephantrobotics.com/Product_3d_files/230918/myAGV_230918.stp) 取前后轴距 `wheelbase:=0.213844` m。动捕刚体坐标轴应与车体一致，+X 向前、+Z 向上。`mocap_offset_x/y/z` 分别表示从轴间中点指向动捕原点的车体系偏移，单位 m。默认原点在该中点正上方的顶盖平面，偏移为 (0, 0, 0.09125)。若原点再高 10 mm，传 `mocap_offset_z:=0.10125`。若原点已经在轴间中点，传 `mocap_offset_z:=0`。仿真默认偏移为零。
- 每根轴独立判定。模块局部坐标须满足 |x| ≤ 0.27 m、|y| ≤ 0.26 m，轴高相对桥面在 −0.02 至 +0.15 m 之间，才计入该轴的静载份额。这是几何判断，无法检测实际轮胎接触。检查 `/beetle_bridge/diagnostics` 的 `cart_load_on_deck_N`，双轴在桥上时应接近整车重量。收到有效载荷后，位姿过期 0.35 s 会触发停机流程，离桥后也须维持跟踪至停桨。

### 就绪提示与启动超时

- 每台模块在未解锁、本机 XYZ 定位有效且没有三级传感器故障时显示一次 `Module N is ready`。完成合体并开启统一控制后，各模块还会检查整桥的模式、TF 和定位健康状态。全部模块均未解锁且检查通过时显示 `Bridge is ready`。
- 所有参与模块需要使用支持 `/beetleN/bridge/module_status` 的版本。对端状态缺失、超过 0.5 s 或 `estimator_ready` 为假时，整桥就绪提示、解锁和启动检查都不会通过。三级传感器故障会被状态估计器锁存。排除故障、恢复数据后，需重新启动故障模块的 bringup 并重新确认合体和统一控制状态。
- 每个模块首次进入桥控制循环后，最多等待 0.5 s，供同伴进入 `HOVER` 并建立首条控制指令。该模块一旦成功发布首条指令，启动宽限期立即结束。Follower 对参考指令的有效期仍为 0.20 s。

### 控制和记录

落座控制激活后，各模块的 `/beetleN/estimated_external_wrench` 与 leader 的 `/assemble/formation_observer/est_ext_wrench` 自动更新，只供记录，无需等待空桥偏置。单机观测量在各自的 `cog` 表达，包含接口作用。整桥以各模块同步位姿差分求总动量，使用上一周期旋翼分配作为已知输入，结果在以整桥质心为原点、按 Arming 航向对齐的水平坐标系 `assembly_cog` 表达。观测量包含两岸反力、小车作用及模型误差，不能直接当作车重或接口力。

Leader 以 20 Hz 为目标频率同步各模块的实测位姿，用已知的车轴载荷和落座脚位置计算截面弯矩、剪力与两岸反力。QP 在接口载荷约束下减小各模块的最大局部 pitch，使用接缝的名义 pitch 刚度预测坡度变化，并要求每岸预测法向反力至少为 20 N。现有 unified reference 向 followers 分发逐旋翼分量，现有 `four_axes/command` 与 Spinal 执行独立推力和倾转。ROS 在 QP 和指令发布处限制单桨矢量幅值至 17 N，电压估计较低时可进一步降额。桥模式经已有 ROS 接口将板端飞行姿态增益和陀螺补偿置零，Spinal 的姿态检查和通信看门狗继续运行。

`/beetle_bridge/diagnostics` 包括预测支座反力、接口载荷、模块 pitch 和旋翼推力指令。Gazebo 两岸接触传感器位于 `/beetle_bridge/supports/left/contacts` 与 `/beetle_bridge/supports/right/contacts`，可用于验证预测反力。接缝刚度和两岸接触模型需要按实物标定。过桥完成后使用原有停桨操作，确认每台收到 `ARM_OFF` 的 ACK 1。ROS 侧数据超时或收到 Spinal 的 `FORCE_LANDING` 确认时，桥模式发送普通 `ARM_OFF`。ROS 到飞控板的连接完全中断时，板端继续执行原固件的强制降落逻辑，可能保留低推力。真机台架需要独立于该连接的停桨手段。

桥模式的两阶段 QP 共用 `controller/alloc_rate_weight`（默认 0.02）。两次求解都以**上一周期下发的推力矢量**为参考，代价增加 `0.5 * alloc_rate_weight * ||f - f_prev||²`。首次以各桨的怠速推力和零倾角为参考。该项按规划步计算，允许上载时出现较大推力变化。设为零可关闭平滑代价，求解后不再按 1.25 N 缩放指令。支座反力、接口载荷和单桨推力限制仍在 QP 内执行。

两阶段都对每桨倾转方向的推力分量增加 `0.5 * 0.04 * f_tilt²` 代价，保留各桨独立倾转能力。QP 将各桨推力投影到沿桥长的水平 X 轴，限制总和在 ±2 N 内，以减少对支座纵向摩擦的依赖。可通过 `/assemble/formation_observer/allocated_wrench_input` 的 `wrench.force.x` 查看分配结果。

### Gazebo 复测（加入倾转惩罚和纵向合力限制前）

三模块、0.24 m 轴距、0.10 m/s，使用默认刚度与阻尼。两个 launch 传入相同的 `mass`。从生成小车到末端停稳都检查接缝弯矩，其中包括上载瞬态。表中峰值是完整抵达试验在移动阶段的中位数，按 Gazebo 接缝的弹簧与阻尼计算弯矩。支撑接触按每岸相邻正反力采样间隔小于 100 ms 检查。

| 小车总质量 | 完整抵达 | 全程达标 | 接口弯矩峰值 | 最大绝对 pitch |
| --- | --- | --- | --- | --- |
| 2.10 kg | 5/5 | 5/5 | 3.14 N·m | 0.42° |
| 2.15 kg | 5/5 | 5/5 | 3.20 N·m | 0.42° |
| 5.00 kg | 5/5 | 5/5 | 5.54 N·m | 0.66° |
| 8.00 kg | 5/5 | 5/5 | 10.39 N·m | 1.21° |
| 9.50 kg | 5/5 | 5/5 | 13.32 N·m | 1.54° |
| 10.00 kg | 5/5 | 4/5 | 14.23 N·m | 1.65° |
| 10.25 kg | 5/5 | 2/5 | 14.87 N·m | 1.71° |
| 10.50 kg | 4/4 | 0/4 | 15.50 N·m | 1.77° |

上述结果选自 49 次有效主动试验。另有 3 次 Gazebo 启动异常和 3 次舵机指令数量不匹配，单独记录。10 kg 有一次上载时达到 15.19 N·m，超过 15 N·m 验收线。仿真接缝没有断裂模型，真机仍需验证上载阶跃、舵机跟踪与大倾角推力。

### 落座 Gazebo 对照（变更前的 e74ad9867）

三台模块、2.00 kg 小车、0.10 m/s，接口 pitch 刚度为 400 N·m/rad，阻尼为 8 N·m·s/rad。以下峰值取小车移动区间，接口力矩由 Gazebo 接缝转角和转速换算。

| 指标 | 关桨 | 桥面辅助 |
| --- | ---: | ---: |
| 最大绝对接口弯矩 | 22.14 N·m | 3.43 N·m |
| 最大绝对模块 pitch | 3.08° | 0.43° |

ROS 端助力测试中，小车行驶 1.17 m 后停在末端。峰值单桨指令为 16.98 N，三个模块的 Spinal 姿态修正和陀螺补偿在带载期间均为零。左右岸实测反力的 100 ms 平均值最低分别为 17.54 N 和 18.51 N，正反力样本之间的最长间隔分别为 21 ms 和 20 ms。停机指令使三个模块均返回普通 `ARM_OFF` 确认。

## Unified 悬停载荷补偿

在三机合体并切换到 unified 模式、空桥稳定悬停后，运行：

```bash
roslaunch beetle bridge_cart.launch module_ids:=1,2,3 compensate_load:=true
```

`compensate_load` 默认关闭。打开后，估计器完成空桥标定，用同一样本的法向力和压力中心构造支撑力 `Fz=N` 和力矩 `Tx=yN, Ty=-xN`，以原观测时间戳和 `assembly_cog` 坐标系发布到 `/beetle_bridge/load_estimator/support_wrench`。整队 leader 使用现有统一控制参考把结果同步给 followers。Gazebo 小车质量、位置、接触真值仅用于设置工况与评估精度。

仿真的 `bridge_support_gain` 为 0.6。控制器扣除通用外力反馈已承担的法向载荷分量，然后应用桥面补偿增益。默认要求观测器就绪、HOVER、机体倾角在 10° 以内。低于 1 N 的估计或非有限值清除支撑指令。控制端丢弃超过 0.20 s 的样本，以及超过 8 N 或力臂超过 0.85 m 的载荷。有显式任务力指令、强制降落或退出 unified 时使用原有控制流程。实机配置默认关闭该通道。

```bash
rostopic echo /beetle_bridge/load_estimator/pressure_center
rosbag record /assemble/formation_observer/est_ext_wrench /assemble/cog/odom \
  /beetle_bridge/load_estimator/pressure_center /beetle_bridge/load_estimator/normal_force \
  /beetle_bridge/load_estimator/ready /beetle_bridge/load_estimator/valid \
  /beetle_bridge/load_estimator/support_wrench \
  /beetle_bridge/cart/pose /beetle_bridge/cart/deck_speed
```

`cart/pose` 是 Gazebo 世界坐标下的小车轴间中点。落座桥的 `deck_speed` 沿生成小车时确定的水平桥轴计算，悬停桥则使用相对首模块的纵向速度。对悬停桥，可离线将轴间中点用 `/assemble/cog/odom` 投影到组合体坐标，便于比较匀速时的纵向估计和过缝时的变化。需要直接验证过缝时的压力中心，可用 Gazebo 记录各轮的法向接触力和接触点，再对接触点做力加权。轴间中点和压力中心会随前后轮分压变化而分开。

## 第一版估计

估计端订阅现有 `est_ext_wrench`。它先用 `bias_duration` 秒空桥数据求均值并冻结零偏。第一版假设悬停时 `assembly_cog` 的轴与桥面平行，$x$ 沿桥方向，$z$ 向上。令 $h$ 为桥面相对空桥组合体 CoG 的高度。下式使用同一参考点的零偏修正后 wrench。

$$
N=-F_z,\qquad x_{\mathrm{CoP}}=\frac{\tau_y-h F_x}{N},\qquad
y_{\mathrm{CoP}}=-\frac{\tau_x+hF_y}{N}.
$$

例如，一辆小车在 CoG 左侧 0.25 m 处对桥面施加 6 N 向下的力，俯仰力矩是 −1.5 N·m，因此估计的纵向压力中心是 −0.25 m。`min_normal_force` 防止小分母放大噪声。遇到明显的俯仰变化、桥面错台或车轮冲击时，应考虑桥面轴系与观测轴系的夹角以及接触动态。

## Gazebo 对照结果

三台模块按 0.52 m 间距地面合体，切换 unified QP，空桥悬停后加入 0.40 kg 小车，以 0.10 m/s 沿桥面行驶。下表来自两次均启用载荷诊断的悬停仿真，分别关闭和开启补偿。以首次车轮接触为 0 s，使用前 1.0 至 0.1 s 的空桥平均高度和姿态作为各自基准。

| 相对空桥悬停的偏差 | 关闭补偿 | 开启补偿 |
| --- | ---: | ---: |
| 过桥高度 RMS（0–13 s） | 4.89 cm | 3.06 cm |
| 过桥最大绝对高度偏差 | 6.30 cm | 5.11 cm |
| 过桥滚转 RMS | 0.124° | 0.071° |
| 过桥俯仰 RMS | 1.102° | 1.064° |
| 停车后高度 RMS（18–24 s） | 3.75 cm | 2.51 cm |
| 停车后俯仰 RMS | 0.282° | 0.089° |

精度参考取自 Gazebo 的 `~/physics/contacts`。对于四轮与模块的接触，取桥面一侧在各模块局部 Z 轴上的法向载荷，再用这些载荷对世界坐标中的接触点加权。按 0.25 s 窗口平均载荷和一阶矩，把压力中心投影至同期 `assembly_cog` 坐标系。两次过桥的参考法向力均值均为 3.89 N。估计力 RMSE 为 0.67–0.70 N，平均绝对误差为 0.21–0.22 N。运动中纵向压力中心 RMSE 为 0.37–0.38 m，有效压力中心样本约占 98%，停车后纵向误差降至 0.03–0.07 m。动态位置滞后限制了过缝时的俯仰改善。以上数字适用于本次水平直桥仿真，未用实机数据验证。

![压力中心和法向力估计与 Gazebo 接触真值对比，以及补偿开关对高度和俯仰的影响](bridge_cart_validation.png)

## 下一步加入轴距先验

把左右轮按前后轴合并。令 $x_r,x_f$ 为两轴接触点位置，$N_r,N_f$ 为对应法向载荷。两轴都接触时满足下列关系。

$$
N_r+N_f=N,\qquad x_r N_r+x_f N_f=N x_{\mathrm{CoP}},\qquad
L_{\min}\le x_f-x_r\le L_{\max},\quad N_r,N_f\ge0.
$$

因此 $x_r$ 落在 $[x_{\mathrm{CoP}}-L_{\max},x_{\mathrm{CoP}}]$，$x_f$ 落在 $[x_{\mathrm{CoP}},x_{\mathrm{CoP}}+L_{\max}]$。把这两个区间和顶板几何求交，保留满足轴距约束的接触模式。对给定的两轴候选位置，前轴分压为 $N_f=N(x_{\mathrm{CoP}}-x_r)/(x_f-x_r)$。把估计误差一并纳入候选集，取每条接缝左侧载荷和弯矩的上下界，即可给后续接口 QP 使用。若某条缝离压力中心超过 $L_{\max}$，两轴一定在同一侧。先在同一组仿真数据上检查轴距先验缩小了多少跨缝载荷区间，再接入闭环。
