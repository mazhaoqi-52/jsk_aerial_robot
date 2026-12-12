# BEETLE 移动载荷仿真

## 运行

先用 `roslaunch beetle bridge_sim.launch` 启动两端落座的柔性桥。在已加载同一 ROS workspace 的另一个终端运行下面的命令。

```bash
roslaunch beetle bridge_cart.launch module_ids:=1,2,3 mass:=0.40 speed:=0.10
```

`mass` 是小车及四轮的总质量，单位 kg。`speed` 是目标滚动速度，单位 m/s。`speed:=0` 可做单点配重实验。`module_ids` 填实际合体成员，顺序任意。从 `bridge_sim.launch` 或 `n_module_test.launch` 启动时可以省略它。小车从沿模块 `+X` 排序得到的第一个模块出发，驶过接缝后在末端模块上刹车。用 `wheelbase`、`start_x` 和 `deck_z` 调整轴距、首模块内的起点和桥面离模型原点的高度，单位 m。停止 launch 会删除这一轮由它生成的小车。

默认直接生成小车。对已在悬停的合体桥，可加 `estimate_load:=true` 启用 formation-wide observer 载荷诊断。启用诊断或补偿时，小车会等待空桥标定，因此应先完成统一控制切换并等待悬停稳定。如果改了顶板或电池配置，分别校准用于生成小车的 `deck_z` 和用于估计的 `deck_height_above_cog`。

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
