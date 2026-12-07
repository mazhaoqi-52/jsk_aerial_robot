# BEETLE 移动载荷仿真

## 运行

先在 Gazebo Classic 中手动完成直线合体，并让整队恢复水平悬停。默认桥面取标准 BEETLE 模型的顶面碰撞盒。在已加载同一 ROS workspace 的新终端运行下面的命令。

```bash
roslaunch beetle bridge_cart.launch module_ids:=1,2,3 mass:=0.40 speed:=0.10
```

`mass` 是小车及四轮的总质量，单位 kg。`speed` 是目标滚动速度，单位 m/s。`speed:=0` 可做单点配重实验。`module_ids` 填实际合体成员，顺序任意。从 `n_module_test.launch` 启动时可以省略它。小车从沿模块 `+X` 排序得到的第一个模块出发，驶过接缝后在末端模块上刹车。用 `wheelbase`、`start_x` 和 `deck_z` 调整轴距、首模块内的起点和桥面离模型原点的高度，单位 m。停止 launch 会删除这一轮由它生成的小车。

默认先用 formation-wide observer 做空桥标定，再生成小车。完成 LF 对照或只测试小车时，加 `estimate_load:=false`。做空桥标定时，先完成统一控制切换并等悬停稳定。如果改了顶板或电池配置，分别校准用于生成小车的 `deck_z` 和用于估计的 `deck_height_above_cog`。

```bash
rostopic echo /beetle_bridge/load_estimator/pressure_center
rosbag record /assemble/formation_observer/est_ext_wrench /assemble/cog/odom \
  /beetle_bridge/load_estimator/pressure_center /beetle_bridge/load_estimator/normal_force \
  /beetle_bridge/load_estimator/ready /beetle_bridge/load_estimator/valid \
  /beetle_bridge/cart/pose /beetle_bridge/cart/deck_speed
```

`cart/pose` 是 Gazebo 世界坐标下的小车轴间中点，`deck_speed` 是相对首模块的实际纵向速度。离线将轴间中点用 `/assemble/cog/odom` 投影到组合体坐标，便于比较匀速时的纵向估计和过缝时的变化。需要直接验证过缝时的压力中心，可用 Gazebo 记录各轮的法向接触力和接触点，再对接触点做力加权。轴间中点和压力中心会随前后轮分压变化而分开。

## 第一版估计

估计端订阅现有 `est_ext_wrench`。它先用 `bias_duration` 秒空桥数据求均值并冻结零偏。第一版假设悬停时 `assembly_cog` 的轴与桥面平行，$x$ 沿桥方向，$z$ 向上。令 $h$ 为桥面相对空桥组合体 CoG 的高度。下式使用同一参考点的零偏修正后 wrench。

$$
N=-F_z,\qquad x_{\mathrm{CoP}}=\frac{\tau_y-h F_x}{N},\qquad
y_{\mathrm{CoP}}=-\frac{\tau_x+hF_y}{N}.
$$

例如，一辆小车在 CoG 左侧 0.25 m 处对桥面施加 6 N 向下的力，俯仰力矩是 −1.5 N·m，因此估计的纵向压力中心是 −0.25 m。`min_normal_force` 防止小分母放大噪声。这一版是诊断估计，结果独立于小车质量、速度和仿真真值。遇到明显的俯仰变化、桥面错台或车轮冲击时，应先把 wrench 转到实际桥面轴系，再考虑垂向接触力和动态误差。

## 下一步加入轴距先验

把左右轮按前后轴合并。令 $x_r,x_f$ 为两轴接触点位置，$N_r,N_f$ 为对应法向载荷。两轴都接触时满足下列关系。

$$
N_r+N_f=N,\qquad x_r N_r+x_f N_f=N x_{\mathrm{CoP}},\qquad
L_{\min}\le x_f-x_r\le L_{\max},\quad N_r,N_f\ge0.
$$

因此 $x_r$ 落在 $[x_{\mathrm{CoP}}-L_{\max},x_{\mathrm{CoP}}]$，$x_f$ 落在 $[x_{\mathrm{CoP}},x_{\mathrm{CoP}}+L_{\max}]$。把这两个区间和顶板几何求交，保留满足轴距约束的接触模式。对给定的两轴候选位置，前轴分压为 $N_f=N(x_{\mathrm{CoP}}-x_r)/(x_f-x_r)$。把估计误差一并纳入候选集，取每条接缝左侧载荷和弯矩的上下界，即可给后续接口 QP 使用。若某条缝离压力中心超过 $L_{\max}$，两轴一定在同一侧。先在同一组仿真数据上检查轴距先验缩小了多少跨缝载荷区间，再接入闭环。
