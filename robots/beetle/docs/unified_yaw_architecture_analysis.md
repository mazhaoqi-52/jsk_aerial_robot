# Beetle unified 模式的 yaw 控制

`controller/yaw_in_allocation` 决定 yaw PID 输出的传递路径。

| 参数值 | 分配器与 Spinal 的行为 |
| --- | --- |
| `true` | yaw PID 输出进入 `target_wrench_acc(5)`，由编队分配器处理。发给 Spinal 的 `candidate_yaw_term_` 置零，避免重复施加同一指令。 |
| `false` | `target_wrench_acc(5)` 置零。控制器根据分配矩阵伪逆的 yaw 列对 PID 输出缩放，通过 `angles[2]` 发给 Spinal。 |

`BeetleControl.yaml` 为真机设置 `yaw_in_allocation: true`。`BeetleControl_sim.yaml` 未指定该参数，未另行覆盖时使用控制器默认值 `false`。

## PID 调参

两份配置的 `controller/unified_yaw` 都定义了编队 yaw 的 P、I、D 增益和输出限幅。进入 unified 模式时，控制器保存独立模式的参数并应用编队参数，退出时恢复。两条分配路径共用这组编队增益。

运行时可在 `rqt_reconfigure` 的对应模块命名空间中调整参数。独立模式使用 `controller/yaw`，编队模式使用 `controller/unified_yaw`。
