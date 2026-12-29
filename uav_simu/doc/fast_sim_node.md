## fast_sim_node
快速仿真的节点，由 [fast_sim_launch.py](fast_sim_launch.md) 启动，参数一样。仿真的内容在 `uav_core` 的 [fast_world.hpp](../../uav_core/include/uav_core/fast_world.hpp)。

| 话题 | 方向 | 说明 |
| --- | --- | --- |
| `/clock` | 发 | 仿真时间 |
| `/uavN/autopilot/setpoint` | 收 | 目标 |
| `/uavN/odom`、`/uavN/autopilot/state` | 发 | 带误差的定位、飞控的状态 |
| `/uavN/pad_detection` | 发 | 标识的识别结果，有漏检、延迟 |
| `/uavN/truth` | 发 | 真值 |
| `/pads` | 发 | 会走的平台的位置 |
