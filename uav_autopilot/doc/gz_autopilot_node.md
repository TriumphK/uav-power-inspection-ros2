## gz_autopilot_node
接 Gazebo 里的[内置飞控](../../uav_gz_plugins/README.md)，每架一个。仿真的 launch 加上 `flight:=gz`（默认）就会启动，一般不用单独运行。

- 把目标换成数组发给插件，把插件的状态换成 `autopilot/state`
- 定位取 Gazebo 的真值，再加上慢慢漂的误差和噪声，像 RTK 或者视觉里程计那样有一点不准

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `name` | `uav1` | 模型的名字，写在 `odom` 的 `child_frame_id` 里 |
| `position_noise` | `0.02` | 位置误差 m，标准差 |
| `velocity_noise` | `0.03` | 速度误差 m/s，标准差 |

### 话题
都在 `/uavN` 下面。

| 话题 | 方向 | 类型 |
| --- | --- | --- |
| `autopilot/setpoint` | 收 | `uav_interfaces/msg/Setpoint` |
| `autopilot/state`、`odom` | 发 | `uav_interfaces/msg/AutopilotState`、`nav_msgs/msg/Odometry` |
| `gz/setpoint` | 发 | `ros_gz_interfaces/msg/Float32Array`，桥接到插件 |
| `gz/state`、`gz/odom` | 收 | 插件的状态、Gazebo 的真值 |
