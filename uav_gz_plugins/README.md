## uav_gz_plugins
Gazebo Harmonic 插件：内置飞控。不装 PX4 时用它，`flight:=gz` 就是它。

每个物理步（4 ms）算一次，直接给四个电机转速，所以电脑慢、仿真慢也不影响飞得稳不稳。算法是 [uav_core](../uav_core/README.md) 的 `SimpleAutopilot`。

### 参数
写在模型的 `<plugin filename="uav_autopilot_system" name="uav_gz_plugins::AutopilotSystem">` 里：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `<airframe>` | `x500` | `x500` 或者 `fast250` |
| `<battery>` | `1.0` | 一开始的电量，0 到 1 |
| `<battery_faster>` | `1.0` | 耗电比真的快多少倍，试电量低时用 |
| `<link>` | `base_link` | 控制哪个连杆 |

### 话题
Gazebo 的话题，由 [gz_autopilot_node](../uav_autopilot/doc/gz_autopilot_node.md) 换成 ROS 的。

| 话题 | 类型 | 内容 |
| --- | --- | --- |
| `/model/uavN/autopilot/setpoint` | `gz.msgs.Float_V` | 解锁、停桨、位置 3 个、速度 3 个、加速度 3 个、航向、转弯速度，一共 13 个数 |
| `/model/uavN/autopilot/state` | `gz.msgs.Float_V` | 已解锁、听机载电脑的、在地上、电量、推力，每秒 20 次 |
