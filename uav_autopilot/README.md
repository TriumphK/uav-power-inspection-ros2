## uav_autopilot
接飞控。两种飞控，上层看到的接口完全一样，换飞控不用改别的：

| 飞控 | 节点 | 用在 |
| --- | --- | --- |
| Gazebo 里的内置飞控 | [gz_autopilot_node](doc/gz_autopilot_node.md) | 仿真，不用装别的，默认用它 |
| PX4 | [px4_autopilot_node](doc/px4_autopilot_node.md) | 仿真里 PX4 软件在环，和真机 |

| 接口 | 方向 | 类型 |
| --- | --- | --- |
| `/uavN/autopilot/setpoint` | 上层发给飞控 | `uav_interfaces/msg/Setpoint` |
| `/uavN/autopilot/state` | 飞控报告 | `uav_interfaces/msg/AutopilotState` |
| `/uavN/odom` | 飞控报告 | `nav_msgs/msg/Odometry`，`map` 里的位姿 |

为什么选 PX4：开源、用的人最多，ROS 2 直接支持，浙大 FAST Lab 开源的 [Fast-Drone-250](https://github.com/ZJU-FAST-Lab/Fast-Drone-250) 用的也是它。实验室的飞机如果是 ArduPilot，照 [px4_autopilot_node.cpp](src/px4_autopilot_node.cpp) 写一个收发上面三个话题的节点就行。

启动 PX4 软件在环：[px4_sitl_launch.py](doc/px4_sitl_launch.md)。
