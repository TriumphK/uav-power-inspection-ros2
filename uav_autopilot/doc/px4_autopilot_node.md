## px4_autopilot_node
接 PX4 的 offboard 模式，每架一个，仿真和真机一样。没有 `px4_msgs` 时不编译它，别的不受影响。

- 把目标换成 PX4 的 `TrajectorySetpoint`，把 PX4 的位置、姿态换成 `odom`（东北天、前左上）
- 先连续发一阵目标，PX4 才肯进 offboard；进去以后再解锁
- **人用遥控器切出 offboard 以后，不会再抢回来**，要落地、上锁以后重新来
- PX4 的位置从它自己开机的地方算起。飞机一开始停在已知的地方（自己的停机坪），拿它校准；第一次解锁以后不再动

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `name` | `uav1` | |
| `px4_namespace` | `/uav1` | PX4 话题的前缀，和 `PX4_UXRCE_DDS_NS` 或者 `UXRCE_DDS_NS_IDX` 一致 |
| `system_id` | `1` | PX4 的 `MAV_SYS_ID` |
| `start_position` | `[0, 0, 0]` | 开机时机体原点在 `map` 的哪里 |
| `map_yaw` | `0.0` | `map` 的 x 轴从正东逆时针转了多少 rad。真的线路按走向填 |

### 话题

| 话题 | 方向 |
| --- | --- |
| `autopilot/setpoint`、`autopilot/state`、`odom` | 和 [gz_autopilot_node](gz_autopilot_node.md) 一样 |
| `/uavN/fmu/in/` 的 `offboard_control_mode`、`trajectory_setpoint`、`vehicle_command` | 发给 PX4 |
| `/uavN/fmu/out/` 的 `vehicle_local_position`、`vehicle_attitude`、`vehicle_status`、`vehicle_land_detected`、`battery_status` | 收 PX4 的。名字后面的版本号（例如 `_v1`）按 `px4_msgs` 自动加 |

### 用在真机上
1. 飞控刷 PX4 v1.18，机载电脑用串口或者网线接上，运行 Micro XRCE-DDS Agent，见 [PX4 的说明](https://docs.px4.io/main/en/middleware/uxrce_dds)
2. 室外要用 RTK，`map_yaw` 填线路的走向，`start_position` 填停机坪的坐标；室内要用视觉里程计，把结果发给 PX4 的 `vehicle_visual_odometry`
3. 遥控器上留一个开关切出 offboard，每次飞之前先试
4. 先拆掉桨，看解锁、`odom` 的方向对不对；再单机、低高度、有人拿着遥控器飞
