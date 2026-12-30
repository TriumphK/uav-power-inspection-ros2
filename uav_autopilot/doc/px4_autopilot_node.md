## px4_autopilot_node
接 PX4 的 offboard 模式，每架一个，仿真和真机一样。没有 `px4_msgs` 时不编译它，别的不受影响。

- 把目标换成 PX4 的 `TrajectorySetpoint`，把 PX4 的位置、姿态换成 `odom`（东北天、前左上）
- 先连续发一阵目标，PX4 才肯进 offboard；进去以后再解锁
- **人用遥控器切出 offboard 以后，不会再抢回来**，要落地、上锁以后重新来
- PX4 的位置从它自己开机的地方算起，要对到 `map` 上，有三种办法：
  - 室外：`map_origin` 给出 `map` 原点的纬度、经度、海拔，直接对。要用 RTK
  - 室内：视觉里程计或者动捕给 PX4 的位置本来就是 `map` 里的，`external_position` 设成 `true`
  - 都没有时，按飞机一开始停在 `start_position` 校准，第一次解锁以后不再动。起飞前高度估计还没有稳的话，会带着这个误差飞
- 没有飞过之前，报告的位置和 `start_position` 差得多就不让起飞
- 起飞前要等 PX4 自己的飞行前检查通过。这个检查看的是它现在的模式，刚开机是悬停模式，要有卫星定位，所以室内（`external_position`）先不看，切进 offboard 以后再看；没有通过，PX4 不会解锁
- 没有准备好时，原因写在 `autopilot/state` 和 `/fleet/states` 里，用 `uavctl.py status` 看得到

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `name` | `uav1` | |
| `px4_namespace` | `/uav1` | PX4 话题的前缀，和 `PX4_UXRCE_DDS_NS` 或者 `UXRCE_DDS_NS_IDX` 一致 |
| `system_id` | `1` | PX4 的 `MAV_SYS_ID` |
| `start_position` | `[0, 0, 0]` | 开机时机体原点在 `map` 的哪里 |
| `map_origin` | 空 | `map` 原点的 `[纬度, 经度, 海拔]`，度、m。海拔要和 PX4 用的一样（平均海平面） |
| `map_yaw` | `0.0` | `map` 的 x 轴从正东逆时针转了多少 rad。真的线路按走向填 |
| `external_position` | `false` | `true`：PX4 的位置是外面给的，已经是 `map` 里的 |
| `start_tolerance` | `1.0` | 起飞前位置最多和起点差多少 m，`0` 不检查 |

### 话题

| 话题 | 方向 |
| --- | --- |
| `autopilot/setpoint`、`autopilot/state`、`odom` | 和 [gz_autopilot_node](gz_autopilot_node.md) 一样 |
| `/uavN/fmu/in/` 的 `offboard_control_mode`、`trajectory_setpoint`、`vehicle_command` | 发给 PX4 |
| `/uavN/fmu/out/` 的 `vehicle_local_position`、`vehicle_attitude`、`vehicle_status`、`vehicle_land_detected`、`battery_status` | 收 PX4 的。名字后面的版本号（例如 `_v1`）按 `px4_msgs` 自动加 |

### 用在真机上
1. 飞控刷 PX4 v1.18，机载电脑用串口或者网线接上，运行 Micro XRCE-DDS Agent，见 [PX4 的说明](https://docs.px4.io/main/en/middleware/uxrce_dds)
2. 室外要用 RTK，`map_origin` 填选作原点的那个地方的经纬度、海拔，`map_yaw` 填线路的走向，`start_position` 填停机坪的坐标；室内要用视觉里程计，把结果发给 PX4 的 `vehicle_visual_odometry`，`external_position` 设成 `true`
3. 遥控器上留一个开关切出 offboard，每次飞之前先试
4. 要落到会走的平台上，还要改三个 PX4 的参数，因为 PX4 默认停着的时候地面不动。再起飞以前，先让平台停下来两三秒
   - `IMU_GYRO_CAL_EN` 设成 `0`：不然平台转弯会被当成陀螺仪的零偏
   - `LNDMC_XY_VEL_MAX` 设得比平台快：默认 1.5 m/s，超过就不算落地，桨停不下来
   - `EKF2_GPS_CHECK` 从 `2047` 改成 `1887`：不然平台在走会被当成卫星定位在漂，定位停用十几秒
5. 先拆掉桨，看解锁、`odom` 的方向对不对；再单机、低高度、有人拿着遥控器飞
