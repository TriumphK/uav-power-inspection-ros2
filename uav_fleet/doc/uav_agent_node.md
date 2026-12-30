## uav_agent_node
一架无人机的状态机，每架一个，跑在自己的机载电脑上。

### 状态

| 状态 | 在做什么 | 怎么进来 |
| --- | --- | --- |
| `LANDED` | 停在地上，已上锁 | 落地以后 |
| `TAKEOFF` | 起飞 | 被编进队、收到起飞命令 |
| `HOLD` | 悬停待命 | 起飞到了、单独飞到了、任务做完了 |
| `FLY` | 单独飞去一个点 | `GOTO` |
| `FORMATION` | 在编队里 | 编队给了它位置 |
| `TASK` | 脱队，自己飞一段 | `/uavN/fly_path` |
| `REJOIN` | 归队 | 任务做完，或者 `JOIN` |
| `RETURN` | 返航 | `HOME`、编队解散、电量低于 25%、编队消息断了 20 s |
| `LANDING` | 降落 | 返航到了、`LAND`、电量低于 10%（就地降落） |
| `FAILSAFE` | 编队消息断了，先悬停，等恢复 | |
| `OFFLINE` | 没有定位，或者飞控没连上 | |

- 单独指挥过的飞机不再听编队的，下 `JOIN` 才回去
- 每一步的目标都要过一遍避碰，再发给飞控
- 定位丢了就不再发目标，飞控自己按失联处理：先悬停，再降落
- 起飞、降落时翻倒了（歪了 70 度以上）马上停桨；没有扶正不让起飞
- 降落没有成功会再试；自己的停机坪一直看不到标识，第二次允许按坐标落

### 参数
在 [x500.yaml](../config/x500.yaml)、[fast250.yaml](../config/fast250.yaml) 里，都写了意思。常改的：

| 参数 | x500 | fast250 | 说明 |
| --- | --- | --- | --- |
| `fly_speed` | `4.0` | `1.0` | 单独飞行、返航多快 m/s |
| `return_height`、`return_step` | `8.0`、`1.5` | `1.6`、`0.0` | 返航高度，几号机就再加几个 `return_step` |
| `battery_return`、`battery_land`、`battery_join` | `0.25`、`0.10`、`0.35` | 一样 | 低于多少返航、就地降落、不再起飞 |
| `safety.gap` | `0.8` | `0.35` | 两架的外廓之间至少隔多远 m |
| `safety.vertical` | `2.0` | `2.0` | 上下方向的距离除以它再算 |
| `landing.approach_height` | `3.0` | `1.5` | 在坪面上方多高开始找标识 m |

launch 还会给：`id` 几号机、`site_file` 站点、`map_file` 障碍物地图、`landing.policy_file` 降落用的网络。`home_pad` 是自己的停机坪，默认 `H` 加编号；`publish_tf` 默认发布 `map` 到 `uavN/base_link`。

### 话题、服务和动作
没有写 `/` 的都在 `/uavN` 下面。

| 名字 | 方向 | 类型 |
| --- | --- | --- |
| `odom`、`autopilot/state` | 收 | 飞控的位姿、状态 |
| `autopilot/setpoint` | 发 | 给飞控的目标，每秒 50 次 |
| `pad_detection` | 收 | 停机坪标识的识别结果 |
| `/fleet/states` | 收、发 | 每架的状态，每秒 25 次 |
| `/fleet/reference` | 收 | 编队的目标 |
| `/pads` | 收 | 会走的平台的位置 |
| `/site/map` | 收 | `std_msgs/msg/String`，新的障碍物地图，格式和 `map_file` 一样。飞行中收到就换，读不出来就接着用旧的 |
| `command` | 服务 | 单独指挥，见 [UavCommand](../../uav_interfaces/srv/UavCommand.srv) |
| `fly_path` | 动作 | 飞一段，见 [FlyPath](../../uav_interfaces/action/FlyPath.action) |
