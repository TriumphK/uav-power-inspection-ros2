## platform_node
顶上带停机坪的机器人：把自己的位置发到 `/pads`，再按设定的样子走。仿真的 launch 会启动它，在 `/R1` 下面。

```bash
ros2 param set /R1/platform_node speed 0.8
ros2 param set /R1/platform_node motion circle      # 运行时就能改
ros2 run uav_fleet uavctl.py land 1 R1              # 让 1 号落上去
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `motion` | `still` | `still` 不动，`line` 来回，`circle` 绕圈，`eight` 走 8 字，`wander` 随便走，`external` 听别人的 `cmd_vel` |
| `speed` | `0.6` | m/s |
| `size` | `3.0` | 半径或者长度 m |
| `pad_name`、`pad_id`、`pad_size`、`pad_height` | `R1`、`50`、`1.0`、`0.45` | 停机坪的名字、标识编号、边长、离地多高 |
| `position_noise` | `0.03` | 它自己报告的位置差多少 m |

`speed`、`size` 改了以后，要再改一次 `motion` 才生效。

### 话题

| 话题 | 方向 | 类型 |
| --- | --- | --- |
| `/R1/odom` | 收 | `nav_msgs/msg/Odometry`，机器人在 `map` 里的位姿 |
| `/R1/cmd_vel` | 发 | `geometry_msgs/msg/Twist` |
| `/pads` | 发 | `uav_interfaces/msg/LandingPad`，每秒 10 次 |

### 换成真的机器人
`motion:=external`，把机器人在 `map` 里的定位接到 `odom`。机器人和无人机的 `map` 要是同一个，差一米以内都行，最后靠相机对准。
