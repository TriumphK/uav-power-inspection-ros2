## station_world_launch.py
室内场景：一层供电小室，走廊两边六个房间，33 台设备，3 个停机坪，一个顶上带停机坪的机器人。没有画屋顶，从上面能看到里面。

![小室场景](../../doc/images/station_world.jpg)

### 运行

```bash
# 终端 1
ros2 launch uav_simu station_world_launch.py uavs:=1
# 终端 2：一个房间一个房间看，看完返航、写报告
ros2 launch uav_inspection room_inspection_launch.py uavs:=1
```

三架分头看：两边都写 `uavs:=3`。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `uavs` | `1` | 几架，1 到 3 |
| `model` | `fast250` | x500 太大，过门不安全 |
| `flight`、`gui`、`platform_motion`、`platform_speed`、`platform_size`、`camera_rate` | `gz`、`true`、`still`、`0.3`、`1.0`、`5` | 和 [line_world_launch.md](line_world_launch.md#参数) 一样 |

### 里面有什么

| 房间 | 设备 | 检查什么 |
| --- | --- | --- |
| 高压室 `hv` | 开关柜 G01–G09 | 测温、机柜状态、有没有人 |
| 继保室 `relay` | 保护屏 P01–P06 | 同上 |
| 蓄电池室 `battery` | 电池架 B01–B04 | 测温、有没有人 |
| 低压配电室 `lv` | 低压柜 D01–D08 | 测温、机柜状态、有没有人 |
| 电容器室 `capacitor` | 电容器柜 C01–C04 | 测温、有没有人 |
| 干变室 `transformer` | 干式变压器 T01、T02 | 同上 |

放了哪些问题在 [power_station_scene.yaml](../config/power_station_scene.yaml) 里改：三处热点，两个告警灯，一台该合着却分了，一个旋钮忘了拧回“远方”，两个房间里有人。

界面上柜面的浅色圆斑是热点，方便看它在哪里。无人机的可见光相机看不到它，只有热像仪看得到。
