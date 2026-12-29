## line_world_launch.py
室外场景：一段 220 kV 双回线路，三基铁塔，18 串绝缘子，6 个停机坪，一个顶上带停机坪的机器人。

![线路场景](../../doc/images/line_world.jpg)

### 运行

```bash
# 终端 1：三架，内置飞控
ros2 launch uav_simu line_world_launch.py uavs:=3
# 终端 2：编队巡线，看完自己返航、写报告
ros2 launch uav_inspection line_inspection_launch.py uavs:=3
```

只想自己指挥，终端 2 换成 [fleet_launch.py](../../uav_fleet/doc/fleet_launch.md)。

```bash
# 五架，5 m/s 的风，不开界面
ros2 launch uav_simu line_world_launch.py uavs:=5 wind:=5.0 gui:=false
# 平台绕圈走，1 m/s
ros2 launch uav_simu line_world_launch.py platform_motion:=circle platform_speed:=1.0
# 用 PX4，要先装好
ros2 launch uav_simu line_world_launch.py flight:=px4
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `uavs` | `3` | 几架，1 到 5。1 号停在 H1，2 号停在 H2 |
| `model` | `x500` | |
| `flight` | `gz` | `gz` 内置飞控；`px4` 用 PX4，见 [px4_sitl_launch.md](../../uav_autopilot/doc/px4_sitl_launch.md) |
| `gui` | `true` | `false` 时不开界面 |
| `platform_motion`、`platform_speed`、`platform_size` | `still`、`0.6`、`3.0` | 平台怎么走、多快、多大的圈，见 [platform_node.md](platform_node.md) |
| `camera_rate` | `4` | 前视相机和热像仪每秒几帧，电脑慢就调小 |

别的参数（风、电量、影子等）见 [gz_world_launch.md](gz_world_launch.md#参数)，可以直接写在后面。

### 放了哪些缺陷
在 [line_220kv_scene.yaml](../config/line_220kv_scene.yaml) 里改。巡检程序不读这个文件。

| 哪里 | 什么问题 |
| --- | --- |
| T1 塔左侧中相 | 第 6 片自爆，只剩钢帽 |
| T2 塔右侧上相 | 第 3 片自爆 |
| T3 塔左侧下相 | 第 9、10 片烧黑 |
| T2 塔左侧下相 | 线夹 96 度，别的相 24 度，环境 18 度 |
| T3 塔右侧中相 | 线夹 36 度 |
