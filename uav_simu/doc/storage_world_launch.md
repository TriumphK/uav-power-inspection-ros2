## storage_world_launch.py
一座预制舱式储能站：两排十二个 20 尺的电池舱，中间三台变流升压一体舱，主控楼、围墙。5 个停机坪，一个顶上带停机坪的机器人。

![储能站](../../doc/images/storage_world.jpg)

### 运行

```bash
# 终端 1：三架，内置飞控
ros2 launch uav_simu storage_world_launch.py uavs:=3
# 终端 2：一个舱一个舱地看；发现冒烟就退出去，一架在上风侧盯着
ros2 launch uav_inspection storage_inspection_launch.py uavs:=3 wind_toward:=0.0
```

- 想看平时没有险情的样子，加上 `scene:=storage_station_quiet_scene`：没有舱冒烟，别的问题一样
- 前面的相机装在会俯仰的云台上，只能用 x500
- 参数和 [line_world_launch.py](line_world_launch.md#参数) 一样，别的见 [gz_world_launch.md](gz_world_launch.md#参数)

### 哪里有问题
在 [storage_station_scene.yaml](../config/storage_station_scene.yaml) 里改。巡检程序不读这个文件。

| 在哪里 | 怎么了 |
| --- | --- |
| B6 电池舱 | **在冒烟**，南面有一片 82 度 |
| B2 电池舱北面 | 有一片 40 度，别的舱 26 度 |
| A2 液冷机组 | 停了，没有在散热 |
| A4 电池舱北面第 2 扇门 | 没有关好 |
| P1 变流器柜 | 有一片 58 度，别的 33 度 |
| 站里 | 有三个人，其中两个离冒烟的舱不到 46 m |

### 烟是怎么画的
- 九十团半透明的烟从舱顶的泄爆口冒出来，往下风侧飘，越远越大越淡。默认往 x 正方向飘；启动时开了风（`wind`、`wind_yaw`）就跟着风走
- 烟是不动的，不会一阵一阵地冒，温度也不会变。“还在升温”“烟越来越大”这些，**这个场景考不了**
- Gazebo 的热像仪把半透明的烟当成不透明的，温度和环境一样，**烟后面的热点它看不到**。真的烟，热像仪能看穿一些，仿真里比真的难
- 没有画明火
