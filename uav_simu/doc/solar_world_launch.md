## solar_world_launch.py
光伏电站：6 排 12 个支架，672 块组件，370 kW，一个箱变，5 个停机坪，一个顶上带停机坪的机器人。

![光伏场景](../../doc/images/solar_world.jpg)

### 运行

```bash
# 终端 1：三架，内置飞控
ros2 launch uav_simu solar_world_launch.py uavs:=3
# 终端 2：并排扫一遍，有问题的抵近再看，看完返航、写报告
ros2 launch uav_inspection solar_inspection_launch.py uavs:=3
```

- 前面的可见光相机和热像仪装在会俯仰的云台上，往下转 60 度正对板面，见 [uav_gz_plugins](../../uav_gz_plugins/README.md)。只能用 x500
- 参数和 [line_world_launch.py](line_world_launch.md#参数) 一样，别的见 [gz_world_launch.md](gz_world_launch.md#参数)

### 放了哪些问题
在 [solar_farm_scene.yaml](../config/solar_farm_scene.yaml) 里改。巡检程序不读这个文件。场景按辐照 850 W/m²、环境 28 度，正常的组件 52 度。

| 组件 | 什么问题 |
| --- | --- |
| 1-1-D7 | 一片电池热斑，高 26 度 |
| 2-1-D12 | 两片电池热斑，最高的高 33 度 |
| 6-1-U11 | 一片电池热斑，高 12 度 |
| 2-2-U15 | 一个旁路二极管导通，三分之一高 7 度 |
| 5-2-D9 | 两个旁路二极管导通 |
| 3-2-U22 | 玻璃碎了，几片电池高 9 度 |
| 3-1-D20 | 一滩鸟粪 |
| 6-2-D26 | 草长起来挡住了下边 |
| 5-1-U3 | 整块没有发电，高 6.5 度 |
| 4-2-U | 整串 28 块没有发电，高 6 度 |

编号的意思：`2-1-U15` 是第 2 排、从西往东第 1 个支架、上面那一串、从西往东第 15 块。`D` 是下面那一串。

Gazebo 的热像仪内部只有 8 位，温度是一级一级的，一级 2.6 度，所以整块、整串的 6 度读出来大约是 5 度。
