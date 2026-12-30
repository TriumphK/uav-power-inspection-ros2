## yard_world_launch.py
一座 110 kV 敞开式变电站：两回进线，两台主变，单母线，四个间隔。5 个停机坪，一个顶上带停机坪的机器人。

![变电站](../../doc/images/yard_world.jpg)

### 运行

```bash
# 终端 1：三架，内置飞控
ros2 launch uav_simu yard_world_launch.py uavs:=3
# 终端 2：按间隔分开看，看完返航、写报告
ros2 launch uav_inspection yard_inspection_launch.py uavs:=3
```

- 云台上除了广角和热像仪，还有一个看表用的长焦（水平 6.9 度）。只能用 x500
- 参数和 [line_world_launch.py](line_world_launch.md#参数) 一样，别的见 [gz_world_launch.md](gz_world_launch.md#参数)

### 哪里有问题
在 [substation_110kv_scene.yaml](../config/substation_110kv_scene.yaml) 里改。巡检程序不读这个文件。

| 在哪里 | 怎么了 |
| --- | --- |
| 131 流变 B 相接头 | 92 度，别的相 34 度 |
| 1011 刀闸 C 相刀口 | 52 度 |
| 1 号主变 A 相高压套管 | 63 度 |
| 1321 刀闸 B 相 | 没有合到位，差十几度 |
| 132 开关 | 应该是热备用（分着），其实合着 |
| 132 开关 SF6 压力 | 0.53 MPa，低于报警值 |
| 102 避雷器 B 相泄漏电流 | 0.95 mA，投运时 0.70 |
| 1 号主变油位 | 3.2 格，按油温应该是 6 格左右 |
| 2 号主变油温 | 89 度 |

别的 81 项都是正常的。表盘按读数现画，指针、刻度、警戒色都有；油温表上还有一根记最高温度的红针，读的时候不能认错。

没有画的：电磁场、电晕、导线的晃动。真的变电站里磁罗盘会受干扰，见[说明](../../uav_inspection/doc/yard_inspection_launch.md#用到真机上之前)。
