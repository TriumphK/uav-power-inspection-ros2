## feeder_world_launch.py
台风过后的一条 10 kV 架空馈线：主干 11 基杆，两条支线，一共 20 基杆、19 档，5 个停机坪，一个顶上带停机坪的机器人。

![台风后的馈线](../../doc/images/feeder_world.jpg)

### 运行

```bash
# 终端 1：三架，内置飞控
ros2 launch uav_simu feeder_world_launch.py uavs:=3
# 终端 2：分头沿线勘察，抵近复核，排抢修顺序，返航、写报告
ros2 launch uav_inspection feeder_inspection_launch.py uavs:=3
```

- 前面的相机装在会俯仰的云台上，只能用 x500
- 参数和 [line_world_launch.py](line_world_launch.md#参数) 一样，别的见 [gz_world_launch.md](gz_world_launch.md#参数)

### 哪里坏了
在 [feeder_10kv_scene.yaml](../config/feeder_10kv_scene.yaml) 里改。巡检程序不读这个文件。

| 在哪里 | 怎么了 |
| --- | --- |
| K5 | 整根倒了 |
| A3 | 断在离地 3 m 的地方，上半截耷拉下来 |
| K9 | 往南歪了 14 度 |
| B4 | 往东北歪了 8 度 |
| K2 到 K3 | 挂了一块彩钢瓦 |
| K7 到 K8 | 断了两根导线 |
| K10 到 K11 | 有树倒在线上 |
| B2 到 B3 | 三根导线都断了 |

场景里还有不该报的东西：歪 1.5 度的 K2（施工误差）、线路旁边立着的树、倒在地上没有碰到线的树、吹到地上的彩钢瓦、积水、房子。

倒了、断了的杆子和落地的导线都是固定不动的，不会晃。
