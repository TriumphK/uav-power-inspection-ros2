## turbine_world_launch.py
风场：一台停下来的 1.5 MW 风机，叶轮直径 77 m，轮毂高 65 m，5 个停机坪，一个顶上带停机坪的机器人。

![风机场景](../../doc/images/turbine_world.jpg)

### 运行

```bash
# 终端 1：三架，内置飞控
ros2 launch uav_simu turbine_world_launch.py uavs:=3
# 终端 2：先看叶片停在哪里，再一架看一片，看完返航、写报告
ros2 launch uav_inspection turbine_inspection_launch.py uavs:=3
```

- 前面的相机装在会俯仰的云台上，可见光换成长一点的镜头（水平 29 度）。只能用 x500
- 参数和 [line_world_launch.py](line_world_launch.md#参数) 一样，别的见 [gz_world_launch.md](gz_world_launch.md#参数)

### 停在哪里、有哪些缺陷
在 [wind_turbine_scene.yaml](../config/wind_turbine_scene.yaml) 里改。巡检程序不读这个文件。

机头真的朝 185 度，叶片 A 真的停在 64 度；站点配置里写的是风机自己报的大概数：180 度、60 度。**差的这几度，叶尖就差了好几米**，所以要先看一眼。

| 叶片 | 离轮毂中心 | 哪一面 | 什么缺陷 |
| --- | --- | --- | --- |
| A | 33.6 m | 前缘 | 腐蚀，70 × 16 cm |
| A | 13.0 m | 迎风面 | 横向裂纹，36 cm |
| B | 36.4 m | 背风面 | 雷击，26 × 24 cm |
| B | 27.0 m | 前缘 | 腐蚀，36 × 13 cm |
| C | 6.2 m | 背风面 | 油污，2.6 m 长 |
| C | 21.5 m | 后缘 | 开裂，80 cm |
| C | 17.5 m | 迎风面 | 腐蚀，26 × 19 cm |

叶片上还有不是缺陷的东西：红色警示带、编号、接闪器、雨痕，识别时不应该报。

裂纹画成 2.4 cm 宽。真的裂纹细得多，**这个场景只能检查流程，不能说明细裂纹看得见**。
