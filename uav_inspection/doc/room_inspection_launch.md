## room_inspection_launch.py
供电小室巡检：几架分头去不同的房间，测温、看柜面、找人，按房间记录，看完返航、写报告。

![小室巡检](../../doc/images/room_mission.jpg)

### 运行

```bash
# 终端 1：仿真
ros2 launch uav_simu station_world_launch.py uavs:=1
# 终端 2：六个房间都看
ros2 launch uav_inspection room_inspection_launch.py uavs:=1
```

```bash
# 三架分头看，两边都写 uavs:=3
ros2 launch uav_simu station_world_launch.py uavs:=3
ros2 launch uav_inspection room_inspection_launch.py uavs:=3
# 只看高压室、继保室
ros2 launch uav_inspection room_inspection_launch.py uavs:=1 rooms:=hv,relay
```

### 过程
1. 先算好哪架去哪几个房间，让最晚完成的那架尽量早；几架错开几秒起飞
2. 进门先左右看一眼有没有人，记下人在哪里。**离人不到 2 m 的位置不过去**，那几台柜子写“旁边有人，没有过去”。室内 28 度以上时，热像分不出人和画，画上的人也会让开
3. 一次看两台柜子。没看清的当场再看一次
4. 一个房间看完，同类的柜子互相比温度。标识牌都没有找到的柜子，不知道测温量的是不是它，量到正常也写没看清
5. 自己的房间看完就先返航，不等别的

每个房间做哪些检查，写在站点配置的 `tasks` 里：`temperature` 测温，`cabinet` 机柜状态，`person` 有没有人。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `uavs` | `1` | 几架，1 到 3，和仿真里的一样 |
| `model`、`site` | `fast250`、`power_station` | 和仿真里的一样 |
| `rooms` | 空 | 只看哪几个房间，逗号隔开，空着就全看 |
| `folder`、`landing_policy`、`start`、`use_sim_time`、`rviz` | | 和 [line_inspection_launch.md](line_inspection_launch.md#参数) 一样 |
