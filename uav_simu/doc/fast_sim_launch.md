## fast_sim_launch.py
不用 Gazebo 的快速仿真，电脑慢、没有显卡也能试编队、脱队、降落。飞控、旋翼、风、停机坪标识的漏检和延迟都有，没有画面，用 RViz 看。

```bash
# 终端 1
ros2 launch uav_simu fast_sim_launch.py uavs:=5
# 终端 2
ros2 launch uav_fleet fleet_launch.py uavs:=5 rviz:=true
# 终端 3
ros2 run uav_fleet uavctl.py form vee --at -14 0 8
```

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `uavs`、`model`、`site` | `3`、`x500`、`line_220kv` | 和 `fleet_launch.py` 写一样的 |
| `speed` | `1.0` | 比真的时间快多少倍 |
| `wind` | `0.0` | 风速 m/s |
| `platform_motion`、`platform_speed` | `still`、`0.6` | 平台怎么走、多快 |
| `battery` | `1.0` | 一开始的电量 |
| `seed` | `1` | 随机种子 |

没有相机，所以不能做巡检；标识的识别结果是按相机看不看得到直接算出来的，`uav_landing` 不用启动。
