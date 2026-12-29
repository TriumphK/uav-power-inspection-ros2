## flight_trial.py
自动测试飞行，一项一项做，最后打印一张表。位置都用仿真的真值算。

```bash
# 终端 1
ros2 launch uav_simu line_world_launch.py uavs:=3
# 终端 2
ros2 launch uav_fleet fleet_launch.py uavs:=3
# 终端 3
ros2 launch uav_landing landing_marker_launch.py uavs:=3
# 终端 4
ros2 run uav_simu flight_trial.py --uavs 3
```

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `--uavs`、`--model`、`--site` | `3`、`x500`、`line_220kv` | 和仿真里的一样 |
| `--items` | 全部 | 做哪几项，见下表 |
| `--speeds` | `0.5 1.0` | 平台走多快 m/s，每种走直线、绕圈各落一次 |
| `--size` | `4.0` | 平台走的半径或者长度 m |

| 项目 | 做什么 | 怎样算通过 |
| --- | --- | --- |
| `form` | 起飞排人字，再换一字、纵队、十字 | 停稳以后最大偏差小于 0.6 m |
| `move` | 整队走一圈，高低、转弯都有 | 路上最大偏差小于 1.5 m |
| `split` | 2 号脱队飞去一个点，停 3 s，自己归队 | 到点偏差小于 0.5 m，回来以后重新排好 |
| `single` | 单独指挥最后一架，别的不动，再叫回来 | 到点、朝向都对，编队没有散 |
| `pad` | 1 号落到 H9 | 离标识中心小于边长的四分之一 |
| `platform` | 1 号落到平台上：停着、直着走、绕圈 | 离标识中心小于边长的 0.3 倍，落稳以后不滑走 |
| `home` | 全部返航 | 都落在自己的停机坪上，偏差小于 0.25 m |

最后还有两项：飞着的时候两两之间最近多少，离障碍物的安全距离最少还剩多少。
