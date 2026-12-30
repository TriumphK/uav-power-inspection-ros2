## room_inspection.py
供电小室巡检的任务节点，由 [room_inspection_launch.py](room_inspection_launch.md) 启动，过程写在那里。流程在 [room_mission.py](../uav_inspection/room_mission.py)。

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `uavs`、`site_file`、`rooms`、`folder` | | 见 launch 的说明 |
| `person_distance` | `2.0` | 离人至少多远 m |
| `speed` | `0.0` | 飞多快 m/s，`0` 用单机配置里的 |

话题、服务和 [line_inspection.py](line_inspection.md) 一样。

人的位置是进门时看到的，之后人走动了不会马上知道，所以现在只能用在没有人作业的巡检里。
