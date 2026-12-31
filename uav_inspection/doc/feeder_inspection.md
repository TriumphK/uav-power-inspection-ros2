## feeder_inspection.py
台风后勘察馈线的任务节点，由 [feeder_inspection_launch.py](feeder_inspection_launch.md) 启动，过程写在那里。流程在 [feeder_mission.py](../uav_inspection/feeder_mission.py)，抢修顺序在 [repair.py](../uav_inspection/repair.py)，怎么分活在 [share.py](../uav_inspection/share.py)。

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `uavs`、`site_file`、`speed`、`crews`、`close_look`、`folder` | | 见 launch 的说明 |

| 名字 | 方向 | 类型 |
| --- | --- | --- |
| `/inspection/results` | 发 | `uav_interfaces/msg/InspectionResult`，每定下一条结论发一条 |
| `/uavN/scan` | 服务，调用 | 让某一架开始、停止边飞边看 |
| `/uavN/inspect` | 服务，调用 | 抵近以后看一看 |
| `/fleet/command`、`/uavN/command`、`/uavN/fly_path` | 服务、动作，调用 | 指挥编队和单机 |
