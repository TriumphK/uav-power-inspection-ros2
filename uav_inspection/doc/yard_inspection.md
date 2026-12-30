## yard_inspection.py
变电站巡检的任务节点，由 [yard_inspection_launch.py](yard_inspection_launch.md) 启动，过程写在那里。流程在 [yard_mission.py](../uav_inspection/yard_mission.py)。

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `uavs`、`site_file`、`ambient`、`speed`、`bays`、`folder` | | 见 launch 的说明 |

| 名字 | 方向 | 类型 |
| --- | --- | --- |
| `/inspection/results` | 发 | `uav_interfaces/msg/InspectionResult`，每定下一条结论发一条 |
| `/uavN/inspect` | 服务，调用 | 让某一架看一看：测温、看刀闸、读表 |
| `/fleet/command`、`/uavN/command`、`/uavN/fly_path` | 服务、动作，调用 | 指挥编队和单机 |
