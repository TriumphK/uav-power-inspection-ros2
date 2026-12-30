## storage_inspection.py
储能站巡检的任务节点，由 [storage_inspection_launch.py](storage_inspection_launch.md) 启动，过程写在那里。流程在 [storage_mission.py](../uav_inspection/storage_mission.py)。

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `uavs`、`site_file`、`ambient`、`wind_toward`、`watch`、`speed`、`folder` | | 见 launch 的说明 |

| 名字 | 方向 | 类型 |
| --- | --- | --- |
| `/site/map` | 发，后来的也收得到 | `std_msgs/msg/String`，障碍物地图。出了险情，换成加了警戒范围的 |
| `/inspection/results` | 发 | `uav_interfaces/msg/InspectionResult`，每定下一条结论发一条 |
| `/uavN/inspect` | 服务，调用 | 让某一架看一看：测温、看门、看有没有烟、找人 |
| `/fleet/command`、`/uavN/command`、`/uavN/fly_path` | 服务、动作，调用 | 指挥编队和单机 |
