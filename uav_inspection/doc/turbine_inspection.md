## turbine_inspection.py
看风机叶片的任务节点，由 [turbine_inspection_launch.py](turbine_inspection_launch.md) 启动，过程写在那里。流程在 [turbine_mission.py](../uav_inspection/turbine_mission.py)。

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `uavs`、`site_file`、`speed`、`close_look`、`folder` | | 见 launch 的说明 |

| 名字 | 方向 | 类型 |
| --- | --- | --- |
| `/site/map` | 发，后来的也收得到 | `std_msgs/msg/String`，看准叶片以后的障碍物地图，每架的状态机收到就换 |
| `/inspection/results` | 发 | `uav_interfaces/msg/InspectionResult`，每定下一条结论发一条 |
| `/uavN/scan` | 服务，调用 | 让某一架开始、停止边飞边看 |
| `/uavN/inspect` | 服务，调用 | 看叶片停在哪里，抵近以后看一看 |
| `/fleet/command`、`/uavN/command`、`/uavN/fly_path` | 服务、动作，调用 | 指挥编队和单机 |

没有认出来叶片停在哪里时，看三次还不行就返航，不往前飞。
