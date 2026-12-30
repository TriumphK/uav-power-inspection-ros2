## solar_inspection.py
编队扫光伏方阵的任务节点，由 [solar_inspection_launch.py](solar_inspection_launch.md) 启动，过程写在那里。流程在 [solar_mission.py](../uav_inspection/solar_mission.py)。

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `uavs`、`site_file`、`irradiance`、`speed`、`close_look`、`folder` | | 见 launch 的说明 |

| 名字 | 方向 | 类型 |
| --- | --- | --- |
| `/inspection/results` | 发 | `uav_interfaces/msg/InspectionResult`，每定下一条结论发一条 |
| `/uavN/scan` | 服务，调用 | 让某一架开始、停止边飞边看 |
| `/uavN/inspect` | 服务，调用 | 抵近以后看一看 |
| `/fleet/command`、`/uavN/command`、`/uavN/fly_path` | 服务、动作，调用 | 指挥编队和单机 |

报告里每个支架一条总的，有问题的组件单独列出来。一块一块的编号在 `report.json` 里，没有看清的在 `unseen` 里。
