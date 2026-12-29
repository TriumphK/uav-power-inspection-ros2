## line_inspection.py
编队巡线的任务节点，由 [line_inspection_launch.py](line_inspection_launch.md) 启动，过程写在那里。流程在 [line_mission.py](../uav_inspection/line_mission.py)。

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `uavs`、`site_file`、`ambient`、`close_look`、`folder` | | 见 launch 的说明 |
| `speed` | `4.0` | 塔和塔之间飞多快 m/s |

| 名字 | 方向 | 类型 |
| --- | --- | --- |
| `/inspection/results` | 发 | `uav_interfaces/msg/InspectionResult`，每定下一条结论发一条 |
| `/uavN/inspect` | 服务，调用 | 让某一架看一看 |
| `/fleet/command`、`/uavN/command`、`/uavN/fly_path` | 服务、动作，调用 | 指挥编队和单机 |

中途想停：`Ctrl+C` 只停任务，飞机悬停在原地；再 `ros2 run uav_fleet uavctl.py home` 全部返航。
