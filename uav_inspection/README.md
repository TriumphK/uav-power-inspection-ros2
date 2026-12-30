## uav_inspection
两种巡检任务：室外编队巡线，室内分头看小室。看完自己返航、写报告。

| 文件 | 作用 | 说明 |
| --- | --- | --- |
| `line_inspection_launch.py` | 室外编队巡线 | [md](doc/line_inspection_launch.md) |
| `room_inspection_launch.py` | 室内供电小室巡检 | [md](doc/room_inspection_launch.md) |
| `line_inspection.py`、`room_inspection.py` | 上面两个里的任务节点 | [md](doc/line_inspection.md)、[md](doc/room_inspection.md) |
| `score_report.py` | 仿真里给报告打分 | [md](doc/score_report.md) |

### 报告
默认在 `~/uav_inspection/line_日期_时间` 或者 `room_日期_时间` 里：
- `report.md`：先写有问题的，再按杆塔、房间列出每一项，附图。没看成的单独列出来，不会当成正常
- `report.json`：给别的程序用
- `images/`：有问题的小图

每一条结论定下来时，也发布到 `/inspection/results`。

### 写自己的任务
继承 [mission.py](uav_inspection/mission.py) 的 `Mission`，写 `run()`。飞行用 `self.client`（[fleet_client](../uav_fleet/doc/fleet_client.md)），看设备用 `self.look()`，结论用 `self.conclude()`，返航用 `self.go_home()`。

要加一种新的检查（例如表计读数、鸟窝）：在 `uav_perception` 的 [inspector.py](../uav_perception/uav_perception/inspector.py) 里加一个项目，站点配置的 `tasks` 里写上它的名字。
