## uav_inspection
七种巡检任务：编队巡线，分头看供电小室，并排扫光伏方阵，一架一片看风机叶片，台风后勘察馈线，按间隔看变电站，看储能站。看完自己返航、写报告。

| 文件 | 作用 | 说明 |
| --- | --- | --- |
| `line_inspection_launch.py` | 室外编队巡线 | [md](doc/line_inspection_launch.md) |
| `room_inspection_launch.py` | 室内供电小室巡检 | [md](doc/room_inspection_launch.md) |
| `solar_inspection_launch.py` | 编队扫光伏方阵 | [md](doc/solar_inspection_launch.md) |
| `turbine_inspection_launch.py` | 编队看风机叶片 | [md](doc/turbine_inspection_launch.md) |
| `feeder_inspection_launch.py` | 台风后勘察馈线，排抢修顺序 | [md](doc/feeder_inspection_launch.md) |
| `yard_inspection_launch.py` | 变电站：测温、读表、看刀闸 | [md](doc/yard_inspection_launch.md) |
| `storage_inspection_launch.py` | 储能站：测温、看门、发现冒烟以后退出来盯着 | [md](doc/storage_inspection_launch.md) |
| `line_inspection.py`、`room_inspection.py`、`solar_inspection.py`、`turbine_inspection.py` | 前四个里的任务节点 | [md](doc/line_inspection.md)、[md](doc/room_inspection.md)、[md](doc/solar_inspection.md)、[md](doc/turbine_inspection.md) |
| `feeder_inspection.py`、`yard_inspection.py`、`storage_inspection.py` | 后三个里的任务节点 | [md](doc/feeder_inspection.md)、[md](doc/yard_inspection.md)、[md](doc/storage_inspection.md) |
| `score_report.py` | 仿真里给报告打分 | [md](doc/score_report.md) |

### 报告
默认在 `~/uav_inspection/line_日期_时间` 里，别的几种开头是 `room`、`solar`、`turbine`、`feeder`、`yard`、`storage`：
- `report.md`：先写有问题的，再按杆塔、房间、支架、叶片、间隔、电池舱列出每一项，附图。没看成的单独列出来，不会当成正常
- `report.json`：给别的程序用
- `images/`：有问题的小图

每一条结论定下来时，也发布到 `/inspection/results`。

### 相机坏了，或者看不清
镜头盖没有摘、相机断线、图卡住、热像仪没有数据，识别节点会答复“没有能用的图”，那一项写成没看成。一架连着几次都没有看成，报告最前面写出来，也不再派它去抵近看别的地方：
- 储能站：看不清就不往前飞，自己先回去，它没有看的舱由别的看。起雾、镜头脏了、位置不对，画面和舱对不上，也这样办
- 热像图一片平，什么都分不出来的（正隔着烟、隔着雾，或者热像仪在校准），温度写成没看清
- 变电站：后面的设备不再过去看，写成没看成
- 馈线：有没看清的杆子、档的那一段，不会写成可以先送电

### 写自己的任务
继承 [mission.py](uav_inspection/mission.py) 的 `Mission`，写 `run()`。飞行用 `self.client`（[fleet_client](../uav_fleet/doc/fleet_client.md)），停下来看用 `self.look()`，边飞边看用 `self.scan_on()`、`self.scan_off()`，一个一个地方去看用 `self.tour()`，几件活分给几架用 [share.py](uav_inspection/share.py) 的 `share()`，结论用 `self.conclude()`，返航用 `self.go_home()`。

要加一种新的检查（例如鸟窝、异物）：在 `uav_perception` 的 [inspector.py](../uav_perception/uav_perception/inspector.py) 里加一个项目，站点配置的 `tasks` 里写上它的名字。
