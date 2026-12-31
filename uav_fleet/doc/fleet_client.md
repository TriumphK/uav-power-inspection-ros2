## fleet_client.py
在自己的 Python 程序里指挥编队和单机。[uav_inspection](../../uav_inspection/README.md) 的七种巡检就是用它写的。

```python
import rclpy
from rclpy.node import Node
from uav_fleet.fleet_client import FleetClient, spin_in_background, waypoint

rclpy.init()
node = Node('my_mission')
client = FleetClient(node)
spin_in_background(node)

client.wait_ready([1, 2, 3])
client.form('vee', [1, 2, 3], spacing=4.0, at=(-14, 0, 8), yaw=0.0)
client.wait(client.formed, 60.0)                                    # 等排好

flight = client.fly_path(2, [waypoint(-20, -12, 5, yaw=0.0, hold=5.0)], rejoin=True)     # 2 号脱队
client.wait(lambda: flight.holding, 60.0)                           # 到了，这时可以拍照
client.wait(lambda: flight.done, 60.0)

client.home()
```

| 函数 | 作用 |
| --- | --- |
| `states`、`reference` | 每架最近的状态、编队的目标 |
| `wait_ready(几架)`、`not_ready(几架)` | 等它们都连上、可以起飞；没有等到的话，是哪一架、为什么 |
| `wait(条件, 几秒)`、`sleep(几秒)` | 按仿真时间等。收到第一条 `/clock` 才开始算，所以仿真早就开着、程序后启动也没有关系 |
| `form`、`move`、`pattern`、`hold`、`resume`、`home` | 指挥编队，返回（成不成，原因） |
| `takeoff`、`goto`、`land`、`join`、`command` | 指挥一架 |
| `fly_path` | 让一架自己飞一段，返回 `Flight`，看它的 `reached`、`holding`、`done` |

DDS 偶尔会丢服务的答复，所以都有超时，没有收到就重发。
