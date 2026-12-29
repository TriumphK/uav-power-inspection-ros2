## uav_fleet
编队和单机。每架运行一个 [uav_agent_node](doc/uav_agent_node.md)，整个编队运行一个 [fleet_manager_node](doc/fleet_manager_node.md)，算法都在 [uav_core](../uav_core/README.md)。

| 文件 | 作用 | 说明 |
| --- | --- | --- |
| `fleet_launch.py` | 启动单机状态机和编队管理 | [md](doc/fleet_launch.md) |
| `uav_agent_node` | 单机状态机：起飞、编队、脱队、归队、返航、降落、避碰 | [md](doc/uav_agent_node.md) |
| `fleet_manager_node` | 编队管理：队形、谁在哪个位置、整队怎么走 | [md](doc/fleet_manager_node.md) |
| `uavctl.py` | 命令行指挥 | [md](doc/uavctl.md) |
| `fleet_client.py` | 在自己的 Python 程序里指挥 | [md](doc/fleet_client.md) |

谁说了算：编队管理只算“每架该在哪里”，每架自己决定听不听。编队管理断了，每架先悬停，20 s 还没恢复就各自返航；哪一架自己的电量低了，不用问谁，直接返航。
