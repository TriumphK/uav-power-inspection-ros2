## uav_simu
仿真：七个 Gazebo 场景、会走的降落平台、不用 Gazebo 的快速仿真、自动测试。

| 文件 | 作用 | 说明 |
| --- | --- | --- |
| `line_world_launch.py` | 室外，一段 220 kV 双回线路 | [md](doc/line_world_launch.md) |
| `station_world_launch.py` | 室内，一层供电小室 | [md](doc/station_world_launch.md) |
| `solar_world_launch.py` | 室外，一片光伏方阵 | [md](doc/solar_world_launch.md) |
| `turbine_world_launch.py` | 室外，一台停着的风机 | [md](doc/turbine_world_launch.md) |
| `feeder_world_launch.py` | 室外，台风过后的一条 10 kV 馈线 | [md](doc/feeder_world_launch.md) |
| `yard_world_launch.py` | 室外，一座 110 kV 变电站 | [md](doc/yard_world_launch.md) |
| `storage_world_launch.py` | 室外，一座储能站，有一个舱在冒烟；也可以选没有险情的 | [md](doc/storage_world_launch.md) |
| `gz_world_launch.py` | 上面七个共用的，换成自己的站点时直接用它 | [md](doc/gz_world_launch.md) |
| `platform_node` | 顶上带停机坪的机器人 | [md](doc/platform_node.md) |
| `fast_sim_launch.py` | 不用 Gazebo 的快速仿真 | [md](doc/fast_sim_launch.md) |
| `fast_sim_node` | 同上，节点 | [md](doc/fast_sim_node.md) |
| `flight_trial.py` | 自动测试飞行，打印一张表 | [md](doc/flight_trial.md) |

场景不是手工搭的：启动时由 [uav_sites](../uav_sites/README.md) 的站点配置和 `config/*_scene.yaml` 现算，网格、贴图、sdf 都写到一个临时目录里。改了配置重新启动，场景就跟着变。

### 许可
`meshes/person.obj` 由 [gazebo_models](https://github.com/osrf/gazebo_models) 的 `person_standing` 减面得到，作者 Marina Kollmitz，CC BY 3.0，见 [meshes/LICENSE](meshes/LICENSE)。
