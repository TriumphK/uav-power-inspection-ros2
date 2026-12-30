## fleet_launch.py
启动编队：每架一个 `uav_agent_node`，再加一个 `fleet_manager_node`。障碍物地图、环抱队形的尺寸由站点配置算出来。

### 运行

```bash
# 终端 1：仿真，Gazebo 或者不用显卡的快速仿真，二选一
ros2 launch uav_simu line_world_launch.py uavs:=3
ros2 launch uav_simu fast_sim_launch.py uavs:=3
# 终端 2：编队
ros2 launch uav_fleet fleet_launch.py uavs:=3 rviz:=true
# 终端 3：认停机坪的标识，快速仿真不用
ros2 launch uav_landing landing_marker_launch.py uavs:=3
# 终端 4：指挥
ros2 run uav_fleet uavctl.py form vee --at -14 0 8
```

更多命令见 [uavctl.md](uavctl.md)。加上 `rviz:=true` 看到的，五架排成人字：

![RViz](../../doc/images/rviz.jpg)

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `uavs` | `3` | 几架，和仿真里的一样 |
| `first` | `1` | 从几号开始 |
| `model` | `x500` | `x500` 或者 `fast250`，用 `config/` 里同名的 yaml |
| `site` | `line_220kv` | `uav_sites/config` 里的站点，或者自己的配置文件的路径 |
| `avoid` | `true` | 避开站点里的障碍物。`false` 时只避开别的飞机 |
| `manager` | `true` | 启不启动编队管理 |
| `landing_policy` | 空 | 降落用的网络文件，例如 `uav_rl_landing` 的 `policies/landing.txt`；空着就用规则法 |
| `use_sim_time` | `true` | 真机上改成 `false` |
| `rviz` | `false` | 开 RViz，看每架在哪里、该在哪里 |

### 用在真机上
每架的机载电脑只启动自己的：`uavs:=1 first:=几号 manager:=false use_sim_time:=false`；编队管理在地面站或者其中一架上启动一个。几台电脑要在同一个局域网、同一个 `ROS_DOMAIN_ID`，时间要对好（chrony 或者 PTP）。
