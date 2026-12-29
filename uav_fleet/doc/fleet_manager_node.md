## fleet_manager_node
编队管理，整个编队一个。算出每架该在哪里，每秒发 50 次；不直接控制任何一架。

- 谁在编队里：看 `/fleet/states`。愿意进来的就给它位置；去做任务的、返航的、1.5 s 没有消息的，当作脱队，剩下的重新排
- 换队形、补位、归队：先算好谁去哪个位置，再一起出发、同时到
- 有人差得多，整队慢下来等

### 队形

| 名字 | 样子 |
| --- | --- |
| `line` | 一字排开 |
| `column` | 一路纵队 |
| `vee` | 人字 |
| `cross` | 十字 |
| `bracket` | 环抱线路：两侧各一层（三架）或者两层（四、五架），都朝着线路看；三架、五架时顶上还有一架 |

### 参数
在 [fleet.yaml](../config/fleet.yaml) 里，都写了意思。`bracket` 的尺寸由 launch 按线路配置算出来盖过去。

### 话题和服务

| 名字 | 方向 | 类型 |
| --- | --- | --- |
| `/fleet/states` | 收 | `uav_interfaces/msg/UavState` |
| `/fleet/reference` | 发 | `uav_interfaces/msg/FormationReference`，编队走到哪了、每架的目标 |
| `/fleet/markers` | 发 | `visualization_msgs/msg/MarkerArray`，在 RViz 里看 |
| `/fleet/command` | 服务 | `uav_interfaces/srv/FleetCommand` |

```bash
# 换成一字
ros2 service call /fleet/command uav_interfaces/srv/FleetCommand "{command: 5, pattern: line}"
```
