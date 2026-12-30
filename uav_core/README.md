## uav_core
全部飞行算法，只有头文件，不依赖 ROS。ROS 节点、Gazebo 里的内置飞控、快速仿真、强化学习、单元测试用的是同一份代码，在哪里改都一样。

| 文件 | 内容 |
| --- | --- |
| [airframe.hpp](include/uav_core/airframe.hpp) | 两种机型的质量、惯量、旋翼参数，和 [uav_description](../uav_description/README.md) 里的模型一致 |
| [flight_controller.hpp](include/uav_core/flight_controller.hpp) | 级联控制：位置、速度、姿态、角速度，结构和 PX4 一样 |
| [simple_autopilot.hpp](include/uav_core/simple_autopilot.hpp) | 内置飞控：解锁、落地判断、机载电脑断了自己悬停再降落、耗电 |
| [path_follower.hpp](include/uav_core/path_follower.hpp) | 沿航点飞：拐弯处自动减速、停留、转到指定的朝向 |
| [world_map.hpp](include/uav_core/world_map.hpp) | 障碍物地图和绕路：线路从上面翻过去，室内在平面图上绕，风机叶片之间在三维格子里找 |
| [formation.hpp](include/uav_core/formation.hpp) | 五种队形、谁去哪个位置 |
| [safety_filter.hpp](include/uav_core/safety_filter.hpp) | 避开邻机、障碍物、边界 |
| [fleet_manager.hpp](include/uav_core/fleet_manager.hpp) | 编队管理 |
| [uav_agent.hpp](include/uav_core/uav_agent.hpp) | 单机状态机 |
| [landing_pad.hpp](include/uav_core/landing_pad.hpp) | 停机坪、标识的尺寸，估计平台现在在哪里、怎么走 |
| [landing_controller.hpp](include/uav_core/landing_controller.hpp) | 降落的步骤，规则法 |
| [mlp_guidance.hpp](include/uav_core/mlp_guidance.hpp) | 用训练出来的网络代替规则法 |
| [quad_sim.hpp](include/uav_core/quad_sim.hpp)、[fast_world.hpp](include/uav_core/fast_world.hpp)、[fleet_sim.hpp](include/uav_core/fleet_sim.hpp) | 不用 Gazebo 的快速仿真，比真的时间快几百倍 |

### 编队
编队有一个虚拟的领航点，它沿航点走，每架有一个相对它的位置。没有哪一架是“长机”，谁坏了、谁走了，剩下的照样能排。

- **队形**：`line` 一字、`column` 纵队、`vee` 人字、`cross` 十字、`bracket` 环抱线路（左右两侧各一层或者两层，顶上一架）。几架都行，三架、五架试得最多
- **谁去哪个位置**：让每架要飞的距离的平方加起来最小，再一起出发、同时到。这样换位置时两两之间不会交叉，见 [Turpin 等，CAPT](https://doi.org/10.1177/0278364913515307)
- **有人跟不上**：差得越多，整个编队走得越慢，差 2 m 就停下来等
- **有人走了**：剩下的重新排；回来时先到自己位置的后面，再补进来

### 避碰
不管在做什么，最后都要过一遍 `SafetyFilter`：朝着邻机或者障碍物走的速度，不能大到刹不住。不安全就换成离原来想走的速度最近的安全速度。思路取自控制障碍函数，见 [Wang、Ames、Egerstedt](https://doi.org/10.1109/TRO.2017.2659727)。

- 两架互相让，各让一半
- 一架在另一架正下方会被下洗气流吹到，所以上下方向要离得更远
- 失联的飞机按它最后的位置再避让 30 s

### 降落
1. **飞过去**：到停机坪上方 3 m。会走的平台按它自己报告的位置飞
2. **找标识**：看不到就一圈一圈往外找
3. **对准**：跟着平台一起走，对得准、相对速度小了才往下降
4. **下降**：偏多了、看不到了就拉起来重新来。越低看不到标识的时间越不能长，平台一转弯就算不准了
5. **最后 0.3 m**：不再等标识，跟着平台的速度落下去，碰到以后压住、停桨

图像晚到 0.1 s 左右，还会漏检，所以用一个卡尔曼滤波估计平台的位置、速度、加速度，推算到现在再用。

### 单元测试

```bash
colcon test --packages-select uav_core && colcon test-result --verbose
```
