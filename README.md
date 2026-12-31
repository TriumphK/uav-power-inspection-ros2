## uav-power-inspection-ros2
无人机电力巡检，ROS 2 仿真和控制工程。一到五架旋翼无人机，编队飞、单独飞、脱队做任务、自己归队、降落到会走的机器人上。

- **编队**：人字、一字、纵队、十字、环抱线路五种队形，飞行中随时换；任何一架都能单独指挥，叫回来就归队。每架自己避开别的飞机和障碍物，见 [uav_fleet](uav_fleet/README.md)
- **室外巡线**：编队沿 220 kV 双回线路走，两侧同时看绝缘子和线夹；发现有问题的，派一架脱队抵近再看，编队不停。见 [uav_inspection](uav_inspection/README.md)
- **室内供电小室**：几架分头去不同的房间，测温、看柜子的指示灯和旋钮、找有没有人，按房间记录。人旁边不过去
- **光伏电站**：几架并排，一架看一排，一边飞一边看每块组件的温度，不用停；有问题的分头抵近再看，最后估一估少发多少电
- **风机叶片**：先在机头前面看一眼，算出叶片停在哪个角度；再一架一片，沿着叶片飞四趟，找腐蚀、裂纹、雷击，给出离叶根多远、在哪一面、多大、什么等级
- **台风后的配网灾损勘察**：几架分段沿 10 kV 馈线飞，找倒杆、歪杆、断线、倒在线上的树、挂在线上的彩钢瓦；报告写哪几段现在就能送电，剩下的先修哪一段
- **室外变电站**：按间隔分工，在 10.6 m 高斜着往下看。接头测温，长焦读 SF6、泄漏电流、油温、油位，看刀闸、开关合没合到位
- **储能站**：一个舱一个舱地测温、看舱门；去远处的舱先在 28 m 外看一眼；发现冒烟就报警，几架都退到 25 m 以外，留一架在上风侧盯着，别的把外面的舱看完
- **机载识别**：全在机载电脑的 CPU 上算，不用显卡，只回传文字和有问题的小图。图坏了、起雾了、没有看清的单独列出来，不当成正常。见 [uav_perception](uav_perception/README.md)
- **定点降落**：停机坪上贴大码套小码的标识，固定的、会走的都能落，见 [uav_landing](uav_landing/README.md)。追会走的平台有两种算法，二选一：调好的规则，强化学习训练出来的网络，见 [uav_rl_landing](uav_rl_landing/README.md)
- **飞控**：PX4，或者不用装 PX4 的内置飞控，接口一样，见 [uav_autopilot](uav_autopilot/README.md)

代码写法和 [elevator-robot-ros2](https://github.com/TriumphK/elevator-robot-ros2) 一样，每个 launch 和可执行程序都有一份 md 说明，放在各功能包的 `doc/` 目录下。

**现在只在仿真里跑通了，没有上过真机。**

### 运行效果

![三架编队巡线](doc/images/line_mission.jpg)

| 供电小室 | 抵近看绝缘子 | 落到会走的平台上 |
| --- | --- | --- |
| ![供电小室](doc/images/station_world.jpg) | ![抵近看绝缘子](doc/images/line_scout.jpg) | ![落到会走的平台上](doc/images/platform.jpg) |

| 三架并排扫光伏 | 三架各看一片叶片 |
| --- | --- |
| ![三架并排扫光伏](doc/images/solar_mission.jpg) | ![三架各看一片叶片](doc/images/turbine_mission.jpg) |

| 台风后抵近看倒了的杆子 | 变电站里看一排设备 | 储能站冒烟，在上风侧盯着 |
| --- | --- | --- |
| ![台风后抵近看倒了的杆子](doc/images/feeder_mission.jpg) | ![变电站里看一排设备](doc/images/yard_mission.jpg) | ![储能站冒烟，在上风侧盯着](doc/images/storage_mission.jpg) |

### 环境
- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic

不用显卡也能跑，只是慢一点。

### 安装和编译

```bash
# ROS 2 和 Gazebo
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-dev-tools

# 下载
mkdir -p ~/uav_ws/src && cd ~/uav_ws/src
git clone https://github.com/TriumphK/uav-power-inspection-ros2.git

# 装依赖，编译
cd ~/uav_ws
source /opt/ros/jazzy/setup.bash
sudo rosdep init    # 以前执行过就跳过
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

内存小于 8 GB 时，编译加上 `--parallel-workers 2`。PX4 不是必须的，要用时看[这里](uav_autopilot/doc/px4_sitl_launch.md)。

### 快速开始

三架编队巡线：

```bash
# 终端 1：仿真
ros2 launch uav_simu line_world_launch.py uavs:=3
# 终端 2：起飞、巡线、返航，报告写在 ~/uav_inspection 下面
ros2 launch uav_inspection line_inspection_launch.py uavs:=3
```

光伏电站、风机叶片，也是三架：

```bash
ros2 launch uav_simu solar_world_launch.py uavs:=3
ros2 launch uav_inspection solar_inspection_launch.py uavs:=3

ros2 launch uav_simu turbine_world_launch.py uavs:=3
ros2 launch uav_inspection turbine_inspection_launch.py uavs:=3
```

台风后的馈线、变电站、储能站，也是三架：

```bash
ros2 launch uav_simu feeder_world_launch.py uavs:=3
ros2 launch uav_inspection feeder_inspection_launch.py uavs:=3

ros2 launch uav_simu yard_world_launch.py uavs:=3
ros2 launch uav_inspection yard_inspection_launch.py uavs:=3

# wind_toward 是风往哪边吹，度，0 是 x 正方向
ros2 launch uav_simu storage_world_launch.py uavs:=3
ros2 launch uav_inspection storage_inspection_launch.py uavs:=3 wind_toward:=0.0
```

一架看供电小室：

```bash
ros2 launch uav_simu station_world_launch.py uavs:=1
ros2 launch uav_inspection room_inspection_launch.py uavs:=1
```

自己指挥，在线路场景里：

```bash
# 终端 1：仿真，平台绕圈走
ros2 launch uav_simu line_world_launch.py uavs:=3 platform_motion:=circle
# 终端 2：编队
ros2 launch uav_fleet fleet_launch.py uavs:=3 rviz:=true
# 终端 3：认停机坪的标识
ros2 launch uav_landing landing_marker_launch.py uavs:=3
# 终端 4
ros2 run uav_fleet uavctl.py form vee --at -14 0 8              # 起飞，排成人字
ros2 run uav_fleet uavctl.py pattern line                       # 换成一字
ros2 run uav_fleet uavctl.py task 2 -22,-12,5@3 --rejoin        # 2 号脱队飞过去，停 3 s，自己归队
ros2 run uav_fleet uavctl.py goto 3 -8,12,11                    # 单独指挥 3 号
ros2 run uav_fleet uavctl.py land 1 R1                          # 1 号落到会走的平台上
ros2 run uav_fleet uavctl.py home                               # 全部返航
```

### 想做什么，运行什么

| 想做什么 | 先启动仿真 | 再运行 | 说明 |
| --- | --- | --- | --- |
| 编队巡线，3 架或者 5 架 | `uav_simu line_world_launch.py uavs:=3` | `uav_inspection line_inspection_launch.py uavs:=3` | [md](uav_inspection/doc/line_inspection_launch.md) |
| 供电小室巡检，1 到 3 架 | `uav_simu station_world_launch.py uavs:=1` | `uav_inspection room_inspection_launch.py uavs:=1` | [md](uav_inspection/doc/room_inspection_launch.md) |
| 扫光伏方阵，1 到 5 架 | `uav_simu solar_world_launch.py uavs:=3` | `uav_inspection solar_inspection_launch.py uavs:=3` | [md](uav_inspection/doc/solar_inspection_launch.md) |
| 看风机叶片，1 到 5 架 | `uav_simu turbine_world_launch.py uavs:=3` | `uav_inspection turbine_inspection_launch.py uavs:=3` | [md](uav_inspection/doc/turbine_inspection_launch.md) |
| 台风后勘察馈线，1 到 5 架 | `uav_simu feeder_world_launch.py uavs:=3` | `uav_inspection feeder_inspection_launch.py uavs:=3` | [md](uav_inspection/doc/feeder_inspection_launch.md) |
| 变电站巡视，1 到 5 架 | `uav_simu yard_world_launch.py uavs:=3` | `uav_inspection yard_inspection_launch.py uavs:=3` | [md](uav_inspection/doc/yard_inspection_launch.md) |
| 储能站巡视，1 到 5 架 | `uav_simu storage_world_launch.py uavs:=3` | `uav_inspection storage_inspection_launch.py uavs:=3 wind_toward:=0.0` | [md](uav_inspection/doc/storage_inspection_launch.md) |
| 编队、换队形、单独指挥 | `uav_simu line_world_launch.py` | `uav_fleet fleet_launch.py`、`ros2 run uav_fleet uavctl.py` | [md](uav_fleet/doc/uavctl.md) |
| 落到停机坪、会走的平台上 | `uav_simu line_world_launch.py platform_motion:=circle` | 同上，加 `uav_landing landing_marker_launch.py` | [md](uav_landing/README.md) |
| 用强化学习的网络降落 | 同上 | 同上，`fleet_launch.py` 加上 `landing_policy:=网络文件` | [md](uav_rl_landing/README.md) |
| 用 PX4 | `uav_simu line_world_launch.py flight:=px4` | 和上面一样 | [md](uav_autopilot/doc/px4_sitl_launch.md) |
| 电脑慢，不开 Gazebo | `uav_simu fast_sim_launch.py uavs:=5` | `uav_fleet fleet_launch.py uavs:=5 rviz:=true` | [md](uav_simu/doc/fast_sim_launch.md) |
| 自动测试飞行，打印一张表 | `uav_simu line_world_launch.py` | `ros2 run uav_simu flight_trial.py` | [md](uav_simu/doc/flight_trial.md) |
| 换成自己的线路、小室、光伏方阵、风机、馈线、变电站、储能站 | 改一份 yaml | `uav_simu gz_world_launch.py site:=自己的.yaml` | [md](uav_sites/README.md) |
| 打印停机坪标识、柜子标识牌 | 不用启动 | `ros2 run uav_landing make_pad.py` | [md](uav_landing/doc/make_pad.md) |
| 重新训练降落的网络 | 不用启动 | `ros2 run uav_rl_landing train_landing` | [md](uav_rl_landing/doc/train_landing.md) |
| 重新训练看绝缘子的网络 | 不用启动 | `uav_perception/scripts/train_insulator.py` | [md](uav_perception/doc/train_insulator.md) |
| 重新训练看光伏组件、叶片的网络 | 不用启动 | `uav_perception/scripts/train_solar.py`、`train_blade.py` | [md](uav_perception/doc/train_solar.md)、[md](uav_perception/doc/train_blade.md) |
| 重新训练看灾损、看烟和舱门的网络 | 不用启动 | `uav_perception/scripts/train_feeder.py`、`train_storage.py` | [md](uav_perception/doc/train_feeder.md)、[md](uav_perception/doc/train_storage.md) |

除了写明 `ros2 run` 的，命令都是 `ros2 launch 包名 文件名`。常见问题见 [gz_world_launch.md](uav_simu/doc/gz_world_launch.md#常见问题)。

### 功能包

| 功能包 | 作用 |
| --- | --- |
| [uav_interfaces](uav_interfaces/README.md) | 消息、服务和动作 |
| [uav_core](uav_core/README.md) | 算法，和 ROS 无关：控制、编队、避碰、路线、降落、状态机、快速仿真 |
| [uav_sites](uav_sites/README.md) | 站点配置：七种站点的尺寸、设备，从哪里看 |
| [uav_description](uav_description/README.md) | 两种机型：x500、fast250，会走的平台 |
| [uav_gz_plugins](uav_gz_plugins/README.md) | Gazebo 插件：内置飞控、云台 |
| [uav_simu](uav_simu/README.md) | 七个场景、会走的平台、快速仿真、自动测试 |
| [uav_autopilot](uav_autopilot/README.md) | 接飞控：内置的、PX4 |
| [uav_fleet](uav_fleet/README.md) | 单机状态机、编队管理、命令行 |
| [uav_landing](uav_landing/README.md) | 停机坪标识：生成、识别 |
| [uav_rl_landing](uav_rl_landing/README.md) | 强化学习降落：训练、比较 |
| [uav_perception](uav_perception/README.md) | 机载识别：测温、人员、机柜、绝缘子、光伏组件、叶片、灾损、表计、刀闸、舱门、烟 |
| [uav_inspection](uav_inspection/README.md) | 七种巡检任务，报告 |
| `uav_power_inspection` | 元功能包，`colcon build --packages-up-to uav_power_inspection` 编译全部 |

更多内容：
- [验证情况](doc/verification.md)
- [参考了哪些资料](doc/references.md)

### 下一步
真机、真的设备都还没有试过。建议按这个顺序：
1. 一架 x500 加 PX4，只装向下的相机，在空地上试起飞、悬停、定点降落，[做法](uav_autopilot/doc/px4_autopilot_node.md)
2. 平台先停着，再慢慢加速，试着落上去
3. 三架在空地上排队形，间距先放到 6 m 以上
4. 用手持的相机、热像仪拍自己的线路和柜子，检查识别，重新训练看绝缘子的网络
5. 有带电设备的地方最后再去，离多远、要办什么手续，以当地规程和线路运维单位的要求为准

### 来源和许可
本仓库使用 GPL-3.0，见 [LICENSE](LICENSE)。用到的其他内容保留各自的许可：

| 内容 | 来源 | 许可 |
| --- | --- | --- |
| x500 的网格 | [PX4-gazebo-models](https://github.com/PX4/PX4-gazebo-models) | BSD 3-Clause |
| 站着的人的模型 | [gazebo_models](https://github.com/osrf/gazebo_models) 的 `person_standing`，Marina Kollmitz | CC BY 3.0 |
| 找人的网络 `yolox_nano.onnx` | [YOLOX](https://github.com/Megvii-BaseDetection/YOLOX)，Megvii | Apache-2.0 |
| 判断光伏组件的网络 `solar.onnx` 的训练图，图没有放进来 | [InfraredSolarModules](https://github.com/RaptorMaps/InfraredSolarModules)，Raptor Maps | MIT |
| 停机坪和柜子的标识码 | [AprilTag](https://github.com/AprilRobotics/apriltag) 的 `tag36h11`、`tagCustom48h12` | BSD 2-Clause |

fast250 的尺寸参照浙大 FAST 实验室开源的 [Fast-Drone-250](https://github.com/ZJU-FAST-Lab/Fast-Drone-250)，模型是自己画的，没有用它的代码和文件。
