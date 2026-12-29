## px4_sitl_launch.py
PX4 软件在环：每架一个 PX4、一个 [px4_autopilot_node](px4_autopilot_node.md)，再加一个 Micro XRCE-DDS Agent。

不用单独启动，仿真的 launch 加上 `flight:=px4` 就会包含它，后面的命令和用内置飞控时完全一样：

```bash
# 终端 1
ros2 launch uav_simu line_world_launch.py uavs:=3 flight:=px4
# 终端 2，等 PX4 都打印 Ready for takeoff 再启动
ros2 launch uav_inspection line_inspection_launch.py uavs:=3
```

### 先装三样东西

**1. PX4 v1.18**，用官方编译好的。照[官方说明](https://docs.px4.io/main/en/simulation/px4_sitl_prebuilt_packages.html)，deb 包应该在 GitHub 的发布页上，但是 v1.18.0 那一页没有 `px4-gazebo` 的 deb，所以从官方的 Docker 镜像里取出来：

```bash
sudo docker pull px4io/px4-sitl-gazebo:v1.18.0
id=$(sudo docker create px4io/px4-sitl-gazebo:v1.18.0)
sudo docker cp $id:/opt/px4-gazebo /opt/ && sudo docker rm $id
sudo ln -s /opt/px4-gazebo/bin/px4-gazebo /usr/local/bin/px4-gazebo
```

要用的 Gazebo 的库，ROS 2 Jazzy 里都有，`source /opt/ros/jazzy/setup.bash` 以后就找得到，不用再装。也可以自己编译 PX4，把程序写在 `px4:=` 里，例如 `px4:=$HOME/PX4-Autopilot/build/px4_sitl_default/bin/px4`，这样没有试过。

**2. Micro XRCE-DDS Agent**，PX4 和 ROS 2 之间传消息的：

```bash
git clone -b v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
cd Micro-XRCE-DDS-Agent && mkdir build && cd build
cmake .. && make -j4 && sudo make install && sudo ldconfig /usr/local/lib/
```

**3. `px4_msgs`**，版本要和 PX4 一样，放进工作空间一起编译：

```bash
cd ~/uav_ws/src
git clone -b release/1.18 https://github.com/PX4/px4_msgs.git
cd .. && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

它的消息很多，要编译几分钟到二十分钟。以前编译过 `uav_autopilot` 的，会接着把 `px4_autopilot_node` 编译出来。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `uavs`、`model` | `1`、`x500` | 几架、机型。PX4 的参数在 [config/](../config) 的 `px4_x500.yaml`、`px4_fast250.yaml` 里，启动时用环境变量传进去 |
| `start` | `0,0,0.26` | 每架一开始在哪里，`x,y,z`，几架用分号隔开。仿真的 launch 会算好 |
| `origin` | 空 | `map` 原点的 `纬度,经度,海拔`，仿真的 launch 会给。空着就按 `start` 校准 |
| `indoor` | `false` | `true`：没有卫星，位置听外面给的。仿真里是 Gazebo 的里程计 |
| `world` | `inspection` | Gazebo 场景的名字 |
| `px4`、`agent` | `px4-gazebo`、`MicroXRCEAgent` | 两个程序，装在别处就写完整路径 |

### 和内置飞控有什么不同
- 位置由 PX4 自己用仿真的卫星、IMU、磁罗盘、气压计估计
- 启动慢：开机、对准、卫星定位要十几秒到半分钟
- 水平速度环调得比 PX4 默认的快（`MPC_XY_VEL_P_ACC` 1.8 → 3.2，`MPC_XY_VEL_I_ACC` 0.4 → 0.8），追会走的平台更准，见[验证情况](../../doc/verification.md)。真机先用默认的，再一点一点加
- PX4 的参数、飞行记录存在 `~/.local/share/px4/rootfs/几号/`。参数弄乱了就删掉这个目录
- 可以用 QGroundControl 看，它会自动连上
