## gz_world_launch.py
四个 Gazebo 场景共用的：由站点配置生成场景，启动 Gazebo，桥接话题，接上飞控。换成自己的站点时直接用它：

```bash
ros2 launch uav_simu gz_world_launch.py site:=/路径/我的线路.yaml scene:=/路径/我的场景.yaml model:=x500 uavs:=3
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `site` | `line_220kv` | `uav_sites/config` 里的站点，或者自己的配置文件的路径 |
| `scene` | `line_220kv_scene` | 场景里放哪些缺陷，`config/` 里的，或者自己的路径 |
| `uavs`、`model`、`flight`、`gui` | `3`、`x500`、`gz`、`true` | 见 [line_world_launch.md](line_world_launch.md#参数) |
| `wind`、`wind_yaw` | `0.0`、`1.57` | 风速 m/s，往哪边吹 rad |
| `battery`、`battery_faster` | `1.0`、`1.0` | 一开始的电量，耗电快多少倍。只有内置飞控用 |
| `position_noise` | `0.02` | 定位误差 m。只有内置飞控用 |
| `camera_rate`、`down_rate` | `4`、`15` | 前视相机和热像仪、向下的相机每秒几帧 |
| `gimbal` | 空 | `true`：前面的相机装在会俯仰的云台上，只有 x500 能装。空着看站点要不要：除了线路和小室都要 |
| `front_fov` | 空 | 前面的可见光相机看多宽 rad，只有 x500 能改。空着用站点的：风机 0.5，别的 0.873 |
| `shadows` | `true` | 要不要影子，电脑慢就关掉。小室里一直没有 |
| `platform_motion`、`platform_speed`、`platform_size` | `still`、`0.6`、`3.0` | 见 [platform_node.md](platform_node.md) |
| `camera_pose` | 空 | Gazebo 界面的视角：`x y z roll pitch yaw` |
| `folder` | 空 | 生成的场景放在哪里，空着就放临时目录。里面的 `truth.yaml` 是真实情况，打分用 |

### 话题

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| `/uavN/front/image`、`/uavN/front/camera_info` | `sensor_msgs` | 前视相机 |
| `/uavN/zoom/image`、`/uavN/zoom/camera_info` | `sensor_msgs` | 看表用的长焦，变电站才有 |
| `/uavN/thermal/image` | `sensor_msgs/msg/Image`，`mono16` | 热像仪，每一级 0.01 K，减 273.15 是度 |
| `/uavN/down/image` | `sensor_msgs/msg/Image`，`mono8` | 向下的相机 |
| `/uavN/gimbal/command` | `std_msgs/msg/Float32` | 云台往下转多少 rad，和水平面的夹角。装了云台才有 |
| `/uavN/gimbal/state` | `sensor_msgs/msg/JointState` | 云台和机身的夹角，每秒 50 次 |
| `/uavN/odom`、`/uavN/autopilot/*` | | 见 [uav_autopilot](../../uav_autopilot/README.md) |
| `/uavN/gz/odom` | `nav_msgs/msg/Odometry` | 真值，只给测试脚本用 |
| `/R1/odom`、`/R1/cmd_vel` | | 平台的真值、速度命令 |

相机的话题没有节点订阅时不桥接，Gazebo 也不渲染，所以平时很省。用 `ros2 run rqt_image_view rqt_image_view` 可以随时看。

### 常见问题
- **Gazebo 黑屏、相机没有图像**：多半是显卡驱动。先试 `export LIBGL_ALWAYS_SOFTWARE=1` 用软件渲染，能看到就是驱动的问题
- **界面一直是黑的，飞机也不动**：Gazebo 默认等界面起来才开始仿真，界面偶尔会卡在启动那一步。关掉重来
- **仿真很慢**：`gui:=false`、`camera_rate:=2`、`shadows:=false`。四核、没有显卡的电脑，三架大约是真实速度的 0.9 倍
- **飞机起飞慢一拍、偶尔收不到服务的答复**：电脑很忙时默认的 Fast DDS 会丢。换成 Cyclone DDS：`sudo apt install ros-jazzy-rmw-cyclonedds-cpp`，所有终端 `export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`
