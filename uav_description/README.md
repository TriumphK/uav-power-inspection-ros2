## uav_description
两种无人机的模型，用 xacro 写的 SDF。名字、装不装 GPS、相机帧率这些是参数，启动仿真时展开。

| | [x500](sdf/x500.sdf.xacro) | [fast250](sdf/fast250.sdf.xacro) |
| --- | --- | --- |
| 用在 | 室外的六个场景 | 室内小室 |
| 来自 | PX4 官方仿真的 [x500](https://github.com/PX4/PX4-gazebo-models)，Holybro X500 V2 | 照浙大 FAST Lab 的 [Fast-Drone-250](https://github.com/ZJU-FAST-Lab/Fast-Drone-250) 建的 |
| 轴距 | 500 mm | 250 mm |
| 重量 | 2.18 kg，加了相机 | 1.25 kg，加了桨保护 |
| 算上桨叶的半径 | 0.40 m | 0.22 m |
| 云台 | `gimbal:=true` 时前面两个相机装在会俯仰的云台上，往下 95°，往上 52° | 没有 |
| 前视相机 | 480 × 360，水平视角 50°，可以改 | 480 × 360，水平视角 70° |
| 长焦 | `zoom_fov` 不是 0 时，云台上再装一个，480 × 360，变电站看表用，水平视角 6.9° | 没有 |
| 热像仪 | 320 × 240，水平视角 50° | 320 × 240，水平视角 70° |
| 向下的相机 | 640 × 480 黑白，水平视角 80° | 640 × 480 黑白，水平视角 90° |

- 质量、惯量、电机的参数，x500 取自 PX4 的模型；Fast-Drone-250 只公开了碳板图纸和物料表，fast250 的惯量、电机参数是按尺寸和重量估的，**拿到真机以后要重新测**
- 旋翼的推力、阻力、反扭矩用 Gazebo 自带的电机模型，风也从这里起作用
- 装不装云台，总重、重心、转动惯量都一样，飞控的参数不用改
- 相机没有节点订阅时 Gazebo 不渲染，不占电脑
- 传感器的名字和 PX4 官方模型一样，PX4 可以直接接上

### 换一种机型
1. 照 `x500.sdf.xacro` 写一份，旋翼、相机用 [parts.xacro](sdf/parts.xacro) 里的
2. 在 `uav_core` 的 [airframe.hpp](../uav_core/include/uav_core/airframe.hpp) 里加上质量、惯量、旋翼参数
3. 在 `uav_fleet/config`、`uav_landing/config`、`uav_perception/config` 里各加一份同名的 yaml
4. `uav_simu` 的 [gz_setup.py](../uav_simu/uav_simu/gz_setup.py) 里 `LEG` 加上脚架多高

### 许可
`meshes/` 里 x500 的网格由 PX4 官方的网格减面得到，BSD-3-Clause，见 [meshes/LICENSE](meshes/LICENSE)。
