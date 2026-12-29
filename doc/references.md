## 参考了哪些资料

### 飞控、机型、仿真
| 内容 | 链接 |
| --- | --- |
| PX4 v1.18 | https://github.com/PX4/PX4-Autopilot/releases/tag/v1.18.0 |
| PX4 用机载电脑控制（offboard） | https://docs.px4.io/main/en/flight_modes/offboard.html |
| PX4 和 ROS 2 通信（uXRCE-DDS） | https://docs.px4.io/main/en/middleware/uxrce_dds.html |
| PX4 编译好的软件在环 | https://docs.px4.io/main/en/simulation/px4_sitl_prebuilt_packages.html |
| `px4_msgs` | https://github.com/PX4/px4_msgs/tree/release/1.18 |
| x500 的模型 | https://github.com/PX4/PX4-gazebo-models |
| 浙大 FAST 实验室的 250 mm 无人机，用的也是 PX4 | https://github.com/ZJU-FAST-Lab/Fast-Drone-250 |
| PX4 怎么判断落地，水平速度的限制在这里 | https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/land_detector/MulticopterLandDetector.cpp |
| PX4 上锁以后自动记陀螺仪的零偏 | https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/gyro_calibration/GyroCalibration.cpp |
| PX4 每种飞行模式要有什么才肯解锁 | https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/commander/ModeUtil/mode_requirements.cpp |
| PX4 怎么接 Gazebo 的磁罗盘 | https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/simulation/gz_bridge/GZBridge.cpp |

### 算法
| 用在哪里 | 资料 | 链接 |
| --- | --- | --- |
| 换队形时谁去哪个位置，一起出发、同时到 | Turpin 等，CAPT: Concurrent assignment and planning of trajectories for multiple robots，IJRR，2014 | https://doi.org/10.1177/0278364913515307 |
| 两架之间、离障碍物的安全距离 | Wang 等，Safety Barrier Certificates for Collisions-Free Multirobot Systems，IEEE T-RO，2017 | https://doi.org/10.1109/TRO.2017.2659727 |
| 降落的强化学习 | Schulman 等，Proximal Policy Optimization Algorithms，2017 | https://arxiv.org/abs/1707.06347 |
| 大码套小码的停机坪标识 | Krogius 等，Flexible Layouts for Fiducial Tags，IROS，2019 | https://april.eecs.umich.edu/media/pdfs/krogius2019iros.pdf |
| 找人 | Ge 等，YOLOX: Exceeding YOLO Series in 2021 | https://arxiv.org/abs/2107.08430 |

这里都是照着思路自己写的，和论文里的不完全一样，没有用论文附带的代码。

### 测温的判据
| 内容 | 链接 |
| --- | --- |
| DL/T 664-2025《带电设备红外诊断应用规范》，现行 | https://hbba.sacinfo.org.cn/portal/download/2c4f5eb3c557739c122604a7156d8c76ec26e78c5d165369958644780eda0292 |
| DL/T 664-2016，旧版 | https://dbba.sacinfo.org.cn/portal/download/f2040535b61733d0c92d07630207f4830fa6d5ac791dec0c42232c7c3d5e3b26 |

用到了哪几条，见 [uav_perception](../uav_perception/README.md#判据)。
