## landing_marker_node
从向下的相机图像里找标识，算出它在 `map` 里的位置和朝向，每架一个。

- **只有正在降落时才订阅图像**，平时不占机载电脑，Gazebo 也不渲染这个相机
- 图像和定位按时间对齐：等到拍照那一刻以后的定位来了，再插值算出相机当时在哪里、朝哪边
- 停机坪是平的，飞机的横滚、俯仰由 IMU 给出，所以一步就能算出位置、高度、朝向，没有平面标识常见的“翻转”问题
- 离得近时缩小一半再找，省时间。GitHub 的服务器上一张图 7 到 13 ms

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `id` | `1` | 几号机 |
| `site_file` | 空 | 站点配置，标识的边长从里面读 |
| `camera.x`、`camera.y`、`camera.z` | `0`、`0`、`-0.05` | 相机装在机体的哪里（前、左、上）m |
| `camera.yaw` | `0` | 图像的上方朝机头左边转了多少 rad |
| `always`、`publish_image` | `false` | 见 [launch 的说明](landing_marker_launch.md) |
| `threads` | `1` | 用几个线程找标识 |

### 话题
都在 `/uavN` 下面，除了写着 `/` 的。

| 话题 | 方向 | 类型 |
| --- | --- | --- |
| `down/image`、`down/camera_info` | 收 | 向下的相机，黑白或者彩色 |
| `odom` | 收 | 无人机的位姿 |
| `/fleet/states` | 收 | 看自己是不是正在降落 |
| `/pads` | 收 | 会走的平台，标识的边长 |
| `pad_detection` | 发 | `uav_interfaces/msg/PadDetection` |

真机上相机要先标定，`camera_info` 要有内参；镜头畸变大的，先用 `image_proc` 去畸变。
