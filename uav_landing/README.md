## uav_landing
停机坪的标识：生成、打印、识别。固定的停机坪和会走的平台用同一种标识，只是编号不同。

| 文件 | 作用 | 说明 |
| --- | --- | --- |
| `landing_marker_launch.py` | 每架启动一个识别节点 | [md](doc/landing_marker_launch.md) |
| `landing_marker_node` | 从向下的相机里认标识，算出它在 `map` 的哪里 | [md](doc/landing_marker_node.md) |
| `make_pad.py` | 生成可以打印的标识 | [md](doc/make_pad.md) |

![标识](../doc/images/pad.png)

左边是固定的 1 号，右边是会走的 50 号。

### 标识
大码套小码，都是 [AprilTag](https://github.com/AprilRobotics/apriltag)：外圈一个 `tagCustom48h12`，它中间本来就空着，正好放一个小的 `tag36h11`，两个编号相同。远处认大的，快落地时大的看不全了就认小的。

- 编号就是停机坪的号：0 到 49 是固定的，50 到 63 是会走的平台
- 边长 1 m 的标识，相机 640 × 480、水平视角 80° 时，从 9 m 高到 0.2 m 都认得出来
- 影子落在上面、只看到一部分，也不要紧

### 加一个停机坪
1. 打印一张新编号的标识：`ros2 run uav_landing make_pad.py --id 6 --size 1.0`
2. 贴平，图的右边朝停机坪的前方。量好坐标，写进 `uav_sites` 站点配置的 `pads`
3. 让某一架落过去：`ros2 run uav_fleet uavctl.py land 1 H6`

### 降落到会走的机器人上
标识贴在机器人顶上（编号 50 到 63），再让它往 `/pads` 发自己的位置，格式见 [LandingPad.msg](../uav_interfaces/msg/LandingPad.msg)。位置差一米以内都行，只是用来飞到附近，最后靠相机对准。仿真里的例子见 [platform_node](../uav_simu/doc/platform_node.md)。

顶面要平、比脚架大一圈，边上最好有一点挡边。真机第一次试，先让平台停着，再慢慢加速。飞控是 PX4 的，先照[这里](../uav_autopilot/doc/px4_autopilot_node.md#用在真机上)改两个参数；从平台上再起飞以前，先让平台停下来。
