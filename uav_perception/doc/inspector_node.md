## inspector_node.py
收到请求才订阅相机，等飞机停稳了拍几张，当场算完再答复。每架一个，在自己的机载电脑上。

```bash
# 让 1 号看一看面前的开关柜 G01、G02：测温、看柜面
ros2 service call /uav1/inspect uav_interfaces/srv/Inspect "{area: hv, items: [G01, G02], tasks: [temperature, cabinet]}"
# 看面前有没有人
ros2 service call /uav1/inspect uav_interfaces/srv/Inspect "{area: hv, tasks: [person]}"
```

- 一次看几张图，结果取多数、取中位数，几张不一样就写“没看清”
- 设备没有拍全、标识牌没认到、停不稳，也是“没看清”，不会当成正常
- 测温只给温度。热不热要和别的相、别的柜子比，由[巡检程序](../../uav_inspection/README.md)判断
- 原图不回传，有问题的裁一张小图存在机载电脑上，答复里附一张更小的

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `id`、`site_file`、`folder`、`shots`、`save_normal` | | 见 [launch 的说明](inspector_launch.md) |
| `front`、`thermal` | `config/` 里 | 可见光相机、热像仪装在机体的哪里（前、左、上）m |
| `steady_speed` | `0.35` | 慢于多少 m/s 才拍 |
| `idle_time` | `5.0` | 多久没有请求就关掉相机 s |
| `ambient` | 不知道 | 环境温度，用来核对人的体温；不知道就从图里估 |

### 话题和服务
都在 `/uavN` 下面。

| 名字 | 方向 | 类型 |
| --- | --- | --- |
| `inspect` | 服务 | `uav_interfaces/srv/Inspect` |
| `front/image`、`front/camera_info` | 收 | 可见光，彩色 |
| `thermal/image`、`thermal/camera_info` | 收 | 热像仪，`mono16`，每一级 0.01 K |
| `odom` | 收 | 无人机的位姿 |

真机的热像仪格式不一样时，先转成每一级 0.01 K 的 `mono16`。
