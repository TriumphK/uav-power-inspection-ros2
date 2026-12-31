## inspector_node.py
收到请求才订阅相机，当场算完再答复。每架一个，在自己的机载电脑上。两种看法：
- `inspect`：等飞机停稳了拍几张
- `scan`：一边飞一边看，相机来一张算一张，叫停的时候答复这一路看到了什么

```bash
# 让 1 号看一看面前的开关柜 G01、G02：测温、看柜面
ros2 service call /uav1/inspect uav_interfaces/srv/Inspect "{area: hv, items: [G01, G02], tasks: [temperature, cabinet]}"
# 看面前有没有人
ros2 service call /uav1/inspect uav_interfaces/srv/Inspect "{area: hv, tasks: [person]}"
# 变电站场景里，云台往下 45 度，用长焦读一块表，顺便看旁边的分合指示牌
ros2 service call /uav1/inspect uav_interfaces/srv/Inspect "{area: '131', items: [131-sf6], tasks: [meter, lamp], pitch: 0.785}"
# 光伏场景里，云台往下 60 度，开始边飞边看第 1 排；飞完以后 on 改成 false，别的一样，再发一次
ros2 service call /uav1/scan uav_interfaces/srv/Scan "{on: true, area: '1', items: ['1'], task: module, pitch: 1.047}"
```

- 一次看几张图，结果取多数、取中位数，几张不一样就写“没看清”
- 设备没有拍全、标识牌没认到、停不稳，也是“没看清”，不会当成正常。变电站、储能站还要先拿瓷柱、舱的边对准画面，对不上（起雾、镜头脏了、飞机不在它以为的地方）也算没看清
- **图不能用就当成没有拍到**：图是黑的、只有一个颜色、灰蒙蒙一片、一直不变，热像仪的中间值低于 -60 度或者高于 200 度。答复里 `success` 是 `false`，写明为什么。这样的图里什么问题都看不到，拿去看，坏的设备也会说成正常
  - 长焦例外：它一眼只看得到一小块，一分钟以内还拍到过别的东西、这一张只有一个颜色，就当成正对着一面墙，答复“没有找到表盘”，巡检程序会换个角度接着找
- 日志里的 `contrast` 是最亮和最暗差多少（0 到 255），广角拍的不到 22 就不用。飞了几次以后越来越小，就该擦镜头了。阴天对着白色的叶片拍，本来就平淡，用自己的相机试过再定，门槛在 [check.py](../uav_perception/check.py) 开头
- 测温只给温度。热不热要和别的相、别的柜子比，由[巡检程序](../../uav_inspection/README.md)判断
- 看表（`meter`、`lamp`）用长焦，别的都用广角；要用哪个相机才订阅哪个
- 有云台时，先转到请求里的角度，转到了才拍；照片是哪个角度拍的，按云台自己报的算，机身晃不影响
- 边飞边看时，算得慢就跳过几张，总是看最新的。同样的请求可以多发，答复丢了就再要一次
- 原图不回传，有问题的裁一张小图存在机载电脑上，答复里附一张更小的

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `id`、`site_file`、`folder`、`shots`、`save_normal` | | 见 [launch 的说明](inspector_launch.md) |
| `front`、`thermal`、`zoom` | `config/` 里 | 可见光相机、热像仪、长焦装在机体的哪里（前、左、上）m |
| `gimbal` | `false` | 前面的相机装在会俯仰的云台上 |
| `scan_limit` | `1800.0` | 边飞边看，最多多久没有人叫停就自己停 s |
| `steady_speed` | `0.35` | 慢于多少 m/s 才拍 |
| `idle_time` | `5.0` | 多久没有请求就关掉相机 s |
| `ambient` | 不知道 | 环境温度，用来核对人的体温，28 度以上就不核对了；不知道就从图里估 |

### 话题和服务
都在 `/uavN` 下面。

| 名字 | 方向 | 类型 |
| --- | --- | --- |
| `inspect` | 服务 | `uav_interfaces/srv/Inspect` |
| `scan` | 服务 | `uav_interfaces/srv/Scan` |
| `gimbal/command` | 发 | `std_msgs/msg/Float32`，云台往下转多少 rad，和水平面的夹角 |
| `gimbal/state` | 收 | `sensor_msgs/msg/JointState`，云台和机身的夹角 |
| `front/image`、`front/camera_info` | 收 | 可见光，彩色 |
| `zoom/image`、`zoom/camera_info` | 收 | 长焦，彩色，变电站才有 |
| `thermal/image`、`thermal/camera_info` | 收 | 热像仪，`mono16`，每一级 0.01 K |
| `odom` | 收 | 无人机的位姿 |

真机的热像仪格式不一样时，先转成每一级 0.01 K 的 `mono16`。
