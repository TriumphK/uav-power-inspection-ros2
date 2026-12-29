## uavctl.py
在命令行里指挥编队和单机。

```bash
ros2 run uav_fleet uavctl.py status                              # 每架在做什么
ros2 run uav_fleet uavctl.py form vee --uavs 1 2 3 --at -14 0 8  # 起飞，在这里排成人字
ros2 run uav_fleet uavctl.py move -14,14,10 0,14,10 --speed 3    # 整队走
ros2 run uav_fleet uavctl.py pattern line --spacing 3            # 换队形
ros2 run uav_fleet uavctl.py hold                                # 整队停下，resume 接着走
ros2 run uav_fleet uavctl.py task 2 10,-15,6@5/90 --rejoin       # 2 号脱队飞过去，停 5 s，朝 90 度，再归队
ros2 run uav_fleet uavctl.py goto 3 -8,12,11                     # 单独指挥 3 号
ros2 run uav_fleet uavctl.py join 3                              # 叫它归队
ros2 run uav_fleet uavctl.py land 1 R1                           # 1 号落到会走的平台上
ros2 run uav_fleet uavctl.py home                                # 解散，各自回停机坪
```

航点写成 `x,y,z`，后面可以加 `@停几秒`、`/朝向（度）`。第一个坐标是负数时，前面加 `--`，例如 `uavctl.py move --speed 3 -- -14,14,10`。

| 命令 | 作用 |
| --- | --- |
| `status` | 编队和每架的状态、位置、电量 |
| `form 队形 [--uavs] [--spacing] [--at x y z] [--yaw 度]` | 排队形，没起飞的会起飞 |
| `move 航点... [--speed]` | 整个编队沿航点走 |
| `pattern 队形 [--spacing]` | 换队形 |
| `hold`、`resume` | 整队停下、接着走 |
| `home [几号...]` | 返航，不写就是全部 |
| `takeoff 几号 [--height]` | 单独起飞 |
| `goto 几号 航点 [--speed]` | 单独飞到一个点 |
| `task 几号 航点... [--rejoin]` | 脱队飞一段，等它飞完 |
| `stop`、`join`、`return` 几号 | 停在原地、归队、返航 |
| `land 几号 [停机坪]` | 降落，不写就是原地 |
| `kill 几号` | **立刻停桨，会掉下来**，只在紧急时用 |
