## train_landing
训练追平台、降落的网络。PPO，先照着调好的规则法学一遍，再自己试、自己改。

```bash
ros2 run uav_rl_landing train_landing landing.txt 600     # 输出文件，训练几轮
```

两核电脑 600 轮大约 15 分钟。每隔一段打印一次考试成绩，留下最好的那个。

- 仿真是 `uav_core` 的 [fast_world.hpp](../../uav_core/include/uav_core/fast_world.hpp)：旋翼、飞控、风、标识漏检和延迟、定位误差都有，每一局随机。飞控跟得快不快也随机，换成 PX4 不用重新训练
- 网络看到的只有机载时也有的东西：估计出来的相对位置、相对速度、高度、多久没看到标识，不偷看真值
- 每 0.06 s 决定一次：水平方向的相对速度、下降速度
- 落得好加分，偏、快、滑走、太久扣分，见 `src/train_landing.cpp`

训练好以后用 [landing_exam](landing_exam.md) 检查，再放进 Gazebo 里试。
