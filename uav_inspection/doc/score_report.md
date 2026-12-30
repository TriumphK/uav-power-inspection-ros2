## score_report.py
仿真里给巡检报告打分：和场景的真实情况比，列出漏掉的、报错的。

```bash
# 启动仿真时用 folder 指定场景放在哪里，里面的 truth.yaml 是真实情况
ros2 launch uav_simu line_world_launch.py uavs:=3 folder:=/tmp/world
ros2 launch uav_inspection line_inspection_launch.py uavs:=3 folder:=/tmp/report
# 看完以后
ros2 run uav_inspection score_report.py /tmp/report/report.json /tmp/world/truth.yaml $(ros2 pkg prefix --share uav_sites)/config/line_220kv.yaml
```

七种场景都能打分，按站点配置的 `type` 来：
- 线路、小室：一项一项地对
- 光伏：有问题的组件、类型、温度
- 风机：停机角度，每处缺陷的类型、在哪一面、离叶根多远、多大、等级
- 馈线：每处灾损的类型，歪了多少度、往哪边，树和异物在哪里
- 变电站：拿真的温度、角度、读数按同样的判据判一遍，每一项的等级要一样
- 储能站：每一面的温度、每一面的门、每个舱有没有烟、人在哪里；险情看认对了舱没有、都退出去了没有。离冒烟的舱太近、没有过去看的另外数

没有漏报、误报、没看成的，类型也都对，返回 0，可以放进自动测试。
