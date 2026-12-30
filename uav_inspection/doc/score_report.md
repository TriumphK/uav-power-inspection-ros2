## score_report.py
仿真里给巡检报告打分：和场景的真实情况比，列出漏掉的、报错的。

```bash
# 启动仿真时用 folder 指定场景放在哪里，里面的 truth.yaml 是真实情况
ros2 launch uav_simu line_world_launch.py uavs:=3 folder:=/tmp/world
ros2 launch uav_inspection line_inspection_launch.py uavs:=3 folder:=/tmp/report
# 看完以后
ros2 run uav_inspection score_report.py /tmp/report/report.json /tmp/world/truth.yaml $(ros2 pkg prefix --share uav_sites)/config/line_220kv.yaml
```

四种场景都能打分，按站点配置的 `type` 来：线路、小室一项一项地对；光伏对有问题的组件、类型和温度；风机对停机角度，每处缺陷的类型、在哪一面、离叶根多远、多大、等级。

没有漏报、误报、没看成的，类型也都对，返回 0，可以放进自动测试。
