## 不开 Gazebo 也能从头跑一趟
没有显卡、没有 Gazebo 的电脑上用。小渲染程序 `rast` 代替相机，飞行用 `uav_simu` 的快速仿真，巡检程序和真的一样。验证情况里“另外考过”的数就是用它跑出来的。没有真的 Gazebo 准：渲染是自己写的，只有影子和半透明，热像仪把半透明的东西当成环境温度。

```bash
g++ -O3 -march=native -fopenmp -o rast rast.cpp         # 还要 lxml、numpy、opencv、pyyaml
source /opt/ros/jazzy/setup.bash; source 工作空间/install/setup.bash
python3 make_scene.py storage_station                   # 生成场景
XARGS="wind_toward:=0.0 ambient:=22.0" bash run.sh 3 storage        # 三架跑一趟，打分
bash exam.sh yard 1 10                                  # 随机的变电站，10 种
bash exam.sh storage 1 12                               # 随机的储能站，12 种，每 4 种有 1 种不冒烟
python3 feeder_exam.py 0 20                             # 随机的馈线，20 条，只看识别，不飞
```

`uav_simu` 里没有险情的储能站：`python3 make_scene.py storage_station ../../uav_simu/config/storage_station_quiet_scene.yaml`。
