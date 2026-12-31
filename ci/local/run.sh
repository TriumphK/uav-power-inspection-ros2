#!/bin/bash
# run.sh 架数 line|room|solar|turbine|feeder|yard|storage：不开 Gazebo，从头到尾跑一趟，打分。先用 make_scene.py 生成场景；先 source ROS 2 和自己的工作空间
# XARGS 是加在巡检 launch 后面的参数；相机位姿的误差、相机坏了怎么办，见 virtual_cam.py 开头的 VC_BIAS、VC_DEAD
N=$1; K=$2; H=$(cd "$(dirname "$0")"; pwd); M=x500
case $K in line) S=line_220kv;; room) S=power_station; M=fast250;; solar) S=solar_farm;; turbine) S=wind_turbine;; feeder) S=feeder_10kv;; yard) S=substation_110kv;; storage) S=storage_station;; esac
[ -f /tmp/w_$S/scene.bin ] || { echo "没有场景，先运行 python3 make_scene.py $S"; exit 1; }
CAM=$(python3 -c "from uav_sites import load_site; c = load_site('$H/../../uav_sites/config/$S.yaml').camera; print(c['front_fov'], int(c['gimbal']), c.get('zoom_fov', 0.0))")
[ $M = fast250 ] && CAM="1.222 0 0.0"       # 小机型的相机是固定的
P=(); stop(){ for p in ${P[@]}; do kill -INT -- -$p 2>/dev/null; done; sleep 2; for p in ${P[@]}; do kill -9 -- -$p 2>/dev/null; done; }
[ $K = turbine ] && RAST_SHADOW=${RAST_SHADOW:-0}      # 叶片和阳光差不多平行，画影子会出锯齿，看着像油污
trap stop EXIT; trap "exit 1" INT TERM; export RAST_SHADOW=${RAST_SHADOW:-0.05} ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-7}; rm -rf /tmp/rep_$K$N /tmp/vc_flat_$ROS_DOMAIN_ID.txt
setsid ros2 launch uav_simu fast_sim_launch.py uavs:=$N model:=$M site:=$S > /tmp/run_sim_$K.log 2>&1 & P+=($!); sleep 4
setsid python3 $H/virtual_cam.py /tmp/w_$S/scene.bin $M $N $CAM > /tmp/run_cam_$K.log 2>&1 & P+=($!); sleep 3
setsid ros2 launch uav_inspection ${K}_inspection_launch.py uavs:=$N folder:=/tmp/rep_$K$N $XARGS > /tmp/run_task_$K.log 2>&1 & P+=($!)
for i in $(seq ${LIMIT:-300}); do sleep 4; [ -f /tmp/rep_$K$N/report.md ] && break; grep -q "process has died" /tmp/run_task_$K.log && break; done; sleep 1
ros2 run uav_inspection score_report.py /tmp/rep_$K$N/report.json /tmp/w_$S/truth.yaml $H/../../uav_sites/config/$S.yaml
echo "最平淡的图：$(cat /tmp/vc_flat_$ROS_DOMAIN_ID.txt)"
