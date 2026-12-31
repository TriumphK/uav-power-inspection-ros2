#!/bin/bash
# 在 GitHub 的机器上跑 Gazebo。用法: gz.sh 场景
source /opt/ros/jazzy/setup.bash; source install/setup.bash
export OUT=$PWD/out CI=$PWD/src/uav-power-inspection-ros2/ci LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1 XDG_RUNTIME_DIR=/tmp/xdg RCUTILS_COLORIZED_OUTPUT=0
mkdir -p $OUT /tmp/xdg; chmod 700 /tmp/xdg; [ "$DDS" = cyclone ] && export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export DISPLAY=:99; Xvfb :99 -screen 0 1500x950x24 +extension GLX > /dev/null 2>&1 & sleep 2
SITES=$(ros2 pkg prefix --share uav_sites)/config
PIDS=/tmp/pids; : > $PIDS
up(){ local n=$1; shift; setsid "$@" > $OUT/$n.log 2>&1 & echo $! >> $PIDS; }
tree(){ local c; for c in $(ps -o pid= --ppid $1); do tree $c; done; echo $1; }
down(){ local A="" p; for p in $(cat $PIDS); do A="$A $(tree $p)"; done; for p in $(cat $PIDS); do kill -INT -- -$p 2>/dev/null; done; sleep 10; for p in $A; do [ -d /proc/$p ] && kill -9 $p 2>/dev/null; done; : > $PIDS; sleep 3; }
errs(){ for f in "$@"; do grep -E "ERROR|\[Err\]|\[FATAL\]|process has died|Traceback|Error:" $OUT/$f.log | cut -c1-260 | sed 's/\[[0-9.]*\]//' | sort | uniq -c | sort -rn | head -${N:-12} | sed "s/^/   $f: /"; done; }
say(){ grep -hE "$2" $OUT/$1.log | sed 's/\[[0-9]*\.[0-9]*\] //' | cut -c1-220 | tail -${3:-60}; }
sec(){ echo; echo "=================== $* ($(date +%T))"; }
img(){ for f in "$@"; do [ -f $f ] && { echo "IMG $(basename $f)"; base64 -w 0 $f; echo; }; done; }
load(){ (while sleep 60; do echo "$(date +%T) $(uptime | sed 's/.*load/load/') $(ps -eo pcpu,comm --sort=-pcpu | sed -n 2,7p | tr '\n' ' ')"; done) > $OUT/load.log 2>&1 & echo $! >> $PIDS; }

# 图和对准离门槛还有多远：能用的图里最小的反差；储能站测温时画面和舱对得最差的一次
margin(){ echo "最小的反差：$(grep -ohE 'contrast [0-9]+' $OUT/task.log | sort -k2 -n | head -3 | tr '\n' ' ')；不能用的图：$(grep -c '没有能用的图' $OUT/task.log) 次"; python3 -c "import json; r = json.load(open('$OUT/report/report.json'))['results']; v = sorted(k['confidence'] for k in r if k['task'] == 'temperature' and k['level'] != 4); print('测温时的把握，最小三个', v[:3])"; }

[ -n "$RL" ] && FLEETARGS="$FLEETARGS landing_policy:=$(ros2 pkg prefix --share uav_rl_landing)/policies/landing.txt"
s_fly(){ sec 飞行 $UAVS $ITEMS; load; up sim ros2 launch uav_simu ${WORLD:-line}_world_launch.py uavs:=${UAVS:-3} gui:=false folder:=/tmp/world $SIMARGS; up fleet ros2 launch uav_fleet fleet_launch.py uavs:=${UAVS:-3} model:=${MODEL:-x500} site:=${SITE:-line_220kv} $FLEETARGS; up land ros2 launch uav_landing landing_marker_launch.py uavs:=${UAVS:-3} model:=${MODEL:-x500} site:=${SITE:-line_220kv}
  [ -n "$LANDLOG" ] && up landlog python3 $CI/landlog.py $([ "$LANDLOG" = all ] && echo all)
  [ -n "$DRIFT" ] && up drift python3 $CI/driftlog.py ${UAVS:-3}
  timeout ${LIMIT:-5400} ros2 run uav_simu flight_trial.py --uavs ${UAVS:-3} --model ${MODEL:-x500} --site ${SITE:-line_220kv} --items ${ITEMS:-form move split single pad platform home} $TRIALARGS > $OUT/trial.log 2>&1; echo "退出码 $?"; cat $OUT/trial.log
  say land "landing_marker_node" 40; say fleet "uav_agent_node|fleet_manager_node" ${SAY:-60}; tail -5 $OUT/load.log; errs sim fleet land; [ -n "$LANDLOG" ] && cat $OUT/landlog.log; [ -n "$DRIFT" ] && head -${DRIFT} $OUT/drift.log; down; }

s_room(){ sec 小室巡检 $UAVS; load; up sim ros2 launch uav_simu station_world_launch.py uavs:=${UAVS:-1} gui:=false folder:=/tmp/world $SIMARGS; sleep 20; timeout 120 python3 $CI/snap.py /uav1/front/image /uav1/thermal/image /uav1/down/image
  up task ros2 launch uav_inspection room_inspection_launch.py uavs:=${UAVS:-1} folder:=$OUT/report; for i in $(seq ${LIMIT:-600}); do sleep 5; [ -f $OUT/report/report.md ] && break; grep -q "process has died" $OUT/task.log && break; done; sleep 3
  ros2 run uav_inspection score_report.py $OUT/report/report.json /tmp/world/truth.yaml $SITES/power_station.yaml; margin; sed -n '/## 机载电脑/,$p' $OUT/report/report.md; say task "inspector_node|landing_marker_node" 80; tail -3 $OUT/load.log; errs sim task; img $(ls $OUT/report/images/* | head -${IMGS:-6}); down; }

s_line(){ sec 巡线 $UAVS; load; up sim ros2 launch uav_simu line_world_launch.py uavs:=${UAVS:-3} gui:=false folder:=/tmp/world $SIMARGS; sleep 20; timeout 120 python3 $CI/snap.py /uav1/front/image /uav1/thermal/image /uav1/down/image
  up task ros2 launch uav_inspection line_inspection_launch.py uavs:=${UAVS:-3} folder:=$OUT/report; for i in $(seq ${LIMIT:-1000}); do sleep 5; [ -f $OUT/report/report.md ] && break; done; sleep 3
  ros2 run uav_inspection score_report.py $OUT/report/report.json /tmp/world/truth.yaml $SITES/line_220kv.yaml; margin; sed -n '/## 机载电脑/,$p' $OUT/report/report.md; say task "inspector_node|landing_marker_node" 100; tail -3 $OUT/load.log; errs sim task; img $(ls $OUT/report/images/*${PICK}* | head -${IMGS:-8}); down; }

# 光伏、风机、馈线、变电站、储能站：KIND=solar|turbine|feeder|yard|storage
s_scan(){ sec $KIND $UAVS; load; local SITE CAMS='/uav1/front/image /uav1/thermal/image'; case $KIND in solar) SITE=solar_farm;; turbine) SITE=wind_turbine;; feeder) SITE=feeder_10kv;; yard) SITE=substation_110kv; CAMS="$CAMS /uav1/zoom/image";; storage) SITE=storage_station;; esac; up sim ros2 launch uav_simu ${KIND}_world_launch.py uavs:=${UAVS:-3} gui:=false folder:=/tmp/world $SIMARGS; sleep 20; timeout 120 python3 $CI/snap.py $CAMS; up gim python3 $CI/gimlog.py ${UAVS:-3}; [ -n "$POSE" ] && up pose python3 $CI/poselog.py ${UAVS:-3}
  up task ros2 launch uav_inspection ${KIND}_inspection_launch.py uavs:=${UAVS:-3} folder:=$OUT/report $TASKARGS; for i in $(seq ${LIMIT:-900}); do sleep 5; [ -f $OUT/report/report.md ] && break; grep -q "process has died" $OUT/task.log && break; done; sleep 3
  ros2 run uav_inspection score_report.py $OUT/report/report.json /tmp/world/truth.yaml $SITES/$SITE.yaml; margin; sed -n '1,/## 每一项/p' $OUT/report/report.md | cut -c1-260; sed -n '/## 机载电脑/,$p' $OUT/report/report.md; say task "inspector_node|landing_marker_node|WARN" ${SAY:-60}; tail -3 $OUT/load.log; kill -INT $(pgrep -f gimlog.py) 2>/dev/null; sleep 1; cat $OUT/gim.log; [ -n "$POSE" ] && { kill -INT $(pgrep -f poselog.py) 2>/dev/null; sleep 2; cat $OUT/pose.log; }; errs sim task; img $(ls $OUT/report/images/*${PICK}* | head -${IMGS:-8}); down; }

# 飞到几个地方看一眼：WORLD=storage SITE=storage_station SPOTS='x,y,z/朝向度/云台度 ...'
s_peek(){ sec 看一眼 $SITE $GLOW; load; [ -n "$GLOW" ] && { sed "s/^smoke: {/smoke: {glow: $GLOW, /" $(ros2 pkg prefix --share uav_simu)/config/storage_station_scene.yaml > /tmp/scene.yaml; WORLD=gz; SIMARGS="site:=$SITE scene:=/tmp/scene.yaml $SIMARGS"; grep '^smoke' /tmp/scene.yaml; }; up sim ros2 launch uav_simu ${WORLD}_world_launch.py uavs:=1 gui:=false folder:=/tmp/world $SIMARGS; sleep 30; up fleet ros2 launch uav_fleet fleet_launch.py uavs:=1 model:=x500 site:=$SITE; sleep 12; ros2 run uav_fleet uavctl.py takeoff 1 --height 8; sleep 10
  for k in $SPOTS; do IFS=/ read P Y G <<< "$k"; ros2 topic pub -t 3 /uav1/gimbal/command std_msgs/msg/Float32 "{data: $(python3 -c "import math; print(math.radians($G))")}" > /dev/null; ros2 run uav_fleet uavctl.py goto 1 $P/$Y; sleep ${STAY:-30}; echo "--- $k"; timeout 120 python3 $CI/snap.py /uav1/front/image /uav1/thermal/image; done; tail -5 $OUT/load.log; errs sim fleet; down; }

# 单元测试，和 build.yml 一样
s_test(){ sec 单元测试; python3 -c "import cv2; print('OpenCV', cv2.__version__)"; colcon test --return-code-on-test-failure > $OUT/test.log 2>&1; echo "退出码 $?"; colcon test-result --all | grep -vE 'lint|copyright|cppcheck|flake8|pep257|uncrustify|xmllint|cpplint|Test.xml' ; colcon test-result | tail -3; colcon test-result --verbose | grep -E "FAIL|Error|error|failed" | head -${N:-60} | cut -c1-260; }

# 不开 Gazebo 的随机考试，见 ci/local：KIND=yard|storage FROM=1 TO=2；KIND=feeder 是第 FROM 到 TO-1 条
s_exam(){ sec 随机考试 $KIND $FROM $TO; apt-get install -y python3-lxml > /dev/null 2>&1; cd $CI/local; g++ -O3 -march=native -fopenmp -o rast rast.cpp; if [ $KIND = feeder ]; then python3 feeder_exam.py $FROM $TO; else for t in $(seq ${TIMES:-1}); do bash exam.sh $KIND $FROM $TO; cat /tmp/exam_$KIND.txt; done; fi; cd - > /dev/null; }

# PX4 自己的输出
s_px4(){ sec PX4 $UAVS $PX4SET; local F=$(ros2 pkg prefix --share uav_autopilot)/config/px4_${MODEL:-x500}.yaml; for kv in $PX4SET; do sed -i "/^  ${kv%%=*}:/d" $F; sed -i "/^params:/a\\  ${kv%%=*}: ${kv##*=}" $F; done; [ -n "$PX4SET" ] && head -12 $(ros2 pkg prefix --share uav_autopilot)/config/px4_${MODEL:-x500}.yaml; SIMARGS="flight:=px4 $SIMARGS" KEEP=1 s_fly; echo '--- px4'; grep -hE "\[px4" $OUT/sim.log | sed 's/\x1b\[[0-9;]*m//g' | grep -vE "^\s*$" | cut -c1-200 | head -${PX4LINES:-150}; grep -hE "px4_autopilot_node" $OUT/sim.log | cut -c1-220 | tail -30; echo '--- PX4 的警告'; grep -hE "\[px4" $OUT/sim.log | sed 's/\x1b\[[0-9;]*m//g' | grep -E "WARN|ERROR|offsets|bias|Armed|Disarmed" | cut -c1-200 | uniq -c | head -80; }

# 开着界面截图：WHAT=line|room|land
s_shot(){ sec 截图 $WHAT; load; case $WHAT in
  line) for k in 1 2 3; do up sim ros2 launch uav_simu line_world_launch.py uavs:=3 folder:=/tmp/world $SIMARGS; sleep 60; timeout 20 ros2 topic echo --once /uav1/gz/odom > /dev/null 2>&1 && break; echo "Gazebo 没有动"; tail -40 $OUT/sim.log | cut -c1-240; ps -eo pid,stat,wchan:30,args | grep -E "gz|ruby" | cut -c1-200; down; done; up shots python3 $CI/shots.py line; sleep 45; up task ros2 launch uav_inspection line_inspection_launch.py uavs:=3 folder:=$OUT/report $TASKARGS;;
  room) up sim ros2 launch uav_simu station_world_launch.py uavs:=${UAVS:-3} folder:=/tmp/world $SIMARGS; sleep 60; up shots python3 $CI/shots.py room; sleep 45; up task ros2 launch uav_inspection room_inspection_launch.py uavs:=${UAVS:-3} folder:=$OUT/report $TASKARGS;;
  solar|turbine|feeder|yard|storage) up sim ros2 launch uav_simu ${WHAT}_world_launch.py uavs:=3 folder:=/tmp/world $SIMARGS; sleep 60; up shots python3 $CI/shots.py $WHAT; sleep 45; up task ros2 launch uav_inspection ${WHAT}_inspection_launch.py uavs:=3 folder:=$OUT/report $TASKARGS;;
  land) up sim ros2 launch uav_simu line_world_launch.py uavs:=1 folder:=/tmp/world platform_motion:=circle platform_speed:=0.5 $SIMARGS; sleep 60; up fleet ros2 launch uav_fleet fleet_launch.py uavs:=1; up land ros2 launch uav_landing landing_marker_launch.py uavs:=1; sleep 15; up shots python3 $CI/shots.py land 16; ros2 run uav_fleet uavctl.py takeoff 1 --height 4; sleep 12; ros2 run uav_fleet uavctl.py land 1 R1;;
  rviz) up sim ros2 launch uav_simu fast_sim_launch.py uavs:=5; sleep 5; up fleet ros2 launch uav_fleet fleet_launch.py uavs:=5 rviz:=true; sleep 15; ros2 run uav_fleet uavctl.py form vee --at -14 0 8; up shots python3 $CI/shots.py rviz;;
  see) up sim ros2 launch uav_simu station_world_launch.py uavs:=1 gui:=false folder:=/tmp/world; sleep 40; up fleet ros2 launch uav_fleet fleet_launch.py uavs:=1 model:=fast250 site:=power_station; sleep 12; ros2 run uav_fleet uavctl.py takeoff 1; sleep 8; ros2 run uav_fleet uavctl.py goto 1 3.9,3.5,1.6/90; sleep 25; timeout 120 python3 $CI/snap.py /uav1/front/image /uav1/thermal/image; tail -5 $OUT/load.log; errs sim fleet; down; return;;
  esac
  for i in $(seq ${LIMIT:-900}); do sleep 2; kill -0 $(pgrep -f shots.py | head -1) 2>/dev/null || break; done; grep -v "^IMG\|^[A-Za-z0-9+/=]\{300,\}" $OUT/shots.log; grep "^IMG\|^[A-Za-z0-9+/=]\{300,\}" $OUT/shots.log; tail -3 $OUT/load.log; errs sim task fleet land; down; }

for s in "$@"; do "s_$s"; done
