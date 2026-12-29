#!/bin/bash
# 装 PX4 v1.18.0 的软件在环（从官方镜像里取出来）、Micro XRCE-DDS Agent，下载 px4_msgs
set -e
apt-get install -y curl git build-essential cmake docker.io > /tmp/px4apt.log 2>&1 || tail -5 /tmp/px4apt.log
echo "--- px4_msgs"; git clone -q --depth 1 -b release/1.18 https://github.com/PX4/px4_msgs.git src/px4_msgs; git -C src/px4_msgs log -1 --format='%h %s'
# 只留用到的几个消息，不然要编译二十分钟
mkdir /tmp/keep; for m in BatteryStatus OffboardControlMode TrajectorySetpoint VehicleAttitude VehicleCommand VehicleLandDetected VehicleLocalPosition VehicleStatus; do cp src/px4_msgs/msg/$m.msg /tmp/keep; done; rm -rf src/px4_msgs/msg/* src/px4_msgs/srv; cp /tmp/keep/* src/px4_msgs/msg/
echo "编译顺序：$(colcon list --topological-order --names-only 2>/dev/null | tr '\n' ' ')"
echo "--- PX4"
docker pull -q px4io/px4-sitl-gazebo:v1.18.0; ID=$(docker create px4io/px4-sitl-gazebo:v1.18.0); docker cp $ID:/opt/px4-gazebo /opt/ > /dev/null 2>&1; docker rm $ID > /dev/null
ln -s /opt/px4-gazebo/bin/px4-gazebo /usr/local/bin/px4-gazebo; du -sh /opt/px4-gazebo; which px4-gazebo gz || true
echo "--- 缺的库，没有 source ROS"; ldd /opt/px4-gazebo/bin/px4 | grep "not found" || echo 不缺
source /opt/ros/jazzy/setup.bash; echo "--- 缺的库，source 以后"; ldd /opt/px4-gazebo/bin/px4 | grep "not found" || echo 不缺; ldd /opt/px4-gazebo/bin/px4 | grep gz | cut -c1-120; which gz
echo "--- Agent"; git clone -q --depth 1 -b v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /tmp/agent; mkdir /tmp/agent/build; cd /tmp/agent/build
(cmake .. -DCMAKE_BUILD_TYPE=Release && make -j4 && make install && ldconfig /usr/local/lib/) > /tmp/agent.log 2>&1 || (tail -40 /tmp/agent.log; exit 1); which MicroXRCEAgent
