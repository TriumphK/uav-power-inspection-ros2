#!/bin/bash
# 装 PX4 v1.18.0 的软件在环、Micro XRCE-DDS Agent，下载 px4_msgs
set -e
apt-get install -y curl git gnupg lsb-release build-essential cmake > /tmp/px4apt.log 2>&1 || tail -5 /tmp/px4apt.log
echo "--- px4_msgs"; git clone -q --depth 1 -b release/1.18 https://github.com/PX4/px4_msgs.git src/px4_msgs; git -C src/px4_msgs log -1 --format='%h %s'
echo "--- PX4"
curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" > /etc/apt/sources.list.d/gazebo-stable.list
apt-get update > /dev/null
curl -s -H "Authorization: Bearer $GITHUB_TOKEN" https://api.github.com/repos/PX4/PX4-Autopilot/releases/tags/v1.18.0 | grep browser_download_url | cut -d'"' -f4 | grep '\.deb$' | tee /tmp/debs.txt
URL=$(grep px4-gazebo /tmp/debs.txt | grep -E "noble|24\.04" | grep amd64 | head -1); [ -n "$URL" ] || URL=$(grep px4-gazebo /tmp/debs.txt | grep amd64 | tail -1)
echo "用 $URL"; curl -fsSL "$URL" -o /tmp/px4-gazebo.deb; apt-get install -y /tmp/px4-gazebo.deb > /tmp/px4deb.log 2>&1 || (tail -30 /tmp/px4deb.log; exit 1); which px4-gazebo; dpkg -l | grep -E "px4|libgz-sim8 |gz-sim8-cli|libgz-transport13 " | cut -c1-120
echo "--- Agent"; git clone -q --depth 1 -b v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /tmp/agent; mkdir /tmp/agent/build; cd /tmp/agent/build
(cmake .. -DCMAKE_BUILD_TYPE=Release && make -j4 && make install && ldconfig /usr/local/lib/) > /tmp/agent.log 2>&1 || (tail -40 /tmp/agent.log; exit 1); which MicroXRCEAgent
