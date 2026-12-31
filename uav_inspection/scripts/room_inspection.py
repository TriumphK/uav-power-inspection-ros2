#!/usr/bin/env python3
import os
import sys
import time

import rclpy
from rclpy.node import Node

from uav_fleet.fleet_client import spin_in_background
from uav_inspection.report import write_report
from uav_inspection.room_mission import RoomMission
from uav_sites import load_site

"""
    供电小室巡检，按房间写报告。单机、降落、识别都要先启动，见 launch/room_inspection_launch.py
"""


def main():
    rclpy.init()
    node = Node('room_inspection')
    uavs = node.declare_parameter('uavs', 1).value
    site = load_site(node.declare_parameter('site_file', '').value)
    rooms = [r for r in node.declare_parameter('rooms', '').value.split(',') if r]      # 只看哪几个房间，逗号隔开，空着就全看
    distance = node.declare_parameter('person_distance', 2.0).value     # 离人至少多远 m
    speed = node.declare_parameter('speed', 0.0).value                  # 飞多快 m/s，0 用单机的设置
    folder = node.declare_parameter('folder', '').value or os.path.expanduser('~/uav_inspection/' + time.strftime('room_%Y%m%d_%H%M%S'))
    thread = spin_in_background(node)
    mission = RoomMission(node, site, range(1, uavs + 1), rooms, distance, speed)
    code = 0
    try:
        mission.run()
    except KeyboardInterrupt:
        mission.stopped = '按了 Ctrl+C'
        code = 1
    except Exception as e:
        mission.stopped = str(e)
        mission.say(f'任务中断：{e}')
        mission.go_home()
        code = 1
    titles = {r.name: r.title for r in site.rooms}
    titles.update({c.id: c.title for c in site.cabinets()})
    print('报告写在', write_report(mission, folder, titles), flush=True)
    rclpy.try_shutdown()
    thread.join(2.0)
    return code


if __name__ == '__main__':
    sys.exit(main())
