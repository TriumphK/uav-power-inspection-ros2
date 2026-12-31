#!/usr/bin/env python3
import os
import sys
import time

import rclpy
from rclpy.node import Node

from uav_fleet.fleet_client import spin_in_background
from uav_inspection.yard_mission import YardMission
from uav_inspection.report import write_report
from uav_sites import load_site

"""
    变电站巡检，写一份报告。编队、降落、识别都要先启动，见 launch/yard_inspection_launch.py
"""


def main():
    rclpy.init()
    node = Node('yard_inspection')
    uavs = node.declare_parameter('uavs', 3).value
    site = load_site(node.declare_parameter('site_file', '').value)
    ambient = node.declare_parameter('ambient', 22.0).value         # 环境温度 度，用站里气象仪的
    speed = node.declare_parameter('speed', 0.0).value              # 设备之间飞多快 m/s，0 用站点配置里的
    bays = [b for b in node.declare_parameter('bays', '').value.split(',') if b]        # 只看哪几个间隔，空着就是全部
    folder = node.declare_parameter('folder', '').value or os.path.expanduser('~/uav_inspection/' + time.strftime('yard_%Y%m%d_%H%M%S'))
    thread = spin_in_background(node)
    mission = YardMission(node, site, range(1, uavs + 1), ambient, speed, bays)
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
    print('报告写在', write_report(mission, folder, mission.titles), flush=True)
    rclpy.try_shutdown()
    thread.join(2.0)
    return code


if __name__ == '__main__':
    sys.exit(main())
