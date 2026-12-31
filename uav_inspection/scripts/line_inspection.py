#!/usr/bin/env python3
import os
import sys
import time

import rclpy
from rclpy.node import Node

from uav_fleet.fleet_client import spin_in_background
from uav_inspection.line_mission import LineMission
from uav_inspection.report import write_report
from uav_sites import load_site

"""
    编队巡线，写一份报告。编队、降落、识别都要先启动，见 launch/line_inspection_launch.py
"""


def main():
    rclpy.init()
    node = Node('line_inspection')
    uavs = node.declare_parameter('uavs', 3).value
    site = load_site(node.declare_parameter('site_file', '').value)
    ambient = node.declare_parameter('ambient', 18.0).value         # 环境温度 度，用测量的或者气象站的
    speed = node.declare_parameter('speed', 4.0).value              # 塔和塔之间飞多快 m/s
    close_look = node.declare_parameter('close_look', True).value   # 有问题的派一架抵近再看
    folder = node.declare_parameter('folder', '').value or os.path.expanduser('~/uav_inspection/' + time.strftime('line_%Y%m%d_%H%M%S'))
    thread = spin_in_background(node)
    mission = LineMission(node, site, range(1, uavs + 1), ambient, speed, close_look)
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
    titles = {t.name: f'{t.name} 塔' for t in site.towers}
    titles.update({s.id: s.title for s in site.strings})
    print('报告写在', write_report(mission, folder, titles), flush=True)
    rclpy.try_shutdown()
    thread.join(2.0)
    return code


if __name__ == '__main__':
    sys.exit(main())
