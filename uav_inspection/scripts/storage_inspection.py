#!/usr/bin/env python3
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node

from uav_fleet.fleet_client import spin_in_background
from uav_inspection.storage_mission import StorageMission
from uav_inspection.report import write_report
from uav_sites import load_site

"""
    储能站巡检，写一份报告。编队、降落、识别都要先启动，见 launch/storage_inspection_launch.py
"""


def main():
    rclpy.init()
    node = Node('storage_inspection')
    uavs = node.declare_parameter('uavs', 3).value
    site = load_site(node.declare_parameter('site_file', '').value)
    ambient = node.declare_parameter('ambient', 22.0).value         # 环境温度 度，用站里气象仪的
    speed = node.declare_parameter('speed', 0.0).value              # 舱和舱之间飞多快 m/s，0 用站点配置里的
    wind = node.declare_parameter('wind_toward', float('nan')).value    # 风往哪边吹 度，0 是 x 正方向，用站里气象仪的；不知道就不写
    toward = math.radians(wind) if math.isfinite(wind) else None
    watch = node.declare_parameter('watch', 40.0).value             # 出了险情，至少盯着看多久 s
    folder = node.declare_parameter('folder', '').value or os.path.expanduser('~/uav_inspection/' + time.strftime('storage_%Y%m%d_%H%M%S'))
    thread = spin_in_background(node)
    mission = StorageMission(node, site, range(1, uavs + 1), ambient, toward, speed, watch)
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
