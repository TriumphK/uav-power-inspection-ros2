#!/usr/bin/env python3
import argparse
import math
import re
import sys
import time

import rclpy
from rclpy.node import Node

from uav_fleet.fleet_client import FleetClient, spin_in_background, waypoint
from uav_interfaces.srv import UavCommand


"""
    命令行指挥编队和单机
    ---航点写成 x,y,z，后面可以加 @停几秒 和 /朝向（度），例如 20,0,8@3/90
    ---例子：uavctl.py form vee --uavs 1 2 3
             uavctl.py move 30,0,8 30,20,8@3
             uavctl.py task 2 -22,-12,5@3 --rejoin
             uavctl.py home
"""

PHASES = ['没有编队', '等人到齐', '正在排队形', '排好了，停着', '排好了，在走', '解散，各自回家']


def parse_point(text):
    yaw = float('nan')
    hold = 0.0
    if '/' in text:
        text, deg = text.split('/')
        yaw = math.radians(float(deg))
    if '@' in text:
        text, seconds = text.split('@')
        hold = float(seconds)
    x, y, z = [float(v) for v in text.split(',')]
    return waypoint(x, y, z, yaw, hold)


def show(client):
    r = client.reference
    if r:
        members = client.members()
        print(f'编队：{PHASES[r.phase]}，队形 {r.pattern}，在队里的 {members}，最大误差 {r.worst_error:.2f} m')
    else:
        print('没有收到编队管理的消息')
    for uav, s in sorted(client.states.items()):
        print(f'  {uav} 号  {s.mode_name:<9} 位置 ({s.position.x:7.2f}, {s.position.y:7.2f}, {s.position.z:6.2f})  '
              f'电量 {100 * s.battery:3.0f}%  {"单独行动  " if s.independent else ""}{s.message}')


def main():
    parser = argparse.ArgumentParser(description='指挥编队和单机')
    sub = parser.add_subparsers(dest='what', required=True)
    sub.add_parser('status', help='看每架在做什么')
    p = sub.add_parser('form', help='排队形，没起飞的会起飞')
    p.add_argument('pattern', choices=['line', 'column', 'vee', 'cross', 'bracket'])
    p.add_argument('--uavs', type=int, nargs='+', default=[], help='哪几架，不写就是所有连上的')
    p.add_argument('--spacing', type=float, default=0.0)
    p.add_argument('--at', type=float, nargs=3, help='编队中心在哪里')
    p.add_argument('--yaw', type=float, default=float('nan'), help='编队的前方朝哪边，度')
    p = sub.add_parser('move', help='整个编队沿航点走')
    p.add_argument('points', nargs='+')
    p.add_argument('--speed', type=float, default=0.0)
    p = sub.add_parser('pattern', help='换队形')
    p.add_argument('pattern', choices=['line', 'column', 'vee', 'cross', 'bracket'])
    p.add_argument('--spacing', type=float, default=0.0)
    sub.add_parser('hold', help='编队停下')
    sub.add_parser('resume', help='编队接着走')
    p = sub.add_parser('home', help='解散，各自回停机坪')
    p.add_argument('uavs', type=int, nargs='*')
    p = sub.add_parser('takeoff', help='一架单独起飞')
    p.add_argument('uav', type=int)
    p.add_argument('--height', type=float, default=0.0)
    p = sub.add_parser('goto', help='一架单独飞到一个点')
    p.add_argument('uav', type=int)
    p.add_argument('point')
    p.add_argument('--speed', type=float, default=0.0)
    p = sub.add_parser('task', help='一架脱队去飞一段')
    p.add_argument('uav', type=int)
    p.add_argument('points', nargs='+')
    p.add_argument('--speed', type=float, default=0.0)
    p.add_argument('--rejoin', action='store_true', help='做完自己归队')
    for name, text in (('stop', '一架停在原地'), ('join', '一架回到编队'), ('return', '一架返航'), ('kill', '一架立刻停桨，只在紧急时用')):
        p = sub.add_parser(name, help=text)
        p.add_argument('uav', type=int)
    p = sub.add_parser('land', help='一架降落')
    p.add_argument('uav', type=int)
    p.add_argument('pad', nargs='?', default='', help='停机坪的名字，不写就是原地')
    # 第一个坐标是负数的航点，例如 -8,12,11，前面加个空格，不然会被当成选项
    argv = [' ' + a if re.match(r'-[0-9.]+,', a) else a for a in sys.argv[1:]]
    args, ros_args = parser.parse_known_args(argv)

    rclpy.init(args=ros_args)
    node = Node('uavctl')
    client = FleetClient(node)
    thread = spin_in_background(node)
    time.sleep(1.0)
    ok, why = True, ''
    if args.what == 'status':
        show(client)
    elif args.what == 'form':
        ok, why = client.form(args.pattern, args.uavs, args.spacing, args.at, math.radians(args.yaw))
    elif args.what == 'move':
        ok, why = client.move([parse_point(t) for t in args.points], args.speed)
    elif args.what == 'pattern':
        ok, why = client.pattern(args.pattern, args.spacing)
    elif args.what == 'hold':
        ok, why = client.hold()
    elif args.what == 'resume':
        ok, why = client.resume()
    elif args.what == 'home':
        ok, why = client.home(args.uavs)
    elif args.what == 'takeoff':
        ok, why = client.takeoff(args.uav, args.height)
    elif args.what == 'goto':
        w = parse_point(args.point)
        ok, why = client.goto(args.uav, w.position.x, w.position.y, w.position.z, w.yaw, args.speed)
    elif args.what == 'task':
        flight = client.fly_path(args.uav, [parse_point(t) for t in args.points], args.speed, args.rejoin)
        while not flight.done and rclpy.ok():
            time.sleep(0.1)
        ok, why = flight.success, flight.message
    elif args.what == 'land':
        ok, why = client.land(args.uav, args.pad)
    else:
        code = {'stop': UavCommand.Request.HOLD, 'join': UavCommand.Request.JOIN, 'return': UavCommand.Request.HOME,
                'kill': UavCommand.Request.KILL}[args.what]
        ok, why = client.command(args.uav, code)
    if args.what != 'status':
        print('好的' if ok else '不行：' + why)
    rclpy.shutdown()
    thread.join(2.0)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
