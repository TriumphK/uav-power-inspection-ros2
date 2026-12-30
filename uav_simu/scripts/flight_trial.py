#!/usr/bin/env python3
import argparse
import itertools
import math
import sys
import threading
import time

import rclpy
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

from uav_fleet.fleet_client import FleetClient, spin_in_background, waypoint
from uav_interfaces.msg import LandingPad, UavState
from uav_sites import load_site

"""
    自动测试飞行：编队、换队形、脱队归队、单独指挥、定点降落、落到会走的平台上，最后打印一张表
    ---先启动仿真（Gazebo 或者快速仿真）、uav_fleet 的 fleet_launch.py、uav_landing 的 landing_marker_launch.py
    ---位置都用仿真的真值算，不用无人机自己的定位
    ---ros2 run uav_simu flight_trial.py --uavs 3 --items form move split single pad platform home
"""

LEG = {'x500': 0.24, 'fast250': 0.09}
RADIUS = {'x500': 0.40, 'fast250': 0.22}


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Trial:
    def __init__(self, node, args, site):
        self.node, self.args, self.site = node, args, site
        self.client = FleetClient(node)
        self.uavs = list(range(1, args.uavs + 1))
        self.truth, self.platform, self.reported = {}, None, None
        self.map = site.map()
        self.lock = threading.Lock()
        self.closest = 1e9              # 两架之间，外廓到外廓
        self.margin = 1e9               # 离障碍物的安全距离还多多少
        self.rows = []
        for u in self.uavs:
            for topic in (f'/uav{u}/gz/odom', f'/uav{u}/truth'):       # Gazebo、快速仿真
                node.create_subscription(Odometry, topic, lambda m, u=u: self.on_truth(u, m), qos_profile_sensor_data)
        self.pad = next((p for p in site.pads if p.moving), None)
        if self.pad:
            node.create_subscription(Odometry, f'/{self.pad.name}/odom', self.on_platform, qos_profile_sensor_data)
        node.create_subscription(LandingPad, '/pads', self.on_pad, qos_profile_sensor_data)

    # ---------- 真值 ----------
    def on_truth(self, uav, msg):
        p = msg.pose.pose.position
        with self.lock:
            self.truth[uav] = (p.x, p.y, p.z, yaw_of(msg.pose.pose.orientation))
            if uav == self.uavs[0]:
                self.check()

    def on_platform(self, msg):
        p = msg.pose.pose.position
        self.platform = (p.x, p.y, p.z + self.pad.position[2], yaw_of(msg.pose.pose.orientation))

    def on_pad(self, msg):
        self.reported = (msg.position.x, msg.position.y, msg.position.z, msg.yaw)

    def check(self):
        """飞着的两两之间、离障碍物"""
        r = RADIUS[self.args.model]
        flying = [self.truth[u] for u in self.uavs if u in self.truth and self.client.mode(u) not in (UavState.OFFLINE, UavState.LANDED)]
        for a, b in itertools.combinations(flying, 2):
            self.closest = min(self.closest, math.dist(a[:3], b[:3]) - 2.0 * r)
        for u in self.uavs:
            if u in self.truth and self.client.mode(u) not in (UavState.OFFLINE, UavState.LANDED, UavState.TAKEOFF, UavState.LANDING):
                self.margin = min(self.margin, self.map.margin(self.truth[u][:3]) - r)

    def deck(self):
        return self.platform or self.reported

    # ---------- 记录 ----------
    def add(self, name, ok, text):
        self.rows.append((name, ok, text))
        print(f'{"通过" if ok else "没过"}  {name}：{text}', flush=True)

    def holding_error(self, seconds=4.0):
        """编队停稳以后，每架离自己的位置差多少，取这几秒里最大的"""
        self.client.sleep(2.0)
        worst, end = 0.0, self.client.now() + seconds
        while self.client.now() < end and rclpy.ok():
            slots = {s.id: s.position for s in self.client.reference.slots}
            with self.lock:
                for u, p in slots.items():
                    if u in self.truth:
                        worst = max(worst, math.dist(self.truth[u][:3], (p.x, p.y, p.z)))
            time.sleep(0.05)
        return worst

    def formed(self, timeout=90.0):
        self.client.sleep(1.0)
        return self.client.wait(self.client.formed, timeout, 1200.0)

    def area(self):
        """在哪里试编队：室外在停机坪上方，离线路远；室内在门厅里，只够一字排开"""
        return (-14.0, 0.0, 8.0) if hasattr(self.site, 'towers') else None

    # ---------- 项目 ----------
    def form(self):
        ok, why = self.client.form('vee', self.uavs, 4.0, self.area(), 0.0)
        if not ok or not self.formed(120.0):
            return self.add('排队形', False, why or '一直没有排好')
        self.add('起飞，排人字', True, f'停着时最大偏差 {self.holding_error():.2f} m')
        for name, title in (('line', '一字'), ('column', '纵队'), ('cross', '十字')):
            start = self.client.now()
            ok, why = self.client.pattern(name)
            done = ok and self.formed()
            took = self.client.now() - start
            error = self.holding_error() if done else float('nan')
            self.add(f'换成{title}', done and error < 0.6, f'{took:.0f} s 换好，停着时最大偏差 {error:.2f} m' if done else why or '一直没有排好')
        self.client.pattern('vee')
        self.formed()

    def move(self):
        x, y, z = self.area()
        points = [waypoint(x, y + 14, z + 4), waypoint(x + 12, y + 14, z + 4), waypoint(x + 12, y - 14, z), waypoint(x, y - 14, z), waypoint(x, y, z)]
        self.client.move(points, 3.0)
        self.client.sleep(1.0)
        worst, start = 0.0, self.client.now()
        while self.client.now() - start < 120.0 and rclpy.ok():
            r = self.client.reference
            if r.finished and r.phase == r.HOLDING:
                break
            slots = {s.id: s.position for s in r.slots}
            with self.lock:
                for u, p in slots.items():
                    if u in self.truth:
                        worst = max(worst, math.dist(self.truth[u][:3], (p.x, p.y, p.z)))
            time.sleep(0.05)
        r = self.client.reference
        self.add('整队走一圈', bool(r.finished) and worst < 1.5, f'{self.client.now() - start:.0f} s，走的时候最大偏差 {worst:.2f} m')

    def split(self):
        uav = self.uavs[1]
        x, y, z = self.area()
        target = (x - 8.0, y - 12.0, 5.0)
        flight = self.client.fly_path(uav, [waypoint(*target, 0.0, 3.0)], rejoin=True)
        ok = self.client.wait(lambda: flight.holding or flight.done, 60.0, 900.0)
        error = math.dist(self.truth[uav][:3], target)
        others = self.client.members()
        back = self.client.wait(lambda: self.client.mode(uav) == UavState.FORMATION, 90.0, 1200.0)
        formed = self.formed()
        self.add(f'{uav} 号脱队，做完自己归队', ok and back and formed and error < 0.5 and uav not in others,
                 f'到点偏差 {error:.2f} m，这时队里剩 {others}，' + ('归队以后重新排好' if back and formed else '没有回来'))

    def single(self):
        uav = self.uavs[-1]
        x, y, z = self.area()
        target = (x + 6.0, y + 12.0, 11.0)
        self.client.goto(uav, *target, yaw=1.57)
        ok = self.client.wait(lambda: math.dist(self.truth[uav][:3], target) < 0.3, 60.0, 900.0)
        self.client.sleep(2.0)
        error, turn = math.dist(self.truth[uav][:3], target), abs(self.truth[uav][3] - 1.57)
        held = self.client.formed()
        self.client.join(uav)
        back = self.client.wait(lambda: self.client.mode(uav) == UavState.FORMATION, 60.0, 900.0) and self.formed()
        self.add(f'单独指挥 {uav} 号，再叫回来', ok and back and held and turn < 0.1, f'到点偏差 {error:.2f} m，别的{"没有动" if held else "也动了"}，{"归队了" if back else "没有归队"}')

    def land_on(self, uav, name, where, title, limit):
        """降落，再看停在坪上的哪里、有没有滑走。where() 返回坪面现在的 (x, y, z, yaw)"""
        start = self.client.now()
        ok, why = self.client.land(uav, name)
        if not ok:
            return self.add(title, False, why)
        landed = self.client.wait(lambda: self.client.mode(uav) == UavState.LANDED, 120.0, 1800.0)
        took = self.client.now() - start
        if not landed:
            return self.add(title, False, f'没有落下来，{self.client.states[uav].mode_name}：{self.client.states[uav].message}')

        def offset():
            d, p = where(), self.truth[uav]
            dx, dy = p[0] - d[0], p[1] - d[1]
            c, s = math.cos(d[3]), math.sin(d[3])
            return c * dx + s * dy, -s * dx + c * dy, p[2] - d[2] - LEG[self.args.model]

        first = offset()
        self.client.sleep(self.args.stay)
        last = offset()
        error, slide = math.hypot(*last[:2]), math.dist(first[:2], last[:2])
        self.add(title, error < limit and abs(last[2]) < 0.06, f'{took:.0f} s，离标识中心 {error:.2f} m，落稳以后又动了 {slide:.2f} m')

    def fixed(self, name):
        p = next(k for k in self.site.pads if k.name == name)
        return lambda: (*p.position, p.yaw)

    def airborne(self, uav):
        """停在地上的先起飞"""
        if self.client.mode(uav) in (UavState.LANDED, UavState.OFFLINE):
            self.client.wait_ready([uav], 30.0)
            self.client.takeoff(uav, 1.6 if self.site.map().indoor else 5.0)
            self.client.wait(lambda: self.client.mode(uav) == UavState.HOLD, 40.0, 600.0)

    def pad_item(self):
        uav = self.uavs[0]
        self.airborne(uav)
        name = 'H9' if any(p.name == 'H9' for p in self.site.pads) else 'H1'
        size = next(p.size for p in self.site.pads if p.name == name)
        self.land_on(uav, name, self.fixed(name), f'{uav} 号落到 {name}', 0.25 * size)

    def set_motion(self, motion, speed, size):
        """Gazebo 里的平台：改 platform_node 的参数。快速仿真里平台怎么走是启动时定的"""
        service = self.node.create_client(SetParameters, f'/{self.pad.name}/platform_node/set_parameters')
        if not service.wait_for_service(timeout_sec=3.0):
            return
        values = [Parameter('speed', value=float(speed)), Parameter('size', value=float(size)), Parameter('motion', value=motion)]
        future = service.call_async(SetParameters.Request(parameters=[v.to_parameter_msg() for v in values]))
        end = time.time() + 5.0
        while not future.done() and time.time() < end:
            time.sleep(0.02)

    def stop_platform(self):
        """再起飞以前先让平台停下：平台转着弯时，PX4 会把转弯当成陀螺仪的零偏，朝向就不准了，也可能不肯解锁"""
        self.set_motion('still', 0.0, 3.0)
        self.client.sleep(3.0)

    def platform_item(self):
        """平台停着、直着走、绕圈，各落一次"""
        uav = self.uavs[0]
        plans = [('still', 0.0, 3.0, '停着')]
        for speed in self.args.speeds:
            plans += [('line', speed, self.args.size, f'直着走 {speed:g} m/s'), ('circle', speed, self.args.size, f'绕圈 {speed:g} m/s')]
        for motion, speed, size, title in plans:
            self.airborne(uav)
            self.set_motion(motion, speed, size)
            self.client.sleep(3.0)
            self.land_on(uav, self.pad.name, self.deck, f'{uav} 号落到平台上，平台{title}', 0.3 * self.pad.size)
            self.stop_platform()

    def home(self):
        for u in self.uavs:         # 停在别处的先起飞
            if math.dist(self.truth[u][:2], self.fixed(f'H{u}')()[:2]) > 0.5:
                self.airborne(u)
        self.client.home(self.uavs)
        for u in self.uavs:
            if self.client.mode(u) in (UavState.HOLD, UavState.FLY, UavState.TASK):
                self.client.command(u, 6)
        ok = self.client.wait(lambda: all(self.client.mode(u) == UavState.LANDED for u in self.uavs), 180.0, 2400.0)
        self.client.sleep(2.0)
        errors = [math.dist(self.truth[u][:2], self.fixed(f'H{u}')()[:2]) for u in self.uavs]
        self.add('全部返航，落在自己的停机坪上', ok and max(errors) < 0.25, '离标识中心 ' + '、'.join(f'{e:.2f}' for e in errors) + ' m')

    def run(self):
        if not self.client.wait_ready(self.uavs, 180.0) or not self.client.wait(lambda: len(self.truth) == len(self.uavs), 30.0):
            self.add('准备', False, '有的飞机没有准备好：' + self.client.not_ready(self.uavs))
            return
        start, wall = self.client.now(), time.time()
        items = {'form': self.form, 'move': self.move, 'split': self.split, 'single': self.single, 'pad': self.pad_item,
                 'platform': self.platform_item, 'home': self.home}
        for name in self.args.items:
            items[name]()
        used = self.client.now() - start
        if len(self.uavs) > 1:
            self.add('飞着的时候两架之间', self.closest > 0.0, f'最近 {self.closest:.2f} m（外廓到外廓）')
        self.add('离障碍物的安全距离', self.margin > -0.05, f'最少还多 {self.margin:.2f} m')
        print(f'仿真 {used:.0f} s，实时率 {used / max(1e-3, time.time() - wall):.2f}')


def main():
    parser = argparse.ArgumentParser(description='自动测试飞行')
    parser.add_argument('--uavs', type=int, default=3)
    parser.add_argument('--model', default='x500')
    parser.add_argument('--site', default='line_220kv')
    parser.add_argument('--items', nargs='+', default=['form', 'move', 'split', 'single', 'pad', 'platform', 'home'],
                        choices=['form', 'move', 'split', 'single', 'pad', 'platform', 'home'])
    parser.add_argument('--speeds', type=float, nargs='+', default=[0.5, 1.0], help='平台走多快 m/s')
    parser.add_argument('--size', type=float, default=4.0, help='平台走的半径 m，来回走时是离起点最远多少')
    parser.add_argument('--stay', type=float, default=4.0, help='落下来以后跟着平台走多久 s，看会不会滑走')
    args, ros_args = parser.parse_known_args()
    from uav_simu.gz_setup import find_file
    rclpy.init(args=ros_args)
    node = Node('flight_trial', parameter_overrides=[Parameter('use_sim_time', value=True)])
    thread = spin_in_background(node)
    trial = Trial(node, args, load_site(find_file('uav_sites', 'config', args.site)))
    try:
        trial.run()
    except Exception as e:
        trial.add('测试脚本', False, repr(e))
    print('\n| 项目 | 结果 | 说明 |\n|---|---|---|')
    for name, ok, text in trial.rows:
        print(f'| {name} | {"通过" if ok else "没过"} | {text} |')
    rclpy.try_shutdown()
    thread.join(2.0)
    return 0 if all(ok for _, ok, _ in trial.rows) else 1


if __name__ == '__main__':
    sys.exit(main())
