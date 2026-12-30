import os
import threading
import time

import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
from rclpy.qos import QoSProfile

from uav_fleet.fleet_client import FleetClient
from uav_interfaces.msg import InspectionResult, UavState
from uav_interfaces.srv import Inspect
from uav_perception.thermal import LEVEL_TITLES, NORMAL, UNKNOWN

NAN = float('nan')


class Mission:
    """
        两种巡检公用的部分：让某一架看一看、收结果、发布结果、返航
        ---每架可以在自己的线程里走流程，互相不等
        ---判断热不热要和别的相、别的柜子比，所以放在这里，不放在单机上
    """

    def __init__(self, node, site, uavs):
        self.node = node
        self.site = site
        self.uavs = list(uavs)
        self.client = FleetClient(node)
        self.inspectors = {u: node.create_client(Inspect, f'/uav{u}/inspect') for u in self.uavs}
        self.publisher = node.create_publisher(InspectionResult, '/inspection/results', QoSProfile(depth=100))
        self.lock = threading.Lock()
        self.results = []           # 最后的结论
        self.log = []               # (仿真时间, 说了什么)
        self.stats = {u: {'requests': 0, 'images': 0, 'raw_bytes': 0, 'sent_bytes': 0, 'compute_ms': 0.0} for u in self.uavs}
        self.start = None
        self.finish = None
        with open(os.path.join(get_package_share_directory('uav_perception'), 'config', 'thermal.yaml'), encoding='utf-8') as f:
            self.rules = yaml.safe_load(f)

    def say(self, text):
        now = self.client.now()
        self.log.append((now, text))
        self.node.get_logger().info(text)

    # ---------- 识别 ----------
    def look(self, uav, area, items, tasks, close=False, tries=2):
        """让一架看一看面前的设备，返回结果列表。没有答复就再试一次"""
        request = Inspect.Request(area=area, items=list(items), tasks=list(tasks), close=close)
        why = '没有收到答复'
        for _ in range(tries):
            if not self.inspectors[uav].wait_for_service(timeout_sec=10.0):
                why = '没有启动识别节点'
                continue
            future = self.inspectors[uav].call_async(request)
            wall = time.time()
            while not future.done() and time.time() - wall < 150.0:
                time.sleep(0.02)
            if not future.done():
                self.inspectors[uav].remove_pending_request(future)
                continue
            response = future.result()
            with self.lock:
                s = self.stats[uav]
                s['requests'] += 1
                s['images'] += response.images
                s['raw_bytes'] += response.raw_bytes
                s['compute_ms'] += response.compute_ms
                s['sent_bytes'] += sum(len(r.text.encode()) + len(r.thumbnail) + 60 for r in response.results)
            if response.success:
                return list(response.results)
            why = response.message
        self.say(f'uav{uav} 看 {area} {" ".join(items)} 没有成功：{why}')
        return [self.unknown(uav, area, item, task, why, close) for task in tasks for item in (items if task != 'person' else [''])]

    def unknown(self, uav, area, item, task, why, close=False):
        r = InspectionResult(uav=uav, area=area, item=item, task=task, level=UNKNOWN, value=NAN, around=NAN, text=why, close=close,
                             position=Point(x=NAN, y=NAN, z=NAN))
        r.header.stamp = self.node.get_clock().now().to_msg()
        return r

    def conclude(self, result, quiet=False):
        """一条结论定下来了：记下来，发布出去"""
        with self.lock:
            self.results.append(result)
        self.publisher.publish(result)
        if result.level != NORMAL and not quiet:
            self.say(f'{LEVEL_TITLES[result.level]}：{result.area} {result.item} {result.text}')

    # ---------- 飞 ----------
    def fly(self, uav, points, timeout=180.0, **options):
        """让一架自己飞一段，等它飞完。返回成不成"""
        flight = self.client.fly_path(uav, points, **options)
        self.client.wait(lambda: flight.done, timeout, 1800.0)
        if not flight.done:
            flight.cancel()
        if not (flight.done and flight.success):
            self.say(f'uav{uav} 没有飞到：{flight.message or "超时"}')
        return flight.done and flight.success

    def go_home(self, timeout=300.0):
        """全部返航，等都落好"""
        landed = lambda: all(self.client.mode(u) == UavState.LANDED for u in self.uavs)
        for _ in range(3):
            self.client.home(self.uavs)
            for u in self.uavs:
                if self.client.mode(u) not in (UavState.RETURN, UavState.LANDING, UavState.LANDED):
                    self.client.command(u, 6)       # UavCommand.HOME
            if self.client.wait(landed, timeout, 1800.0):
                self.say('全部降落')
                return True
        self.say('有的没有降落：' + '，'.join(f'uav{u} {self.client.states[u].mode_name}' for u in self.uavs if u in self.client.states))
        return False

    def run(self):
        raise NotImplementedError
