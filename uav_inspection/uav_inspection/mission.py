import os
import threading
import time

import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
from rclpy.qos import QoSProfile

from uav_fleet.fleet_client import FleetClient, waypoint
from uav_interfaces.msg import InspectionResult, UavState
from uav_interfaces.srv import Inspect, Scan
from uav_perception.thermal import CRITICAL, LEVEL_TITLES, NORMAL, NOTICE, SERIOUS, UNKNOWN

NAN = float('nan')
RANK = {NORMAL: 0, UNKNOWN: 1, NOTICE: 2, SERIOUS: 3, CRITICAL: 4}      # 哪个更严重。没看清的比正常的要紧
FLYING = (UavState.HOLD, UavState.FLY, UavState.FORMATION, UavState.TASK, UavState.REJOIN)      # 在天上、可以派任务的


class Mission:
    """
        几种巡检公用的部分：指挥编队、让某一架看一看、边飞边看、一个一个地方停下来看、收结果、发布结果、返航
        ---每架可以在自己的线程里走流程，互相不等
        ---判断热不热要和别的相、别的柜子比，所以放在这里，不放在单机上
    """

    def __init__(self, node, site, uavs):
        self.node = node
        self.site = site
        self.uavs = list(uavs)
        self.client = FleetClient(node)
        self.inspectors = {u: node.create_client(Inspect, f'/uav{u}/inspect') for u in self.uavs}
        self.scanners = {u: node.create_client(Scan, f'/uav{u}/scan') for u in self.uavs}
        self.scanning = {}          # 几号机 -> 正在边飞边看什么
        self.flights = {}           # 几号机 -> 最近一次 fly，中途要叫停时用
        self.blind = {u: 0 for u in self.uavs}      # 连着几次没有看成：没有拍到能用的图，或者什么都没有看清
        self.publisher = node.create_publisher(InspectionResult, '/inspection/results', QoSProfile(depth=100))
        self.lock = threading.Lock()
        self.results = []           # 最后的结论
        self.log = []               # (仿真时间, 说了什么)
        self.summary = []           # 写在报告最前面的几句话
        self.stopped = ''           # 中途停下来的，为什么
        self.titles = {}            # 编号 -> 中文名
        self.unseen = []            # 没看清的编号，太多了不一条一条写，只放在 report.json 里
        self.stats = {u: {'requests': 0, 'images': 0, 'raw_bytes': 0, 'sent_bytes': 0, 'compute_ms': 0.0, 'scan_images': 0, 'scan_ms': 0.0} for u in self.uavs}
        self.start = None
        self.finish = None
        self.rules = self.load_rules('thermal')

    @staticmethod
    def load_rules(name):
        """判据，在 uav_perception/config 里"""
        with open(os.path.join(get_package_share_directory('uav_perception'), 'config', name + '.yaml'), encoding='utf-8') as f:
            return yaml.safe_load(f)

    def say(self, text):
        now = self.client.now()
        self.log.append((now, text))
        self.node.get_logger().info(text)

    # ---------- 编队 ----------
    def order(self, what, call, timeout=120.0):
        """给编队下命令，等排好、停住"""
        ok, why = call()
        if not ok:
            raise RuntimeError(f'{what}：{why}')
        self.client.sleep(1.0)
        if not self.client.wait(self.client.formed, timeout, 1800.0):
            r = self.client.reference
            raise RuntimeError(f'{what}：编队一直没有排好，最大误差 {r.worst_error:.1f} m' if r else f'{what}：没有编队管理的消息')

    def at(self, uav):
        p = self.client.states[uav].position
        return p.x, p.y, p.z

    def together(self, jobs):
        """几架同时做，都做完再往下。jobs 是 [(函数, 参数...)]，返回每个的结果；出错的是 None"""
        out = [None] * len(jobs)

        def run(i, call, *args):
            try:
                out[i] = call(*args)
            except Exception as e:      # 一架出错，别的接着做
                self.say(f'出错：{e!r}')
        threads = [threading.Thread(target=run, args=(i, *job)) for i, job in enumerate(jobs)]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        return out

    # ---------- 识别 ----------
    def call(self, client, request, timeout=150.0):
        """等答复，没有就是 None"""
        future = client.call_async(request)
        wall = time.time()
        while not future.done() and time.time() - wall < timeout:
            time.sleep(0.02)
        if not future.done():
            client.remove_pending_request(future)
            return None
        return future.result()

    def count(self, uav, response, scan=False):
        with self.lock:
            s = self.stats[uav]
            s['requests'] += 1
            s['images'] += response.images
            s['raw_bytes'] += response.raw_bytes
            s['compute_ms'] += response.compute_ms
            s['sent_bytes'] += sum(len(r.text.encode()) + len(r.thumbnail) + 60 + 4 * len(r.detail) for r in response.results)
            if scan:
                s['scan_images'] += response.images
                s['scan_ms'] += response.compute_ms
                s['sent_bytes'] += sum(len(k) + 4 for k in response.seen)

    def look(self, uav, area, items, tasks, close=False, tries=2, pitch=0.0, state=()):
        """让一架看一看面前的设备，返回结果列表。没有答复就再试一次。pitch 是云台往下多少 rad"""
        request = Inspect.Request(area=area, items=list(items), tasks=list(tasks), close=close, pitch=float(pitch), state=[float(v) for v in state])
        why = '没有收到答复'
        for _ in range(tries):
            if not self.inspectors[uav].wait_for_service(timeout_sec=10.0):
                why = '没有启动识别节点'
                continue
            response = self.call(self.inspectors[uav], request)
            if response is None:
                continue
            self.count(uav, response)
            if response.success:
                self.blind[uav] = self.blind[uav] + 1 if self.vague(response.results) else 0
                return list(response.results)
            why = response.message
        self.blind[uav] += 1
        self.say(f'uav{uav} 看 {area} {" ".join(items)} 没有成功：{why}')
        return [self.unknown(uav, area, item, task, why, close) for task in tasks for item in (items if task != 'person' else [''])]

    def vague(self, results):
        """图拍到了，但是什么都没有看清：起雾、镜头脏了、飞机不在它以为的地方。和没有拍到一样算，哪种任务要就自己写"""
        return False

    def scan_on(self, uav, area, task, items, pitch=0.0, state=()):
        """让一架开始边飞边看，返回成不成"""
        request = Scan.Request(on=True, area=area, items=list(items), task=task, pitch=float(pitch), state=[float(v) for v in state])
        self.scanning[uav] = request
        response = self.ask_scanner(uav, request)
        if response is None or not response.success:
            self.say(f'uav{uav} 没有开始看 {area}：{response.message if response else "没有收到答复"}')
        return response is not None and response.success

    def scan_off(self, uav):
        """停下来，返回这一路看到的 Scan.Response；没有看成就是 None"""
        request = self.scanning.pop(uav, None)
        if request is None:
            return None
        response = self.ask_scanner(uav, Scan.Request(on=False, area=request.area, items=request.items, task=request.task, pitch=request.pitch, state=request.state))
        if response is None or not response.success:
            self.blind[uav] += 1
            self.say(f'uav{uav} 看 {request.area} 没有成功：{response.message if response else "没有收到答复"}')
            return None
        self.blind[uav] = 0
        self.count(uav, response, scan=True)
        return response

    def ask_scanner(self, uav, request, tries=3):
        """同样的请求多发几次没有关系，所以等不到就再发"""
        for _ in range(tries):
            if self.scanners[uav].wait_for_service(timeout_sec=10.0):
                response = self.call(self.scanners[uav], request, 40.0)
                if response is not None:
                    return response
        return None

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
    def fly(self, uav, points, timeout=180.0, quiet=False, **options):
        """让一架自己飞一段，等它飞完。返回成不成。quiet：没有飞到也不说，由叫的地方去说"""
        flight = self.flights[uav] = self.client.fly_path(uav, points, **options)
        self.client.wait(lambda: flight.done, timeout, 1800.0)
        if not flight.done:
            flight.cancel()
        if not (flight.done and flight.success) and not quiet:
            self.say(f'uav{uav} 先停下' if flight.message == '取消了' else f'uav{uav} 没有飞到：{flight.message or "超时"}')
        return flight.done and flight.success

    def tour(self, uav, stops, act, speed=0.0, hold=9.0, **options):
        """
            一个一个地方停下来看。stops 是 [(位置, 朝向)]，停在第 i 个的时候叫 act(i)
            ---每个地方停 hold 秒，够拍两张、算完；act 没有做完飞机就走了的话，那一次拍不到图
            ---连着几个地方都没有看成，多半是相机坏了，后面的不再去
        """
        flight = self.client.fly_path(uav, [waypoint(*p, yaw, hold) for p, yaw in stops], speed=speed, **options)
        seen = 0
        while not flight.done:
            if not self.client.wait(lambda: flight.done or (flight.holding and flight.reached > seen), 120.0, 1800.0):
                flight.cancel()
                break
            if flight.done:
                break
            seen = flight.reached
            act(seen - 1)
            if self.blind[uav] > 3 and not flight.done:
                self.say(f'uav{uav} 连着 {self.blind[uav]} 次都没有看成，后面的不去了')
                flight.cancel()
                break
        return flight

    def able(self):
        """能派去抵近看的：在天上，刚才也看成了的。都没有看成，就还是都算上"""
        up = [u for u in self.uavs if self.client.mode(u) in FLYING]
        return [u for u in up if not self.blind.get(u)] or up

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
