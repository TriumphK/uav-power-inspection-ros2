import itertools
import math
import queue
import threading

from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from uav_fleet.fleet_client import waypoint
from uav_inspection.mission import FLYING, NAN, Mission
from uav_interfaces.msg import InspectionResult
from uav_perception import blade
from uav_perception.thermal import NORMAL, UNKNOWN
from uav_sites.turbine import view_name


class Spot:
    """叶片上的一处问题：从几个方向看到过，抵近看过没有"""

    def __init__(self, result, found):
        self.results, self.found = [result], [found]
        self.close = None               # 抵近看的 (InspectionResult, 缺陷)，没有找到缺陷时后面是 None

    def same(self, found):
        return any(f['blade'] == found['blade'] and math.dist(f['position'], found['position']) < 0.30 + 0.5 * max(f['length'], found['length']) for f in self.found)


class TurbineMission(Mission):
    """
        编队看风机叶片：一架先到机头正前方看一眼，算出叶片停在哪个角度；再一架一片，沿着叶片来回飞，一边飞一边看
        ---叶片停在哪里，风机自己报的只是大概数。没有看准之前，叶轮扫过的那一整片都不许进；看准了再换一张障碍物地图
        ---每片叶片从四个斜角各看一遍，前后缘和两个面都看得到。几架同时飞同一段，互相差 120 度，离得最远
        ---看到有问题的再抵近看一遍。四架、五架时多出来的专门负责抵近，和扫描同时进行；不然扫完以后各看各的
    """

    def __init__(self, node, site, uavs, speed=2.0, close_look=True):
        super().__init__(node, site, uavs)
        self.speed = speed              # 沿叶片飞多快
        self.close_look = close_look
        self.titles = site.titles()
        self.rules = self.load_rules('blade')
        self.rotor = self.world = None
        self.legs = {}                  # 叶片 -> 四段怎么飞
        self.spots = []
        self.jobs = queue.Queue()
        self.map_pub = node.create_publisher(String, '/site/map', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    # ---------- 流程 ----------
    def run(self):
        client, site = self.client, self.site
        if not client.wait_ready(self.uavs, 120.0):
            raise RuntimeError('有的飞机没有准备好：' + client.not_ready(self.uavs))
        self.start = client.now()
        (x, y, z), yaw = site.observe_point()
        self.say(f'{len(self.uavs)} 架起飞，看 {site.name}')
        self.order('起飞集合', lambda: client.form('vee', self.uavs, 6.0, (x, y, 14.0), yaw))
        self.order('升到轮毂那么高', lambda: client.move([waypoint(x, y, z, yaw)], 4.0), 180.0)
        self.find_rotor()
        self.change_map()
        self.legs = {b: site.legs(self.rotor, b, self.world) for b in site.blades}
        n = min(3, len(self.uavs))
        spare = self.uavs[n:]
        for u in spare:
            self.say(f'uav{u} 负责抵近')
            threading.Thread(target=self.close_loop, args=(u,), daemon=True).start()
        blades = list(site.blades)
        for i in range(0, len(blades), n):
            self.scan_blades(self.pair_up(self.uavs[:n], blades[i:i + n]), bool(spare))
        self.say('叶片都看过一遍，{} 处要抵近再看'.format(len(self.spots)) if self.spots else '叶片都看过一遍，没有看到问题')
        if self.close_look:
            if not spare:
                self.share_spots()
            client.wait(lambda: self.jobs.unfinished_tasks == 0, 900.0, 3600.0)
        self.wrap_up()
        self.say('看完了，返航')
        self.go_home()
        self.finish = client.now()

    def find_rotor(self):
        """离观察点最近的那一架看一眼。只用一架的图，另外的在后面等"""
        (x, y, z), _ = self.site.observe_point()
        uav = min(self.client.members(), key=lambda u: math.dist(self.at(u), (x, y, z)))
        for _ in range(3):
            r = self.look(uav, 'rotor', ['rotor'], ['rotor'])[0]
            if r.level != UNKNOWN:
                self.rotor = self.site.rotor(r.detail[0], r.detail[1])
                self.say(f'uav{uav} 看到{r.text}，有 {100.0 * r.confidence:.0f}% 像')
                self.conclude(r, quiet=True)
                return
            self.client.sleep(2.0)
        raise RuntimeError(f'{r.text}，不往前飞了')

    def change_map(self):
        """叶片在哪里已经知道了，换一张障碍物地图，几架都换"""
        self.world = self.site.map(self.rotor)
        self.map_pub.publish(String(data=self.world.text()))
        self.client.sleep(1.5)

    def pair_up(self, uavs, blades):
        """哪一架看哪片叶片：让最远的那一架飞得最近"""
        def far(order):
            return max(math.dist(self.at(u), self.begin(b)) for u, b in zip(order, blades))
        best = min(itertools.permutations(uavs, len(blades)), key=far)
        return dict(zip(blades, best))

    def begin(self, name):
        leg = next((k for k in self.legs[name] if k.start is not None), None)
        return self.rotor.at(name, leg.start, leg.view, leg.distance) if leg else self.rotor.hub

    # ---------- 沿着叶片看 ----------
    def scan_blades(self, pairs, at_once):
        self.say('，'.join(f'uav{u} 看叶片 {b}' for b, u in pairs.items()))
        for i in range(4):          # 每一段都等齐了再一起走，几架之间一直差 120 度
            self.together([(self.scan_leg, u, self.legs[b][i], at_once) for b, u in pairs.items()])

    def scan_leg(self, uav, leg, at_once):
        if leg.start is None:
            return
        rotor, name = self.rotor, leg.blade
        start, end = [rotor.at(name, r, leg.view, leg.distance) for r in (leg.start, leg.end)]
        way = [waypoint(*p, leg.yaw) for p in leg.via] + [waypoint(*start, leg.yaw, 0.5)]
        if not self.fly(uav, way, 180.0):
            leg.missed[:] = [self.site.reach()]
            return
        if not self.scan_on(uav, name, 'blade', [name], leg.pitch, [rotor.yaw, rotor.azimuth]):
            leg.missed[:] = [self.site.reach()]
            return
        self.fly(uav, [waypoint(*end, leg.yaw, 0.5)], 120.0, speed=self.speed, direct=True)
        response = self.scan_off(uav)
        low, high = min(leg.start, leg.end), max(leg.start, leg.end)
        seen = [tuple(float(v) for v in k.split()) for k in response.seen] if response else []
        leg.missed[:] = holes(seen, *self.site.reach())
        self.say(f'uav{uav} 从 {leg.view:.0f} 度看完叶片 {name} 的 {low:.1f} 到 {high:.1f} m')
        for r in response.results if response else ():
            self.add(r, at_once)

    def add(self, result, at_once):
        found = blade.unpack(result, self.rules)
        with self.lock:
            spot = next((s for s in self.spots if s.same(found)), None)
            if spot:
                spot.results.append(result)
                spot.found.append(found)
                return
            spot = Spot(result, found)
            self.spots.append(spot)
        self.say(f'叶片 {result.area} {result.text}')
        if at_once and self.close_look:
            self.jobs.put(spot)

    # ---------- 抵近 ----------
    def share_spots(self):
        """没有专门负责抵近的：一架看一片叶片上的，几架一起"""
        groups = {}
        for s in self.spots:
            groups.setdefault(s.found[0]['blade'], []).append(s)
        uavs = [u for u in self.uavs if self.client.mode(u) in FLYING]
        if not uavs or not groups:
            return
        todo = {u: [] for u in uavs}
        for spots in sorted(groups.values(), key=len, reverse=True):
            u = min(uavs, key=lambda k: (len(todo[k]), math.dist(self.at(k), spots[0].found[0]['position'])))
            todo[u] += spots
        self.together([(self.look_close, u, spots) for u, spots in todo.items() if spots])

    def close_loop(self, uav):
        while True:
            spots = [self.jobs.get()]
            while not self.jobs.empty() and len(spots) < 3:
                spots.append(self.jobs.get())
            try:
                self.look_close(uav, spots)
            except Exception as e:      # 这一批没有看成，任务还要继续
                self.say(f'抵近时出错：{e!r}')
            finally:
                for _ in spots:
                    self.jobs.task_done()

    def stand(self, spot):
        """抵近看站在哪里：前缘的缺陷绕过了边，从正前方看两边都看得到；别的从看得最正的方向"""
        best = min(spot.found, key=lambda f: f['slant'])
        view = 0.0 if best['place'] == 'leading' else best['view']
        for extra in (0.0, 1.0, 2.0, 3.5):
            for turn in (0.0, -15.0, 15.0, -30.0, 30.0):
                p, yaw, pitch = self.site.view_of(self.rotor, best['blade'], best['r'], view + turn, self.site.closeup + extra)
                if self.world.margin(p) > 0.85:
                    return p, yaw, pitch
        return None

    def look_close(self, uav, spots):
        places = [(s, self.stand(s)) for s in spots]
        places = [(s, k) for s, k in places if k is not None]
        if not places:
            return
        self.say(f'uav{uav} 抵近看 {"、".join(s.results[0].item for s, _ in places)}')

        def act(i):
            spot, (_, _, pitch) = places[i]
            name = spot.found[0]['blade']
            results = self.look(uav, name, [name], ['blade'], close=True, pitch=pitch, state=[self.rotor.yaw, self.rotor.azimuth])
            if any(r.level == UNKNOWN for r in results):
                return              # 没有看清，用远处看的结果
            near = [(r, blade.unpack(r, self.rules)) for r in results]
            near = [k for k in near if spot.same(k[1])]
            spot.close = max(near, key=lambda k: k[1]['area']) if near else (None, None)
        self.tour(uav, [(p, yaw) for _, (p, yaw, _) in places], act)

    # ---------- 收尾 ----------
    def wrap_up(self):
        for spot in sorted(self.spots, key=lambda s: (s.found[0]['blade'], s.found[0]['r'])):
            far = blade.combine(spot.found, self.rules)
            best = max(zip(spot.results, spot.found), key=lambda k: (-k[1]['slant'], k[1]['area']))[0]
            if spot.close is None:          # 没有抵近看
                result = best
                result.level, result.text = far['level'], far['text']
            elif spot.close[0] is None:     # 抵近看没有找到：远处看错了
                result = best
                result.level, result.close, result.text = NORMAL, True, f'抵近看没有问题（远处看是：{far["text"]}）'
            else:
                result, close = spot.close
                result.level, result.text = close['level'], close['text']
                if close['kind'] != far['kind'] or close['level'] != far['level']:
                    result.text += f'（远处看是：{far["text"]}）'
            same = sum(r.item.split('_')[0] == result.item for r in self.results)       # 两面的同一个高度各有一处，编号加上 _2
            result.item += f'_{same + 1}' if same else ''
            self.titles[result.item] = f'叶片 {result.area} {result.detail[1]:.1f} m'
            self.conclude(result)
        for b in self.site.blades:
            count = sum(1 for r in self.results if r.area == b and r.level not in (NORMAL, UNKNOWN))
            gaps = [f'{view_name(leg.view)} {a:.1f} 到 {c:.1f} m' for leg in self.legs[b] for a, c in leg.missed]
            r = InspectionResult(uav=0, area=b, item='', task='blade', level=UNKNOWN if gaps else NORMAL, value=float(count), around=NAN, unit='处',
                                 text=(f'没看到的：{"，".join(gaps)}' if gaps else '四个方向从叶根到叶尖都看了') + (f'，{count} 处有问题单独列出' if count else '，没有看到问题'))
            r.header.stamp = self.node.get_clock().now().to_msg()
            r.position.x, r.position.y, r.position.z = NAN, NAN, NAN
            self.conclude(r, quiet=True)
        angles = '，'.join(f'叶片 {b} 停在 {math.degrees(self.rotor.angle(b)) % 360.0:.0f} 度' for b in self.site.blades)
        self.summary = [f'机头朝 {math.degrees(self.rotor.yaw) % 360.0:.0f} 度，{angles}（站在机头前面看，从正上方顺时针）。']


def holes(seen, low, high, small=0.6):
    """从 low 到 high 里没有看到的几段，太短的不算"""
    out, at = [], low
    for a, b in sorted(seen):
        if a - at > small:
            out.append((at, a))
        at = max(at, b)
    if high - at > small:
        out.append((at, high))
    return out
