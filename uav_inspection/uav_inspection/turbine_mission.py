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
from uav_sites.turbine import blade_offset, view_name


def one_place(a, b):
    """两次看到的是不是同一处：沿着叶片、绕着叶片都挨得上才是。长长的一条不能把旁边的也算进来"""
    (la, wa), (lb, wb) = [(f['width'], f['length']) if f['across'] else (f['length'], f['width']) for f in (a, b)]
    return (a['blade'] == b['blade'] and abs(a['local'][0] - b['local'][0]) < 0.30 + 0.5 * max(la, lb)
            and math.dist(a['local'][1:], b['local'][1:]) < 0.30 + 0.5 * max(wa, wb))


class Spot:
    """叶片上的一处问题：从几个方向看到过，抵近看过没有"""

    def __init__(self, result, found):
        self.results, self.found = [result], [found]
        self.close = None               # 抵近看的 (InspectionResult, 缺陷)，没有找到缺陷时两个都是 None

    def same(self, found):
        return any(one_place(f, found) for f in self.found)

    def twin(self, other):
        """抵近一看，两处其实是同一处：朝向慢慢变，前后两趟算出来的位置会差一截，扫描的时候没有合到一起"""
        a, b = [s.close[1] if s.close else None for s in (self, other)]
        return a is not None and b is not None and a['kind'] == b['kind'] and one_place(a, b)


class TurbineMission(Mission):
    """
        编队看风机叶片：一架先到机头正前方看一眼，算出叶片停在哪个角度；再一架一片，沿着叶片来回飞，一边飞一边看
        ---叶片停在哪里，风机自己报的只是大概数。没有看准之前，叶轮扫过的那一整片都不许进；看准了再换一张障碍物地图
        ---每片叶片从四个斜角各看一遍，前后缘和两个面都看得到。几架同时飞同一段，互相差 120 度，离得最远
        ---沿着叶片一路对边，叶片在哪里就从差半米变成差几厘米，抵近的时候用量准了的
        ---看到有问题的再抵近看一遍。四架、五架时多出来的先负责抵近，和扫描同时进行；扫完了，剩下的几架一起看
    """

    def __init__(self, node, site, uavs, speed=2.0, close_look=True):
        super().__init__(node, site, uavs)
        self.speed = speed              # 沿叶片飞多快
        self.close_look = close_look
        self.titles = site.titles()
        self.rules = self.load_rules('blade')
        self.rotor = self.world = None
        self.legs = {}                  # 叶片 -> 四段怎么飞
        self.offsets = {}               # 叶片 -> 每一段量出来它偏了多少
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
            self.share_spots(self.left_over() if spare else self.spots, self.uavs[:n] if spare else self.uavs)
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
        if response and len(response.offset) == 3:
            self.offsets.setdefault(name, []).append(tuple(response.offset))
        self.say(f'uav{uav} 从 {leg.view:.0f} 度看完叶片 {name} 的 {low:.1f} 到 {min(high, self.site.radius):.1f} m')
        for r in response.results if response else ():
            self.add(r, at_once)

    def add(self, result, at_once):
        found = self.unpack(result, self.rotor)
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

    def unpack(self, result, rotor):
        """local 是在叶片上的位置：叶片在哪里量准以后，空间里的位置会挪，叶片上的不会"""
        found = blade.unpack(result, self.rules)
        found['local'] = rotor.local(found['blade'], found['position'])
        return found

    def better(self, name, view):
        """叶片在哪里量准了的 Rotor；view 这个方向还没有量过就用原来的"""
        offset = blade_offset(self.offsets.get(name, ()), view)
        return self.site.rotor(self.rotor.yaw, self.rotor.azimuth, {name: offset}) if offset else self.rotor

    # ---------- 抵近 ----------
    def left_over(self):
        """扫描完了，还没有人去抵近的"""
        spots = []
        while not self.jobs.empty():
            spots.append(self.jobs.get())
            self.jobs.task_done()
        return spots

    def share_spots(self, spots, uavs):
        """一架看一片叶片上的，几架一起"""
        groups = {}
        for s in spots:
            groups.setdefault(s.found[0]['blade'], []).append(s)
        uavs = [u for u in uavs if self.client.mode(u) in FLYING]
        if not uavs or not groups:
            return
        todo = {u: [] for u in uavs}
        for some in sorted(groups.values(), key=len, reverse=True):
            u = min(uavs, key=lambda k: (len(todo[k]), math.dist(self.at(k), some[0].found[0]['position'])))
            todo[u] += some
        self.together([(self.look_close, u, some) for u, some in todo.items() if some])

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
        """抵近看站在哪里：前缘的缺陷绕过了边，从正前方看两边都看得到；别的从看得最正的方向。返回 (位置, 朝向, 云台, Rotor)"""
        best = min(spot.found, key=lambda f: f['slant'])
        view = 0.0 if best['place'] == 'leading' else best['view']
        second = None
        for extra in (0.0, 1.0, 2.0, 3.5):
            for turn in (0.0, -15.0, 15.0, -30.0, 30.0, -45.0, 45.0):
                rotor = self.better(best['blade'], view + turn)
                r, front, along = best['local']
                side = front * math.sin(math.radians(view + turn)) - along * math.cos(math.radians(view + turn))
                p, yaw, pitch = self.site.view_of(rotor, best['blade'], r, view + turn, self.site.closeup + extra, side)
                if self.world.margin(p) > 0.85:
                    if not self.site.tower_behind(p, rotor.place(best['blade'], best['local']), 1.5):
                        return p, yaw, pitch, rotor
                    second = second or (p, yaw, pitch, rotor)       # 后面是塔筒，边看不清：实在没有别的地方才站这里
        return second

    def look_close(self, uav, spots):
        places = [(s, self.stand(s)) for s in spots]
        places = [(s, k) for s, k in places if k is not None]
        if not places:
            return
        self.say(f'uav{uav} 抵近看 {"、".join(s.results[0].item for s, _ in places)}')

        def act(i):
            spot, (_, _, pitch, rotor) = places[i]
            name = spot.found[0]['blade']
            results = self.look(uav, name, [name], ['blade'], close=True, pitch=pitch, state=[rotor.yaw, rotor.azimuth, *rotor.offsets.get(name, ())])
            if any(r.level == UNKNOWN for r in results):
                return              # 没有看清，用远处看的结果
            near = [(r, self.unpack(r, rotor)) for r in results]
            near = [k for k in near if spot.same(k[1])]
            kinds = {f['kind'] for f in spot.found}
            spot.close = max(near, key=lambda k: (k[1]['kind'] in kinds, k[1]['area'])) if near else (None, None)
        self.tour(uav, [(p, yaw) for _, (p, yaw, _, _) in places], act)

    # ---------- 收尾 ----------
    def write(self, result, found):
        """把定下来的类型、大小写进结论里"""
        found = blade.finish_words(found, self.rules)
        result.kind, result.level, result.text = found['kind'], found['level'], found['text']
        result.detail = [float(v) for v in blade.pack(found)]
        result.value, result.unit = (100.0 * found['length'], 'cm') if found['kind'] == 'crack' else (found['area'], 'cm2')
        return found

    def wrap_up(self):
        spots = []
        for spot in self.spots:
            twin = next((s for s in spots if s.twin(spot)), None)
            if twin:
                twin.results += spot.results
                twin.found += spot.found
            else:
                spots.append(spot)
        for spot in sorted(spots, key=lambda s: (s.found[0]['blade'], s.found[0]['r'])):
            kind = blade.vote(spot.found, spot.close[1] if spot.close else None)
            far = blade.combine(spot.found, self.rules)
            best = max(zip(spot.results, spot.found), key=lambda k: (-k[1]['slant'], k[1]['area']))[0]
            if spot.close is None:          # 没有抵近看
                result = best
                self.write(result, dict(far, kind=kind))
                p = self.better(far['blade'], far['view']).place(far['blade'], far['local'])
                result.position.x, result.position.y, result.position.z = [float(v) for v in p]
            elif spot.close[0] is None:     # 抵近看没有找到：远处看错了
                result = best
                result.level, result.close, result.text = NORMAL, True, f'抵近看没有问题（远处看是：{far["text"]}）'
            else:
                result, close = spot.close
                if far['length'] > 1.5 and close['kind'] == far['kind']:        # 抵近一张图装不下，大小用远处量的
                    close = dict(close, **{k: far[k] for k in ('r', 'length', 'width', 'area', 'across')})
                close = self.write(result, dict(close, kind=kind))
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
            r.detail = [float(v) for v in self.better(b, 0.0).offsets.get(b, ())]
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
