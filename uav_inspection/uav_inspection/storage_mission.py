import math
import threading

from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from uav_fleet.fleet_client import waypoint
from uav_inspection.mission import FLYING, NAN, Mission
from uav_interfaces.msg import InspectionResult
from uav_perception import storage
from uav_perception.thermal import CRITICAL, NORMAL, NOTICE, SERIOUS, UNKNOWN

TASKS = ['temperature', 'door', 'smoke', 'person']
RANK = {NORMAL: 0, UNKNOWN: 1, NOTICE: 2, SERIOUS: 3, CRITICAL: 4}


class StorageMission(Mission):
    """
        储能站巡检：每个舱斜对着两个角各看一眼，舱体温度、液冷机组、舱门、有没有烟、有没有人一起看
        ---谁空了谁去拿下一个舱。先看远的，越看离家越近
        ---发现冒烟、舱体很热，就是险情：马上报警，别的先停下，在警戒范围里的都退出去；
           然后把警戒范围加到各架的障碍物地图里，后面的路自己绕开，警戒范围外面的舱接着看完
        ---发现险情的那一架退到上风侧远处盯着：还有没有烟、温度还升不升、附近有没有人
    """

    def __init__(self, node, site, uavs, ambient, toward=None, speed=0.0, watch=40.0):
        super().__init__(node, site, uavs)
        self.ambient = ambient                  # 环境温度，用站里的气象仪
        self.toward = toward                    # 风往哪边吹 rad，用站里的气象仪；不知道就是 None
        self.speed = speed or site.patrol['speed']
        self.watch_time = watch                 # 出了险情至少盯多久 s
        self.titles = site.titles()
        self.storage_rules = self.load_rules('storage')
        self.map_pub = node.create_publisher(String, '/site/map', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.world = site.map()
        self.left = list(site.units)            # 还没有人去看的舱
        self.busy = set()                       # 正在看舱的几架
        self.heat = {}                          # 哪一块地方 -> 看到的最热的那一次
        self.smoke = {}                         # 舱 -> 有没有烟
        self.people = []                        # 看到的人 [(x, y, 哪一架)]
        self.skipped = {}                       # 在警戒范围里、没有去看的：舱 -> 少看了几个角
        self.danger = None                      # 险情：{'unit', 'uav', 'why', 'at', 'clear', 'closest', 'looks'}
        self.clear = threading.Event()          # 没有险情，或者人都退出去、地图也换好了
        self.clear.set()
        self.alarm_lock = threading.Lock()
        self.leaving = set()                    # 正在往警戒范围外面退的

    def run(self):
        client, site = self.client, self.site
        if not client.wait_ready(self.uavs, 120.0):
            raise RuntimeError('有的飞机没有准备好：' + client.not_ready(self.uavs))
        self.start = client.now()
        self.map_pub.publish(String(data=self.world.text()))
        pads = [p.position for p in site.pads if p.name in {f'H{u}' for u in self.uavs}]
        self.home = [sum(p[k] for p in pads) / len(pads) for k in (0, 1)]
        self.say(f'{len(self.uavs)} 架起飞，巡 {site.name}，{len(site.units)} 个舱')
        self.order('起飞集合', lambda: client.form('line', self.uavs, 4.0, (self.home[0] + 4.0, self.home[1], site.patrol['height']), 0.0))
        self.together([(self.one, u) for u in self.uavs])
        self.say('都看完了，返航')
        self.go_home()
        self.finish = client.now()
        self.wrap_up()

    # ---------- 分活 ----------
    def next_unit(self, uav):
        """拿下一个舱：离家远的先看，差不多远的挑近的；在警戒范围里的不拿"""
        with self.lock:
            here = self.at(uav)
            ready = [u for u in self.left if any(self.allowed(s) for s in self.site.stops(u))]
            if not ready:
                self.busy.discard(uav)
                return None
            center = {u: self.site.middle(u) for u in ready}
            best = min(ready, key=lambda u: math.dist(here[:2], center[u][:2]) - 1.5 * math.dist(self.home, center[u][:2]))
            self.left.remove(best)
            self.busy.add(uav)
            return best

    def allowed(self, stop):
        return self.danger is None or self.site.distance(self.danger['unit'], stop.position) > float(self.site.danger['away']) + 1.0

    def one(self, uav):
        """一架的流程：一个舱一个舱地看，没有了就自己回去"""
        while True:
            self.step_aside(uav)
            unit = self.next_unit(uav)
            if unit is None:
                break
            try:
                self.visit(uav, unit)
            except Exception as e:          # 这个舱出了问题，下一个接着看
                self.say(f'uav{uav} 看 {unit} 出错：{e!r}')
        self.client.command(uav, 6)         # UavCommand.HOME，不等别的

    def visit(self, uav, unit):
        stops = sorted(self.site.stops(unit), key=lambda s: math.dist(s.position, self.at(uav)))
        missed = 0
        for stop in stops:
            self.step_aside(uav)
            if not self.allowed(stop):
                missed += 1
                continue
            if not self.fly(uav, [waypoint(*stop.position, stop.yaw)], 120.0, speed=self.speed):
                if self.danger is not None and not self.clear.is_set():     # 别的那架报了险情，叫停的
                    self.step_aside(uav)
                    if not self.allowed(stop) or not self.fly(uav, [waypoint(*stop.position, stop.yaw)], 120.0, speed=self.speed):
                        missed += 1
                        continue
                else:
                    missed += 1
                    continue
            results = self.see(uav, unit, stop)
            self.keep(uav, unit, results)
            why = self.trouble(results)
            if why:
                self.alarm(uav, *why)
        if missed:
            with self.lock:
                self.skipped[unit] = missed

    def see(self, uav, unit, stop):
        """看一眼。只有一张图上像是有烟的，马上再看一次"""
        state = [self.toward] if self.toward is not None else []
        results = self.look(uav, unit, [unit], TASKS, pitch=stop.pitch, state=state)
        if any(r.task == 'smoke' and r.level == UNKNOWN and r.kind for r in results):
            results = [r for r in results if r.task != 'smoke'] + self.look(uav, unit, [unit], ['smoke'], pitch=stop.pitch, state=state)
        return results

    def keep(self, uav, unit, results):
        """记下来。温度要等全部看完再互相比，别的当场就有结论"""
        for r in results:
            if r.task == 'temperature':
                with self.lock:
                    old = self.heat.get(r.item)
                    if old is None or old.level == UNKNOWN or (r.level != UNKNOWN and r.value > old.value):     # 舱顶从两个角都看得到，听热的那次
                        self.heat[r.item] = r
            elif r.task == 'person':
                self.meet(uav, r)
            elif r.task == 'smoke':
                with self.lock:             # 有没有烟，一个舱写一条，听更严重的那一次
                    old = self.smoke.get(unit)
                    if old is None or RANK[r.level] > RANK[old.level]:
                        self.smoke[unit] = r
            else:
                self.conclude(r)

    def meet(self, uav, r):
        """看到了人：同一个人不重复记"""
        d = [float(v) for v in r.detail]
        for x, y in zip(d[::2], d[1::2]):
            with self.lock:
                if any(math.hypot(x - a, y - b) < 2.5 for a, b, _ in self.people):
                    continue
                self.people.append((x, y, uav))
            near = self.danger is not None and self.site.distance(self.danger['unit'], (x, y)) < float(self.site.danger['people'])
            self.say(f'uav{uav} 看到一个人，在 ({x:.0f}, {y:.0f})' + (f'，离 {self.danger["unit"]} 只有 {self.site.distance(self.danger["unit"], (x, y)):.0f} m，要马上撤离' if near else ''))

    # ---------- 险情 ----------
    def trouble(self, results):
        """这一眼看到的算不算险情。返回 (哪个舱, 为什么)，不算就是 None"""
        rise = self.storage_rules['alarm']['rise']
        for r in results:
            if r.task == 'smoke' and r.level == CRITICAL and r.kind == 'smoke':
                return r.item, '在冒烟'
        for r in results:
            if r.task == 'temperature' and r.level != UNKNOWN and r.kind == 'skin' and r.value - self.ambient >= rise:
                return self.site.parts[r.item].unit, f'外面有 {r.value:.0f} 度'
        return None

    def inside(self, uav):
        """这一架还在警戒范围里吗"""
        return self.site.distance(self.danger['unit'], self.at(uav)) < float(self.site.danger['away'])

    def alarm(self, uav, unit, why):
        """报警。别的那架已经报过同一件事的，跟着退就行"""
        with self.alarm_lock:
            if self.danger is not None:
                return self.step_aside(uav)
            self.clear.clear()
            self.danger = {'unit': unit, 'uav': uav, 'why': why, 'at': self.client.now(), 'clear': None, 'closest': math.inf, 'looks': []}
        away = float(self.site.danger['away'])
        self.say(f'险情！uav{uav} 看到 {self.titles[unit]}{why}。都退到 {away:.0f} m 以外')
        self.fence_off(uav, unit)
        threading.Thread(target=self.guard, daemon=True).start()
        for x, y, _ in list(self.people):
            if self.site.distance(unit, (x, y)) < float(self.site.danger['people']):
                self.say(f'({x:.0f}, {y:.0f}) 那里有人，离 {unit} 只有 {self.site.distance(unit, (x, y)):.0f} m，要马上撤离')
        self.watch(uav)

    def fence_off(self, uav, unit):
        """叫停别的，等都退出去，再换上带警戒范围的地图"""
        def stop_others():
            for u in self.uavs:
                if u != uav and u not in self.leaving and u in self.flights and not self.flights[u].done:
                    self.flights[u].cancel()

        def flying():
            stop_others()                   # 刚发出去、还没有被接受的那一段叫不停，过一会儿再叫
            return [u for u in self.uavs if self.client.mode(u) in FLYING and self.inside(u)]
        stop_others()
        self.retreat(uav)
        if not self.client.wait(lambda: not flying(), 60.0, 900.0):
            self.say('还没有退出去：' + '、'.join(f'uav{u}' for u in flying()))
        self.world = self.site.with_danger(unit, self.site.map())
        self.map_pub.publish(String(data=self.world.text()))
        self.client.sleep(1.0)
        self.danger['clear'] = self.client.now()
        self.say(f'{self.danger["clear"] - self.danger["at"]:.0f} s 以后，{unit} 周围 {float(self.site.danger["away"]):.0f} m 里没有无人机了，别的接着看外面的舱')
        self.clear.set()

    def retreat(self, uav):
        """在警戒范围里的，直着退出去；本来就在外面的不动"""
        if not self.inside(uav):
            return
        way = self.site.way_out(self.danger['unit'], self.at(uav), self.toward, float(self.site.danger['away']) + 2.5)
        self.leaving.add(uav)
        self.fly(uav, [waypoint(*way)], 60.0, speed=max(5.0, self.speed))
        self.leaving.discard(uav)

    def step_aside(self, uav):
        """有险情还没有处理完时：在里面的先退，然后等着"""
        if self.danger is None or self.clear.is_set():
            return
        self.retreat(uav)
        self.clear.wait(300.0)

    def guard(self):
        """退出去以后，记下离出事的舱最近的一次有多近"""
        self.clear.wait(300.0)
        while self.finish is None:
            for u in self.uavs:
                if u in self.client.states:
                    self.danger['closest'] = min(self.danger['closest'], self.site.distance(self.danger['unit'], self.at(u)))
            self.client.sleep(0.2, 5.0)

    def watch(self, uav):
        """在上风侧远处盯着，至少 watch_time 秒，别的都看完了才走"""
        unit, moved = self.danger['unit'], False
        while True:
            stop = self.site.watch_point(unit, self.toward, self.world)
            if stop is None or not self.fly(uav, [waypoint(*stop.position, stop.yaw)], 120.0, speed=self.speed):
                self.say(f'uav{uav} 到不了盯着看的地方，{unit} 要请人看着')
                return
            self.say(f'uav{uav} 在上风侧 {self.site.distance(unit, stop.position):.0f} m 外盯着 {unit}' if self.toward is not None else f'uav{uav} 在 {self.site.distance(unit, stop.position):.0f} m 外盯着 {unit}')
            began, others = self.client.now(), {}
            while True:
                results = self.look(uav, unit, [unit], ['smoke', 'temperature', 'person'], pitch=stop.pitch, state=[self.toward] if self.toward is not None else [])
                smoke = next((r for r in results if r.task == 'smoke'), None)
                hot = [r.value for r in results if r.task == 'temperature' and r.level != UNKNOWN and r.kind == 'skin']
                self.danger['looks'].append((self.client.now(), max(hot, default=NAN), smoke is not None and smoke.level == CRITICAL, smoke))
                for r in results:
                    if r.task == 'person':
                        self.meet(uav, r)
                if smoke is not None and smoke.level == CRITICAL and smoke.kind == 'smoke' and smoke.item != unit:
                    others[smoke.item] = others.get(smoke.item, 0) + 1
                with self.lock:
                    working = bool(self.busy - {uav}) or (len(self.uavs) > 1 and any(any(self.allowed(s) for s in self.site.stops(u)) for u in self.left))
                if (self.client.now() - began > self.watch_time and not working) or self.client.now() - began > 900.0:
                    return
                wrong = next((k for k, n in others.items() if n >= 3 and n > 0.6 * len(self.danger['looks'])), None)
                if wrong and not moved:
                    break
                self.client.sleep(2.0)
            # 近处看的时候认错了舱：烟飘到了别的舱上面
            self.say(f'从远处看，冒烟的是 {wrong}，不是 {unit}，警戒范围改过来')
            unit, moved = wrong, True
            with self.alarm_lock:
                self.clear.clear()
                self.danger.update(unit=wrong, looks=[])
            self.fence_off(uav, wrong)

    # ---------- 收尾 ----------
    def wrap_up(self):
        """全部看完，温度互相比，写险情、人、没有去看的"""
        values = {k: r.value for k, r in self.heat.items() if r.level != UNKNOWN}
        for k, r in self.heat.items():
            if r.level != UNKNOWN and k in self.site.parts:
                others = [values[o] for o in self.site.like(k) if o in values]
                r.level, r.text = storage.judge_part(self.site.parts[k].kind, r.value, others, self.ambient, self.storage_rules)
            self.conclude(r)
        reach, d = float(self.site.danger['people']), self.danger
        for r in self.smoke.values():
            if d is not None and r.kind == 'drift':         # 当时看不出来是哪个舱的，现在知道了
                r.level, r.kind, r.text = NORMAL, '', f'自己没有冒烟，看到的烟是 {d["unit"]} 的'
            if d is None or not (r.level == CRITICAL and r.kind == 'smoke') and r.item != d['unit']:        # 冒烟的那个舱在下面单独写
                self.conclude(r)
        for x, y, uav in self.people:
            near = d is not None and self.site.distance(d['unit'], (x, y)) < reach
            unit = min(self.site.units, key=lambda u: self.site.distance(u, (x, y)))
            r = InspectionResult(uav=uav, area=unit, item='', task='person', level=CRITICAL if near else NOTICE, value=1.0, around=NAN, unit='人', confidence=1.0, detail=[x, y],
                                 text=f'({x:.0f}, {y:.0f}) 有一个人' + (f'，离 {d["unit"]} {self.site.distance(d["unit"], (x, y)):.0f} m，要马上撤离' if near else ''))
            r.header.stamp = self.node.get_clock().now().to_msg()
            r.position.x, r.position.y, r.position.z = float(x), float(y), 0.0
            self.conclude(r)
        with self.lock:
            for u in self.left:
                self.skipped[u] = len(self.site.stops(u))
        for u, n in self.skipped.items():
            why = f'离 {d["unit"]} 太近，没有过去看' if d is not None else '没有飞到'
            self.conclude(self.unknown(0, u, u, 'cabin', why if n >= len(self.site.stops(u)) else why + f'（少看了 {n} 个角）'))
        if d is None:
            loose = [r.item for r in self.smoke.values() if r.kind == 'drift' and r.level == CRITICAL]
            self.summary.append(f'**看到有烟，看不出来是哪个舱冒的**：看 {"、".join(loose)} 的时候看到的，马上派人核对。' if loose else '没有发现冒烟，也没有哪个舱外面特别热。')
            return
        self.conclude(self.verdict())
        near = [(x, y) for x, y, _ in self.people if self.site.distance(d['unit'], (x, y)) < reach]
        self.summary.append(f'**险情**：{self.titles[d["unit"]]}{d["why"]}。起飞后 {d["at"] - self.start:.0f} s 发现，' + (f'{d["clear"] - d["at"]:.0f} s 以后周围 {float(self.site.danger["away"]):.0f} m 里没有无人机了。' if d['clear'] else ''))
        self.summary.append(self.outcome())
        self.summary.append(f'**{reach:.0f} m 以内有 {len(near)} 个人**，要马上撤离：' + '、'.join(f'({x:.0f}, {y:.0f})' for x, y in near) + '。' if near else f'{reach:.0f} m 以内没有看到人（只看了无人机去过的地方）。')
        self.summary.append('不要自己去开舱门：没有明火也可能爆炸。按站里的应急预案处置。')
        if self.skipped:
            self.summary.append('离得太近、没有看全的舱：' + '、'.join(self.skipped) + '。')

    def outcome(self):
        """盯着看的结果，一句话"""
        d = self.danger
        near = [r.value for k, r in self.heat.items() if self.site.parts[k].unit == d['unit'] and r.level != UNKNOWN and r.kind == 'skin'] if self.heat else []
        first = f'近处看到外面最热 {max(near):.0f} 度。' if near else ''
        if not d['looks']:
            return first + '没有盯着看成，要请人马上去看着。'
        times, hot, smoke = [k[0] for k in d['looks']], [k[1] for k in d['looks']], sum(k[2] for k in d['looks'])
        rate, seen = storage.trend(times, hot), [v for v in hot if v == v]
        words = first + f'在远处盯了 {times[-1] - times[0]:.0f} s，看了 {len(times)} 次，' + (f'{smoke} 次有烟' if smoke else '没有再看到烟')
        if seen:
            words += f'，从那边看最热 {max(seen):.0f} 度'
        if rate == rate:
            words += f'，每分钟升 {rate:.1f} 度，还在升' if rate >= self.storage_rules['trend']['rising'] else '，没有再升'
        return words + '。' + ('近处看到了、远处没有看到，警戒范围没有撤，要请人核对。' if not smoke and d['why'] == '在冒烟' else '')

    def verdict(self):
        """出事的那个舱的结论。detail：起飞后几秒发现、几秒后都退出去了、以后最近到过多近、盯着看了几次、几次有烟、最热几度、每分钟升几度"""
        d = self.danger
        last = next((k[3] for k in reversed(d['looks']) if k[2] and k[3] is not None), None)
        hot = [k[1] for k in d['looks'] if k[1] == k[1]] + [r.value for k, r in self.heat.items() if self.site.parts[k].unit == d['unit'] and r.level != UNKNOWN and r.kind == 'skin']
        rate = storage.trend([k[0] for k in d['looks']], [k[1] for k in d['looks']])
        r = InspectionResult(uav=d['uav'], area=d['unit'], item=d['unit'], task='smoke', level=CRITICAL, value=max(hot, default=NAN), around=NAN, unit='度', kind='smoke', confidence=float(last.confidence) if last else 1.0,
                             text=f'{d["why"]}。{self.outcome()}', image=last.image if last else '', close=False,
                             detail=[float(v) for v in (d['at'] - self.start, (d['clear'] or d['at']) - d['at'], d['closest'], len(d['looks']), sum(k[2] for k in d['looks']), max(hot, default=NAN), rate)])
        r.header.stamp = self.node.get_clock().now().to_msg()
        r.position.x, r.position.y, r.position.z = [float(v) for v in self.site.middle(d['unit'])]
        return r
