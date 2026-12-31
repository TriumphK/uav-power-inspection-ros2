import math
import threading
from collections import namedtuple

from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from uav_fleet.fleet_client import waypoint
from uav_inspection.mission import FLYING, NAN, RANK, Mission
from uav_interfaces.msg import InspectionResult, UavState
from uav_interfaces.srv import UavCommand
from uav_perception import storage
from uav_perception.thermal import CRITICAL, NORMAL, NOTICE, UNKNOWN

TASKS = ['temperature', 'door', 'smoke', 'person']
FAR = ['smoke', 'temperature', 'person']        # 从远处看的时候：舱门太小，不看
Look = namedtuple('Look', 'time hot smoke result place')      # 盯着看的一眼：什么时候、最热几度、有没有烟、看烟的结果、在第几个地方


class StorageMission(Mission):
    """
        储能站巡检：每个舱斜对着两个角各看一眼，舱体温度、液冷机组、舱门、有没有烟、有没有人一起看
        ---谁空了谁去拿下一个舱。先看远的，越看离家越近；去远处的路上先停下来往前看有没有烟，不要到了跟前才发现
        ---发现冒烟、舱体很热，就是险情：马上报警，别的先停下，在警戒范围里的都退出去；
           然后把警戒范围加到各架的障碍物地图里，后面的路自己绕开，警戒范围外面的舱接着看完
        ---发现险情的那一架退到上风侧远处盯着：还有没有烟、温度还升不升、附近有没有人。
           烟往下风侧飘，单从一个地方看，前后两个舱分不大清：差得不多的几个舱先都围起来，换两个地方看，弄准了再缩小
    """

    def __init__(self, node, site, uavs, ambient, toward=None, speed=0.0, watch=40.0):
        super().__init__(node, site, uavs)
        self.ambient = ambient                  # 环境温度，用站里的气象仪
        self.toward = toward                    # 风往哪边吹 rad，用站里的气象仪；不知道就是 None
        self.speed = speed or site.patrol['speed']
        self.watch_time = watch                 # 出了险情至少盯多久 s
        self.titles = site.titles()
        self.cabins = list(site.roofs())        # 看烟的结果里，像从哪个舱冒出来的，按这个先后写
        self.storage_rules = self.load_rules('storage')
        self.map_pub = node.create_publisher(String, '/site/map', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.world = site.map()
        self.left = list(site.units)            # 还没有人去看的舱
        self.done = {u: set() for u in site.units}      # 每个舱已经看过了第几个角
        self.visiting = {}                      # 哪一架正在看哪个舱
        self.twice = set()                      # 有一个角没有看成、已经放回去过一次的舱
        self.out = set(self.uavs)               # 还在外面看舱、没有回去的几架
        self.halted = set()                     # 正飞着被叫停了的：不是飞不到，过一会儿接着飞
        self.pushed = set()                     # 被叫着往外退过的：那时候正在看的没有看成，不怪相机
        self.heat = {}                          # 哪一块地方 -> 看到的最热的那一次
        self.smoke = {}                         # 舱 -> 有没有烟
        self.people = []                        # 看到的人 [[x, y, 哪一架, 隔多远看的]]
        # 险情：unit 是最像的那个舱，units 是围起来的几个，sure 是弄准了没有，closest 是以后离每个舱最近到过多近
        self.danger = None                      # {'unit', 'units', 'sure', 'uav', 'why', 'like', 'at', 'clear', 'closest', 'looks'}
        self.clear = threading.Event()          # 没有险情，或者人都退出去、地图也换好了
        self.clear.set()
        self.alarm_lock = threading.Lock()
        self.leaving = set()                    # 正在往警戒范围外面退的
        self.chasing = None                     # 哪一架正飞过去看清楚是哪个舱在冒烟
        self.chased = set()                     # 已经这样去看过的舱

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

    def vague(self, results):
        """连舱都没有看清。有没有烟就不知道，不能当成没有"""
        return any(r.task == 'smoke' and r.level == UNKNOWN and not r.kind for r in results)

    # ---------- 分活 ----------
    def next_unit(self, uav):
        """拿下一个舱：离家远的先看，差不多远的挑近的；在警戒范围里的不拿"""
        with self.lock:
            here = self.at(uav)
            ready = [u for u in self.left if self.open(u)]
            if not ready:
                return None
            center = {u: self.site.middle(u) for u in ready}
            best = min(ready, key=lambda u: math.dist(here[:2], center[u][:2]) - 1.5 * math.dist(self.home, center[u][:2]))
            self.left.remove(best)
            self.visiting[uav] = best
            return best

    def off(self, p):
        """离出事的舱多远，有好几个就是离最近的那个"""
        return min(self.site.distance(u, p) for u in self.danger['units'])

    def allowed(self, stop):
        return self.danger is None or self.off(stop.position) > float(self.site.danger['away']) + 1.0

    def open(self, unit):
        """这个舱还有没看过、又能去的角吗"""
        return any(k not in self.done[unit] and self.allowed(s) for k, s in enumerate(self.site.stops(unit)))

    def one(self, uav):
        """一架的流程：一个舱一个舱地看，没有了就自己回去"""
        while True:
            self.step_aside(uav)
            if uav in self.pushed:
                self.pushed.discard(uav)
                self.blind[uav] = 0
            if self.blind[uav]:             # 看不见还往前飞，冒烟了也不知道；一直拿着舱，别的也看不了
                self.say(f'uav{uav} 看不清，先回去，没有看的留给别的')
                break
            unit = self.next_unit(uav)
            if unit is None:
                if self.danger is not None and not self.danger['sure'] and self.left:
                    self.client.sleep(1.0)      # 还没有弄准是哪个舱，弄准了警戒范围会缩小，等一等说不定还有能看的
                    continue
                break
            try:
                self.visit(uav, unit)
            except Exception as e:          # 这个舱出了问题，下一个接着看
                self.visiting.pop(uav, None)
                self.say(f'uav{uav} 看 {unit} 出错：{e!r}')
        self.out.discard(uav)
        self.step_aside(uav)                # 有险情正在处理：等地图换好再回去，不然会从警戒范围里穿过去
        self.client.command(uav, UavCommand.Request.HOME)       # 不等别的

    def get_to(self, uav, stop):
        """飞到要看的地方。中途因为险情被叫停的，等都退好了再去；在警戒范围里的就不去了"""
        for _ in range(4):
            self.step_aside(uav)
            if not self.allowed(stop):
                return False
            self.halted.discard(uav)
            if self.fly(uav, [waypoint(*stop.position, stop.yaw)], 120.0, speed=self.speed):
                return True
            if uav not in self.halted:
                return False
        return False

    def look_ahead(self, uav, unit):
        """去远处的舱，路上先看看前面有没有烟、有没有哪里特别热、有没有人。这里只管报警，温度、门、有没有烟的结论等走近了再下"""
        for stop in self.site.scout(self.at(uav), unit, self.world):
            if self.danger is not None or not self.fly(uav, [waypoint(*stop.position, stop.yaw)], 120.0, speed=self.speed):
                return
            results = self.see(uav, unit, stop, FAR)
            self.keep(uav, unit, [r for r in results if r.task == 'person'])
            if self.act(uav, results, stop) or self.blind[uav]:     # 前面有没有烟不知道，不能再往前
                return

    def act(self, uav, results, stop):
        """站在 stop 看到的要是险情，马上处理。看到有烟、看不准是哪个舱的，先飞到最像的那个舱的上风侧再看一眼。返回有没有报警"""
        why = self.trouble(results)
        if why:
            self.alarm(uav, *why, stop)
            return True
        r = next((r for r in results if r.task == 'smoke' and r.level == CRITICAL and r.kind == 'drift'), None)
        if r is None:
            return False
        unit = self.cabins[max(range(len(self.cabins)), key=lambda k: r.detail[k])] if r.detail else r.item
        with self.lock:
            if self.danger is not None or self.chasing is not None or unit in self.chased:
                return False
            self.chasing = uav
            self.chased.add(unit)
        try:
            stop = self.site.watch_point([unit], self.toward, self.world)
            self.say(f'uav{uav} 看到有烟，看不准是哪个舱的，像是 {unit}，飞近一点再看')
            if stop is None or not self.fly(uav, [waypoint(*stop.position, stop.yaw)], 120.0, speed=self.speed):
                return False
            again = self.see(uav, unit, stop, FAR)
            self.keep(uav, unit, [r for r in again if r.task == 'person' or r.task == 'smoke' and r.level == CRITICAL])
            why = self.trouble(again)
            if self.blind[uav]:             # 没有看清，不等于没有烟
                return False
            if why is None and any(s.task == 'smoke' and s.level == CRITICAL for s in again):
                self.say(f'uav{uav} 换个地方看，还是有烟，还是看不准是哪个舱的')
                return False
            if why is None:                 # 只有一个地方看着像，多半是把别的东西当成了烟：不报险情，但是要写出来
                self.say(f'uav{uav} 换个地方看，没有烟')
                r.level, r.text = UNKNOWN, '看着像是有烟，换个地方看又没有，请人核对'
                return False
        finally:
            self.chasing = None
        self.alarm(uav, *why, stop)
        return True

    def visit(self, uav, unit):
        self.look_ahead(uav, unit)
        stops, before = list(enumerate(self.site.stops(unit))), len(self.done[unit])
        for k, stop in sorted(stops, key=lambda s: math.dist(s[1].position, self.at(uav))):
            if self.blind[uav]:             # 看不清就不靠近
                break
            if k in self.done[unit] or not self.get_to(uav, stop):
                continue
            results = self.see(uav, unit, stop)
            if self.blind[uav] and all(r.level == UNKNOWN for r in results):
                continue
            self.done[unit].add(k)
            self.keep(uav, unit, results)
            self.act(uav, results, stop)
        with self.lock:
            self.visiting.pop(uav, None)
            if self.blind[uav] and len(self.done[unit]) == before:      # 一眼都没有看成，放回去让别的来看
                self.left.append(unit)
            elif self.open(unit) and unit not in self.twice:            # 有一个角没有飞到，或者警戒范围刚刚缩小：再去一次
                self.twice.add(unit)
                self.left.append(unit)

    def reopen(self):
        """警戒范围改了，原来去不了、现在又能去的舱放回去，接着看"""
        with self.lock:
            self.left += [u for u in self.site.units if u not in self.left and u not in self.visiting.values() and self.open(u)]

    def missed(self):
        """没有看全的舱：舱 -> 少看了几个角"""
        n = {u: len(self.site.stops(u)) - len(self.done[u]) for u in self.site.units}
        return {u: k for u, k in n.items() if k}

    def see(self, uav, unit, stop, tasks=TASKS):
        """看一眼，没有看成就再看一次。只有一张图上像是有烟的，马上再看一次；哪扇门没有看清，多半是在画面边上没有拍全，对着它再看一次"""
        state = [self.toward] if self.toward is not None else []
        for _ in range(2):
            results = self.look(uav, unit, [unit], tasks, pitch=stop.pitch, state=state)
            if not self.blind[uav]:
                break
        if self.trouble(results):           # 马上报警，别的先不管
            return results
        if any(r.task == 'smoke' and r.level == UNKNOWN and r.kind for r in results):
            results = [r for r in results if r.task != 'smoke'] + self.look(uav, unit, [unit], ['smoke'], pitch=stop.pitch, state=state)
        for r in [r for r in results if r.task == 'door' and r.level == UNKNOWN and r.detail]:
            self.look_at_doors(uav, unit, stop, r)
        return results

    def look_at_doors(self, uav, unit, stop, r):
        """站在原来的地方，转过去对着没有看清的那几扇门再看一次，和刚才看到的合起来"""
        rules, doors = self.storage_rules['door'], [d for d in self.site.units[unit].doors if d.startswith(r.item + '-')]
        vague = storage.judge_doors(r.detail, rules)[2]
        aim = [sum(self.site.doors[doors[k - 1]].center[a] for k in vague) / len(vague) for a in range(3)]
        yaw, pitch = self.site.aim(stop.position, aim)
        if not self.fly(uav, [waypoint(*stop.position, yaw)], 60.0, speed=self.speed):
            return
        s = next((s for s in self.look(uav, unit, [unit], ['door'], pitch=pitch) if s.item == r.item and len(s.detail) == len(r.detail)), None)
        if s is not None:
            r.detail = [b if k in vague and b >= 0.0 else a for k, (a, b) in enumerate(zip(r.detail, s.detail), 1)]
            r.level, r.text, _ = storage.judge_doors(r.detail, rules)
            r.value = float(sum(c > rules['open'] for c in r.detail))
            if s.image:
                r.image = s.image
            r.thumbnail = s.thumbnail or r.thumbnail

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
        d, here = [float(v) for v in r.detail], self.at(uav)
        with self.lock:
            known = list(self.people)
        for x, y in zip(d[::2], d[1::2]):
            far = math.dist(here[:2], (x, y))
            same = min(known, key=lambda p: math.hypot(x - p[0], y - p[1]), default=None)
            if same is not None and math.hypot(x - same[0], y - same[1]) < 2.0 + 0.07 * max(far, same[3]):      # 隔得越远，位置算得越不准
                known.remove(same)          # 一张图上的两个人，不会都是以前看到的那一个
                if far < same[3] - 1.0:
                    with self.lock:
                        same[:] = [x, y, uav, far]          # 离得近的看得准
                continue
            with self.lock:
                self.people.append([x, y, uav, far])
            near = self.danger is not None and self.off((x, y)) < float(self.site.danger['people'])
            self.say(f'uav{uav} 看到一个人，在 ({x:.0f}, {y:.0f})' + (f'，离 {self.named()} 只有 {self.off((x, y)):.0f} m，要马上撤离' if near else ''))

    # ---------- 险情 ----------
    def trouble(self, results):
        """这一眼看到的算不算险情。返回 (哪个舱, 为什么, 烟像从各个舱冒出来的程度)，不算就是 None"""
        rise = self.storage_rules['alarm']['rise']
        for r in results:
            if r.task == 'smoke' and r.level == CRITICAL and r.kind == 'smoke':
                return r.item, '在冒烟', dict(zip(self.cabins, r.detail))
        for r in results:
            if r.task == 'temperature' and r.level != UNKNOWN and r.kind == 'skin' and r.value - self.ambient >= rise:
                return self.site.parts[r.item].unit, f'外面有 {r.value:.0f} 度', {}
        return None

    def suspects(self, unit, like, stop):
        """先把哪几个舱围起来：最像的那个；它上风侧紧挨着、又不在画面里的（烟是从那里飘过来的也说不定）；像的程度差得不多、分不清的"""
        rules = self.site.danger['suspect']
        hidden = self.site.unseen_source(unit, stop.position, stop.yaw, self.toward) if like else []
        others = sorted((k for k in like if k != unit and like[k] >= float(rules['share']) * like.get(unit, 0.0)), key=lambda k: -like[k])
        return list(dict.fromkeys([unit] + hidden + others))[:int(rules['most'])]

    def named(self):
        return '、'.join(self.danger['units'])

    def inside(self, uav):
        """这一架还在警戒范围里吗"""
        return self.off(self.at(uav)) < float(self.site.danger['away'])

    def alarm(self, uav, unit, why, like, stop):
        """报警，stop 是在哪里看到的。别的那架已经报过同一件事的，跟着退就行"""
        units = self.suspects(unit, like, stop)
        with self.alarm_lock:
            if self.danger is not None:
                return self.step_aside(uav)
            self.clear.clear()
            self.danger = {'unit': unit, 'units': units, 'sure': why != '在冒烟', 'uav': uav, 'why': why, 'like': like, 'at': self.client.now(), 'clear': None, 'closest': {}, 'looks': []}
        self.say(f'险情！uav{uav} 看到 {self.titles[unit]}{why}' + (f'，也可能是 {"、".join(units[1:])}' if units[1:] else '') + f'。都退到 {float(self.site.danger["away"]):.0f} m 以外')
        self.fence_off(uav)
        threading.Thread(target=self.guard, daemon=True).start()
        for x, y, *_ in list(self.people):
            if self.off((x, y)) < float(self.site.danger['people']):
                self.say(f'({x:.0f}, {y:.0f}) 那里有人，离 {self.named()} 只有 {self.off((x, y)):.0f} m，要马上撤离')
        try:
            self.watch(uav)
        finally:
            self.danger['sure'] = True      # 不再看了，等着的几架不用再等

    def draw_map(self):
        """换上带警戒范围的障碍物地图，后面的路自己绕开"""
        self.world = self.site.with_danger(self.danger['units'], self.site.map())
        self.map_pub.publish(String(data=self.world.text()))
        self.client.sleep(1.0)

    def fence_off(self, uav):
        """叫停别的，等都退出去，再换上带警戒范围的地图"""
        back = set()                        # 已经在返航的：路是按原来的地图定的，会从警戒范围里穿过去，也叫停，换了地图再回去

        def stop_others():
            for u in self.uavs:
                flight = self.flights.get(u)    # 先拿到这一段，再看它是不是在往外退。反过来的话，中间它正好开始退，就把退的那一段叫停了
                if u == uav or u in self.leaving:
                    continue
                if flight is not None and not flight.done:
                    self.halted.add(u)
                    flight.cancel()
                if u not in back and self.client.mode(u) == UavState.RETURN and self.client.command(u, UavCommand.Request.HOLD)[0]:
                    back.add(u)

        def flying():
            stop_others()                   # 刚发出去、还没有被接受的那一段叫不停，过一会儿再叫
            left = [u for u in self.uavs if self.client.mode(u) not in (UavState.LANDED, UavState.OFFLINE) and self.inside(u)]
            for u in left:                  # 没有在往外退的，再催它退：退的那一段没有飞成，或者停在线上又被风吹进来了
                if self.client.mode(u) in FLYING and u not in self.leaving and (u not in self.flights or self.flights[u].done):
                    threading.Thread(target=self.retreat, args=(u,), daemon=True).start()
            return left
        stop_others()
        self.retreat(uav)
        if not self.client.wait(lambda: not flying(), 60.0, 900.0):
            self.say('还没有退出去：' + '、'.join(f'uav{u}' for u in flying()))
        self.draw_map()
        self.danger.update(clear=self.client.now(), closest={})
        self.say(f'{self.danger["clear"] - self.danger["at"]:.0f} s 以后，{self.named()} 周围 {float(self.site.danger["away"]):.0f} m 里没有无人机了，别的接着看外面的舱')
        for u in self.uavs:
            if u in back or self.client.mode(u) == UavState.RETURN:
                self.client.command(u, UavCommand.Request.HOME)
        self.clear.set()

    def retreat(self, uav):
        """在警戒范围里的、刚好在线上的，直着退出去；本来就在外面的不动"""
        away = float(self.site.danger['away'])
        with self.lock:
            if uav in self.leaving or self.off(self.at(uav)) > away + 1.0:
                return
            self.leaving.add(uav)
        self.pushed.add(uav)
        try:
            out = waypoint(*self.site.way_out(self.danger['units'], self.at(uav), self.toward, away + 2.5, self.world))
            if not self.fly(uav, [out], 60.0, quiet=True, speed=max(5.0, self.speed)) and self.inside(uav):     # 已经出了线、最后一点没有飞完就去干别的，不用说
                self.say(f'uav{uav} 退到一半停下了')
        finally:
            self.leaving.discard(uav)

    def step_aside(self, uav):
        """有险情还没有处理完时：在里面的先退，然后等着"""
        if self.danger is None or self.clear.is_set():
            return
        self.retreat(uav)
        self.clear.wait(300.0)

    def guard(self):
        """都退出去以后，记下离每个舱最近到过多近"""
        while self.finish is None:
            near = self.danger['closest']
            if self.clear.is_set():
                for u in [u for u in self.uavs if u in self.client.states]:
                    for k in self.site.units:
                        near[k] = min(near.get(k, math.inf), self.site.distance(k, self.at(u)))
            self.client.sleep(0.2, 5.0)

    def stand(self, uav):
        """飞到能盯着看的地方，一个去不了就换一个"""
        skip = []
        for _ in range(3):
            stop = self.site.watch_point(self.danger['units'], self.toward, self.world, skip=skip)
            if stop is None:
                return None
            if self.fly(uav, [waypoint(*stop.position, stop.yaw)], 30.0 + 4.0 * math.dist(stop.position, self.at(uav)) / self.speed, speed=self.speed):
                return stop
            skip.append(stop.position)
        return None

    def watch(self, uav):
        """
            在上风侧远处盯着，至少 watch_time 秒，别的都看完了才走
            ---先后在两个地方看，弄准是哪个舱：围了好几个的，缩小到那一个；围错了的，警戒范围改过去，重新找地方盯着
        """
        go = lambda stop: self.fly(uav, [waypoint(*stop.position, stop.yaw)], 120.0, speed=self.speed)
        self.pushed.discard(uav)            # 盯着看的时候看不清，就是真的看不清
        while True:
            stop = self.stand(uav)
            if stop is None:
                self.say(f'uav{uav} 到不了盯着看的地方，{self.named()} 要请人看着')
                return
            self.say(f'uav{uav} 在{"上风侧 " if self.toward is not None else " "}{self.off(stop.position):.0f} m 外盯着 {self.named()}')
            again = self.site.watch_point(self.danger['units'], self.toward, self.world, stop.position)
            began, places, moved = self.client.now(), [[]], False       # places：在每个地方看的几次，烟像从各个舱冒出来的程度
            while not moved:
                self.stare(uav, stop, places[-1], len(places))
                if self.blind[uav] > 2:
                    self.say(f'uav{uav} 看不清，{self.named()} 要请人马上去看着')
                    return
                if len(places[-1]) >= 3 and again is not None:      # 换个地方看，去不了就回来
                    if go(again):
                        stop = again
                        places.append([])
                    elif not go(stop):
                        return
                    again = None
                    continue
                if len(places[-1]) >= 3 and not self.danger['sure']:
                    moved = self.decide(uav, places)
                    continue
                spent = self.client.now() - began
                if spent > self.watch_time and not self.out - {uav} or spent > 900.0:
                    return
                self.client.sleep(2.0)

    def stare(self, uav, stop, likes, place):
        """盯着看一眼，记下来"""
        unit = self.danger['unit']
        known = self.danger['why'] == '在冒烟' or any(k.smoke for k in self.danger['looks'])        # 已经看到过烟了，还在不在就放松一点看
        results = self.look(uav, unit, [unit], FAR, pitch=stop.pitch, state=[self.toward if self.toward is not None else NAN, float(known)])
        if self.blind[uav]:                 # 没有看成的不算，不然会写成“没有再看到烟”
            return
        smoke = next((r for r in results if r.task == 'smoke'), None)
        seen = smoke is not None and smoke.level == CRITICAL
        hot = [r.value for r in results if r.task == 'temperature' and r.level != UNKNOWN and r.kind == 'skin']
        self.danger['looks'].append(Look(self.client.now(), max(hot, default=NAN), seen, smoke, place))
        likes.append(dict(zip(self.cabins, smoke.detail)) if seen else {})
        self.keep(uav, unit, [r for r in results if r.task == 'person'])

    def which(self, places):
        """
            盯着看的两个地方合起来，烟最像是从哪个舱冒出来的：(舱, 合起来像的程度)。只有一个地方看到过烟的，加上报警时那一眼
            ---报警时那一眼只有一张图，烟常常没有拍全，两个地方都看到了就不用它
            ---哪个舱外面特别热是看得准的，热的就是它，不用改
        """
        unit, rise = self.danger['unit'], self.storage_rules['alarm']['rise']
        if self.danger['why'] != '在冒烟' or any(k.hot - self.ambient >= rise for k in self.danger['looks']):
            return unit, {}
        views = []
        for likes in places:
            seen = [v for v in likes if v]                          # 这个地方看不到烟的几次不算
            if seen:
                views.append({k: sum(v[k] for v in seen) / len(seen) for k in self.cabins})
        if len(views) < 2 and self.danger['like']:
            views.append(self.danger['like'])
        total = {k: sum(v.get(k, 0.0) for v in views) / max(1, len(views)) for k in self.cabins}
        best = max(total, key=total.get)
        return (best if total[best] > 0.3 and total[best] > 1.02 * total[unit] else unit), total

    def decide(self, uav, places):
        """弄准是哪个舱，警戒范围跟着改。返回是不是改到了原来没有围起来的地方：那样就要重新退、重新找地方盯着"""
        d, old = self.danger, list(self.danger['units'])
        unit, total = self.which(places)
        rules = self.site.danger['suspect']
        still = float(rules['still' if sum(any(v) for v in places) > 1 else 'share'])       # 只从一个地方看到过的，和刚看到的时候一样算
        rest = [k for k in old if k != unit and total and total[k] >= still * total[unit]]      # 还是分不清的，接着围着
        moved, changed = unit not in old, unit != d['unit']
        if changed:                         # 前面量的是另一个舱外面的温度，不能算在它头上
            d['looks'] = [k._replace(hot=NAN) for k in d['looks']]
        if moved:
            self.say(f'换了地方看，冒烟的是 {unit}，不是 {"、".join(old)}，警戒范围改过来')
            with self.alarm_lock:
                self.clear.clear()
                d.update(unit=unit, units=[unit] + rest, sure=True, looks=[])
            self.fence_off(uav)
        else:
            d.update(unit=unit, units=[unit] + rest)
            out = [k for k in old if k not in d['units']]
            if out:
                self.say(f'换了地方看，冒烟的是 {unit}' + (f'，也可能是 {"、".join(rest)}' if rest else '') + f'，不是 {"、".join(out)}，警戒范围缩小')
                self.draw_map()
                self.reopen()
            elif rest:
                self.say(f'换了地方看，还是分不清是 {self.named()} 里的哪一个，都接着围着')
        d['sure'] = True
        return moved

    # ---------- 收尾 ----------
    def wrap_up(self):
        """全部看完，温度互相比，写险情、人、没有去看的"""
        missed = self.missed()
        values = {k: r.value for k, r in self.heat.items() if r.level != UNKNOWN}
        for k, r in self.heat.items():
            if r.level != UNKNOWN and k in self.site.parts:
                others = [values[o] for o in self.site.like(k) if o in values]
                r.level, r.text = storage.judge_part(self.site.parts[k].kind, r.value, others, self.ambient, self.storage_rules)
                unit = self.site.units[self.site.parts[k].unit]
                if r.level == NORMAL and unit.kind == 'skid' and unit.id in missed:     # 一体舱两面的合成一条，只看了一面就不能说没事
                    r.level, r.text = UNKNOWN, f'只看到一面，那一面最热 {r.value:.1f} 度'
            self.conclude(r)
        reach, d = float(self.site.danger['people']), self.danger
        for r in self.smoke.values():
            if d is not None and r.kind == 'drift':         # 当时看不出来是哪个舱的，现在知道了
                r.level, r.kind, r.text = NORMAL, '', f'自己没有冒烟，看到的烟是 {d["unit"]} 的'
            if d is None or not (r.level == CRITICAL and r.kind == 'smoke') and r.item not in d['units']:       # 冒烟的那个舱在下面单独写
                self.conclude(r)
        for x, y, uav, _ in self.people:
            near = d is not None and self.off((x, y)) < reach
            unit = min(self.site.units, key=lambda u: self.site.distance(u, (x, y)))
            r = InspectionResult(uav=uav, area=unit, item='', task='person', level=CRITICAL if near else NOTICE, value=1.0, around=NAN, unit='人', confidence=1.0, detail=[x, y],
                                 text=f'({x:.0f}, {y:.0f}) 有一个人' + (f'，离 {self.named()} {self.off((x, y)):.0f} m，要马上撤离' if near else ''))
            r.header.stamp = self.node.get_clock().now().to_msg()
            r.position.x, r.position.y, r.position.z = float(x), float(y), 0.0
            self.conclude(r)
        for u, n in missed.items():
            why = '没有看成' if self.open(u) else f'离 {self.named()} 太近，没有过去看'
            self.conclude(self.unknown(0, u, u, 'cabin', why if not self.done[u] else why + f'（少看了 {n} 个角）'))
        if d is None:
            loose = [r.item for r in self.smoke.values() if r.kind == 'drift' and r.level == CRITICAL]
            blind = [u for u in self.site.units if u in missed or u not in self.smoke or self.smoke[u].level == UNKNOWN]
            if loose:
                self.summary.append(f'**看到有烟，看不出来是哪个舱冒的**：看 {"、".join(loose)} 的时候看到的，马上派人核对。')
            elif len(blind) < len(self.site.units):
                self.summary.append(('看过的舱里，' if blind else '') + '没有发现冒烟，也没有哪个舱外面特别热。')
            if blind:
                self.summary.append(f'**{len(blind)} 个舱没有看成或者没有看全，不能算没事**：{"、".join(blind)}。')
            return
        self.conclude(self.verdict())
        for u in d['units'][1:]:
            self.conclude(self.unknown(d['uav'], u, u, 'smoke', f'分不清是它还是 {d["unit"]} 在冒烟，也当成出事的'))
        near = [(x, y) for x, y, *_ in self.people if self.off((x, y)) < reach]
        self.summary.append(f'**险情**：{self.titles[d["unit"]]}{self.why()}' + (f'，也可能是 {"、".join(d["units"][1:])}，要都当成出事的' if d['units'][1:] else '') + f'。起飞后 {d["at"] - self.start:.0f} s 发现，' + (f'{d["clear"] - d["at"]:.0f} s 以后周围 {float(self.site.danger["away"]):.0f} m 里没有无人机了。' if d['clear'] else ''))
        self.summary.append(self.outcome())
        self.summary.append(f'**{reach:.0f} m 以内有 {len(near)} 个人**，要马上撤离：' + '、'.join(f'({x:.0f}, {y:.0f})' for x, y in near) + '。' if near else f'{reach:.0f} m 以内没有看到人（只看了无人机去过的地方）。')
        self.summary.append('不要自己去开舱门：没有明火也可能爆炸。按站里的应急预案处置。')
        if missed:
            self.summary.append('没有看全的舱：' + '、'.join(missed) + '。')

    def why(self):
        """为什么算险情。因为外面特别热报的警，后来又看到了烟，也写上"""
        d = self.danger
        return d['why'] + ('，在冒烟' if d['why'] != '在冒烟' and any(k.smoke for k in d['looks']) else '')

    def rate(self):
        """盯着看的时候每分钟升多少度。只用最后那个地方看到的：换了地方，看到的是舱的另外几面"""
        looks = [k for k in self.danger['looks'] if k.place == self.danger['looks'][-1].place]
        return storage.trend([k.time for k in looks], [k.hot for k in looks])

    def outcome(self):
        """盯着看的结果，一句话"""
        d = self.danger
        near = [r.value for k, r in self.heat.items() if self.site.parts[k].unit == d['unit'] and r.level != UNKNOWN and r.kind == 'skin'] if self.heat else []
        first = f'近处看到外面最热 {max(near):.0f} 度。' if near else ''
        if not d['looks']:
            return first + '没有盯着看成，要请人马上去看着。'
        times, hot, smoke = [k.time for k in d['looks']], [k.hot for k in d['looks']], sum(k.smoke for k in d['looks'])
        rate, seen = self.rate(), [v for v in hot if v == v]
        words = first + f'在远处盯了 {times[-1] - times[0]:.0f} s，看了 {len(times)} 次，' + (f'{smoke} 次有烟' if smoke else '没有再看到烟')
        if seen:
            words += f'，从那边看最热 {max(seen):.0f} 度'
        if rate == rate:
            words += f'，每分钟升 {rate:.1f} 度，还在升' if rate >= self.storage_rules['trend']['rising'] else '，没有再升'
        return words + '。' + ('近处看到了、远处没有看到，警戒范围没有撤，要请人核对。' if not smoke and d['why'] == '在冒烟' else '')

    def verdict(self):
        """出事的那个舱的结论。detail：起飞后几秒发现、几秒后都退出去了、以后最近到过多近、盯着看了几次、几次有烟、最热几度、每分钟升几度"""
        d = self.danger
        last = next((k.result for k in reversed(d['looks']) if k.smoke), None)
        hot = [k.hot for k in d['looks'] if k.hot == k.hot] + [r.value for k, r in self.heat.items() if self.site.parts[k].unit == d['unit'] and r.level != UNKNOWN and r.kind == 'skin']
        r = InspectionResult(uav=d['uav'], area=d['unit'], item=d['unit'], task='smoke', level=CRITICAL, value=max(hot, default=NAN), around=NAN, unit='度', kind='smoke', confidence=float(last.confidence) if last else 1.0,
                             text=f'{self.why()}。{self.outcome()}', image=last.image if last else '', close=False,
                             detail=[float(v) for v in (d['at'] - self.start, (d['clear'] or d['at']) - d['at'], d['closest'].get(d['unit'], NAN), len(d['looks']), sum(k.smoke for k in d['looks']), max(hot, default=NAN), self.rate())])
        r.header.stamp = self.node.get_clock().now().to_msg()
        r.position.x, r.position.y, r.position.z = [float(v) for v in self.site.middle(d['unit'])]
        return r
