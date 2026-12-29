import math
import queue
import threading

from uav_fleet.fleet_client import waypoint
from uav_inspection.mission import Mission
from uav_interfaces.msg import UavState
from uav_perception.thermal import NORMAL, UNKNOWN, judge_clamp


class LineMission(Mission):
    """
        编队巡线：环抱队形沿线路走，在每基塔前面停几次，两侧的同时看各自那一侧的绝缘子和线夹
        ---两侧、上下同时拍，三相的温度是同一时刻、同一负荷下的，可以直接比
        ---看到有问题的，派一架脱队抵近再看一遍，看完自己归队；编队不停，接着往前走
           三架、五架时派顶上那一架，它平时不看绝缘子；两架、四架时没有闲着的，全部看完以后再派
    """

    def __init__(self, node, site, uavs, ambient, speed=4.0, close_look=True):
        super().__init__(node, site, uavs)
        self.ambient = ambient
        self.speed = speed
        self.close_look = close_look
        self.first = {}             # 绝缘子串 -> 第一次看的结果 {'insulator': , 'temperature': }
        self.jobs = queue.Queue()   # 等着抵近看的
        self.scout = None           # 负责抵近的那一架
        self.scout_away = threading.Event()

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

    def viewers(self, center, yaw, seen):
        """每个位置上是哪一架：离那个位置最近的"""
        out = {}
        gap = self.site.level_gap()
        for place, strings in seen.items():
            side = 1.0 if place[0] == 'L' else -1.0
            up = 0.0 if len(place) < 2 else (0.5 if place[1] == 'u' else -0.5) * gap
            want = (center[0] - side * self.site.standoff * math.sin(yaw), center[1] + side * self.site.standoff * math.cos(yaw), center[2] + up)
            best = min(self.client.members(), key=lambda u: math.dist(want, self.at(u)), default=None)
            if best is not None and math.dist(want, self.at(best)) < 2.5:
                out[best] = strings
            else:
                if len(self.uavs) > 1:
                    self.say(f'{place} 位置上没有飞机，{" ".join(strings)} 这次看不到')
                for s in strings:
                    self.first.setdefault(s, {})
        return out

    def at(self, uav):
        p = self.client.states[uav].position
        return p.x, p.y, p.z

    # ---------- 流程 ----------
    def run(self):
        client, site = self.client, self.site
        if not client.wait_ready(self.uavs, 120.0):
            raise RuntimeError('有的飞机没有准备好：' + '，'.join(str(u) for u in self.uavs if u not in client.states or not client.states[u].available))
        self.start = client.now()
        first = site.towers[0]
        x, y = site.at(first, -28.0, 0.0)
        near_x, near_y = site.at(first, -22.0, 0.0)
        middle = sum(float(a['z']) for a in site.arms) / len(site.arms)
        self.say(f'{len(self.uavs)} 架起飞，巡 {site.name}')
        self.order('起飞集合', lambda: client.form('vee', self.uavs, 4.0, (x, y, 10.0), first.yaw))
        self.order('升高', lambda: client.move([waypoint(near_x, near_y, middle)], 3.0))
        self.order('变成环抱队形', lambda: client.pattern('bracket'))
        if len(self.uavs) in (3, 5):
            self.scout = max(client.members(), key=lambda u: self.at(u)[2])
            self.say(f'uav{self.scout} 飞在顶上，负责抵近')
            threading.Thread(target=self.scout_loop, daemon=True).start()

        for center, yaw, seen in site.inspection_stops(len(self.uavs)):
            self.order('往前走', lambda c=center: client.move([waypoint(*c)], self.speed))
            tower = next(iter(seen.values()))[0].split('-')[0]
            threads = [threading.Thread(target=self.look_at, args=(u, tower, strings)) for u, strings in self.viewers(center, yaw, seen).items()]
            for t in threads:
                t.start()
            for t in threads:
                t.join()
            if all(s.id in self.first for s in site.strings if s.tower == tower):
                self.judge_tower(tower)

        # 等脱队的看完
        if self.scout is None and not self.jobs.empty():
            self.say('全部看过一遍，回头抵近看有问题的')
            self.scout = client.members()[0]
            threading.Thread(target=self.scout_loop, daemon=True).start()
        client.wait(lambda: self.jobs.unfinished_tasks == 0, 600.0, 3600.0)
        self.say('看完了，返航')
        self.go_home()
        self.finish = client.now()

    def look_at(self, uav, tower, strings):
        for s in strings:
            self.first[s] = {r.task: r for r in self.look(uav, tower, [s], ['insulator', 'temperature'])}

    def judge_tower(self, tower):
        """一基塔的都看过了：三相的温度比一比，有问题的排队等抵近"""
        self.say(f'{tower} 看过一遍')
        for s in [s for s in self.site.strings if s.tower == tower]:
            found = self.first[s.id]
            heat, body = found.get('temperature'), found.get('insulator')
            if heat is not None and heat.level != UNKNOWN:
                self.judge_heat(heat, s)
            doubt = [t for t, r in (('insulator', body), ('temperature', heat)) if r is None or r.level != NORMAL]
            if doubt and self.close_look:
                self.say(f'{s.title} 要抵近再看：' + '；'.join(found[t].text for t in doubt if found.get(t)) if found else f'{s.title} 还没有看，要飞过去近看')
                self.jobs.put((s, doubt))
            for t, r in (('insulator', body), ('temperature', heat)):
                if not (t in doubt and self.close_look):
                    self.conclude(r or self.unknown(self.uavs[0], tower, s.id, t, '没有看到'))

    def judge_heat(self, result, string):
        """和同一回路的另外两相比"""
        others = [self.first[k.id]['temperature'].value for k in self.site.strings
                  if k.tower == string.tower and k.side == string.side and k.id != string.id
                  and self.first.get(k.id, {}).get('temperature') is not None and self.first[k.id]['temperature'].level != UNKNOWN]
        result.level, _, result.text = judge_clamp(result.value, others, self.ambient, self.rules['clamp'])

    # ---------- 脱队抵近 ----------
    def scout_loop(self):
        while True:
            jobs = [self.jobs.get()]
            while not self.jobs.empty():
                jobs.append(self.jobs.get())
            try:
                self.close_up(jobs)
            except Exception as e:      # 这一批没有看成，任务还要继续
                self.say(f'抵近时出错：{e!r}')
            finally:
                for _ in jobs:
                    self.jobs.task_done()

    def close_up(self, jobs):
        """脱队，一个一个抵近看，没看清的再看一次，最后归队。温度等这一批都看完了再互相比"""
        uav = self.scout
        self.say(f'uav{uav} 脱队，抵近看 {"、".join(s.id for s, _ in jobs)}')
        left = {(s.id, t) for s, doubt in jobs for t in doubt}      # 还没有看成的
        heats = []
        for _ in range(2):
            todo = [(s, [t for t in doubt if (s.id, t) in left]) for s, doubt in jobs]
            todo = [(s, doubt) for s, doubt in todo if doubt]
            if not todo:
                break
            points = []
            for s, _ in todo:
                p, yaw = self.site.view_of(s.id, self.site.closeup)
                points.append(waypoint(*p, yaw, 9.0))       # 停 9 s，够拍两张、算完
            flight = self.client.fly_path(uav, points, rejoin=True)
            seen = 0
            while not flight.done:
                ready = self.client.wait(lambda: flight.done or (flight.holding and flight.reached > seen), 120.0, 1800.0)
                if not ready:
                    flight.cancel()
                    break
                if flight.done:
                    break
                seen = flight.reached
                s, doubt = todo[seen - 1]
                for r in self.look(uav, s.tower, [s.id], doubt, close=True):
                    if r.level == UNKNOWN:
                        continue
                    left.discard((s.id, r.task))
                    if r.task == 'temperature':
                        heats.append((s, r))
                    else:
                        self.confirm(s, r)
        for s, r in heats:          # 第一遍没有看到的，先补上，再一起比
            before = self.first[s.id].get('temperature')
            if before is None or before.level == UNKNOWN:
                self.first[s.id]['temperature'] = r
        for s, r in heats:
            self.judge_heat(r, s)
            self.confirm(s, r)
        for s, doubt in jobs:       # 最后还是没有看成的，用第一次的结果
            for t in doubt:
                if (s.id, t) in left:
                    self.conclude(self.first[s.id].get(t) or self.unknown(uav, s.tower, s.id, t, '没有看到'))
        self.client.wait(lambda: self.client.mode(uav) in (UavState.FORMATION, UavState.HOLD, UavState.RETURN, UavState.LANDED), 120.0, 900.0)
        if self.client.mode(uav) == UavState.FORMATION:
            self.say(f'uav{uav} 归队')

    def confirm(self, string, close):
        """抵近看的为准；两次不一样时写明白"""
        before = self.first[string.id].get(close.task)
        if before is not None and before.level != UNKNOWN and close.level != UNKNOWN and (before.level == NORMAL) != (close.level == NORMAL):
            close.text += f'（远处看是：{before.text}）'
        self.conclude(close)
