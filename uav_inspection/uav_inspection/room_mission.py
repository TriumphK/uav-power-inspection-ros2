import itertools
import math
import threading

from uav_fleet.fleet_client import waypoint
from uav_inspection.mission import Mission
from uav_interfaces.msg import UavState
from uav_perception.thermal import NORMAL, UNKNOWN, judge_surface


class RoomMission(Mission):
    """
        供电小室巡检：几架分头去不同的房间，每个房间按站点配置里写的项目看
        ---先站在门里左右看一眼有没有人；有人的地方留出距离，离人太近的点就不过去
        ---一个房间看完，同类的柜子互相比温度，结果按房间记录
    """

    def __init__(self, node, site, uavs, rooms=None, person_distance=2.0, speed=0.0):
        super().__init__(node, site, uavs)
        self.rooms = [site.room(r) for r in rooms] if rooms else list(site.rooms)
        self.person_distance = person_distance
        self.speed = speed
        self.plan = self.share_out()

    def share_out(self):
        """
            哪架去哪几个房间：让最晚完成的那架尽量早
            ---一个房间要多久：停几次，每次大约 9 s；加上在走廊里来回的路，按 0.8 m/s
        """
        homes = {p.name: p.position for p in self.site.pads}
        cost = {r.name: 9.0 * (len(self.site.views(r)) + 2) + 8.0 for r in self.rooms}
        best = None
        for choice in itertools.product(range(len(self.uavs)), repeat=len(self.rooms)) if len(self.uavs) ** len(self.rooms) <= 5000 else [tuple(i % len(self.uavs) for i in range(len(self.rooms)))]:
            times = []
            for k, u in enumerate(self.uavs):
                mine = [r for r, c in zip(self.rooms, choice) if c == k]
                far = max((abs(r.door[0] - homes.get(f'H{u}', [0.0])[0]) for r in mine), default=0.0)
                times.append(sum(cost[r.name] for r in mine) + 2.0 * far / 0.8)
            score = (max(times), sum(times))
            if best is None or score < best[0]:
                best = (score, choice)
        plan = {u: [] for u in self.uavs}
        for r, c in zip(self.rooms, best[1]):
            plan[self.uavs[c]].append(r)
        for rooms in plan.values():
            rooms.sort(key=lambda r: r.door[0])         # 从近到远
        return plan

    def run(self):
        if not self.client.wait_ready(self.uavs, 120.0):
            raise RuntimeError('有的飞机没有准备好：' + self.client.not_ready(self.uavs))
        self.start = self.client.now()
        for u, rooms in self.plan.items():
            self.say(f'uav{u} 去 {"、".join(r.title for r in rooms) or "（没有房间）"}')
        threads = [threading.Thread(target=self.one, args=(u, k)) for k, u in enumerate(u for u, rooms in self.plan.items() if rooms)]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        self.say('巡检结束')
        self.go_home()
        self.finish = self.client.now()

    def one(self, uav, order):
        """一架的流程：起飞，一个房间一个房间看，看完返航"""
        client = self.client
        client.sleep(5.0 * order)       # 错开几秒起飞，门厅里不挤
        client.takeoff(uav, self.site.height)
        if not client.wait(lambda: client.mode(uav) == UavState.HOLD, 30.0, 600.0):
            self.say(f'uav{uav} 没有起飞')
        for room in self.plan[uav]:
            try:
                self.visit(uav, room)
            except Exception as e:      # 这个房间出了问题，下一个接着看
                self.say(f'uav{uav} 在{room.title}出错：{e!r}')
        client.command(uav, 6)          # 不等别的，自己先回去

    def go(self, uav, view):
        x, y, z = view['position']
        return self.fly(uav, [waypoint(x, y, z, view['yaw'])], speed=self.speed)

    def visit(self, uav, room):
        self.say(f'uav{uav} 进{room.title}')
        people = []
        if 'person' in room.tasks:
            seen = []
            for view in self.site.look_around(room):
                if self.go(uav, view):
                    seen += self.look(uav, room.name, [], ['person'])
            if seen:
                # 左右两眼可能看到同一个人，取看到人数多的那一眼
                best = max(seen, key=lambda r: (r.level != UNKNOWN, r.value if r.value == r.value else -1.0))
                self.conclude(best)
                people = [(r.position.x, r.position.y) for r in seen if r.level != UNKNOWN and r.value > 0.0 and math.isfinite(r.position.x)]
        tasks = [t for t in room.tasks if t != 'person']
        heats, lost = {}, set()         # lost：标识牌都没有找到的柜子，不知道测温量的是不是它
        for view in self.site.views(room):
            near = min((math.dist(p, view['position'][:2]) for p in people), default=1e9)
            if near < self.person_distance:
                self.say(f'uav{uav}：{" ".join(view["cabinets"])} 旁边有人，离 {near:.1f} m，不过去')
                for item in view['cabinets']:
                    for t in tasks:
                        self.conclude(self.unknown(uav, room.name, item, t, '旁边有人，没有过去'), quiet=True)
                continue
            results = self.look(uav, room.name, view['cabinets'], tasks) if self.go(uav, view) else \
                [self.unknown(uav, room.name, item, t, '没有飞到') for item in view['cabinets'] for t in tasks]
            if any(r.level == UNKNOWN for r in results):        # 没看清的，再看一次
                again = {(r.item, r.task): r for r in self.look(uav, room.name, view['cabinets'], tasks)}
                results = [again[(r.item, r.task)] if r.level == UNKNOWN and (r.item, r.task) in again else r for r in results]
            lost |= {r.item for r in results if r.task == 'cabinet' and r.level == UNKNOWN and r.confidence == 0.0}
            for r in results:
                if r.task == 'temperature' and r.level != UNKNOWN:
                    heats[r.item] = r
                else:
                    self.conclude(r)
        for item, r in heats.items():
            r.level, _, r.text = judge_surface(r.value, [k.value for i, k in heats.items() if i != item], r.around, self.rules['surface'])
            if r.level == NORMAL and item in lost:
                r.level, r.text = UNKNOWN, f'量到 {r.value:.1f} 度，但是没有找到标识牌，不知道量的是不是它'
            self.conclude(r)
        bad = [r for r in self.results if r.area == room.name and r.level != NORMAL]
        self.say(f'{room.title}看完，{len(bad)} 处要注意')
