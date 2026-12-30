import math

from uav_fleet.fleet_client import waypoint
from uav_inspection.mission import FLYING, NAN, Mission
from uav_interfaces.msg import InspectionResult
from uav_perception.solar import lost_power
from uav_perception.thermal import NORMAL, UNKNOWN

NORTH = math.pi / 2.0


class SolarMission(Mission):
    """
        编队扫光伏方阵：几架并排，一架看一排，云台往下正对着板面，一边飞一边看，不停
        ---扫完一遍再分头抵近看有问题的，谁近谁去；整串没有发电的扫一遍就看得出来，不用再看
        ---最后估一估这些问题现在少发多少电
    """

    def __init__(self, node, site, uavs, irradiance, speed=3.0, close_look=True):
        super().__init__(node, site, uavs)
        self.irradiance = irradiance    # 现在的辐照 W/m2，用场站自己的气象仪
        self.speed = speed
        self.close_look = close_look
        self.titles = site.titles()
        self.seen = set()               # 看清楚了的组件
        self.first = {}                 # 组件或者组串 -> 扫描时发现的问题
        self.usual = []                 # 每一趟里正常的组件多少度
        self.viewer = {}                # 第几排 -> 哪一架看的

    def run(self):
        client, site = self.client, self.site
        if not client.wait_ready(self.uavs, 120.0):
            raise RuntimeError('有的飞机没有准备好：' + client.not_ready(self.uavs))
        self.start = client.now()
        if self.irradiance < 600.0:
            self.say(f'辐照只有 {self.irradiance:.0f} W/m2，不到 600，有的问题温差显不出来，结果只能参考')
        sweeps = site.sweeps(len(self.uavs))
        y, z, x0, _, _ = sweeps[0]
        self.say(f'{len(self.uavs)} 架起飞，扫 {site.name}，{len(site.modules)} 块组件，{len(sweeps)} 趟')
        self.order('起飞集合', lambda: client.form('column', self.uavs, site.pitch, (x0, y, z), NORTH))
        for k, (y, z, x0, x1, rows) in enumerate(sweeps):
            self.order('到下一趟的头上', lambda: client.move([waypoint(x0, y, z, NORTH)], self.speed))
            who = self.viewers(rows)
            self.together([(self.scan_on, u, str(row), 'module', [str(row)], site.gimbal) for u, row in who.items()])
            self.order('扫一趟', lambda: client.move([waypoint(x1, y, z, NORTH)], self.speed), 240.0)
            self.together([(self.collect, u) for u in who])
            self.say(f'第 {k + 1} 趟扫完，一共看清 {len(self.seen)} 块')
        self.tell()
        jobs = [r for r in self.first.values() if r.item in site.modules]
        if self.close_look and jobs:
            self.close_up(jobs)
        for r in self.first.values():
            if not (self.close_look and r.item in site.modules):
                self.conclude(r)
        self.wrap_up()
        self.say('看完了，返航')
        self.go_home()
        self.finish = client.now()

    def viewers(self, rows):
        """每一排是哪一架在看：离那一排的航线最近的"""
        out = {}
        for row in rows:
            y, z = self.site.lane(row)
            best = min(self.client.members(), key=lambda u: math.hypot(self.at(u)[1] - y, self.at(u)[2] - z), default=None)
            if best is not None and best not in out and math.hypot(self.at(best)[1] - y, self.at(best)[2] - z) < 2.5:
                out[best] = row
                self.viewer[row] = best
            else:
                self.say(f'第 {row} 排没有飞机，这一趟看不到')
        return out

    def collect(self, uav):
        response = self.scan_off(uav)
        if response is None:
            return
        with self.lock:
            self.seen.update(response.seen)
            for r in response.results:
                self.usual.append(r.around)
                if r.item not in self.first or r.level > self.first[r.item].level:
                    self.first[r.item] = r

    def tell(self):
        found = sorted(self.first.values(), key=lambda r: r.item)
        self.say(f'扫了一遍，{len(found)} 处有问题' + ('：' + '；'.join(f'{self.titles.get(r.item, r.item)} {r.text}' for r in found) if found else ''))

    # ---------- 抵近 ----------
    def share_out(self, jobs):
        """分给每一架：按第几排、从西往东排好，切成差不多长的几段，每段给最近的那一架"""
        modules = self.site.modules
        jobs = sorted(jobs, key=lambda r: (modules[r.item].center[1], modules[r.item].center[0]))
        uavs = [u for u in self.uavs if self.client.mode(u) in FLYING]
        n = min(len(uavs), len(jobs))
        parts = [jobs[len(jobs) * i // n:len(jobs) * (i + 1) // n] for i in range(n)] if n else []
        out = {}
        for part in parts:
            center = [sum(modules[r.item].center[k] for r in part) / len(part) for k in (0, 1)]
            best = min((u for u in uavs if u not in out), key=lambda u: math.hypot(self.at(u)[0] - center[0], self.at(u)[1] - center[1]))
            out[best] = part
        return out

    def close_up(self, jobs):
        share = self.share_out(jobs)
        for u, part in share.items():
            self.say(f'uav{u} 脱队，抵近看 {"、".join(r.item for r in part)}')
        self.together([(self.look_close, u, part) for u, part in share.items()])
        done = {r.item for r in self.results}
        for r in jobs:              # 没有看成的，用扫描的结果
            if r.item not in done:
                self.conclude(r)

    def look_close(self, uav, part):
        site = self.site
        stops = [site.view_of(r.item, site.closeup) for r in part]

        def act(i):
            before = part[i]
            for r in self.look(uav, before.area, [before.item], ['module'], close=True, pitch=stops[i][2]):
                if r.level == UNKNOWN:
                    self.say(f'{self.titles[before.item]} 抵近没有看清，用扫描的结果')
                else:
                    self.confirm(before, r)
        self.tour(uav, [(p, yaw) for p, yaw, _ in stops], act)

    def confirm(self, before, close):
        """抵近看的为准；两次不一样时写明白"""
        if close.kind != before.kind:
            close.text += f'（远处看是：{before.text}）'
        self.conclude(close)

    # ---------- 收尾 ----------
    def wrap_up(self):
        """每个支架一条总的，再算算少发多少电"""
        site = self.site
        self.unseen = sorted(set(site.modules) - self.seen)
        bad = {}
        for r in self.results:
            if r.level not in (NORMAL, UNKNOWN):
                names = [m.id for m in site.string_modules(r.item)] if r.item not in site.modules else [r.item]
                bad.update({n: r for n in names})
        for t in site.tables:
            names = [m.id for m in site.modules.values() if m.table == t.id]
            blind = [n for n in names if n not in self.seen]
            hit = sum(n in bad for n in names)
            others = '没有看到问题' if not hit else f'除了单独列出来的 {hit} 块，别的没有看到问题'
            text = f'{len(names)} 块看清 {len(names) - len(blind)} 块，{others}' + (f'。没看清的：{"、".join(blind[:8])}{" 等" if len(blind) > 8 else ""}' if blind else '')
            r = InspectionResult(uav=self.viewer.get(t.row, self.uavs[0]), area=str(t.row), item=t.id, task='module', level=UNKNOWN if blind else NORMAL,
                                 value=float(len(names) - len(blind)), around=NAN, unit='块', text=text)
            r.header.stamp = self.node.get_clock().now().to_msg()
            r.position.x, r.position.y, r.position.z = NAN, NAN, NAN
            self.conclude(r, quiet=True)
        celsius = sorted(self.usual)[len(self.usual) // 2] if self.usual else 25.0
        lost = sum(lost_power(site, {'kind': r.kind, 'parts': r.detail[1:]}, self.irradiance, celsius) for r in self.results if r.level != UNKNOWN)
        whole = len(site.modules) * site.output(self.irradiance, celsius)
        self.summary = [f'{len(site.modules)} 块组件看清 {len(self.seen)} 块，{len(bad)} 块有问题。',
                        f'按辐照 {self.irradiance:.0f} W/m2、组件 {celsius:.0f} 度估，现在大约少发 {lost / 1000.0:.1f} kW，是全站的 {100.0 * lost / whole:.1f}%。'
                        '只算了整串、整块没有发电的和二极管导通的，热斑、遮挡少发多少从图上看不出来。']
        for words in self.summary:
            self.say(words)
