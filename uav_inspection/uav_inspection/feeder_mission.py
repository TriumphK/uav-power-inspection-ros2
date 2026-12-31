import math

from uav_fleet.fleet_client import waypoint
from uav_inspection import repair
from uav_inspection.mission import NAN, Mission
from uav_inspection.share import share
from uav_interfaces.msg import InspectionResult
from uav_perception import feeder
from uav_perception.thermal import NORMAL, UNKNOWN

# 抵近的两个角度（转多少度，0 是线路右边正对着）。杆子：差 90 度，歪向哪边都看得出来；一档：顺着线从前后两头看，三根线才分得开
VIEWS = {'right': (-45.0, 45.0), 'left': (135.0, 225.0)}
ALONG = {'right': (-72.0, 72.0), 'left': (108.0, 252.0)}


class FeederMission(Mission):
    """
        台风后勘察一条馈线：编队起飞，在线路头上散开，一架一段沿着线飞，边飞边看
        ---飞得比杆子、树都高，偏在线路一侧。杆子可能歪了，树可能倒在线上，所以不贴着线飞
        ---看完以后，有问题的、没看清的，谁近谁去，从两个方向抵近再看一遍
        ---最后按开关分段，算出哪几段现在就能送电、先修哪一段，写在报告最前面
    """

    def __init__(self, node, site, uavs, speed=5.0, close_look=True, crews=1):
        super().__init__(node, site, uavs)
        self.speed = speed              # 沿线飞多快
        self.close_look = close_look
        self.crews = crews              # 有几个抢修班，排顺序用
        self.titles = site.titles()
        self.rules = self.load_rules('feeder')
        self.seen = set()               # 看清楚了的杆号、档
        self.first = {}                 # (杆号或者档, 哪一种) -> 沿线飞时发现的问题
        self.viewer = {}                # 杆号或者档 -> 哪一架看的

    def height(self, uav):
        """几架错开高度，路过的时候碰不到"""
        return self.site.patrol['height'] + self.site.patrol['step'] * self.uavs.index(uav)

    def run(self):
        client, site = self.client, self.site
        if not client.wait_ready(self.uavs, 120.0):
            raise RuntimeError('有的飞机没有准备好：' + client.not_ready(self.uavs))
        self.start = client.now()
        first = next(iter(site.poles.values()))
        self.say(f'{len(self.uavs)} 架起飞，勘察 {site.name}，{len(site.poles)} 基杆，{len(site.spans)} 档')
        self.order('起飞集合', lambda: client.form('line', self.uavs, 5.0, (first.x - 26.0, first.y, site.patrol['height']), first.yaw))
        legs = site.legs(len(self.uavs))
        plan = self.share_legs(legs)
        for u, mine in plan.items():
            self.say(f'uav{u} 脱队，看 {"、".join(f"{k[0]} 到 {k[-1]}" for k in mine)}' if mine else f'uav{u} 等着抵近')
        self.together([(self.patrol, u, mine) for u, mine in plan.items() if mine])
        self.tell()
        self.close_up()
        self.wrap_up()
        self.say('巡检结束，返航')
        self.go_home()
        self.finish = client.now()

    # ---------- 沿着线看 ----------
    def share_legs(self, legs):
        """分给每一架：让最晚看完的那架尽量早"""
        ends = lambda leg: [(*self.site.base(n)[:2], self.site.patrol['height']) for n in (leg[0], leg[-1])]
        jobs = [(*ends(leg), self.site.length(leg) / self.speed + 12.0, True) for leg in legs]
        plan = share({u: self.at(u) for u in self.uavs}, jobs, speed=6.0)
        return {u: [legs[i][::-1] if flip else legs[i] for i, flip in mine] for u, mine in plan.items()}

    def patrol(self, uav, legs):
        for leg in legs:
            way, pitch = self.site.path(leg, self.height(uav))
            area = f'{leg[0]}-{leg[-1]}'
            if not self.fly(uav, [waypoint(*way[0][0], way[0][1], 0.5)], 240.0) or not self.scan_on(uav, area, 'feeder', leg, pitch):
                continue
            self.fly(uav, [waypoint(*p, yaw) for p, yaw in way[1:]], 300.0, speed=self.speed, direct=True)
            self.collect(uav, self.scan_off(uav), area)

    def collect(self, uav, response, area):
        if response is None:
            return
        with self.lock:
            self.seen.update(response.seen)
            for item in response.seen:
                self.viewer.setdefault(item, uav)
            for r in response.results:          # 两段都看到的那一基，听把握大的；一基杆子只留一条，不能又是歪了又是倒了
                same = [k for k in self.first if k[0] == r.item and (k[1] == r.kind or r.item in self.site.poles)]
                if all(r.confidence > self.first[k].confidence for k in same):
                    for k in same:
                        del self.first[k]
                    self.first[r.item, r.kind] = r
        self.say(f'uav{uav} 看完 {area}：' + ('；'.join(f'{r.item} {r.text}' for r in response.results) or '没有看到问题'))

    def down(self):
        """倒了、断了、不见了的杆子。抵近看过的听抵近的，没有看过的听沿线的"""
        gone = ('fallen', 'broken', 'missing')
        final = {r.item: r.kind for r in self.results if r.item in self.site.poles and r.level != UNKNOWN}
        first = {r.item for r in self.first.values() if r.kind in gone}
        return {n for n in self.site.poles if (final[n] in gone if n in final else n in first)}

    def missing(self):
        """没有看清楚的杆子和档。倒了的杆子两边的导线落在地上，本来就看不全，不算"""
        down = self.down()
        spans = [s.id for s in self.site.spans.values() if s.id not in self.seen and not {s.a, s.b} & down and not any(i == s.id for i, _ in self.first)]
        return [n for n in self.site.poles if n not in self.seen and n not in down] + spans

    def tell(self):
        bad, left = list(self.first.values()), self.missing()
        self.say(f'沿线看了一遍，{len(bad)} 处有问题' + (f'，没看清的 {len(left)} 处：{"、".join(left[:10])}{" 等" if len(left) > 10 else ""}' if left else '，每一基、每一档都看清了'))

    # ---------- 抵近 ----------
    def close_up(self):
        self.close_jobs([(r.item, r) for r in self.first.values()] + [(i, None) for i in self.missing()])
        # 沿线看着像倒了、抵近看没有倒的：它两边的导线刚才都没有管，补上
        told = {r.item for r in self.results}
        rest = [i for i in self.missing() if i not in told]
        if rest:
            self.say(f'{"、".join(rest)} 旁边的杆子没有倒，导线也要看')
            self.close_jobs([(i, None) for i in rest])

    def close_jobs(self, jobs):
        """分给几架去抵近看，每一处都写一条结论"""
        uavs = self.able()
        done = set()
        if self.close_look and jobs and uavs:
            work = [(*[tuple(self.stands(item, self.spot(r), side)[k][0]) for k in (0, 1)], 34.0, False) for item, r, side in ((i, r, 'right') for i, r in jobs)]
            plan = share({u: self.at(u) for u in uavs}, work, speed=6.0)
            for u, mine in plan.items():
                if mine:
                    self.say(f'uav{u} 抵近看 {"、".join(jobs[i][0] for i, _ in mine)}')
            for part in self.together([(self.look_close, u, [jobs[i] for i, _ in mine]) for u, mine in plan.items() if mine]):
                done |= part or set()
        for item, r in jobs:
            if (item, r.kind if r else None) not in done:       # 没有抵近看成的
                self.conclude(r if r else self.unknown(0, self.site.line_of(item), item, 'feeder', '没有看清，要人去看'))

    @staticmethod
    def spot(r):
        """一档里有问题的地方离电源那一头多远"""
        return feeder.unpack(r)['at'] if r is not None and r.kind in ('tree', 'sheet', 'wires') else None

    def tops(self, item):
        """一档两头的杆梢各偏了多少 m（往东、往北、往上）：杆子歪了，导线跟着偏，抵近时照着去找。都没有歪就是空的"""
        if item in self.site.poles:
            return []
        out = []
        for n in (self.site.spans[item].a, self.site.spans[item].b):
            r = next((r for r in self.results if r.item == n and r.kind == 'lean'), None) or self.first.get((n, 'lean'))
            x, y, z = feeder.unpack(r)['top'] if r is not None else (0.0, 0.0, self.site.height)
            out += [x, y, z - self.site.height]
        return out if any(out) else []

    def stands(self, item, at, side):
        return [self.site.view_of(item, turn, at) for turn in (VIEWS if item in self.site.poles else ALONG)[side]]

    def look_close(self, uav, jobs):
        """一处看两个方向，都在线路的同一侧。返回看成了哪几处"""
        stops, whose, here = [], [], self.at(uav)
        for k, (item, r) in enumerate(jobs):
            views = min((self.stands(item, self.spot(r), side) for side in VIEWS), key=lambda v: math.dist(v[0][0], here))
            views = views if math.dist(views[0][0], here) <= math.dist(views[1][0], here) else views[::-1]
            for p, yaw, pitch in views:
                stops.append(((p[0], p[1], p[2] + 0.5 * self.site.patrol['step'] * self.uavs.index(uav)), yaw, pitch))
                whose.append(k)
            here = views[1][0]
        seen = {k: [] for k in range(len(jobs))}

        def act(i):
            item, _ = jobs[whose[i]]
            seen[whose[i]] += self.look(uav, self.site.line_of(item), [item], ['feeder'], close=True, pitch=stops[i][2], state=self.tops(item))
        self.tour(uav, [(p, yaw) for p, yaw, _ in stops], act)
        done = set()
        for k, (item, r) in enumerate(jobs):
            good = [v for v in seen[k] if v.level != UNKNOWN]
            if good:
                self.settle(item, r, good)
                done.add((item, r.kind if r else None))
        return done

    def settle(self, item, before, close):
        """远处看的、抵近两个方向看的，合成一条"""
        found = [feeder.unpack(r) for r in close]
        far = feeder.unpack(before) if before is not None else None
        result = close[0]
        if item in self.site.poles:
            merged = merge_pole(found, far, self.rules)
        else:
            merged = merge_span(found, far)
        best = next((r for r, f in zip(close, found) if f['kind'] == merged['kind'] and r.image), None) or next((r for r, f in zip(close, found) if f['kind'] == merged['kind']), None)
        result = best or before or result
        result.kind, result.level, result.text, result.close = merged['kind'], merged['level'], merged['text'], True
        result.confidence, result.detail = merged['chance'], [float(v) for v in feeder.pack(merged)]
        if merged['kind'] == 'lean' or item in self.site.poles:
            result.value, result.unit = merged['lean'], '度'
        if far is not None and merged['kind'] != far['kind']:
            result.text += f'（沿线看是：{far["text"]}）'
        self.conclude(result)
        with self.lock:
            self.seen.add(item)

    # ---------- 收尾 ----------
    def wrap_up(self):
        """一样都没有问题的，一条线合成一条；再排抢修顺序"""
        site = self.site
        bad = [r for r in self.results if r.level not in (NORMAL, UNKNOWN)]
        self.unseen = [i for i in self.missing() if not any(r.item == i and r.level != UNKNOWN for r in self.results)]
        for line in site.lines:
            items = [n for n in site.poles if site.line_of(n) == line] + [s for s in site.spans if site.line_of(s) == line]
            hit = {r.item for r in bad} & set(items)
            blind = [i for i in items if i in self.unseen]
            text = f'{sum(i in site.poles for i in items)} 基杆、{sum(i in site.spans for i in items)} 档，' + (f'{len(hit)} 处有问题单独列出，别的没有看到问题' if hit else '没有看到问题')
            r = InspectionResult(uav=0, area=line, item='', task='feeder', level=UNKNOWN if blind else NORMAL, value=float(len(hit)), around=NAN, unit='处',
                                 text=text + (f'。没看清的：{"、".join(blind[:8])}{" 等" if len(blind) > 8 else ""}' if blind else ''))
            r.header.stamp = self.node.get_clock().now().to_msg()
            r.position.x, r.position.y, r.position.z = NAN, NAN, NAN
            self.conclude(r, quiet=True)
        self.summary = repair.words(site, bad, self.crews, self.unseen)


def merge_pole(close, far, rules):
    """
        杆子：是哪一种情况，抵近的两次各一票，远处那一次（好多张图）算一票半
        ---歪多少，把几次算出来的杆梢位置平均：姿态、朝向每次差的不一样，平均以后小一些
           抵近时只从一个地方看，歪得厉害的有时分不清是朝着自己歪还是背着自己歪，和别的几次差得多的那一次不要
    """
    looks = [(1.0, f) for f in close] + ([(1.5, far)] if far else [])
    votes = {}
    for w, f in looks:
        kind = '' if f['kind'] == 'lean' else f['kind']         # 歪不歪、歪多少由角度说了算
        votes[kind] = votes.get(kind, 0.0) + w * max(0.3, f['chance'])
    kind = max(votes, key=votes.get)
    same = [(w, f) for w, f in looks if ('' if f['kind'] == 'lean' else f['kind']) == kind]
    apart = lambda a, b: math.dist(a['top'], b['top'])
    middle = min(same, key=lambda k: sum(w * apart(k[1], f) for w, f in same))[1]
    same = [(w, f) for w, f in same if apart(f, middle) < (1.5 if kind == '' else 3.0)]
    out = dict(max(same, key=lambda k: k[1]['chance'])[1])
    total = sum(w for w, _ in same)
    top = [sum(w * f['top'][k] for w, f in same) / total for k in range(3)]
    out['top'] = tuple(top)
    out['toward'] = math.degrees(math.atan2(top[1], top[0])) % 360.0
    if kind == '':
        out['lean'] = math.degrees(math.atan2(math.hypot(top[0], top[1]), max(0.1, top[2])))
        out['level'] = feeder.grade_lean(out['lean'], rules)
        out['kind'] = 'lean' if out['level'] != NORMAL else ''
        out['text'] = f'往{feeder.compass(out["toward"])}歪了 {out["lean"]:.0f} 度' if out['kind'] else '立着，没有歪'
    return out


def merge_span(close, far):
    """一档：抵近看到的为准；两次都说没有问题、远处把握又不大的，算远处看错了"""
    kinds = {}
    for f in close:
        kinds[f['kind']] = max(kinds.get(f['kind'], 0.0), f['chance'])
    if far is not None and far['kind'] in kinds:
        same = max((f for f in close if f['kind'] == far['kind']), key=lambda f: f['chance'])
        return dict(same, at=far['at'], count=max(same['count'], far['count']), text=same['text'] if same['count'] >= far['count'] else far['text'], chance=max(same['chance'], far['chance']), top=far['top'])
    bad = [f for f in close if f['kind']]
    if bad:
        return dict(max(bad, key=lambda f: f['chance']))
    out = dict(max(close, key=lambda f: f['chance']))
    return out


