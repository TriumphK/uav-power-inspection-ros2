import math
from dataclasses import dataclass

from uav_sites.site import WorldMap, read_pads


@dataclass
class Pole:
    """一基杆子。编号例如 K5：主干第 5 基"""
    name: str
    line: str
    x: float
    y: float
    yaw: float          # 线路在这里的走向 rad，拐弯的地方取中间
    up: str             # 靠电源那一边的上一基，第一基是空的
    users: int          # 台区多少户，没有变压器就是 0
    switch: bool        # 这一基有没有开关
    corner: bool        # 拐弯或者到头，要打拉线


@dataclass
class Span:
    """一档。编号例如 K4-K5，a 是靠电源的那一头"""
    id: str
    a: str
    b: str
    length: float


class FeederSite:
    """
        一条 10 kV 架空馈线：杆子、导线的位置由拐点算出来，谁接在谁后面也算出来
        ---legs()、path() 给沿线飞用，view_of() 给抵近用
        ---zones() 按开关把馈线分成几段，抢修的时候一段一段地送电
    """

    kind = 'feeder'
    indoor = False
    camera = {'gimbal': True, 'front_fov': 0.873}       # 前面的相机装在云台上，斜着往下看

    def __init__(self, data):
        self.name = data['name']
        self.data = data
        p = data['pole']
        self.height = float(p['height'])
        self.arm, self.half, self.pin = float(p['arm']), float(p['half']), float(p['pin'])
        self.sag = float(data['wire']['sag'])
        self.patrol = {k: float(v) for k, v in data['patrol'].items()}
        self.closeup = {k: float(v) for k, v in data['closeup'].items()}
        self.pads = read_pads(data)
        self.poles, self.spans, self.lines = {}, {}, {}
        users, switches = data.get('districts', {}), set(data.get('switches', []))
        for line in data['lines']:
            points = [[float(v) for v in q] for q in line['points']]
            tee = line.get('tee')
            if tee:
                points.insert(0, [self.poles[tee].x, self.poles[tee].y])
            places = [points[0]]
            for (a, b), n in zip(zip(points, points[1:]), line['spans']):
                places += [[a[k] + (b[k] - a[k]) * (i + 1) / int(n) for k in (0, 1)] for i in range(int(n))]
            headings = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(places, places[1:])]
            names = [tee] if tee else []
            for i in range(len(names), len(places)):
                before, after = headings[max(0, i - 1)], headings[min(i, len(headings) - 1)]
                name = f'{line["name"]}{i + (0 if tee else 1)}'
                self.poles[name] = Pole(name, line['name'], *places[i], before + 0.5 * math.remainder(after - before, 2.0 * math.pi), names[-1] if names else '',
                                        int(users.get(name, 0)), name in switches, i in (0, len(places) - 1) or abs(math.remainder(after - before, 2.0 * math.pi)) > 0.05)
                names.append(name)
            self.lines[line['name']] = names            # 支线的第一个是主干上接出来的那一基
            for a, b in zip(names, names[1:]):
                self.spans[f'{a}-{b}'] = Span(f'{a}-{b}', a, b, math.dist(self.base(a)[:2], self.base(b)[:2]))
        unknown = (set(users) | switches) - set(self.poles)
        if unknown:
            raise ValueError(f'没有这几基杆：{"、".join(sorted(unknown))}')

    # ---------- 尺寸 ----------
    def base(self, name):
        p = self.poles[name]
        return [p.x, p.y, 0.0]

    def heading(self, span):
        s = self.spans[span]
        a, b = self.poles[s.a], self.poles[s.b]
        return math.atan2(b.y - a.y, b.x - a.x)

    def pins(self, name, yaw=None):
        """三相导线在这一基上挂在哪里：左、中、右。yaw 是横担前面朝哪边，不写就用这一基自己的"""
        p = self.poles[name]
        yaw = p.yaw if yaw is None else yaw
        z = self.height - self.arm + self.pin
        side = [-math.sin(yaw) * self.half, math.cos(yaw) * self.half]
        return [[p.x + side[0], p.y + side[1], z], [p.x, p.y, self.height + self.pin], [p.x - side[0], p.y - side[1], z]]

    def wires(self, span):
        """一档的三根导线，每根是 (a 那一头, b 那一头)。支线从主干上接出来时，两头的横担不平行，左右还是左右"""
        s, yaw = self.spans[span], self.heading(span)
        ends = [self.pins(name, yaw if self.poles[name].line != self.poles[s.b].line else None) for name in (s.a, s.b)]
        return list(zip(*ends))

    def curve(self, a, b, n=12, sag=None):
        """导线按抛物线下垂，返回 n + 1 个点"""
        sag = self.sag if sag is None else sag
        return [[a[k] + (b[k] - a[k]) * i / n - (4.0 * sag * i / n * (1.0 - i / n) if k == 2 else 0.0) for k in range(3)] for i in range(n + 1)]

    def places(self, span, step=5.0, wires=None):
        """一档分成几小段看，每一小段的中间在哪里：[(两边那两根导线的中间, 离 a 多远)]。wires 是三根导线两头挂在哪里，杆子歪了时才要写"""
        s = self.spans[span]
        left, _, right = wires or self.wires(span)
        a, b = [[0.5 * (left[i][k] + right[i][k]) for k in range(3)] for i in (0, 1)]
        n = max(1, round(s.length / step))
        out = []
        for i in range(n):
            t = (i + 0.5) / n
            out.append(([a[k] + (b[k] - a[k]) * t - (4.0 * self.sag * t * (1.0 - t) if k == 2 else 0.0) for k in range(3)], t * s.length))
        return out

    def titles(self):
        titles = {line['name']: line.get('title', line['name']) for line in self.data['lines']}
        titles.update({n: f'{n} 杆' for n in self.poles})
        titles.update({k: f'{s.a} 到 {s.b}' for k, s in self.spans.items()})
        return titles

    def line_of(self, item):
        """杆子或者一档在哪条线上"""
        return self.poles[item].line if item in self.poles else self.poles[self.spans[item].b].line

    # ---------- 怎么飞 ----------
    def legs(self, count):
        """
            把整条馈线切成至少 count 段，每一段是连着的几基杆；相邻两段都看中间那一基
            ---哪一段最长就把哪一段从中间切开，切到最长的和平均的差不多为止
        """
        legs = [list(names) for names in self.lines.values()]
        total = sum(self.length(k) for k in legs)
        while True:
            longest = max(legs, key=self.length)
            if len(longest) < 5 or (len(legs) >= count and self.length(longest) < 1.25 * total / count):
                return legs
            i, middle = legs.index(longest), len(longest) // 2
            legs[i:i + 1] = [longest[:middle + 1], longest[middle:]]

    def length(self, leg):
        return sum(math.dist(self.base(a)[:2], self.base(b)[:2]) for a, b in zip(leg, leg[1:]))

    def path(self, leg, height=None, before=18.0, short=8.0):
        """
            沿着一段飞过去：[(位置, 机头朝向)]，和云台往下多少 rad。leg 是按飞过的顺序写的杆号
            ---相机斜着往前下方看，看得到前面 10 到 20 m 的杆子，所以在第一基前面 before 米开始，离最后一基 short 米就可以停
        """
        side, look = self.patrol['side'], math.radians(self.patrol['look'])
        z = height or self.patrol['height']
        points = [self.base(n)[:2] for n in leg]
        yaws = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(points, points[1:])]
        points[0] = [points[0][k] - before * (math.cos(yaws[0]), math.sin(yaws[0]))[k] for k in (0, 1)]
        points[-1] = [points[-1][k] - short * (math.cos(yaws[-1]), math.sin(yaws[-1]))[k] for k in (0, 1)]
        out = []
        for i, p in enumerate(points):
            one, two = yaws[max(0, i - 1)], yaws[min(i, len(yaws) - 1)]
            turn = math.remainder(two - one, 2.0 * math.pi)
            if 0 < i < len(points) - 1 and abs(turn) < 0.02:
                continue                    # 直着走的，中间不用加点
            middle, off = one + 0.5 * turn, side / math.cos(0.5 * turn)
            out.append(([p[0] - off * math.sin(middle), p[1] + off * math.cos(middle), z], two - look))
        return out, math.radians(self.patrol['pitch'])

    def middle(self, item):
        """抵近时看着哪一点：杆子看腰上，一档看中间那根导线的中间"""
        if item in self.poles:
            p = self.poles[item]
            return [p.x, p.y, 0.5 * self.height]
        a, b = self.wires(item)[1]
        return self.curve(a, b, 2)[1]

    def view_of(self, item, turn=0.0, at=None):
        """
            抵近看一基杆或者一档：站在哪里，朝哪边，云台往下多少。turn 是绕着它转多少度，0 是从线路右边看
            ---at 是一档里有问题的地方离 a 多远，不写就看中间
        """
        yaw = self.poles[item].yaw if item in self.poles else self.heading(item)
        x, y, z = self.middle(item)
        if at is not None and item in self.spans:
            x, y, z = min(self.places(item, 1.0), key=lambda k: abs(k[1] - at))[0]
        a = yaw - math.pi / 2.0 + math.radians(turn)
        d, h = self.closeup['distance'], self.closeup['height']
        return [x + d * math.cos(a), y + d * math.sin(a), h], math.remainder(a + math.pi, 2.0 * math.pi), math.atan2(h - z, d)

    def fleet_params(self):
        """编队管理的参数：起飞以后先排成纵队，再分头去看"""
        return {'pattern': 'column', 'spacing': 6.0, 'height': self.patrol['height'], 'shift_speed': 4.0}

    # ---------- 谁接在谁后面 ----------
    def way_back(self, name):
        """从这一基往电源那边走，一路上的杆子，包括它自己"""
        out = []
        while name:
            out.append(name)
            name = self.poles[name].up
        return out

    def zones(self):
        """按开关分段：{段的名字（开关所在的那一基）: [这一段的杆子]}，靠电源的在前面"""
        heads = {n: next((k for k in self.way_back(n) if self.poles[k].switch), next(iter(self.poles))) for n in self.poles}
        out = {}
        for n, head in heads.items():
            out.setdefault(head, []).append(n)
        return out

    def zone_of(self, item):
        """杆子、一档属于哪一段。开关在杆子上，进这一基的那一档还算上一段的"""
        zones = self.zones()
        name = item if item in self.poles else self.spans[item].a
        return next(z for z, names in zones.items() if name in names)

    def parent(self, zone):
        """这一段的电从哪一段来，第一段是空的"""
        up = self.poles[zone].up
        return self.zone_of(up) if up else ''

    def users(self, names):
        return sum(self.poles[n].users for n in names)

    def map(self):
        """杆子、导线原来在哪里。台风以后可能歪了、倒了，飞的时候都从上面走，抵近也不低于杆顶"""
        m = WorldMap(indoor=False, fence=self.data['fence'])
        for p in self.poles.values():
            m.capsule([p.x, p.y, 0.0], [p.x, p.y, self.height], 0.5 * float(self.data['pole']['bottom']), float(self.data['keep']['pole']), p.name)
        for s in self.spans.values():
            for a, b in self.wires(s.id):
                points = self.curve(a, b, 4)
                for p, q in zip(points, points[1:]):
                    m.capsule(p, q, float(self.data['wire']['radius']), float(self.data['keep']['live']), s.id)
        return m

