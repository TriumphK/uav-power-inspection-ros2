import math
from dataclasses import dataclass, field

import numpy as np

from uav_sites.site import WorldMap, read_pads

"""
    预制舱式的储能站：两排电池舱，中间是变流升压一体舱
    ---每个舱外面分成几块来测温：两条长边、舱顶、西头、东头的液冷机组；一体舱分成变流器柜、变压器、高压柜
    ---只看得到舱体外面。舱体有保温，外面不热不等于里面没事，代替不了舱里的电池管理系统
    ---发现冒烟、舱体很热以后：警戒范围多大、从哪里退出去、在哪里盯着，也在这里算
"""

SIDES = {'south': (0.0, -1.0, '南面'), 'north': (0.0, 1.0, '北面'), 'east': (1.0, 0.0, '东头'), 'west': (-1.0, 0.0, '西头')}


@dataclass
class Unit:
    id: str             # A1 到 B6 是电池舱，P1 到 P3 是一体舱
    kind: str           # cabin 电池舱，skid 变流升压一体舱
    title: str
    x: float
    y: float
    parts: list = field(default_factory=list)
    doors: list = field(default_factory=list)


@dataclass
class Part:
    """测温的一块地方"""
    id: str             # A1-south、A1-roof、A1-cooling、P1-inverter
    unit: str
    kind: str           # skin 舱体，cooling 液冷机组，inverter、transformer、switchgear 是一体舱的几部分
    side: str           # skin 分朝哪边，和别的舱同一面比
    title: str
    faces: list         # 几个面，每个是四个角 (4, 3)，从外面看逆时针


@dataclass
class Door:
    id: str             # A1-south-2：南面从西往东第 2 扇
    unit: str
    side: str
    title: str
    center: list        # 门中间，在舱体外表面上
    yaw: float          # 门朝哪边
    width: float
    height: float


@dataclass
class Stop:
    """停下来看一次：站在哪里、朝哪里、云台往下多少、看哪个舱"""
    position: list
    yaw: float
    pitch: float
    unit: str
    target: list


def wall(center, out, half, z0, z1):
    """竖着的一个面，从外面看逆时针。center 是 (x, y)，out 是朝外的方向"""
    along = (-out[1], out[0])
    a, b = [(center[0] + s * half * along[0], center[1] + s * half * along[1]) for s in (-1.0, 1.0)]
    return np.array([[*a, z0], [*b, z0], [*b, z1], [*a, z1]])


def lid(center, half, z):
    x, y, (a, b) = *center, half
    return np.array([[x - a, y - b, z], [x + a, y - b, z], [x + a, y + b, z], [x - a, y + b, z]])


class StorageSite:
    kind = 'storage'
    indoor = False
    camera = {'gimbal': True, 'front_fov': 0.873}

    def __init__(self, data):
        self.data = data
        self.name = data['name']
        self.pads = read_pads(data)
        self.patrol = {k: float(v) for k, v in data['patrol'].items()}
        self.danger = data['danger']
        self.size = [float(v) for v in data['cabin']['size']]
        self.base = float(data['cabin']['base'])
        self.units, self.parts, self.doors = {}, {}, {}
        for row in data['rows']:
            for k in range(int(row['count'])):
                self.add_cabin(f'{row["name"]}{k + 1}', float(row['first']) + k * float(row['pitch']), float(row['y']))
        for k, x in enumerate(data['skids']['x']):
            self.add_skid(f'P{k + 1}', float(x), float(data['skids']['y']))

    def add_cabin(self, name, x, y):
        (long, wide, tall), z0 = self.size, self.base
        u = self.units[name] = Unit(name, 'cabin', f'{name} 电池舱', x, y)
        half = {'south': 0.5 * long, 'north': 0.5 * long, 'west': 0.5 * wide}
        for side, h in half.items():
            ox, oy, title = SIDES[side]
            at = (x + ox * 0.5 * long, y + oy * 0.5 * wide)
            self.part(u, Part(f'{name}-{side}', name, 'skin', side, f'{u.title}{title}', [wall(at, (ox, oy), h, z0, z0 + tall)]))
        self.part(u, Part(f'{name}-roof', name, 'skin', 'roof', f'{u.title}舱顶', [lid((x, y), (0.5 * long, 0.5 * wide), z0 + tall)]))
        c = self.data['cabin']['cooling']
        deep, low = float(c['deep']), z0 + float(c['bottom'])
        self.part(u, Part(f'{name}-cooling', name, 'cooling', 'east', f'{u.title}液冷机组', [wall((x + 0.5 * long + deep, y), (1.0, 0.0), 0.5 * float(c['width']), low, low + float(c['height']))]))
        d = self.data['cabin']['doors']
        n, w, h = int(d['count']), float(d['width']), float(d['height'])
        gap = (long - n * w) / (n + 1)
        for side in ('south', 'north'):
            _, oy, title = SIDES[side]
            for k in range(n):
                at = [x - 0.5 * long + gap + 0.5 * w + k * (w + gap), y + oy * 0.5 * wide, z0 + float(d['bottom']) + 0.5 * h]
                door = Door(f'{name}-{side}-{k + 1}', name, side, f'{u.title}{title}从西往东第 {k + 1} 扇门', at, math.atan2(oy, 0.0), w, h)
                self.doors[door.id] = door
                u.doors.append(door.id)

    def add_skid(self, name, x, y):
        s, z0 = self.data['skids'], float(self.data['skids']['base'])
        u = self.units[name] = Unit(name, 'skid', f'{name} 一体舱', x, y)
        for kind, p in s['parts'].items():
            (cx, cy, cz), (a, b, c) = [float(v) for v in p['center']], [float(v) for v in p['size']]
            lo, hi = z0 + cz - 0.5 * c, z0 + cz + 0.5 * c
            faces = [wall((x + cx, y + cy + s * 0.5 * b), (0.0, s), 0.5 * a, lo, hi) for s in (-1.0, 1.0)] + [lid((x + cx, y + cy), (0.5 * a, 0.5 * b), hi)]
            self.part(u, Part(f'{name}-{kind}', name, kind, '', f'{u.title}{p["title"]}', faces))

    def part(self, unit, part):
        unit.parts.append(part.id)
        self.parts[part.id] = part

    # ---------- 形状 ----------
    def solids(self, name):
        """这个舱由哪几个长方体拼成：[(中心, 长宽高)]，对准画面、算挡没挡住用"""
        u = self.units[name]
        if u.kind == 'skid':
            z0 = float(self.data['skids']['base'])
            return [([u.x + float(p['center'][0]), u.y + float(p['center'][1]), z0 + float(p['center'][2])], [float(v) for v in p['size']]) for p in self.data['skids']['parts'].values()]
        (long, wide, tall), c = self.size, self.data['cabin']['cooling']
        deep, high = float(c['deep']), float(c['height'])
        return [([u.x, u.y, self.base + 0.5 * tall], [long, wide, tall]),
                ([u.x + 0.5 * (long + deep), u.y, self.base + float(c['bottom']) + 0.5 * high], [deep, float(c['width']), high])]

    def around(self, name, reach=26.0):
        """这个舱和旁边几个舱的长方体。旁边的也一起拿来对准：只看一个舱，顺着它挪一扇门那么远也像是对上了"""
        return [s for k in self.near(name, reach) for s in self.solids(k)]

    def roofs(self):
        """每个电池舱的舱顶中间，烟多半从这里冒出来"""
        return {k: (u.x, u.y, self.base + self.size[2]) for k, u in self.units.items() if u.kind == 'cabin'}

    def tops(self, high=0.9):
        """每台变压器顶上 high m 以内，那里有套管。返回几个长方体的八个角 [(8, 3)]"""
        s, out = self.data['skids'], []
        (cx, cy, cz), (a, b, c) = s['parts']['transformer']['center'], s['parts']['transformer']['size']
        for u in self.units.values():
            if u.kind == 'skid':
                z = float(s['base']) + float(cz) + 0.5 * float(c)
                out.append(np.array([[u.x + float(cx) + i * 0.5 * float(a), u.y + float(cy) + j * 0.5 * float(b), z + k * high] for i in (-1, 1) for j in (-1, 1) for k in (0, 1)]))
        return out

    def middle(self, name):
        u = self.units[name]
        return [u.x, u.y, 0.5 * (self.size[2] if u.kind == 'cabin' else float(self.data['skids']['size'][2])) + self.base]

    @staticmethod
    def normal(face):
        n = np.cross(face[1] - face[0], face[2] - face[1])
        return n / np.linalg.norm(n)

    def facing(self, part, eye, least=0.17):
        """这块地方有哪几个面朝着 eye，太斜的不算"""
        out = []
        for f in self.parts[part].faces:
            d = np.asarray(eye, float) - f.mean(0)
            if float(self.normal(f) @ d) > least * float(np.linalg.norm(d)):
                out.append(f)
        return out

    def seen_from(self, unit, eye):
        """从 eye 看得到这个舱的哪几块：([测温的地方], [门])"""
        u = self.units[unit]
        eye = np.asarray(eye, float)
        doors = [d for d in u.doors if (eye[1] - self.doors[d].center[1]) * math.sin(self.doors[d].yaw) > 0.17 * math.dist(eye, self.doors[d].center)]
        return [p for p in u.parts if self.facing(p, eye)], doors

    def warm_spot(self, part):
        """测温看哪里：(几个点, 往外多远 m)"""
        return [list(p) for f in self.parts[part].faces for p in f], 0.0

    def like(self, part):
        """别的舱上同样的地方，互相比温度"""
        p = self.parts[part]
        return [q.id for q in self.parts.values() if q.kind == p.kind and q.side == p.side and q.id != part]

    def titles(self):
        return {k: v.title for group in (self.units, self.parts, self.doors) for k, v in group.items()}

    # ---------- 怎么飞 ----------
    @staticmethod
    def aim(eye, target):
        """站在 eye 看 target：朝哪边，云台往下多少"""
        d = [target[k] - eye[k] for k in range(3)]
        return math.atan2(d[1], d[0]), math.atan2(-d[2], math.hypot(d[0], d[1]))

    def stops(self, unit):
        """斜对着两个角各看一眼"""
        c, out = self.middle(unit), []
        for s in (1.0, -1.0):
            eye = [c[0] + s * self.patrol['aside'], c[1] - s * self.patrol['back'], self.patrol['height']]
            out.append(Stop(eye, *self.aim(eye, c), unit, c))
        return out

    def blocked(self, eye, yaw, near=16.0):
        """从 eye 往 yaw 那边看，跟前是不是正好有一根避雷针：挡着后面，粗粗的一根灰柱子还容易看成烟"""
        for x, y, _ in self.data.get('masts', []):
            d = math.hypot(x - eye[0], y - eye[1])
            if d < near and abs(math.remainder(math.atan2(y - eye[1], x - eye[0]) - yaw, 2.0 * math.pi)) < math.radians(27.0) + 0.3 / max(d, 0.5):
                return True
        return False

    def within(self, p, margin=1.5):
        """在电子围栏里面，离边上还有 margin m。围栏外面飞不过去，派过去只会停在边上，一直等到超时"""
        f = [float(v) for v in self.data['fence']]
        return all(f[k] + margin < p[k] < f[k + 3] - margin for k in (0, 1))

    def scout(self, p, unit, world):
        """
            从 p 去远处的舱，路上先停下来往前看有没有烟，不要到了跟前才发现
            ---每隔“盯着看的距离”停一次，最后一次正好离它这么远；本来就离得近的不用停
        """
        far, height = float(self.danger['watch']['distance']), float(self.danger['watch']['height'])
        u, d, out = self.units[unit], self.distance(unit, p), []
        if d < far + 6.0:
            return out
        way = [(u.x - p[0]) / d, (u.y - p[1]) / d]
        for k in range(int((d - 6.0) // far), 0, -1):
            target = [u.x - (k - 1) * far * way[0], u.y - (k - 1) * far * way[1], self.base + self.size[2] + 1.5]
            for side in (0.0, 5.0, -5.0, 10.0, -10.0):              # 避雷针挡在前面，就往旁边挪一点
                eye = [u.x - k * far * way[0] - side * way[1], u.y - k * far * way[1] + side * way[0], height]
                look = self.aim(eye, target)
                if self.within(eye) and world.margin(eye) > 0.5 and not self.blocked(eye, look[0]):
                    out.append(Stop(eye, *look, unit, target))
                    break
        return out

    def seconds(self, unit):
        """看完一个舱大约多久"""
        a, b = self.stops(unit)
        return 14.0 + math.dist(a.position, b.position) / self.patrol['speed']

    def fleet_params(self):
        return {'pattern': 'line', 'spacing': 4.0, 'height': self.patrol['height'], 'shift_speed': 3.0}

    # ---------- 出了险情以后 ----------
    def distance(self, unit, p):
        """离这个舱的中心多远，平面上"""
        u = self.units[unit]
        return math.hypot(p[0] - u.x, p[1] - u.y)

    def near(self, unit, reach):
        """这么远以内的舱，自己也算"""
        u = self.units[unit]
        return [k for k, v in self.units.items() if math.hypot(v.x - u.x, v.y - u.y) <= reach]

    def unseen_source(self, unit, eye, yaw, toward, half=math.radians(22.0)):
        """
            站在 eye、朝着 yaw 看，烟像是 unit 冒的：它上风侧紧挨着的舱要是不在画面里，也可能是那个舱冒的、飘过来的
            ---toward 是风往哪边吹 rad，不知道就写 None，那样紧挨着的都算
        """
        u, out = self.units[unit], []
        for k in self.roofs():
            v = self.units[k]
            d = [v.x - u.x, v.y - u.y]
            if k == unit or math.hypot(*d) > 12.0:
                continue
            if toward is not None and -(d[0] * math.cos(toward) + d[1] * math.sin(toward)) < 0.25 * math.hypot(*d):
                continue
            if abs(math.remainder(math.atan2(v.y - eye[1], v.x - eye[0]) - yaw, 2.0 * math.pi)) > half:
                out.append(k)
        return out

    def way_out(self, units, p, toward, reach, world=None):
        """
            在 p 的一架怎么退到 reach 以外：一条直线退出去，不往舱跟前凑，不往下风侧退，路上不能有避雷针、灯杆
            ---units 是出事的舱，看不准是哪一个的时候有好几个，离每一个都要这么远
            ---toward 是风往哪边吹 rad，不知道就写 None
        """
        c = [(self.units[u].x, self.units[u].y) for u in units]
        r0 = [math.hypot(p[0] - x, p[1] - y) for x, y in c]
        if min(r0) >= reach:
            return [float(v) for v in p]
        best = None
        for x, y in c:
            for k in range(72):
                a = 2.0 * math.pi * k / 72
                q = [x + reach * math.cos(a), y + reach * math.sin(a)]
                if any(math.hypot(q[0] - i, q[1] - j) < reach - 1e-6 for i, j in c):
                    continue
                d = [q[0] - p[0], q[1] - p[1]]
                long = max(1e-6, math.hypot(*d))
                cost = long
                for (i, j), r in zip(c, r0):
                    t = max(0.0, min(1.0, ((i - p[0]) * d[0] + (j - p[1]) * d[1]) / long ** 2))
                    cost += 6.0 * max(0.0, min(r, reach) - math.hypot(p[0] + t * d[0] - i, p[1] + t * d[1] - j))
                if toward is not None:
                    cost += 40.0 * max(0.0, math.cos(a - toward) - 0.5)     # 正下风侧左右 60 度以内
                if not self.within(q, 2.0):
                    cost += 60.0
                if world is not None and best is not None and cost >= best[0]:
                    continue
                if world is not None:                                       # 路上离障碍物太近，就要绕、要减速，退得慢
                    tight = min(world.margin([p[0] + s * d[0], p[1] + s * d[1], p[2]]) for s in [i / 12.0 for i in range(13)])
                    cost += 30.0 * max(0.0, 1.0 - tight)
                if best is None or cost < best[0]:
                    best = (cost, q)
        return [*best[1], float(p[2])]

    def watch_point(self, units, toward, world, first=None, skip=()):
        """
            在哪里盯着：上风侧，别的舱挡住的少。toward 是风往哪边吹 rad，不知道就写 None
            ---units 是出事的舱，看不准是哪一个的时候有好几个：对着它们中间看，离每一个都够远
            ---first 是先盯着看的地方：再找一个地方，从舱那里看过去和它差 40 到 75 度。换个方向看，才分得清是前后哪个舱在冒烟。
               围栏、避雷针挡着，这中间一个能去的地方都没有，才放宽到 110 度
            ---skip 是试过、飞不到的地方
        """
        middle = [self.middle(u) for u in units]
        c = [sum(m[k] for m in middle) / len(middle) for k in range(3)]
        far, height = float(self.danger['watch']['distance']), float(self.danger['watch']['height'])

        def away(a):
            """从中间往 a 那边走多远，离每一个舱才都有 far"""
            along = [(m[0] - c[0]) * math.cos(a) + (m[1] - c[1]) * math.sin(a) for m in middle]
            return max(v + math.sqrt(max(0.0, far ** 2 - math.dist(c, m) ** 2 + v ** 2)) for v, m in zip(along, middle))
        for widest in (1.32, 1.92):
            best = None
            for k in range(36):
                a = 2.0 * math.pi * k / 36
                eye = [c[0] + away(a) * math.cos(a), c[1] + away(a) * math.sin(a), height]
                if not self.within(eye) or world.margin(eye) < 0.5 or self.blocked(eye, a + math.pi) or any(math.dist(eye, q) < 8.0 for q in skip):
                    continue
                if first is not None and not 0.69 < abs(math.remainder(a - math.atan2(first[1] - c[1], first[0] - c[0]), 2.0 * math.pi)) < widest:
                    continue
                up = 1.0 if toward is None else -math.cos(a - toward)       # 正上风是 1，正下风是 -1
                if up < 0.3:
                    continue
                score = up + 1.5 * sum(self.visible(u, eye) for u in units) / len(units)
                if best is None or score > best[0]:
                    best = (score, eye)
            if best is not None:
                return Stop(best[1], *self.aim(best[1], c), units[0], c)
            if first is None:
                break
        return None

    def visible(self, unit, eye):
        """从 eye 看这个舱，朝着这边的几个面有多大一部分没有被别的舱挡住"""
        eye, open_, total = np.asarray(eye, float), 0, 0
        others = [s for k in self.units if k != unit for s in self.solids(k)]
        for part in self.units[unit].parts:
            for f in self.facing(part, eye, 0.05):
                for a in (0.1, 0.5, 0.9):
                    for b in (0.15, 0.5, 0.85):
                        p = f[0] + a * (f[1] - f[0]) + b * (f[3] - f[0])
                        total += 1
                        open_ += not any(crosses(eye, p, *s) for s in others)
        return open_ / max(1, total)

    def with_danger(self, units, world):
        """加上警戒范围的障碍物地图：每个出事的舱一根很高的柱子，谁也不能进去，也不能从上面过"""
        away = float(self.danger['away'])
        world.weave = True              # 绕着走，不从上面翻
        for unit in units:
            u = self.units[unit]
            world.capsule([u.x, u.y, -20.0], [u.x, u.y, float(self.data['fence'][5]) + 20.0], away, 0.5, f'警戒范围 {unit}')
        return world

    # ---------- 障碍物 ----------
    def map(self):
        m = WorldMap(indoor=False, fence=self.data['fence'])
        cabin, other = float(self.data['keep']['cabin']), float(self.data['keep']['other'])
        for u in self.units.values():
            size = self.size if u.kind == 'cabin' else [float(v) for v in self.data['skids']['size']]
            m.box([u.x, u.y, 0.5 * (size[2] + self.base)], [0.5 * size[0] + 0.2, 0.5 * size[1] + 0.1, 0.5 * (size[2] + self.base)], 0.0, cabin, u.id)
        for b in self.data.get('boxes', []):
            size = [float(v) for v in b['size']]
            m.box([*[float(v) for v in b['position']], 0.5 * size[2]], [0.5 * v for v in size], 0.0, other, b['name'])
        for k in self.data.get('masts', []):
            m.capsule([float(k[0]), float(k[1]), 0.0], [float(k[0]), float(k[1]), float(k[2])], 0.25, other, '避雷针')
        return m


def crosses(a, b, center, size):
    """a 到 b 的线段穿不穿过这个长方体"""
    lo, hi = np.asarray(center, float) - 0.5 * np.asarray(size, float), np.asarray(center, float) + 0.5 * np.asarray(size, float)
    d, t0, t1 = b - a, 0.0, 1.0
    for k in range(3):
        if abs(d[k]) < 1e-9:
            if not lo[k] < a[k] < hi[k]:
                return False
            continue
        p, q = sorted(((lo[k] - a[k]) / d[k], (hi[k] - a[k]) / d[k]))
        t0, t1 = max(t0, p), min(t1, q)
    return t0 < t1 - 1e-6
