import math
from dataclasses import dataclass

from uav_sites.site import WorldMap, read_pads

SIDES = {'L': 1.0, 'R': -1.0}     # 顺着线路往前看，左、右
SIDE_NAMES = {'L': '左', 'R': '右'}
LEVEL_NAMES = ['下', '中', '上']


def disc_places(string):
    """每一片的中心离挂点多远，从上往下；和片距。string 是站点配置里的那一段"""
    length, discs, fitting = float(string['length']), int(string['discs']), float(string.get('fitting', 0.18))
    pitch = (length - 2.0 * fitting) / discs
    return [fitting + pitch * (i + 0.5) for i in range(discs)], pitch


@dataclass
class Tower:
    name: str
    x: float
    y: float
    yaw: float      # 线路在这里的走向 rad


@dataclass
class StringPoint:
    """一串绝缘子。id 例如 T2-L1：T2 塔左边从下往上第 2 层（从 0 数）"""
    id: str
    title: str
    tower: str
    side: str
    level: int
    top: list       # 挂在横担上的点
    bottom: list    # 挂导线的点

    @property
    def middle(self):
        return [0.5 * (a + b) for a, b in zip(self.top, self.bottom)]


class LineSite:
    """
        一段线路：杆塔、绝缘子串、导线的位置都由配置算出来
        ---map() 给避碰和规划用，inspection_stops() 给编队巡线用
    """

    kind = 'line'
    indoor = False
    camera = {'gimbal': False, 'front_fov': 0.873}      # 前面的相机要不要云台，看多宽 rad

    def __init__(self, data):
        self.name = data['name']
        self.data = data
        self.tower_shape = data['tower']
        self.arms = data['tower']['arms']
        self.string_length = float(data['string']['length'])
        self.keep_live = float(data['keep']['live'])
        self.keep_tower = float(data['keep']['tower'])
        self.standoff = float(data['standoff'])
        self.stop_before = float(data.get('stop_before', 0.0))
        self.closeup = float(data['closeup'])
        self.sag = float(data['conductor']['sag'])
        self.towers = [Tower(t['name'], float(t['position'][0]), float(t['position'][1]), math.radians(float(t['yaw'])))
                       for t in data['towers']]
        self.pads = read_pads(data)
        self.strings = []
        for t in self.towers:
            for level, arm in enumerate(self.arms):
                for side, sign in SIDES.items():
                    x, y = self.at(t, 0.0, sign * arm['half'])
                    level_name = LEVEL_NAMES[level] if len(self.arms) == 3 else f'{level + 1} 层'
                    self.strings.append(StringPoint(
                        id=f'{t.name}-{side}{level}', title=f'{t.name} 塔{SIDE_NAMES[side]}侧{level_name}相',
                        tower=t.name, side=side, level=level,
                        top=[x, y, float(arm['z'])], bottom=[x, y, float(arm['z']) - self.string_length]))

    @staticmethod
    def at(tower, forward, left):
        c, s = math.cos(tower.yaw), math.sin(tower.yaw)
        return tower.x + c * forward - s * left, tower.y + s * forward + c * left

    def string(self, string_id):
        return next(s for s in self.strings if s.id == string_id)

    def discs(self, string_id):
        """一串有几片，第一片、最后一片的中心在哪里"""
        x, y, z = self.string(string_id).top
        places, _ = disc_places(self.data['string'])
        return len(places), [x, y, z - places[0]], [x, y, z - places[-1]]

    def warm_spot(self, string_id):
        """测温看哪里：(几个点, 往外多远 m)，这里是线夹"""
        x, y, z = self.string(string_id).bottom
        return [[x, y, z - 0.12], [x, y, z + 0.08]], 0.32

    def spans(self):
        """每一档每一相导线两头的挂点；level 为 -1 的是塔顶的两根地线"""
        out = []
        for a, b in zip(self.towers, self.towers[1:]):
            for side, sign in SIDES.items():
                for level in range(len(self.arms)):
                    out.append((f'{a.name}{b.name}-{side}{level}', self.string(f'{a.name}-{side}{level}').bottom,
                                self.string(f'{b.name}-{side}{level}').bottom))
                h = float(self.tower_shape['height'])
                out.append((f'{a.name}{b.name}-{side}g', [*self.at(a, 0.0, 1.2 * sign), h], [*self.at(b, 0.0, 1.2 * sign), h]))
        return out

    def curve(self, a, b, n=12):
        """导线按抛物线下垂，返回 n + 1 个点"""
        points = []
        for i in range(n + 1):
            t = i / n
            points.append([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t,
                           a[2] + (b[2] - a[2]) * t - 4.0 * self.sag * t * (1.0 - t)])
        return points

    def map(self):
        m = WorldMap(indoor=False, fence=self.data['fence'])
        h = float(self.tower_shape['height'])
        for t in self.towers:
            m.capsule([t.x, t.y, 0.0], [t.x, t.y, h], 0.5 * float(self.tower_shape['width']), self.keep_tower, t.name)
            for level, arm in enumerate(self.arms):
                a, b = self.at(t, 0.0, float(arm['half'])), self.at(t, 0.0, -float(arm['half']))
                m.capsule([*a, float(arm['z'])], [*b, float(arm['z'])], 0.4, self.keep_tower, f'{t.name} 横担 {level + 1}')
        for s in self.strings:
            m.capsule(s.top, s.bottom, 0.5 * float(self.data['string']['diameter']), self.keep_live, s.id)
        for name, a, b in self.spans():
            points = self.curve(a, b, 6)
            for p, q in zip(points, points[1:]):
                m.capsule(p, q, float(self.data['conductor']['radius']), self.keep_live, name)
        return m

    def look(self):
        """停在杆塔前面时，两侧的相机往前偏多少"""
        half = sum(float(a['half']) for a in self.arms) / len(self.arms)
        return math.atan2(self.stop_before, self.standoff - half)

    def view_of(self, string_id, distance):
        """从外侧平着看一串绝缘子：站在哪里，朝哪边。和编队经过时一样，从杆塔前面斜着看"""
        s = self.string(string_id)
        t = next(k for k in self.towers if k.name == s.tower)
        sign, a = SIDES[s.side], self.look()
        half = float(self.arms[s.level]['half'])
        x, y = self.at(t, -distance * math.sin(a), sign * (half + distance * math.cos(a)))
        return [x, y, s.middle[2]], math.atan2(s.middle[1] - y, s.middle[0] - x)

    def inspection_stops(self, uavs):
        """
            编队沿线路走，在每基塔前面停几次，每次停下时谁看哪一串
            ---返回 [(编队中心, 走向, {位置: [绝缘子]})]，位置是 L、R（一层）或者 Lu、Ld、Ru、Rd（两层）
            ---三架：左右各一架，一层一层看，每基塔停三次；五架：左右各上下两架，停两次
        """
        z = [float(a['z']) - 0.5 * self.string_length for a in self.arms]
        stops = []
        for i, t in enumerate(self.towers):
            if uavs >= 4:
                plan = []
                for k in range(0, len(z), 2):
                    high = min(k + 1, len(z) - 1)
                    low = high - 1
                    seen = {'Lu': [f'{t.name}-L{high}'], 'Ru': [f'{t.name}-R{high}']}
                    if low >= k:
                        seen.update({'Ld': [f'{t.name}-L{low}'], 'Rd': [f'{t.name}-R{low}']})
                    plan.append((0.5 * (z[high] + z[low]), seen))
            else:
                plan = [(v, {'L': [f'{t.name}-L{k}'], 'R': [f'{t.name}-R{k}']}) for k, v in enumerate(z)]
            # 一基塔从下往上，下一基从上往下，少走一点
            for height, seen in (plan if i % 2 == 0 else plan[::-1]):
                stops.append(([*self.at(t, -self.stop_before, 0.0), height], t.yaw, seen))
        return stops

    def level_gap(self):
        """两层之间隔多高，五机编队上下两架隔这么远"""
        z = [float(a['z']) for a in self.arms]
        return (z[-1] - z[0]) / max(1, len(z) - 1)

    def fleet_params(self):
        """编队管理的参数：环抱队形的尺寸跟着线路走"""
        return {'bracket.side': self.standoff, 'bracket.gap': self.level_gap(),
                'bracket.top': float(self.tower_shape['height']) + self.keep_live + 4.0, 'bracket.look': self.look()}
