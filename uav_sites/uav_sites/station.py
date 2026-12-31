import math
from dataclasses import dataclass, field

from uav_sites.panels import PANELS
from uav_sites.site import WorldMap, read_pads

# 柜面朝哪边
FACING = {'south': -math.pi / 2.0, 'north': math.pi / 2.0, 'east': 0.0, 'west': math.pi}


@dataclass
class Cabinet:
    id: str
    title: str
    tag: int                # 柜面上标识牌的编号，从 1 开始，全站不重复
    room: str
    center: list
    size: list              # 宽、深、高
    yaw: float              # 柜面的朝向 rad
    panel: str = 'switch'   # 柜面样子：switch、relay 有指示灯，见 panels.py；rack 电池架，louver 百叶
    normal: dict = field(default_factory=dict)      # 应该是什么状态

    @property
    def front(self):
        """柜面中心，离地是柜高的一半"""
        d = 0.5 * self.size[1]
        return [self.center[0] + d * math.cos(self.yaw), self.center[1] + d * math.sin(self.yaw), self.center[2]]

    def on_front(self, x, z):
        """柜面上一点在 map 里的位置。x 是站在前面看，离中线往右多远；z 是离地多高"""
        f = self.front
        return [f[0] - x * math.sin(self.yaw), f[1] + x * math.cos(self.yaw), z]


@dataclass
class Room:
    name: str
    title: str
    area: list              # x0, y0, x1, y1
    door: list              # 门中间
    door_width: float
    door_side: str
    tasks: list
    cabinets: list = field(default_factory=list)

    def contains(self, x, y):
        return self.area[0] <= x <= self.area[2] and self.area[1] <= y <= self.area[3]


class StationSite:
    """
        一层供电小室：墙、门、柜子的位置都由配置算出来
        ---map() 给避碰和规划用，views() 是每个房间要停下来看的点
    """

    kind = 'station'
    indoor = True
    camera = {'gimbal': False, 'front_fov': 0.873}      # 前面的相机要不要云台，看多宽 rad

    def __init__(self, data):
        self.name = data['name']
        self.data = data
        self.height = float(data['flight_height'])
        self.ceiling = float(data['ceiling'])
        self.wall = float(data['wall'])
        self.keep = float(data['keep'])
        self.view_distance = float(data['view_distance'])
        self.pads = read_pads(data)
        self.rooms = []
        tag = 1
        for r in data['rooms']:
            area = [float(v) for v in r['area']]
            side = r['door']['side']
            at = float(r['door']['at'])
            y = area[1] if side == 'south' else area[3]
            room = Room(r['name'], r['title'], area, [at, y], float(r['door']['width']), side, list(r['tasks']))
            c = r.get('cabinets')
            if c:
                w, d, h = [float(v) for v in c['size']]
                gap = float(c.get('gap', 0.0))
                for i in range(int(c['count'])):
                    name, panel = f"{c['prefix']}{i + 1:02d}", c.get('panel', 'switch')
                    normal = dict(PANELS[panel].normal, **data.get('normal', {}).get(name, {})) if panel in PANELS else {}
                    room.cabinets.append(Cabinet(
                        id=name, title=f"{r['title']} {name} {c['title']}", tag=tag, room=r['name'],
                        center=[float(c['from'][0]) + i * (w + gap), float(c['from'][1]), 0.5 * h],
                        size=[w, d, h], yaw=FACING[c['facing']], panel=panel, normal=normal))
                    tag += 1
            self.rooms.append(room)

    def room(self, name):
        return next(r for r in self.rooms if r.name == name)

    def cabinets(self):
        return [c for r in self.rooms for c in r.cabinets]

    def cabinet(self, cabinet_id):
        return next(c for c in self.cabinets() if c.id == cabinet_id)

    def warm_spot(self, cabinet_id):
        """测温看哪里：(几个点, 往外多远 m)，这里是整个柜面"""
        c = self.cabinet(cabinet_id)
        w = 0.47 * c.size[0]
        return [c.on_front(sx, sz) for sx in (-w, w) for sz in (0.05, c.size[2] - 0.03)], 0.0

    def room_at(self, x, y):
        for r in self.rooms:
            if r.contains(x, y):
                return r
        return None

    def walls(self):
        """墙，拆成一段一段的长方体：(中心, 半长宽高, 名字)"""
        h, w = 0.5 * self.ceiling, 0.5 * self.wall
        lines = {}      # 水平墙、竖直墙分别按位置归到一起，公用的墙只留一道

        def add(kind, at, a, b):
            lines.setdefault((kind, round(at, 3)), []).append([a, b])

        cx0, cy0, cx1, cy1 = [float(v) for v in self.data['corridor']['area']]
        hx0, hy0, hx1, hy1 = [float(v) for v in self.data['hall']['area']]
        for r in self.rooms:
            x0, y0, x1, y1 = r.area
            add('v', x0, y0, y1)
            add('v', x1, y0, y1)
            add('h', y0, x0, x1)
            add('h', y1, x0, x1)
        add('v', cx1, cy0, cy1)                 # 走廊尽头
        add('v', hx0, hy0, hy1)                 # 门厅外墙
        add('h', hy0, hx0, hx1)
        add('h', hy1, hx0, hx1)
        add('v', hx1, hy0, cy0)
        add('v', hx1, cy1, hy1)
        doors = [(('h', round(r.door[1], 3)), r.door[0] - 0.5 * r.door_width, r.door[0] + 0.5 * r.door_width) for r in self.rooms]
        out = []
        for (kind, at), spans in sorted(lines.items()):
            merged = []
            for a, b in sorted(spans):
                if merged and a <= merged[-1][1] + 1e-6:
                    merged[-1][1] = max(merged[-1][1], b)
                else:
                    merged.append([a, b])
            for key, d0, d1 in doors:           # 门洞
                if key != (kind, at):
                    continue
                cut = []
                for a, b in merged:
                    cut += [[a, min(b, d0)], [max(a, d1), b]] if a < d1 and b > d0 else [[a, b]]
                merged = [s for s in cut if s[1] - s[0] > 1e-3]
            for a, b in merged:
                mid, half = 0.5 * (a + b), 0.5 * (b - a) + w
                if kind == 'h':
                    out.append(([mid, at, h], [half, w, h], f'墙 y={at:g}'))
                else:
                    out.append(([at, mid, h], [w, half, h], f'墙 x={at:g}'))
        # 门洞两边不加厚，门宽才准
        fixed = []
        for center, half, name in out:
            for _, d0, d1 in [d for d in doors if name == f'墙 y={d[0][1]:g}']:
                if abs(center[0] + half[0] - w - d0) < 1e-6:
                    half[0] -= 0.5 * w
                    center[0] -= 0.5 * w
                if abs(center[0] - half[0] + w - d1) < 1e-6:
                    half[0] -= 0.5 * w
                    center[0] += 0.5 * w
            fixed.append((center, half, name))
        return fixed

    def map(self):
        m = WorldMap(indoor=True, fence=self.data['fence'], ceiling=self.ceiling)
        for center, half, name in self.walls():
            m.box(center, half, 0.0, self.keep, name)
        for c in self.cabinets():
            # 朝南北的柜子，宽是 x 方向
            m.box(c.center, [0.5 * c.size[1], 0.5 * c.size[0], 0.5 * c.size[2]], c.yaw, self.keep, c.id)
        return m

    def views(self, room):
        """
            一个房间要停下来看的点：[{'position', 'yaw', 'cabinets'}]
            ---每个点正对着相邻的两台柜子，离柜面 view_distance；没有柜子的房间就在门里看一眼
        """
        out = []
        rows = room.cabinets
        per = 1 if rows and rows[0].size[0] > 1.0 else 2
        for i in range(0, len(rows), per):
            group = rows[i:i + per]
            x = sum(c.front[0] for c in group) / len(group)
            y = sum(c.front[1] for c in group) / len(group)
            yaw = group[0].yaw
            out.append({'position': [x + self.view_distance * math.cos(yaw), y + self.view_distance * math.sin(yaw), self.height],
                        'yaw': math.atan2(-math.sin(yaw), -math.cos(yaw)), 'cabinets': [c.id for c in group]})
        if not out:
            x, y = 0.5 * (room.area[0] + room.area[2]), 0.5 * (room.area[1] + room.area[3])
            out.append({'position': [x, y, self.height], 'yaw': 0.0, 'cabinets': []})
        return out

    def look_around(self, room):
        """看有没有人：站在门里面，左右各看一眼，把整个房间都看到"""
        inward = 1.0 if room.door_side == 'south' else -1.0
        x, y = room.door[0], room.door[1] + inward * 0.9
        base = inward * math.pi / 2.0
        return [{'position': [x, y, self.height], 'yaw': base + a} for a in (0.75, -0.75)]

    def fleet_params(self):
        """编队管理的参数：室内飞得低、靠得近、走得慢"""
        return {'height': self.height, 'spacing': 1.2, 'speed': 0.8, 'shift_speed': 0.6, 'tail': 1.0}
