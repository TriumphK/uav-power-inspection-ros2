import math
from dataclasses import dataclass, field

import numpy as np

from uav_sites.site import WorldMap, read_pads

PHASES = 'ABC'
NORTH = math.pi / 2.0


@dataclass
class Device:
    """一组设备，三相。编号例如 1313 刀闸、131 开关、TA131 流变、F131 避雷器、T1 主变"""
    id: str
    kind: str           # arrester、switch、ct、breaker、transformer
    bay: str
    title: str
    x: float            # 中间那一相
    y: float
    face: float         # 表、操作机构朝哪边 rad，也就是从哪边看


@dataclass
class Meter:
    """一块表。编号例如 131-sf6、F131-A-leak、T1-oil"""
    id: str
    title: str
    kind: str           # 站点配置 meters 里的哪一种
    device: str
    phase: str          # 没有分相的是空的
    center: list
    yaw: float          # 表盘朝哪边 rad
    tilt: float         # 表盘往上仰多少 rad


@dataclass
class Joint:
    """要测温的一处接头。编号例如 1313-A，刀闸看刀口，别的看接线的头"""
    id: str
    title: str
    device: str
    phase: str
    center: list
    reach: float        # 往外多远都算这一处 m
    kind: str           # joint 接头、刀口，bushing 套管柱头，判据不一样


@dataclass
class Stop:
    """停下来看一次：站在哪里，朝哪边，云台往下多少，看什么。zoom 是用长焦"""
    position: list
    yaw: float
    pitch: float
    items: list
    tasks: list
    target: list        # 看着哪一点
    zoom: bool = False


@dataclass
class Bay:
    name: str
    title: str
    kind: str
    x: float
    breaker: str
    devices: list = field(default_factory=list)


class YardSite:
    """
        一座敞开式变电站：设备在哪里、表在哪里、该是什么状态，都由配置算出来
        ---stops() 是一个间隔要停下来看的点：看一排设备用广角和红外，看一块表用长焦
        ---一直飞在带电的设备上面，斜着往下看，不钻到设备中间去
    """

    kind = 'yard'
    indoor = False
    camera = {'gimbal': True, 'front_fov': 0.873, 'zoom_fov': 0.12}     # 云台上多装一个长焦，看表用

    def __init__(self, data):
        self.name = data['name']
        self.data = data
        self.gap = float(data['phase_gap'])
        self.heights = {k: float(v) for k, v in data['height'].items()}
        self.span = float(data['switch']['span'])
        self.porcelain = {k: [[float(x) for x in v] for v in rows] for k, rows in data['porcelain'].items()}      # 瓷柱：[从多高, 到多高, 半径]
        self.patrol = {k: float(v) for k, v in data['patrol'].items()}
        self.scales = data['meters']
        self.bus = data['bus']
        self.gantry = data['gantry']
        self.tank = [float(v) for v in data['transformer']['size']]
        self.tank_bottom, self.pillow = float(data['transformer']['bottom']), float(data['transformer']['pillow'])
        self.pads = read_pads(data)
        self.bays, self.devices, self.meters, self.joints = {}, {}, {}, {}
        self.lines = None               # 导线，open_view 第一次用到时才算
        number = 0
        for b in data['bays']:
            bay = Bay(str(b['name']), b['title'], b['kind'], float(b['x']), b['breaker'])
            self.bays[bay.name] = bay
            wrong = {str(k) for k in b.get('open', [])}
            for row, y in data['rows'][bay.kind].items():
                kind = row.rstrip('0123456789')
                name = {'switch': bay.name + row[-1], 'breaker': bay.name, 'ct': 'TA' + bay.name, 'arrester': 'F' + bay.name}.get(kind)
                title = {'switch': f'{bay.name}{row[-1]} 刀闸', 'breaker': f'{bay.name} 开关', 'ct': f'{bay.name} 流变', 'arrester': f'{bay.name} 避雷器'}.get(kind)
                if kind == 'transformer':
                    number += 1
                    name, title = f'T{number}', bay.title
                self.add(bay, Device(name, kind, bay.name, title, bay.x, float(y), NORTH))       # 都从 y 大的那一边看
            self.expected = getattr(self, 'expected', {})
            for d in bay.devices:
                if self.devices[d].kind == 'switch':
                    self.expected[d] = 'open' if d in wrong else 'closed'
                if self.devices[d].kind == 'breaker':
                    self.expected[d] = bay.breaker

    def add(self, bay, d):
        """一组设备，连着它的接头、表"""
        bay.devices.append(d.id)
        self.devices[d.id] = d
        lean = math.radians(30.0)           # 表盘斜着朝上
        for k, phase in enumerate(PHASES):
            x = d.x + (k - 1) * self.gap
            if d.kind == 'arrester':
                m = f'{d.id}-{phase}-leak'
                self.meters[m] = Meter(m, f'{d.title} {phase} 相泄漏电流', 'leak', d.id, phase, [x, d.y + 0.24, 1.75], d.face, lean)
                continue
            if d.kind == 'transformer':
                x = d.x + (k - 1) * float(self.data['transformer']['bushing'])
                center, reach, kind = [x, d.y - 0.5 * self.tank[1] + 0.55, self.heights['bushing']], 0.36, 'bushing'
            else:
                center, reach, kind = [x, d.y, self.heights[d.kind]], 0.42, 'joint'
            j = f'{d.id}-{phase}'
            self.joints[j] = Joint(j, f'{d.title} {phase} 相' + {'switch': '刀口', 'transformer': '高压套管'}.get(d.kind, '接头'), d.id, phase, center, reach, kind)
        if d.kind == 'breaker':
            m = f'{d.id}-sf6'
            self.meters[m] = Meter(m, f'{d.title} SF6 压力', 'sf6', d.id, '', [d.x + 0.5 * self.gap, d.y + 0.36, 1.70], d.face, lean)
        if d.kind == 'transformer':
            side = -1.0 if d.x < 0.5 * sum(float(v) for v in self.bus['x']) else 1.0        # 表装在靠围墙的那一侧，那边没有带电的
            yaw = math.pi if side < 0 else 0.0
            x = d.x + side * (0.5 * self.tank[0] + 0.02)
            self.meters[f'{d.id}-oil'] = Meter(f'{d.id}-oil', f'{d.title}油温', 'oil', d.id, '', [x, d.y - 0.3, 1.9], yaw, 0.0)
            self.meters[f'{d.id}-level'] = Meter(f'{d.id}-level', f'{d.title}油位', 'level', d.id, '', [d.x + side * (0.5 * self.tank[0] - 0.9), d.y + 1.2, self.tank_bottom + self.tank[2] + self.pillow], yaw, 0.0)

    # ---------- 设备 ----------
    def phase_x(self, device, phase):
        return self.devices[device].x + (PHASES.index(phase) - 1) * self.gap

    def warm_spot(self, joint_id):
        """测温看哪里：(中心, 往外多远 m)"""
        j = self.joints[joint_id]
        return [j.center], j.reach

    def columns(self, items):
        """这几处接头所在的瓷柱：[(顶, 底, 半径)]，对准画面用"""
        out = []
        for i in items:
            j = self.joints[i]
            kind = self.devices[j.device].kind
            for s in (-0.5, 0.5) if kind == 'switch' else (0.0,):
                for z0, z1, r in self.porcelain[kind]:
                    out.append(([j.center[0], j.center[1] + s * self.span, z1], [j.center[0], j.center[1] + s * self.span, z0], r))
        return out

    def three(self, joint_id):
        """同一组的另外两相"""
        j = self.joints[joint_id]
        return [f'{j.device}-{p}' for p in PHASES if p != j.phase]

    def lamp(self, breaker):
        """开关的分合指示牌在哪里：和压力表并排，隔 0.3 m"""
        c = self.meters[f'{breaker}-sf6'].center
        return [c[0] - 0.30, c[1], c[2]]

    def titles(self):
        out = {b.name: f'{b.title}间隔' if b.kind == 'line' else b.title + '间隔' for b in self.bays.values()}
        for d in self.devices.values():
            out.setdefault(d.id, d.title)
        out.update({j.id: j.title for j in self.joints.values()})
        out.update({m.id: m.title for m in self.meters.values()})
        for d in self.devices.values():
            if d.kind == 'switch':
                out.update({f'{d.id}-{p}': f'{d.title} {p} 相' for p in PHASES})
        return out

    # ---------- 怎么飞 ----------
    def aim(self, eye, target):
        """站在 eye 看 target：朝哪边，云台往下多少"""
        d = [target[k] - eye[k] for k in range(3)]
        return math.atan2(d[1], d[0]), math.atan2(-d[2], math.hypot(d[0], d[1]))

    def stops(self, bay_name):
        """一个间隔要看的点，按从进线往主变的顺序"""
        out, bay = [], self.bays[bay_name]
        z, back, aside = self.patrol['height'], self.patrol['back'], self.patrol['aside']
        for name in bay.devices:
            d = self.devices[name]
            joints = [j for j in self.joints.values() if j.device == name]
            meters = [m for m in self.meters.values() if m.device == name]
            if d.kind == 'transformer':
                # 套管在前面，从前面看。要飞低一点、平一点看过去：套管头后面是空的才行，热热的油箱盖、油枕挡在后面会当成套管头发热
                eye = [d.x, joints[1].center[1] - back - 0.6, self.heights['bushing'] + 1.8]
                yaw, pitch = self.aim(eye, joints[1].center)
                out.append(Stop(eye, yaw, pitch, [j.id for j in joints], ['temperature'], joints[1].center))
                for m in meters:            # 表在侧面，绕到侧面看
                    eye = [m.center[0] + 5.2 * math.cos(m.yaw), m.center[1], max(7.0, m.center[2] + 2.5)]
                    out.append(Stop(eye, *self.aim(eye, m.center), [m.id], ['meter'], m.center, True))       # 侧面没有带电的，可以近一些
                continue
            eye = [d.x + aside, d.y + back, z]
            if joints:
                target = [d.x, d.y, self.heights[d.kind]]
                out.append(Stop(eye, *self.aim(eye, target), [j.id for j in joints], ['temperature', 'switch'] if d.kind == 'switch' else ['temperature'], target))
            for m in meters:                # 开关的指示牌就在压力表旁边，一起看
                p = self.open_view(eye, m.center)
                out.append(Stop(p, *self.aim(p, m.center), [m.id], ['meter', 'lamp'] if m.kind == 'sf6' else ['meter'], m.center, True))
        return out

    def open_view(self, eye, target, least=0.6):
        """从 eye 附近挑一个地方看 target，让视线离导线 least m 以上：无人机的位置会差一点，导线挡在表前面就读不出来了。能少挪就少挪"""
        if self.lines is None:
            self.lines = np.array(self.wires(), float)
        t, best = np.linspace(0.0, 0.95, 60)[:, None, None], None
        a, b = self.lines[:, 0], self.lines[:, 1]
        along = b - a
        for step in (0.0, 1.1, -1.1, 2.2, -2.2, 3.3, -3.3):
            p = np.array([eye[0] + step, eye[1], eye[2]])
            line = p + t * (np.array(target) - p)                       # 视线上的一串点，到每一段导线有多远
            k = np.clip(((line - a) * along).sum(2) / (along * along).sum(1), 0.0, 1.0)
            gap = float(np.linalg.norm(line - a - k[..., None] * along, axis=2).min())
            if best is None or gap > best[0] + 1e-6:
                best = (gap, p.tolist())
            if gap >= least:
                return p.tolist()
        return best[1]

    def elsewhere(self, stop, step=None):
        """换个地方再看一次：站到另一边去；step 是往旁边挪多少 m"""
        x, y, z = stop.position
        if abs(y - stop.target[1]) < abs(x - stop.target[0]):       # 从侧面看的（主变的表），前后挪
            eye = [x, y + (step or 0.8), z]
        else:
            off = x - stop.target[0]
            eye = [x + (step if step is not None else -2.0 * off if abs(off) > 0.3 else 1.6), y, z]
        return Stop(eye, *self.aim(eye, stop.target), stop.items, stop.tasks, stop.target, stop.zoom)

    def seconds(self, bay_name):
        """看完一个间隔大约多久"""
        stops = self.stops(bay_name)
        way = sum(math.dist(a.position, b.position) for a, b in zip(stops, stops[1:]))
        return 8.0 * len(stops) + way / self.patrol['speed']

    def fleet_params(self):
        return {'pattern': 'line', 'spacing': 4.0, 'height': self.patrol['height'], 'shift_speed': 2.5}

    # ---------- 该是多少 ----------
    def level_at(self, oil):
        """油温是这么多时，油位应该在几格"""
        k = self.data['level']
        return float(k['at20']) + float(k['per_degree']) * (oil - 20.0)

    def leak_at_first(self, meter_id):
        """这一相避雷器投运时的泄漏电流"""
        m = self.meters[meter_id]
        return float(self.data['leak'][m.device][PHASES.index(m.phase)])

    # ---------- 障碍物 ----------
    def wires(self):
        """带电的导线：一段一段的 (a, b)。同一相的设备从前到后连起来，再接到母线上"""
        out = []
        y0, z0 = float(self.bus['y']), float(self.bus['z'])
        for bay in self.bays.values():
            for k, phase in enumerate(PHASES):
                x = bay.x + (k - 1) * self.gap
                bus = [x, y0 + (k - 1) * self.gap, z0]
                points = []
                for name in bay.devices:
                    d = self.devices[name]
                    if d.kind == 'transformer':
                        points.append(self.joints[f'{name}-{phase}'].center)
                    elif d.kind == 'switch':
                        points += [[x, d.y - 0.5 * self.span, self.heights['switch']], [x, d.y + 0.5 * self.span, self.heights['switch']]]
                    else:
                        points.append([x, d.y, self.heights[d.kind]])
                if bay.kind == 'line':
                    top = [x, float(self.gantry['y']), float(self.gantry['height']) - 0.8]
                    points = [[x, top[1] - 12.0, top[2] + 0.3], top, *points, bus]
                else:
                    points = [bus, *points]
                out += [(a, b) for a, b in zip(points, points[1:]) if not (abs(a[2] - b[2]) < 1e-6 and abs(a[2] - self.heights['switch']) < 1e-6 and abs(math.dist(a, b) - self.span) < 1e-6)]
        return out

    def map(self):
        m = WorldMap(indoor=False, fence=self.data['fence'])
        live, frame = float(self.data['keep']['live']), float(self.data['keep']['frame'])
        y0, z0 = float(self.bus['y']), float(self.bus['z'])
        for k in range(3):
            y = y0 + (k - 1) * self.gap
            m.capsule([float(self.bus['x'][0]), y, z0], [float(self.bus['x'][1]), y, z0], 0.06, live, f'母线 {PHASES[k]}')
        for a, b in self.wires():
            m.capsule(a, b, 0.02, live, '引线')
        for d in self.devices.values():
            if d.kind == 'transformer':
                c = [d.x, d.y, self.tank_bottom + 0.5 * self.tank[2]]
                m.box(c, [0.5 * self.tank[0] + 0.8, 0.5 * self.tank[1] + 0.8, 0.5 * self.tank[2] + 0.4], 0.0, frame, d.id)
                for p in PHASES:
                    top = self.joints[f'{d.id}-{p}'].center
                    m.capsule([top[0], top[1], c[2]], top, 0.15, live, f'{d.id} 套管 {p}')
                continue
            for p in PHASES:
                x = self.phase_x(d.id, p)
                m.capsule([x, d.y, 0.0], [x, d.y, self.heights[d.kind]], 0.5 * self.span if d.kind == 'switch' else 0.25, live, f'{d.id} {p}')
        h, half, y = float(self.gantry['height']), float(self.gantry['half']), float(self.gantry['y'])
        for bay in self.bays.values():
            if bay.kind == 'line':
                for s in (-1.0, 1.0):
                    m.capsule([bay.x + s * half, y, 0.0], [bay.x + s * half, y, h + 1.5], 0.3, frame, f'{bay.name} 构架')
                m.capsule([bay.x - half, y, h], [bay.x + half, y, h], 0.3, frame, f'{bay.name} 构架梁')
        for b in self.data.get('boxes', []):
            size = [float(v) for v in b['size']]
            m.box([*[float(v) for v in b['position']], 0.5 * size[2]], [0.5 * v for v in size], 0.0, frame, b['name'])
        for k in self.data.get('masts', []):
            m.capsule([float(k[0]), float(k[1]), 0.0], [float(k[0]), float(k[1]), float(k[2])], 0.25, frame, '避雷针')
        return m
