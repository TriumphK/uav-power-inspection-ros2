import math

import cv2
import numpy as np

from uav_simu.shapes import Mesh
from uav_simu.world_maker import WorldMaker, box, collision, cylinder, mesh, paint, static_model, visual
from uav_sites.yard import PHASES

"""
    110 kV 敞开式变电站。设备按站点配置现算；哪里热、刀闸转到哪里、表读多少，按 config/substation_110kv_scene.yaml
"""


def sheds(m, origin, z0, z1, small=0.085, big=0.15, pitch=0.095, sides=9):
    """瓷柱，一圈一圈的伞裙，从 z0 到 z1"""
    n = max(1, int(round((z1 - z0) / pitch)))
    step, rows = (z1 - z0) / n, [(0.0, z1), (small, z1)]
    for k in range(n):
        z = z1 - k * step
        rows += [(small, z - 0.25 * step), (big, z - 0.75 * step), (small, z - 0.85 * step)]
    m.lathe(rows + [(small, z0), (0.0, z0)], origin, sides)


def pipe(m, origin, z0, z1, radius, sides=10):
    m.lathe([(0.0, z1), (radius, z1), (radius, z0), (0.0, z0)], origin, sides)


class YardWorld(WorldMaker):
    camera_pose = '-16 -12 20 0 0.45 0.75'
    sun = (-0.30, 0.42, -0.86)

    def build(self):
        site, scene = self.site, self.scene
        self.sky = scene.get('sky', self.sky)
        self.ambient = float(scene['ambient'])
        self.steel, self.gray = paint([0.64, 0.66, 0.68], 0.35), paint([0.72, 0.74, 0.74], 0.25)
        self.alloy, self.brown = paint([0.80, 0.81, 0.82], 0.6), paint([0.40, 0.21, 0.14], 0.55)
        self.add_ground([1, 1, 1], 24.0, self.save_image('grass.png', self.grass([0.36, 0.42, 0.26])), center=(12.0, 28.0))
        self.add_trees()
        self.add_land()
        self.truth.update(switches={}, breakers={}, meters={}, joints={}, load=scene['load'])
        for bay in site.bays.values():
            self.add_bay(bay)
        self.add_bus()
        self.add_gantries()

    # ---------- 一个间隔 ----------
    def columns(self, m, kind, x, y, small):
        """这种设备的瓷柱，尺寸在站点配置里"""
        for z0, z1, radius in self.site.porcelain[kind]:
            sheds(m, (x, y, 0.0), z0, z1, small, radius)

    def add_bay(self, bay):
        site, heat = self.site, float(self.scene['load'][bay.name])
        frame, porcelain, parts, bumps = Mesh(), Mesh(), [], []
        for name in bay.devices:
            d = site.devices[name]
            if d.kind == 'transformer':
                self.add_transformer(d, heat)
                continue
            top = site.heights[d.kind]
            for phase in PHASES:
                x = site.phase_x(name, phase)
                o = (x, d.y, 0.0)
                hot = float(self.scene.get('hot', {}).get(f'{name}-{phase}', heat))
                bumps.append(collision(f'{name}_{phase}', [x, d.y, 0.5 * top, 0, 0, 0], cylinder(0.25, top)))
                if d.kind == 'arrester':
                    pipe(frame, o, 0.0, 2.5, 0.11)
                    self.columns(porcelain, d.kind, x, d.y, 0.085)
                    parts += [visual(f'{name}_{phase}_cap', [x, d.y, 4.12, 0, 0, 0], cylinder(0.13, 0.12), self.alloy, heat=heat),
                              visual(f'{name}_{phase}_ring', [x, d.y, 3.86, 0, 0, 0], cylinder(0.26, 0.04), self.alloy, heat=heat)]
                    parts += self.meter(f'{name}-{phase}-leak')
                elif d.kind == 'switch':
                    turn = self.scene.get('switches', {}).get(f'{name}-{phase}') or ([0.0, 0.0] if site.expected[name] == 'closed' else [90.0, 90.0])
                    self.truth['switches'][f'{name}-{phase}'] = [float(v) for v in turn]
                    parts += self.switch(name, phase, x, d.y, [math.radians(float(v)) for v in turn], frame, porcelain, hot, heat)
                elif d.kind == 'ct':
                    pipe(frame, o, 0.0, 2.3, 0.13)
                    frame.box((x, d.y, 2.55), (0.55, 0.55, 0.5))
                    self.columns(porcelain, d.kind, x, d.y, 0.12)
                    parts += [visual(f'{name}_{phase}_head', [x, d.y, 4.62, 0, 0, 0], cylinder(0.24, 0.5), self.gray, heat=self.ambient + 0.5 * (heat - self.ambient)),
                              *self.joint(f'{name}_{phase}', [x, d.y, top], hot, heat, (0.0, 0.30))]
                elif d.kind == 'breaker':
                    self.columns(porcelain, d.kind, x, d.y, 0.12)
                    parts += [visual(f'{name}_{phase}_middle', [x, d.y, 3.75, 0, 0, 0], cylinder(0.17, 0.2), self.alloy, heat=heat),
                              *self.joint(f'{name}_{phase}', [x, d.y, top], hot, heat, (0.0, 0.22))]
                if f'{name}-{phase}' in site.joints:
                    self.truth['joints'][f'{name}-{phase}'] = hot
            if d.kind == 'breaker':
                parts += self.mechanism(d, frame)
        parts += [visual('frame', [0] * 6, mesh(self.save_mesh(f'frame_{bay.name}.obj', frame)), self.steel),
                  visual('porcelain', [0] * 6, mesh(self.save_mesh(f'porcelain_{bay.name}.obj', porcelain)), self.brown)]
        self.models.append(static_model(f'bay_{bay.name}', parts + bumps))
        wires = Mesh()
        mine = [w for w in site.wires() if any(abs(w[0][0] - site.phase_x(bay.devices[0], p)) < 0.6 for p in PHASES) and (w[0][1] < float(site.bus['y']) + 3.0) == (bay.kind == 'line')]
        for a, b in mine:
            a, b = np.array(a), np.array(b)
            sag = 0.03 * np.linalg.norm(b - a)
            t = np.linspace(0.0, 1.0, 9)[:, None]
            wires.tube(a + (b - a) * t - np.array([0.0, 0.0, 4.0 * sag]) * t * (1.0 - t), 0.013, 5)
        self.models.append(static_model(f'wires_{bay.name}', [visual('wires', [0] * 6, mesh(self.save_mesh(f'wires_{bay.name}.obj', wires)), paint([0.55, 0.56, 0.58], 0.4), heat=self.ambient + 0.7 * (heat - self.ambient))]))

    def joint(self, name, at, hot, normal, gap):
        """接线的头：前后各一个线夹，发热的是前面那一个"""
        out = []
        for k, (dy, t) in enumerate(((gap[1], hot), (-gap[1], normal))):
            out.append(visual(f'{name}_clamp_{k}', [at[0], at[1] + dy, at[2], 0, 0, 0], box([0.10, 0.16, 0.10]), self.alloy, heat=t))
        out.append(visual(f'{name}_plate', [*at, 0, 0, 0], box([0.16, 2.0 * gap[1], 0.05]), self.alloy, heat=normal))
        return out

    def switch(self, name, phase, x, y, turn, frame, porcelain, hot, normal):
        """双柱水平转动、中间断开的刀闸：两个支柱各带一根导电臂，都往同一个方向转"""
        span, top = self.site.span, self.site.heights['switch']
        frame.beam([x, y - 0.5 * span - 0.2, 2.72], [x, y + 0.5 * span + 0.2, 2.72], 0.16, 0.18)
        for s in (-0.5, 0.5):
            pipe(frame, (x, y + s * span * 0.6, 0.0), 0.0, 2.64, 0.09)
            self.columns(porcelain, 'switch', x, y + s * span, 0.07)
        out = []
        for k, (s, a) in enumerate(((-1.0, turn[0]), (1.0, turn[1]))):
            root = np.array([x, y + 0.5 * s * span, top])
            d = np.array([math.sin(a), -s * math.cos(a), 0.0])          # 0 度朝着对面那根，90 度都朝 x 正方向
            yaw, long = math.atan2(d[1], d[0]), 0.5 * span
            c = root + 0.5 * long * d
            out += [visual(f'{name}_{phase}_arm_{k}', [*c, 0, math.pi / 2.0, yaw], cylinder(0.032, long), self.alloy, heat=normal),
                    visual(f'{name}_{phase}_seat_{k}', [*(root - [0, 0, 0.08]), 0, 0, 0], cylinder(0.08, 0.12), self.alloy, heat=normal),
                    visual(f'{name}_{phase}_tip_{k}', [*(root + (long - 0.06) * d), 0, 0, yaw], box([0.14, 0.075, 0.075]), paint([0.72, 0.45, 0.25], 0.5), heat=hot),
                    visual(f'{name}_{phase}_terminal_{k}', [root[0], root[1] + 0.16 * s, top, 0, 0, 0], box([0.09, 0.2, 0.05]), self.alloy, heat=normal)]
        return out

    def mechanism(self, d, frame):
        """开关的横梁、支腿、操作机构箱；压力表和分合指示牌装在箱子上"""
        site = self.site
        frame.box((d.x, d.y, 2.1), (2.0 * site.gap + 0.6, 0.35, 0.28))
        for x in (-site.gap, site.gap):
            pipe(frame, (d.x + x, d.y, 0.0), 0.0, 1.98, 0.13)
        c = site.meters[f'{d.id}-sf6'].center
        state = self.scene.get('breakers', {}).get(d.id, site.expected[d.id])
        self.truth['breakers'][d.id] = state
        out = [visual(f'{d.id}_box', [c[0] - 0.15, d.y, 1.25, 0, 0, 0], box([1.0, 0.56, 1.5]), self.gray)]
        lamp = site.lamp(d.id)
        path = self.save_image(f'state_{state}.png', state_picture(state))
        out.append(visual(f'{d.id}_state', facing_up([lamp[0], lamp[1] + 0.01, lamp[2]], site.meters[f'{d.id}-sf6'].yaw, site.meters[f'{d.id}-sf6'].tilt), mesh(self.quad, [0.13, 0.09, 1]), paint([1, 1, 1], 0.0, path), shadows=False))
        return out + self.meter(f'{d.id}-sf6')

    def meter(self, name):
        """一块表：表壳加一张表盘"""
        m, scale = self.site.meters[name], self.site.scales[self.site.meters[name].kind]
        value, size = float(self.scene['meters'][name]), float(scale['size'])
        self.truth['meters'][name] = value
        path = self.save_image(f'meter_{name}.png', dial_picture(scale, m.kind, value))
        out = np.array([math.cos(m.tilt) * math.cos(m.yaw), math.cos(m.tilt) * math.sin(m.yaw), math.sin(m.tilt)])
        key = name.replace('-', '_')
        back = np.array(m.center) - 0.035 * out
        face = facing_up(np.array(m.center) + 0.004 * out, m.yaw, m.tilt)
        return [visual(f'{key}_shell', [*back, 0, math.pi / 2.0 - m.tilt, m.yaw], cylinder(0.56 * size, 0.07), paint([0.12, 0.12, 0.13], 0.3)),
                visual(f'{key}_face', face, mesh(self.quad, [size, size, 1]), paint([1, 1, 1], 0.0, path), shadows=False),
                visual(f'{key}_arm', [m.center[0] - 0.12 * math.cos(m.yaw), m.center[1] - 0.12 * math.sin(m.yaw), m.center[2] - 0.03, 0, math.pi / 2.0, m.yaw], cylinder(0.02, 0.2), self.steel)]

    # ---------- 主变 ----------
    def add_transformer(self, d, heat):
        site, (long, wide, tall), bottom = self.site, self.site.tank, self.site.tank_bottom
        side = 1.0 if math.cos(site.meters[f'{d.id}-oil'].yaw) > 0 else -1.0
        oil = float(self.scene['meters'][f'{d.id}-oil'])
        green, warm = paint([0.40, 0.46, 0.44], 0.25), self.ambient + 0.6 * (oil - self.ambient)
        top = bottom + tall
        parts = [visual('tank', [0, 0, bottom + 0.5 * tall, 0, 0, 0], box([long, wide, tall]), green, heat=warm), collision('tank', [0, 0, 0.5 * top, 0, 0, 0], box([long + 1.2, wide + 1.2, top])),
                 visual('lid', [0, 0, top + 0.04, 0, 0, 0], box([long + 0.2, wide + 0.2, 0.08]), green, heat=warm),
                 visual('base', [0, 0, 0.5 * bottom, 0, 0, 0], box([long - 1.0, 1.2, bottom]), paint([0.62, 0.62, 0.60])),
                 visual('pillow', [0, 1.2, top + site.pillow, 0, math.pi / 2.0, 0], cylinder(0.42, long - 1.8), green, heat=self.ambient + 0.45 * (oil - self.ambient))]
        for k, x in enumerate((-1.4, 1.4)):
            parts.append(visual(f'leg_{k}', [x, 1.2, top + 0.25, 0, 0, 0], box([0.12, 0.3, 0.5]), green, heat=warm))
        fins = Mesh()
        for x in np.arange(-0.5 * long + 0.3, 0.5 * long - 0.2, 0.17):       # 散热片，在后面
            fins.box((x, 0.5 * wide + 0.42, bottom + 0.5 * tall), (0.05, 0.6, tall - 0.5))
        parts.append(visual('fins', [0] * 6, mesh(self.save_mesh('fins.obj', fins)), green, heat=warm))
        porcelain = Mesh()
        for phase in PHASES:
            j = site.joints[f'{d.id}-{phase}']
            x, y, z = j.center[0] - d.x, j.center[1] - d.y, j.center[2]
            hot = float(self.scene.get('hot', {}).get(j.id, heat))
            self.truth['joints'][j.id] = hot
            pipe(porcelain, (x, y, 0.0), top, site.porcelain['transformer'][0][0], 0.17)
            self.columns(porcelain, 'transformer', x, y, 0.09)
            parts += [visual(f'cap_{phase}', [x, y, z - 0.10, 0, 0, 0], cylinder(0.09, 0.28), self.alloy, heat=hot), visual(f'stud_{phase}', [x, y, z + 0.09, 0, 0, 0], cylinder(0.03, 0.12), self.alloy, heat=hot)]
        for k in range(3):                                      # 低压套管，矮的
            pipe(porcelain, (-0.8 + 0.8 * k, 0.2, 0.0), top, top + 0.7, 0.06)
        parts.append(visual('bushings', [0] * 6, mesh(self.save_mesh(f'bushings_{d.id}.obj', porcelain)), self.brown, heat=self.ambient + 6.0))
        parts.append(visual('panel', [side * (0.5 * long + 0.012), -0.3, 1.8, 0, 0, 0], box([0.02, 0.9, 0.9]), paint([0.78, 0.79, 0.78], 0.2), heat=self.ambient + 5.0))
        self.models.append(static_model(d.id, parts, [d.x, d.y, 0, 0, 0, 0]))
        self.models.append(static_model(f'{d.id}_meters', self.meter(f'{d.id}-oil') + self.meter(f'{d.id}-level')))

    # ---------- 母线、构架 ----------
    def add_bus(self):
        site = self.site
        y, z, (x0, x1) = float(site.bus['y']), float(site.bus['z']), [float(v) for v in site.bus['x']]
        warm = max(float(v) for v in self.scene['load'].values())
        frame, porcelain, parts = Mesh(), Mesh(), []
        for k, phase in enumerate(PHASES):
            yy = y + (k - 1) * site.gap
            parts += [visual(f'tube_{phase}', [0.5 * (x0 + x1), yy, z, 0, math.pi / 2.0, 0], cylinder(0.05, x1 - x0), self.alloy, heat=warm - 3.0),
                      collision(f'tube_{phase}', [0.5 * (x0 + x1), yy, z, 0, math.pi / 2.0, 0], cylinder(0.05, x1 - x0))]
            for x in np.linspace(x0 + 1.0, x1 - 1.0, 4):
                pipe(frame, (x, yy, 0.0), 0.0, z - 1.6, 0.12)
                sheds(porcelain, (x, yy, 0.0), z - 1.55, z - 0.1, 0.08, 0.14)
        parts += [visual('frame', [0] * 6, mesh(self.save_mesh('bus_frame.obj', frame)), self.steel), visual('porcelain', [0] * 6, mesh(self.save_mesh('bus_porcelain.obj', porcelain)), self.brown)]
        self.models.append(static_model('bus', parts))

    def add_gantries(self):
        site, m, strings = self.site, Mesh(), Mesh()
        y, h, half = [float(site.gantry[k]) for k in ('y', 'height', 'half')]

        def lattice(a, b, wide, side, up):
            """格构式的柱子、梁"""
            a, b = np.array(a, float), np.array(b, float)
            n = max(2, int(np.linalg.norm(b - a) / 0.9))
            corners = [0.5 * wide * (s * np.array(side) + t * np.array(up)) for s, t in ((1, 1), (-1, 1), (-1, -1), (1, -1))]
            for i in range(4):
                m.beam(a + corners[i], b + corners[i], 0.07)
                for k in range(n):
                    p, q = a + (b - a) * k / n, a + (b - a) * (k + 1) / n
                    m.beam(p + corners[i], q + corners[(i + 1) % 4], 0.035)
        for bay in site.bays.values():
            if bay.kind != 'line':
                continue
            for s in (-1.0, 1.0):
                lattice([bay.x + s * half, y, 0.0], [bay.x + s * half, y, h], 0.5, (1, 0, 0), (0, 1, 0))
                m.beam([bay.x + s * half, y, h], [bay.x + s * half, y, h + 1.5], 0.08)
            lattice([bay.x - half, y, h], [bay.x + half, y, h], 0.5, (0, 1, 0), (0, 0, 1))
            for k in range(3):                                  # 耐张串，一头挂在梁上
                x = bay.x + (k - 1) * site.gap
                strings.tube([[x, y - 0.25, h - 0.3], [x, y - 1.5, h - 0.45]], 0.09, 8)
        parts = [visual('frame', [0] * 6, mesh(self.save_mesh('gantry.obj', m)), self.steel), visual('strings', [0] * 6, mesh(self.save_mesh('gantry_strings.obj', strings)), self.brown)]
        for i, (x, yy, tall) in enumerate(self.site.data.get('masts', [])):
            parts += [visual(f'mast_{i}', [x, yy, 0.5 * tall, 0, 0, 0], cylinder(0.12, tall), self.steel), collision(f'mast_{i}', [x, yy, 0.5 * tall, 0, 0, 0], cylinder(0.12, tall))]
        self.models.append(static_model('gantries', parts))

    # ---------- 场地 ----------
    def add_land(self):
        """碎石、路、围墙、房子、防火墙"""
        site, parts = self.site, []

        def slab(name, x0, y0, x1, y1, z, color, texture=None, repeat=0.0):
            m = Mesh()
            m.quad([x0, y0, z], [x1, y0, z], [x1, y1, z], [x0, y1, z])
            if texture:
                m.uvs = [(u * (x1 - x0) / repeat, v * (y1 - y0) / repeat) for u, v in m.uvs]
            return visual(name, [0] * 6, mesh(self.save_mesh(f'{name}.obj', m)), paint(color, 0.0, texture), shadows=False)
        gravel = self.save_image('gravel.png', gravel_picture())
        parts.append(slab('gravel', -1.0, -4.0, 37.0, 61.5, 0.02, [1, 1, 1], gravel, 4.0))
        for i, area in enumerate(((-4.0, -4.0, -1.0, 61.5), (37.0, -4.0, 40.0, 61.5), (-1.0, 17.8, 37.0, 20.6), (-1.0, 48.6, 37.0, 50.8))):
            parts.append(slab(f'road_{i}', *area, 0.04, [0.62, 0.62, 0.60]))
        wall = paint([0.80, 0.78, 0.72])
        for i, (x, y, a, b) in enumerate(((18.0, -10.0, 47.0, 0.2), (18.0, 71.0, 47.0, 0.2), (41.5, 30.5, 0.2, 81.0))):
            parts += [visual(f'wall_{i}', [x, y, 1.15, 0, 0, 0], box([a, b, 2.3]), wall), collision(f'wall_{i}', [x, y, 1.15, 0, 0, 0], box([a, b, 2.3]))]
        for i, b in enumerate(site.data.get('boxes', [])):
            (x, y), (a, c, h) = [float(v) for v in b['position']], [float(v) for v in b['size']]
            parts += [visual(f'house_{i}', [x, y, 0.5 * h, 0, 0, 0], box([a, c, h]), paint([0.86, 0.85, 0.80])), visual(f'roof_{i}', [x, y, h + 0.1, 0, 0, 0], box([a + 0.3, c + 0.3, 0.2]), paint([0.60, 0.60, 0.60])),
                      collision(f'house_{i}', [x, y, 0.5 * h, 0, 0, 0], box([a, c, h]))]
        self.models.append(static_model('land', parts))


def facing_up(point, yaw, tilt):
    """方片的正面朝 yaw、往上仰 tilt，站在前面看，图是正的"""
    return [*point, math.pi / 2.0 - tilt, 0.0, yaw + math.pi / 2.0]


def gravel_picture(size=512):
    """碎石：深深浅浅的小块"""
    rng = np.random.default_rng(9)
    small = cv2.resize(rng.normal(0.0, 1.0, (size // 4, size // 4)).astype(np.float32), (size, size), interpolation=cv2.INTER_NEAREST)
    value = 0.62 + 0.085 * cv2.blur(np.pad(small, 4, mode='wrap'), (3, 3))[4:-4, 4:-4] + 0.03 * rng.normal(0.0, 1.0, (size, size))
    return (np.clip(value[..., None] * np.array([0.93, 0.98, 1.0]), 0, 1) * 255).astype(np.uint8)


def state_picture(state):
    """开关的分合指示牌：合是红底的 I，分是绿底的 O"""
    picture = np.full((180, 260, 3), (40, 40, 205) if state == 'closed' else (70, 150, 40), np.uint8)
    cv2.rectangle(picture, (0, 0), (259, 179), (235, 235, 235), 10)
    if state == 'closed':
        cv2.line(picture, (130, 45), (130, 135), (245, 245, 245), 20)
    else:
        cv2.ellipse(picture, (130, 90), (34, 46), 0, 0, 360, (245, 245, 245), 16)
    return picture


def dial_picture(scale, kind, value, size=640):
    """一张表盘。指针转到 value，角度从 12 点开始顺时针量"""
    low, high = [float(v) for v in scale['range']]
    start, sweep = float(scale['start']), float(scale['sweep'])
    angle = lambda v: math.radians(start + sweep * (v - low) / (high - low))
    c, r = 0.5 * size, 0.5 * size
    picture = np.full((size, size, 3), 25, np.uint8)
    cv2.circle(picture, (int(c), int(c)), int(0.93 * r), (244, 246, 246), -1, cv2.LINE_AA)

    def at(a, k):
        return int(round(c + k * r * math.sin(a))), int(round(c - k * r * math.cos(a)))

    def arc(a, b, color):
        cv2.ellipse(picture, (int(c), int(c)), (int(0.80 * r), int(0.80 * r)), -90.0, math.degrees(angle(a)), math.degrees(angle(b)), color, int(0.06 * r), cv2.LINE_AA)
    for a, b, color in {'sf6': [(low, 0.50, (50, 50, 215)), (0.50, 0.55, (40, 205, 235)), (0.55, high, (80, 170, 60))], 'oil': [(85.0, high, (50, 50, 215))]}.get(kind, []):
        arc(a, b, color)
    ticks = {'sf6': (0.1, 0.02), 'leak': (0.5, 0.1), 'oil': (20.0, 5.0), 'level': (1.0, 0.5)}[kind]
    for step, inner, thick in ((ticks[1], 0.80, 2), (ticks[0], 0.74, 5)):
        for v in np.arange(low, high + 0.5 * step, step):
            cv2.line(picture, at(angle(v), inner), at(angle(v), 0.86), (30, 30, 30), thick, cv2.LINE_AA)
    for v in np.arange(low, high + 0.5 * ticks[0], ticks[0]):
        text = f'{v:.1f}' if ticks[0] < 1.0 else f'{v:.0f}'
        text = text.replace('-0.0', '0.0')
        (w, h), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.75, 2)
        x, y = at(angle(v), 0.60)
        cv2.putText(picture, text, (x - w // 2, y + h // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (40, 40, 40), 2, cv2.LINE_AA)
    unit = {'度': 'C'}.get(scale['unit'], scale['unit'])
    if unit:
        (w, _), _ = cv2.getTextSize(unit, cv2.FONT_HERSHEY_SIMPLEX, 1.0, 3)
        cv2.putText(picture, unit, (int(c - 0.5 * w), int(c + 0.42 * r)), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (40, 40, 40), 3, cv2.LINE_AA)
    if kind == 'oil':                   # 红色的细针停在到过的最高温度，读的时候不能认错
        a = angle(min(high, value + 14.0))
        cv2.line(picture, (int(c), int(c)), at(a, 0.72), (40, 40, 200), 5, cv2.LINE_AA)
    a = angle(value)
    side = np.array([math.cos(a), math.sin(a)])
    tip, tail = np.array(at(a, 0.76), float), np.array(at(a + math.pi, 0.20), float)
    cv2.fillPoly(picture, [np.round(np.array([tip - 2.5 * side, tip + 2.5 * side, tail + 9.0 * side, tail - 9.0 * side])).astype(np.int32)], (18, 18, 18), cv2.LINE_AA)
    cv2.circle(picture, (int(c), int(c)), int(0.085 * r), (18, 18, 18), -1, cv2.LINE_AA)
    return picture
