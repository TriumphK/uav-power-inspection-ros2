import math

import numpy as np

from uav_simu.shapes import Mesh
from uav_simu.world_maker import WorldMaker, box, collision, cylinder, mesh, paint, static_model, visual

"""
    台风过后的 10 kV 馈线：哪些杆子歪了、倒了、断了，哪些导线断了，哪里有树、有异物，按 config/feeder_10kv_scene.yaml
    ---导线两头挂在杆子现在的位置上，杆子倒了，导线跟着落下来
"""


def tilt(angle, toward):
    """杆子从竖直往 toward 方向歪 angle：旋转矩阵"""
    axis = np.array([-math.sin(toward), math.cos(toward), 0.0])
    c, s = math.cos(angle), math.sin(angle)
    k = np.array([[0.0, -axis[2], axis[1]], [axis[2], 0.0, -axis[0]], [-axis[1], axis[0], 0.0]])
    return np.eye(3) + s * k + (1.0 - c) * k @ k


def turn(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def angles(r):
    """旋转矩阵 -> sdf 用的 roll pitch yaw"""
    return [math.atan2(r[2, 1], r[2, 2]), math.asin(max(-1.0, min(1.0, -r[2, 0]))), math.atan2(r[1, 0], r[0, 0])]


def ball(m, center, radius, rng, rough=0.12, sides=9):
    """不太圆的一团树叶"""
    rows = np.linspace(0.0, math.pi, 6)
    m.lathe([(radius * math.sin(a) * rng.uniform(1.0 - rough, 1.0 + rough), radius * math.cos(a) * 0.85) for a in rows], center, sides)


def crown(m, center, radius, rng):
    """树冠：一大团加周围几小团"""
    ball(m, center, 0.72 * radius, rng)
    for k in range(9):
        a, up = 2.0 * math.pi * (k + rng.uniform(-0.3, 0.3)) / 9.0, rng.uniform(-0.45, 0.55)
        d = 0.62 * radius * math.sqrt(1.0 - 0.6 * up * up)
        ball(m, [center[0] + d * math.cos(a), center[1] + d * math.sin(a), center[2] + up * radius], rng.uniform(0.34, 0.50) * radius, rng)


class FeederWorld(WorldMaker):
    camera_pose = '-26 -34 30 0 0.42 0.62'
    sun = (-0.45, 0.30, -0.84)

    def build(self):
        site, scene = self.site, self.scene
        self.sky = scene.get('sky', self.sky)
        self.rng = np.random.default_rng(23)
        x0, y0, _, x1, y1, _ = [float(v) for v in site.data['fence']]
        self.add_ground([1, 1, 1], 26.0, self.save_image('grass.png', self.grass(scene.get('ground', [0.36, 0.42, 0.24]))), center=(0.5 * (x0 + x1), 0.5 * (y0 + y1)))
        self.add_land()
        self.add_trees()
        self.state = {n: scene.get('poles', {}).get(n, {'kind': 'ok'}) for n in site.poles}
        self.frames = {n: self.frame(n) for n in site.poles}
        self.truth['damage'] = []
        self.add_poles()
        self.add_wires()

    # ---------- 杆子 ----------
    def frame(self, name):
        """杆子现在的位姿：(杆根在哪里, 旋转矩阵)。断了的是上半截"""
        p, s = self.site.poles[name], self.state[name]
        own = turn(p.yaw)
        toward, h = math.radians(float(s.get('toward', 0.0))), self.site.height
        if s['kind'] == 'lean':
            return np.array([p.x, p.y, 0.0]), tilt(math.radians(float(s['angle'])), toward) @ own
        if s['kind'] == 'fallen':               # 横担支着，杆梢离地半米多
            return np.array([p.x, p.y, 0.15]), tilt(math.pi / 2.0 - math.asin(0.45 / h), toward) @ own
        if s['kind'] == 'broken':               # 上半截搭在断口上，杆梢落在地上；断得太高够不着地，就竖着挂在旁边
            at = float(s['at'])
            down = tilt(math.pi - math.acos(min(1.0, (at - 0.45) / (h - at))), toward)
            top = np.array([p.x, p.y, at])
            return top - down @ np.array([0.0, 0.0, at]), down @ own
        return np.array([p.x, p.y, 0.0]), own

    def pins(self, name, span):
        """三相导线现在挂在这一基的哪里"""
        site, (origin, r) = self.site, self.frames[name]
        yaw = site.heading(span) if site.poles[name].line != site.poles[site.spans[span].b].line else None
        own = site.pins(name, yaw)
        back = turn(site.poles[name].yaw).T
        return [origin + r @ (back @ (np.array(p) - site.base(name))) for p in own]

    def add_poles(self):
        site, h = self.site, self.site.height
        shape = site.data['pole']
        r0, r1 = 0.5 * float(shape['bottom']), 0.5 * float(shape['top'])
        concrete, steel = paint([0.66, 0.65, 0.62], 0.05), paint([0.52, 0.54, 0.56], 0.35)
        thick = lambda z: r0 + (r1 - r0) * z / h

        def shaft(name, z0, z1):
            m = Mesh()
            m.lathe([(0.0, z1), (thick(z1), z1), (thick(z0), z0), (0.0, z0)], sides=14)
            return self.save_mesh(name, m)

        whole = shaft('pole.obj', 0.0, h)
        arms = Mesh()
        z = h - site.arm
        arms.beam([0.0, -site.half - 0.08, z - 0.04], [0.0, site.half + 0.08, z - 0.04], 0.07, 0.07)
        for y in (site.half, -site.half):
            arms.beam([0.0, 0.0, z - 0.55], [0.0, 0.9 * y, z - 0.06], 0.04)
        arms = self.save_mesh('arms.obj', arms)
        cups = Mesh()
        for y, top in ((site.half, z), (0.0, h), (-site.half, z)):
            cups.lathe([(0.0, site.pin), (0.035, site.pin), (0.05, 0.75 * site.pin), (0.075, 0.55 * site.pin), (0.045, 0.45 * site.pin), (0.07, 0.2 * site.pin), (0.02, 0.0)], (0.0, y, top), 10)
        cups = self.save_mesh('pins.obj', cups)
        brown = paint([0.48, 0.26, 0.17], 0.5)
        for name, p in site.poles.items():
            s, (origin, r) = self.state[name], self.frames[name]
            body = whole
            if s['kind'] == 'broken':
                at = float(s['at'])
                body = shaft(f'upper_{name}.obj', at, h)
                stump = shaft(f'stump_{name}.obj', 0.0, at)
                self.models.append(static_model(f'stump_{name}', [visual('stump', [0] * 6, mesh(stump), concrete), collision('stump', [0, 0, 0.5 * at, 0, 0, 0], cylinder(r0, at)),
                                                                  *self.rods(at)], [p.x, p.y, 0, 0, 0, 0]))
            low = float(s['at']) if s['kind'] == 'broken' else 0.0
            parts = [visual('pole', [0] * 6, mesh(body), concrete), visual('arms', [0] * 6, mesh(arms), steel), visual('pins', [0] * 6, mesh(cups), brown),
                     collision('pole', [0, 0, 0.5 * (low + h), 0, 0, 0], cylinder(r0, h - low))]
            if p.users:
                parts += self.transformer(h)
            if p.switch:
                parts.append(visual('switch', [0.42, 0, h - 1.9, 0, 0, 0], box([0.45, 0.9, 0.42]), paint([0.78, 0.79, 0.78], 0.3)))
            self.models.append(static_model(name, parts, [*origin, *angles(r)]))
            if p.corner and s['kind'] == 'ok':
                self.guy(name)
            self.tell(name, s)

    @staticmethod
    def rods(z):
        """断口上露出来的钢筋"""
        return [visual(f'rod_{k}', [0.08 * math.cos(a), 0.08 * math.sin(a), z + 0.10, 0.3 * math.sin(a), 0.4 * math.cos(a), 0], cylinder(0.008, 0.3), paint([0.36, 0.22, 0.14]))
                for k, a in enumerate(np.arange(5) * 2.0 * math.pi / 5.0)]

    @staticmethod
    def transformer(h):
        """柱上变压器、托架、熔断器横担"""
        green, gray = paint([0.44, 0.50, 0.46], 0.2), paint([0.52, 0.54, 0.56], 0.3)
        out = [visual('tank', [0.72, 0, 3.55, 0, 0, 0], box([0.75, 0.95, 1.05]), green), visual('shelf', [0.6, 0, 2.97, 0, 0, 0], box([1.3, 1.3, 0.09]), gray),
               visual('fuses', [0.05, 0, h - 3.6, 0, 0, 0], box([0.08, 1.5, 0.08]), gray)]
        out += [visual(f'bushing_{k}', [0.72, y, 4.2, 0, 0, 0], cylinder(0.04, 0.26), paint([0.48, 0.26, 0.17], 0.5)) for k, y in enumerate((-0.3, 0.0, 0.3))]
        out += [visual(f'fuse_{k}', [0.14, y, h - 3.75, 0, 0.35, 0], cylinder(0.03, 0.4), paint([0.80, 0.80, 0.78], 0.4)) for k, y in enumerate((-0.6, 0.0, 0.6))]
        return out

    def guy(self, name):
        """拐弯、到头的杆子往外拉一根拉线"""
        site, p = self.site, self.site.poles[name]
        near = [s for s in site.spans.values() if name in (s.a, s.b) and site.poles[s.b].line == p.line]
        pull = np.sum([np.subtract(site.base(s.a if s.b == name else s.b), site.base(name))[:2] / s.length for s in near], 0)
        pull = -pull / np.linalg.norm(pull)
        a, b = np.array([p.x, p.y, site.height - site.arm - 0.3]), np.array([p.x + 5.5 * pull[0], p.y + 5.5 * pull[1], 0.0])
        m = Mesh()
        m.tube([a, b], 0.012, 5)
        self.models.append(static_model(f'guy_{name}', [visual('wire', [0] * 6, mesh(self.save_mesh(f'guy_{name}.obj', m)), paint([0.55, 0.56, 0.58], 0.3))]))

    def tell(self, name, s):
        """记到真实情况里。歪了不到 3 度的算施工误差，不算问题"""
        if s['kind'] == 'ok' or (s['kind'] == 'lean' and float(s['angle']) < 3.0):
            return
        self.truth['damage'].append(dict(s, item=name, position=[round(v, 2) for v in self.site.base(name)]))

    # ---------- 导线 ----------
    def add_wires(self):
        site, scene = self.site, self.scene
        live, parts = Mesh(), []
        radius = float(site.data['wire']['radius'])
        down = {n for n, s in self.state.items() if s['kind'] in ('fallen', 'broken')}
        for k in site.spans.values():
            fault = scene.get('spans', {}).get(k.id, {'kind': 'ok'})
            ends = list(zip(self.pins(k.a, k.id), self.pins(k.b, k.id)))
            slack = site.sag + (0.6 if {k.a, k.b} & down else 0.0)
            for w, (a, b) in enumerate(ends):
                if fault['kind'] == 'wires' and w in fault['wires']:
                    for start, other, reach in ((a, b, float(fault['at']) * k.length), (b, a, (1.0 - float(fault['at'])) * k.length)):
                        live.tube(self.dropped(start, other, reach), radius, 6)
                    continue
                points = np.array(site.curve(a, b, 24, slack))
                if fault['kind'] == 'tree':         # 被树压下去，成了一个折角
                    points[:, 2] -= 1.6 * np.interp(np.linspace(0, 1, len(points)), [0.0, float(fault['at']), 1.0], [0.0, 1.0, 0.0])
                points[:, 2] = np.maximum(points[:, 2], 0.03)
                live.tube(points, radius, 6)
                for i, (p, q) in enumerate(zip(points[::6], points[6::6])):
                    d = q - p
                    parts.append(collision(f'{k.id}_{w}_{i}', [*(0.5 * (p + q)), 0.0, math.acos(d[2] / np.linalg.norm(d)), math.atan2(d[1], d[0])], cylinder(0.03, np.linalg.norm(d))))
            if fault['kind'] != 'ok':
                middle = np.array(site.curve(*np.mean([ends[0], ends[2]], 0), 100)[int(100 * float(fault['at']))])
                {'tree': self.tree_on, 'sheet': self.sheet_on}.get(fault['kind'], lambda *_: None)(k, fault, middle)
                self.truth['damage'].append(dict(fault, item=k.id, position=[round(float(v), 2) for v in middle], at=round(float(fault['at']) * k.length, 1)))
        self.models.append(static_model('wires', [visual('live', [0] * 6, mesh(self.save_mesh('wires.obj', live)), paint([0.09, 0.09, 0.10], 0.2)), *parts]))

    def dropped(self, a, b, reach):
        """断了的一头：从绝缘子上垂下来，落到地上弯弯曲曲地躺着"""
        d = (b - a)[:2] / np.linalg.norm((b - a)[:2])
        side = np.array([-d[1], d[0]])
        fall = min(0.55 * reach, 9.0)
        lie = max(3.0, reach - fall - 2.0)
        s = np.concatenate([np.linspace(0.0, fall, 12), fall + np.linspace(0.0, lie, 14)[1:]])
        wander = 1.6 * np.sin(np.linspace(0.0, self.rng.uniform(3.0, 6.0), len(s))) * np.clip(s / fall - 0.5, 0.0, 1.0) * self.rng.choice([-1.0, 1.0])
        z = a[2] * np.clip(1.0 - s / fall, 0.0, 1.0) ** 1.8
        return np.column_stack([a[0] + s * d[0] + wander * side[0], a[1] + s * d[1] + wander * side[1], np.maximum(z, 0.03)])

    def tree_on(self, span, fault, middle):
        """一棵树从旁边倒过来，树冠压在线上"""
        yaw, side, radius = self.site.heading(span.id), float(fault['side']), float(fault['radius'])
        top = middle + [0.0, 0.0, -1.2]
        root = np.array([top[0] - 5.5 * side * math.sin(yaw), top[1] + 5.5 * side * math.cos(yaw), 0.0])
        self.tree('tree_on_' + span.id, root, top, radius)

    def tree(self, name, root, top, radius):
        trunk, leaves = Mesh(), Mesh()
        trunk.tube([root, 0.5 * (root + top), top], 0.13, 7)
        crown(leaves, top, radius, self.rng)
        green = np.array([0.20, 0.36, 0.15]) * self.rng.uniform(0.8, 1.15)
        self.models.append(static_model(name, [visual('trunk', [0] * 6, mesh(self.save_mesh(f'{name}_trunk.obj', trunk)), paint([0.33, 0.25, 0.17])),
                                               visual('crown', [0] * 6, mesh(self.save_mesh(f'{name}_crown.obj', leaves)), paint(green, 0.05))]))

    def sheet_on(self, span, fault, middle):
        """一块彩钢瓦或者薄膜搭在线上，两边垂下来"""
        yaw = self.site.heading(span.id)
        long, wide = [float(v) for v in fault['size']]
        m, n = Mesh(), 7
        along, across = np.array([math.cos(yaw), math.sin(yaw), 0.0]), np.array([-math.sin(yaw), math.cos(yaw), 0.0])
        rows = []
        for i in range(n + 1):
            u = (i / n - 0.5) * long
            row = []
            for v, z in ((-0.5 * wide - 0.25, -0.75), (-0.5 * wide, -0.02), (0.0, 0.10), (0.5 * wide, -0.02), (0.5 * wide + 0.2, -0.55)):
                row.append(middle + u * along + (v + self.rng.uniform(-0.06, 0.06)) * across + [0.0, 0.0, z + 0.05 + self.rng.uniform(-0.05, 0.05)])
            rows.append(row)
        for a, b in zip(rows, rows[1:]):
            for i in range(len(a) - 1):
                m.quad(a[i], b[i], b[i + 1], a[i + 1])
                m.quad(a[i + 1], b[i + 1], b[i], a[i])
        self.models.append(static_model('sheet_on_' + span.id, [visual('sheet', [0] * 6, mesh(self.save_mesh(f'sheet_{span.id}.obj', m)), paint(fault['color'], 0.2))]))

    # ---------- 地上的东西 ----------
    def flat(self, name, corners, z, color, shine=0.0, texture=None):
        m = Mesh()
        m.quad(*[[*c, z] for c in corners])
        return visual(name, [0] * 6, mesh(self.save_mesh(f'{name}.obj', m)), paint(color, shine, texture), shadows=False)

    def add_land(self):
        """路、积水、房子、吹到地上的东西、没有碰到线的树"""
        scene, parts = self.scene, []
        for i, (a, b, width) in enumerate(scene.get('roads', [])):
            a, b = np.array(a, float), np.array(b, float)
            d = (b - a) / np.linalg.norm(b - a)
            n = 0.5 * float(width) * np.array([-d[1], d[0]])
            parts.append(self.flat(f'road_{i}', [a - n, b - n, b + n, a + n], 0.02, [0.40, 0.40, 0.41]))
            if width > 5.0:
                e = 0.07 / np.linalg.norm(n) * n
                for k, s in enumerate(np.arange(0.0, np.linalg.norm(b - a) - 4.0, 9.0)):
                    p, q = a + s * d, a + (s + 4.0) * d
                    parts.append(self.flat(f'line_{i}_{k}', [p - e, q - e, q + e, p + e], 0.035, [0.82, 0.82, 0.80]))
        for i, (x, y, length, width) in enumerate(scene.get('floods', [])):
            m = Mesh()
            wave = 1.0 + 0.16 * np.interp(np.arange(28), np.linspace(0, 28, 10), np.append(v := self.rng.uniform(-1.0, 1.0, 9), v[0]))
            ring = [[x + 0.5 * length * w * math.cos(t), y + 0.5 * width * w * math.sin(t), 0.025] for w, t in zip(wave, np.arange(28) / 28.0 * 2.0 * math.pi)]
            base = m._add([[x, y, 0.025], *ring], [[0.0, 0.0, 1.0]] * 29)
            m.faces += [(base, base + 1 + k, base + 1 + (k + 1) % 28) for k in range(28)]
            parts.append(visual(f'flood_{i}', [0] * 6, mesh(self.save_mesh(f'flood_{i}.obj', m)), paint([0.42, 0.38, 0.30], 0.6), shadows=False))
        for i, (x, y, yaw, length, width, color) in enumerate(scene.get('litter', [])):
            r = turn(math.radians(yaw))[:2, :2]
            corners = [np.array([x, y]) + r @ np.array([0.5 * sx * length, 0.5 * sy * width]) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
            parts.append(self.flat(f'litter_{i}', corners, 0.10, color, 0.2))
        self.models.append(static_model('land', parts))
        for i, (x, y, yaw, length, width, height) in enumerate(scene.get('houses', [])):
            roof = Mesh()
            a, b, top = 0.5 * length + 0.4, 0.5 * width + 0.5, 0.28 * width
            for s in (1.0, -1.0):
                roof.convex([[-a, s * b, height], [a, s * b, height], [a, 0.0, height + top], [-a, 0.0, height + top]], np.array([0.0, 0.0, height]))
            for s in (1.0, -1.0):
                roof.convex([[s * a, -b, height], [s * a, b, height], [s * a, 0.0, height + top], [s * a, 0.0, height + top]], np.array([0.0, 0.0, height]))
            self.models.append(static_model(f'house_{i}', [
                visual('walls', [0, 0, 0.5 * height, 0, 0, 0], box([length, width, height]), paint([0.84, 0.81, 0.74])),
                visual('roof', [0] * 6, mesh(self.save_mesh(f'roof_{i}.obj', roof)), paint([[0.52, 0.24, 0.18], [0.36, 0.38, 0.42]][i % 2])),
                collision('walls', [0, 0, 0.5 * (height + top), 0, 0, 0], box([length, width, height + top]))], [x, y, 0, 0, 0, math.radians(yaw)]))
        for i, (x, y, height, radius) in enumerate(scene.get('trees', [])):
            self.tree(f'tree_{i}', np.array([x, y, 0.0]), np.array([x, y, height - 0.8 * radius]), radius)
        for i, (x, y, toward, height, radius) in enumerate(scene.get('fallen_trees', [])):
            a, d = math.radians(toward), height - radius
            self.tree(f'fallen_tree_{i}', np.array([x, y, 0.2]), np.array([x + d * math.cos(a), y + d * math.sin(a), 0.8 * radius]), radius)
