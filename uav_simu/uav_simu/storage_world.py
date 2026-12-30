import math

import cv2
import numpy as np

from uav_simu.shapes import Mesh
from uav_simu.world_maker import WorldMaker, box, collision, cylinder, mesh, nums, paint, sphere, static_model, visual

"""
    预制舱式储能站。舱按站点配置现算；哪里热、哪扇门开着、哪个舱冒烟，按 config/storage_station_scene.yaml
    ---烟是一堆半透明的团，越往下风侧越大越淡。只有可见光相机看得到，热像仪看穿过去（真的烟热像仪也能看穿一些）
"""


class StorageWorld(WorldMaker):
    camera_pose = '-24 -14 20 0 0.42 0.62'
    sun = (0.34, 0.40, -0.85)

    def build(self):
        site, scene = self.site, self.scene
        self.sky = scene.get('sky', self.sky)
        self.ambient, self.usual = float(scene['ambient']), {k: float(v) for k, v in scene['usual'].items()}
        self.white, self.gray, self.dark = paint([0.86, 0.88, 0.88], 0.25), paint([0.62, 0.66, 0.68], 0.25), paint([0.14, 0.15, 0.16], 0.1)
        self.concrete = paint([0.64, 0.64, 0.62])
        self.add_ground([1, 1, 1], 24.0, self.save_image('grass.png', self.grass([0.37, 0.42, 0.27])), center=(31.0, 20.0))
        self.add_trees()
        self.add_land()
        self.truth.update(usual=self.usual, heat={}, open=[], smoke=None, people=[])
        self.door_front = self.save_image('door.png', door_picture())
        self.fans = self.save_image('fans.png', fan_picture())
        for u in site.units.values():
            (self.add_cabin if u.kind == 'cabin' else self.add_skid)(u)
        self.add_smoke()
        self.add_people()

    # ---------- 电池舱 ----------
    def add_cabin(self, u):
        site, (long, wide, tall), z0 = self.site, self.site.size, self.site.base
        skin, stopped = self.usual['skin'], u.id in self.scene.get('stopped', [])
        parts = [visual('body', [0, 0, z0 + 0.5 * tall, 0, 0, 0], box([long, wide, tall]), self.white, heat=skin),
                 collision('body', [0, 0, 0.5 * (z0 + tall), 0, 0, 0], box([long, wide, z0 + tall])),
                 visual('base', [0, 0, 0.5 * z0, 0, 0, 0], box([long + 0.4, wide + 0.3, z0]), self.concrete)]
        frame = Mesh()
        for x in (-0.5 * long, 0.5 * long):             # 四个角的立柱、上下的边框
            for y in (-0.5 * wide, 0.5 * wide):
                frame.box((x, y, z0 + 0.5 * tall), (0.14, 0.14, tall + 0.04))
            for z in (z0 + 0.06, z0 + tall - 0.04):
                frame.box((x, 0.0, z), (0.10, wide, 0.12))
        for y in (-0.5 * wide, 0.5 * wide):
            for z in (z0 + 0.06, z0 + tall - 0.04):
                frame.box((0.0, y, z), (long, 0.07, 0.12))
        parts.append(visual('frame', [0] * 6, mesh(self.save_mesh('cabin_frame.obj', frame)), self.gray, heat=skin))
        for k, x in enumerate((-1.7, 0.9)):             # 舱顶的泄爆口
            parts.append(visual(f'vent_{k}', [x, 0.0, z0 + tall + 0.05, 0, 0, 0], box([0.9, 0.9, 0.08]), self.gray, heat=skin))
        parts.append(visual('riser', [-0.5 * long + 0.5, 0.75, z0 + tall + 0.12, 0, 0, 0], box([0.4, 0.4, 0.24]), self.gray, heat=skin))
        # 东头的液冷机组
        c = site.data['cabin']['cooling']
        w, h, deep, low = [float(c[k]) for k in ('width', 'height', 'deep', 'bottom')]
        warm = self.ambient + 1.0 if stopped else self.usual['cooling']
        x, z = 0.5 * long + 0.5 * deep, z0 + low + 0.5 * h
        parts += [visual('cooling', [x, 0, z, 0, 0, 0], box([deep, w, h]), self.gray, heat=warm), collision('cooling', [x, 0, z, 0, 0, 0], box([deep, w, h])),
                  visual('fans', [x + 0.5 * deep + 0.006, 0, z, math.pi / 2.0, 0, math.pi / 2.0], mesh(self.quad, [w, h, 1]), paint([1, 1, 1], 0.0, self.fans), heat=warm, shadows=False)]
        self.truth['heat'][f'{u.id}-cooling'] = warm
        # 西头的检修门、铭牌
        parts += [visual('hatch', [-0.5 * long - 0.02, -0.35, z0 + 1.2, 0, 0, 0], box([0.04, 0.9, 2.1]), self.gray, heat=skin),
                  visual('plate', [-0.5 * long - 0.02, 0.70, z0 + 1.7, 0, 0, 0], box([0.03, 0.35, 0.5]), self.dark, heat=skin)]
        opened = {k: math.radians(float(v)) for k, v in self.scene.get('open', {}).items()}
        parts += self.doors(u, opened)
        for part in u.parts:
            if site.parts[part].kind == 'skin':
                parts += self.spot(u, part, skin)
        name = self.save_image(f'name_{u.id}.png', name_picture(u.id))
        for k, (y, yaw) in enumerate(((-1.0, 0.0), (1.0, math.pi))):
            parts.append(visual(f'name_{k}', [0.36 * long * (1.0 if y < 0 else -1.0), y * (0.5 * wide + 0.045), z0 + tall - 0.16, math.pi / 2.0, 0, yaw], mesh(self.quad, [0.55, 0.22, 1]), paint([1, 1, 1], 0.0, name), heat=skin, shadows=False))
        self.models.append(static_model(f'cabin_{u.id}', parts, [u.x, u.y, 0, 0, 0, 0]))

    def doors(self, u, opened):
        """两条长边上的双开门。关着的拼成一张网格；开着的两扇往外转，里面黑洞洞的，能看到电池架"""
        site, skin = self.site, self.usual['skin']
        shut, edges, extra = Mesh(), Mesh(), []
        for name in u.doors:
            d = site.doors[name]
            s = math.sin(d.yaw)                         # 朝北 1，朝南 -1
            x, y, z, half = d.center[0] - u.x, d.center[1] - u.y, d.center[2], 0.5 * d.width
            right = -s                                  # 站在外面看，往右是 x 的哪个方向
            for side in (-1.0, 1.0):                    # 左右两扇，合页在外侧
                hinge = np.array([x + side * right * half, y + s * 0.02, z])
                turn = opened.get(name, 0.0) * (1.0 if side < 0 else 0.35)      # 一扇开得大，一扇开得小
                along = np.array([-side * right, 0.0, 0.0])                     # 从合页往门缝
                out = np.array([0.0, s, 0.0])
                a = math.cos(turn) * along + math.sin(turn) * out
                n = math.cos(turn) * out - math.sin(turn) * along
                self.leaf(shut, edges, hinge, a, n, 0.5 * d.width - 0.01, d.height)
            if name in opened:
                self.truth['open'].append(name)
                extra += self.inside(name, x, y, z, s, d)
        out = [visual('doors', [0] * 6, mesh(self.save_mesh(f'doors_{u.id}.obj', shut)), paint([1, 1, 1], 0.1, self.door_front), heat=skin, shadows=False)]
        out.append(visual('door_edges', [0] * 6, mesh(self.save_mesh(f'edges_{u.id}.obj', edges)), self.gray, heat=skin))
        return out + extra

    @staticmethod
    def leaf(front, rest, hinge, along, out, width, height, thick=0.04):
        """一扇门：正面贴图，背面和四边是素的"""
        up = np.array([0.0, 0.0, 0.5 * height])
        a, b = hinge + thick * out, hinge + width * along + thick * out
        p = [a - up, b - up, b + up, a + up]
        uv = [(0, 0), (1, 0), (1, 1), (0, 1)]
        if np.cross(along, [0.0, 0.0, 1.0]) @ out < 0:                          # 从外面看要是逆时针
            p, uv = p[::-1], uv[::-1]
        k = front._add(p, [out] * 4, uv)
        front.faces += [(k, k + 1, k + 2), (k, k + 2, k + 3)]
        q = [v - thick * out for v in (a - up, b - up, b + up, a + up)]
        middle = 0.5 * (a + b) - 0.5 * thick * out
        rest.convex(q, middle + out)                                            # 背面
        o = [a - up, b - up, b + up, a + up]
        for i in range(4):
            j = (i + 1) % 4
            rest.convex([o[i], o[j], q[j], q[i]], middle)

    def inside(self, name, x, y, z, s, d):
        """门洞里面：黑的，能看到一层一层的电池"""
        path = self.save_image('racks.png', rack_picture())
        return [visual(f'{name.replace("-", "_")}_inside', [x, y + s * 0.012, z, math.pi / 2.0, 0, 0.0 if s < 0 else math.pi], mesh(self.quad, [d.width, d.height, 1]), paint([1, 1, 1], 0.0, path), heat=self.usual['skin'] + 2.0, shadows=False)]

    def spot(self, u, part, normal):
        """面上热的一片：中间最热，往外慢慢变凉。只有热像仪看得到"""
        p = self.site.parts[part]
        heat = self.scene.get('hot', {}).get(part)
        self.truth['heat'][part] = float(heat['hot']) if heat else normal
        if not heat:
            return []
        face = p.faces[0]
        n, along = self.site.normal(face), (face[1] - face[0]) / np.linalg.norm(face[1] - face[0])
        at = 0.5 * (face[0] + face[1]) + float(heat['at'][0]) * along
        at = np.array([at[0] - u.x, at[1] - u.y, float(heat['at'][1])])
        yaw, out = math.atan2(n[1], n[0]), []
        for i, (radius, share) in enumerate(((0.75, 0.22), (0.50, 0.5), (0.30, 0.8), (0.17, 1.0))):
            c = at + n * (0.075 + 0.004 * i)
            out.append(visual(f'hot_{part.replace("-", "_")}_{i}', [*c, 0, math.pi / 2.0, yaw], cylinder(radius, 0.003), self.white, heat=normal + share * (float(heat['hot']) - normal), only_heat=True))
        return out

    # ---------- 一体舱 ----------
    def add_skid(self, u):
        s = self.site.data['skids']
        (long, wide, _), z0 = [float(v) for v in s['size']], float(s['base'])
        parts = [visual('base', [0, 0, 0.5 * z0, 0, 0, 0], box([long + 0.4, wide + 0.3, z0]), self.concrete), visual('beam', [0, 0, z0 + 0.05, 0, 0, 0], box([long, wide, 0.12]), self.dark)]
        paints = {'inverter': self.white, 'transformer': paint([0.42, 0.48, 0.47], 0.25), 'switchgear': paint([0.76, 0.79, 0.80], 0.25)}
        for kind, p in s['parts'].items():
            c, size = [float(v) for v in p['center']], [float(v) for v in p['size']]
            z, warm = z0 + c[2], self.usual[kind]
            if kind == 'transformer':
                fins = Mesh()
                for x in np.arange(-0.5 * size[0] + 0.06, 0.5 * size[0], 0.13):
                    for y in (-1.0, 1.0):
                        fins.box((x, y * (0.5 * size[1] - 0.16), 0.0), (0.04, 0.32, size[2] - 0.5))
                parts += [visual(kind, [c[0], c[1], z, 0, 0, 0], box([size[0], size[1] - 0.64, size[2]]), paints[kind], heat=warm),
                          visual('fins', [c[0], c[1], z, 0, 0, 0], mesh(self.save_mesh('skid_fins.obj', fins)), paints[kind], heat=warm)]
                for k in range(3):
                    parts.append(visual(f'bushing_{k}', [c[0] - 0.4 + 0.4 * k, c[1], z + 0.5 * size[2] + 0.12, 0, 0, 0], cylinder(0.05, 0.24), paint([0.45, 0.25, 0.18], 0.4), heat=warm))
            else:
                parts.append(visual(kind, [*c[:2], z, 0, 0, 0], box(size), paints[kind], heat=warm))
                n = 3 if kind == 'inverter' else 2
                for y in (-1.0, 1.0):                   # 柜门、散热窗
                    for k in range(n):
                        x, w = c[0] - 0.5 * size[0] + (k + 0.5) * size[0] / n, size[0] / n - 0.05
                        parts += [visual(f'{kind}_door_{k}_{int(y)}', [x, c[1] + y * (0.5 * size[1] + 0.012), z, 0, 0, 0], box([w, 0.024, size[2] - 0.2]), paints[kind], heat=warm),
                                  visual(f'{kind}_grille_{k}_{int(y)}', [x, c[1] + y * (0.5 * size[1] + 0.026), z + 0.65, 0, 0, 0], box([0.7 * w, 0.01, 0.45]), self.gray, heat=warm)]
            parts.append(collision(kind, [*c[:2], 0.5 * (z + 0.5 * size[2]), 0, 0, 0], box([size[0], size[1], z + 0.5 * size[2]])))
            part = f'{u.id}-{kind}'
            parts += self.spot(u, part, warm)
        self.models.append(static_model(f'skid_{u.id}', parts, [u.x, u.y, 0, 0, 0, 0]))

    # ---------- 烟 ----------
    def add_smoke(self):
        """半透明的团，从泄爆口出来，往下风侧飘，越远越大越淡"""
        smoke = self.scene.get('smoke')
        if not smoke:
            return
        u, rng = self.site.units[smoke['unit']], np.random.default_rng(12)
        toward = math.atan2(self.wind[1], self.wind[0]) if math.hypot(*self.wind[:2]) > 0.1 else math.radians(float(smoke['toward']))
        root = np.array([u.x, u.y, 0.0]) + [float(v) for v in smoke['from']]
        ahead, aside = np.array([math.cos(toward), math.sin(toward), 0.0]), np.array([-math.sin(toward), math.cos(toward), 0.0])
        shapes, parts, glow = [self.save_mesh(f'puff_{k}.obj', puff_mesh(k)) for k in range(4)], [], float(smoke.get('glow', 0.7))
        for i in range(90):
            t = (i + 0.5) / 90.0
            wide = 0.35 + 2.3 * t ** 0.8                # 烟柱多粗
            c = root + ahead * 13.0 * t ** 1.5 + [0.0, 0.0, 4.2 * t ** 0.62] + wide * (0.45 * rng.normal(0.0, 1.0) * aside + [0.0, 0.0, 0.32 * rng.normal(0.0, 1.0)] + 0.3 * rng.normal(0.0, 1.0) * ahead)
            r = wide * rng.uniform(0.45, 0.8)
            c[2] = max(c[2], 0.4 * r)
            tone = rng.uniform(0.66, 0.86)
            clear = 0.74 + 0.19 * t + rng.uniform(-0.03, 0.03)
            look = visual(f'puff_{i}', [*c, *rng.uniform(-3.1, 3.1, 3)], mesh(shapes[i % 4], [r, r, 0.8 * r]), paint([tone, tone, 0.985 * tone], 0.0), shadows=False)
            # 越透明的东西，Gazebo 算出来的漫反射越暗，淡淡的烟会变成黑的，所以自己加一点亮度
            own = glow * tone * (1.0 - clear)
            look = look.replace('</material>', f'<emissive>{nums([own] * 3)} 1</emissive></material>')
            # 4：热像仪看不到它，见 uav_description/sdf/parts.xacro
            parts.append(look.replace('</visual>', f'<transparency>{clear:.3f}</transparency><visibility_flags>4</visibility_flags></visual>'))
        self.models.append(static_model('smoke', parts))
        self.truth['smoke'] = {'unit': u.id, 'toward': round(math.degrees(toward), 1)}

    def add_people(self):
        for i, p in enumerate(self.scene.get('people', [])):
            x, y = [float(v) for v in p['position']]
            self.models.append(static_model(f'person_{i + 1}', [visual('person', [0] * 6, mesh(self.person), heat=33.5), collision('person', [0, 0, 0.9, 0, 0, 0], cylinder(0.25, 1.8))],
                                            [x, y, 0.03, 0, 0, math.radians(float(p.get('yaw', 0.0)))]))
            self.truth['people'].append([x, y])

    # ---------- 场地 ----------
    def add_land(self):
        """水泥地、路、围墙、主控楼、避雷针、消防水箱、沙箱、路灯"""
        site, parts = self.site, []

        def slab(name, x0, y0, x1, y1, z, color, texture=None, repeat=0.0):
            m = Mesh()
            m.quad([x0, y0, z], [x1, y0, z], [x1, y1, z], [x0, y1, z])
            if texture:
                m.uvs = [(u * (x1 - x0) / repeat, v * (y1 - y0) / repeat) for u, v in m.uvs]
            return visual(name, [0] * 6, mesh(self.save_mesh(f'{name}.obj', m)), paint(color, 0.0, texture), shadows=False)
        stone = self.save_image('stone.png', stone_picture())
        parts.append(slab('yard', -8.0, -4.0, 69.0, 43.0, 0.02, [1, 1, 1], stone, 6.0))
        for i, area in enumerate(((-8.0, 12.4, 69.0, 15.9), (-8.0, 24.1, 69.0, 27.6), (-8.0, -4.0, -4.6, 43.0), (62.6, -4.0, 66.0, 43.0), (-30.0, 24.1, -8.0, 27.6))):
            parts.append(slab(f'road_{i}', *area, 0.03 + 0.002 * i, [0.40, 0.41, 0.42]))
        for i, x in enumerate(np.arange(-6.0, 62.0, 4.0)):              # 路中间的白线
            for k, y in enumerate((14.15, 25.85)):
                parts.append(slab(f'line_{i}_{k}', x, y - 0.07, x + 2.0, y + 0.07, 0.05, [0.92, 0.92, 0.90]))
        wall = paint([0.80, 0.79, 0.74])
        for i, (x, y, a, b) in enumerate(((30.5, -6.0, 81.0, 0.2), (30.5, 54.0, 81.0, 0.2), (71.0, 24.0, 0.2, 60.0), (-10.0, 8.0, 0.2, 28.0), (-10.0, 42.0, 0.2, 24.0))):
            parts += [visual(f'wall_{i}', [x, y, 1.15, 0, 0, 0], box([a, b, 2.3]), wall), collision(f'wall_{i}', [x, y, 1.15, 0, 0, 0], box([a, b, 2.3]))]
        for i, b in enumerate(site.data.get('boxes', [])):
            (x, y), (a, c, h) = [float(v) for v in b['position']], [float(v) for v in b['size']]
            parts += [visual(f'house_{i}', [x, y, 0.5 * h, 0, 0, 0], box([a, c, h]), paint([0.87, 0.86, 0.82])), visual(f'roof_{i}', [x, y, h + 0.1, 0, 0, 0], box([a + 0.3, c + 0.3, 0.2]), paint([0.55, 0.56, 0.57])),
                      collision(f'house_{i}', [x, y, 0.5 * h, 0, 0, 0], box([a, c, h]))]
            for k, dx in enumerate(np.linspace(-0.38, 0.38, 5)):
                parts.append(visual(f'window_{i}_{k}', [x + dx * a, y - 0.5 * c - 0.01, 2.2, 0, 0, 0], box([1.6, 0.03, 1.4]), paint([0.20, 0.27, 0.33], 0.5)))
        steel = paint([0.62, 0.64, 0.66], 0.35)
        for i, (x, y, tall) in enumerate(site.data.get('masts', [])):
            parts += [visual(f'mast_{i}', [x, y, 0.5 * tall, 0, 0, 0], cylinder(0.12, tall), steel), collision(f'mast_{i}', [x, y, 0.5 * tall, 0, 0, 0], cylinder(0.12, tall))]
        for i, x in enumerate((1.0, 21.0, 41.0, 61.0)):                 # 路灯，矮的
            for k, y in enumerate((11.9, 28.1)):
                parts += [visual(f'lamp_{i}_{k}', [x, y, 1.6, 0, 0, 0], cylinder(0.05, 3.2), steel), visual(f'bulb_{i}_{k}', [x, y, 3.25, 0, 0, 0], sphere(0.14), paint([0.95, 0.95, 0.9], 0.2))]
        for k, x in enumerate((16.0, 36.0, 56.0)):                      # 红色的消防沙箱
            parts.append(visual(f'sand_{k}', [x, 17.0, 0.45, 0, 0, 0], box([1.4, 0.7, 0.9]), paint([0.74, 0.12, 0.09], 0.1)))
        parts += [visual('tank', [28.0, 47.5, 1.6, 0, 0, 0], cylinder(3.0, 3.2), paint([0.70, 0.73, 0.76], 0.3)), visual('tank_top', [28.0, 47.5, 3.25, 0, 0, 0], cylinder(3.1, 0.1), steel),
                  collision('tank', [28.0, 47.5, 1.6, 0, 0, 0], cylinder(3.0, 3.2))]
        trench = Mesh()                                                 # 电缆沟的盖板
        for y in (4.6, 28.9, 35.4):
            trench.box((31.0, y, 0.05), (60.0, 0.8, 0.06))
        parts.append(visual('trench', [0] * 6, mesh(self.save_mesh('trench.obj', trench)), paint([0.55, 0.55, 0.53])))
        self.models.append(static_model('land', parts))


# ---------- 网格、贴图 ----------
def puff_mesh(seed, rings=9, sides=14):
    """一团烟：坑坑洼洼的球"""
    rng, m = np.random.default_rng(seed + 40), Mesh()
    waves = [(rng.normal(0.0, 1.0, 3) * rng.uniform(1.5, 4.0), rng.uniform(0.0, 6.28), rng.uniform(0.05, 0.14)) for _ in range(7)]
    grid = np.zeros((rings + 1, sides, 3))
    for i in range(rings + 1):
        for k in range(sides):
            a, b = math.pi * i / rings, 2.0 * math.pi * k / sides
            d = np.array([math.sin(a) * math.cos(b), math.sin(a) * math.sin(b), math.cos(a)])
            grid[i, k] = d * (0.9 + sum(h * math.sin(float(w @ d) + p) for w, p, h in waves))
    base = m._add(grid.reshape(-1, 3), (grid / np.linalg.norm(grid, axis=2, keepdims=True)).reshape(-1, 3))
    for i in range(rings):
        for k in range(sides):
            a, b, c, d = base + i * sides + k, base + (i + 1) * sides + k, base + (i + 1) * sides + (k + 1) % sides, base + i * sides + (k + 1) % sides
            m.faces += ([(a, b, c)] if i < rings - 1 else []) + ([(a, c, d)] if i > 0 else [])
    return m


def door_picture():
    """一扇舱门：浅灰的门板，上下两块百叶，中间一根把手"""
    w, h = 134, 480
    p = np.full((h, w, 3), (222, 222, 216), np.uint8)
    cv2.rectangle(p, (2, 2), (w - 3, h - 3), (150, 150, 146), 3)
    for y0, y1 in ((36, 136), (330, 440)):
        cv2.rectangle(p, (20, y0), (w - 21, y1), (180, 180, 176), -1)
        for y in range(y0 + 6, y1 - 3, 11):
            cv2.line(p, (22, y), (w - 23, y), (96, 98, 98), 4)
    cv2.rectangle(p, (w - 24, 196), (w - 15, 272), (52, 52, 54), -1)
    cv2.fillPoly(p, [np.array([[44, 236], [72, 236], [58, 210]])], (40, 200, 235))
    cv2.polylines(p, [np.array([[44, 236], [72, 236], [58, 210]])], True, (30, 30, 30), 2)
    return p


def rack_picture():
    """门洞里：一层一层的电池簇"""
    w, h = 268, 480
    p = np.full((h, w, 3), 22, np.uint8)
    for x in (10, 140):
        for y in range(14, h - 40, 50):
            cv2.rectangle(p, (x, y), (x + 118, y + 40), (58, 54, 50), -1)
            cv2.rectangle(p, (x + 8, y + 8), (x + 50, y + 20), (120, 92, 40), -1)
            cv2.circle(p, (x + 98, y + 18), 5, (60, 60, 190), -1)
    return p


def fan_picture():
    """液冷机组朝外的那一面：两排风扇"""
    w, h = 400, 460
    p = np.full((h, w, 3), (176, 178, 176), np.uint8)
    cv2.rectangle(p, (4, 4), (w - 5, h - 5), (120, 122, 122), 4)
    for x in (108, 292):
        for y in (118, 330):
            cv2.circle(p, (x, y), 84, (48, 48, 50), -1, cv2.LINE_AA)
            for a in np.arange(5) * 2.0 * math.pi / 5.0:
                q = (int(x + 72 * math.cos(a)), int(y + 72 * math.sin(a)))
                cv2.line(p, (x, y), q, (92, 94, 96), 18, cv2.LINE_AA)
            for r in (30, 56, 82):
                cv2.circle(p, (x, y), r, (140, 142, 144), 2, cv2.LINE_AA)
            cv2.circle(p, (x, y), 16, (120, 122, 124), -1, cv2.LINE_AA)
    return p


def name_picture(text):
    p = np.full((88, 220, 3), (150, 90, 30), np.uint8)
    (w, h), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 2.2, 6)
    cv2.putText(p, text, ((220 - w) // 2, (88 + h) // 2), cv2.FONT_HERSHEY_SIMPLEX, 2.2, (245, 245, 245), 6, cv2.LINE_AA)
    return p


def stone_picture(size=512):
    """水泥地：分块的缝、深浅不一的斑"""
    rng = np.random.default_rng(15)
    value = 0.66 + 0.02 * rng.normal(0.0, 1.0, (size, size)).astype(np.float32)
    for cells, k in ((8, 0.05), (32, 0.03)):
        t = np.pad(rng.random((cells, cells)).astype(np.float32), 1, mode='wrap')
        s = size // cells
        value += k * (cv2.resize(t, None, fx=s, fy=s, interpolation=cv2.INTER_CUBIC)[s:-s, s:-s] - 0.5) * 2.0
    p = (np.clip(value[..., None] * np.array([0.95, 0.98, 1.0]), 0, 1) * 255).astype(np.uint8)
    for k in (0, size // 2):
        cv2.line(p, (k, 0), (k, size), (120, 124, 126), 2)
        cv2.line(p, (0, k), (size, k), (120, 124, 126), 2)
    return p
