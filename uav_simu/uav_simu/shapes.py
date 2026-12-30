import math

import numpy as np

from uav_sites.line import disc_places


"""
    用几种基本形状拼网格，写成 OBJ：杆件、管子、旋转体、贴图用的方片
    ---铁塔、绝缘子、导线都是按站点配置现算的，改了配置，场景跟着变
"""


class Mesh:
    def __init__(self):
        self.points = []
        self.normals = []
        self.uvs = []
        self.faces = []     # 每个面三个角，每个角 (点, 贴图坐标, 法向)

    def _add(self, points, normals, uvs=None):
        base = len(self.points)
        self.points += [tuple(p) for p in points]
        self.normals += [tuple(n) for n in normals]
        self.uvs += [tuple(t) for t in uvs] if uvs is not None else [(0.0, 0.0)] * len(points)
        return base

    def quad(self, a, b, c, d):
        """四个角逆时针，法向朝着看的人"""
        a, b, c, d = [np.asarray(p, float) for p in (a, b, c, d)]
        n = np.cross(b - a, d - a)
        n /= max(1e-12, np.linalg.norm(n))
        k = self._add([a, b, c, d], [n] * 4, [(0, 0), (1, 0), (1, 1), (0, 1)])
        self.faces += [(k, k + 1, k + 2), (k, k + 2, k + 3)]

    def beam(self, a, b, width, height=None):
        """两点之间的方杆，铁塔的角钢"""
        a, b = np.asarray(a, float), np.asarray(b, float)
        axis = b - a
        length = np.linalg.norm(axis)
        if length < 1e-6:
            return
        axis /= length
        side = np.cross(axis, [0.0, 0.0, 1.0])
        if np.linalg.norm(side) < 1e-3:
            side = np.cross(axis, [1.0, 0.0, 0.0])
        side /= np.linalg.norm(side)
        up = np.cross(side, axis)
        w, h = 0.5 * width, 0.5 * (height or width)
        ring = [side * w + up * h, side * w - up * h, -side * w - up * h, -side * w + up * h]
        for i in range(4):
            p, q = ring[i], ring[(i + 1) % 4]
            self.quad(a + q, b + q, b + p, a + p)
        self.quad(a + ring[0], a + ring[3], a + ring[2], a + ring[1])
        self.quad(b + ring[0], b + ring[1], b + ring[2], b + ring[3])

    def box(self, center, size):
        x, y, z = center
        self.beam([x - 0.5 * size[0], y, z], [x + 0.5 * size[0], y, z], size[1], size[2])

    def tube(self, points, radius, sides=6):
        """沿折线的圆管，导线"""
        points = [np.asarray(p, float) for p in points]
        rings = []
        for i, p in enumerate(points):
            axis = points[min(i + 1, len(points) - 1)] - points[max(i - 1, 0)]
            axis /= np.linalg.norm(axis)
            side = np.cross(axis, [0.0, 0.0, 1.0])
            if np.linalg.norm(side) < 1e-3:
                side = np.cross(axis, [1.0, 0.0, 0.0])
            side /= np.linalg.norm(side)
            up = np.cross(side, axis)
            normals = [math.cos(t) * side + math.sin(t) * up for t in np.linspace(0, 2 * math.pi, sides, endpoint=False)]
            rings.append(self._add([p + radius * n for n in normals], normals))
        for a, b in zip(rings, rings[1:]):
            for k in range(sides):
                m = (k + 1) % sides
                self.faces += [(a + k, b + m, b + k), (a + k, a + m, b + m)]

    def lathe(self, profile, origin=(0.0, 0.0, 0.0), sides=16):
        """旋转体，profile 是从上往下的 [(半径, 高度), ...]，绝缘子的伞裙"""
        for (r0, z0), (r1, z1) in zip(profile, profile[1:]):
            slope = np.array([z0 - z1, r1 - r0])
            slope = slope / max(1e-12, np.linalg.norm(slope))
            top, bottom, normals = [], [], []
            for t in np.linspace(0, 2 * math.pi, sides, endpoint=False):
                c, s = math.cos(t), math.sin(t)
                top.append([origin[0] + r0 * c, origin[1] + r0 * s, origin[2] + z0])
                bottom.append([origin[0] + r1 * c, origin[1] + r1 * s, origin[2] + z1])
                normals.append([slope[0] * c, slope[0] * s, slope[1]])
            a, b = self._add(top, normals), self._add(bottom, normals)
            for k in range(sides):
                m = (k + 1) % sides
                if r0 > 1e-6:
                    self.faces.append((a + k, b + m, a + m))
                if r1 > 1e-6:
                    self.faces.append((a + k, b + k, b + m))

    def convex(self, corners, middle):
        """一个面，法向背着 middle"""
        a, b, c = [np.asarray(p, float) for p in corners[:3]]
        out = np.dot(np.cross(b - a, c - a), np.mean(corners, axis=0) - middle) > 0
        self.quad(*(corners if out else corners[::-1]))

    def turn_faces(self, first=0):
        """面的方向和顶点的法向不一致的，翻过来"""
        for i in range(first, len(self.faces)):
            a, b, c = self.faces[i]
            p, q, r = [np.asarray(self.points[k]) for k in (a, b, c)]
            if np.dot(np.cross(q - p, r - p), np.sum([self.normals[k] for k in (a, b, c)], axis=0)) < 0:
                self.faces[i] = (a, c, b)

    def save(self, path):
        with open(path, 'w', encoding='utf-8') as f:
            f.write('o mesh\n')
            f.writelines('v %.4f %.4f %.4f\n' % p for p in self.points)
            f.writelines('vt %.4f %.4f\n' % t for t in self.uvs)
            f.writelines('vn %.3f %.3f %.3f\n' % n for n in self.normals)
            f.writelines('f %d/%d/%d %d/%d/%d %d/%d/%d\n' % tuple(v + 1 for v in (a, a, a, b, b, b, c, c, c)) for a, b, c in self.faces)
        return path


# ---------- 铁塔 ----------
def tower_mesh(shape):
    """格构式铁塔，尺寸取自站点配置里的 tower。线路沿 x，横担沿 y"""
    m = Mesh()
    height, base = float(shape['height']), 0.5 * float(shape['width'])
    waist_z = float(shape['arms'][0]['z']) - 2.0
    waist, top = 0.55 * base, 0.35 * base

    def half(z):
        if z < waist_z:
            return base + (waist - base) * z / waist_z
        return waist + (top - waist) * (z - waist_z) / (height - waist_z)

    def corner(z, k):
        w = half(z)
        return np.array([(1, 1), (-1, 1), (-1, -1), (1, -1)][k % 4] + (0,), float) * w + [0, 0, z]

    levels = [0.0]
    while levels[-1] < height - 0.5:
        z = levels[-1]
        levels.append(min(height, z + max(1.2, 1.9 * half(z))))
    for z0, z1 in zip(levels, levels[1:]):
        for k in range(4):
            m.beam(corner(z0, k), corner(z1, k), 0.14)
            m.beam(corner(z1, k), corner(z1, k + 1), 0.07)
            m.beam(corner(z0, k), corner(z1, k + 1), 0.07)
            m.beam(corner(z0, k + 1), corner(z1, k), 0.07)
    # 横担：下面两根平的，上面两根斜拉到塔身
    for arm in shape['arms']:
        z, reach = float(arm['z']), float(arm['half'])
        for s in (1.0, -1.0):
            tip = np.array([0.0, s * reach, z])
            w = half(z)
            low = [np.array([w, s * w, z]), np.array([-w, s * w, z])]
            up = [np.array([half(z + 1.6), s * half(z + 1.6), min(height, z + 1.6)]),
                  np.array([-half(z + 1.6), s * half(z + 1.6), min(height, z + 1.6)])]
            for a in low:
                m.beam(a, tip, 0.10)
            for a in up:
                m.beam(a, tip, 0.08)
            n = 4
            for i in range(n):
                t0, t1 = i / n, (i + 1) / n
                p = [low[k] + (tip - low[k]) * t0 for k in (0, 1)]
                q = [low[k] + (tip - low[k]) * t1 for k in (0, 1)]
                u = [up[k] + (tip - up[k]) * t0 for k in (0, 1)]
                m.beam(p[0], q[1], 0.05)
                m.beam(p[0], u[0], 0.05)
                m.beam(p[1], u[1], 0.05)
                if i:
                    m.beam(p[0], p[1], 0.05)
    # 地线支架
    for s in (1.0, -1.0):
        m.beam([0.0, 0.0, height - 0.8], [0.0, 1.2 * s, height], 0.08)
    return m


# ---------- 绝缘子串 ----------
def string_mesh(string, missing=(), only=None):
    """玻璃伞裙。missing 是缺的几片（从上往下，从 1 数），only 只画这几片"""
    m = Mesh()
    places, pitch = disc_places(string)
    r = 0.5 * float(string['diameter'])
    for i, down in enumerate(places, 1):
        if i in missing or (only is not None and i not in only):
            continue
        top = 0.30 * pitch
        m.lathe([(0.0, top), (0.45 * r, top), (0.93 * r, -0.08 * pitch), (r, -0.20 * pitch), (0.90 * r, -0.24 * pitch),
                 (0.40 * r, -0.12 * pitch), (0.0, -0.12 * pitch)], (0.0, 0.0, -down))
    return m


def cap_mesh(string):
    """钢帽、球头，和伞裙破不破没有关系，一直都在"""
    m = Mesh()
    places, pitch = disc_places(string)
    length = float(string['length'])
    m.lathe([(0.0, 0.0), (0.018, 0.0), (0.018, -length), (0.0, -length)], sides=8)
    for down in places:
        m.lathe([(0.0, 0.46 * pitch), (0.042, 0.42 * pitch), (0.050, 0.10 * pitch), (0.0, 0.10 * pitch)], (0.0, 0.0, -down), 10)
    m.box((0.0, 0.0, -0.06), (0.10, 0.03, 0.14))
    return m


# ---------- 光伏 ----------
def flat(points, z):
    """板面上的几个角（u, v），离板面 z"""
    return [[u, v, z] for u, v in points]


def modules_mesh(site, out=0.0):
    """一个支架上的全部组件，贴图一块一张。坐标是 (u, v, 离板面多远)"""
    m = Mesh()
    for upper in range(2):
        for c in range(site.columns):
            u0, v0, u1, v1 = site.cell_box(c, upper)
            m.quad(*flat([(u0, v0), (u1, v0), (u1, v1), (u0, v1)], out))
    return m


def frames_mesh(site, width=0.03, out=0.004):
    """组件的铝边框。比电池片凉一些，热像图里看得出一格一格"""
    m = Mesh()
    for upper in range(2):
        for c in range(site.columns):
            u0, v0, u1, v1 = site.cell_box(c, upper)
            for a, b, d, e in ((u0, v0, u1, v0 + width), (u0, v1 - width, u1, v1), (u0, v0, u0 + width, v1), (u1 - width, v0, u1, v1)):
                m.quad(*flat([(a, b), (d, b), (d, e), (a, e)], out))
    return m


def support_mesh(site):
    """背板、檩条、立柱。坐标和组件一样，z 朝下是板子背面"""
    m = Mesh()
    w, s = site.table_width, site.slope
    m.quad(*flat([(0.0, s), (w, s), (w, 0.0), (0.0, 0.0)], -0.035))
    for v in (0.2 * s, 0.8 * s):
        m.beam([0.0, v, -0.09], [w, v, -0.09], 0.06, 0.10)
    down = np.array([0.0, -site.up[2], -site.normal[2]])        # map 里的正下方，换到板面坐标系
    for k in range(6):
        u = w * (k + 0.5) / 6.0
        for v in (0.25 * s, 0.75 * s):
            top = np.array([u, v, -0.12])
            height = site.bottom + v * site.up[2] - 0.12
            m.beam(top, top + down * height / np.linalg.norm(down), 0.10)
    return m


def blob_mesh(center, size, z, rng, points=18):
    """一滩东西：不规则的一片，鸟粪、泥、草叶子"""
    m = Mesh()
    wave = 1.0 + 0.28 * np.interp(np.arange(points), np.linspace(0, points, 9), np.append(v := rng.uniform(-1.0, 1.0, 8), v[0]))
    a = np.arange(points) / points * 2.0 * math.pi
    ring = [[center[0] + 0.5 * size[0] * r * math.cos(t), center[1] + 0.5 * size[1] * r * math.sin(t), z] for r, t in zip(wave, a)]
    base = m._add([[center[0], center[1], z], *ring], [[0.0, 0.0, 1.0]] * (points + 1))
    m.faces += [(base, base + 1 + k, base + 1 + (k + 1) % points) for k in range(points)]
    return m


def crack_mesh(box, z, rng, width=0.012):
    """碎了的玻璃：从一个点往四面裂开"""
    m = Mesh()
    u0, v0, u1, v1 = box
    start = np.array([u0 + 0.4 * (u1 - u0), v0 + 0.45 * (v1 - v0)])
    for k in range(11):
        a, p = 2.0 * math.pi * (k + rng.uniform(-0.3, 0.3)) / 11.0, start.copy()
        for _ in range(9):
            q = p + 0.16 * np.array([math.cos(a), math.sin(a)])
            if not (u0 + 0.03 < q[0] < u1 - 0.03 and v0 + 0.03 < q[1] < v1 - 0.03):
                break
            side = 0.5 * width * np.array([-math.sin(a), math.cos(a)])
            m.quad(*flat([p - side, q - side, q + side, p + side], z))
            p, a = q, a + rng.uniform(-0.45, 0.45)
    return m


# ---------- 风机 ----------
def blade_mesh(site, rotor, blade, step=0.5, points=48):
    """一片叶片，直接写 map 里的坐标。贴图：横着是沿翼型绕一圈的弧长（从后缘经过背风面、前缘、迎风面回来），竖着是从叶根到叶尖"""
    m = Mesh()
    rs = np.append(np.arange(site.root, site.radius - 0.2, step), site.radius)
    rings = [np.vstack([o := rotor.outline(blade, r, points), o[:1]]) for r in rs]
    base = []
    for r, ring in zip(rs, rings):
        around = np.roll(ring[:-1], -1, 0) - np.roll(ring[:-1], 1, 0)
        axis = rotor.axes(blade)[0]
        n = np.cross(around, axis)
        n /= np.maximum(1e-9, np.linalg.norm(n, axis=1, keepdims=True))
        if np.dot(n[points // 4], ring[points // 4] - ring[:-1].mean(0)) < 0:
            n = -n
        length = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(ring, axis=0), axis=1))])
        v = (r - site.root) / (site.radius - site.root)
        base.append(m._add(ring, np.vstack([n, n[:1]]), [(k / length[-1], v) for k in length]))
    for a, b in zip(base, base[1:]):
        for k in range(points):
            m.faces += [(a + k, a + k + 1, b + k + 1), (a + k, b + k + 1, b + k)]
    m.turn_faces()
    return m


def solid_mesh(site, rotor):
    """塔筒、机舱、轮毂罩"""
    m = Mesh()
    x, y = site.position
    h, (r0, r1) = site.tower_height, site.tower_radius
    rings = [(1.0, 1.0)]
    for k in (2.0 / 3.0, 1.0 / 3.0):        # 两道法兰
        rings += [(k + 0.003, k + 0.003), (k + 0.003, k), (k - 0.003, k), (k - 0.003, k - 0.003)]
    rings.append((0.0, 0.0))
    profile = [(0.0, h)] + [(r0 + (r1 - r0) * at + (0.05 if i % 4 in (2, 3) and 0 < i < len(rings) - 1 else 0.0), h * at)
                            for i, (at, _) in enumerate(rings)]
    m.lathe(profile, (x, y, 0.0), 40)
    length, width, height = site.nacelle
    n, w, q = rotor.n, rotor.w, rotor.q
    front = rotor.hub - site.hub_radius * n
    # 机舱：沿主轴的几个截面，前后收一点
    parts = [(0.0, 0.72), (0.6, 0.95), (0.75 * length, 1.0), (length, 0.82)]
    corners = []
    for back, k in parts:
        c = front - back * n
        corners.append([c + 0.5 * width * k * sy * q + 0.5 * height * k * sz * w for sy, sz in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
    middle = front - 0.5 * length * n
    for a, b in zip(corners, corners[1:]):
        for k in range(4):
            m.convex([a[k], b[k], b[(k + 1) % 4], a[(k + 1) % 4]], middle)
    m.convex(corners[0], middle)
    m.convex(corners[-1], middle)
    # 轮毂罩：半个椭球，加一段圆柱
    rows = []
    for at, r in [(-site.hub_radius, 0.96), (0.0, 1.0)] + [(1.55 * site.hub_radius * math.sin(a), math.cos(a)) for a in np.linspace(0.25, math.pi / 2.0, 7)]:
        rows.append((at, max(0.0, r) * site.hub_radius))
    sides = 28
    base = []
    for i, (at, r) in enumerate(rows):
        ring, normals = [], []
        slope = (rows[min(i + 1, len(rows) - 1)][1] - rows[max(i - 1, 0)][1]) / max(1e-6, rows[min(i + 1, len(rows) - 1)][0] - rows[max(i - 1, 0)][0])
        for k in range(sides):
            t = 2.0 * math.pi * k / sides
            d = math.cos(t) * w + math.sin(t) * q
            ring.append(rotor.hub + at * n + r * d)
            v = d - slope * n
            normals.append(v / np.linalg.norm(v))
        base.append(m._add(ring, normals))
    for a, b in zip(base, base[1:]):
        for k in range(sides):
            j = (k + 1) % sides
            m.faces += [(a + k, a + j, b + j), (a + k, b + j, b + k)]
    m.turn_faces()
    return m
