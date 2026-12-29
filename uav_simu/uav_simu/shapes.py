import math

import numpy as np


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
def disc_places(length, discs):
    """每一片中心离挂点多远，从上往下。上下两头各留一段金具"""
    pitch = (length - 0.36) / discs
    return [0.18 + pitch * (i + 0.5) for i in range(discs)], pitch


def string_mesh(length, discs, diameter, missing=(), only=None):
    """玻璃伞裙。missing 是缺的几片（从上往下，从 1 数），only 只画这几片"""
    m = Mesh()
    places, pitch = disc_places(length, discs)
    r = 0.5 * diameter
    for i, down in enumerate(places, 1):
        if i in missing or (only is not None and i not in only):
            continue
        top = 0.30 * pitch
        m.lathe([(0.0, top), (0.45 * r, top), (0.93 * r, -0.08 * pitch), (r, -0.20 * pitch), (0.90 * r, -0.24 * pitch),
                 (0.40 * r, -0.12 * pitch), (0.0, -0.12 * pitch)], (0.0, 0.0, -down))
    return m


def cap_mesh(length, discs):
    """钢帽、球头，和伞裙破不破没有关系，一直都在"""
    m = Mesh()
    places, pitch = disc_places(length, discs)
    m.lathe([(0.0, 0.0), (0.018, 0.0), (0.018, -length), (0.0, -length)], sides=8)
    for down in places:
        m.lathe([(0.0, 0.46 * pitch), (0.042, 0.42 * pitch), (0.050, 0.10 * pitch), (0.0, 0.10 * pitch)], (0.0, 0.0, -down), 10)
    m.box((0.0, 0.0, -0.06), (0.10, 0.03, 0.14))
    return m
