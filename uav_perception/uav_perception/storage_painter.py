import math

import cv2
import numpy as np

from uav_perception.camera import yaw_rotation
from uav_perception.feeder_painter import FINE, HEIGHT, IGNORE, WIDTH, Stage, camera_at
from uav_perception.storage import CELLS, door_patch

"""
    画训练用的图：储能站里的几个电池舱，从无人机上斜着往下看；有的门开着，有的舱在冒烟
    ---舱的大小、颜色、门的样子、门开多大、烟的浓淡颜色形状、地面、光照、影子都在很大的范围里随便变
    ---和仿真里的场景是两套画法，没有共用代码，免得只认得仿真里的样子
"""


class Yard(Stage):
    """舱的面很大，门、百叶是画在面上的，不能按远近乱排：一个舱一个舱地画，每个舱先画面，再画面上的东西"""

    def __init__(self, rng):
        super().__init__(rng)
        self.things = []                                    # [(中心, 画的函数)]

    def poly(self, image, camera, points, color, alpha=1.0):
        uv, depth = camera.project(points)
        if (depth < 0.6).any():
            return
        shape = np.round(np.clip(uv, -4e3, 4e3) * FINE * 16.0).astype(np.int32)
        color = tuple(float(v) for v in np.clip(color, 0, 255))
        if alpha >= 1.0:
            cv2.fillConvexPoly(image, shape, color, cv2.LINE_8, 4)
            return
        x, y, w, h = cv2.boundingRect(shape // 16)
        x0, y0, x1, y1 = max(0, x), max(0, y), min(image.shape[1], x + w + 1), min(image.shape[0], y + h + 1)
        if x1 <= x0 or y1 <= y0:
            return
        part = image[y0:y1, x0:x1]
        over = part.copy()
        cv2.fillConvexPoly(over, shape - np.array([x0 * 16, y0 * 16]), color, cv2.LINE_8, 4)
        cv2.addWeighted(over, alpha, part, 1.0 - alpha, 0.0, dst=part)

    def solid(self, center, size, r, color, details=None, behind=None):
        """一个长方体。details(image, camera) 画面上的东西，behind 先画挡在后面的东西"""
        c, h = np.asarray(center, float), 0.5 * np.asarray(size, float)
        first = len(self.faces)
        self.box(c, size, r, color)                         # 影子也靠它
        faces = self.faces[first:]

        def draw(image, camera):
            if behind:
                behind(image, camera)
            for p, n, shade, _ in faces:
                if n @ (p[0] - camera.t) < 0.0:
                    self.poly(image, camera, p, shade * self.light(n))
            if details:
                details(image, camera)
        self.things.append((c - [0, 0, h[2]], draw))

    def drum(self, at, radius, tall, color, bands=()):
        """圆的罐子、柱子：从一边亮到另一边暗，慢慢过渡，不细看也像一团灰烟。bands 是上面一圈一圈的颜色 [(从多高, 到多高, 颜色)]"""
        at, n = np.array([at[0], at[1], 0.0]), 32 if radius > 0.6 else 16
        self.box(at + [0.0, 0.0, 0.5 * tall], [1.6 * radius, 1.6 * radius, tall], np.eye(3), color)        # 只用来算影子
        t = np.arange(n + 1) / n * 2.0 * math.pi
        ring = at + radius * np.stack([np.cos(t), np.sin(t), np.zeros(n + 1)], 1)

        def draw(image, camera):
            for k in range(n):
                m = 0.5 * (t[k] + t[k + 1])
                out = np.array([math.cos(m), math.sin(m), 0.0])
                if out @ (ring[k] - camera.t) < 0.0:
                    for low, high, tone in ((0.0, tall, color), *bands):
                        self.poly(image, camera, [ring[k] + [0, 0, low], ring[k + 1] + [0, 0, low], ring[k + 1] + [0, 0, high], ring[k] + [0, 0, high]], np.asarray(tone) * self.light(out))
            if camera.t[2] > tall:
                self.poly(image, camera, ring[:-1] + [0.0, 0.0, tall], np.asarray(color) * self.light(np.array([0.0, 0.0, 1.0])))
        self.things.append((at, draw))

    def through(self, image, camera, hole, draw):
        """只在 hole 这个洞里面画"""
        uv, depth = camera.project(hole)
        if (depth < 0.6).any():
            return
        mask, over = np.zeros(image.shape[:2], np.uint8), image.copy()
        cv2.fillConvexPoly(mask, np.round(np.clip(uv, -4e3, 4e3) * FINE * 16.0).astype(np.int32), 255, cv2.LINE_8, 4)
        draw(over)
        cv2.copyTo(over, mask, image)

    def shoot(self, camera):
        w, h = WIDTH * FINE, HEIGHT * FINE
        k = np.array([[camera.fx, 0, camera.cx], [0, camera.fy, camera.cy], [0, 0, 1.0]])
        r = camera.r.T
        m = k @ np.stack([r[:, 0], r[:, 1], -r @ (camera.t - [*self.corner, 0.0])], 1)
        m = np.diag([FINE, FINE, 1.0]) @ m @ np.diag([1.0 / 12.0, 1.0 / 12.0, 1.0])
        image = cv2.warpPerspective(self.texture, m, (w, h), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        self.sky(image, camera)
        for _, draw in sorted(self.things, key=lambda t: -float(np.linalg.norm(t[0][:2] - camera.t[:2]))):
            draw(image, camera)
        return cv2.resize(image, (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA)

    def sky(self, image, camera):
        """地平线以上：天，有时有云"""
        v = np.arange(image.shape[0])
        up = camera.r @ np.stack([np.zeros(len(v)), (v / FINE - camera.cy) / camera.fy, np.ones(len(v))])
        rows = int((up[2] > -0.012).sum())
        if rows < 1:
            return
        rng = self.rng
        top, low = np.array([rng.uniform(170, 250), rng.uniform(150, 215), rng.uniform(110, 200)]), np.array([1.0, 1.0, 1.0]) * rng.uniform(180, 245)
        t = np.linspace(0.0, 1.0, rows)[:, None, None]
        image[:rows] = np.clip(top * (1 - t) + low * t, 0, 255)


def grid_noise(rng, size, cells, octaves=4, fall=0.55):
    """几层粗细不同的噪声，0 到 1"""
    w, h = size
    out, weight, total = np.zeros((h, w), np.float32), 1.0, 0.0
    for k in range(octaves):
        n = max(2, int(cells * 2 ** k))
        out += weight * cv2.resize(rng.random((max(2, int(n * h / w)) + 1, n + 1)).astype(np.float32), (w, h), interpolation=cv2.INTER_CUBIC)
        total += weight
        weight *= fall
    out /= total
    return np.clip((out - out.min()) / max(1e-6, float(np.ptp(out))), 0.0, 1.0)


# ---------- 电池舱 ----------
class Cabin:
    """一个舱：两条长边上有门，有的门开着"""

    def __init__(self, stage, at, yaw, look):
        rng = stage.rng
        self.stage, self.look, self.at, self.yaw = stage, look, np.array([*at, 0.0]), yaw
        self.r = yaw_rotation(yaw)
        long, wide, tall = look['size']
        self.base = look['base']
        self.doors = []                                     # (中心, 朝向, 宽, 高, 开着没有, 两扇各开多少)
        n, w = look['count'], look['door'][0]
        gap = (long - n * w) / (n + 1)
        for s in (-1.0, 1.0):
            for k in range(n):
                x = -0.5 * long + gap + 0.5 * w + k * (w + gap)
                turn = (0.0, 0.0)
                if rng.random() < 0.22:                     # 开着的：一扇或者两扇，开多大都有
                    wide_open = [math.radians(v) for v in np.minimum(rng.uniform(18.0, 175.0, 2), 175.0)]
                    turn = (wide_open[0], wide_open[1] if rng.random() < 0.5 and not look['single'] else 0.0)
                    if rng.random() < 0.5 and not look['single']:
                        turn = turn[::-1]
                elif rng.random() < 0.08:                   # 虚掩着的，说不清
                    turn = (math.radians(rng.uniform(5.0, 16.0)), 0.0)
                self.doors.append((np.array([x, s * 0.5 * wide, self.base + look['door'][2] + 0.5 * look['door'][1]]), s, turn))
        self.things = self.furnish(rng)
        stage.solid(self.place([0.0, 0.0, 0.5 * self.base]), [long + 0.4, wide + 0.3, self.base], self.r, look['stone'])
        stage.solid(self.place([0.0, 0.0, self.base + 0.5 * tall]), look['size'], self.r, look['color'], self.details, lambda image, camera: self.fittings(image, camera, False))

    def place(self, p):
        return self.at + np.asarray(p, float) @ self.r.T

    def furnish(self, rng):
        """舱顶的口子、两头的机组"""
        long, wide, tall = self.look['size']
        out = []
        for _ in range(rng.integers(0, 4)):
            a = rng.uniform(0.3, 1.0, 2)
            out.append((np.array([rng.uniform(-0.4, 0.4) * long, rng.uniform(-0.2, 0.2) * wide, self.base + tall + 0.06]), [*a, rng.uniform(0.06, 0.4)], self.look['trim'] * rng.uniform(0.8, 1.2)))
        for s in (-1.0, 1.0):
            if rng.random() < 0.6:
                deep = rng.uniform(0.15, 0.6)
                out.append((np.array([s * (0.5 * long + 0.5 * deep), 0.0, self.base + rng.uniform(0.4, 0.55) * tall]), [deep, rng.uniform(0.4, 0.9) * wide, rng.uniform(0.4, 0.9) * tall], self.look['trim'] * rng.uniform(0.8, 1.2)))
        return out

    def details(self, image, camera):
        stage, look, (long, wide, tall) = self.stage, self.look, self.look['size']
        eye = (camera.t - self.at) @ self.r

        def quad(points, color, alpha=1.0, onto=image):
            stage.poly(onto, camera, [self.place(p) for p in points], color, alpha)

        def inside(hole, draw):
            stage.through(image, camera, [self.place(p) for p in hole], draw)
        for s in (-1.0, 1.0):
            if eye[1] * s < 0.5 * wide + 0.3:
                continue
            light = stage.light(self.r @ np.array([0.0, s, 0.0]))
            y = s * (0.5 * wide + 0.01)

            def plate(x0, x1, z0, z1, color, alpha=1.0, off=0.0):
                quad([[x0, y + s * off, z0], [x1, y + s * off, z0], [x1, y + s * off, z1], [x0, y + s * off, z1]], np.asarray(color) * light, alpha)
            if look['rib']:                                 # 波纹板
                for x in np.arange(-0.5 * long, 0.5 * long, look['rib']):
                    plate(x, x + 0.4 * look['rib'], self.base, self.base + tall, look['color'] * 0.9)
            order = sorted((d for d in self.doors if d[1] == s), key=lambda d: -abs(eye[0] - d[0][0]))       # 远的先画
            for c, _, turn in order:
                self.door(quad, plate, inside, c, s, turn, light)
            for z in (self.base + 0.05, self.base + tall - 0.06):
                plate(-0.5 * long, 0.5 * long, z - 0.05, z + 0.05, look['trim'])
            for x in (-0.5 * long, 0.5 * long - look['post']) if look['post'] else ():      # 两头的角柱
                plate(x, x + look['post'], self.base, self.base + tall, look['trim'] * look['dark'])
            for x, size, color in look['marks']:            # 字牌：多半在门上面，也有贴在别处的
                z = self.base + tall - 0.04 - size[1]
                plate(x * s, x * s + size[0], z, z + size[1], color)
                for k in np.arange(0.18, 0.8, 0.17):        # 牌上的字
                    plate(x * s + k * size[0], x * s + (k + 0.1) * size[0], z + 0.25 * size[1], z + 0.75 * size[1], 255.0 - np.asarray(color) if min(color) > 90 else [235, 235, 235])
            if look['shade']:                               # 旁边的东西的影子落在这一面上，一大块
                a, b = sorted(stage.rng.uniform(-0.5, 0.5, 2) * long)
                quad([[a, y, self.base], [b, y, self.base], [b + 0.3, y, self.base + tall * stage.rng.uniform(0.4, 1.0)], [a + 0.3, y, self.base + tall * stage.rng.uniform(0.4, 1.0)]], [10, 10, 10], 0.75 * (1.0 - stage.soft))
        self.fittings(image, camera, True)

    def fittings(self, image, camera, near):
        """舱顶的口子、两头的机组。在舱后面的那些（near 是 False）要先画"""
        eye, half = (camera.t - self.at) @ self.r, 0.5 * self.look['size'][0]

        def quad(points, color):
            self.stage.poly(image, camera, [self.place(p) for p in points], color)
        for c, size, color in self.things:
            if near == (abs(c[0]) > half and eye[0] * np.sign(c[0]) < half):
                continue
            h = 0.5 * np.asarray(size)
            for a in range(3):
                b, d = (a + 1) % 3, (a + 2) % 3
                for s in (-1.0, 1.0):
                    if (eye[a] - c[a]) * s <= h[a]:
                        continue
                    p = []
                    for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                        v = np.zeros(3)
                        v[a], v[b], v[d] = s * h[a], i * h[b], j * h[d]
                        p.append(c + v)
                    n = np.zeros(3)
                    n[a] = s
                    quad(p, color * self.stage.light(self.r @ n))
                    if a == 0 and size[2] > 0.8:            # 机组的风扇
                        for i in np.arange(-h[1] + 0.35, h[1] - 0.2, 0.7):
                            for j in np.arange(-h[2] + 0.35, h[2] - 0.2, 0.7):
                                t = np.arange(12) / 12.0 * 2.0 * math.pi
                                quad([c + [s * (h[0] + 0.01), i + 0.28 * math.cos(q), j + 0.28 * math.sin(q)] for q in t], color * 0.35)

    def door(self, quad, plate, inside, c, s, turn, light):
        rng, look = np.random.default_rng(int(abs(c[0]) * 1000) * 2 + int(s > 0)), self.look
        w, h = look['door'][0], look['door'][1]
        x0, x1, z0, z1 = c[0] - 0.5 * w, c[0] + 0.5 * w, c[2] - 0.5 * h, c[2] + 0.5 * h
        plate(x0 - 0.02, x1 + 0.02, z0 - 0.02, z1 + 0.02, look['seam'])
        if max(turn) > 0.0:                                 # 门洞：黑的，里面有架子、有电池，亮一点暗一点都有
            plate(x0, x1, z0, z1, np.ones(3) * look['inner'])
            y, n = c[1] - s * rng.uniform(0.05, 0.7), int(rng.integers(1, 4))
            step = (x1 - x0) / n

            def racks(onto):
                for i in range(-2, n + 2):                  # 斜着看进去，左右、上下都要多画一些
                    for z in np.arange(z0 - 0.6, z1 + 0.6, look['shelf']):
                        x, k = x0 + i * step, rng.uniform(0.7, 1.4)
                        quad([[x + 0.06, y, z], [x + step - 0.06, y, z], [x + step - 0.06, y, z + 0.8 * look['shelf']], [x + 0.06, y, z + 0.8 * look['shelf']]], look['rack'] * k * (0.35 + 0.4 * light), 1.0, onto)
            inside([[x0, c[1], z0], [x1, c[1], z0], [x1, c[1], z1], [x0, c[1], z1]], racks)
            # 里面靠上、靠边的地方被门框挡住
            plate(x0, x1, z1 - 0.06, z1, look['seam'])
        for side, a in zip((-1.0, 1.0), turn):              # 两扇
            if look['single'] and side > 0:
                continue
            wide = w if look['single'] else 0.5 * w
            hinge = np.array([c[0] + side * 0.5 * w, c[1] + s * 0.02, 0.0])
            along, out = np.array([-side, 0.0, 0.0]), np.array([0.0, s, 0.0])
            d = math.cos(a) * along + math.sin(a) * out
            n = math.cos(a) * out - math.sin(a) * along
            shade = self.stage.light(self.r @ n)

            def leaf(u0, u1, v0, v1, color, lift=0.0):
                p = [hinge + u * wide * d + [0, 0, z0 + v * h] + lift * n for u, v in ((u0, v0), (u1, v0), (u1, v1), (u0, v1))]
                quad(p, np.asarray(color) * (shade if a < 1.6 else 0.9 * shade))
            leaf(0.01, 0.985, 0.0, 1.0, look['leaf'] * (1.0 if a < 1.55 else look['back']))
            if a < 1.55:
                for v0, v1 in look['louvre']:
                    for v in np.arange(v0, v1, 0.028):
                        leaf(0.16, 0.84, v, v + 0.013, look['leaf'] * 0.5, 0.005)
                leaf(0.86, 0.92, 0.42, 0.56, look['handle'], 0.01)
                if look['sticker'] is not None:
                    leaf(0.4, 0.6, 0.48, 0.55, look['sticker'], 0.006)

    def marks(self, camera):
        """[(门的几何, 开着没有)]，太斜、太远的不要；虚掩着的说不清"""
        out, eye = [], (camera.t - self.at) @ self.r
        w, h = self.look['door'][0], self.look['door'][1]
        for c, s, turn in self.doors:
            d = eye - c
            far = float(np.linalg.norm(d))
            if d[1] * s < 0.22 * far or far > 17.0:
                continue
            most = math.degrees(max(turn))
            label = 1 if most >= 18.0 else 0 if most < 4.0 else IGNORE
            out.append((self.place(c), self.yaw + s * 0.5 * math.pi, w, h, label))
        return out


def cabin_look(rng):
    long = rng.uniform(4.5, 13.0)
    count = int(np.clip(round(long / rng.uniform(1.0, 2.2)), 2, 9))
    tall = rng.uniform(2.4, 3.2)
    wide = min(rng.uniform(0.8, 1.7), 0.94 * long / count)
    white = np.array([1.0, 1.0, 1.0]) * rng.uniform(170, 250) + rng.normal(0, 5, 3)
    color = white if rng.random() < 0.75 else np.array([[150, 120, 80], [120, 140, 110], [175, 165, 150], [90, 95, 100], [60, 110, 70], [160, 100, 40]][rng.integers(0, 6)], float) * rng.uniform(0.8, 1.3)
    leaf = color * rng.uniform(0.85, 1.12) + rng.normal(0, 4, 3)
    if rng.random() < 0.12:                                 # 门和舱不是一个颜色，也有深色的门
        leaf = np.array([rng.uniform(40, 200)] * 3) + rng.normal(0, 15, 3)
    louvre = [(rng.uniform(0.04, 0.10), rng.uniform(0.18, 0.4)), (rng.uniform(0.62, 0.78), rng.uniform(0.86, 0.95))]
    louvre = [k for k in louvre if rng.random() < 0.65] if rng.random() < 0.9 else [(0.05, 0.95)]
    gap, marks = (long - count * wide) / (count + 1), []
    for _ in range(rng.integers(0, 4)):
        size = (rng.uniform(0.35, 0.9), rng.uniform(0.12, 0.3))
        above = -0.5 * long + gap + 0.5 * wide + int(rng.integers(0, count)) * (wide + gap) - 0.5 * size[0] + rng.normal(0, 0.1)
        plain = [[150, 70, 20], [40, 40, 190], [60, 130, 40], [30, 30, 30], [235, 235, 235], [40, 200, 235]]
        marks.append((above if rng.random() < 0.7 else rng.uniform(-0.5, 0.4) * long, size, np.array(plain[rng.integers(0, 6)], float) * rng.uniform(0.7, 1.1)))
    return {'size': [long, rng.uniform(2.2, 2.7), tall], 'base': rng.uniform(0.05, 0.7), 'color': color, 'stone': np.ones(3) * rng.uniform(110, 190), 'trim': color * rng.uniform(0.6, 1.05),
            'count': count, 'door': (wide, rng.uniform(0.68, 0.88) * tall, rng.uniform(0.08, 0.25)), 'single': rng.random() < 0.3, 'seam': leaf * rng.uniform(0.35, 0.8), 'leaf': leaf, 'louvre': louvre,
            'handle': np.ones(3) * (rng.uniform(20, 70) if rng.random() < 0.7 else rng.uniform(180, 240)), 'sticker': [40, 200, 235] if rng.random() < 0.5 else None, 'back': rng.uniform(0.7, 1.1),
            'inner': rng.uniform(8, 60), 'rack': np.array([[70, 65, 60], [110, 110, 112], [120, 90, 45], [60, 60, 62], [45, 80, 50]][rng.integers(0, 5)], float), 'shelf': rng.uniform(0.18, 0.55),
            'rib': rng.uniform(0.12, 0.3) if rng.random() < 0.25 else 0.0, 'marks': marks, 'post': rng.uniform(0.06, 0.2) if rng.random() < 0.6 else 0.0, 'dark': rng.uniform(0.6, 1.1), 'shade': rng.random() < 0.3}


# ---------- 别的东西 ----------
def clutter(stage, reach):
    """路、线、水、箱子、变压器、围墙、灯杆、人"""
    rng = stage.rng

    def strip(p, a, wide, color, alpha=1.0, long=90.0):
        d, n = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
        stage.paint.append(([p - long * d - 0.5 * wide * n, p + long * d - 0.5 * wide * n, p + long * d + 0.5 * wide * n, p - long * d + 0.5 * wide * n], color, alpha))
    for _ in range(rng.integers(0, 3)):                     # 水泥地、碎石地
        p, a = rng.uniform(-10, 10, 2), rng.choice([0.0, 0.5 * math.pi])
        strip(p, a, rng.uniform(4, 40), np.ones(3) * rng.uniform(110, 225) + rng.normal(0, 6, 3), rng.uniform(0.6, 1.0))
    for _ in range(rng.integers(0, 3)):
        p, a, wide = rng.uniform(-18, 18, 2), rng.choice([0.0, 0.5 * math.pi]) + rng.normal(0, 0.03), rng.uniform(2.5, 6.0)
        strip(p, a, wide, np.ones(3) * rng.uniform(60, 150))
        for k in (-0.46, 0.0, 0.46) if rng.random() < 0.6 else ():
            strip(p + k * wide * np.array([-math.sin(a), math.cos(a)]), a, 0.14, [225, 230, 230] if rng.random() < 0.7 else [60, 190, 225])
    for _ in range(rng.integers(0, 4) if rng.random() < 0.5 else 0):    # 积水、浅色的斑，没有烟的时候也有白花花的地方
        c, size = rng.uniform(-14, 14, 2), rng.uniform(0.8, 6.0, 2)
        t = np.arange(20) / 20.0 * 2.0 * math.pi
        wave = 1.0 + 0.2 * np.sin(3.0 * t + rng.uniform(0, 6)) + 0.1 * np.sin(5.0 * t + rng.uniform(0, 6))
        stage.paint.append((c + np.column_stack([np.cos(t) * size[0] * wave, np.sin(t) * size[1] * wave]), np.ones(3) * rng.uniform(90, 240) + rng.normal(0, 8, 3), rng.uniform(0.3, 0.9)))
    for _ in range(rng.integers(0, 5)):                     # 箱子、柜子、沙箱
        size = np.array([rng.uniform(0.5, 3.0), rng.uniform(0.5, 2.4), rng.uniform(0.5, 2.6)])
        color = np.array([[40, 40, 185], [200, 200, 195], [110, 125, 105], [70, 70, 72], [60, 170, 210], [235, 235, 235]][rng.integers(0, 6)], float) * rng.uniform(0.8, 1.1)
        c = rng.uniform(-reach, reach, 2)
        stage.solid([*c, 0.5 * size[2]], size, yaw_rotation(rng.uniform(0, math.pi)), color)
    if rng.random() < 0.4:                                  # 围墙、防火墙
        for _ in range(rng.integers(1, 3)):
            a = rng.choice([0.0, 0.5 * math.pi])
            c = rng.uniform(-reach, reach, 2)
            stage.solid([*c, 1.3], [rng.uniform(5, 30), 0.25, 2.6], yaw_rotation(a), np.ones(3) * rng.uniform(130, 230))
    for _ in range(rng.integers(0, 5)):                     # 灯杆
        c, tall = rng.uniform(-reach, reach, 2), rng.uniform(2.5, 9.0)
        stage.solid([*c, 0.5 * tall], [0.12, 0.12, tall], np.eye(3), np.ones(3) * rng.uniform(80, 200))
    for _ in range(rng.integers(1, 4) if rng.random() < 0.45 else 0):   # 水罐、油罐、筒仓：圆的、灰的，最容易当成烟
        a, far, radius = rng.uniform(0, 2 * math.pi), rng.uniform(0.6, 1.5) * reach, rng.uniform(0.7, 5.0)
        tall = radius * rng.uniform(0.7, 3.0)
        color = np.ones(3) * rng.uniform(110, 245) + rng.normal(0, 7, 3)
        bands = [(z, z + rng.uniform(0.1, 0.4), color * rng.uniform(0.6, 1.1)) for z in rng.uniform(0.0, 0.9, rng.integers(0, 4)) * tall]
        stage.drum([far * math.cos(a), far * math.sin(a)], radius, tall, color, bands)
    for _ in range(rng.integers(0, 3)):                     # 避雷针、电杆
        stage.drum(rng.uniform(-1.3 * reach, 1.3 * reach, 2), rng.uniform(0.08, 0.35), rng.uniform(8.0, 28.0), np.ones(3) * rng.uniform(90, 230))
    for _ in range(rng.integers(1, 3) if rng.random() < 0.3 else 0):    # 房子
        a, far = rng.uniform(0, 2 * math.pi), rng.uniform(0.9, 1.6) * reach
        size = np.array([rng.uniform(6.0, 24.0), rng.uniform(5.0, 12.0), rng.uniform(3.0, 9.0)])
        stage.solid([far * math.cos(a), far * math.sin(a), 0.5 * size[2]], size, yaw_rotation(rng.uniform(0, math.pi)), np.ones(3) * rng.uniform(110, 235) + rng.normal(0, 10, 3))
    for _ in range(rng.integers(0, 3)):                     # 人：几块颜色
        c, r = rng.uniform(-0.7 * reach, 0.7 * reach, 2), yaw_rotation(rng.uniform(0, 6.28))
        stage.solid([*c, 0.42], [0.28, 0.36, 0.84], r, rng.uniform(20, 140, 3))
        stage.solid([*c, 1.12], [0.28, 0.46, 0.56], r, rng.uniform(20, 240, 3))
        stage.solid([*c, 1.55], [0.22, 0.2, 0.26], r, [40, 200, 230] if rng.random() < 0.5 else [70, 90, 140])


# ---------- 烟 ----------
def add_smoke(rng, image, camera, root, sun):
    """
        往图上加一股烟，返回 (图, 每个像素被烟盖住多少)
        ---一串由小变大的团：有的边是软的，加上几层粗细不同的噪声，像真的烟；有的是一片一片半透明的，层层叠起来
    """
    w, h = WIDTH // 2, HEIGHT // 2                          # 缩小一半画，烟没有细节
    n = int(rng.integers(35, 130))
    a, far, up, bend, lift = rng.uniform(0, 2 * math.pi), rng.uniform(1.0, 16.0), rng.uniform(0.5, 9.0), rng.uniform(0.9, 2.0), rng.uniform(0.4, 1.1)
    if rng.random() < 0.2:                                  # 贴着地漫开的
        up = rng.uniform(0.0, 1.2)
    ahead, aside = np.array([math.cos(a), math.sin(a), 0.0]), np.array([-math.sin(a), math.cos(a), 0.0])
    small, big = rng.uniform(0.2, 0.7), rng.uniform(0.8, 3.2)
    until = rng.uniform(0.35, 1.0)                          # 刚冒出来的只有一小截
    dense, thin = rng.uniform(0.25, 2.2), rng.uniform(0.15, 0.7)
    tone = np.array([1.0, 1.0, 1.0]) * (rng.uniform(150, 245) if rng.random() < 0.65 else rng.uniform(45, 165)) + rng.normal(0, 5, 3)        # 背着光的烟是灰的
    hard = rng.random() < 0.4
    tau, light = np.zeros((h, w), np.float32), np.zeros((h, w), np.float32)
    cover, paint_ = np.zeros((h, w), np.float32), np.zeros((h, w, 3), np.float32)
    puffs = []
    for i in range(n):
        t = (i + rng.random()) / n * until
        wide = small + (big - small) * t ** rng.uniform(0.7, 1.0)
        c = root + ahead * far * t ** bend + np.array([0.0, 0.0, up * t ** lift]) + wide * (rng.normal(0, 0.45) * aside + rng.normal(0, 0.35) * ahead + np.array([0.0, 0.0, rng.normal(0, 0.32)]))
        c[2] = max(c[2], 0.1)
        puffs.append((c, wide * rng.uniform(0.4, 0.85), dense * (1.0 - t) + dense * thin * t, rng.uniform(0.86, 1.1)))
    uv, depth = camera.project([p[0] for p in puffs])
    order = np.argsort(-depth)
    f = 0.5 * camera.fx
    for i in order:
        if depth[i] < 1.5:
            continue
        _, r, amount, tint = puffs[i]
        u, v, size = 0.5 * uv[i, 0], 0.5 * uv[i, 1], max(1.5, r * f / depth[i])
        x0, x1, y0, y1 = max(0, int(u - 1.3 * size)), min(w, int(u + 1.3 * size) + 2), max(0, int(v - 1.3 * size)), min(h, int(v + 1.3 * size) + 2)
        if x1 <= x0 or y1 <= y0:
            continue
        y, x = np.mgrid[y0:y1, x0:x1].astype(np.float32)
        dx, dy = (x + 0.5 - u) / size, (y + 0.5 - v) / size
        rho = dx * dx + dy * dy
        up_light = 0.5 - 0.5 * (dx * sun[0] + dy * sun[1])
        if hard:
            p = rng.uniform(0, 6.28, 3)
            angle = np.arctan2(dy, dx)
            edge = 1.0 + 0.10 * np.sin(3 * angle + p[0]) + 0.07 * np.sin(5 * angle + p[1]) + 0.05 * np.sin(8 * angle + p[2])
            k = np.clip((edge - np.sqrt(rho)) * size + 0.5, 0.0, 1.0) * min(0.5, 0.10 * amount + 0.03)
            cover[y0:y1, x0:x1] += k * (1.0 - cover[y0:y1, x0:x1])
            shade = tone * (tint * (0.72 + 0.4 * up_light))[..., None]
            paint_[y0:y1, x0:x1] += (shade - paint_[y0:y1, x0:x1]) * k[..., None]
        else:
            k = np.clip(1.0 - rho, 0.0, None) ** 2 * amount * 0.35
            tau[y0:y1, x0:x1] += k
            light[y0:y1, x0:x1] += k * tint * (0.7 + 0.5 * up_light)
    if hard:
        color = paint_ / np.maximum(cover, 1e-3)[..., None]
        alpha = cover
        color = np.where(alpha[..., None] > 1e-3, color, tone)
    else:
        noise = grid_noise(rng, (w, h), rng.uniform(4, 12))
        tau *= np.clip(0.25 + 1.6 * noise, 0.0, None) ** rng.uniform(0.8, 2.2)
        alpha = 1.0 - np.exp(-tau)
        shade = np.where(tau > 1e-4, light / np.maximum(tau / np.maximum(np.clip(0.25 + 1.6 * noise, 0.05, None), 0.05), 1e-4), 1.0)
        color = tone * (np.clip(shade, 0.6, 1.25) * (0.88 + 0.24 * grid_noise(rng, (w, h), 9)))[..., None]
    alpha = cv2.resize(alpha.astype(np.float32), (WIDTH, HEIGHT), interpolation=cv2.INTER_LINEAR)
    color = cv2.resize(np.clip(color, 0, 255).astype(np.float32), (WIDTH, HEIGHT), interpolation=cv2.INTER_LINEAR)
    out = image.astype(np.float32) * (1.0 - alpha[..., None]) + color * alpha[..., None]
    return np.clip(out, 0, 255).astype(np.uint8), alpha


def cells_of(alpha, sky=None):
    """每一格有没有烟：盖住三成以上算有，一成以下算没有，中间的说不清"""
    k = cv2.resize(alpha, CELLS, interpolation=cv2.INTER_AREA)
    out = np.full((CELLS[1], CELLS[0]), IGNORE, np.uint8)
    out[k < 0.07], out[k > 0.24] = 0, 1
    return out


def paint(rng, shots=5):
    """
        画一处，从几个地方拍。返回 [(图, 每一格有没有烟, [(门的小图, 开着没有)])]
        ---门的小图按差了一点的位姿拉正：对准画面以后还会差几厘米到二三十厘米
    """
    stage = Yard(rng)
    look = cabin_look(rng)
    long, wide, _ = look['size']
    along, across = long + rng.uniform(0.6, 6.0), wide + rng.uniform(2.0, 14.0)
    heading = rng.uniform(0, 2 * math.pi)
    turn = yaw_rotation(heading)[:2, :2]
    clutter(stage, 22.0)
    cabins = []
    for i in range(-1, 2):
        for k in range(-1, 2):
            if (i, k) != (0, 0) and rng.random() < 0.45:
                continue
            at = turn @ np.array([i * along, k * across]) + rng.normal(0, 0.05, 2)
            cabins.append(Cabin(stage, at, heading + rng.choice([0.0, math.pi]), look if rng.random() < 0.85 else cabin_look(rng)))
    stage.ground([0.0, 0.0])
    burning = cabins[int(rng.integers(len(cabins)))] if rng.random() < 0.75 else None
    out = []
    for _ in range(shots):
        c = burning if burning is not None and rng.random() < 0.5 else cabins[int(rng.integers(len(cabins)))]
        near = rng.random() < 0.55
        a, flat, height = rng.uniform(0, 2 * math.pi), rng.uniform(5.5, 13.0) if near else rng.uniform(14.0, 36.0), rng.uniform(5.0, 11.0) if near else rng.uniform(6.0, 16.0)
        eye = np.array([c.at[0] + flat * math.cos(a), c.at[1] + flat * math.sin(a), height])
        aim = c.at + [*rng.normal(0.0, 0.8 if near else 2.0, 2), rng.uniform(0.5, 2.5)]
        d = aim - eye
        camera = camera_at(eye, math.atan2(d[1], d[0]), math.atan2(-d[2], math.hypot(d[0], d[1])), rng.normal(0, 0.02))
        pole = rng.random() < 0.12                          # 跟前正好有一根杆子，从上到下一道灰的
        if pole:
            b, away = math.atan2(d[1], d[0]) + rng.uniform(-0.45, 0.45), rng.uniform(1.2, 9.0)
            stage.drum(eye[:2] + away * np.array([math.cos(b), math.sin(b)]), rng.uniform(0.05, 0.4), eye[2] + rng.uniform(-1.0, 14.0), np.ones(3) * rng.uniform(90, 235))
        image = stage.shoot(camera)
        if pole:
            stage.things.pop()
        alpha = np.zeros((HEIGHT, WIDTH), np.float32)
        if burning is not None and rng.random() < 0.8:
            size = burning.look['size']
            if rng.random() < 0.6:                          # 从舱顶冒出来，或者从门缝、墙边冒出来
                root = burning.place([rng.uniform(-0.45, 0.45) * size[0], rng.uniform(-0.45, 0.45) * size[1], burning.base + size[2]])
            else:
                root = burning.place([rng.uniform(-0.5, 0.5) * size[0], rng.choice([-0.5, 0.5]) * size[1], burning.base + rng.uniform(0.3, 1.0) * size[2]])
            side = camera.r.T @ -stage.sun
            image, alpha = add_smoke(rng, image, camera, root, -side[:2] / max(0.3, float(np.linalg.norm(side[:2]))))
        if rng.random() < 0.12:                             # 雾、霾：整幅图一起发白，不是烟
            image = np.clip(image * (1.0 - (k := rng.uniform(0.05, 0.35))) + 215.0 * k, 0, 255).astype(np.uint8)
        image = stage.develop(image)
        doors = []
        if near:
            off = camera_at(eye + rng.normal(0.0, 0.07, 3), math.atan2(d[1], d[0]), 0.0)
            off.r = camera.r
            off.cx, off.cy = camera.cx + rng.normal(0.0, 3.0), camera.cy + rng.normal(0.0, 3.0)
            for c in cabins:
                for center, yaw, w, h, label in c.marks(camera):
                    if label == IGNORE or hidden(camera.t, center, cabins, c):
                        continue
                    uv = camera.project([center])[0][0]
                    x, y = int(np.clip(uv[0], 0, WIDTH - 1)), int(np.clip(uv[1], 0, HEIGHT - 1))
                    if alpha[max(0, y - 12):y + 13, max(0, x - 8):x + 9].mean() > 0.35:
                        continue                            # 被烟盖住了
                    patch = door_patch(image, off, center, yaw, w, h)
                    if patch is not None:
                        doors.append((patch, label))
        out.append((image, cells_of(alpha), doors))
    return out


def hidden(eye, point, cabins, own):
    """这扇门有没有被别的舱挡住"""
    for c in cabins:
        if c is own:
            continue
        a, b = (eye - c.at) @ c.r, (point - c.at) @ c.r
        lo, hi = np.array([-0.5 * c.look['size'][0], -0.5 * c.look['size'][1], 0.0]), np.array([0.5 * c.look['size'][0], 0.5 * c.look['size'][1], c.base + c.look['size'][2]])
        d, t0, t1 = b - a, 0.0, 1.0
        for k in range(3):
            if abs(d[k]) < 1e-9:
                if not lo[k] < a[k] < hi[k]:
                    t1 = -1.0
                continue
            p, q = sorted(((lo[k] - a[k]) / d[k], (hi[k] - a[k]) / d[k]))
            t0, t1 = max(t0, p), min(t1, q)
        if t0 < t1:
            return True
    return False
