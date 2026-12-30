import math

import cv2
import numpy as np

from uav_perception.camera import OPTICAL, Camera, pitch_rotation, yaw_rotation
from uav_perception.feeder import GRID, POINTS, SIDE, STATES, WIRE_LONG, WIRES, pole_patch, shares, to_patch, wire_patch

"""
    画训练用的图：台风以后的一小段 10 kV 线路，从无人机上斜着往下看
    ---灾后的照片很少，许可也不清楚，所以先画。杆子的样子、歪倒、断线、树、彩钢瓦、路、水塘、光照、影子都在很大的范围里随便变
    ---画好以后和飞的时候一样按位姿拉正。位姿故意差一点：位置差几十厘米，朝向差两三度，姿态差一度以内
    ---和仿真里的场景是两套画法，没有共用代码，免得只认得仿真里的样子
"""

FINE = 2                    # 先画大一倍再缩小，细线才有深有浅
IGNORE = 255                # 说不清的，不算分
WIDTH, HEIGHT, FOV = 480, 360, 0.873
GRAIN = None                # 噪点只算一次，每张图随便截一块
PLOT, DOTS = 84.0, 12.0     # 地面这张图多大 m，每米几个像素


def spin(angle, toward):
    """从竖直往 toward 倒 angle"""
    c, s, x, y = math.cos(angle), math.sin(angle), math.cos(toward), math.sin(toward)
    return np.array([[c * x * x + y * y, (c - 1.0) * x * y, s * x], [(c - 1.0) * x * y, c * y * y + x * x, s * y], [-s * x, -s * y, c]])


class Stage:
    """一堆面、线、圆团，按远近一个一个往图上画"""

    def __init__(self, rng):
        self.rng = rng
        self.sun = np.array([rng.uniform(-1, 1), rng.uniform(-1, 1), -rng.uniform(0.7, 2.2)])
        self.sun /= np.linalg.norm(self.sun)
        self.soft = rng.uniform(0.45, 1.0)              # 背光的地方有多亮：阴天接近 1
        self.faces, self.wires, self.balls = [], [], []
        self.paint = []                                 # 画在地上的：(形状, 颜色, 不透明度)

    def light(self, normal):
        return self.soft + (1.0 - self.soft) * max(0.0, -float(np.dot(normal, self.sun))) * 1.25

    def face(self, points, color, shadow=True):
        points = np.asarray(points, float)
        n = np.cross(points[1] - points[0], points[2] - points[0])
        n = n / max(1e-9, float(np.linalg.norm(n)))
        self.faces.append((points, n, np.asarray(color, float), shadow))

    def box(self, center, size, r, color, shadow=True):
        c, h = np.asarray(center, float), 0.5 * np.asarray(size, float)
        for a in range(3):
            b, d = (a + 1) % 3, (a + 2) % 3
            for s in (1.0, -1.0):
                p = []
                for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                    v = np.zeros(3)
                    v[a], v[b], v[d] = s * h[a], x * s * h[b], y * h[d]
                    p.append(c + r @ v)
                self.face(p, color, shadow)

    def rod(self, a, b, ra, rb, color, sides=9, bands=()):
        """上细下粗的圆杆。bands 是杆上刷的一圈一圈的颜色：(从哪里到哪里 0 到 1, 颜色)"""
        a, b = np.asarray(a, float), np.asarray(b, float)
        axis = (b - a) / max(1e-9, float(np.linalg.norm(b - a)))
        side = np.cross(axis, [0.0, 0.0, 1.0] if abs(axis[2]) < 0.9 else [1.0, 0.0, 0.0])
        side /= np.linalg.norm(side)
        up = np.cross(axis, side)
        turn = np.arange(sides + 1) / sides * 2.0 * math.pi
        ring = np.cos(turn)[:, None] * side + np.sin(turn)[:, None] * up
        cuts = sorted({0.0, 1.0, *[v for k in bands for v in k[:2]]})
        for t0, t1 in zip(cuts, cuts[1:]):
            shade = next((k[2] for k in bands if k[0] <= t0 and t1 <= k[1]), color)
            p, q, r0, r1 = a + (b - a) * t0, a + (b - a) * t1, ra + (rb - ra) * t0, ra + (rb - ra) * t1
            for i in range(sides):
                n = ring[i] + ring[i + 1]
                self.faces.append((np.array([p + r0 * ring[i], p + r0 * ring[i + 1], q + r1 * ring[i + 1], q + r1 * ring[i]]), n / np.linalg.norm(n), np.asarray(shade, float), True))
        self.faces.append((b + rb * ring[:-1], axis, np.asarray(color, float), False))

    def wire(self, points, radius, color):
        self.wires.append((np.asarray(points, float), radius, np.asarray(color)))       # 颜色后面还会改，不复制

    def ball(self, center, radius, color):
        self.balls.append((np.asarray(center, float), radius, np.asarray(color, float)))

    # ---------- 地面 ----------
    def ground(self, center):
        """地面的图：草、土、路、水，加上影子。center 是中间在哪里"""
        rng, n = self.rng, int(PLOT * DOTS)
        self.corner = np.asarray(center, float) - 0.5 * PLOT

        def cloud(cell):
            k = max(3, int(PLOT / cell) + 2)
            return cv2.resize(rng.random((k, k)).astype(np.float32), (n, n), interpolation=cv2.INTER_CUBIC)
        kinds = np.array([[70, 115, 95], [60, 100, 80], [85, 120, 135], [100, 125, 150], [75, 95, 110], [95, 140, 120], [110, 118, 122], [55, 125, 85], [70, 140, 145]], np.float32)
        base = kinds[rng.integers(0, len(kinds))] * rng.uniform(0.6, 1.35) * (1.0 + rng.uniform(-0.1, 0.1, 3).astype(np.float32))
        value = 1.0 + rng.uniform(0.1, 0.45) * (cloud(rng.uniform(2, 9)) - 0.5) + rng.uniform(0.05, 0.5) * (cloud(rng.uniform(0.35, 1.2)) - 0.5) + rng.uniform(0.0, 0.5) * (cloud(rng.uniform(0.12, 0.3)) - 0.5)
        out = base * value[..., None]
        if rng.random() < 0.5:                          # 两种地拼在一起
            other = kinds[rng.integers(0, len(kinds))] * rng.uniform(0.6, 1.3)
            k = np.clip((cloud(rng.uniform(8, 30)) - rng.uniform(0.35, 0.65)) * rng.uniform(4, 30), 0, 1)[..., None]
            out = out * (1 - k) + other * value[..., None] * k
        if rng.random() < 0.25:                         # 田垄：一条一条的
            a, wide = rng.uniform(0, math.pi), rng.uniform(0.5, 1.6)
            y, x = np.mgrid[0:n, 0:n].astype(np.float32) / DOTS
            out = out * (1.0 + rng.uniform(0.05, 0.25) * np.sin((x * math.cos(a) + y * math.sin(a)) / wide * 2.0 * math.pi))[..., None]
        for shape, color, alpha in self.paint:
            p = np.round((np.asarray(shape, float)[:, :2] - self.corner) * DOTS * 16.0).astype(np.int32)
            mask = np.zeros((n, n), np.uint8)
            cv2.fillPoly(mask, [p], 255, cv2.LINE_AA, 4)
            k = mask.astype(np.float32)[..., None] / 255.0 * alpha
            out = out * (1 - k) + np.asarray(color, np.float32) * (0.75 + 0.25 * value[..., None]) * k
        dark = np.zeros((n, n), np.uint8)
        k = self.sun[:2] / -self.sun[2]

        def cast(points):
            return np.round((points[:, :2] + points[:, 2:] * k - self.corner) * DOTS * 16.0).astype(np.int32)
        for points, normal, _, shadow in self.faces:
            if shadow and normal @ self.sun < 0.0:
                cv2.fillConvexPoly(dark, cast(points), 255, cv2.LINE_AA, 4)
        for c, r, _ in self.balls:
            p = cast(c[None])[0]
            cv2.circle(dark, (int(p[0]), int(p[1])), int(r * DOTS * 16.0), 255, -1, cv2.LINE_AA, 4)
        for points, radius, _ in self.wires:
            cv2.polylines(dark, [cast(points)], False, 90, 1, cv2.LINE_AA, 4)
        shade = cv2.GaussianBlur(dark, (0, 0), rng.uniform(0.4, 2.5)).astype(np.float32)[..., None] / 255.0
        out = out * (1.0 - (1.0 - self.soft) * rng.uniform(0.8, 1.05) * shade)
        self.texture = np.clip(out, 0, 255).astype(np.uint8)

    # ---------- 拍照 ----------
    def shoot(self, camera):
        w, h = WIDTH * FINE, HEIGHT * FINE
        # 地面上的点 -> 图：直接写成矩阵，地面这张图一部分在相机后面也没有关系
        k = np.array([[camera.fx, 0, camera.cx], [0, camera.fy, camera.cy], [0, 0, 1.0]])
        r = camera.r.T
        m = k @ np.stack([r[:, 0], r[:, 1], -r @ (camera.t - [*self.corner, 0.0])], 1)
        m = np.diag([FINE, FINE, 1.0]) @ m @ np.diag([1.0 / DOTS, 1.0 / DOTS, 1.0])
        image = cv2.warpPerspective(self.texture, m, (w, h), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        jobs = []
        if self.faces:
            points = np.concatenate([f[0] for f in self.faces])
            ends = np.cumsum([len(f[0]) for f in self.faces])
            uv, depth = camera.project(points)
            uv = np.round(uv * FINE * 16.0)
            start = 0
            for (p, n, color, _), end in zip(self.faces, ends):
                d = depth[start:end]
                if d.min() > 0.6 and n @ (p[0] - camera.t) < 0.0:
                    jobs.append((float(d.mean()), 0, np.clip(uv[start:end], -1e6, 1e6).astype(np.int32), tuple(float(v) for v in np.clip(color * self.light(n), 0, 255))))
                start = end
        for c, r, color in self.balls:
            uv, depth = camera.project([c])
            if depth[0] > 1.0:
                jobs.append((float(depth[0]) - 0.4 * r, 1, (int(uv[0, 0] * FINE * 16), int(uv[0, 1] * FINE * 16), int(r * camera.fx * FINE / depth[0] * 16)), tuple(float(v) for v in np.clip(color, 0, 255))))
        for points, radius, color in self.wires:
            uv, depth = camera.project(points)
            for i in range(len(points) - 1):
                d = 0.5 * (depth[i] + depth[i + 1])
                if min(depth[i], depth[i + 1]) < 1.0:
                    continue
                thick = 2.0 * radius * camera.fx * FINE / d
                thick = max(1, int(thick) + (self.rng.random() < thick % 1.0))
                jobs.append((float(d), 2, np.round(np.clip(uv[i:i + 2], -1e4, 1e4) * FINE * 16.0).astype(np.int32), (thick, tuple(float(v) for v in np.clip(color, 0, 255)))))
        jobs.sort(key=lambda k: -k[0])
        for _, kind, shape, look in jobs:
            if kind == 0:
                cv2.fillConvexPoly(image, shape, look, cv2.LINE_8, 4)
            elif kind == 1:
                cv2.circle(image, shape[:2], shape[2], look, -1, cv2.LINE_8, 4)
            else:
                cv2.line(image, tuple(int(v) for v in shape[0]), tuple(int(v) for v in shape[1]), look[1], look[0], cv2.LINE_8, 4)
        return self.develop(cv2.resize(image, (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA))

    def develop(self, image):
        """相机的毛病：偏色、曝光、模糊、噪点"""
        rng = self.rng
        x = image.astype(np.float32)
        if rng.random() < 0.5:
            x = cv2.GaussianBlur(x, (0, 0), rng.uniform(0.3, 0.9))
        # 曝光、偏色一起算成一张表
        level = 255.0 * np.clip(np.arange(256) * rng.uniform(0.78, 1.35) / 255.0, 0, 1) ** rng.uniform(0.75, 1.3)
        table = np.stack([level * k for k in 1.0 + rng.uniform(-0.08, 0.08, 3)], 1).astype(np.float32)
        x = np.stack([cv2.LUT(np.clip(x[..., k], 0, 255).astype(np.uint8), table[:, k]) for k in range(3)], 2)
        global GRAIN
        if GRAIN is None:
            GRAIN = rng.normal(0.0, 1.0, (HEIGHT + 97, WIDTH + 89, 3)).astype(np.float32)
        y, z = int(rng.integers(0, 97)), int(rng.integers(0, 89))
        x += GRAIN[y:y + HEIGHT, z:z + WIDTH] * float(rng.uniform(0.5, 5.0))
        return np.clip(x, 0, 255).astype(np.uint8)


# ---------- 线路 ----------
class Pole:
    """一基杆：现在是什么样，三相导线挂在哪里，杆根、杆梢、断口在哪里"""

    def __init__(self, stage, at, yaw, height, look, state):
        rng = stage.rng
        self.at, self.state = np.array([*at, 0.0]), state
        own = yaw_rotation(yaw + rng.normal(0.0, 0.04))
        toward = rng.uniform(0.0, 2.0 * math.pi)
        self.crack = None
        origin, r, low = self.at, np.eye(3), 0.0
        if state == 'standing':
            lean = abs(rng.normal(0.0, 1.2)) if rng.random() < 0.55 else np.exp(rng.uniform(math.log(2.0), math.log(40.0)))
            r = spin(math.radians(lean), toward)
        elif state == 'fallen':
            r = spin(math.pi / 2.0 - math.asin(rng.uniform(0.1, 0.9) / height), toward)
            origin = self.at + [*rng.normal(0.0, 0.25, 2), rng.uniform(0.0, 0.3)]
        elif state == 'broken':
            low = rng.uniform(0.12, 0.62) * height
            stub = spin(math.radians(abs(rng.normal(0.0, 3.0))), rng.uniform(0.0, 2.0 * math.pi))
            self.crack = self.at + stub @ [0.0, 0.0, low]
            rest = height - low
            if rng.random() < 0.75:                     # 上半截搭在断口上，杆梢落在地上；够不到地的就挂着
                down = min(1.0, (self.crack[2] - rng.uniform(0.1, 0.7)) / rest)
                r = spin(math.pi - math.acos(max(-0.2, down)), toward)
                origin = self.crack - r @ [0.0, 0.0, low]
            else:                                       # 掉在旁边的地上
                r = spin(math.pi / 2.0 - 0.03, toward)
                origin = self.at + [*rng.normal(0.0, 1.0, 2), rng.uniform(0.1, 0.4)] - r @ [0.0, 0.0, low]
        self.r = r @ own
        self.place = lambda p: origin + self.r @ np.asarray(p, float)
        self.root = self.at if state == 'broken' else origin * [1.0, 1.0, 0.0]
        self.top = self.place([0.0, 0.0, height])
        half, arm, pin = look['half'], height - look['arm'], look['pin']
        self.pins = [self.place(p) for p in ([0.0, half, arm + pin], [0.0, 0.0, height + pin] if look['peak'] else [0.0, look['middle'], arm + pin], [0.0, -half, arm + pin])]
        if state == 'none':
            return
        ra, rb = look['bottom'], look['top']
        thick = lambda z: ra + (rb - ra) * z / height
        tone = look['color'] * rng.uniform(0.85, 1.1)
        bands = look['bands'] if low == 0.0 else ()
        if state == 'broken':
            stage.rod(self.at, self.crack, ra, thick(low), tone, bands=[(a, b, c) for a, b, c in look['bands'] if b * height < low])
        stage.rod(self.place([0, 0, low]), self.top, thick(low), rb, tone, bands=bands)
        steel = np.array([1.0, 1.0, 1.0]) * rng.uniform(90, 190)
        for z, h in look['arms']:
            if height - z > low + 0.3:
                stage.box(self.place([0.05, 0.0, height - z]), [look['bar'], 2.0 * h, look['bar']], self.r, steel)
        for p, cap in zip(self.pins, look['caps']):
            stage.rod(p - self.r @ [0.0, 0.0, pin], p, 0.06, 0.05, cap, 6)
        for kind, z, side in look['boxes']:
            if z < low + 0.5:
                continue
            color, size = {'tank': (np.array([rng.uniform(90, 130), rng.uniform(100, 140), rng.uniform(85, 125)]), [rng.uniform(0.6, 0.9), rng.uniform(0.8, 1.3), rng.uniform(0.9, 1.3)]),
                           'switch': (np.ones(3) * rng.uniform(140, 215), [0.4, rng.uniform(0.6, 1.0), 0.4])}[kind]
            stage.box(self.place([side * (0.35 + 0.5 * size[0]), 0.0, z]), size, self.r, color)
            if kind == 'tank':
                stage.box(self.place([side * 0.6, 0.0, z - 0.5 * size[2] - 0.05]), [1.3, 1.3, 0.09], self.r, steel)
                for y in (-0.3, 0.0, 0.3):
                    stage.rod(self.place([side * 0.8, y, z + 0.5 * size[2]]), self.place([side * 0.8, y, z + 0.5 * size[2] + 0.28]), 0.045, 0.04, look['caps'][0], 5)
        if state == 'standing' and look['guy']:
            a = rng.uniform(0.0, 2.0 * math.pi)
            stage.wire([self.place([0, 0, height - look['arm'] - 0.3]), self.at + [5.0 * math.cos(a), 5.0 * math.sin(a), 0.0]], 0.012, steel * 0.9)


def hardware(rng, height):
    """这条线上的杆子、横担长什么样"""
    caps = [[230, 235, 235], [60, 80, 150], [45, 60, 105], [120, 70, 60], [200, 190, 180]][rng.integers(0, 5)]
    arm = rng.uniform(0.4, 1.3)
    half = rng.uniform(0.6, 1.25)
    bands = []
    if rng.random() < 0.3:                              # 防撞的黄黑条、反光带
        for k in range(rng.integers(1, 5)):
            a = (0.6 + 0.35 * k) / height
            bands.append((a, a + 0.18 / height, np.array([[30, 200, 235], [30, 30, 30], [220, 220, 220], [40, 40, 200]][rng.integers(0, 4)], float)))
    return {'half': half, 'arm': arm, 'pin': rng.uniform(0.12, 0.35), 'peak': rng.random() < 0.7, 'middle': rng.uniform(-0.35, 0.35) * half,
            'bottom': rng.uniform(0.13, 0.20), 'top': rng.uniform(0.08, 0.12), 'color': np.array([[165, 170, 172], [140, 148, 152], [185, 188, 188], [120, 140, 160], [150, 150, 145]][rng.integers(0, 5)], float),
            'bands': bands, 'bar': rng.uniform(0.05, 0.10), 'caps': [np.array(caps, float) * rng.uniform(0.85, 1.1) for _ in range(3)], 'wire': rng.uniform(0.009, 0.017),
            'black': np.array([1.0, 1.0, 1.0]) * (rng.uniform(12, 50) if rng.random() < 0.75 else rng.uniform(120, 190)), 'sag': rng.uniform(0.2, 1.5)}


def dress(rng, height, look):
    """这一基上另外装了什么"""
    out = dict(look, arms=[(look['arm'] + 0.04, look['half'] + 0.08)], boxes=[], guy=rng.random() < 0.12)
    if rng.random() < 0.2:
        out['arms'].append((look['arm'] + rng.uniform(0.3, 0.9), rng.uniform(0.6, 1.0)))
    side = rng.choice([-1.0, 1.0])
    if rng.random() < 0.3:
        out['boxes'].append(('tank', rng.uniform(2.8, 4.2), side))
        out['arms'].append((rng.uniform(2.6, 4.4), rng.uniform(0.6, 0.9)))
    elif rng.random() < 0.2:
        out['boxes'].append(('switch', height - rng.uniform(1.4, 2.4), side))
    return out


def hang(a, b, sag, n=14):
    t = np.linspace(0.0, 1.0, n + 1)[:, None]
    return a + (b - a) * t - np.array([0.0, 0.0, 4.0 * sag]) * t * (1.0 - t)


def leaves(stage, center, radius, color, count=None):
    """树冠：一堆深深浅浅的圆团"""
    rng = stage.rng
    count = count or int(rng.integers(14, 46))
    squash = rng.uniform(0.6, 1.1)
    for _ in range(count):
        d = rng.normal(0.0, 1.0, 3)
        d *= rng.uniform(0.25, 0.95) ** 0.5 / np.linalg.norm(d)
        c = center + d * radius * [0.85, 0.85, 0.85 * squash]
        r = rng.uniform(0.18, 0.5) * radius
        for k, shrink in ((0.82, 1.0), (1.0, 0.72)):        # 圆团朝着太阳的那一半亮一些
            tone = stage.soft + (1.0 - stage.soft) * (0.5 - 0.5 * float(d @ stage.sun)) * 1.3
            stage.ball(c - stage.sun * r * (1.0 - shrink) * 0.8, r * shrink, color * tone * k * rng.uniform(0.85, 1.15))


def tree(stage, root, top, radius):
    rng = stage.rng
    green = np.array([[45, 95, 50], [40, 75, 60], [55, 110, 75], [35, 60, 35], [60, 100, 110]][rng.integers(0, 5)], float) * rng.uniform(0.6, 1.3)
    stage.rod(root, top, rng.uniform(0.08, 0.22), 0.05, np.array([60.0, 75.0, 95.0]) * rng.uniform(0.6, 1.3), 6)
    if abs(top[2] - root[2]) > 0.8 * np.linalg.norm(np.subtract(top, root)) and rng.random() < 0.3:     # 尖顶的，松树、杉树
        for lift, wide, tall in ((0.0, 1.0, 1.1), (0.55, 0.78, 0.95), (1.05, 0.52, 0.9)):
            base, tip = np.array(top) + [0.0, 0.0, (lift - 0.9) * radius], np.array(top) + [0.0, 0.0, (lift - 0.9 + tall) * radius]
            ring = [base + wide * radius * np.array([math.cos(a), math.sin(a), 0.0]) for a in np.arange(9) / 9.0 * 2.0 * math.pi]
            for p, q in zip(ring, ring[1:] + ring[:1]):
                stage.face([p, q, tip], green)
    else:
        leaves(stage, np.array(top, float), radius, green)


def bright(rng):
    """彩钢瓦、薄膜、广告布的颜色"""
    return np.array([[190, 95, 30], [215, 215, 210], [40, 45, 190], [200, 160, 60], [60, 170, 210], [235, 235, 235], [110, 160, 60], [40, 40, 45]][rng.integers(0, 8)], float) * rng.uniform(0.75, 1.1)


def sheet(stage, center, along, wires_half):
    """一块东西搭在线上，两边垂下来，皱皱的"""
    rng = stage.rng
    across = np.array([-along[1], along[0], 0.0])
    long, color = rng.uniform(0.9, 3.4), bright(rng)
    left, right = -rng.uniform(0.2, 1.0) * wires_half, rng.uniform(0.2, 1.0) * wires_half
    rough = rng.uniform(0.03, 0.18)
    line = [(left - rng.uniform(0.1, 0.5), -rng.uniform(0.3, 1.4)), (left, 0.0), (0.5 * (left + right), rng.uniform(-0.3, 0.15)), (right, 0.0), (right + rng.uniform(0.1, 0.5), -rng.uniform(0.3, 1.4))]
    n = int(rng.integers(2, 8))
    rows = [[center + (i / n - 0.5) * long * along + v * across + [0.0, 0.0, z] + rng.normal(0.0, rough, 3) for v, z in line] for i in range(n + 1)]
    for a, b in zip(rows, rows[1:]):
        for i in range(len(line) - 1):
            for p in ([a[i], b[i], b[i + 1], a[i + 1]], [a[i + 1], b[i + 1], b[i], a[i]]):
                stage.face(p, color * rng.uniform(0.92, 1.06))


class Span:
    """一档导线：好的、断了几根、压了树、挂了东西"""

    def __init__(self, stage, a, b, look, state):
        rng = stage.rng
        self.a, self.b, self.state = a, b, state
        self.gone = set()
        if state == 'wires':
            self.gone = set(rng.permutation(WIRES)[:rng.choice([1, 2, 3], p=[0.4, 0.3, 0.3])].tolist())
        down = [k.state in ('fallen', 'broken') for k in (a, b)]
        sag = look['sag'] + (rng.uniform(0.2, 1.5) if any(down) else 0.0)
        self.t = float(rng.uniform(0.15, 0.85))             # 树、东西在哪里
        self.lines = []
        push = rng.uniform(0.3, 2.5) if state == 'tree' else 0.0
        for k in range(WIRES):
            p, q = a.pins[k], b.pins[k]
            if k in self.gone:
                at = rng.uniform(0.1, 0.9)
                for start, other, share in ((p, q, at), (q, p, 1.0 - at)):
                    self.fall(stage, start, other, share * np.linalg.norm(q - p), look)
                self.lines.append(None)
                continue
            line = hang(p, q, sag)
            line[:, 2] -= push * np.interp(np.linspace(0, 1, len(line)), [0.0, self.t, 1.0], [0.0, 1.0, 0.0])
            line[:, 2] = np.maximum(line[:, 2], 0.03)
            stage.wire(line, look['wire'], look['black'])
            self.lines.append(line)
        mid = 0.5 * (a.pins[0] + a.pins[2]), 0.5 * (b.pins[0] + b.pins[2])
        self.center = hang(*mid, sag, 100)[int(100 * self.t)] - [0.0, 0.0, push]
        along = mid[1] - mid[0]
        along = np.array([*(along[:2] / np.linalg.norm(along[:2])), 0.0])
        self.radius = 0.0
        if state == 'tree':
            self.radius = rng.uniform(1.0, 3.2)
            off, turn = rng.uniform(2.0, 8.0), rng.uniform(0.6, 2.5) * rng.choice([-1.0, 1.0])
            away = math.cos(turn) * along + math.sin(turn) * np.array([-along[1], along[0], 0.0])
            top = self.center + [*rng.normal(0.0, 0.3 * self.radius, 2), rng.uniform(-0.5, 0.35) * self.radius]
            tree(stage, [top[0] + off * away[0], top[1] + off * away[1], 0.0], top, self.radius)
        elif state == 'sheet':
            sheet(stage, self.center + [0.0, 0.0, 0.05], along, look['half'])

    @staticmethod
    def fall(stage, a, b, reach, look):
        """断了的一头垂到地上"""
        rng = stage.rng
        d = (b - a)[:2] / np.linalg.norm((b - a)[:2])
        drop = min(0.6 * reach, rng.uniform(2.0, 12.0))
        s = np.concatenate([np.linspace(0, drop, 9), drop + np.linspace(0, max(1.0, reach - drop), 12)[1:]])
        wander = np.cumsum(rng.normal(0.0, 0.35, len(s))) * np.clip(s / drop - 0.6, 0, 1)
        z = np.maximum(a[2] * np.clip(1.0 - s / drop, 0, 1) ** rng.uniform(1.2, 2.5), 0.03)
        stage.wire(np.column_stack([a[0] + s * d[0] - wander * d[1], a[1] + s * d[1] + wander * d[0], z]), look['wire'], look['black'])


def surroundings(stage, reach, height):
    """路、水塘、房子、树、吹到地上的东西。树离线远远的，或者比线矮"""
    rng = stage.rng

    def strip(p, a, wide, color, alpha=1.0):
        d, n = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
        stage.paint.append(([p - 90 * d - 0.5 * wide * n, p + 90 * d - 0.5 * wide * n, p + 90 * d + 0.5 * wide * n, p - 90 * d + 0.5 * wide * n], color, alpha))
    if rng.random() < 0.6:                              # 路，多半和线路平行
        a = rng.normal(0.0, 0.1) if rng.random() < 0.65 else rng.uniform(0.0, math.pi)
        p, wide = np.array([rng.uniform(-10, 10), rng.uniform(1.5, 16.0) * rng.choice([-1, 1])]), rng.uniform(2.0, 9.0)
        gray = np.array([1.0, 1.0, 1.0]) * rng.uniform(70, 200) + rng.normal(0, 6, 3)
        strip(p, a, wide, gray)
        n = np.array([-math.sin(a), math.cos(a)])
        for k in (-0.46, 0.0, 0.46) if rng.random() < 0.6 else ():
            if rng.random() < 0.7:
                strip(p + k * wide * n, a, 0.14, [205, 215, 215])
    for _ in range(rng.integers(0, 3) if rng.random() < 0.4 else 0):    # 积水
        c, size = np.array([rng.uniform(-reach, reach), rng.uniform(-18, 18)]), rng.uniform(1.5, 14.0, 2)
        t = np.arange(20) / 20.0 * 2.0 * math.pi
        wave = 1.0 + 0.2 * np.sin(3.0 * t + rng.uniform(0, 6)) + 0.1 * np.sin(5.0 * t + rng.uniform(0, 6))
        stage.paint.append((c + np.column_stack([np.cos(t) * size[0] * wave, np.sin(t) * size[1] * wave]), np.array([[95, 115, 130], [150, 140, 125], [170, 165, 160], [70, 85, 85]][rng.integers(0, 4)], float), rng.uniform(0.7, 1.0)))
    for _ in range(rng.integers(0, 5)):                 # 地上的彩钢瓦、薄膜、板子
        c, a, size = np.array([rng.uniform(-reach, reach), rng.normal(0, 7)]), rng.uniform(0, math.pi), rng.uniform(0.4, 3.5, 2) * [1.0, 0.6]
        z, tip = rng.uniform(0.03, 0.4), rng.uniform(0.0, 0.6)
        d, n = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
        stage.face([[*(c + x * size[0] * d + y * size[1] * n), z + tip * (y + 0.5)] for x, y in ((-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5))], bright(rng))
    for _ in range(rng.integers(0, 7)):                 # 立着的树
        x, side, r = rng.uniform(-reach, reach), rng.choice([-1, 1]), rng.uniform(1.0, 3.2)
        if rng.random() < 0.25:                         # 就在线底下，比线矮一截
            tall, y = rng.uniform(1.5, max(1.6, height - 3.0 - r)), rng.normal(0, 2)
        else:
            tall, y = rng.uniform(3.0, 12.0), side * (r * 1.15 + rng.uniform(1.2, 16.0))
        tree(stage, [x, y, 0.0], [x + rng.normal(0, 0.4), y, max(0.8, tall - 0.8 * r)], r)
    for _ in range(rng.integers(0, 3) if rng.random() < 0.4 else 0):    # 倒在地上、没有碰到线的树
        x, y, a, long, r = rng.uniform(-reach, reach), rng.uniform(3.0, 14.0) * rng.choice([-1, 1]), rng.uniform(0, 2 * math.pi), rng.uniform(2.0, 7.0), rng.uniform(0.8, 2.2)
        tree(stage, [x, y, 0.15], [x + long * math.cos(a), y + long * math.sin(a), 0.7 * r], r)
    for _ in range(rng.integers(1, 3) if rng.random() < 0.3 else 0):    # 房子
        r = yaw_rotation(rng.normal(0.0, 0.2) + rng.choice([0.0, math.pi / 2.0]))
        size = np.array([rng.uniform(4, 14), rng.uniform(4, 9), rng.uniform(2.6, 7.0)])
        c = np.array([rng.uniform(-reach, reach), rng.choice([-1, 1]) * rng.uniform(9.0, 22.0), 0.5 * size[2]])
        stage.box(c, size, r, np.array([rng.uniform(140, 225), rng.uniform(150, 230), rng.uniform(150, 235)]))
        roof, e, lift = bright(rng) if rng.random() < 0.4 else np.array([60, 65, 120]) * rng.uniform(0.6, 1.5), 0.5 * size + 0.4, rng.uniform(0.0, 0.35) * size[1]
        for s in (1.0, -1.0):
            p = [c + r @ np.array([x, y, z]) for x, y, z in ((-e[0], s * e[1], 0.5 * size[2]), (e[0], s * e[1], 0.5 * size[2]), (e[0], 0.0, 0.5 * size[2] + lift + 0.05), (-e[0], 0.0, 0.5 * size[2] + lift + 0.05))]
            stage.face(p if s < 0 else p[::-1], roof)


def camera_at(position, yaw, pitch, roll=0.0):
    c, s = math.cos(roll), math.sin(roll)
    body = yaw_rotation(yaw) @ pitch_rotation(pitch) @ np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])
    camera = Camera.from_fov(WIDTH, HEIGHT, FOV)
    camera.t, camera.r = np.asarray(position, float), body @ OPTICAL
    return camera


def hidden(eye, points, balls):
    """每个点有没有被树叶挡住"""
    if not balls:
        return np.zeros(len(points), bool)
    c, r = np.array([b[0] for b in balls]), np.array([b[1] for b in balls])
    d = points - eye
    long = np.linalg.norm(d, axis=1, keepdims=True)
    d = d / long
    along = d @ (c - eye).T                                         # (点, 圆团)
    off = np.sum((c - eye) ** 2, 1)[None] - along ** 2
    return ((off < r[None] ** 2) & (along > 0) & (along < long)).any(1)


def paint(rng, focus='pole', shots=5):
    """
        画一小段线路，从几个地方拍，focus 是盯着杆子（pole）还是盯着导线（wire）
        ---杆子：[(图, 是哪一种, 三个点的像素 (3, 2)，没有的是 NaN)]
        ---导线：[(图, 还剩几根, 有没有树, 有没有挂东西)]，说不清的是 IGNORE
    """
    stage = Stage(rng)
    height = rng.uniform(8.3, 11.8)
    look = hardware(rng, height)
    gaps = rng.uniform(32.0, 60.0, 2)
    aside = [0.9, 0.04, 0.06]
    states = [str(rng.choice(STATES[:3], p=aside)), str(rng.choice(STATES, p=[0.55, 0.18, 0.21, 0.06]) if focus == 'pole' else rng.choice(STATES[:3], p=aside)), str(rng.choice(STATES[:3], p=aside))]
    bend = rng.normal(0.0, 0.15, 2)
    ats = [np.array([-gaps[0] * math.cos(bend[0]), -gaps[0] * math.sin(bend[0])]), np.zeros(2), np.array([gaps[1] * math.cos(bend[1]), gaps[1] * math.sin(bend[1])])]
    surroundings(stage, 0.8 * max(gaps), height)
    poles = [Pole(stage, at, yaw, height, dress(rng, height, look), s) for at, yaw, s in zip(ats, (bend[0], 0.5 * bend.sum(), bend[1]), states)]
    spans = [Span(stage, a, b, look, str(rng.choice(['ok', 'wires', 'tree', 'sheet'], p=[0.42, 0.26, 0.16, 0.16])) if 'none' not in (a.state, b.state) else 'gone') for a, b in zip(poles, poles[1:])]
    # 该在哪里：按好的杆子算
    pin = height - look['arm'] + look['pin']
    homes = [(np.array([*a, pin]), np.array([*b, pin])) for a, b in zip(ats, ats[1:])]
    stage.ground([0.0, 0.0])
    under = float(np.median(stage.texture))             # 线和地一个颜色时人也看不见，换一种线
    if abs(float(look['black'][0]) - under) < 38.0:
        look['black'][:] = max(8.0, under - rng.uniform(40.0, 90.0)) if under > 65.0 else under + rng.uniform(60.0, 120.0)
    shown, wired = [], []
    for _ in range(shots):
        if focus == 'pole':
            target = np.array([0.0, 0.0, 0.5 * height])
        else:                                                       # 有树、有东西的地方多看几眼
            span = spans[rng.integers(0, 2)]
            t = rng.uniform(0.03, 0.97)
            target = span.center if span.state in ('tree', 'sheet') and rng.random() < 0.65 else homes[spans.index(span)][0] * (1.0 - t) + homes[spans.index(span)][1] * t
        if rng.random() < 0.75:                                     # 沿着线飞的时候
            way, away, side, up = math.pi * rng.integers(0, 2) + bend.mean(), rng.uniform(7.0, 23.0) if focus == 'pole' else rng.uniform(5.0, 18.0), rng.uniform(-8.0, 8.0), rng.uniform(17.0, 25.0)
            eye = np.array([target[0] - math.cos(way) * away - math.sin(way) * side, target[1] - math.sin(way) * away + math.cos(way) * side, up])
        else:                                                       # 抵近的时候
            a, d, up = rng.uniform(0.0, 2.0 * math.pi), rng.uniform(7.5, 14.0), rng.uniform(12.5, 18.0)
            eye = np.array([target[0] + d * math.cos(a), target[1] + d * math.sin(a), up])
        to = target - eye
        yaw, pitch = math.atan2(to[1], to[0]) + rng.normal(0.0, 0.13), math.atan2(-to[2], math.hypot(to[0], to[1])) + rng.normal(0.0, 0.09)
        roll = rng.normal(0.0, 0.03)
        camera = camera_at(eye, yaw, pitch, roll)
        # 无人机以为自己在哪里
        belief = camera_at(eye + rng.normal(0.0, 0.22, 3), yaw + rng.normal(0.0, 0.025), pitch + rng.normal(0.0, 0.010), roll + rng.normal(0.0, 0.010))
        image = None
        for pole, at in zip(poles, ats) if focus == 'pole' else ():
            root = np.array([*(at + rng.normal(0.0, 0.12, 2)), 0.0])
            if not 6.0 < np.linalg.norm(belief.t[:2] - root[:2]) < 24.0 or shares(belief, [root, root + [0.0, 0.0, height]]) < 1.0:
                continue
            image = stage.shoot(camera) if image is None else image
            patch = pole_patch(image, belief, root)
            if patch is None:
                continue
            marks = np.full((len(POINTS), 2), np.nan)
            for i, p in enumerate((pole.root, pole.top, pole.crack)):
                if p is None or pole.state == 'none':
                    continue
                uv, depth = camera.project([p])
                if depth[0] > 1.0 and 0 <= uv[0, 0] < WIDTH and 0 <= uv[0, 1] < HEIGHT:
                    marks[i] = to_patch(belief, root, belief.t + belief.ray(*uv[0]))[0]
            with np.errstate(invalid='ignore'):
                marks[((marks < 2) | (marks > SIDE - 3)).any(1)] = np.nan
            if pole.state != 'none' and np.isnan(marks[:2]).any(1).all():
                continue
            shown.append((patch, STATES.index(pole.state), marks))
        if focus == 'wire':
            image = stage.shoot(camera)
            for span, (a, b) in zip(spans, homes):
                wired += look_at_wires(rng, image, camera, belief, stage.balls, span, a, b, look['sag'])
    return shown, wired


def look_at_wires(rng, image, camera, belief, balls, span, a, b, sag):
    """一张图里这一档的几小段"""
    out, long = [], float(np.linalg.norm(b - a))
    heading = math.atan2(b[1] - a[1], b[0] - a[0])
    along = np.array([math.cos(heading), math.sin(heading), 0.0])
    n = max(1, int(round(long / 5.0)))
    for i in range(n):
        t = (i + 0.5 + rng.uniform(-0.3, 0.3)) / n
        center = a + (b - a) * t - np.array([0.0, 0.0, 4.0 * (sag + rng.normal(0.0, 0.2)) * t * (1.0 - t)]) + [*rng.normal(0.0, 0.12, 2), 0.0]
        flat = float(np.linalg.norm(center[:2] - belief.t[:2]))
        corners = [[center[0] + x * along[0] - y * along[1], center[1] + x * along[1] + y * along[0], center[2]] for x in (-0.5 * WIRE_LONG, 0.5 * WIRE_LONG) for y in (-1.8, 1.8)]
        if not 3.5 < flat < 20.0 or shares(belief, corners) < 1.0:
            continue
        patch = wire_patch(image, belief, center, heading)
        if patch is None:
            continue
        # 这一小段里，每根线是不是还在原来那么高的地方
        s = np.linspace(-0.5 * WIRE_LONG + 0.3, 0.5 * WIRE_LONG - 0.3, 9)
        count, sure = 0, span.state != 'gone'
        for line in span.lines:
            if line is None:
                continue
            place = (line - center) @ along
            order = np.argsort(place)
            p = np.stack([np.interp(s, place[order], line[order, k], left=np.nan, right=np.nan) for k in range(3)], 1)
            p = p[~np.isnan(p).any(1)]
            if len(p) < 4:
                continue
            off = np.abs((p - center) @ np.array([-along[1], along[0], 0.0]))
            good = (np.abs(p[:, 2] - center[2]) < 2.6) & (off < 2.6)
            if good.mean() > 0.75:
                count += 1
                sure &= not hidden(camera.t, p, balls).mean() > 0.3
            elif good.mean() > 0.2:
                sure = False
        gap = abs(float((span.center - center) @ along))
        tree = sheet = 0
        if span.state == 'tree':
            tree = 1 if gap < 0.5 * WIRE_LONG + 0.2 * span.radius else 0 if gap > 0.5 * WIRE_LONG + 0.95 * span.radius else IGNORE
            sure &= gap > 0.5 * WIRE_LONG + 1.1 * span.radius
        if span.state == 'sheet':
            sheet = 1 if gap < 0.5 * WIRE_LONG - 0.4 else 0 if gap > 0.5 * WIRE_LONG + 1.8 else IGNORE
        if span.gone and any(k.state != 'standing' for k in (span.a, span.b)):
            sure = False
        near = min((t * long, long - t * long))
        if span.gone and near < 0.5 * WIRE_LONG + 2.0:              # 断线的那一头还挂在绝缘子上
            sure = False
        out.append((patch, count if sure else IGNORE, tree, sheet))
    return out


def heat(points, size=SIDE // GRID, wide=1.1):
    """几个点 -> 几张图，点在的那一格最亮。没有的点整张是 0，另外返回这一张算不算分"""
    y, x = np.mgrid[0:size, 0:size].astype(np.float32)
    out = np.zeros((len(points), size, size), np.float32)
    for k, (u, v) in enumerate(points):
        if u == u:
            out[k] = np.exp(-((x - (u + 0.5) / GRID + 0.5) ** 2 + (y - (v + 0.5) / GRID + 0.5) ** 2) / (2.0 * wide * wide))
    return out
