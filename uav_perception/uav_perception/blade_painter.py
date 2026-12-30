import math

import cv2
import numpy as np

from uav_perception.blade import CLASSES, STRIDE, inside_cells, wipe

"""
    画训练用的叶片：拉平以后的样子，1 cm 一个像素，叶片竖着在中间
    ---叶片缺陷的公开照片很少，许可也不清楚，所以先画。颜色、明暗、形状、背景都在很大的范围里随便变
    ---画完以后和飞的时候一样，把叶片外面抹掉。边对得不会那么准，所以故意错开一点
    ---和仿真里的叶片贴图是两套画法，没有共用代码，免得只认得仿真里的样子
    ---有自己的照片时用 load_photos 掺进去
"""

SKIP = 255          # 这一格一半一半，不算分
CLEAN, EROSION, CRACK, BURN, OIL = range(len(CLASSES))


def cloud(rng, h, w, cell):
    """一片高高低低的，0 到 1，cell 是起伏有多大"""
    small = rng.random((int(h / cell) + 3, int(w / cell) + 3)).astype(np.float32)
    return np.clip(cv2.resize(small, (w, h), interpolation=cv2.INTER_CUBIC), 0.0, 1.0)


def shades(rng, left, right, w):
    """叶片上的明暗：多半按翼型的弧面算，太阳照不到的那一边是暗的；剩下的随便变"""
    h = len(left)
    down = np.linspace(rng.uniform(0.92, 1.08), rng.uniform(0.92, 1.08), h).astype(np.float32)
    if rng.random() < 0.7:
        at, level = round_light(rng)
        k = (np.arange(w, dtype=np.float32)[None, :] - left[:, None]) / np.maximum(right - left, 1.0)[:, None]
        return np.interp(k, at, level).astype(np.float32) * down[:, None]
    knots = rng.integers(2, 6)
    level = rng.uniform(0.35, 1.05) + rng.uniform(-0.25, 0.25, knots)
    if rng.random() < 0.3:              # 翻过去的那一窄条特别暗或者特别亮
        level[0 if rng.random() < 0.5 else -1] *= rng.uniform(0.35, 1.3)
    line = np.interp(np.linspace(0, 1, w), np.linspace(0, 1, knots) ** rng.uniform(0.5, 2.0), level).astype(np.float32)
    return cv2.GaussianBlur(np.outer(down, line), (0, 0), rng.uniform(1.0, 9.0))


def round_light(rng):
    """
        翼型从任意一个方向看过去，太阳从任意一个方向照过来：(横着的位置 0 到 1, 亮度)
        ---明暗交界的地方是顺着叶片的一条，前缘附近弯得急，这一条就很窄，看上去像沿着边的一道脏
    """
    t = np.linspace(0.0, 2.0 * math.pi, 240, endpoint=False)
    x = 0.5 * (1.0 + np.cos(t))
    thick = rng.choice([rng.uniform(0.15, 0.32), rng.uniform(0.32, 1.0)], p=[0.7, 0.3])
    wing = thick * (1.48 * np.sqrt(x) - 0.63 * x - 1.76 * x ** 2 + 1.42 * x ** 3 - 0.5 * x ** 4)
    round_part = np.clip((thick - 0.4) / 0.6, 0.0, 1.0)
    y = (round_part * 0.5 * np.abs(np.sin(t)) + (1.0 - round_part) * wing) * np.where(t < math.pi, 1.0, -1.0) + rng.uniform(-0.04, 0.04) * 4.0 * x * (1.0 - x)
    turn = rng.uniform(0.0, 2.0 * math.pi)
    side, front = x * math.cos(turn) - y * math.sin(turn), x * math.sin(turn) + y * math.cos(turn)
    dx, dy = np.roll(side, -1) - np.roll(side, 1), np.roll(front, -1) - np.roll(front, 1)
    long = np.maximum(np.hypot(dx, dy), 1e-9)
    nx, ny = dy / long, -dx / long                  # 朝外的方向
    if (nx * (side - side.mean()) + ny * (front - front.mean())).sum() < 0:
        nx, ny = -nx, -ny
    near = ny > 0.0                                 # 朝着相机的那一面
    sun, power = rng.uniform(0.0, 2.0 * math.pi), rng.uniform(0.2, 1.0)
    lit = np.maximum(0.0, power * (nx * math.cos(sun) + ny * math.sin(sun)))
    level = rng.uniform(0.25, 0.75) + rng.uniform(0.2, 0.8) * lit
    if rng.random() < 0.2:                          # 反光
        level = level + rng.uniform(0.1, 0.4) * lit ** 12
    order = np.argsort(side[near])
    at, level = side[near][order], level[near][order]
    at = (at - at[0]) / max(1e-6, at[-1] - at[0])
    return at, level * rng.uniform(0.8, 1.05) / max(0.6, float(level.max()))


def background(rng, h, w, tone):
    """天、地、塔筒"""
    def sky():
        a, b = np.array([rng.uniform(150, 255), rng.uniform(140, 235), rng.uniform(90, 230)]), rng.uniform(0.7, 1.15)
        ramp = np.linspace(1.0, b, h)[:, None, None]
        return a * ramp + (cloud(rng, h, w, rng.uniform(40, 200))[..., None] - 0.4) * rng.uniform(0, 90)

    def ground():
        a = np.array([rng.uniform(20, 130), rng.uniform(60, 170), rng.uniform(40, 170)])
        x = 0.55 * cloud(rng, h, w, rng.uniform(3, 9)) + 0.45 * cloud(rng, h, w, rng.uniform(14, 70))
        return a * (0.45 + 1.1 * x)[..., None] + rng.normal(0, rng.uniform(0, 10), (h, w, 1))

    kind = rng.random()
    out = sky() if kind < 0.45 else ground()
    if kind > 0.75:                     # 地平线
        a, b = rng.uniform(0, h, 2)
        y = np.linspace(a, b, w)[None, :]
        out = np.where((np.arange(h)[:, None] < y)[..., None], sky(), out)
    if rng.random() < 0.3:              # 后面是塔筒、机舱，颜色和叶片差不多
        x0 = rng.uniform(-0.4, 0.8) * w
        x1 = x0 + rng.uniform(0.3, 1.0) * w
        lean = rng.uniform(-0.3, 0.3)
        x = np.arange(w)[None, :] - lean * np.arange(h)[:, None]
        k = ((x > x0) & (x < x1)).astype(np.float32)
        round_side = 0.6 + 0.4 * np.sin(np.clip((x - x0) / (x1 - x0), 0, 1) * math.pi)
        out = out * (1 - k[..., None]) + k[..., None] * (tone * rng.uniform(0.5, 1.1) * round_side[..., None])
    if rng.random() < 0.3:              # 图到头了，后面是拉出来的条纹
        corner = np.arange(w)[None, :] * rng.uniform(-1.5, 1.5) + np.arange(h)[:, None] * rng.uniform(0.3, 1.5)
        k = corner > np.quantile(corner, rng.uniform(0.75, 0.95))
        line = cv2.GaussianBlur(rng.random((1, w)).astype(np.float32), (1, 1), 0) * rng.uniform(20, 90) + rng.uniform(40, 170)
        out = np.where(k[..., None], np.repeat(line, h, 0)[..., None] * np.array([0.8, 1.0, 0.9]), out)
    return out.astype(np.float32)


def blob(rng, h, w, center, size, rough, cell):
    """毛边的一块：0 到 1"""
    y, x = np.mgrid[0:h, 0:w].astype(np.float32)
    a = rng.uniform(-0.25, 0.25)
    dx, dy = x - center[0], y - center[1]
    dx, dy = dx * math.cos(a) + dy * math.sin(a), -dx * math.sin(a) + dy * math.cos(a)
    rho = np.sqrt((dx / size[0]) ** 2 + (dy / size[1]) ** 2)
    edge = cloud(rng, h, w, cell) - 0.5 + 0.7 * (cloud(rng, h, w, max(1.6, 0.4 * cell)) - 0.5)
    return 1.0 - (rho + rough * edge)


def trickles(rng, h, w, center, wide, long):
    """油往下淌：好多条细流叠在一起，中间连成一片，两头散开。返回盖住了多少，0 到 1"""
    out = np.zeros((h, w), np.float32)
    y = np.arange(h, dtype=np.float32)[:, None]
    lean, bend = rng.uniform(-0.14, 0.14), rng.uniform(-8.0, 8.0)
    x0, x1 = max(0, int(center[0] - 2 * wide - 60)), min(w, int(center[0] + 2 * wide + 60))
    if x1 - x0 < 2:
        return out
    x = np.arange(x0, x1, dtype=np.float32)[None, :]
    clear = np.ones((h, x1 - x0), np.float32)
    for _ in range(int(rng.integers(4, 15))):
        a, b = center[1] - long * rng.uniform(0.3, 1.0), center[1] + long * rng.uniform(0.3, 1.0)
        thick, soft = rng.uniform(1.0, max(1.5, 0.35 * wide)), rng.uniform(8.0, 50.0)
        t = (y - center[1]) / long
        off = np.abs(x - center[0] - rng.normal(0.0, 0.4 * wide) - lean * (y - center[1]) - bend * t * t)
        ends = np.clip(np.minimum(y - a, b - y) / soft, 0.0, 1.0)
        clear *= 1.0 - rng.uniform(0.5, 1.0) * ends * np.clip(1.5 - off / (thick * (0.4 + 0.6 * ends)), 0.0, 1.0)
    out[:, x0:x1] = 1.0 - clear
    return out


def crack_line(rng, start, angle, length, bend):
    """一条弯弯折折的线，可能有分叉"""
    n = max(4, int(length / rng.uniform(3, 9)))
    turn = np.cumsum(rng.normal(0, bend, n))
    turn -= np.linspace(0, turn[-1], n) * rng.uniform(0.6, 1.0)
    step = length / n
    points = [np.array(start, float)]
    for k in range(n):
        points.append(points[-1] + step * np.array([math.sin(angle + turn[k]), math.cos(angle + turn[k])]))
    points = np.array(points)
    return points - points.mean(0) + np.array(start)


def paint(rng, h=384, w=384, clean=0.4):
    """返回 (BGR 图, 每一格是什么 (h/4, w/4))"""
    tone = np.array([rng.uniform(205, 250), rng.uniform(212, 250), rng.uniform(212, 252)], np.float32)
    if rng.random() < 0.15:
        tone *= np.array([rng.uniform(0.85, 1), rng.uniform(0.92, 1), 1.0], np.float32)       # 旧了发黄
    picture = background(rng, h, w, tone)
    # 叶片的两条边
    y = np.arange(h, dtype=np.float32)
    middle = 0.5 * w + rng.uniform(-28, 28) + rng.uniform(-0.05, 0.05) * (y - 0.5 * h)
    wide = np.exp(rng.uniform(math.log(14), math.log(330)))        # 从正前方看只看到厚度，十几厘米
    half = 0.5 * wide * (1.0 + rng.uniform(-0.15, 0.15) * (y / h - 0.5) * 2 + rng.uniform(-0.03, 0.03) * np.sin(y / h * math.pi))
    if wide < 110 and rng.random() < 0.25:      # 叶尖
        tip = rng.uniform(0.3, 0.9) * h
        ahead = np.clip((y - tip) if rng.random() < 0.5 else (tip - y), -1e3, 1e3)
        half = half * np.sqrt(np.clip(1.0 - np.clip(1.0 + ahead / rng.uniform(25, 90), 0, 1) ** 2, 0, 1))
    left, right = middle - half, middle + half
    x = np.arange(w, dtype=np.float32)[None, :]
    cover = np.clip(np.minimum(x + 0.5 - left[:, None], right[:, None] - x + 0.5), 0, 1)      # 叶片盖住了多少
    inside = cover > 0.5
    skin = tone * shades(rng, left, right, w)[..., None]
    skin = skin + (cloud(rng, h, w, rng.uniform(30, 120))[..., None] - 0.5) * rng.uniform(0, 22)

    # ---- 不是缺陷的东西 ----
    if rng.random() < 0.6:              # 顺着叶片的雨痕、灰
        k = cv2.resize(rng.random((int(h / rng.uniform(40, 160)) + 2, int(w / rng.uniform(2, 8)) + 2)).astype(np.float32), (w, h), interpolation=cv2.INTER_CUBIC)
        skin = skin - np.clip(k - rng.uniform(0.6, 0.85), 0, 1)[..., None] * rng.uniform(10, 85)
    if rng.random() < 0.35:             # 合模缝、贴的边条
        at = rng.uniform(0.05, 0.95)
        line = np.abs(x - (left + at * (right - left))[:, None])
        skin = skin + np.clip(1.2 - line / rng.uniform(0.6, 1.5), 0, 1)[..., None] * rng.uniform(-28, 18)
    if rng.random() < 0.2:              # 修补过的一块，颜色有一点不一样
        a, b = np.sort(rng.uniform(0, h, 2))
        c, d = np.sort(rng.uniform(0, w, 2))
        k = ((y[:, None] > a) & (y[:, None] < b) & (x > c) & (x < d)).astype(np.float32)
        skin = skin + k[..., None] * rng.uniform(-18, 14)
    for _ in range(rng.integers(1, 3) if rng.random() < 0.38 else 0):       # 机舱、塔筒、别的叶片的影子：一条边，或者一个尖角，边可能是弯的
        px, py = rng.uniform(float(left.min()), float(right.max())), rng.uniform(0, h)
        turn = rng.uniform(0, 2 * math.pi)
        away = y[:, None] - py
        bent = x - px + rng.uniform(-60, 60) * (away / h) ** 2
        k = bent * math.cos(turn) + away * math.sin(turn) > 0
        if rng.random() < 0.65:
            turn += math.pi - np.exp(rng.uniform(math.log(0.08), math.log(2.4)))        # 尖的多一些
            other = (x - px + rng.uniform(-60, 60) * (away / h) ** 2) * math.cos(turn) + away * math.sin(turn) > 0
            k = k & other if rng.random() < 0.7 else k | other
        skin = skin * (1.0 - cv2.GaussianBlur(k.astype(np.float32), (0, 0), np.exp(rng.uniform(math.log(0.4), math.log(6))))[..., None] * rng.uniform(0.15, 0.6))
    if rng.random() < 0.3:              # 警示带
        a = rng.uniform(-40, h)
        b = a + rng.uniform(40, 220)
        k = np.clip(np.minimum(y - a, b - y) + 0.5, 0, 1)[:, None, None]
        skin = skin * (1 - k) + k * np.array([rng.uniform(20, 70), rng.uniform(20, 90), rng.uniform(150, 235)]) * (skin.mean(2, keepdims=True) / 225.0)
    skin = skin.astype(np.float32)
    for _ in range(rng.integers(1, 3) if rng.random() < 0.45 else 0):      # 编号、标志
        ink = np.zeros((h, w), np.uint8)
        text = ''.join(rng.choice(list('ABCDEFGHKLMNPRSTUVWXYZ0123456789-'), rng.integers(1, 5)))
        scale = np.exp(rng.uniform(0.0, math.log(8.0)))
        cv2.putText(ink, text, (int(rng.uniform(-0.05, 0.7) * w), int(rng.uniform(0.2, 1.05) * h)), int(rng.choice([0, 2, 3, 4])), scale, 255, max(2, int(scale * rng.uniform(1.5, 5.0))), cv2.LINE_AA)
        turn = rng.integers(0, 4)
        ink = np.rot90(ink, turn) if h == w else ink
        squeeze = rng.uniform(0.25, 1.0) if rng.random() < 0.6 else 1.0         # 斜着看就窄了
        ink = cv2.warpAffine(np.ascontiguousarray(ink), np.float32([[squeeze, 0, rng.uniform(0, 1.0 - squeeze) * w], [0, 1, 0]]), (w, h), flags=cv2.INTER_AREA)
        color = np.array([[60, 60, 62], [150, 70, 30], [40, 40, 190], [30, 30, 30]][rng.integers(0, 4)], np.float32)
        k = (ink.astype(np.float32) / 255.0)[..., None] * rng.uniform(0.6, 1.0)
        skin = skin * (1 - k) + color * k
    for _ in range(rng.integers(1, 4) if rng.random() < 0.45 else 0):       # 接闪器、排水孔：圆圆的、边很整齐
        row = rng.uniform(0, h)
        c = (int(rng.uniform(np.interp(row, y, left), np.interp(row, y, right)) * 16), int(row * 16))
        r = rng.uniform(1.5, 6.0)
        shade = float(rng.uniform(60, 190))
        cv2.circle(skin, c, int(r * 16), (shade, shade, shade * rng.uniform(0.95, 1.05)), -1, cv2.LINE_AA, 4)
        if rng.random() < 0.4:
            cv2.circle(skin, c, int((r + 1.5) * 16), (shade * 0.6,) * 3, 1, cv2.LINE_AA, 4)
    if rng.random() < 0.08:             # 一排小三角：涡流发生器
        at, gap = rng.uniform(0.1, 0.9), rng.uniform(7, 14)
        for yy in np.arange(0, h, gap):
            xx = float(np.interp(yy, y, left + at * (right - left)))
            cv2.line(skin, (int(xx - 3), int(yy)), (int(xx + 3), int(yy + (2 if int(yy / gap) % 2 else -2))), tuple(float(v) for v in 0.6 * tone), 1, cv2.LINE_AA)

    # ---- 缺陷 ----
    label = np.full((h, w), CLEAN, np.uint8)
    line = np.zeros((h, w), np.uint8)
    doubt = np.zeros((h, w), bool)
    if rng.random() > clean:
        for _ in range(rng.integers(1, 4)):
            kind = int(rng.choice([EROSION, CRACK, BURN, OIL], p=[0.32, 0.36, 0.17, 0.15]))
            cy = float(rng.uniform(0.02, 0.98) * h)
            l, r = float(np.interp(cy, y, left)), float(np.interp(cy, y, right))
            room = max(4.0, r - l)
            before = skin.copy()
            here = np.zeros((h, w), bool)
            light = np.clip(skin[int(np.clip(cy, 0, h - 1)), int(np.clip(0.5 * (l + r), 0, w - 1))].mean() / 225.0, 0.25, 1.1)
            if kind == EROSION:
                size = (np.exp(rng.uniform(math.log(4), math.log(min(34, 0.6 * room + 4)))), np.exp(rng.uniform(math.log(5), math.log(75))))
                side = rng.random()     # 多半在前缘
                cx = l + rng.uniform(-0.3, 0.7) * size[0] if side < 0.35 else r - rng.uniform(-0.3, 0.7) * size[0] if side < 0.7 else rng.uniform(l, r)
                k = blob(rng, h, w, (cx, cy), size, rng.uniform(0.3, 1.1), rng.uniform(2.5, 9))
                mask = k > 0
                base = np.array([[90, 105, 120], [70, 75, 80], [110, 135, 150], [60, 85, 115], [130, 135, 140]][rng.integers(0, 5)], np.float32) * rng.uniform(0.75, 1.2)
                rough = 0.6 + 0.8 * cloud(rng, h, w, rng.uniform(1.6, 6))[..., None]
                a = (np.clip(k * rng.uniform(3, 12), 0, 1) * rng.uniform(0.65, 1.0))[..., None]
                skin = skin * (1 - a) + base * rough * light * a
                if rng.random() < 0.3:  # 边上起皮，亮一点
                    ring = np.clip(1.0 - np.abs(k) * 12.0, 0, 1)[..., None]
                    skin = skin + ring * rng.uniform(5, 30)
                label[mask] = EROSION
                here = mask
            elif kind == CRACK:
                length = np.exp(rng.uniform(math.log(12), math.log(170)))
                along = rng.random()
                angle = rng.normal(0, 0.12) if along < 0.45 else math.pi / 2 + rng.normal(0, 0.2) if along < 0.85 else rng.uniform(0, math.pi)
                if along < 0.3:         # 贴着边开裂
                    cx = l + rng.uniform(3, 14) if rng.random() < 0.5 else r - rng.uniform(3, 14)
                else:
                    cx = rng.uniform(l + 4, max(l + 5, r - 4))
                thick = int(rng.choice([1, 2, 3], p=[0.35, 0.4, 0.25]))
                ink = np.zeros((h, w), np.uint8)
                points = crack_line(rng, (cx, cy), angle, length, rng.uniform(0.02, 0.35))
                cv2.polylines(ink, [np.round(points * 16).astype(np.int32)], False, 255, thick, cv2.LINE_AA, 4)
                for _ in range(rng.integers(0, 3) if rng.random() < 0.3 else 0):
                    p = points[rng.integers(0, len(points))]
                    more = crack_line(rng, p, angle + rng.uniform(0.4, 1.2) * rng.choice([-1, 1]), length * rng.uniform(0.1, 0.35), 0.2)
                    cv2.polylines(ink, [np.round((more - more[0] + p) * 16).astype(np.int32)], False, 255, max(1, thick - 1), cv2.LINE_AA, 4)
                a = (ink.astype(np.float32) / 255.0 * rng.uniform(0.6, 1.0))[..., None]
                skin = skin * (1 - a) + np.array([1.0, 1.0, 1.0]) * rng.uniform(15, 80) * a
                line[ink > 90] = 1
                here = ink > 90
            elif kind == BURN:
                size = np.exp(rng.uniform(math.log(5), math.log(26)))
                cx = rng.uniform(l, r)
                k = blob(rng, h, w, (cx, cy), (size, size * rng.uniform(0.7, 1.6)), rng.uniform(0.4, 1.2), rng.uniform(2.5, 8))
                halo, core = np.clip(k * rng.uniform(1.2, 3), 0, 1)[..., None], np.clip((k - rng.uniform(0.15, 0.45)) * 5, 0, 1)[..., None]
                skin = skin * (1 - halo * rng.uniform(0.5, 0.9)) + np.array([35, 55, 80], np.float32) * rng.uniform(0.4, 1.2) * light * halo * 0.7
                skin = skin * (1 - core) + rng.uniform(8, 48) * max(0.45, light) * core        # 烧黑的，背光时更黑
                if rng.random() < 0.4:  # 往外的放电纹
                    for _ in range(rng.integers(2, 7)):
                        p = crack_line(rng, (cx, cy), rng.uniform(0, 2 * math.pi), size * rng.uniform(0.8, 2.0), 0.3)
                        cv2.polylines(skin, [np.round((p - p[0] + (cx, cy)) * 16).astype(np.int32)], False, (40.0, 42.0, 46.0), 1, cv2.LINE_AA, 4)
                label[k > 0.12] = BURN
                here = k > 0.12
            else:
                size = (rng.uniform(6, max(7, min(45, 0.4 * room))), rng.uniform(60, 330))
                if rng.random() < 0.6:
                    a = trickles(rng, h, w, (rng.uniform(l, r), cy), *size) * rng.uniform(0.35, 0.9)
                else:                   # 斑斑驳驳的一片
                    k = blob(rng, h, w, (rng.uniform(l, r), cy), size, 0.5, rng.uniform(6, 20))
                    streak = cv2.resize(rng.random((int(h / rng.uniform(40, 120)) + 2, int(w / rng.uniform(2.5, 7)) + 2)).astype(np.float32), (w, h), interpolation=cv2.INTER_CUBIC)
                    a = np.clip(1.3 * k + 0.9 * (streak - 0.45), 0, 1) * rng.uniform(0.35, 0.85)
                color = np.array([rng.uniform(15, 70), rng.uniform(40, 95), rng.uniform(60, 125)], np.float32) * light
                skin = skin * (1 - a[..., None]) + color * a[..., None]
                here = (a > 0.25) & (label == CLEAN)
                label[here] = OIL
            if here.any() and np.abs(skin - before).max(2)[here].mean() < 16.0:        # 人也看不出来的，不算分
                doubt |= cv2.dilate(here.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
    picture = picture * (1 - cover[..., None]) + skin.astype(np.float32) * cover[..., None]

    # ---- 相机 ----
    if rng.random() < 0.7:
        picture = cv2.GaussianBlur(picture, (0, 0), rng.uniform(0.3, 1.1))
    gain = rng.uniform(0.75, 1.3)
    picture = 255.0 * np.clip(picture * gain / 255.0, 0, 1) ** rng.uniform(0.8, 1.3)
    picture = picture * (1.0 + rng.uniform(-0.06, 0.06, 3)) + rng.normal(0, rng.uniform(0.5, 6), picture.shape)
    picture = np.clip(picture, 0, 255).astype(np.uint8)

    # ---- 每一格是什么 ----
    gh, gw = h // STRIDE, w // STRIDE

    def share(mask):
        return mask.astype(np.float32).reshape(gh, STRIDE, gw, STRIDE).mean((1, 3))
    body = share(inside)
    grid = np.where(body >= 0.5, CLEAN, SKIP).astype(np.uint8)
    for kind in (OIL, EROSION, BURN):   # 盖住一半左右的不算分，这样圈出来的大小不偏大也不偏小
        k = share((label == kind) & inside) / np.maximum(body, 0.5)
        grid[(k > 0.35) & (k < 0.6) & (grid != SKIP)] = SKIP
        grid[(k >= 0.6) & (body >= 0.5)] = kind
    k = share((line > 0) & inside)
    grid[(k > 0) & (k < 0.10) & (grid != EROSION) & (grid != BURN)] = SKIP
    grid[(k >= 0.10) & (body >= 0.5) & (grid != EROSION) & (grid != BURN)] = CRACK
    grid[share(doubt) > 0.2] = SKIP
    # 抹掉外面。两条边和真的差一两个像素，偶尔多一点
    off = rng.normal(0, 4.0 if rng.random() < 0.15 else 1.2, 2)
    bend = rng.normal(0, 1.0, 2)[:, None] * (y / h * 2.0 - 1.0)
    one, two = left + off[0] + bend[0], np.maximum(left + off[0] + bend[0] + 1.0, right + off[1] + bend[1])
    picture = wipe(picture, one, two)
    grid[~inside_cells(one, two, gh, gw)] = SKIP
    if rng.random() < 0.5:
        picture, grid = picture[:, ::-1], grid[:, ::-1]
    return np.ascontiguousarray(picture), np.ascontiguousarray(grid)


def load_photos(folder):
    """
        自己的照片：文件夹里放 名字.png 和 名字_label.png
        ---名字.png 是拉平、把外面抹掉以后的图，1 cm 一个像素
        ---名字_label.png 是一样大的灰度图，每个像素写类别的编号，看 blade.py 的 CLASSES，255 是不算（叶片外面也写 255）
    """
    import os
    out = []
    for name in sorted(os.listdir(folder)):
        if not name.endswith('_label.png'):
            continue
        label = cv2.imread(os.path.join(folder, name), cv2.IMREAD_GRAYSCALE)
        picture = cv2.imread(os.path.join(folder, name.replace('_label.png', '.png')))
        if label is None or picture is None or label.shape != picture.shape[:2]:
            print(f'{name} 读不出来，或者和照片不一样大，跳过')
            continue
        out.append((picture, label))
    return out
