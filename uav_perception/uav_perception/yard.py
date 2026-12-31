import copy
import math

import cv2
import numpy as np

from uav_perception.camera import OPTICAL, pitch_rotation, yaw_rotation
from uav_perception.thermal import CRITICAL, NORMAL, NOTICE, SERIOUS, UNKNOWN

"""
    看变电站：长焦读指针表、认开关的分合指示牌，广角看刀闸转到哪里了
    ---表在哪里、表盘朝哪边都知道：先把那一块拉正，表盘就是一个大小已知的白圆，找到它；再绕着圆心转一圈，哪个方向从里到外都是黑的就是指针
    ---刀闸在哪里也知道：把导电臂那么高的一块水平面拉正，一个角度一个角度地试，哪个角度上有一根和两边都不一样的杆
    ---都是直接算的，不用训练
"""

DOTS = 600          # 读表时，拉正以后每米多少像素
COARSE, REACH = 250, 1.3        # 找表盘时每米多少像素，往四周找多远 m：无人机的位置、朝向会差一点，表不一定在算出来的地方
ARM_DOTS = 40       # 刀闸那一块每米多少像素


def flatten(image, camera, center, right, up, half, dots, outside=0):
    """把过 center 的一块平板拉正，right、up 是图上朝右、朝上的方向，half 是一半多大 m。画面外面的填上 outside"""
    center, right, up = [np.asarray(v, float) for v in (center, right, up)]
    corners = [center + a * half * right + b * half * up for a, b in ((-1, 1), (1, 1), (1, -1), (-1, -1))]
    uv, depth = camera.project(corners)
    if (depth < 0.5).any():
        return None
    n = int(round(2.0 * half * dots))
    m = cv2.getPerspectiveTransform(np.array([[0, 0], [n, 0], [n, n], [0, n]], np.float32) - 0.5, uv.astype(np.float32) - 0.5)
    return cv2.warpPerspective(image, m, (n, n), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_CONSTANT, borderValue=(outside,) * 3)


# ---------- 对准 ----------
def shifted(camera, du, dv):
    """同一个相机，画面整个挪了 (du, dv) 像素"""
    out = copy.copy(camera)
    out.cx, out.cy = camera.cx + du, camera.cy + dv
    return out


def turned(camera, left, down):
    """同一个相机，机头再往左转 left、云台再往下 down rad"""
    out = copy.copy(camera)
    out.r = yaw_rotation(left) @ camera.r @ OPTICAL.T @ pitch_rotation(down) @ OPTICAL
    return out


def align(image, camera, columns, reach=1.0):
    """
        无人机的位置、朝向会差一点，画面就会整个挪一点。瓷柱在哪里、多粗是知道的，挪到柱子里的颜色和旁边一圈分得最开，就是对准了
        ---顺着柱子挪一点，旁边还是旁边，看不出来；所以再看柱顶上面那一小截：那里是金属的头，不是瓷的
        ---columns 是 [(顶, 底, 半径)]，reach 是最多差多少 m。返回 (往右几个像素, 往下几个像素, 有多大把握)，看不到柱子时把握是 0
    """
    ends, depth = camera.project([p for a, b, _ in columns for p in (a, b)])
    if (depth < 1.0).any():
        return 0.0, 0.0, 0.0
    ends, far = ends.reshape(-1, 2, 2), depth.reshape(-1, 2).mean(1)
    wide = np.array([2.0 * r for _, _, r in columns]) * camera.fx / far
    span = reach * camera.fx / float(far.mean())
    du = dv = 0.0
    for scale, look in ((0.5, span), (1.0, 3.0)):           # 先缩小一半粗找，再细找
        picture = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA).astype(np.float32) if scale < 1.0 else image.astype(np.float32)
        n = int(math.ceil(look * scale))
        points = (ends + (du, dv)) * scale
        x0, y0 = np.floor(points.min((0, 1)) - 2.0 * wide.max() * scale).astype(int)
        x1, y1 = np.ceil(points.max((0, 1)) + 2.0 * wide.max() * scale).astype(int)
        inside, around, above = [np.zeros((y1 - y0 + 1, x1 - x0 + 1), np.uint8) for _ in range(3)]
        for mask, value, k in ((around, 1, 2.2), (around, 0, 1.3), (inside, 1, 0.75), (above, 1, 0.6)):
            for (a, b), w in zip(points, wide * scale):
                up = (a - b) / max(1e-6, float(np.linalg.norm(a - b)))
                p, q = (a + 0.25 * w * up, a + 0.75 * w * up) if mask is above else (a - 0.3 * w * up, b + 0.3 * w * up) if mask is inside else (a, b)
                cv2.line(mask, *[tuple(int(round((v[i] - (x0, y0)[i]) * 16.0)) for i in (0, 1)) for v in (p, q)], value, max(1, int(round(k * w))), cv2.LINE_8, 4)
        above[inside > 0] = 0
        # 画面外面的不算：四周补一圈空的，另外数一数每种挪法有多少落在画面里
        pad = n + max(0, -x0, -y0, x1 + 1 - picture.shape[1], y1 + 1 - picture.shape[0])
        full = cv2.copyMakeBorder(picture, pad, pad, pad, pad, cv2.BORDER_CONSTANT)
        ones = cv2.copyMakeBorder(np.ones(picture.shape[:2], np.float32), pad, pad, pad, pad, cv2.BORDER_CONSTANT)
        part = (slice(y0 - n + pad, y1 + n + pad + 1), slice(x0 - n + pad, x1 + n + pad + 1))
        full, ones = full[part], ones[part]
        sums = []
        for mask in (inside, around, above):
            mask = mask.astype(np.float32)
            count = cv2.matchTemplate(ones, mask, cv2.TM_CCORR)
            total, square = [np.stack([cv2.matchTemplate(v[..., k], mask, cv2.TM_CCORR) for k in range(3)], 2) for v in (full, full * full)]
            mean = total / np.maximum(count, 1.0)[..., None]
            sums.append((mean, np.maximum(square / np.maximum(count, 1.0)[..., None] - mean * mean, 0.0), count / max(1.0, float(mask.sum()))))
        m0, v0, seen = sums[0]
        side, top = [((m0 - m1) ** 2 / (v0 + v1 + 40.0)).max(2) for m1, v1, _ in sums[1:]]
        apart = (np.log1p(side) + 0.5 * np.log1p(top)) * np.clip(2.0 * seen - 0.6, 0.0, 1.0)
        y, x = np.mgrid[-n:n + 1, -n:n + 1]
        score = apart * (1.0 - 0.25 * np.hypot(x, y) / max(1.0, 1.42 * n))          # 差不多像的，挑挪得少的
        v, u = np.unravel_index(int(np.argmax(score)), score.shape)
        du, dv = du + (u - n) / scale, dv + (v - n) / scale
        if scale < 1.0 and not apart.max() > 0.0:
            return 0.0, 0.0, 0.0
    return float(du), float(dv), float(np.clip(0.5 * apart[v, u], 0.0, 1.0))


# ---------- 指针表 ----------
def dial_axes(meter):
    """站在表前面看，表盘的右边、上边是哪个方向"""
    c, s = math.cos(meter.yaw), math.sin(meter.yaw)
    return np.array([-s, c, 0.0]), np.array([-math.sin(meter.tilt) * c, -math.sin(meter.tilt) * s, math.cos(meter.tilt)])


def find_dial(gray, radius):
    """
        找白圆：里面亮、外面一圈（表壳）不管往哪个方向都比里面暗。返回 (x, y, 有多明显 0 到 1)
        ---一圈分成八份，取第二暗不下去的那一份：反光、背后的东西挡住一份没有关系
    """
    n = int(1.35 * radius) + 1
    y, x = np.mgrid[-n:n + 1, -n:n + 1].astype(np.float32)
    r, a = np.hypot(x, y), np.arctan2(y, x)
    inner = (r < 0.88 * radius).astype(np.float32)
    image = gray.astype(np.float32)
    light = cv2.filter2D(image, -1, inner / inner.sum(), borderType=cv2.BORDER_CONSTANT)
    gaps = []
    for k in range(8):
        part = ((r > 1.05 * radius) & (r < 1.24 * radius) & (np.floor((a + math.pi) / (2.0 * math.pi) * 8.0).clip(0, 7) == k)).astype(np.float32)
        gaps.append(light - cv2.filter2D(image, -1, part / part.sum(), borderType=cv2.BORDER_CONSTANT))
    score = np.sort(np.stack(gaps), 0)[1] / np.maximum(light, 25.0)
    v, u = np.unravel_index(int(np.argmax(score)), score.shape)
    return float(u), float(v), float(score[v, u])


def center_dial(gray, u, v, radius):
    """白圆的圆心、半径再量细一点：比四周亮的那一片，补上里面的字和指针，取它的外圈"""
    n = int(1.25 * radius) + 2
    x0, y0 = int(round(u)) - n, int(round(v)) - n
    if x0 < 0 or y0 < 0 or x0 + 2 * n + 1 > gray.shape[1] or y0 + 2 * n + 1 > gray.shape[0]:
        return None
    part = gray[y0:y0 + 2 * n + 1, x0:x0 + 2 * n + 1].astype(np.float32)
    y, x = np.mgrid[-n:n + 1, -n:n + 1]
    r = np.hypot(x, y)
    white, dark = float(np.percentile(part[r < 0.8 * radius], 70)), float(np.median(part[(r > 1.05 * radius) & (r < 1.2 * radius)]))
    mask = ((part > 0.5 * (white + dark)) & (r < 1.18 * radius)).astype(np.uint8)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    if count < 2:
        return None
    shape = np.column_stack(np.nonzero(labels == 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))))[:, ::-1].astype(np.int32)
    hull = cv2.convexHull(shape)
    m = cv2.moments(hull)
    if m['m00'] < 1.0:
        return None
    size = math.sqrt(m['m00'] / math.pi)
    if not 0.8 * radius < size < 1.25 * radius:
        return None
    return m['m10'] / m['m00'] + x0, m['m01'] / m['m00'] + y0, size + 0.5, white


def is_dial(gray, u, v, radius, rules):
    """
        找到的白圆是不是表盘：里面除了数字、指针都是白的，圆心有指针的轴，四周一圈表壳是暗的（八份里允许有一份不暗）
        ---地上的石子、两根瓷柱中间的空当，碰巧也像个白圆，还能“读”出数来；这三样凑不齐
    """
    y, x = np.mgrid[:gray.shape[0], :gray.shape[1]]
    r, a = np.hypot(x - u, y - v) / radius, np.arctan2(y - v, x - u)
    face = gray[r < 0.65].astype(np.float32)
    white = float(np.percentile(face, 70))
    part = np.where((r > 1.02) & (r < 1.10), np.floor((a + math.pi) / (2.0 * math.pi) * 8.0).clip(0, 7), -1.0)
    rim = sorted(float(np.median(gray[part == k])) for k in range(8))
    return float((face > 0.8 * white).mean()) >= rules['face'] and float(np.median(gray[r < 0.07])) <= rules['hub'] * white and rim[-2] <= rules['rim'] * white


def find_needle(red, u, v, radius, white, start, sweep):
    """
        指针指着多少度（12 点是 0，顺时针）。返回 (角度, 有多明显 0 到 1)
        ---从里到外分四段，每一段都黑才是指针；数字、刻度只黑其中一段
        ---有多明显：比别的方向上最像的那一处多多少。指针在图上只有半个像素宽，黑得不多，但是别的方向上几乎没有
        ---只看红色通道：红色的那根细针（记最高温度的）在红色通道里和白底一样亮，自然看不见
    """
    angles = np.radians(np.arange(start - 6.0, start + sweep + 6.0, 0.5))
    parts = []
    for r0, r1 in ((0.26, 0.38), (0.38, 0.50), (0.50, 0.62), (0.62, 0.74)):
        r = np.linspace(r0, r1, 6)[:, None] * radius
        x, y = u + r * np.sin(angles), v - r * np.cos(angles)
        value = cv2.remap(red.astype(np.float32), x.astype(np.float32), y.astype(np.float32), cv2.INTER_LINEAR)
        parts.append(1.0 - value.mean(0) / white)
    parts = cv2.GaussianBlur(np.stack(parts), (9, 1), 0)
    parts = parts - np.median(parts, 1, keepdims=True)
    least = np.sort(parts, 0)[0]
    k = int(np.argmax(least))
    near = slice(max(0, k - 14), min(len(angles), k + 15))
    weight = np.maximum(parts[:, near].mean(0) - 0.35 * parts[:, near].mean(0).max(), 0.0)      # 靠外的那几段离圆心远，指得准，一起平均
    angle = float((angles[near] * weight).sum() / max(1e-6, weight.sum()))
    others = least[np.abs(np.arange(len(least)) - k) > 24]
    return math.degrees(angle), float(least[k] - max(0.0, float(others.max())))


def on_plane(camera, uv, point, normal):
    """画面上 uv 那个像素，落在过 point、朝着 normal 的平面上的哪一点"""
    ray = camera.ray(*uv)
    return camera.t + ray * float((np.asarray(point) - camera.t) @ normal) / float(ray @ normal)


def read_meter(image, camera, meter, scale, rules, trim=(0.0, 0.0)):
    """
        从一张长焦图里读一块表。返回 {'value', 'sure', 'picture', 'offset', 'center'}，没有读出来时 value 是 NaN
        ---offset 是表盘偏离画面正中多少 rad：(往左转多少, 往下转多少)。没有拍全、没有拍清楚时照着它转过去；没有找到表盘就是 None
        ---center 是表盘在图上看到的地方，换算到空间里的位置
        ---trim 是已经知道画面总是偏多少 rad（往左、往下）：找表盘、算它在哪里时都扣掉。
           偏了有朝向的原因，也有位置的原因，分不开；读数时表盘看着有多斜，两种原因正好反着，扣一半最准
    """
    right, up = dial_axes(meter)
    seen, camera = turned(camera, -trim[0], -trim[1]), turned(camera, -0.5 * trim[0], -0.5 * trim[1])
    size = 0.5 * float(scale['size'])                   # 表盘的半径 m，白的部分占 0.93
    out = {'value': float('nan'), 'sure': 0.0, 'picture': None, 'offset': None, 'center': None}
    flat = flatten(image, seen, meter.center, right, up, REACH, COARSE, 255)         # 外面填成白的，免得把画面的边角当成黑的表壳
    if flat is None:
        return out
    u, v, sure = find_dial(cv2.cvtColor(flat, cv2.COLOR_BGR2GRAY), 0.93 * size * COARSE)
    if sure < rules['dial']:
        return out
    half = 0.5 * len(flat)
    center = np.asarray(meter.center) + (u + 0.5 - half) / COARSE * right - (v + 0.5 - half) / COARSE * up
    center = on_plane(camera, seen.project([center])[0][0], meter.center, np.cross(right, up))
    flat = flatten(image, camera, center, right, up, 1.7 * size, DOTS)
    half, gray = 0.5 * len(flat), cv2.cvtColor(flat, cv2.COLOR_BGR2GRAY)
    found = center_dial(gray, half - 0.5, half - 0.5, 0.93 * size * DOTS)
    if found is not None and not is_dial(gray, *found[:3], rules):
        return out
    if found is not None:
        center = center + (found[0] + 0.5 - half) / DOTS * right - (found[1] + 0.5 - half) / DOTS * up
    at = camera.project([center])[0][0]
    out['center'] = on_plane(seen, at, meter.center, np.cross(right, up))
    out['offset'] = math.atan((camera.cx - at[0]) / camera.fx), math.atan((at[1] - camera.cy) / camera.fy)
    turn = np.arange(12) / 12.0 * 2.0 * math.pi
    ring = camera.project(center + 1.12 * size * (np.cos(turn)[:, None] * right + np.sin(turn)[:, None] * up))[0]
    if found is None or ring.min() < 1.0 or ring[:, 0].max() > camera.width - 2 or ring[:, 1].max() > camera.height - 2:
        return out                      # 表盘没有拍全
    u, v, radius, white = found
    low, high = [float(k) for k in scale['range']]
    start, sweep = float(scale['start']), float(scale['sweep'])
    angle, clear = find_needle(flat[..., 2], u, v, radius / 0.93, white, start, sweep)
    out['picture'] = cv2.resize(flat, (240, 240), interpolation=cv2.INTER_CUBIC)
    sure = min(1.0, sure) * min(1.0, 5.0 * clear)
    if clear >= rules['needle'] and sure >= rules['sure']:
        out.update(value=min(max(low + (angle - start) / sweep * (high - low), low), high), sure=sure)
    return out


def read_lamp(image, camera, read, site, breaker):
    """开关的分合指示牌：红的是合，绿的是分。它和压力表隔多远是知道的，从找到的表盘算过去。返回 ('closed'、'open' 或者 '', 把握, 拉正的图)"""
    if read['center'] is None:
        return '', 0.0, None
    meter = site.meters[f'{breaker}-sf6']
    right, up = dial_axes(meter)
    wide = flatten(image, camera, read['center'] + np.subtract(site.lamp(breaker), meter.center), right, up, 0.10, DOTS)
    if wide is None:
        return '', 0.0, None
    k = int(round(0.068 * DOTS))
    part = wide[k:-k, k:-k]                 # 只看牌子中间那一块
    b, g, r = [part[..., k].astype(np.float32) for k in range(3)]
    red, green = float(((r > 1.6 * g) & (r > 1.6 * b) & (r > 40)).mean()), float(((g > 1.25 * r) & (g > 1.25 * b) & (g > 40)).mean())
    if max(red, green) < 0.35:
        return '', 0.0, wide
    return ('closed' if red > green else 'open'), abs(red - green), wide


# ---------- 刀闸 ----------
class SwitchReader:
    """
        看一组刀闸的三相，两根导电臂各转了多少度：0 是合到位，90 是分到位
        ---先对准：无人机的位置会差一点，整块图就会挪一点。六根支柱是不动的，它们在图上是什么方向、多宽都算得出来；六根臂不知道转到哪里，每个角度都试。挑加起来最像的那种挪法
        ---再细量：沿着每根臂一段一段地找杆的中间，连成一条直线，就是它的角度
    """

    def __init__(self, span, tall, thick=0.065, post=0.25):
        self.span, self.tall = span, tall       # 两个支柱隔多远；瓷柱多高
        self.angles = np.arange(-15.0, 106.0, 5.0)
        self.half = 2.2                         # 拉正的那一块一半多大 m
        self.reach = int(0.4 * ARM_DOTS)        # 用 align 对过以后，图上的位置最多还差多少像素
        self.thick = 1.15 * thick * ARM_DOTS, 0.85 * post * ARM_DOTS     # 从中间往两边多远，就不是杆了
        self.post = post * ARM_DOTS             # 瓷柱多粗
        self.radii = np.linspace(0.12, 0.5 * span - 0.03, 10) * ARM_DOTS
        self.core = int(math.ceil((1.05 * span + 0.05) * ARM_DOTS)) + int(math.ceil(self.thick[1])) + 4       # 臂转不到比这更远的地方，找杆只算中间这一块

    def flat(self, image, camera, center):
        """导电臂那么高的一块水平面，图上右边是 x，上边是 y。看不全就是 None"""
        c = np.asarray(center, float)
        ends, depth = camera.project([c + [x, y, 0.0] for x in (-0.6, 0.6) for y in (-0.7, 0.7)])
        if (depth < 0.5).any() or (ends < 0).any() or (ends[:, 0] > camera.width).any() or (ends[:, 1] > camera.height).any():
            return None
        return flatten(image, camera, c, (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), self.half, ARM_DOTS)

    def posts(self, camera, center):
        """两根支柱从上到下，落在这块水平面上是从哪里到哪里：[(顶, 底)]，相对图的中间，像素"""
        c, eye, out = np.asarray(center, float), camera.t, []
        for s in (-0.5, 0.5):
            top = c + [0.0, s * self.span, -0.2]
            ends = []
            for p in (top, top - [0.0, 0.0, self.tall]):
                hit = eye + (p - eye) * (c[2] - eye[2]) / (p[2] - eye[2]) - c
                ends.append(np.array([hit[0], -hit[1]]) * ARM_DOTS)
            out.append(tuple(ends))
        return out

    @staticmethod
    def direction(k, angle):
        """第 k 根臂（0 是 y 小的那根）转到 angle 时，在图上往右、往下各多少"""
        t, s = math.radians(angle), -1.0 if k == 0 else 1.0
        return math.sin(t), s * math.cos(t)

    @staticmethod
    def angle_of(k, d):
        """图上的方向 -> 第 k 根臂的角度"""
        return math.degrees(math.atan2(d[0], d[1] * (1.0 if k == 1 else -1.0)))

    @staticmethod
    def bars(x, dx, dy, aways, strong=30.0):
        """
            每个像素上有没有一根顺着 (dx, dy) 的杆：正的是比两边都亮，负的是比两边都暗，绝对值是有多像 0 到 1
            ---aways 是往两边看多远，看两个距离：支柱上反光的那一条比紧挨着的瓷裙亮，但是比再外面的地面暗，不算
        """
        ink = np.zeros((7, 7), np.float32)      # 先顺着杆的方向平均几个像素，碎石、草的花纹就淡了
        cv2.line(ink, (int(round(3 - 3 * dx)), int(round(3 - 3 * dy))), (int(round(3 + 3 * dx)), int(round(3 + 3 * dy))), 1.0, 1)
        x = cv2.filter2D(x, -1, ink / ink.sum(), borderType=cv2.BORDER_REPLICATE)
        h, w = x.shape[:2]

        def aside(away):
            return cv2.warpAffine(x, np.float32([[1, 0, -away * dy], [0, 1, away * dx]]), (w, h), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_REPLICATE)
        sides = np.stack([aside(k * away) for away in aways for k in (1, -1)])
        bright, dark = (x - sides.max(0)).max(2), (sides.min(0) - x).max(2)
        return np.where(bright >= dark, np.clip(bright / strong, 0.0, 1.0), -np.clip(dark / strong, 0.0, 1.0)).astype(np.float32)

    def stand(self, image, post):
        """两根支柱在不在这里：柱子上的颜色和旁边一圈的颜色分得开就是对准了。返回 (往下挪, 往右挪)，最像的地方是 1"""
        c, n = image.shape[0] // 2, self.reach
        k = c - n
        inside, around = np.zeros((2 * k + 1, 2 * k + 1), np.uint8), np.zeros((2 * k + 1, 2 * k + 1), np.uint8)
        for a, b in post:
            p, q = [tuple(int(round(float(np.clip(v + k, -1e4, 1e4)) * 16)) for v in e) for e in (a, b)]
            cv2.line(around, p, q, 1, int(round(2.1 * self.post)), cv2.LINE_8, 4)
        for a, b in post:
            p, q = [tuple(int(round(float(np.clip(v + k, -1e4, 1e4)) * 16)) for v in e) for e in (a, b)]
            cv2.line(around, p, q, 0, int(round(1.25 * self.post)), cv2.LINE_8, 4)
            cv2.line(inside, p, q, 1, max(1, int(round(0.75 * self.post))), cv2.LINE_8, 4)
        around[inside > 0] = 0
        out = []
        for mask in (inside, around):
            ink = mask.astype(np.float32) / max(1.0, float(mask.sum()))
            mean, square = [cv2.filter2D(v, -1, ink, borderType=cv2.BORDER_REPLICATE)[k:c + n + 1 + (c - k - n), k:c + n + 1 + (c - k - n)] for v in (image, image * image)]
            out.append((mean, np.maximum(square - mean * mean, 0.0)))
        (m0, v0), (m1, v1) = out
        apart = ((m0 - m1) ** 2 / (v0 + v1 + 60.0)).max(2)
        return apart / max(1e-6, float(apart.max()))

    def gather(self, bars, points):
        """一串点（相对图的中间）上有多少是杆：(亮的还是暗的, 往下挪, 往右挪)"""
        n = self.reach
        c = bars.shape[0] // 2 - n
        parts = np.stack([bars[v:v + 2 * n + 1, u:u + 2 * n + 1] for u, v in ((int(round(c + x)), int(round(c + y))) for x, y in points)])
        return np.stack([np.maximum(parts, 0.0).mean(0), np.maximum(-parts, 0.0).mean(0)])

    def read(self, flats, posts, places):
        """
            flats 是三相各一张拉正的图（没有拍到的是 None），posts 是三相各自的支柱，places 是三相在 x 方向上各在哪里 m
            ---返回每一相的 [(角度, 有多像 0 到 1), 两根]
        """
        images = [f.astype(np.float32) if f is not None else None for f in flats]
        if all(f is None for f in images):
            return [None] * len(flats)
        n, fits, arms, stands = self.reach, [], [], []
        for image, post in zip(images, posts):
            if image is None:
                fits.append(None)
                arms.append(None)
                stands.append(None)
                continue
            stands.append(stand := self.stand(image, post))
            table, maps, c = [], {}, image.shape[0] // 2
            m = min(c, self.core)
            core = image[c - m:c + m, c - m:c + m]
            for k in (0, 1):
                root = (0.5 if k == 0 else -0.5) * self.span * ARM_DOTS         # 图上往下是正的，y 小的那根在下面
                for a in self.angles:
                    dx, dy = self.direction(k, a)
                    key = (round(abs(dx), 3), round(dy * (1.0 if dx >= 0 else -1.0), 3))
                    if key not in maps:
                        maps[key] = self.bars(core, dx, dy, self.thick)
                    table.append(self.gather(maps[key], [(r * dx, root + r * dy) for r in self.radii]))
            table = np.stack(table).reshape(2, len(self.angles), 2, 2 * n + 1, 2 * n + 1)
            for k, (a, b) in enumerate(post):       # 支柱自己的明暗条纹也像细杆：和支柱一个方向的，要别的方向都不像才算
                table[k] -= 0.35 * np.exp(-((self.angles - self.angle_of(k, b - a)) / 9.0) ** 2)[:, None, None, None]
            arms.append(table)
            fits.append(6.0 * stand + table.max(1).sum(0).max(0))
        turn, v, u = self.settle(fits, places)
        out = []
        for image, table, stand, x in zip(images, arms, stands, places):
            if image is None:
                out.append(None)
                continue
            found, (dv, du) = self.pick(table, stand, int(np.clip(v + self.lift(turn, x, places), 0, 2 * n)), u)
            found = [(self.fine(image, k, angle, du - n, dv - n, sign), sure) for k, (angle, sure, sign) in enumerate(found)]
            found = [(angle, min(sure, good)) for (angle, good), sure in found]
            out.append(found)
        return out

    def pick(self, table, stand, v, u, room=7):
        """
            整体对准以后，这一相还可以自己再挪 room 个像素以内，挑两根臂都最像杆的那一种
            ---两根臂是连着一起转的，角度差得多的不对；朝向的误差会让它们差几度
        """
        v0, u0 = max(0, v - room), max(0, u - room)
        part = table[:, :, :, v0:v + room + 1, u0:u + room + 1]
        y, x = np.mgrid[v0:v0 + part.shape[3], u0:u0 + part.shape[4]]
        extra = 1.0 * stand[v0:v + room + 1, u0:u + room + 1] - 0.03 * np.hypot(y - v, x - u)
        gap = 0.03 * np.maximum(np.abs(self.angles[:, None] - self.angles[None, :]) - 10.0, 0.0)
        pair = part[0][:, None] + part[1][None, :] - gap[..., None, None, None] + extra
        i, j, kind, y, x = np.unravel_index(int(np.argmax(pair)), pair.shape)
        best = pair[:, :, kind, y, x] >= pair[i, j, kind, y, x] - 0.05
        out = []
        for k, arm in enumerate((i, j)):
            top = np.flatnonzero(best.any(1 - k))
            top = top[np.abs(top - arm) <= 2]
            out.append((float(self.angles[top].mean()), float(part[k, arm, kind, y, x]), 1.0 if kind == 0 else -1.0))
        return out, (v0 + y, u0 + x)

    @staticmethod
    def lift(turn, x, places):
        """机头朝向差了 turn 度，两边那两相就一个往上、一个往下挪：往下多少像素"""
        return int(round(-math.radians(turn) * (x - places[len(places) // 2]) * ARM_DOTS))

    def settle(self, fits, places):
        """整块图往下、往右挪了多少，朝向差了多少度：三相加起来最像的"""
        n, best = self.reach, None
        y, x = np.mgrid[-n:n + 1, -n:n + 1] / ARM_DOTS
        near = 0.8 * np.hypot(x, y)
        for turn in np.arange(-5.0, 5.1, 1.0):
            total = -near - 0.06 * abs(turn)
            for fit, place in zip(fits, places):
                if fit is None:
                    continue
                k = self.lift(turn, place, places)
                total = total + np.roll(fit, -k, 0)
            v, u = np.unravel_index(int(np.argmax(total[5:-5])), total[5:-5].shape)
            if best is None or total[v + 5, u] > best[0]:
                best = (float(total[v + 5, u]), float(turn), int(v) + 5, int(u))
        self.moved = (best[3] - n, best[2] - n, best[1])
        return best[1:]

    def fine(self, image, k, angle, du, dv, sign):
        """沿着这根臂一段一段地横着切，找细杆的中间，再连成直线。sign 是杆比背景亮（1）还是暗（-1）。返回 (角度, 有几成的地方对得上)"""
        c = image.shape[0] // 2
        root = np.array([c + du, c + dv + (0.5 if k == 0 else -0.5) * self.span * ARM_DOTS])
        fine = 0.25
        near, far = [int(round(k / fine)) for k in self.thick]
        across = np.arange(-24 - far, 24 + far + 1) * fine
        r = np.linspace(0.10, 0.5 * self.span - 0.02, 24) * ARM_DOTS
        for _ in range(3):
            dx, dy = self.direction(k, angle)
            along, side = np.array([dx, dy]), np.array([-dy, dx])
            points = root + r[:, None, None] * along + across[None, :, None] * side
            cut = sign * cv2.remap(image, points[..., 0].astype(np.float32), points[..., 1].astype(np.float32), cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
            cut = cv2.blur(cut, (1, 5))
            bar = np.min([cut[:, far:-far] - cut[:, far + d:len(across) - far + d] for d in (near, -near, far, -far)], 0).max(2)        # 比两边都亮才是细杆，粗的支柱不算
            place = across[far:-far]
            power = np.maximum(bar - 0.4 * bar.max(1, keepdims=True), 0.0)
            middle = (power * place).sum(1) / np.maximum(power.sum(1), 1e-6)
            use = bar.max(1) > 8.0
            if use.sum() < 6:
                return angle, 0.0
            for _ in range(4):
                slope, base = np.polyfit(r[use], middle[use], 1)
                off = np.abs(middle - base - slope * r)
                use = (off <= max(0.6, 2.0 * float(np.median(off[use])))) & (bar.max(1) > 8.0)
                if use.sum() < 6:
                    break
            tip = np.array([dx, dy]) + slope * np.array([-dy, dx])          # 直线的方向，换回角度
            angle = self.angle_of(k, tip)
        return angle, float(((off < 1.2) & (bar.max(1) > 8.0)).mean())


# ---------- 判断 ----------
def judge_meter(site, meter, value, rules, oil=None):
    """一块表的读数正不正常，返回 (等级, 一句话)。油位要知道油温才能判断"""
    m, data = site.meters[meter], site.data
    unit = site.scales[m.kind]['unit']
    if m.kind == 'sf6':
        k = data['sf6']
        level = CRITICAL if value < k['lock'] else SERIOUS if value < k['alarm'] else NORMAL
        words = f'低于{"闭锁" if level == CRITICAL else "报警"}值 {k["lock" if level == CRITICAL else "alarm"]:.2f}' if level else '正常'
        return level, f'{value:.2f} {unit}，{words}'
    if m.kind == 'leak':
        first = site.leak_at_first(meter)
        more = value / first - 1.0
        level = SERIOUS if more > rules['leak']['serious'] else NOTICE if more > rules['leak']['notice'] else NORMAL
        return level, f'{value:.2f} {unit}，投运时 {first:.2f}，' + (f'大了 {100.0 * more:.0f}%' if level else '差不多')
    if m.kind == 'oil':
        limit = float(data['oil']['limit'])
        level = CRITICAL if value > limit + rules['oil']['critical'] else SERIOUS if value > limit else NORMAL
        return level, f'{value:.0f} 度，' + (f'超过 {limit:.0f} 度' if level else '正常')
    if oil is None:
        return UNKNOWN, f'{value:.1f} 格，没有读到油温，不知道该是几格，要人去核对'
    want = site.level_at(oil)
    off = abs(value - want)
    level = SERIOUS if off > rules['level']['serious'] else NOTICE if off > rules['level']['notice'] else NORMAL
    return level, f'{value:.1f} 格，油温 {oil:.0f} 度时应该是 {want:.1f} 格' + (f'，{"偏低" if value < want else "偏高"}' if level else '')


def judge_switch(arms, expected, rules):
    """
        一相刀闸：arms 是两根臂的角度。返回 (等级, 一句话, 现在是合是分)
        ---看两根的平均：机头朝向差几度，图上一根多转几度，另一根就少转几度，平均以后正好抵消
    """
    k, angle = rules['switch'], 0.5 * (arms[0] + arms[1])
    state = 'closed' if abs(angle) <= k['closed'] else 'open' if angle >= k['open'] else 'between'
    title = {'closed': '合着', 'open': '分着'}
    if state == 'between':
        return SERIOUS, f'导电臂转了 {angle:.0f} 度，' + ('没有合到位' if angle < 45.0 else '没有分到位'), state
    if state != expected:
        return CRITICAL, f'{title[state]}，应该{title[expected]}', state
    return NORMAL, f'{title[state]}，到位', state
