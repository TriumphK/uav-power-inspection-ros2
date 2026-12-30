from collections import namedtuple
import math

import cv2
import numpy as np

from uav_perception.thermal import CRITICAL, NORMAL, NOTICE, SERIOUS

"""
    看风机：先在正面看一眼，算出机头朝哪边、叶片停在哪个角度；再沿着叶片飞，一边飞一边找缺陷
    ---叶片在图上的位置算得出来，把它拉平成一条：竖着是离轮毂多远，横着是偏离叶片中心线多少，1 cm 一个像素
    ---叶片的两条边是知道的：先对准，边外面的天、地、塔筒都抹掉，网络只看叶片
    ---小网络判断每 4 cm 见方的一格是什么；同一个地方拍到好几次，多数图上都有才算，最后圈出缺陷、量尺寸
"""

SCALE = 100                         # 拉平以后每米多少像素
STRIDE = 4                          # 网络几个像素给一个判断
CELL = STRIDE / SCALE               # 一格多大 m
WIDE = 96                           # 横着多少格
CLASSES = ['clean', 'erosion', 'crack', 'burn', 'oil']      # 好的、腐蚀和涂层脱落、裂纹、雷击、油污
TITLES = {'erosion': '腐蚀、涂层脱落', 'crack': '裂纹', 'burn': '雷击损伤', 'oil': '油污'}
# 一张图上看到的：正对着哪里，从第几格开始，每一格是哪一类的把握，哪些格子在叶片上而且看清楚了，拉平的图（没有问题就不留），哪些格子拍到了
Look = namedtuple('Look', 'here first chance seen strip shot')
PLACES = {'leading': '前缘', 'trailing': '后缘', 'suction': '背风面', 'pressure': '迎风面'}


# ---------- 叶片停在哪个角度 ----------
def turbine_mask(color):
    """白的、灰的是风机，蓝的、绿的、黄的是天和地"""
    x = color.astype(np.float32)
    high, low = x.max(2), x.min(2)
    return ((high - low) < 0.17 * np.maximum(high, 1.0)) & (high > 60.0)


class Outline:
    """把风机的轮廓画到图上，和真的图比"""

    def __init__(self, site, frame, sides=14):
        self.site, self.frame, self.sides = site, frame, sides
        mask = turbine_mask(frame.color).astype(np.uint8) * 255
        self.mask = cv2.medianBlur(mask, 3).astype(np.float32) / 255.0
        self.shape = self.mask.shape
        self.middle = np.array([frame.camera.cx, frame.camera.cy])

    def fill(self, picture, points, move):
        uv, depth = self.frame.camera.project(points)
        if depth.min() < 1.0:
            return
        turn, dx, dy = move         # 相机的姿态差一点，在图上就是挪一点、转一点
        d = uv - self.middle
        uv = self.middle + np.stack([d[:, 0] - turn * d[:, 1] + dx, d[:, 1] + turn * d[:, 0] + dy], 1)
        hull = cv2.convexHull(np.round(uv * 16.0).astype(np.int32))
        cv2.fillConvexPoly(picture, hull, 255, cv2.LINE_AA, 4)

    def draw(self, yaw, azimuth, move=(0.0, 0.0, 0.0)):
        site, rotor = self.site, self.site.rotor(yaw, azimuth)
        out = np.zeros(self.shape, np.uint8)
        around = np.arange(self.sides) / self.sides * 2.0 * math.pi
        circle = np.stack([np.cos(around), np.sin(around)], 1)
        top = []
        for z, r in ((0.35 * site.tower_height, None), (site.tower_height, site.tower_radius[1])):
            r = r or site.tower_radius[0] + (site.tower_radius[1] - site.tower_radius[0]) * z / site.tower_height
            top.append(np.column_stack([np.array(site.position) + r * circle, np.full(self.sides, z)]))
        self.fill(out, np.vstack(top), move)
        length, width, height = site.nacelle
        front = rotor.hub - site.hub_radius * rotor.n
        self.fill(out, np.array([front - back * rotor.n + 0.5 * k * (sy * width * rotor.q + sz * height * rotor.w)
                                 for back, k in ((0.0, 0.72), (0.6, 0.95), (length, 0.82)) for sy in (-1, 1) for sz in (-1, 1)]), move)
        disc = circle[:, :1] * rotor.w + circle[:, 1:] * rotor.q
        self.fill(out, np.vstack([rotor.hub + at * site.hub_radius * rotor.n + k * site.hub_radius * disc for at, k in ((-1.0, 0.96), (0.0, 1.0), (0.8, 0.86), (1.55, 0.05))]), move)
        near = self.frame.camera
        reach = np.linalg.norm(rotor.hub - near.t) * 0.6 * max(near.width / near.fx, near.height / near.fy)
        stations = np.linspace(site.root, min(site.radius, site.root + reach), 9)
        for blade in site.blades:
            rings = [rotor.outline(blade, r, self.sides) for r in stations]
            for one, two in zip(rings, rings[1:]):
                self.fill(out, np.vstack([one, two]), move)
        return out

    def differ(self, yaw, azimuth, move=(0.0, 0.0, 0.0)):
        """画的和看到的有多少对不上：0 是完全一样，1 是完全不一样"""
        drawn = self.draw(yaw, azimuth, move).astype(np.float32) / 255.0
        return float(np.abs(drawn - self.mask).sum() / max(1.0, drawn.sum() + self.mask.sum()))


def find_rotor(site, frame, wide=28.0):
    """
        在机头前面看一张，返回 (Rotor, 有多像 0 到 1)
        ---把塔筒、机舱、三片叶片的轮廓画出来，和图上的比，一点一点调到最像
        ---轮毂在塔筒中心线前面几米，机头歪一点，轮毂就偏到塔筒的一边，叶片也一边变宽一边变窄，机头朝向就是这么看出来的
        ---wide 是停机角度比风机自己报的数最多差多少度
    """
    outline = Outline(site, frame)
    guess = site.rotor()
    first = min(np.arange(-wide, wide + 0.1, 2.0), key=lambda d: outline.differ(guess.yaw, guess.azimuth + math.radians(d)))
    # 五个数一起调：机头朝向、停机角度、相机转了多少、左右、上下
    x = np.array([guess.yaw, guess.azimuth + math.radians(first), 0.0, 0.0, 0.0])
    step = np.array([math.radians(6.0), math.radians(1.0), 0.006, 8.0, 8.0])
    limit = np.array([math.radians(25.0), math.radians(wide + 4.0), 0.03, 30.0, 30.0])
    center = np.array([guess.yaw, guess.azimuth, 0.0, 0.0, 0.0])

    def cost(v):
        over = np.maximum(0.0, np.abs(v - center) - limit) / limit
        return outline.differ(v[0], v[1], v[2:]) + float(over.sum())
    best = None
    for side in (1.0, -1.0):        # 从两边各试一次，免得停在半路
        found, value = simplex(cost, x + side * step * np.array([1.0, 0.0, 0.0, 0.0, 0.0]), step * np.array([-side, 1.0, 1.0, 1.0, 1.0]))
        if best is None or value < best[1]:
            best = (found, value)
    return site.rotor(best[0][0], best[0][1]), 1.0 - best[1]


def simplex(cost, start, step, times=260):
    """单纯形法：不用求导，几个数一起找最小"""
    n = len(start)
    points = [np.array(start)] + [start + step * np.eye(n)[i] for i in range(n)]
    values = [cost(p) for p in points]
    for _ in range(times):
        order = np.argsort(values)
        points, values = [points[i] for i in order], [values[i] for i in order]
        if np.all(np.abs(points[-1] - points[0]) < 0.01 * np.abs(step)):
            break
        middle = np.mean(points[:-1], 0)
        away = middle - points[-1]
        p = middle + away
        v = cost(p)
        if v < values[0]:
            far = middle + 2.0 * away
            w = cost(far)
            points[-1], values[-1] = (far, w) if w < v else (p, v)
        elif v < values[-2]:
            points[-1], values[-1] = p, v
        else:
            p = middle + (0.5 if v < values[-1] else -0.5) * away
            w = cost(p)
            if w < min(v, values[-1]):
                points[-1], values[-1] = p, w
            else:
                points = [points[0]] + [points[0] + 0.5 * (q - points[0]) for q in points[1:]]
                values = [values[0]] + [cost(q) for q in points[1:]]
    i = int(np.argmin(values))
    return points[i], values[i]


# ---------- 沿着叶片找缺陷 ----------
def wipe(strip, left, right, inset=3):
    """把叶片外面抹掉：每一行往里 inset 个像素的颜色，往外铺满。left、right 是每一行叶片的两条边，像素"""
    h, w = strip.shape[:2]
    left = np.clip(np.round(left + inset), 0, w - 1).astype(int)
    right = np.maximum(left, np.clip(np.round(right - inset), 0, w - 1).astype(int))
    rows = np.arange(h)
    x = np.arange(w)[None, :]
    soft = cv2.blur(strip, (3, 9))
    out = np.where((x < left[:, None])[..., None], soft[rows, left][:, None], strip)
    return np.where((x > right[:, None])[..., None], soft[rows, right][:, None], out).astype(np.uint8)


def edge_score(gradient, rows, columns, top=25.0, block=1.0):
    """
        沿着一条线走，两边的颜色差多少。columns 是 (行, 候选的线)，返回每条候选的分
        ---每 block 米先带着正负号平均：真的边一路上都是同一个方向，草地、树的花纹平均完就没有了
        ---差到 top 就算满分，免得只盯着最显眼的那一段
    """
    k = np.clip(np.round(columns).astype(int), 0, gradient.shape[1] - 1)
    picked = gradient[rows[:, None], k]                     # (行, 候选, 颜色)
    n = max(1, int(round((rows[-1] - rows[0]) / SCALE / block)))
    parts = [np.abs(part.mean(0)).max(1) for part in np.array_split(picked, n)]
    return np.minimum(np.stack(parts), top).mean(0)


def blade_like(strip):
    """像不像叶片：蓝的、绿的是天和地，不像；白的、灰的、黑的，还有发红、发褐的（警示带、腐蚀、油污）都算像"""
    x = strip.astype(np.float32)
    high, low = x.max(2), x.min(2)
    return (high - low < 0.17 * high) | (high < 40.0) | ((x[..., 2] > 1.08 * x[..., 1]) & (x[..., 2] > x[..., 0]))


def region_score(strip, seen, rows, left, right, beside=25):
    """
        按颜色看边对得对不对：每条边里面 beside 个像素该是叶片，外面该是天、是地。返回每条候选的 (里面比外面像叶片多少 0 到 1, 整个叶片里有多少像叶片)
        ---后面也是灰的（塔筒、阴天）时，里面外面一样，差就是 0，只能靠边
    """
    ok = seen[rows] > 250
    white = np.cumsum(np.pad(blade_like(strip[rows]) & ok, ((0, 0), (1, 0))), 1, dtype=np.float32)
    count = np.cumsum(np.pad(ok, ((0, 0), (1, 0))), 1, dtype=np.float32)
    k = np.arange(len(rows))[:, None]

    def part(a, b):
        a, b = [np.clip(np.round(v), 0, strip.shape[1]).astype(int) for v in (a, b)]
        return (white[k, b] - white[k, a]).sum(0), (count[k, b] - count[k, a]).sum(0)
    deep = np.minimum(beside, 0.5 * (right - left))
    score = 0.0
    for near, far in ((part(left + 2, left + deep), part(left - beside, left - 2)), (part(right - deep, right - 2), part(right + 2, right + beside))):
        ok = (near[1] > 0) & (far[1] > 0)
        score = score + 0.5 * np.where(ok, near[0] / np.maximum(near[1], 1.0) - far[0] / np.maximum(far[1], 1.0), 0.0)
    whole = part(left + 2, right - 2)
    return score, np.where(whole[1] > 0, whole[0] / np.maximum(whole[1], 1.0), 1.0)


def inside_cells(left, right, rows, columns):
    """哪些格子至少一半在叶片上"""
    a, b = left[:rows * STRIDE].reshape(rows, STRIDE).mean(1) / STRIDE, right[:rows * STRIDE].reshape(rows, STRIDE).mean(1) / STRIDE
    k = np.arange(columns)[None, :]
    return np.minimum(k + 1.0, b[:, None]) - np.maximum(k, a[:, None]) >= 0.5


class BladeNet:
    def __init__(self, path):
        self.net = cv2.dnn.readNetFromONNX(path)

    @staticmethod
    def blob(strips):
        return cv2.dnn.blobFromImages(strips, 1.0 / 63.75, mean=(127.5, 127.5, 127.5))

    def __call__(self, strip):
        """一条图 -> 每一格是哪一类的概率 (类, 行, 列)"""
        self.net.setInput(self.blob([strip]))
        out = self.net.forward()[0]
        e = np.exp(out - out.max(0, keepdims=True))
        return e / e.sum(0, keepdims=True)


class BladeScan:
    """
        一片叶片从一个方向看过去：add() 一张一张地加，finish() 圈出缺陷
        ---同一个地方会拍到好几张，多数图上都有才算；尺寸每张图各量一次，取中间的
    """

    def __init__(self, site, rotor, blade, net, rules):
        self.site, self.rotor, self.blade, self.net, self.rules = site, rotor, blade, net, rules
        self.o, self.b, self.n, self.s = rotor.line(blade)
        self.known = blade in rotor.offsets     # 叶片在哪里已经量准了
        self.rows = int(math.ceil((site.radius + 1.6) / CELL))
        self.t = None               # 横着的方向，第一张图定下来以后不变
        self.view = None            # 从叶片看相机的方向
        self.distance = 9.0         # 相机离叶片中心线多远
        self.border = -0.5 * WIDE * CELL        # 拉平的图最左边是偏离中心线多少 m。相机没有正对着中心线时，跟着相机挪
        self.shift = (0.0, 0.0) if self.known else None     # 上一张图里叶片中心线实际比算出来的偏了多少 m，和沿叶片的斜率
        self.centers = []           # [(离轮毂中心多远, 那里偏了多少)]，只记对得准的
        self.base = self.o          # 叶片从哪里开始。沿着叶片偏了多少，看到叶尖才知道，知道以后跟着挪
        self.tips = 0               # 看到过几次叶尖
        self.looks = []

    def add(self, frame):
        """返回这张图上看清楚了几米，0 是没有用上"""
        camera = frame.camera
        here = float((camera.t - self.base) @ self.b)
        v = camera.t - self.base - here * self.b
        distance = float(np.linalg.norm(v))
        if distance < 2.0:
            return 0.0
        v /= distance
        if self.t is None:
            self.t, self.view, self.distance = np.cross(self.b, -v), v, distance
            ahead = camera.r[:, 2]
            aim = float(ahead @ self.t) * distance / max(0.3, -float(ahead @ v))
            self.border += float(np.clip(aim, -1.2, 1.2)) if abs(aim) > 0.3 else 0.0
        elif v @ self.view < math.cos(math.radians(25.0)):
            return 0.0              # 换了一个方向，不是这一趟的
        reach = distance * 0.65 * max(camera.width / camera.fx, camera.height / camera.fy)
        r = np.arange(max(self.site.root + 0.4, here - reach), min(self.site.radius, here + reach), CELL)
        if len(r) < 8:
            return 0.0
        ok = np.zeros(len(r), bool)
        for side in (-0.4, 0.0, 0.4):           # 弦长的几分之几：三条线有一条在画面里就行
            uv, depth = camera.project(self.base + r[:, None] * self.b + side * self.site.section(here)[0] * self.t)
            ok |= (depth > 1.0) & (uv[:, 0] > 4) & (uv[:, 0] < camera.width - 5) & (uv[:, 1] > 4) & (uv[:, 1] < camera.height - 5)
        if ok.sum() * CELL < 1.0:
            return 0.0
        first, last = int(r[ok][0] / CELL), int(r[ok][-1] / CELL)
        strip = self.flatten(frame, first, last)
        if strip is None:
            return 0.0
        shift, slope, sure = self.align(strip, self.flatten(frame, first, last, ones=True), first, last)
        if sure >= self.rules['align_sure']:
            self.shift = (shift, slope)
            self.centers.append((here, shift + slope * (here - 0.5 * self.site.radius)))
        elif self.shift is None or sure < 0.0:
            return 0.0
        if last * CELL > self.site.radius - 0.3:
            self.find_tip(frame, first)
        strip, seen = self.unroll(frame, first, last, *self.shift)      # 边看不清（和后面的塔筒一个颜色）就用上一张的
        left, right = self.trim(strip, seen, first, last)
        shot = cv2.erode((cv2.resize(seen, (WIDE, last - first), interpolation=cv2.INTER_AREA) > 250).astype(np.uint8), np.ones((5, 5), np.uint8)) > 0       # 紧挨着画面边上的不要
        seen = shot & inside_cells(left, right, last - first, WIDE)
        chance = self.net(wipe(strip, left, right))
        doubt = (chance[1:].sum(0) * seen).max() > 0.5
        self.looks.append(Look(here, first, chance.astype(np.float16), seen, strip if doubt else None, shot))
        return (last - first) * CELL

    def flatten(self, frame, first, last, ones=False):
        """当成一块平板拉平，用来对边：第 first 格到第 last 格（离轮毂中心多远）"""
        r0, r1, x0, x1 = first * CELL, last * CELL, self.border, self.border + WIDE * CELL
        corners = []
        for r, x in ((r0, x0), (r0, x1), (r1, x1), (r1, x0)):
            corners.append(self.base + r * self.b + x * self.t)
        uv, depth = frame.camera.project(corners)
        if (depth < 1.0).any():
            return None
        width, height = WIDE * STRIDE, (last - first) * STRIDE
        flat = np.array([[0, 0], [width, 0], [width, height], [0, height]], np.float32) - 0.5
        m = cv2.getPerspectiveTransform(flat, uv.astype(np.float32) - 0.5)
        image = np.full(frame.color.shape[:2], 255, np.uint8) if ones else frame.color
        return cv2.warpPerspective(image, m, (width, height), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_CONSTANT if ones else cv2.BORDER_REPLICATE)

    def find_tip(self, frame, first, beyond=1.2):
        """
            叶尖在画面里：沿着叶片的中心线往外看，到哪里就不是叶片了，和图纸上的长度一比，就知道沿着叶片偏了多少
            ---横着偏多少每张图都量得出来，沿着叶片只有这一个地方可以对。朝向差 2 度，隔着 9 m 就差三十厘米
            ---从叶根飞过来的，前面看过的也跟着挪。后面是塔筒、是灰的天，看到的可能是别的东西的边，就不挪
        """
        last = int((self.site.radius + beyond) / CELL)
        strip, seen = self.flatten(frame, first, last), self.flatten(frame, first, last, ones=True)
        if strip is None:
            return
        shift, slope = self.shift
        rows = np.arange(0, len(strip), 2)
        r = first * CELL + (rows + 0.5) / SCALE
        middle = np.interp(r, *np.array([(v, 0.5 * sum(self.edges(v))) for v in np.linspace(r[0], self.site.radius, 12)]).T) + shift + slope * (r - 0.5 * self.site.radius)
        k = np.clip(np.round((middle - self.border) * SCALE).astype(int)[:, None] + np.arange(-3, 4), 0, strip.shape[1] - 1)
        ok = (seen[rows[:, None], k] > 250).all(1)
        near = ok & (r > self.site.radius - 1.6)
        if near.sum() < 60:
            return
        like, r = blade_like(strip[rows[near][:, None], k[near]]).mean(1) - 0.5, r[near]
        inner = np.cumsum(like)
        best = int(np.argmax(2.0 * inner - inner[-1]))      # 里面都像叶片，外面都不像
        if best < 15 or best > len(r) - 13 or like[:best].mean() < 0.35 or like[best + 1:].mean() > -0.35:
            return
        end = np.flatnonzero(near)[max(0, best - 30):best]
        if blade_like(strip[rows[end][:, None], np.clip(k[end, 3:4] + np.arange(-80, 81, 2), 0, strip.shape[1] - 1)]).mean() > 0.35:       # 真的叶尖不到 0.2
            return
        off = float(r[best]) - self.site.radius
        off = off if self.tips == 0 else 0.4 * off          # 第一次看到就挪过去，后面慢慢跟
        if self.tips == 0:
            n = int(round(off / CELL))
            self.looks = [k._replace(here=k.here - off, first=max(0, k.first - n)) for k in self.looks]
            self.centers = [(a - off, x) for a, x in self.centers]
        self.tips += 1
        self.base = self.base + off * self.b

    def unroll(self, frame, first, last, shift, slope):
        """
            按叶片真正的形状拉平，返回 (图, 哪些地方拍到了)
            ---后缘比中心线离相机近 1 m，当成平板的话那里就放大一成多，前后几张也对不上。所以每个点都按它在表面上的位置去图里找
        """
        height, width = (last - first) * STRIDE, WIDE * STRIDE
        x = (np.arange(width) + 0.5) / SCALE + self.border
        stations = np.linspace(first * CELL, last * CELL, max(3, int((last - first) * CELL / 0.4) + 2))
        rows = []
        for r in stations:
            side, _, skin = self.visible(float(np.clip(r, self.site.root, self.site.radius)))
            front = np.interp(x, side, (skin - self.o) @ self.view)
            across = x * (1.0 - front / self.distance) + shift + slope * (r - 0.5 * self.site.radius)
            uv, depth = frame.camera.project(self.base + r * self.b + across[:, None] * self.t + front[:, None] * self.view)
            uv[depth < 1.0] = -1e4
            rows.append(uv)
        rows = np.stack(rows).astype(np.float32)                # (站, 横着, 2)
        k = np.interp(first * CELL + (np.arange(height) + 0.5) / SCALE, stations, np.arange(len(stations)))
        low = np.minimum(k.astype(int), len(stations) - 2)
        part = (k - low).astype(np.float32)[:, None, None]
        uv = rows[low] * (1.0 - part) + rows[low + 1] * part
        h, w = frame.color.shape[:2]
        seen = (uv[..., 0] >= 0.5) & (uv[..., 0] <= w - 0.5) & (uv[..., 1] >= 0.5) & (uv[..., 1] <= h - 0.5)
        return cv2.remap(frame.color, uv[..., 0] - 0.5, uv[..., 1] - 0.5, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE), seen.astype(np.uint8) * 255

    def ring(self, r, points):
        """r 处绕叶片一圈的点：在拉平的图上偏离中心线多少 m，朝着相机这边凸出来多少 m。近的那一边看起来大一些，要算进去"""
        d = self.rotor.outline(self.blade, r, points) - self.o - r * self.b
        front = d @ self.view
        return (d @ self.t) * self.distance / (self.distance - front), front

    def edges(self, r):
        """r 处叶片的两条边偏离中心线多少 m"""
        side, _ = self.ring(r, 32)
        return float(side.min()), float(side.max())

    @staticmethod
    def slopes(strip, seen, size, half):
        """往左 half、往右 half 个像素的颜色差，画面外面的不算"""
        gray = cv2.blur(strip.astype(np.float32), size)
        ok = cv2.erode(seen, np.ones((size[1], 2 * half + size[0]), np.uint8))[:, half:-half] > 250
        return (gray[:, 2 * half:] - gray[:, :-2 * half]) * ok[..., None]

    def align(self, strip, seen, first, last):
        """
            两条边应该在哪里是知道的，挪一挪、转一点，和图上的对上：边要明显，里面要白、外面要不白
            ---和上一张差得多的，要更像才算：飞机的定位、朝向是慢慢变的
            ---返回 (偏多少, 斜率, 有多大把握)；里面混进了天和地就是没有对上，把握是 -1
        """
        gradient = self.slopes(strip, seen, (5, 5), 3)          # 往右 3 个像素是那条边
        rows = np.arange(first + 2, last - 2, 3)
        r = (rows + 0.5) * CELL
        body = r < self.site.radius - 1.5                       # 叶尖收得快，沿着叶片差一点就对不上，先不看它
        if body.sum() > 6:
            rows, r = rows[body], r[body]
        both = np.array([self.edges(v) for v in r])
        y = ((rows - first + 0.5) * STRIDE).astype(int)
        shifts = np.arange(-0.90, 0.901, 0.02)
        away = r.mean() - 0.5 * self.site.radius
        best = None
        for slope in (0.0,) if self.known else np.linspace(-0.03, 0.03, 7):
            left, right = [((both[:, side] + slope * (r - 0.5 * self.site.radius))[:, None] + shifts - self.border) * SCALE for side in (0, 1)]
            region, white = region_score(strip, seen, y, left, right)
            total = edge_score(gradient, y, left - 3.0) + edge_score(gradient, y, right - 3.0) + 40.0 * region
            if self.shift:
                total = total - np.minimum(8.0, 25.0 * np.abs(shifts + slope * away - self.shift[0] - self.shift[1] * away))
            k = int(np.argmax(total))
            if best is None or total[k] > best[2]:
                best = (float(shifts[k]), float(slope), float(total[k]), float(np.median(total)), float(white[k]))
        return best[0], best[1], (best[2] - best[3]) / 25.0 if best[4] > 0.9 else -1.0

    def trim(self, strip, seen, first, last, reach=4):
        """再沿着两条边细细地对一遍，每条边可以平移、歪一点、弯一点；紧挨着边，里面要像叶片，外面要不像。返回每一行叶片从哪里到哪里，像素"""
        h = strip.shape[0]
        rows = np.arange(2, h - 2, 6)
        t = 2.0 * rows / h - 1.0
        places = first * CELL + (rows + 0.5) / SCALE
        coarse = np.linspace(places[0], places[-1], 24)
        both = np.array([self.edges(v) for v in coarse])
        near = [np.array([self.edges(float(np.clip(v + d, self.site.root, self.site.radius))) for v in coarse]) for d in (-0.12, 0.12)]
        tight = [np.max([both[:, 0], *[k[:, 0] for k in near]], 0), np.min([both[:, 1], *[k[:, 1] for k in near]], 0)]      # 沿着叶片也会差十来厘米，叶尖收得快，往里让一点
        gradient = self.slopes(strip, seen, (3, 7), 2)          # 往右 2 个像素是那条边
        like = np.where(seen[rows] > 250, blade_like(strip[rows]).astype(np.float32), 0.5)      # 没拍到的地方不好说
        a, b, c = [v.ravel() for v in np.meshgrid(np.arange(-reach, reach + 1), np.arange(-4, 5), np.arange(-3, 4), indexing='ij')]
        bend = a + b * t[:, None] + c * (t[:, None] ** 2 - 0.33)
        cost = 0.1 * np.abs(a) + 0.15 * np.abs(b) + 0.25 * np.abs(c)
        out = []
        for side in (0, 1):
            x = (np.interp(places, coarse, both[:, side]) - self.border) * SCALE
            line = x[:, None] + bend
            deep = 4.0 if side == 0 else -4.0
            inner, outer = [like[np.arange(len(rows))[:, None], np.clip(np.round(line + d), 0, strip.shape[1] - 1).astype(int)].mean(0) for d in (deep, -deep)]
            best = int(np.argmax(edge_score(gradient, rows, line - 2.0, 60.0) + 30.0 * (inner - outer) - cost))
            out.append(np.interp(np.arange(h), rows, x + bend[:, best] + np.interp(places, coarse, tight[side] - both[:, side]) * SCALE))
        return [self.clear(strip, line, 1 if side == 0 else -1) for side, line in enumerate(out)]

    @staticmethod
    def clear(strip, line, toward, most=40):
        """边上还混着天和地的地方，一点一点往里让，最多 most 个像素。让了这么多还是天和地，这一行多半对错了，就当成没看到"""
        k = np.round(line).astype(int)[:, None] + toward * np.arange(3, most + 5)
        like = blade_like(strip[np.arange(len(line))[:, None], np.clip(k, 0, strip.shape[1] - 1)])
        good = np.lib.stride_tricks.sliding_window_view(like, 2, 1).all(2)       # 连着两个像素都像才算
        step = np.where(good.any(1), np.argmax(good, 1), strip.shape[1]).astype(np.float32)
        return line + toward * cv2.dilate(cv2.medianBlur(step[:, None], 5), np.ones((9, 1), np.uint8))[:, 0]

    def offset(self):
        """
            这一趟量出来叶片的中心线偏了多少，给 blade_offset 用：(从哪个方向看的 度, 叶片中间那一点偏多少 m, 沿着叶片每走 1 m 再偏多少)
            ---一张图可能对错，几十张连起来是一条直线，不在线上的不要。看得太短就量不准，返回 None
        """
        if len(self.centers) < 6 or np.ptp([k[0] for k in self.centers]) < 8.0:
            return None
        r, x = np.array(self.centers).T
        r = r - 0.5 * self.site.radius
        use = np.ones(len(r), bool)
        for _ in range(4):
            slope, middle = np.polyfit(r[use], x[use], 1)
            far = np.abs(x - middle - slope * r)
            use = far <= max(0.04, 2.0 * float(np.median(far)))
        return math.degrees(math.atan2(self.view @ self.s, self.view @ self.n)) % 360.0, float(middle), float(slope)

    # ---------- 合起来 ----------
    def covered(self):
        """看清楚了的有哪几段：[(从, 到)]，离轮毂中心多远 m"""
        middle, k = np.zeros(self.rows, int), int(-self.border / CELL)
        for look in self.looks:
            middle[look.first:look.first + len(look.seen)] += look.seen[:, k - 1:k + 1].all(1)
        out, start = [], None
        for i, ok in enumerate([*(middle > 0), False]):
            if ok and start is None:
                start = i
            elif not ok and start is not None:
                if i - start > 5:
                    out.append((round(start * CELL, 2), round(i * CELL, 2)))
                start = None
        return out

    def finish(self):
        """[{'kind', 'r', 'place', 'length', 'width', 'area', 'level', 'text', 'view', 'position', 'confidence'}]"""
        hit, count = np.zeros((self.rows, WIDE), np.float32), np.zeros((self.rows, WIDE), np.float32)
        ring, loose = np.ones((3, 3), np.uint8), np.ones((5, 3), np.uint8)
        for look in self.looks:
            rows = slice(look.first, look.first + len(look.seen))
            bad = look.chance[1:].sum(0).astype(np.float32) * look.seen
            hit[rows] += cv2.dilate(bad, loose) * look.shot     # 几张图之间差一点也算对得上：横着有两条边对着，沿着叶片只靠定位，差得多一些
            count[rows] += look.shot                            # 别的图上这里是叶片外面，也算一票反对
        mask = ((hit > self.rules['chance'] * count) & (count >= self.rules['looks'])).astype(np.uint8)
        total, labels = cv2.connectedComponents(cv2.dilate(mask, ring), connectivity=8)
        out = []
        for i in range(1, total):
            where = cv2.dilate((labels == i).astype(np.uint8), ring) > 0
            rows = np.flatnonzero(where.any(1))
            found = [self.measure(where, look) for look in self.looks if look.first <= rows[0] and look.first + len(look.seen) > rows[-1]]
            found = [k for k in found if k is not None]
            if not found:           # 太长，一张图装不下：用看得最多的那几张
                found = [k for k in (self.measure(where, look) for look in self.looks) if k is not None]
            if found:
                out.append(self.describe(found))
        return [k for k in out if not self.is_mark(k) and not self.too_small(k)]

    def too_small(self, found):
        """油污、裂纹太小的不报：和影子的边角、尖角分不清"""
        return found['area'] < self.rules['oil_least'] if found['kind'] == 'oil' else found['kind'] == 'crack' and 100.0 * found['length'] < self.rules['crack_least']

    def is_mark(self, found):
        """整个落在本来就有的编号、接闪器里。位置会差十来厘米，放宽一点"""
        half = [0.5 * found[k] for k in (('width', 'length') if found['across'] else ('length', 'width'))]
        x, chord = self.rotor.chordwise(self.blade, found['position']), self.site.section(found['r'])[0]
        return any(abs(found['r'] - r) + half[0] < 0.5 * long + 0.15 and abs(x - at) * chord + half[1] < 0.5 * wide + 0.15 for _, r, at, long, wide in self.site.marks)

    def measure(self, where, look):
        """在一张图上量：[哪一类的把握..., r, x, 长, 绕着叶片多宽, 面积, 是不是横的]"""
        chance = look.chance[1:].astype(np.float32)
        bad = chance.sum(0) * look.seen * where[look.first:look.first + len(look.seen)]
        rows, columns = np.nonzero(bad > 0.5)
        if len(rows) < self.rules['cells']:
            return None
        r, x = (rows + look.first + 0.5) * CELL, (columns + 0.5) * CELL + self.border
        side, arc, _ = self.visible(float(r.mean()))
        around = np.interp(x, side, arc)        # 横着的位置换成绕着叶片走了多远，斜着看的地方就不会量短了
        every = (np.arange(WIDE) + 0.5) * CELL + self.border
        wide = np.clip(np.abs(np.interp(every + 0.5 * CELL, side, arc) - np.interp(every - 0.5 * CELL, side, arc)), 0.5 * CELL, 1.6 * CELL)     # 翻过去的边上，一格对着一大片，算不准
        area = float((np.where(bad > 0.15, bad, 0.0) * wide).sum()) * CELL      # 边上的格子只盖住一部分，把握有多大就算多少
        points = np.stack([around, r], 1)
        across = False
        if len(points) > 2:
            middle = points - points.mean(0)
            _, _, axes = np.linalg.svd(middle, full_matrices=False)
            size = np.ptp(middle @ axes.T, axis=0) + CELL
            across = abs(axes[0][0]) > 0.7
        else:
            size = np.array([np.ptp(r) + CELL, CELL])
        kinds = [float((chance[k] * (bad > 0.5)).sum()) for k in range(len(chance))]
        return [*kinds, float(r.mean()), float(x.mean()), float(size[0]), float(size[1]), area * 1e4, float(across)]

    def visible(self, r, points=96):
        """r 处朝着相机的那一面：横着的位置（从小到大）、对应的弧长（从后缘经过背风面算起）、在空间里的位置"""
        ring = self.rotor.outline(self.blade, r, points)
        side, front = self.ring(r, points)
        arc = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(ring, axis=0), axis=1))])
        lo, hi = int(np.argmin(side)), int(np.argmax(side))     # 最左、最右两个点把一圈分成两半，取朝着相机的那一半
        one = np.arange(min(lo, hi), max(lo, hi) + 1)
        two = np.concatenate([np.arange(max(lo, hi), points), np.arange(0, min(lo, hi) + 1)])
        whole = arc[-1] + float(np.linalg.norm(ring[0] - ring[-1]))
        if front[one].mean() >= front[two].mean():
            k, s = one, arc[one]
        else:
            k, s = two, np.concatenate([arc[max(lo, hi):], whole + arc[:min(lo, hi) + 1]])
        order = np.argsort(side[k], kind='stable')
        return side[k][order], s[order], ring[k][order]

    def describe(self, found):
        table = np.array(found)
        n = len(CLASSES) - 1
        kind = CLASSES[1 + int(np.argmax(table[:, :n].sum(0)))]
        r, x, length, width, area, across = [float(v) for v in np.median(table[:, n:], 0)]
        across = across > 0.5
        spare = CELL if kind == 'crack' else 0.5 * CELL         # 两头的格子只盖住一部分
        length, width = max(CELL, length - spare), max(0.5 * CELL, width - 0.5 * CELL)
        side, arc, skin = self.visible(r)
        ring = self.rotor.outline(self.blade, r, 96)
        whole = float(np.linalg.norm(np.diff(np.vstack([ring, ring[:1]]), axis=0), axis=1).sum())
        half = float(np.linalg.norm(np.diff(ring[:49], axis=0), axis=1).sum())
        s = float(np.interp(x, side, arc)) % whole
        near = max(0.16, 0.07 * self.site.section(r)[0])
        place = 'leading' if abs(s - half) < near else 'trailing' if min(s, whole - s) < near else 'suction' if s < half else 'pressure'
        view = math.degrees(math.atan2(self.view @ self.s, self.view @ self.n)) % 360.0
        slant = abs(float(np.interp(x + 0.04, side, arc) - np.interp(x - 0.04, side, arc))) / 0.08       # 1 是正对着，越大越斜
        out = {'kind': kind, 'blade': self.blade, 'r': r, 'x': x, 'place': place, 'length': length, 'width': width, 'area': area, 'across': across,
               'view': view, 'slant': slant, 'position': [float(np.interp(x, side, skin[:, k])) for k in range(3)], 'count': len(found),
               'confidence': float(np.max(table[:, :n].sum(0)) / max(1e-6, table[:, :n].sum()))}
        return finish_words(out, self.rules)

    def picture(self, found):
        """留下来的图：拉平以后的那一截，圈出来"""
        looks = [k for k in self.looks if k.strip is not None and k.first * CELL < found['r'] < (k.first + len(k.seen)) * CELL]
        if not looks:
            return None
        look = min(looks, key=lambda k: abs(k.here - found['r']))
        y, x = (found['r'] / CELL - look.first) * STRIDE, (found['x'] - self.border) * SCALE
        long_side, short_side = 50.0 * found['length'] + 10, 50.0 * min(found['width'], 1.0) + 10
        wide, tall = (long_side, short_side) if found['across'] else (short_side, long_side)
        half = int(max(100, tall + 40))
        y0, y1 = max(0, int(y) - half), min(look.strip.shape[0], int(y) + half)
        out = cv2.resize(look.strip[y0:y1], None, fx=2.0, fy=2.0, interpolation=cv2.INTER_CUBIC)
        cv2.rectangle(out, (int(2 * (x - wide)), int(2 * (y - y0 - tall))), (int(2 * (x + wide)), int(2 * (y - y0 + tall))), (0, 0, 255), 2)
        return out


def finish_words(found, rules):
    """补上等级和一句话"""
    kind, length, area = found['kind'], found['length'], found['area']
    found['level'] = grade(kind, 100.0 * length, area, found['across'], found['place'], rules)
    if kind == 'crack':
        name = '开裂' if found['place'] in ('leading', 'trailing') else '横向裂纹' if found['across'] else '纵向裂纹'
        size = f'长约 {100.0 * length:.0f} cm'
    else:
        name, size = TITLES[kind], f'约 {100.0 * length:.0f} x {100.0 * found["width"]:.0f} cm，{area:.0f} cm2'
    found['text'] = f'{PLACES[found["place"]]}{name}，离轮毂中心 {found["r"]:.1f} m，{size}'
    return found


NUMBERS = ('r', 'x', 'length', 'width', 'area', 'across', 'view', 'slant', 'count')


def pack(found):
    """一处缺陷 -> 一串数，放在 InspectionResult 的 detail 里发出去"""
    return (list(PLACES).index(found['place']), *[float(found[k]) for k in NUMBERS])


def unpack(result, rules):
    """InspectionResult -> 一处缺陷"""
    numbers = dict(zip(NUMBERS, result.detail[1:]))
    p = result.position
    found = {'kind': result.kind, 'blade': result.area, 'place': list(PLACES)[int(result.detail[0])], 'position': [p.x, p.y, p.z], 'confidence': result.confidence, **numbers}
    found['across'] = bool(numbers['across'])
    return finish_words(found, rules)


def draw_rotor(site, frame, rotor):
    """把认出来的叶片画在图上"""
    picture = frame.color.copy()
    for name in site.blades:
        uv, depth = frame.camera.project([rotor.at(name, r) for r in np.linspace(site.root, site.radius, 40)])
        points = [tuple(int(v) for v in p) for p, d in zip(uv, depth) if d > 1.0]
        cv2.polylines(picture, [np.array(points, np.int32)], False, (0, 0, 255), 2, cv2.LINE_AA)
        inside = [p for p in points if 20 < p[0] < picture.shape[1] - 20 and 20 < p[1] < picture.shape[0] - 20]
        if inside:
            cv2.putText(picture, name, (inside[-1][0] - 8, inside[-1][1] + 8), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 200, 255), 2, cv2.LINE_AA)
    return picture


def grade(kind, length, area, across, place, rules):
    """按尺寸分级，长度 cm，面积 cm2"""
    if kind == 'oil':
        return NOTICE
    if kind == 'crack':
        value, limits = length, rules['crack_edge' if place in ('leading', 'trailing') else 'crack_across' if across else 'crack_along']
    else:
        value, limits = area, rules[kind]
    return CRITICAL if value > limits['critical'] else SERIOUS if value > limits['serious'] else NOTICE


def vote(far, near=None):
    """这一处是哪一种：每张图都投票，看得越清楚越算数，抵近的一张顶两张"""
    votes = dict.fromkeys(CLASSES[1:], 0.0)
    for f, weight in [(f, 1.0) for f in far] + ([(near, 2.0)] if near else []):
        votes[f['kind']] += weight * f['confidence'] * f['count']
    return max(votes, key=votes.get)


def combine(same, rules):
    """
        同一处缺陷从几个方向都看到了，合成一条，留看得最正的那次
        ---前缘、后缘的缺陷绕过了边，两边各看到一半，宽度和面积加起来
    """
    best = dict(min(same, key=lambda f: (f['slant'] > 1.6, -f['area'])))
    others = [f for f in same if f['kind'] != 'crack' and (f['view'] < 180.0) != (best['view'] < 180.0)]
    if best['kind'] != 'crack' and best['place'] in ('leading', 'trailing') and others:
        other = max(others, key=lambda f: f['area'])
        best.update(area=best['area'] + other['area'], width=best['width'] + other['width'], length=max(best['length'], other['length']))
    return finish_words(best, rules)
