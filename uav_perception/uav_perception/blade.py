import math

import cv2
import numpy as np

from uav_perception.thermal import CRITICAL, NORMAL, NOTICE, SERIOUS

"""
    看风机：先在正面看一眼，算出机头朝哪边、叶片停在哪个角度；再沿着叶片飞，一边飞一边找缺陷
    ---叶片在图上的位置算得出来，把它拉平成一条：竖着是离轮毂多远，横着是偏离叶片中心线多少，1 cm 一个像素
    ---小网络判断每 4 cm 见方的一格是什么；同一个地方拍到好几次，概率取平均，最后才圈出缺陷、量尺寸
"""

SCALE = 100                         # 拉平以后每米多少像素
STRIDE = 4                          # 网络几个像素给一个判断
CELL = STRIDE / SCALE               # 一格多大 m
WIDE = 96                           # 横着多少格
CLASSES = ['outside', 'clean', 'erosion', 'crack', 'burn', 'oil']       # 不是叶片、好的、腐蚀和涂层脱落、裂纹、雷击、油污
TITLES = {'erosion': '腐蚀、涂层脱落', 'crack': '裂纹', 'burn': '雷击损伤', 'oil': '油污'}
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
        self.b, self.s = rotor.axes(blade)
        self.rows = int(math.ceil(site.radius / CELL)) + 4
        self.t = None               # 横着的方向，第一张图定下来以后不变
        self.view = None            # 从叶片看相机的方向
        self.shift = None           # 上一张图里叶片中心线实际比算出来的偏了多少 m，和沿叶片的斜率
        self.looks = []             # [(正对着哪里, 从第几格, 每一格是什么, 看清楚了没有, 拉平的图)]

    def add(self, frame):
        """返回这张图上看清楚了几米，0 是没有用上"""
        camera = frame.camera
        here = float((camera.t - self.rotor.hub) @ self.b)
        v = camera.t - self.rotor.hub - here * self.b
        distance = float(np.linalg.norm(v))
        if distance < 2.0:
            return 0.0
        v /= distance
        if self.t is None:
            self.t, self.view = np.cross(self.b, -v), v
        elif v @ self.view < math.cos(math.radians(25.0)):
            return 0.0              # 换了一个方向，不是这一趟的
        reach = distance * 0.65 * max(camera.width / camera.fx, camera.height / camera.fy)
        r = np.arange(max(self.site.root + 0.4, here - reach), min(self.site.radius, here + reach), CELL)
        if len(r) < 8:
            return 0.0
        uv, depth = camera.project(self.rotor.hub + r[:, None] * self.b)
        ok = (depth > 1.0) & (uv[:, 0] > 4) & (uv[:, 0] < camera.width - 5) & (uv[:, 1] > 4) & (uv[:, 1] < camera.height - 5)
        if ok.sum() * CELL < 1.0:
            return 0.0
        first, last = int(r[ok][0] / CELL), int(r[ok][-1] / CELL)
        strip = self.flatten(frame, first, last, 0.0, 0.0)
        if strip is None:
            return 0.0
        shift, slope, sure = self.align(strip, first, last)
        if sure < self.rules['align_sure']:     # 边看不清（和后面的塔筒一个颜色），用上一张的
            if self.shift is None:
                return 0.0
            shift, slope = self.shift
        self.shift = (shift, slope)
        strip = self.flatten(frame, first, last, shift, slope)
        seen = self.flatten(frame, first, last, shift, slope, ones=True)
        seen = cv2.resize(seen, (WIDE, last - first), interpolation=cv2.INTER_AREA) > 250
        chance = self.net(strip)
        doubt = (chance[2:].sum(0) * seen).max() > 0.5
        self.looks.append((here, first, chance.astype(np.float16), seen, strip if doubt else None))
        return (last - first) * CELL

    def flatten(self, frame, first, last, shift, slope, ones=False):
        """拉平：第 first 格到第 last 格（离轮毂中心多远），横着以叶片中心线为中间"""
        r0, r1, half = first * CELL, last * CELL, 0.5 * WIDE * CELL
        corners = []
        for r, x in ((r0, -half), (r0, half), (r1, half), (r1, -half)):
            corners.append(self.rotor.hub + r * self.b + (x + shift + slope * (r - 0.5 * self.site.radius)) * self.t)
        uv, depth = frame.camera.project(corners)
        if (depth < 1.0).any():
            return None
        width, height = WIDE * STRIDE, (last - first) * STRIDE
        flat = np.array([[0, 0], [width, 0], [width, height], [0, height]], np.float32) - 0.5
        m = cv2.getPerspectiveTransform(flat, uv.astype(np.float32) - 0.5)
        image = np.full(frame.color.shape[:2], 255, np.uint8) if ones else frame.color
        return cv2.warpPerspective(image, m, (width, height), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_CONSTANT if ones else cv2.BORDER_REPLICATE)

    def edges(self, r):
        """r 处叶片的两条边偏离中心线多少 m"""
        side = (self.rotor.outline(self.blade, r, 32) - self.rotor.hub - r * self.b) @ self.t
        return float(side.min()), float(side.max())

    def align(self, strip, first, last):
        """两条边应该在哪里是知道的，挪一挪、转一点，和图上最明显的边对上。返回 (偏多少, 斜率, 有多大把握)"""
        gray = cv2.blur(strip.astype(np.float32), (5, 9))
        gradient = np.minimum(np.abs(gray[:, 6:] - gray[:, :-6]).max(2), 25.0)          # 往右 3 个像素是那条边
        rows = np.arange(first + 2, last - 2, 3)
        r = (rows + 0.5) * CELL
        both = np.array([self.edges(v) for v in r])
        y = ((rows - first + 0.5) * STRIDE).astype(int)[:, None]
        shifts = np.arange(-0.80, 0.801, 0.02)
        best = None
        for slope in np.linspace(-0.03, 0.03, 7):
            lean = slope * (r - 0.5 * self.site.radius)
            total = np.zeros(len(shifts))
            for side in (0, 1):
                x = ((both[:, side] + lean)[:, None] + shifts) * SCALE + 0.5 * WIDE * STRIDE - 3.0
                total += gradient[y, np.clip(np.round(x).astype(int), 0, gradient.shape[1] - 1)].mean(0)
            k = int(np.argmax(total))
            if best is None or total[k] > best[2]:
                best = (float(shifts[k]), float(slope), float(total[k]), float(np.median(total)))
        return best[0], best[1], (best[2] - best[3]) / 25.0

    # ---------- 合起来 ----------
    def covered(self):
        """看清楚了的有哪几段：[(从, 到)]，离轮毂中心多远 m"""
        middle = np.zeros(self.rows, int)
        for _, first, _, seen, _ in self.looks:
            middle[first:first + len(seen)] += seen[:, WIDE // 2 - 3:WIDE // 2 + 3].all(1)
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
        ring = np.ones((3, 3), np.uint8)
        for _, first, chance, seen, _ in self.looks:
            bad = chance[2:].sum(0).astype(np.float32) * seen
            hit[first:first + len(seen)] += cv2.dilate(bad, ring) * seen        # 前后两张差一格也算对得上
            count[first:first + len(seen)] += seen
        mask = ((hit > self.rules['chance'] * count) & (count >= self.rules['looks'])).astype(np.uint8)
        total, labels = cv2.connectedComponents(cv2.dilate(mask, ring), connectivity=8)
        out = []
        for i in range(1, total):
            where = cv2.dilate((labels == i).astype(np.uint8), ring) > 0
            rows = np.flatnonzero(where.any(1))
            found = [self.measure(where, look) for look in self.looks if look[1] <= rows[0] and look[1] + len(look[3]) > rows[-1]]
            found = [k for k in found if k is not None]
            if not found:           # 太长，一张图装不下：用看得最多的那几张
                found = [k for k in (self.measure(where, look) for look in self.looks) if k is not None]
            if found:
                out.append(self.describe(found))
        return [k for k in out if k is not None]

    def measure(self, where, look):
        """在一张图上量：[哪一类的把握..., r, x, 长, 绕着叶片多宽, 面积, 是不是横的]"""
        _, first, chance, seen, _ = look
        chance = chance[2:].astype(np.float32)
        bad = chance.sum(0) * seen * where[first:first + len(seen)]
        rows, columns = np.nonzero(bad > 0.5)
        if len(rows) < self.rules['cells']:
            return None
        r, x = (rows + first + 0.5) * CELL, (columns + 0.5 - 0.5 * WIDE) * CELL
        side, arc = self.visible(float(r.mean()))
        around = np.interp(x, side, arc)        # 横着的位置换成绕着叶片走了多远，斜着看的地方就不会量短了
        wide = np.clip(np.abs(np.interp(x + 0.5 * CELL, side, arc) - np.interp(x - 0.5 * CELL, side, arc)), 0.5 * CELL, 3.0 * CELL)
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
        return [*kinds, float(r.mean()), float(x.mean()), float(size[0]), float(size[1]), float((wide * CELL).sum()) * 1e4, float(across)]

    def visible(self, r, points=96):
        """r 处朝着相机的那一面：横着的位置（从小到大）和对应的弧长（从后缘经过背风面算起）"""
        ring = self.rotor.outline(self.blade, r, points)
        side = (ring - self.rotor.hub - r * self.b) @ self.t
        arc = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(ring, axis=0), axis=1))])
        lo, hi = int(np.argmin(side)), int(np.argmax(side))     # 最左、最右两个点把一圈分成两半，取朝着相机的那一半
        one = np.arange(min(lo, hi), max(lo, hi) + 1)
        two = np.concatenate([np.arange(max(lo, hi), points), np.arange(0, min(lo, hi) + 1)])
        whole = arc[-1] + float(np.linalg.norm(ring[0] - ring[-1]))
        front = (ring - self.rotor.hub - r * self.b) @ self.view
        if front[one].mean() >= front[two].mean():
            k, s = one, arc[one]
        else:
            k, s = two, np.concatenate([arc[max(lo, hi):], whole + arc[:min(lo, hi) + 1]])
        order = np.argsort(side[k], kind='stable')
        return side[k][order], s[order]

    def describe(self, found):
        table = np.array(found)
        n = len(CLASSES) - 2
        kind = CLASSES[2 + int(np.argmax(table[:, :n].sum(0)))]
        r, x, length, width, area, across = [float(v) for v in np.median(table[:, n:], 0)]
        across = across > 0.5
        side, arc = self.visible(r)
        ring = self.rotor.outline(self.blade, r, 96)
        whole = float(np.linalg.norm(np.diff(np.vstack([ring, ring[:1]]), axis=0), axis=1).sum())
        half = float(np.linalg.norm(np.diff(ring[:49], axis=0), axis=1).sum())
        s = float(np.interp(x, side, arc)) % whole
        near = max(0.16, 0.07 * self.site.section(r)[0])
        place = 'leading' if abs(s - half) < near else 'trailing' if min(s, whole - s) < near else 'suction' if s < half else 'pressure'
        k = int(np.argmin(np.abs((ring - self.rotor.hub - r * self.b) @ self.t - x) - 0.02 * ((ring - self.rotor.hub - r * self.b) @ self.view)))
        view = math.degrees(math.atan2(self.view @ self.s, self.view @ self.rotor.n)) % 360.0
        slant = abs(float(np.interp(x + 0.04, side, arc) - np.interp(x - 0.04, side, arc))) / 0.08       # 1 是正对着，越大越斜
        out = {'kind': kind, 'blade': self.blade, 'r': r, 'x': x, 'place': place, 'length': length, 'width': width, 'area': area, 'across': across,
               'view': view, 'slant': slant, 'position': [float(v) for v in ring[k]], 'count': len(found),
               'confidence': float(np.max(table[:, :n].sum(0)) / max(1e-6, table[:, :n].sum()))}
        return finish_words(out, self.rules)

    def picture(self, found):
        """留下来的图：拉平以后的那一截，圈出来"""
        looks = [k for k in self.looks if k[4] is not None and k[1] * CELL < found['r'] < (k[1] + len(k[3])) * CELL]
        if not looks:
            return None
        _, first, _, _, strip = min(looks, key=lambda k: abs(k[0] - found['r']))
        y, x = (found['r'] / CELL - first) * STRIDE, (found['x'] / CELL + 0.5 * WIDE) * STRIDE
        long_side, short_side = 50.0 * found['length'] + 10, 50.0 * min(found['width'], 1.0) + 10
        wide, tall = (long_side, short_side) if found['across'] else (short_side, long_side)
        half = int(max(100, tall + 40))
        y0, y1 = max(0, int(y) - half), min(strip.shape[0], int(y) + half)
        out = cv2.resize(strip[y0:y1], None, fx=2.0, fy=2.0, interpolation=cv2.INTER_CUBIC)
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
