import math

import cv2
import numpy as np

from uav_perception.thermal import CRITICAL, NORMAL, NOTICE, SERIOUS, UNKNOWN

"""
    台风以后看馈线：杆子歪没歪、倒没倒、断没断，导线还在不在，上面有没有树、有没有挂东西
    ---沿着线飞，一张图里总有一基杆、两三小段导线。它们原来在哪里是知道的，按无人机的位姿把那一块拉正、缩放成固定大小，交给两个小网络
       杆子：过杆根竖着的一块板，正对着相机，好的杆子永远是从下往上的一条竖线
       导线：导线那么高的一块水平的板，从上往下看，好的导线永远是顺着的三条线
    ---同一基杆会拍到好几张：是什么情况，几张一起投票；歪多少，用杆根、杆梢在每张图上的位置算出它们在空间里的位置
       只用这一架先后拍的图。飞机往前走了十来米，前后几张就是从不同的地方看的
"""

# 杆子的小图：宽、高都是 SIDE 像素，每米 SCALE 像素；杆根在左右正中，离下边 LOW 米
SIDE, SCALE, LOW = 264, 12.0, 8.0
POINTS = ['root', 'top', 'crack']                   # 要找的点：杆根、杆梢、断口
STATES = ['standing', 'broken', 'fallen', 'none']   # 立着（可能歪）、断了、倒了、没有看到杆子
GRID = 4                                            # 找点的图，一格几个像素
# 导线的小图：WIRE_SIDE 像素见方，每边 WIRE_LONG 米，顺着线的方向朝上
WIRE_SIDE, WIRE_LONG = 200, 6.0
WIRES = 3
TITLES = {'lean': '歪了', 'fallen': '倒了', 'broken': '断了', 'missing': '没有看到杆子', 'wires': '断线', 'tree': '有树倒在线上', 'sheet': '挂了东西'}
OUTAGE = ('fallen', 'broken', 'missing', 'wires', 'tree', 'sheet')      # 这些都要停电处理


def spin(angle, toward):
    """从竖直往 toward 倒 angle"""
    c, s, x, y = math.cos(angle), math.sin(angle), math.cos(toward), math.sin(toward)
    return np.array([[c * x * x + y * y, (c - 1.0) * x * y, s * x], [(c - 1.0) * x * y, c * y * y + x * x, s * y], [-s * x, -s * y, c]])


# ---------- 拉正 ----------
def flatten(image, camera, corners, width, height, finer=2):
    """把空间里一块平板拉成 width x height 的图。corners 依次是左上、右上、右下、左下。先放大一点再缩小，细线才不会断断续续"""
    uv, depth = camera.project(corners)
    if (depth < 1.0).any():
        return None
    w, h = width * finer, height * finer
    m = cv2.getPerspectiveTransform(np.array([[0, 0], [w, 0], [w, h], [0, h]], np.float32) - 0.5, uv.astype(np.float32) - 0.5)
    out = cv2.warpPerspective(image, m, (w, h), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_CONSTANT)
    return cv2.resize(out, (width, height), interpolation=cv2.INTER_AREA) if finer > 1 else out


def pole_axes(camera, root):
    """过杆根竖着的那块板：往右、往上两个方向。站在相机这边看"""
    to = np.array(camera.t[:2]) - np.asarray(root, float)[:2]
    to /= max(1e-6, float(np.linalg.norm(to)))
    return np.array([-to[1], to[0], 0.0]), np.array([0.0, 0.0, 1.0])


def pole_patch(image, camera, root):
    right, up = pole_axes(camera, root)
    half, tall = 0.5 * SIDE / SCALE, SIDE / SCALE
    return flatten(image, camera, [np.asarray(root) + s * right + h * up for s, h in ((-half, tall - LOW), (half, tall - LOW), (half, -LOW), (-half, -LOW))], SIDE, SIDE)


def on_patch(points):
    """小图上的像素 -> 板上的位置：离杆根往右、往上多少 m"""
    p = np.atleast_2d(np.asarray(points, float))
    return np.stack([(p[:, 0] + 0.5 - 0.5 * SIDE) / SCALE, SIDE / SCALE - LOW - (p[:, 1] + 0.5) / SCALE], 1)


def to_patch(camera, root, points):
    """空间里的点 -> 小图上的像素（顺着视线落到板上）；在相机后面的是 NaN"""
    right, up = pole_axes(camera, root)
    normal = np.cross(right, up)
    d = np.atleast_2d(np.asarray(points, float)) - camera.t
    along = d @ normal
    k = np.where(np.abs(along) > 1e-6, float((np.asarray(root, float) - camera.t) @ normal) / np.where(np.abs(along) > 1e-6, along, 1.0), np.nan)
    hit = camera.t + d * np.where(k > 0.0, k, np.nan)[:, None] - np.asarray(root, float)
    return np.stack([(hit @ right) * SCALE + 0.5 * SIDE - 0.5, (SIDE / SCALE - LOW - hit @ up) * SCALE - 0.5], 1)


def wire_patch(image, camera, center, heading):
    """导线那么高的一块水平的板。heading 是线路的走向，图上总是远处在上面"""
    c = np.asarray(center, float)
    along = np.array([math.cos(heading), math.sin(heading), 0.0])
    if along @ (c - camera.t) < 0.0:
        along = -along
    right, half = np.array([along[1], -along[0], 0.0]), 0.5 * WIRE_LONG
    return flatten(image, camera, [c + a * half * right + b * half * along for a, b in ((-1, 1), (1, 1), (1, -1), (-1, -1))], WIRE_SIDE, WIRE_SIDE)


def shares(camera, points):
    """几个点有多少在画面里"""
    uv, depth = camera.project(points)
    return ((depth > 1.0) & (uv[:, 0] > 2) & (uv[:, 1] > 2) & (uv[:, 0] < camera.width - 3) & (uv[:, 1] < camera.height - 3)).mean()


# ---------- 两个小网络 ----------
def sigmoid(x):
    return 1.0 / (1.0 + np.exp(-np.clip(x, -30.0, 30.0)))


def softmax(x):
    e = np.exp(x - x.max(-1, keepdims=True))
    return e / e.sum(-1, keepdims=True)


class PoleNet:
    def __init__(self, path):
        self.net = cv2.dnn.readNetFromONNX(path)

    @staticmethod
    def blob(patches):
        return cv2.dnn.blobFromImages(patches, 1.0 / 63.75, mean=(127.5, 127.5, 127.5))

    def __call__(self, patches):
        """[(每一种情况的把握, [(像素 x, y, 把握)])]，点的顺序和 POINTS 一样"""
        self.net.setInput(self.blob(patches))
        state, heat = sorted(self.net.forward(self.net.getUnconnectedOutLayersNames()), key=lambda k: k.ndim)
        return [(softmax(s), [peak(sigmoid(k)) for k in h]) for s, h in zip(state, heat)]


def peak(chance, reach=2):
    """最亮的地方，再按周围几格的亮度算到一格以下"""
    v, u = np.unravel_index(int(np.argmax(chance)), chance.shape)
    y0, x0 = max(0, v - reach), max(0, u - reach)
    part = chance[y0:v + reach + 1, x0:u + reach + 1] ** 2
    y, x = np.mgrid[0:part.shape[0], 0:part.shape[1]]
    total = max(1e-9, float(part.sum()))
    return (float((x * part).sum()) / total + x0 + 0.5) * GRID - 0.5, (float((y * part).sum()) / total + y0 + 0.5) * GRID - 0.5, float(chance[v, u])


class WireNet:
    def __init__(self, path):
        self.net = cv2.dnn.readNetFromONNX(path)

    blob = staticmethod(PoleNet.blob)

    def __call__(self, patches):
        """每张小图：[剩 0、1、2、3 根的把握, 有树的把握, 挂了东西的把握]"""
        self.net.setInput(self.blob(patches))
        out = self.net.forward()
        return np.hstack([softmax(out[:, :WIRES + 1]), sigmoid(out[:, WIRES + 1:])])


# ---------- 一根一根地数 ----------
def squash(patch, slopes, rows=100):
    """
        顺着线的方向把小图压成一行：线是一根尖刺，草地、马路的花纹都平均掉了
        ---slopes 是线从底下到顶上往右偏几个像素，一个方向压一行。返回 (几个方向, WIRE_SIDE)，比两边暗的是正的
    """
    gray = cv2.resize(cv2.cvtColor(patch, cv2.COLOR_BGR2GRAY), (WIRE_SIDE, rows), interpolation=cv2.INTER_AREA).astype(np.float32)
    thin = np.zeros_like(gray)
    thin[:, 5:-5] = 0.5 * (gray[:, 1:-9] + gray[:, 9:-1]) - gray[:, 5:-5]
    thin = np.clip(cv2.blur(thin, (3, 1)), -40.0, 40.0)
    out = np.empty((len(slopes), WIRE_SIDE), np.float32)
    for k, s in enumerate(slopes):
        straight = cv2.warpAffine(thin, np.float32([[1.0, -s / rows, s * 0.5 * (rows - 1) / rows], [0.0, 1.0, 0.0]]), (WIRE_SIDE, rows), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)
        out[k] = cv2.reduce(straight, 0, cv2.REDUCE_AVG)[0]
    return out


def count_wires(patch, paths, reach=40, turn=21, step=3):
    """
        还剩几根线。三根该在小图上哪里是知道的（paths：每根在顶上、底下的左右位置，像素）；飞机的位姿差一点，三根就一起往旁边挪、一起转一点
        ---一处一处地试，试到对得最齐，再看哪几根真的有。比两边暗的线、亮的线都算
        ---返回 0 到 3；-1 是说不准：图上还有明显的线没有对上，多半是挪得太多了
    """
    top, low = np.asarray(paths, float).T
    lean, middle = top - low, 0.5 * (top + low)
    slopes = np.arange(math.floor((lean.min() - turn) / step), math.ceil((lean.max() + turn) / step) + 1) * step
    rows = squash(patch, slopes)
    noise = 1.4826 * float(np.median(np.abs(rows))) + 1e-3
    away, best = np.arange(-reach, reach + 1), None
    places = np.round(middle[:, None] + away).astype(int)
    inside = (places >= 6) & (places < WIRE_SIDE - 6)
    places = np.clip(places, 0, WIRE_SIDE - 1)
    for sign in (1.0, -1.0):
        clear = cv2.dilate(sign * rows, np.ones((1, 3), np.uint8)) / noise          # 差一个像素不要紧
        for t in range(-turn, turn + 1, step):
            k = np.clip(np.round((lean + t - slopes[0]) / step).astype(int), 0, len(slopes) - 1)
            found = np.where(inside, clear[k[:, None], places], -9.0)
            total = np.clip(found, -2.0, 12.0).sum(0) - 0.3 * ((away / 9.0) ** 2 + (t / 7.0) ** 2)
            i = int(np.argmax(total))
            if best is None or total[i] > best[0]:
                best = (total[i], found[:, i], clear[max(0, min(k[0], k[2]) - 1):max(k[0], k[2]) + 2].max(0)[6:-6])
    _, found, row = best
    least = max(5.0, 0.4 * float(found.max()))
    count, row = int((found >= least).sum()), row.copy()
    lines = 0
    while row.max() >= least:               # 图上一共有几根明显的线
        i = int(np.argmax(row))
        row[max(0, i - 8):i + 9] = 0.0
        lines += 1
    return -1 if lines > count else count


def blend(chance, count):
    """小网络说剩几根的把握，和一根一根数出来的合起来。对上了两根以上，位置就定了，听数出来的；只有一根、一根都没有，也可能是没有对上，各听一半"""
    if count < 0:
        return chance
    sure = np.full(WIRES + 1, 0.01)
    sure[count] = 1.0 - 0.01 * WIRES
    k = 1.0 if count > 1 else 0.5
    return np.concatenate([(1.0 - k) * chance[:WIRES + 1] + k * sure, chance[WIRES + 1:]])


# ---------- 算位置 ----------
def meet(eyes, rays, weights, plane=None, center=None, length=None, start=None):
    """
        几条视线交在哪里：离每条视线都最近的那一点
        ---plane：已知有多高；center、length：已知离 center 多远（杆子不会变长）。只从一个地方看时，靠它定下来
    """
    eyes, rays = np.asarray(eyes, float), np.asarray(rays, float)
    rays = rays / np.linalg.norm(rays, axis=1, keepdims=True)
    across = np.eye(3)[None] - rays[:, :, None] * rays[:, None, :]
    p = np.array(start if start is not None else (center if center is not None else eyes.mean(0) + rays.mean(0)), float)
    w = np.asarray(weights, float)
    for _ in range(12):
        off = np.linalg.norm(np.einsum('nij,nj->ni', across, p - eyes), axis=1)
        k = w / (1.0 + (off / 0.35) ** 2)                   # 离得远的那几条多半认错了，少听它的
        a = np.einsum('n,nij->ij', k, across) + 1e-6 * np.eye(3)
        b = np.einsum('n,nij,nj->i', k, across, eyes) + 1e-6 * p
        if plane is not None:
            a[2, 2] += 1e3
            b[2] += 1e3 * plane
        if length is not None:
            d = p - center
            n = d / max(1e-6, float(np.linalg.norm(d)))
            a += 4.0 * np.outer(n, n)
            b += 4.0 * n * float(n @ center + length)
        q = np.linalg.solve(a, b)
        if np.linalg.norm(q - p) < 1e-4:
            return q
        p = q
    return p


class PoleLooks:
    """一基杆子的几次观察"""

    def __init__(self, root, height):
        self.root, self.height = np.asarray(root, float), height
        self.eyes, self.chances, self.rays, self.sure = [], [], [], []
        self.picture = None             # (多合适, 小图)

    def add(self, camera, chance, points, patch):
        right, up = pole_axes(camera, self.root)
        place = on_patch([p[:2] for p in points])
        self.eyes.append(np.array(camera.t))
        self.chances.append(np.asarray(chance, float))
        self.rays.append([self.root + s * right + h * up - camera.t for s, h in place])
        self.sure.append([p[2] for p in points])
        fit = -abs(float(np.linalg.norm(camera.t[:2] - self.root[:2])) - 14.0)
        if self.picture is None or fit > self.picture[0]:
            self.picture = (fit, patch, [p for p in points])

    def solve(self, rules):
        """{'kind', 'level', 'text', 'lean', 'toward', 'top', 'root', 'chance', 'looks'}；kind 空着就是好的"""
        chance = np.mean(self.chances, 0)
        state = STATES[int(np.argmax(chance))]
        out = {'looks': len(self.eyes), 'chance': float(chance.max()), 'lean': 0.0, 'toward': 0.0, 'kind': '', 'level': NORMAL, 'crack': float('nan'), 'top': (0.0, 0.0, self.height)}
        if state == 'none':
            return dict(out, kind='missing', level=SERIOUS, text='原来的位置没有看到杆子')
        if chance.max() < rules['chance']:
            return dict(out, kind='', level=UNKNOWN, text='没有看清')
        sure = np.array(self.sure)
        rays = np.array(self.rays)

        def place(k, **known):
            ok = sure[:, k] > 0.25
            if not ok.any():
                return None
            return meet(np.array(self.eyes)[ok], rays[ok, k], sure[ok, k], **known)
        root = place(0, plane=0.0)
        root = self.root if root is None or np.linalg.norm(root - self.root) > 3.0 else root
        upright = root + [0.0, 0.0, self.height]
        if state == 'standing':
            top = place(1, center=root, length=self.height, start=upright)
        else:                                   # 倒在地上、断了耷拉下来的，杆梢离地不会高
            top = place(1, plane=0.5)
        if top is None:
            return dict(out, level=UNKNOWN if state == 'standing' else CRITICAL, kind='' if state == 'standing' else state,
                        text='没有看清杆梢' if state == 'standing' else TITLES[state])
        d = top - root
        lean, toward = math.degrees(math.atan2(math.hypot(d[0], d[1]), max(0.0, d[2]))), math.degrees(math.atan2(d[1], d[0])) % 360.0
        out.update(lean=lean, toward=toward, top=tuple(float(v) for v in d))
        if state == 'standing':
            level = grade_lean(lean, rules)
            return dict(out, kind='lean' if level != NORMAL else '', level=level, text=f'往{compass(toward)}歪了 {lean:.0f} 度' if level != NORMAL else f'立着，歪 {lean:.0f} 度以内' if lean >= 1.0 else '立着')
        if state == 'broken':
            crack = self.crack(root, sure, rays)
            out['crack'] = crack
            return dict(out, kind='broken', level=CRITICAL, text=(f'断在离地约 {crack:.0f} m 的地方，' if crack == crack else '断了，') + f'上半截倒向{compass(toward)}')
        return dict(out, kind='fallen', level=CRITICAL, text=f'整根倒了，倒向{compass(toward)}')

    def crack(self, root, sure, rays):
        """断口离地多高：断口差不多还在杆根的正上方，视线到这条竖线最近的地方就是"""
        out = []
        for eye, ray, s in zip(self.eyes, rays[:, 2], sure[:, 2]):
            if s < 0.25:
                continue
            flat = float(ray[:2] @ ray[:2])
            k = float((root[:2] - eye[:2]) @ ray[:2]) / max(1e-6, flat)
            out.append(float(eye[2] + k * ray[2]))
        return float(np.median(out)) if out else float('nan')


def grade_lean(lean, rules):
    for name, level in (('critical', CRITICAL), ('serious', SERIOUS), ('notice', NOTICE)):
        if lean >= rules['lean'][name]:
            return level
    return NORMAL


def compass(degrees):
    """0 朝东、90 朝北 -> 中文的方位"""
    return ['东', '东北', '北', '西北', '西', '西南', '南', '东南'][int(round(degrees / 45.0)) % 8]


# ---------- 沿着线看 ----------
class FeederScan:
    """沿着线飞一段：add() 一张一张地加，finish() 下结论。items 是只看哪几基杆、哪几档，空着就是拍到什么看什么"""

    def __init__(self, site, poles, wires, rules, items=()):
        self.site, self.pole_net, self.wire_net, self.rules = site, poles, wires, rules
        self.poles = [n for n in site.poles if not items or n in items]
        self.spans = [s for s in site.spans.values() if not items or s.id in items or (s.a in items and s.b in items)]
        self.ends = {s.id: site.wires(s.id) for s in self.spans}            # 三根线两头挂在哪里
        self.places = {s.id: site.places(s.id) for s in self.spans}
        self.heading = {s.id: site.heading(s.id) for s in self.spans}
        self.near, self.far = 7.0, 23.0         # 杆子离多远（水平）才看得到整根
        self.looks = {}                         # 杆号 -> PoleLooks
        self.wires = {}                         # 档 -> {第几小段: [每次的把握]}
        self.pictures = {}                      # (档, 第几小段) -> (多合适, 小图)

    def add(self, frame):
        """返回这张图上看了几处"""
        camera, count = frame.camera, 0
        patches, who = [], []
        for name in self.poles:
            root = np.array(self.site.base(name))
            away = float(np.linalg.norm(camera.t[:2] - root[:2]))
            if not self.near < away < self.far or shares(camera, [root, root + [0.0, 0.0, self.site.height]]) < 1.0:
                continue
            patch = pole_patch(frame.color, camera, root)
            if patch is not None:
                patches.append(patch)
                who.append(name)
        if patches:
            for name, patch, (chance, points) in zip(who, patches, self.pole_net(patches)):
                self.looks.setdefault(name, PoleLooks(self.site.base(name), self.site.height)).add(camera, chance, points, patch)
            count += len(patches)
        patches, who = [], []
        for s in self.spans:
            for i, (center, _) in enumerate(self.places[s.id]):
                d = np.array(center) - camera.t
                flat = float(np.linalg.norm(d[:2]))
                if not 4.0 < flat < 19.0:
                    continue
                a = self.heading[s.id]
                corners = [[center[0] + x * math.cos(a) - y * math.sin(a), center[1] + x * math.sin(a) + y * math.cos(a), center[2]]
                           for x in (-0.5 * WIRE_LONG, 0.5 * WIRE_LONG) for y in (-1.8, 1.8)]
                if shares(camera, corners) < 1.0:
                    continue
                patch = wire_patch(frame.color, camera, center, a)
                if patch is not None:
                    patches.append(patch)
                    who.append((s.id, i, flat))
        if patches:
            for (span, i, flat), patch, chance in zip(who, patches, self.wire_net(patches)):
                self.wires.setdefault(span, {}).setdefault(i, []).append(blend(chance, count_wires(patch, self.paths(camera, span, i))))
                if (span, i) not in self.pictures or -flat > self.pictures[span, i][0]:
                    self.pictures[span, i] = (-flat, patch)
            count += len(patches)
        return count

    def paths(self, camera, span, i):
        """三根线在第 i 小段的小图上该在哪里：[(顶上的左右位置, 底下的左右位置)]，像素"""
        center, at = self.places[span][i]
        c, yaw, way = np.array(center), self.heading[span], 1.0
        along = np.array([math.cos(yaw), math.sin(yaw), 0.0])
        if along @ (c - camera.t) < 0.0:            # 和 wire_patch 一样，远处在上面
            along, way = -along, -1.0
        right, out = np.array([along[1], -along[0], 0.0]), []
        for a, b in self.ends[span]:
            a, b, row = np.array(a), np.array(b), []
            for ahead in (0.5 * WIRE_LONG, -0.5 * WIRE_LONG):
                t = (at + way * ahead) / self.site.spans[span].length
                p = a + (b - a) * t - [0.0, 0.0, 4.0 * self.site.sag * t * (1.0 - t)]
                ray = p - camera.t
                p = camera.t + ray * (c[2] - camera.t[2]) / ray[2]          # 顺着视线落到小图那块板上
                row.append(0.5 * WIRE_SIDE + float(right @ (p - c)) * WIRE_SIDE / WIRE_LONG - 0.5)
            out.append(row)
        return out

    # ---------- 合起来 ----------
    def finish(self, least=None):
        """返回 (有问题的, 看清楚了的)。看清楚了的里有杆号，也有档的编号（每一小段都看到了才算）"""
        least = least or self.rules['looks']
        out, seen, down, leans = [], [], set(), {}
        for name, looks in self.looks.items():
            if len(looks.eyes) < least:
                continue
            found = dict(looks.solve(self.rules), item=name)
            if found['level'] != UNKNOWN:
                seen.append(name)
            if found['kind'] in ('fallen', 'broken', 'missing'):
                down.add(name)
            if found['kind'] == 'lean':
                leans[name] = np.array(found['top'][:2])
            if found['kind']:
                p = self.site.base(name)
                out.append(dict(found, position=[p[0], p[1], 0.0]))
        for s in self.spans:
            parts = {i: np.mean(v, 0) for i, v in self.wires.get(s.id, {}).items() if len(v) >= least}
            pulled, whole = self.pulled(s, leans), len(self.places[s.id]) - 1       # 紧挨着杆子的一小段会被横担挡住，少一段不要紧
            found = self.judge_span(s, parts, down, pulled)
            if len(parts) >= whole and sum(pulled[i] < self.rules['pulled'] for i in parts) >= min(self.rules['left'], whole) and (found or not self.doubtful(parts, pulled)):
                seen.append(s.id)
            out += found
        return out, seen

    def doubtful(self, parts, pulled):
        """有没有连着的两小段，三根线在不在都说不准"""
        weak = [i for i, v in sorted(parts.items()) if v[WIRES] < self.rules['clear'] and pulled[i] < self.rules['pulled']]
        return any(len(group) > 1 for group in runs(weak))

    def pulled(self, span, leans):
        """两头的杆子歪了，导线跟着往旁边偏：每一小段大约偏了几米"""
        a = self.heading[span.id]
        side = [abs(float(leans[n] @ (-math.sin(a), math.cos(a)))) if n in leans else 0.0 for n in (span.a, span.b)]
        return [side[0] * (1.0 - at / span.length) + side[1] * at / span.length for _, at in self.places[span.id]]

    def shift(self, span, tops):
        """抵近看一档：两头的杆梢各偏了多少（a 往东、往北、往上，b 往东、往北、往上，m），导线跟着挪到哪里，就到哪里去找"""
        s, ends = self.site.spans[span], []
        for k, name in enumerate((s.a, s.b)):
            x, y, z = [float(v) for v in tops[3 * k:3 * k + 3]]
            root, r = np.array(self.site.base(name)), spin(math.atan2(math.hypot(x, y), self.site.height + z), math.atan2(y, x))
            ends.append([root + r @ (np.array(wire[k]) - root) for wire in self.ends[span]])
        self.ends[span] = list(zip(*ends))
        self.places[span] = self.site.places(span, wires=self.ends[span])
        a, b = [0.5 * (ends[k][0] + ends[k][2]) for k in (0, 1)]
        self.heading[span] = math.atan2(b[1] - a[1], b[0] - a[0])

    def close(self, item):
        """抵近看的结论：一定有一条，没有问题的 kind 空着；没有拍到就是空的"""
        if item in self.site.poles:
            looks = self.looks.get(item)
            return [dict(looks.solve(self.rules), item=item, position=[*self.site.base(item)])] if looks else []
        span = self.site.spans[item]
        parts = {i: np.mean(v, 0) for i, v in self.wires.get(item, {}).items()}
        if not parts:
            return []
        at = float(np.mean([self.places[item][i][1] for i in parts]))
        found = self.judge_span(span, parts, set(), need=min(self.rules['gap'], len(parts)))       # 离得近，一眼只拍得到一两小段
        if found:
            return found
        sure = float(min(v[WIRES] for v in parts.values()))
        good = {'item': item, 'kind': '', 'level': NORMAL, 'at': at, 'position': self.site.middle(item), 'chance': sure, 'part': min(parts), 'text': '三根线都在，上面没有东西'}
        return [good if sure >= self.rules['clear'] else dict(good, level=UNKNOWN, text='没有看清')]

    def judge_span(self, span, parts, down, pulled=None, need=None):
        """
            一档：先看有没有树、有没有挂东西，再看线少没少
            ---down 是倒了、断了的杆子：线已经落地了，原来的位置上看到的树多半是背后的，要很有把握才算
            ---need 是连着几小段都少线才算
            ---pulled 是每一小段偏了几米：偏得多的，线已经快出小图了，少不少看不准，不拿来判断断线
        """
        fallen = span.a in down or span.b in down
        out, places, limit = [], self.places[span.id], max(self.rules['chance'], self.rules['sure']) if fallen else self.rules['chance']
        blocked = set()
        boxed = {i for i, n in ((0, span.a), (len(places) - 1, span.b)) if self.site.poles[n].switch}     # 柱上开关的箱子就在导线旁边，紧挨着它的一小段看起来像挂了东西
        for kind, k in (('tree', WIRES + 1), ('sheet', WIRES + 2)):
            hit = [i for i, v in sorted(parts.items()) if v[k] > limit]
            if kind == 'tree':              # 三根线从头到尾都看得见：树在线的后面，或者只是树的影子，没有压在线上
                hit = [i for i in hit if parts[i][WIRES] < self.rules['clear']]
            for group in runs(hit):
                if kind == 'sheet' and boxed.issuperset(group):
                    continue            # 旁边一段也看到了才算
                best = max(group, key=lambda i: parts[i][k])
                weight = sum(parts[i][k] for i in group)
                at = sum(parts[i][k] * places[i][1] for i in group) / weight
                blocked.update(range(group[0] - 1, group[-1] + 2))
                out.append({'item': span.id, 'kind': kind, 'level': CRITICAL if kind == 'tree' else SERIOUS, 'at': at, 'position': places[best][0], 'chance': float(parts[best][k]),
                            'part': best, 'count': 0.0, 'text': f'{TITLES[kind]}，离 {span.a} 杆约 {at:.0f} m'})
        if fallen:
            return out                  # 杆子倒了，线跟着落地，在杆子那一条里说
        few = [i for i, v in sorted(parts.items()) if i not in blocked and v[WIRES] < limit and (pulled is None or pulled[i] < self.rules['pulled'])]
        for group in runs(few):
            if len(group) < (need or min(self.rules['gap'], len(places))):
                continue
            left = np.mean([parts[i][:WIRES + 1] for i in group], 0)
            gone = WIRES - int(np.argmax(left))
            if gone == 0:
                continue
            at = places[group[len(group) // 2]][1]
            out.append({'item': span.id, 'kind': 'wires', 'level': CRITICAL, 'at': at, 'position': places[group[len(group) // 2]][0], 'chance': float(1.0 - left[WIRES]),
                        'part': group[len(group) // 2], 'count': float(gone), 'text': f'断了 {gone} 根导线' if gone < WIRES else '三根导线都断了'})
        return out

    def picture(self, found):
        """留下来的图：拉正以后的小图；杆子上画出杆根到杆梢"""
        if found['item'] in self.looks:
            _, patch, points = self.looks[found['item']].picture
            out = cv2.resize(patch, None, fx=1.5, fy=1.5, interpolation=cv2.INTER_CUBIC)
            root, top, crack = [tuple(int(round(1.5 * v)) for v in p[:2]) if p[2] > 0.25 else None for p in points]
            for a, b in ((root, crack), (crack, top)) if found['kind'] == 'broken' and crack else ((root, top),):
                if a and b:
                    cv2.line(out, a, b, (0, 0, 255), 1, cv2.LINE_AA)
            return out
        key = (found['item'], found.get('part'))
        return cv2.resize(self.pictures[key][1], None, fx=1.8, fy=1.8, interpolation=cv2.INTER_CUBIC) if key in self.pictures else None


NUMBERS = ('lean', 'toward', 'crack', 'at', 'count', 'looks')


def pack(found):
    """一处问题 -> 一串数，放在 InspectionResult 的 detail 里发出去：杆梢离杆根往东、往北、往上多远，再加 NUMBERS 里的几个，没有的是 0"""
    return (*[float(v) for v in found.get('top', (0.0, 0.0, 0.0))], *[float(found.get(k, 0.0)) for k in NUMBERS])


def unpack(result):
    out = dict(zip(NUMBERS, [float(v) for v in result.detail[3:]]))
    return dict(out, top=tuple(float(v) for v in result.detail[:3]), kind=result.kind, item=result.item, level=result.level, text=result.text, chance=float(result.confidence))


def runs(numbers):
    """连着的数归成一组一组：[1, 2, 5] -> [[1, 2], [5]]"""
    out = []
    for i in numbers:
        if out and i - out[-1][-1] == 1:
            out[-1].append(i)
        else:
            out.append([i])
    return out
