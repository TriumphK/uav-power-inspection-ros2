import cv2
import numpy as np

from uav_perception.thermal import CRITICAL, NOTICE, SERIOUS

"""
    看光伏组件：一边飞一边拍，每块组件会被拍到好几次，最后合在一起下结论
    ---板面在图上的位置由站点配置和无人机的位姿算出来，再对着铝边框挪一挪，定位差半米以内都对得上
    ---有没有问题看温差：和这一趟看到的别的组件比；是什么问题，看热在哪里、可见光里有没有东西挡着，再用小网络判断
       网络是拿真的红外图练的，见 scripts/train_solar.py
"""

PATCH = (24, 40)            # 送进网络的一块组件，宽、高，和公开数据集一样
KINDS = ['normal', 'hot', 'diode', 'crack', 'cover']        # 网络的几类：正常、热斑、二极管、碎了、被挡住或者脏了
TITLES = {'hot': '热斑', 'diode': '旁路二极管导通', 'crack': '玻璃碎裂', 'cover': '有遮挡或者脏了', 'module': '整块偏热，没有发电', 'string': '整串偏热，没有发电'}
LINES = 48                  # 对边框时，每米多少像素


class Board:
    """一张图上的一个支架：板面上的 (u, v) 和像素之间的换算。shift 是对边框以后的修正 m"""

    def __init__(self, site, table, camera, shift=(0.0, 0.0)):
        self.site, self.table, self.camera, self.shift = site, table, camera, shift

    def pixels(self, uv):
        uv = np.asarray(uv, float) + self.shift
        c, up = np.array(self.table.corner), np.array(self.site.up)
        return self.camera.project(c + np.stack([uv[:, 0], np.zeros(len(uv)), np.zeros(len(uv))], 1) + uv[:, 1:2] * up)

    def flatten(self, image, u0, v0, u1, v1, width, height):
        """把板面上的一块拉平成 width x height，上面是高的那一边"""
        corners, depth = self.pixels([(u0, v1), (u1, v1), (u1, v0), (u0, v0)])
        if (depth < 0.5).any():
            return None
        flat = np.array([[0, 0], [width, 0], [width, height], [0, height]], np.float32) - 0.5
        h = cv2.getPerspectiveTransform(flat, corners.astype(np.float32) - 0.5)
        return cv2.warpPerspective(image, h, (width, height), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_REPLICATE)

    def visible(self, margin=3.0):
        """整块都拍到的组件：[(列, 上下)]"""
        site = self.site
        keys = [(c, k) for k in range(2) for c in range(site.columns)]
        boxes = np.array([site.cell_box(c, k) for c, k in keys])
        corners = boxes[:, [0, 1, 2, 1, 2, 3, 0, 3]].reshape(-1, 2)
        uv, depth = self.pixels(corners)
        ok = (depth > 0.5) & (uv[:, 0] > margin) & (uv[:, 1] > margin) & (uv[:, 0] < self.camera.width - margin) & (uv[:, 1] < self.camera.height - margin)
        return [k for k, seen in zip(keys, ok.reshape(-1, 4).all(1)) if seen]


def align(site, table, color, camera, few=4, reach=0.55):
    """
        对着铝边框，看板面实际比算出来的偏了多少：(du, dv, 有多大把握)
        ---把板面拉平，边框就是一横一竖的亮线；横着、竖着各加起来，和应该在的位置比一比
        ---整块都拍到的组件不到 few 块就不对了
    """
    board = Board(site, table, camera)
    seen = board.visible()
    if len(seen) < few:
        return 0.0, 0.0, 0.0
    columns, rows = [c for c, _ in seen], sorted({k for _, k in seen})
    u0, v0, _, _ = site.cell_box(min(columns), rows[0])
    _, _, u1, v1 = site.cell_box(max(columns), rows[-1])
    pad = reach + 0.1
    width, height = int((u1 - u0 + 2 * pad) * LINES), int((v1 - v0 + 2 * pad) * LINES)
    flat = board.flatten(color, u0 - pad, v0 - pad, u1 + pad, v1 + pad, width, height)
    if flat is None:
        return 0.0, 0.0, 0.0
    gray = cv2.cvtColor(flat, cv2.COLOR_BGR2GRAY).astype(np.float32)
    line = np.maximum(0.0, gray - cv2.blur(gray, (17, 17)))
    line = np.minimum(line, 60.0)
    inside = slice(int(pad * LINES), height - int(pad * LINES))
    out, sure = [], []
    for profile, places, length in (
            (line[inside].mean(0), [site.cell_box(c, 0)[i] for c in range(min(columns), max(columns) + 1) for i in (0, 2)], width),
            (line[:, int(pad * LINES):width - int(pad * LINES)].mean(1)[::-1], [site.cell_box(0, k)[i] for k in rows for i in (1, 3)], height)):
        start = (u0 if length == width else v0) - pad
        steps = np.arange(-reach, reach + 1e-6, 0.5 / LINES)
        at = (np.asarray(places)[None, :] + steps[:, None] - start) * LINES - 0.5
        score = np.interp(at, np.arange(length), cv2.GaussianBlur(profile.reshape(1, -1), (5, 1), 0).ravel()).mean(1)
        k = int(np.argmax(score))
        fine = 0.0
        if 0 < k < len(steps) - 1:
            a, b, c = score[k - 1:k + 2]
            fine = 0.5 * (a - c) / (a - 2 * b + c) if abs(a - 2 * b + c) > 1e-9 else 0.0
        out.append(float(steps[k] + fine * (steps[1] - steps[0])))
        sure.append(float((score[k] - np.median(score)) / (np.std(score) + 1e-6)))
    return out[0], out[1], min(sure)


class ModuleNet:
    """判断一块组件的红外小图是哪一类"""

    def __init__(self, path):
        self.net = cv2.dnn.readNetFromONNX(path)

    @staticmethod
    def blob(patches):
        """每块减去自己的中位数，再除以起伏的大小，和绝对温度、量程都没有关系"""
        x = np.asarray(patches, np.float32)
        x = x - np.median(x, axis=(1, 2), keepdims=True)
        x = x / np.maximum(1e-3, x.std(axis=(1, 2), keepdims=True))
        return np.clip(x, -4.0, 6.0)[:, None]

    def __call__(self, patches):
        self.net.setInput(self.blob(patches))
        out = self.net.forward()
        e = np.exp(out - out.max(1, keepdims=True))
        return e / e.sum(1, keepdims=True)


class SolarScan:
    """一趟扫描：add() 一张一张地加，finish() 下结论"""

    def __init__(self, site, rules, net=None, tables=None):
        self.site, self.rules, self.net = site, rules, net
        self.tables = [t for t in site.tables if not tables or t.id in tables or str(t.row) in tables]
        self.few = 4            # 一张图上至少整块拍到几块才用，抵近看时改成 1
        self.seen = {}          # 组件 -> [每次看到的]
        self.pictures = {}      # 组件 -> (离画面中心多远, 红外小图, 可见光小图, 整张图, 支架, 修正, 在板面上的范围)
        self.base = float('nan')        # 正常的组件多少度
        self.usual = None               # 正常的组件看起来什么样

    # ---------- 一张图 ----------
    def add(self, frame):
        """返回这张图上看清楚了几块"""
        count = 0
        if float(np.ptp(np.percentile(frame.celsius[::2, ::2], (1, 99)))) < self.rules['plain']:       # 板子和地面都分不出来，热斑更看不出来
            return count
        for t in self.tables:
            near = Board(self.site, t, frame.camera)
            if len(near.visible()) < self.few:
                continue
            du, dv, sure = align(self.site, t, frame.color, frame.camera, self.few)
            if sure < self.rules['align_sure']:
                continue
            count += self.read(t, frame, (du, dv))
        return count

    def read(self, table, frame, shift):
        site = self.site
        hot, look = Board(site, table, frame.thermal_camera, shift), Board(site, table, frame.camera, shift)
        both = set(look.visible(1.0))
        keys = [k for k in hot.visible(1.0) if k in both]
        if not keys:
            return 0
        colors, patches = [], []
        for c, k in keys:
            box = site.cell_box(c, k)
            patches.append(hot.flatten(frame.celsius, *box, 2 * PATCH[0], 2 * PATCH[1]))
            # 先裁大一点再缩小，离得近时细细的栅线才不会混成花纹
            colors.append(cv2.resize(look.flatten(frame.color, *box, 6 * PATCH[0], 6 * PATCH[1]), (2 * PATCH[0], 2 * PATCH[1]), interpolation=cv2.INTER_AREA))
        middle = np.array([0.5 * frame.thermal_camera.width, 0.5 * frame.thermal_camera.height])
        for (c, k), patch, color in zip(keys, patches, colors):
            name = f'{table.id}-{"DU"[k]}{c + 1}'
            box = site.cell_box(c, k)
            center, _ = hot.pixels([(0.5 * (box[0] + box[2]), 0.5 * (box[1] + box[3]))])
            away = float(np.hypot(*(center[0] - middle)))
            self.seen.setdefault(name, []).append(measure(patch))
            if name not in self.pictures or away < self.pictures[name][0]:
                small = cv2.resize(patch, PATCH, interpolation=cv2.INTER_AREA)
                self.pictures[name] = (away, small, color, frame, table, shift, box)
        return len(keys)

    # ---------- 合起来 ----------
    def finish(self, least=2, base=None, usual=None, strings=True):
        """
            返回 (有问题的, 看清楚了的)。有问题的是 [{'item', 'kind', 'rise', 'hot', 'level', 'text', 'parts', 'confidence'}]
            ---一串里大部分都偏热，就当成一整串的问题，只报一条
            ---抵近看时画面里没有几块，正常的组件多少度（base）、什么样（usual）要用前面扫描得到的
        """
        rules = self.rules
        sums = {k: np.median(np.array(v), 0) for k, v in self.seen.items() if len(v) >= least}
        if not sums:
            return [], []
        self.base = base = float(np.percentile([v[0] for v in sums.values()], 35)) if base is None else base
        self.usual = usual = np.median(np.stack([soft(self.pictures[k][2]) for k in sums]), 0) if usual is None else usual
        out, groups = [], {}
        for name in sums if strings else ():
            groups.setdefault(self.site.modules[name].string, []).append(name)
        whole = set()
        for string, names in groups.items():
            warm = [n for n in names if sums[n][0] - base >= rules['module_rise']]
            if len(names) >= 6 and len(warm) >= 0.7 * len(names):
                rise = float(np.median([sums[n][0] for n in warm]) - base)
                whole.update(warm)
                out.append({'item': string, 'kind': 'string', 'rise': rise, 'hot': base + rise, 'level': SERIOUS, 'parts': [], 'confidence': 1.0,
                            'text': f'{TITLES["string"]}：看到的 {len(names)} 块里有 {len(warm)} 块都高 {rise:.0f} K 左右'})
        doubt = [n for n, v in sums.items() if n not in whole and (v[1] - base >= rules['notice'] or v[0] - base >= rules['module_rise'] or np.ptp(v[2:5]) >= rules['third_rise'])]
        chance = self.net([self.pictures[n][1] for n in doubt]) if doubt and self.net is not None else [None] * len(doubt)
        for name, p in zip(doubt, chance):
            found = self.judge(name, sums[name], base, p, foreign(self.pictures[name][2], usual))
            if found is not None:
                out.append(found)
        return out, sorted(sums)

    def judge(self, name, v, base, chance, strange):
        rules = self.rules
        middle, hottest, *thirds = [float(k) for k in v]
        cover, lines = float(strange.mean()), thin(strange)
        rise, peak, spread = middle - base, hottest - base, max(thirds) - min(thirds)
        parts = [i + 1 for i, t in enumerate(thirds) if t - min(thirds) >= 0.6 * max(spread, rules['third_rise'])]
        striped = spread >= rules['third_rise'] and 0 < len(parts) < 3 and hottest - max(thirds) < rules['notice']
        covered = cover >= rules['cover']
        if rise >= rules['module_rise'] and not striped and hottest - middle < 0.7 * rules['notice'] and not covered:
            kind, sure = 'module', 1.0
        else:
            # 网络给每一类的可能性，乘上别的证据。可见光里什么都没有，就不会是被挡住了
            weight = np.array([0.0, 1.0, 1.0, 1.0, 1.0]) if chance is None else np.array([0.0, *chance[1:]]) + 0.02
            weight *= [0.0, 0.3 if covered else 1.0, 4.0 if striped else 0.1, (6.0 if lines > 0.6 else 0.3) if covered else 0.3, (6.0 if lines <= 0.6 else 0.6) if covered else 0.01]
            kind, sure = KINDS[int(np.argmax(weight))], float(weight.max() / weight.sum())
            if kind == 'hot' and peak < rules['notice']:
                return None
        level = CRITICAL if peak >= rules['critical'] else SERIOUS if peak >= rules['serious'] or kind == 'module' else NOTICE
        words = {'diode': f'{len(parts)} 个三分之一偏热 {spread:.0f} K', 'module': f'比别的组件高 {rise:.0f} K'}.get(kind, f'最热 {hottest:.0f} 度，比正常的组件高 {peak:.0f} K')
        return {'item': name, 'kind': kind, 'rise': peak if kind in ('hot', 'cover', 'crack') else max(rise, spread), 'hot': hottest, 'level': level, 'parts': parts if kind == 'diode' else [],
                'text': f'{TITLES[kind]}：{words}', 'confidence': sure}

    def picture(self, name):
        """留下来的图：左边红外，右边可见光。整串的就随便拿中间一块的"""
        if name not in self.pictures:
            keys = [k for k in self.pictures if self.site.modules[k].string == name]
            if not keys:
                return None
            name = sorted(keys, key=lambda k: self.site.modules[k].column)[len(keys) // 2]
        _, _, _, frame, table, shift, box = self.pictures[name]
        u, v = 0.5 * (box[0] + box[2]), 0.5 * (box[1] + box[3])
        area = (u - 1.8, v - 1.35, u + 1.8, v + 1.35)
        heat = Board(self.site, table, frame.thermal_camera, shift).flatten(frame.celsius, *area, 320, 240)
        color = Board(self.site, table, frame.camera, shift).flatten(frame.color, *area, 320, 240)
        if heat is None or color is None:
            return None
        low, high = float(np.percentile(heat, 5)), max(float(heat.max()), float(np.percentile(heat, 50)) + 12.0)
        heat = cv2.applyColorMap((np.clip((heat - low) / (high - low), 0, 1) * 255).astype(np.uint8), cv2.COLORMAP_INFERNO)
        both = np.hstack([heat, color])
        k = 320 / 3.6
        for shift_x in (0, 320):
            p = (int(160 + shift_x - 0.5 * (box[2] - box[0]) * k), int(120 - 0.5 * (box[3] - box[1]) * k))
            cv2.rectangle(both, p, (int(160 + shift_x + 0.5 * (box[2] - box[0]) * k), int(120 + 0.5 * (box[3] - box[1]) * k)), (255, 255, 255), 1)
        return both


def measure(patch):
    """一块组件的红外小图（度）：中位数、最热的地方、左中右三个三分之一的中位数。边上一圈是铝框，不算"""
    h, w = patch.shape
    inner = patch[int(0.045 * h):h - int(0.045 * h), int(0.07 * w):w - int(0.07 * w)]
    hot = np.sort(inner, axis=None)[-6:]
    n = inner.shape[1]
    return (float(np.median(inner)), float(np.median(hot)), *[float(np.median(inner[:, i * n // 3 + 1:(i + 1) * n // 3 - 1])) for i in range(3)])


def soft(color):
    """抹掉细细的栅线，亮暗调成一样"""
    x = cv2.blur(color.astype(np.float32), (3, 3))
    return x * (70.0 / max(20.0, float(np.median(x))))


def foreign(color, usual):
    """可见光里和正常的组件不一样的地方：鸟粪、草、裂纹。1 是不一样"""
    x = soft(color)
    # 对得不准时会差一两个像素，所以和旁边一小圈的最亮、最暗比
    low, high = cv2.erode(usual, np.ones((5, 5), np.uint8)), cv2.dilate(usual, np.ones((5, 5), np.uint8))
    mask = (np.maximum(x - high, low - x).max(2) > 20.0).astype(np.uint8)
    h, w = mask.shape
    mask[:int(0.05 * h)] = mask[h - int(0.03 * h):] = 0          # 边框
    mask[:, :int(0.06 * w)] = mask[:, w - int(0.06 * w):] = 0
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    for i in range(1, count):       # 零星几个点不算；平平的一条是中间的汇流带没有对准
        if stats[i, cv2.CC_STAT_AREA] < 6 or stats[i, cv2.CC_STAT_HEIGHT] <= 2:
            mask[labels == i] = 0
    return mask


def thin(mask):
    """这些地方有多少是细细的线：碎玻璃接近 1，鸟粪、草叶接近 0"""
    total = int(mask.sum())
    if total == 0:
        return 0.0
    return 1.0 - float(cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8)).sum()) / total


def lost_power(site, found, irradiance, celsius):
    """这一处少发多少瓦。热斑、遮挡看不出来，不估"""
    one = site.output(irradiance, celsius)
    return {'string': site.columns * one, 'module': one, 'diode': one * len(found['parts']) / 3.0}.get(found['kind'], 0.0)
