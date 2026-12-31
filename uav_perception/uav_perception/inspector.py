import math
import os
import time
from dataclasses import dataclass, field

import cv2
import numpy as np
import yaml

from uav_perception import blade, feeder, insulator, person, solar, storage, thermal, yard
from uav_perception.panel import PanelReader
from uav_perception.thermal import CRITICAL, NORMAL, NOTICE, SERIOUS, UNKNOWN
from uav_sites.panels import PANELS, describe, differences

VAGUE = '画面和设备对不上，没有看清'       # 起雾、镜头脏了、飞机不在它以为的地方：不知道看的是什么，不能说正常
BLANK = '热像图上什么都分不出来，没有看清'  # 热像图一片平


"""
    机载识别的主体：几张图进来，每台设备、每个检查项目一条结果出去。不依赖 ROS
    ---每次只看点名的那几台设备：它们在图上的位置由站点配置和无人机的位姿算出来，别的地方不看
    ---只回传结果；有问题的附一张几 KB 的小图，原图留在机载电脑上
    ---inspect 是停下来看几张；start_scan 是一边飞一边看，来一张算一张，最后一起下结论
"""


@dataclass
class Frame:
    """同一时刻的一张可见光、一张红外，和各自的相机（已经摆到拍照时的位姿）"""
    color: np.ndarray
    camera: object
    celsius: np.ndarray = None
    thermal_camera: object = None


@dataclass
class Finding:
    item: str
    task: str
    level: int = NORMAL
    value: float = float('nan')
    around: float = float('nan')     # 测温：同一块地方的中位数
    unit: str = ''
    text: str = ''
    confidence: float = 1.0
    position: tuple = (float('nan'),) * 3
    picture: np.ndarray = field(default=None, repr=False)
    kind: str = ''                   # 哪一种问题：光伏、叶片、馈线用
    detail: tuple = ()               # 别的数


def grade(count, rules):
    """几片算多严重"""
    for name, level in (('critical', CRITICAL), ('serious', SERIOUS), ('notice', NOTICE)):
        if count >= rules[name]:
            return level
    return NORMAL


class Inspector:
    def __init__(self, site, share, ambient=None):
        """share 是 uav_perception 的 share 目录，模型和判据都在里面。模型用到时才读"""
        self.site = site
        self.share = share
        self.ambient = ambient          # 环境温度，不知道就从红外图里估
        self.reader = None
        self.people = None
        self.crowds = []                # 最近几张图上的人 [(图, [框])]
        self.hazes = []                 # 最近几张图上每一格有烟的把握 [(图, 把握)]
        self.strings = None
        self.modules = None
        self.surface = None
        self.feeders = None
        self.switches = None
        self.door_net = None
        self.smoke_net = None
        self.cabin_frames = (None, [], [])      # 储能站：(哪几张图, 对准以后的, 原来的)
        self.usual = None               # 光伏：最近一趟扫描里正常的组件多少度、看起来什么样，抵近看的时候拿来比
        self.insulator_rules = self.rules('insulator')

    def rules(self, name):
        with open(os.path.join(self.share, 'config', name + '.yaml'), encoding='utf-8') as f:
            return yaml.safe_load(f)

    def model(self, name):
        return os.path.join(self.share, 'models', name)

    def inspect(self, frames, items, tasks, state=()):
        """返回 ([Finding], 算了多久 ms)。state 看叶片时才要：机头朝向、停机角度，叶片的位置量准以后再加四个数"""
        start = time.perf_counter()
        out = []
        for task in tasks:
            if task == 'person':
                out.append(self.person(self.on_cabin(frames, items[0]) if self.site.kind == 'storage' and items and items[0] in self.site.units else frames))
                continue
            if task == 'module':
                out += self.close_modules(frames, items)
                continue
            if task == 'rotor':
                out.append(self.rotor(frames))
                continue
            if task == 'feeder':
                out += [f for i in items for f in self.close_feeder(frames, i, state)]
                continue
            if task == 'switch':
                out += self.switch(frames, items)
                continue
            if task == 'temperature' and self.site.kind == 'yard':
                out += self.yard_heat(frames, items)
                continue
            if self.site.kind == 'storage' and task in ('temperature', 'door', 'smoke'):
                look = {'temperature': self.cabin_heat, 'door': self.cabin_doors, 'smoke': self.smoke}[task]
                out += [f for i in items for f in look(frames, i, state)]
                continue
            if task == 'meter':
                out += [f for i in items for f in self.meter(frames, i, 'lamp' in tasks, state)]
                continue
            if task == 'lamp':
                continue                # 和压力表一起看了
            for item in items:
                if task == 'insulator':
                    out.append(self.insulator(frames, item))
                elif task == 'cabinet':
                    out.append(self.cabinet(frames, item))
                elif task == 'temperature':
                    out.append(self.temperature(frames, item))
                elif task == 'blade':
                    scan = self.start_scan('blade', [item], state, close=True)
                    for f in frames:
                        scan.add(f)
                    out += self.finish_scan(scan)[0] if scan.looks else [Finding(item, 'blade', UNKNOWN, text='没有看清', confidence=0.0)]
                else:
                    raise ValueError(f'不认识的检查项目 {task}')
        return out, 1000.0 * (time.perf_counter() - start)

    # ---------- 绝缘子 ----------
    def insulator(self, frames, item):
        if self.strings is None:
            self.strings = insulator.InsulatorChecker(self.model('insulator.onnx'))
        discs, first, last = self.site.discs(item)
        strips = [insulator.cut_strip(f.color, f.camera, first, last, discs)[0] for f in frames]
        strips = [s for s in strips if s is not None]
        finding = Finding(item, 'insulator', UNKNOWN, unit='片', text='没有拍到整串', confidence=0.0)
        if not strips:
            return finding
        result = self.strings.check(strips, discs)
        finding.picture = insulator.draw(strips[-1], result, discs)
        if not result['seen']:
            finding.text = '没有看清'
            return finding
        words = []
        for kind, title in (('missing', '缺'), ('burnt', '烧黑')):
            if result[kind]:
                words.append(f'{title} {len(result[kind])} 片：从上往下第 {"、".join(str(i) for i in result[kind])} 片')
        finding.level = max(grade(len(result[k]), self.insulator_rules[k]) for k in ('missing', 'burnt'))
        finding.value = float(len(result['missing']) + len(result['burnt']))
        finding.text = '；'.join(words) or f'{discs} 片都在'
        finding.confidence = result['confidence']
        return finding

    # ---------- 测温 ----------
    @staticmethod
    def flat(celsius):
        """热像图上什么都分不出来：正隔着烟、隔着雾，镜头前面挡了东西，或者热像仪在校准。真的地方再怎么也差半度以上"""
        return float(np.ptp(np.percentile(celsius[::2, ::2], (0.1, 99.9)))) < 0.5

    def temperature(self, frames, item):
        """这台设备最热的地方多少度。看线夹、看柜面还是看接头，由站点的 warm_spot 决定"""
        points, reach = self.site.warm_spot(item)
        middle = np.mean(points, 0)
        values = []
        for f in frames:
            if f.celsius is None or self.flat(f.celsius):
                continue
            margin = reach * f.thermal_camera.fx / max(1.0, float(np.linalg.norm(f.thermal_camera.t - middle)))
            uv, depth = f.thermal_camera.project(points)
            if (depth <= 0.3).any():
                continue
            h, w = f.celsius.shape
            area = thermal.outline(uv, w, h, margin)
            # 至少要看到大半
            full = (np.ptp(uv[:, 0]) + 2 * margin) * (np.ptp(uv[:, 1]) + 2 * margin)
            if area is None or (area[2] - area[0]) * (area[3] - area[1]) < 0.45 * full:
                continue
            values.append((*thermal.hottest(f.celsius, area), area, f))
        if not values:
            return Finding(item, 'temperature', UNKNOWN, unit='度', text=BLANK if any(f.celsius is not None and self.flat(f.celsius) for f in frames) else '没有拍到', confidence=0.0)
        value, spot, area, f = sorted(values, key=lambda k: k[0])[len(values) // 2]
        finding = Finding(item, 'temperature', NORMAL, value, float(np.median(f.celsius[area[1]:area[3], area[0]:area[2]])), '度', f'最热 {value:.1f} 度')
        finding.picture = self.heat_picture(f.celsius, area, spot, value)
        return finding

    @staticmethod
    def heat_picture(celsius, area, spot, value):
        low, high = float(np.percentile(celsius, 2)), max(float(celsius.max()), float(np.percentile(celsius, 2)) + 8.0)
        gray = np.clip((celsius - low) / (high - low), 0.0, 1.0)
        picture = cv2.applyColorMap((gray * 255.0).astype(np.uint8), cv2.COLORMAP_INFERNO)
        cv2.rectangle(picture, (area[0], area[1]), (area[2] - 1, area[3] - 1), (255, 255, 255), 1)
        cv2.drawMarker(picture, spot, (0, 255, 0), cv2.MARKER_CROSS, 9, 1)
        cv2.putText(picture, f'{value:.1f}C', (min(spot[0] + 6, picture.shape[1] - 62), max(14, spot[1] - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
        return picture

    def room_temperature(self, frame):
        """环境温度：红外图里大部分地方的温度"""
        return self.ambient if self.ambient is not None else float(np.percentile(frame.celsius, 20))

    # ---------- 机柜状态 ----------
    def cabinet(self, frames, item):
        if self.reader is None:
            self.reader = PanelReader()
        c = self.site.cabinet(item)
        if c.panel not in PANELS:
            return Finding(item, 'cabinet', NORMAL, text='没有指示灯，不用看')
        best = None
        for f in frames:
            corners = self.reader.find(f.color).get(c.tag)
            if corners is None:
                continue
            state, sure = self.reader.read(f.color, corners, c.panel)
            if best is None or sure > best[1]:
                best = (state, sure, corners, f)
        if best is None:
            return Finding(item, 'cabinet', UNKNOWN, text='没有找到标识牌', confidence=0.0)
        state, sure, corners, f = best
        picture = cv2.resize(self.reader.flatten(f.color, corners, PANELS[c.panel])[0], None, fx=2.0, fy=2.0, interpolation=cv2.INTER_CUBIC)
        if sure < 0.2:
            return Finding(item, 'cabinet', UNKNOWN, text='没有看清：' + describe(c.panel, state), confidence=sure, picture=picture)
        wrong = differences(c.panel, state, c.normal)
        text = describe(c.panel, state)
        if wrong:
            text += '；和运行方式不一样：' + '，'.join(wrong)
        return Finding(item, 'cabinet', SERIOUS if wrong else NORMAL, float(len(wrong)), unit='处', text=text, confidence=sure, picture=picture)

    # ---------- 变电站 ----------
    def aligned(self, frames, items):
        """拿瓷柱对准以后的几张图；还有平均偏了多少 rad：(往左, 往下)，长焦看表时先扣掉"""
        columns = self.site.columns(items)
        return self.moved(frames, lambda f: yard.align(f.color, f.camera, columns), self.rules('yard')['align'])

    @staticmethod
    def moved(frames, find, least):
        """find 量出每张图偏了几个像素，照着把相机的内参改过来，热像仪跟着改。把握不到 least 的不改"""
        out, offs = [], []
        for f in frames:
            du, dv, sure = find(f)
            if sure < least:
                du = dv = 0.0
            else:
                offs.append((-du / f.camera.fx, dv / f.camera.fy))
            k = f.thermal_camera.fx / f.camera.fx if f.thermal_camera is not None else 0.0
            out.append(Frame(f.color, yard.shifted(f.camera, du, dv), f.celsius, yard.shifted(f.thermal_camera, k * du, k * dv) if k else None))
        return out, tuple(float(v) for v in np.median(offs, 0)) if offs else ()

    def yard_heat(self, frames, items):
        """一排设备三相的接头各多少度"""
        frames, off = self.aligned(frames, items)
        out = [self.temperature(frames, i) for i in items]
        for f in out:
            f.detail, f.position = off, tuple(self.site.joints[f.item].center)
            if not off:             # 一张图都没有对上瓷柱，不知道看的是不是它
                f.level, f.text, f.confidence = UNKNOWN, VAGUE, 0.0
        return out

    def meter(self, frames, item, lamp=False, state=()):
        """
            读一块表，正不正常由巡检任务判断。没有读出来时，detail 是表盘偏离画面正中多少 rad（往左、往下），照着转过去再看；空着是没有找到
            ---离旁边同样的表更近的不算：朝向差得多的时候，看到的可能是旁边那一相的。几相排成一排，只看顺着这一排差多少
            ---几张图读出来的差得多，也不算
            ---state 是这架飞机刚才看别的设备时画面偏了多少 rad（往左、往下），先扣掉再算表在哪里
        """
        trim = (float(state[0]), float(state[1])) if len(state) >= 2 else (0.0, 0.0)
        rules, m = self.rules('yard'), self.site.meters[item]
        scale = self.site.scales[m.kind]
        reads = [(yard.read_meter(f.color, f.camera, m, scale, rules, trim), f) for f in frames]
        other = min((np.subtract(k.center, m.center) for i, k in self.site.meters.items() if i != item and k.kind == m.kind), key=np.linalg.norm, default=np.full(3, 99.0))
        for r, _ in reads:
            if r['center'] is not None and abs(float(np.subtract(r['center'], m.center) @ other)) > 0.45 * float(other @ other):
                r.update(value=float('nan'), offset=None, center=None)
        good = [k for k in reads if np.isfinite(k[0]['value'])]
        out, values = [], [r['value'] for r, _ in good]
        if good and max(values) - min(values) > rules['agree'] * float(scale['range'][1] - scale['range'][0]):
            read, frame = good[-1]
            out.append(Finding(item, 'meter', UNKNOWN, unit=scale['unit'], text=f'几张图读出来不一样：{"、".join(f"{v:.2f}" for v in values)}', confidence=0.0, position=tuple(m.center), picture=read['picture'],
                               kind=m.kind, detail=read['offset']))
        elif good:
            value = float(np.median([r['value'] for r, _ in good]))
            read, frame = min(good, key=lambda k: abs(k[0]['value'] - value))
            out.append(Finding(item, 'meter', NORMAL, value, unit=scale['unit'], text=f'{value:.2f} {scale["unit"]}'.strip(), confidence=read['sure'], position=tuple(m.center), picture=read['picture'],
                               kind=m.kind, detail=read['offset']))
        else:
            read, frame = next((k for k in reads if k[0]['offset'] is not None), reads[-1])
            out.append(Finding(item, 'meter', UNKNOWN, unit=scale['unit'], text='表盘没有拍清楚' if read['offset'] else '没有找到表盘', confidence=0.0, position=tuple(m.center), picture=read['picture'],
                               kind=m.kind, detail=read['offset'] or ()))
        if lamp:
            state, sure, plate = yard.read_lamp(frame.color, yard.turned(frame.camera, -trim[0], -trim[1]), read, self.site, m.device)
            words = {'closed': '合着', 'open': '分着', '': '没有看清指示牌'}[state]
            out.append(Finding(m.device, 'switch', NORMAL if state else UNKNOWN, text=words, confidence=sure, position=tuple(self.site.lamp(m.device)),
                               picture=read['picture'] if plate is None else cv2.resize(plate, None, fx=2.0, fy=2.0, interpolation=cv2.INTER_CUBIC), kind=state))
        return out

    def switch(self, frames, items):
        """一组刀闸的几相一起看，挪了多少大家都一样。返回每一相的角度，对不对由巡检任务判断"""
        if self.switches is None:
            z0, z1, radius = self.site.porcelain['switch'][0]
            self.switches = yard.SwitchReader(self.site.span, z1 - z0, post=2.0 * radius)
        centers = [self.site.joints[i].center for i in items]
        best, least = {}, self.rules('yard')['arm']
        for f in self.aligned(frames, items)[0]:
            if len(best) == len(items) and min(k[0] for k in best.values()) > least + 0.15:
                break                   # 前一张已经看得很清楚了，省一点时间
            flats = [self.switches.flat(f.color, f.camera, c) for c in centers]
            for i, flat, arms in zip(items, flats, self.switches.read(flats, [self.switches.posts(f.camera, c) for c in centers], [c[0] for c in centers])):
                if arms is not None:
                    sure = min(arms[0][1], arms[1][1]) - 0.03 * max(0.0, abs(arms[0][0] - arms[1][0]) - 9.0)      # 两根臂是连着的，差得多就是有一根看错了
                    if i not in best or sure > best[i][0]:
                        best[i] = (sure, arms, flat)
        out = []
        for i, c in zip(items, centers):
            if i not in best:
                out.append(Finding(i, 'switch', UNKNOWN, unit='度', text='没有拍全', confidence=0.0, position=tuple(c)))
                continue
            sure, arms, flat = best[i]
            angle = 0.5 * (arms[0][0] + arms[1][0])
            out.append(Finding(i, 'switch', NORMAL if sure >= least else UNKNOWN, angle, unit='度', text=f'导电臂转了 {angle:.0f} 度', confidence=max(0.0, sure), position=tuple(c),
                               picture=cv2.resize(flat, None, fx=1.5, fy=1.5, interpolation=cv2.INTER_CUBIC), detail=(arms[0][0], arms[1][0])))
        return out

    # ---------- 储能站 ----------
    def on_cabin(self, frames, unit):
        """拿这个舱和旁边几个舱的边对准以后的几张图。同样的几张图不重复算"""
        key = (unit, *(id(f) for f in frames))
        if self.cabin_frames[0] != key:
            out, least, guess, best = [], self.rules('storage')['align'], None, 0.0
            for f in frames:
                camera, sure = storage.align(f.color, f.camera, self.site.around(unit), guess=guess)
                best = max(best, sure)
                guess = storage.moved(f.camera, camera) if sure > 0.8 else None
                if sure < least:
                    camera = f.camera
                out.append(Frame(f.color, camera, f.celsius, storage.follow(f.thermal_camera, f.camera, camera) if f.thermal_camera is not None else None))
            self.cabin_frames = (key, out, frames, best)
        return self.cabin_frames[1]

    def fits(self, frames, unit):
        """画面和舱对得有多好 0 到 1。不到 clear 就是没有看清：起雾、镜头脏了、飞机不在它以为的地方"""
        self.on_cabin(frames, unit)
        return self.cabin_frames[3]

    def folk(self, frame):
        """图上的人，框换算到热像仪上。站在舱前面的人是热的，不能算成舱热"""
        a, b = frame.camera, frame.thermal_camera
        k = b.fx / a.fx
        return [((x0 - a.cx) * k + b.cx - 3, (y0 - a.cy) * k + b.cy - 3, (x1 - a.cx) * k + b.cx + 3, (y1 - a.cy) * k + b.cy + 3) for x0, y0, x1, y1, _ in self.crowd(frame.color)]

    def bushing(self, camera, box):
        """这个“人”其实是不是变压器顶上的套管：远远看着像半个人，又是热的。框在变压器顶上，又比站在那里的人矮一大截，就是"""
        if self.site.kind != 'storage':
            return False
        x, y = person.locate(camera, box)
        uv, depth = camera.project([(x, y, 1.7), (x, y, 0.0)])
        if (depth < 1.0).any() or box[3] - box[1] > 0.7 * float(np.hypot(*(uv[1] - uv[0]))):
            return False
        for top in self.site.tops():
            uv, depth = camera.project(top)
            if (depth > 1.0).all() and cv2.pointPolygonTest(cv2.convexHull(uv.astype(np.float32)), (0.5 * float(box[0] + box[2]), 0.5 * float(box[1] + box[3])), True) > -3.0:
                return True
        return False

    def haze(self, image):
        """每一格有烟的把握。看烟、测温、看门都要用，同一张图只算一次"""
        if self.smoke_net is None:
            self.smoke_net = storage.SmokeNet(self.model('smoke.onnx'))
        for known, chance in self.hazes:
            if known is image:
                return chance
        self.hazes = [*self.hazes[-3:], (image, self.smoke_net(image))]
        return self.hazes[-1][1]

    def veiled(self, frame):
        """返回一个函数：几块板子是不是被烟挡住了"""
        rules = self.rules('storage')
        mask, sure = storage.find_smoke(self.haze(frame.color), frame.camera, rules['smoke'])
        return lambda shapes: sure > 0.0 and storage.covered(mask, frame.camera, shapes) > rules['veil']

    def cabin_heat(self, frames, unit, _=()):
        """
            一个舱朝着相机的几块地方各多少度。热不热要和别的舱比，由巡检任务判断
            ---被烟挡住了的，量出来偏低，不算看清；挡住了还是特别热的照样算
        """
        looks, wanted, shrink, sure = {}, {}, self.rules('storage')['shrink'], self.fits(frames, unit)
        thick, rise = {}, self.rules('storage')['alarm']['rise']
        for f in self.on_cabin(frames, unit):
            if f.celsius is None:
                continue
            holes, veiled, blank = self.folk(f), self.veiled(f), self.flat(f.celsius)
            for p in self.site.seen_from(unit, f.camera.t)[0]:
                wanted[p] = wanted.get(p, True) and blank       # 每一张都是一片平
                if blank:
                    continue
                thick.setdefault(p, []).append(veiled(self.site.facing(p, f.camera.t)))
                found = storage.part_heat(f.celsius, f.thermal_camera, self.site.facing(p, f.camera.t), shrink, holes, self.site.parts[p].kind == 'cooling')
                if found is not None:
                    looks.setdefault(p, []).append((*found, f))
        out = []
        for p in wanted:
            place = tuple(np.mean([k.mean(0) for k in self.site.parts[p].faces], 0))
            if p not in looks or sure < self.rules('storage')['clear']:
                out.append(Finding(p, 'temperature', UNKNOWN, unit='度', text=BLANK if wanted[p] else '没有拍全' if p not in looks else VAGUE, confidence=sure if p in looks else 0.0, position=place))
                continue
            value, spot, shapes, f = sorted(looks[p], key=lambda k: k[0])[len(looks[p]) // 2]
            if any(thick[p]) and value - self.room_temperature(f) < rise:
                out.append(Finding(p, 'temperature', UNKNOWN, value, unit='度', text=f'被烟挡住了，隔着烟量到 {value:.0f} 度', confidence=0.0, position=place, kind=self.site.parts[p].kind))
                continue
            picture = self.heat_picture(f.celsius, (0, 0, 1, 1), spot or tuple(int(v) for v in np.mean(shapes[0], 0)), value)
            cv2.polylines(picture, shapes, True, (255, 255, 255), 1, cv2.LINE_AA)
            out.append(Finding(p, 'temperature', NORMAL, value, unit='度', text=f'{value:.1f} 度', confidence=sure, position=place, picture=picture, kind=self.site.parts[p].kind))
        return out

    def cabin_doors(self, frames, unit, _=()):
        """一面上的几扇门关没关好，一面一条结论"""
        if self.door_net is None:
            self.door_net = storage.DoorNet(self.model('door.onnx'))
        rules, looks, pictures = self.rules('storage')['door'], {}, {}
        for f in self.on_cabin(frames, unit):
            names, veiled = self.site.seen_from(unit, f.camera.t)[1], self.veiled(f)
            size = {n: (d.center, d.yaw, d.width, d.height) for n, d in ((n, self.site.doors[n]) for n in names)}
            patches = [storage.door_patch(f.color, f.camera, *size[n]) for n in names]
            for n in names:
                looks.setdefault(n, [])
            seen = [(n, p) for n, p in zip(names, patches) if p is not None and not veiled([storage.door_face(*size[n])])]
            for (n, p), chance in zip(seen, self.door_net([p for _, p in seen]) if seen else ()):
                looks[n].append(float(chance))
                pictures[n] = p
        out = []
        for side in dict.fromkeys(self.site.doors[n].side for n in looks):
            mine = [n for n in looks if self.site.doors[n].side == side]
            chance = [float(np.mean(looks[n])) if looks[n] else -1.0 for n in mine]
            level, text, _ = storage.judge_doors(chance, rules)
            if self.fits(frames, unit) < self.rules('storage')['clear']:
                out.append(Finding(f'{unit}-{side}', 'door', UNKNOWN, unit='扇', text=VAGUE, confidence=0.0, position=tuple(self.site.doors[mine[0]].center)))
                continue
            opened = [n for n, c in zip(mine, chance) if c > rules['open']]
            show = [pictures[n] for n in mine if n in pictures]
            out.append(Finding(f'{unit}-{side}', 'door', level, float(len(opened)), unit='扇', text=text, confidence=min([abs(c - 0.5) * 2.0 for c in chance if c >= 0.0], default=0.0),
                               position=tuple(self.site.doors[(opened or mine)[0]].center), picture=np.hstack(show) if show else None, detail=tuple(chance)))
        return out

    def smoke(self, frames, unit, state=()):
        """
            有没有烟、是哪个舱冒的。state[0] 是风往哪边吹 rad，不知道就不写或者写 NaN；state[1] 是 1 就是已经看到过烟了，放松一点看还在不在
            ---kind：smoke 看得出是哪个舱（写在 item 里），drift 看不准。detail 是像从各个电池舱冒出来的程度，按站点里的先后
        """
        rules, looks = self.rules('storage')['smoke'], []
        if len(state) > 1 and state[1] > 0.5:
            rules = {**rules, **rules['known']}
        for f in self.on_cabin(frames, unit):
            looks.append((*storage.find_smoke(self.haze(f.color), f.camera, rules), f))
        seen = [k for k in looks if k[1] > 0.0]
        center = tuple(self.site.middle(unit))
        if not seen:
            sure = self.fits(frames, unit)
            if sure < self.rules('storage')['clear']:           # 连舱都看不清，不能说没有烟
                return [Finding(unit, 'smoke', UNKNOWN, 0.0, unit='%', text=VAGUE, confidence=sure, position=center)]
            return [Finding(unit, 'smoke', NORMAL, 0.0, unit='%', text='没有烟', confidence=sure, position=center)]
        mask, sure, f = max(seen, key=lambda k: k[1])
        scores = [storage.source(m, g.camera, self.site.roofs(), float(state[0]) if len(state) else None) for m, _, g in seen]
        like = {k: float(np.mean([s[k] for s in scores])) for k in scores[0]}
        where = max(like, key=like.get)
        if like[where] < rules['like'] or self.site.distance(where, f.camera.t) > rules['far']:         # 都不像，或者太远了，要飞近一点看
            where = None
        finding = Finding(where or unit, 'smoke', CRITICAL, 100.0 * max(like.values()), unit='%', text='在冒烟' if where else '有烟，看不准是哪个舱冒的', confidence=sure,
                          position=tuple(self.site.middle(where or unit)), picture=storage.draw_smoke(f.color, mask, sure), kind='smoke' if where else 'drift', detail=tuple(like.values()))
        if 2 * len(seen) <= len(looks):
            finding.level, finding.text = UNKNOWN, '有一张图上像是有烟，要再看一次'
        return [finding]

    # ---------- 边飞边看 ----------
    def start_scan(self, task, items, state=(), close=False):
        """返回一个能 add(frame) 的东西，看完交给 finish_scan。close 是抵近看叶片，判据松一点"""
        if task == 'module':
            if self.modules is None:
                self.modules = solar.ModuleNet(self.model('solar.onnx'))
            return solar.SolarScan(self.site, self.rules('solar'), self.modules, items)
        if task == 'feeder':
            if self.feeders is None:
                self.feeders = feeder.PoleNet(self.model('pole.onnx')), feeder.WireNet(self.model('wire.onnx'))
            return feeder.FeederScan(self.site, *self.feeders, self.rules('feeder'), items)
        if task != 'blade':
            raise ValueError(f'{task} 不能边飞边看')
        if len(items) != 1 or len(state) < 2:
            raise ValueError('一次看一片叶片，还要告诉我机头朝向和停机角度')
        if self.surface is None:
            self.surface = blade.BladeNet(self.model('blade.onnx'))
        rules = self.rules('blade')
        if close:
            rules['looks'] = rules['close_looks']
        offsets = {items[0]: state[2:6]} if len(state) >= 6 else None
        return blade.BladeScan(self.site, self.site.rotor(state[0], state[1], offsets), items[0], self.surface, rules)

    def finish_scan(self, scan):
        """返回 ([有问题的 Finding], [看清楚了哪些])"""
        if isinstance(scan, blade.BladeScan):
            return [self.blade_finding(scan, f) for f in scan.finish()], [f'{a:.2f} {b:.2f}' for a, b in scan.covered()]
        if isinstance(scan, feeder.FeederScan):
            found, seen = scan.finish()
            return [self.feeder_finding(scan, f) for f in found], seen
        found, seen = scan.finish()
        if seen:
            self.usual = (scan.base, scan.usual)
        return [self.module_finding(scan, f) for f in found], seen

    # ---------- 光伏组件 ----------
    def module_finding(self, scan, f):
        module = self.site.modules.get(f['item'])
        center = module.center if module else np.mean([m.center for m in self.site.string_modules(f['item'])], 0)
        return Finding(f['item'], 'module', f['level'], f['hot'], scan.base, '度', f['text'], f['confidence'], tuple(center), scan.picture(f['item']),
                       f['kind'], (f['rise'], *f['parts']))

    def close_modules(self, frames, items):
        """抵近看点名的几块。正常的组件多少度，用刚才那一趟扫描的"""
        scan = self.start_scan('module', sorted({self.site.modules[i].table for i in items}))
        scan.few = 1
        for f in frames:
            scan.add(f)
        base, usual = self.usual or (None, None)
        found, seen = scan.finish(1, base, usual, strings=False)
        found = {f['item']: f for f in found}
        out = []
        for i in items:
            if i in found:
                out.append(self.module_finding(scan, found[i]))
            elif i in seen:
                hot = float(np.median(np.array(scan.seen[i]), 0)[1])
                out.append(Finding(i, 'module', NORMAL, hot, scan.base, '度', f'最热 {hot:.0f} 度，没有看到问题', position=tuple(self.site.modules[i].center), picture=scan.picture(i)))
            else:
                out.append(Finding(i, 'module', UNKNOWN, unit='度', text='没有拍到整块', confidence=0.0))
        return out

    # ---------- 风机 ----------
    def rotor(self, frames):
        """叶片停在哪里：value 是第一片叶片的角度，detail 是机头朝向、停机角度 rad 和有多像"""
        tries = [blade.find_rotor(self.site, f) for f in frames]
        rotor, sure = max(tries, key=lambda k: k[1])
        frame = frames[int(np.argmax([k[1] for k in tries]))]
        angle, yaw = math.degrees(rotor.azimuth) % 360.0, math.degrees(rotor.yaw) % 360.0
        return Finding('rotor', 'rotor', NORMAL if sure > 0.9 else UNKNOWN, angle, unit='度', confidence=sure, position=tuple(rotor.hub), detail=(rotor.yaw, rotor.azimuth, sure),
                       text=f'机头朝 {yaw:.1f} 度，叶片 {self.site.blades[0]} 停在 {angle:.1f} 度' if sure > 0.9 else '没有认出来叶片停在哪里',
                       picture=blade.draw_rotor(self.site, frame, rotor))

    def blade_finding(self, scan, f):
        crack = f['kind'] == 'crack'
        return Finding(f'{f["blade"]}-{f["r"]:.1f}', 'blade', f['level'], 100.0 * f['length'] if crack else f['area'], unit='cm' if crack else 'cm2', text=f['text'],
                       confidence=f['confidence'], position=tuple(f['position']), picture=scan.picture(f), kind=f['kind'], detail=blade.pack(f))

    # ---------- 台风后的馈线 ----------
    @staticmethod
    def feeder_finding(scan, f):
        value, unit = {'wires': (f.get('count', 0.0), '根'), 'tree': (f.get('at', 0.0), 'm'), 'sheet': (f.get('at', 0.0), 'm')}.get(f['kind'], (f.get('lean', 0.0), '度'))
        return Finding(f['item'], 'feeder', f['level'], value, unit=unit, text=f['text'], confidence=f['chance'], position=tuple(f['position']), picture=scan.picture(f), kind=f['kind'], detail=feeder.pack(f))

    def close_feeder(self, frames, item, state=()):
        """抵近看一基杆或者一档。看到了、没有问题的也要有一条，说明看过了。state 是这一档两头的杆梢各偏了多少，六个数，没有歪就空着"""
        scan = self.start_scan('feeder', [item])
        if item in self.site.spans and len(state) >= 6:
            scan.shift(item, state)
        for f in frames:
            scan.add(f)
        found = scan.close(item)
        if not found:
            return [Finding(item, 'feeder', UNKNOWN, text='没有拍到', confidence=0.0)]
        return [self.feeder_finding(scan, f) for f in found]

    # ---------- 人员 ----------
    def crowd(self, image):
        """图上的人在哪里。测温、找人都要用，同一张图只找一次"""
        if self.people is None:
            self.people = person.PersonDetector(self.model('yolox_nano.onnx'), size=self.rules('storage')['people'] if self.site.kind == 'storage' else 416)
        for known, boxes in self.crowds:
            if known is image:
                return boxes
        self.crowds = [*self.crowds[-3:], (image, self.people.find(image))]
        return self.crowds[-1][1]

    def person(self, frames):
        """看到几个人，每个人大概在哪里。position 是最近的那一个，detail 是每个人的 x、y"""
        best, picture = [], None
        for f in frames:
            found = []
            for box in self.crowd(f.color):
                x, y = person.locate(f.camera, box)
                if self.bushing(f.camera, box) or person.too_tall(f.camera, box, (x, y)) or not self.warm(f, box, (x, y)):
                    continue        # 不热的不是真人
                found.append((x, y, box))
            if picture is None or len(found) > len(best):
                best, picture = found, f.color.copy()
                for x, y, box in found:
                    cv2.rectangle(picture, (int(box[0]), int(box[1])), (int(box[2]), int(box[3])), (0, 0, 255), 2)
        if not best:
            return Finding('', 'person', NORMAL, 0.0, unit='人', text='没有人', picture=picture)
        t = frames[-1].camera.t
        best.sort(key=lambda k: np.hypot(k[0] - t[0], k[1] - t[1]))
        places = '，'.join(f'({x:.1f}, {y:.1f})' for x, y, _ in best)
        return Finding('', 'person', NOTICE, float(len(best)), unit='人', text=f'有 {len(best)} 个人，大约在 {places}',
                       confidence=max(b[4] for _, _, b in best), position=(best[0][0], best[0][1], 0.0), picture=picture, detail=tuple(v for x, y, _ in best for v in (x, y)))

    def warm(self, frame, box, place):
        """
            可见光图上的框，换到红外图上看热不热。人离得近，两个相机的位置差一点也不能忽略
            ---没有红外图，或者天热、人和周围差不多热，就看不出来，不能拿这个说他不是人
        """
        if frame.celsius is None or self.room_temperature(frame) > person.HOT:
            return True
        u, v = 0.5 * (box[0] + box[2]), 0.5 * (box[1] + box[3])
        ray = frame.camera.ray(u, v)
        distance = np.hypot(place[0] - frame.camera.t[0], place[1] - frame.camera.t[1]) / max(1e-6, np.hypot(ray[0], ray[1]))
        uv, depth = frame.thermal_camera.project([frame.camera.t + ray * distance])
        if depth[0] <= 0.1:
            return False
        k = frame.thermal_camera.fx / frame.camera.fx
        w, h = 0.35 * (box[2] - box[0]) * k, 0.4 * (box[3] - box[1]) * k
        area = [uv[0, 0] - w, uv[0, 1] - h, uv[0, 0] + w, uv[0, 1] + h]
        return person.is_warm(frame.celsius, area, self.room_temperature(frame))


def thumbnail(picture, side=160, quality=60):
    """缩小、压缩成 jpg，返回字节"""
    k = min(1.0, side / max(picture.shape[:2]))
    small = cv2.resize(picture, None, fx=k, fy=k, interpolation=cv2.INTER_AREA) if k < 1.0 else picture
    ok, data = cv2.imencode('.jpg', small, [cv2.IMWRITE_JPEG_QUALITY, quality])
    return data.tobytes() if ok else b''
