import math
import os
import time
from dataclasses import dataclass, field

import cv2
import numpy as np
import yaml

from uav_perception import blade, insulator, person, solar, thermal
from uav_perception.panel import PanelReader
from uav_perception.thermal import CRITICAL, NORMAL, NOTICE, SERIOUS, UNKNOWN
from uav_sites.panels import PANELS, describe, differences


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
    kind: str = ''                   # 哪一种问题：光伏、叶片用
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
        self.strings = None
        self.modules = None
        self.surface = None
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
                out.append(self.person(frames))
                continue
            if task == 'module':
                out += self.close_modules(frames, items)
                continue
            if task == 'rotor':
                out.append(self.rotor(frames))
                continue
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
    def temperature(self, frames, item):
        """这台设备最热的地方多少度。看线夹还是看柜面，由站点决定"""
        line = hasattr(self.site, 'string')
        values = []
        for f in frames:
            if f.celsius is None:
                continue
            if line:
                x, y, z = self.site.string(item).bottom
                points, margin = [[x, y, z - 0.12], [x, y, z + 0.08]], 0.32 * f.thermal_camera.fx / max(1.0, float(np.linalg.norm(f.thermal_camera.t - [x, y, z])))
            else:
                c = self.site.cabinet(item)
                w = 0.47 * c.size[0]
                points, margin = [c.on_front(sx, sz) for sx in (-w, w) for sz in (0.05, c.size[2] - 0.03)], 0.0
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
            return Finding(item, 'temperature', UNKNOWN, unit='度', text='没有拍到', confidence=0.0)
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

    # ---------- 边飞边看 ----------
    def start_scan(self, task, items, state=(), close=False):
        """返回一个能 add(frame) 的东西，看完交给 finish_scan。close 是抵近看叶片，判据松一点"""
        if task == 'module':
            if self.modules is None:
                self.modules = solar.ModuleNet(self.model('solar.onnx'))
            return solar.SolarScan(self.site, self.rules('solar'), self.modules, items)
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

    # ---------- 人员 ----------
    def person(self, frames):
        """看到几个人，每个人大概在哪里。position 是最近的那一个"""
        if self.people is None:
            self.people = person.PersonDetector(self.model('yolox_nano.onnx'))
        best, picture = [], None
        for f in frames:
            found = []
            for box in self.people.find(f.color):
                x, y = person.locate(f.camera, box)
                if f.celsius is not None and not self.warm(f, box, (x, y)):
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
                       confidence=max(b[4] for _, _, b in best), position=(best[0][0], best[0][1], 0.0), picture=picture)

    def warm(self, frame, box, place):
        """可见光图上的框，换到红外图上看热不热。人离得近，两个相机的位置差一点也不能忽略"""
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
