import math
from dataclasses import dataclass

import numpy as np

from uav_sites.site import WorldMap, read_pads

# 绕着叶片转一圈，从哪几个方向看：0 度在机头这一边，90 度在叶片转动时要去的那一边
# 叶片顺桨以后前缘朝着机头前方，90 度那边是背风面（吸力面），270 度那边是迎风面（压力面）
# 从四个斜角各看一遍，前缘、后缘、两个面就都看到了；云台只要能从朝下 90 度转到朝上 45 度
VIEWS = (135.0, 45.0, 315.0, 225.0)
VIEW_NAMES = {135: '后缘、背风面', 45: '前缘、背风面', 315: '前缘、迎风面', 225: '后缘、迎风面'}


def view_name(view):
    """从这个方向看到的是哪两面"""
    return VIEW_NAMES[min(VIEW_NAMES, key=lambda v: abs(math.remainder(v - view, 360.0)))]


def unit(v):
    return v / np.linalg.norm(v)


def longest(free):
    """最长的一段连续的 True：[first, last)"""
    best, start = (0, 0), None
    for i, ok in enumerate([*free, False]):
        if ok and start is None:
            start = i
        elif not ok and start is not None:
            if i - start > best[1] - best[0]:
                best = (start, i)
            start = None
    return best


@dataclass
class Leg:
    """沿叶片飞的一段。start、end 是离轮毂中心多远，start 是 None 就是这一段过不去"""
    blade: str
    view: float         # 从哪个方向看，度
    distance: float
    start: float
    end: float
    via: list           # 从上一段过来时路过的点
    yaw: float
    pitch: float        # 云台往下多少 rad
    missed: list        # 没有看到的：[(从, 到)]，离轮毂中心多远


class Rotor:
    """
        停下来的叶轮：机头朝哪边、叶片停在哪个角度定了，每片叶片在哪里就定了
        ---yaw 是机头的朝向 rad；azimuth 是第一片叶片停在哪里 rad，站在机头前面看，从正上方顺时针转
        ---offsets 是沿着叶片看过以后量出来的偏差，见 blade_offset：叶片 -> 四个数
    """

    def __init__(self, site, yaw, azimuth, offsets=None):
        self.site = site
        self.offsets = dict(offsets or {})
        self.lines = {}
        self.yaw, self.azimuth = float(yaw), float(azimuth)
        t = site.tilt
        self.n = np.array([math.cos(t) * math.cos(yaw), math.cos(t) * math.sin(yaw), math.sin(t)])     # 主轴，朝前
        self.w = unit(np.array([0.0, 0.0, 1.0]) - self.n * self.n[2])
        self.q = np.cross(-self.n, self.w)                                                              # 站在前面看，右手边
        self.hub = np.array([*site.position, site.hub_height]) + site.overhang * self.n

    def angle(self, blade):
        return self.azimuth + 2.0 * math.pi * site_index(self.site, blade) / 3.0

    def line(self, blade):
        """叶片的中心线：(从哪里开始, 往哪边 b, 机头前方 n, 转动时往哪边走 s)，三个方向互相垂直"""
        if blade not in self.lines:
            a, o, n = self.angle(blade), self.hub, self.n
            b, s = math.cos(a) * self.w + math.sin(a) * self.q, -math.sin(a) * self.w + math.cos(a) * self.q
            if blade in self.offsets:
                front, side, front_slope, side_slope = self.offsets[blade]
                half = 0.5 * self.site.radius
                middle = o + half * b + front * n + side * s
                b = unit(b + front_slope * n + side_slope * s)
                n = unit(n - (n @ b) * b)
                o, s = middle - half * b, np.cross(b, n)
            self.lines[blade] = (o, b, n, s)
        return self.lines[blade]

    def axes(self, blade):
        """叶片的方向 b，和转动时往哪边走 s"""
        _, b, _, s = self.line(blade)
        return b, s

    def at(self, blade, r, view=0.0, distance=0.0, side=0.0):
        """离轮毂中心 r 远的那一段叶片，从 view（度）那个方向、隔 distance 远的一点。side 是再往画面右边挪多少"""
        o, b, n, s = self.line(blade)
        v = math.radians(view)
        return o + r * b + distance * (math.cos(v) * n + math.sin(v) * s) + side * (math.sin(v) * n - math.cos(v) * s)

    def local(self, blade, p):
        """空间里的一点换成叶片上的：(离轮毂中心多远, 往机头前方多少, 往转动方向多少)"""
        o, b, n, s = self.line(blade)
        d = np.asarray(p, float) - o
        return float(d @ b), float(d @ n), float(d @ s)

    def place(self, blade, local):
        """local 反过来"""
        o, b, n, s = self.line(blade)
        return o + local[0] * b + local[1] * n + local[2] * s

    def chordwise(self, blade, p):
        """离前缘多远，弦长的几分之几"""
        r, front, along = self.local(blade, p)
        chord, _, ec, _ = self.frame(blade, r)
        _, _, n, s = self.line(blade)
        return self.site.profile(r, 4)[2] - float((front * n + along * s) @ ec) / chord

    def look(self, blade, view):
        """从 view 方向正对着叶片：机头朝哪边，云台往下多少 rad"""
        d = self.at(blade, 0.0, view, 1.0) - self.at(blade, 0.0)
        return math.atan2(-d[1], -d[0]), math.asin(max(-1.0, min(1.0, d[2])))

    def frame(self, blade, r):
        """r 处的翼型：弦长、相对厚度，弦的方向（朝前缘），厚度的方向（朝背风面）"""
        chord, thickness, twist = self.site.section(r)
        _, _, n, s = self.line(blade)
        p = self.site.feather + twist
        return chord, thickness, math.cos(p) * s + math.sin(p) * n, math.sin(p) * s - math.cos(p) * n

    def outline(self, blade, r, points=24):
        """r 处的一圈，(points, 3)。从后缘经过背风面到前缘，再经过迎风面回来"""
        chord, thickness, ec, et = self.frame(blade, r)
        x, y, pivot = self.site.profile(r, points)
        return self.at(blade, r) + chord * ((pivot - x)[:, None] * ec + y[:, None] * et)


def site_index(site, blade):
    return site.blades.index(blade)


def blade_offset(marks, view):
    """
        从几个方向沿着叶片看过以后，叶片真正在哪里就准了：停机角度只看了一眼，叶尖会差半米，沿着叶片一路对边能准到几厘米
        ---marks 是每一趟量出来的 (从哪个方向看的 度, 叶片中间那一点在画面上偏了多少 m, 沿着叶片每走 1 m 再偏多少)
        ---一趟只知道横着偏多少，前后偏多少要换个方向才知道。返回 Rotor 要的四个数；view 那个方向上还说不准就返回 None
    """
    def across(v):
        return np.array([math.sin(math.radians(v)), -math.cos(math.radians(v))])       # 画面往右，用 n、s 表示
    if not marks:
        return None
    a = np.array([across(m[0]) for m in marks])
    inverse = np.linalg.inv(a.T @ a + 0.02 * np.eye(2))
    if across(view) @ inverse @ across(view) > 2.0:
        return None
    middle, slope = [inverse @ a.T @ np.array([m[k] for m in marks]) for k in (1, 2)]
    return tuple(float(v) for v in (*middle, *slope))


class TurbineSite:
    """
        一台停着的风机：塔筒、机舱、三片叶片
        ---叶片停在哪个角度，事先只有风机自己报的大概数，要到正面看一眼才准，所以很多函数都要一个 Rotor
        ---还没有看之前，map() 把叶轮扫过的那一整片都当成障碍物
    """

    kind = 'turbine'
    indoor = False
    camera = {'gimbal': True, 'front_fov': 0.5}         # 前面的相机装在云台上，用长一点的镜头

    def __init__(self, data):
        self.name = data['name']
        self.data = data
        tower, hub, nacelle, blade = data['tower'], data['hub'], data['nacelle'], data['blade']
        self.position = [float(v) for v in tower['position']]
        self.tower_height = float(tower['height'])
        self.tower_radius = [0.5 * float(tower['bottom']), 0.5 * float(tower['top'])]
        self.hub_height = float(hub['height'])
        self.overhang = float(hub['overhang'])          # 轮毂中心在塔筒中心线前面多远
        self.hub_radius = float(hub['radius'])
        self.tilt = math.radians(float(hub.get('tilt', 0.0)))
        self.nacelle = [float(v) for v in nacelle['size']]
        self.blades = list(blade['names'])
        self.radius = float(blade['radius'])            # 轮毂中心到叶尖
        self.root = float(blade['root'])                # 轮毂中心到叶根
        self.feather = math.radians(float(blade['feather']))
        self.sections = np.array(blade['sections'], float)
        self.marks = [(m['name'], float(m['r']), float(m['x']), *[float(v) for v in m['size']]) for m in blade.get('marks', [])]    # 本来就有的编号、接闪器
        self.scada = {k: math.radians(float(v)) for k, v in data['scada'].items()}
        self.distance = float(data['distance'])
        self.closeup = float(data['closeup'])
        self.observe = float(data['observe'])
        self.keep = {k: float(v) for k, v in data['keep'].items()}
        self.pads = read_pads(data)

    # ---------- 叶片 ----------
    def section(self, r):
        """离轮毂中心 r 远：弦长 m、相对厚度、扭角 rad"""
        s = self.sections
        return tuple(float(np.interp(r, s[:, 0], s[:, k])) * (math.pi / 180.0 if k == 3 else 1.0) for k in (1, 2, 3))

    def profile(self, r, points):
        """翼型的形状，弦长为 1，x 从前缘 0 到后缘 1：(x, y, 变桨轴在弦上哪里)。叶根是圆的，往外慢慢变成翼型"""
        _, thickness, _ = self.section(r)
        round_part = min(1.0, max(0.0, (thickness - 0.4) / 0.6))
        t = np.arange(points) / points * 2.0 * math.pi          # 0 在后缘，pi 在前缘
        x = 0.5 * (1.0 + np.cos(t))
        wing = 5.0 * thickness * (0.2969 * np.sqrt(x) - 0.1260 * x - 0.3516 * x ** 2 + 0.2843 * x ** 3 - 0.1036 * x ** 4)
        circle = 0.5 * np.sin(t) * np.sign(np.sin(t))
        y = (round_part * circle + (1.0 - round_part) * wing) * np.where(t < math.pi, 1.0, -1.0)
        return x, y, 0.30 + 0.20 * round_part

    def rotor(self, yaw=None, azimuth=None, offsets=None):
        """不给角度就用风机自己报的大概数"""
        return Rotor(self, self.scada['yaw'] if yaw is None else yaw, self.scada['azimuth'] if azimuth is None else azimuth, offsets)

    def titles(self):
        out = {'rotor': '叶轮', 'tower': '塔筒'}
        out.update({b: f'叶片 {b}' for b in self.blades})
        return out

    # ---------- 怎么飞 ----------
    def observe_point(self):
        """到机头正前方看叶片停在哪里：站在哪里，朝哪边"""
        rotor = self.rotor()
        p = rotor.hub + self.observe * np.array([math.cos(rotor.yaw), math.sin(rotor.yaw), 0.0])
        return [float(v) for v in p], math.remainder(rotor.yaw + math.pi, 2.0 * math.pi)

    def reach(self):
        """沿叶片飞的时候从哪里到哪里：离轮毂中心多远"""
        return self.root + 2.2, self.radius - 0.3

    def legs(self, rotor, blade, world, clear=0.85):
        """
            看完一片叶片要飞的四段，每段沿着叶片走，相机一直正对着它
            ---从叶尖开始，来回两趟；换方向时绕着叶片转 90 度
            ---叶片朝下时塔筒就在它后面，正后方过不去：换个方向、离远一点再试，还是过不去的那一截就不看，记在 missed 里
               停成“一片朝正下方”时四面都看得到，偏十来度也可以
        """
        low, high = self.reach()
        rs = np.arange(low, high + 0.9, 0.5)            # 飞过叶尖一点：看到了叶尖，才知道沿着叶片偏了多少
        out = []
        for i, nominal in enumerate(VIEWS):
            best = None
            for shift, extra in self.tries(nominal):
                view, distance = nominal + shift, self.distance + extra
                free = np.array([world.margin(rotor.at(blade, r, view, distance)) > clear for r in rs])
                first, last = longest(free)
                if best is None or last - first > best[0] + 2:      # 多看到 1 m 以上才值得换
                    best = (last - first, view, distance, first, last)
                if last - first == len(rs):
                    break
            count, view, distance, first, last = best
            if count < 4:
                out.append(Leg(blade, nominal, distance, None, None, [], 0.0, 0.0, [(low, high)]))
                continue
            r0, r1 = float(rs[first]), float(rs[last - 1])
            missed = [(a, b) for a, b in ((low, r0), (r1, high)) if b - a > 0.6]
            if i % 2 == 0:
                r0, r1 = r1, r0
            via = []
            if i and out[-1].start is not None:         # 从上一段的末尾绕过来，路上碰得到东西的点不要，交给绕路的去找
                before = out[-1]
                turn = math.remainder(view - before.view, 360.0)
                for k in (1.0 / 3.0, 2.0 / 3.0):
                    p = rotor.at(blade, before.end + (r0 - before.end) * k, before.view + turn * k, max(distance, before.distance))
                    if world.margin(p) > clear:
                        via.append(p)
            yaw, pitch = rotor.look(blade, view)
            out.append(Leg(blade, view, distance, r0, r1, via, yaw, pitch, missed))
        return out

    @staticmethod
    def tries(view):
        """正对着看不过去时依次换成什么：(转多少度, 离远多少)"""
        toward_side = -1.0 if view < 180.0 else 1.0         # 往侧面转，离塔筒远一点
        behind = 90.0 < view < 270.0
        return [(toward_side * d, e) for d, e in ((0.0, 0.0), (10.0, 0.0), (20.0, 0.0), (20.0, 1.0), (30.0, 1.0), (35.0, 2.0))] if behind else [(0.0, 0.0)]

    def view_of(self, rotor, blade, r, view, distance, side=0.0):
        """抵近看叶片上的一处。side 是这一处在画面上偏离叶片中心线多少，跟着挪过去；最多挪 0.9 m，中心线还要留在画面里"""
        yaw, pitch = rotor.look(blade, view)
        return [float(v) for v in rotor.at(blade, r, view, distance, max(-0.9, min(0.9, side)))], yaw, pitch

    def tower_behind(self, eye, point, gap):
        """从 eye 看叶片上的 point，塔筒是不是正好在它后面（视线离塔筒的表面不到 gap 米）。颜色一样，叶片的边就看不清了"""
        a, d = np.asarray(eye, float), np.asarray(point, float) - np.asarray(eye, float)
        flat = d[:2] / max(1e-6, np.linalg.norm(d[:2]))
        to = np.array(self.position) - a[:2]
        ahead = float(to @ flat)
        z = a[2] + d[2] * ahead / max(1e-6, np.linalg.norm(d[:2]))
        off = abs(float(to[0] * flat[1] - to[1] * flat[0]))
        return ahead > np.linalg.norm(d[:2]) and z < self.tower_height + self.nacelle[2] and off < self.tower_radius[0] + gap

    def fleet_params(self):
        return {'spacing': 6.0, 'height': self.hub_height, 'shift_speed': 2.5}

    # ---------- 障碍物 ----------
    def map(self, rotor=None):
        m = WorldMap(indoor=False, weave=True, fence=self.data['fence'])
        x, y = self.position
        n = 6
        for i in range(n):      # 塔筒上细下粗，分几段
            z0, z1 = self.tower_height * i / n, self.tower_height * (i + 1) / n
            r = self.tower_radius[0] + (self.tower_radius[1] - self.tower_radius[0]) * i / n
            m.capsule([x, y, z0], [x, y, z1], r, self.keep['tower'], f'塔筒 {i + 1}')
        known = rotor is not None
        rotor = rotor or self.rotor()
        length, width, height = self.nacelle
        back = np.array([*self.position, self.hub_height]) - (0.5 * length - self.overhang + self.hub_radius) * rotor.n
        m.box(back, [0.5 * length, 0.5 * width, 0.5 * height], rotor.yaw, self.keep['tower'], '机舱')
        m.capsule(rotor.hub, rotor.hub - 1.5 * rotor.n, self.hub_radius, self.keep['tower'], '轮毂')
        if not known:           # 不知道叶片停在哪里：转一圈扫过的都不许进
            m.box(rotor.hub, [2.5, self.radius, self.radius], rotor.yaw, self.keep['blade'], '叶轮扫过的范围')
            return m
        cuts = [self.root, 0.35 * self.radius, 0.65 * self.radius, self.radius]
        for b in self.blades:
            for i, (r0, r1) in enumerate(zip(cuts, cuts[1:])):
                m.capsule(rotor.at(b, r0), rotor.at(b, r1), 0.5 * max(self.section(r)[0] for r in np.linspace(r0, r1, 8)), self.keep['blade'], f'叶片 {b} {i + 1}')
        return m
