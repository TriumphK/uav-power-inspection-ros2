import math

import cv2
import numpy as np

from uav_simu import shapes
from uav_simu.world_maker import WorldMaker, box, collision, cylinder, mesh, paint, static_model, visual

"""
    停着的风机。叶片、塔筒按站点配置现算，机头朝向和叶片停在哪里按 config/wind_turbine_scene.yaml
    ---叶片上的缺陷画在贴图上，一片叶片一张
"""

LONG, AROUND = 6144, 1024           # 叶片贴图：沿叶片、绕一圈各多少像素


class TurbineWorld(WorldMaker):
    camera_pose = '-6 -62 46 0 0.02 0.70'

    def build(self):
        site, scene = self.site, self.scene
        self.sky = scene.get('sky', self.sky)
        self.add_ground([1, 1, 1], 30.0, self.save_image('grass.png', self.grass(scene.get('ground', [0.38, 0.42, 0.26]))))
        self.add_trees()
        yaw, azimuth = math.radians(float(scene['yaw'])), math.radians(float(scene['azimuth']))
        rotor = site.rotor(yaw, azimuth)
        white = paint([0.90, 0.91, 0.92], 0.25)
        parts = [visual('body', [0] * 6, mesh(self.save_mesh('turbine.obj', shapes.solid_mesh(site, rotor))), white),
                 visual('base', [*site.position, 0.15, 0, 0, 0], cylinder(site.tower_radius[0] + 1.2, 0.3), paint([0.62, 0.62, 0.60])),
                 collision('tower', [*site.position, 0.5 * site.tower_height, 0, 0, 0], cylinder(site.tower_radius[0], site.tower_height))]
        length, width, height = site.nacelle
        back = rotor.hub - (0.5 * length + site.hub_radius) * rotor.n
        parts.append(collision('nacelle', [*back, 0, -site.tilt, yaw], box([length + 2.0 * site.hub_radius, width, height])))
        self.models.append(static_model('turbine', parts))
        self.truth.update(yaw=float(scene['yaw']), azimuth=float(scene['azimuth']), blades={})
        for k, name in enumerate(site.blades):
            picture, truth = blade_picture(site, name, scene.get('blades', {}).get(name, []), 20 + k)
            path = self.save_image(f'blade_{name}.png', picture)
            parts = [visual('blade', [0] * 6, mesh(self.save_mesh(f'blade_{name}.obj', shapes.blade_mesh(site, rotor, name))), paint([1, 1, 1], 0.2, path))]
            for i, (r0, r1) in enumerate(((site.root, 13.0), (13.0, 25.0), (25.0, site.radius))):
                a, b = rotor.at(name, r0), rotor.at(name, r1)
                d = b - a
                parts.append(collision(f'part_{i}', [*(0.5 * (a + b)), 0, math.acos(d[2] / np.linalg.norm(d)), math.atan2(d[1], d[0])],
                                       cylinder(0.3 * site.section(0.5 * (r0 + r1))[0], np.linalg.norm(d))))
            self.models.append(static_model(f'blade_{name}', parts))
            self.truth['blades'][name] = truth


def around(site, r, points=400):
    """r 处绕一圈的弧长：(从后缘起的弧长 m, x 弦向位置)"""
    chord = site.section(r)[0]
    x, y, _ = site.profile(r, points)
    x, y = np.append(x, x[0]) * chord, np.append(y, y[0]) * chord
    return np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(x), np.diff(y)))]), x / chord


def place(site, r, at, x=0.4):
    """缺陷的中心在绕一圈的哪里：(弧长 m, 一圈多长 m)"""
    s, where = around(site, r)
    half = len(where) // 2
    if at == 'leading':
        return s[half], s[-1]
    if at == 'trailing':        # 贴着后缘，在背风面这一侧
        return 0.09, s[-1]
    if at == 'suction':
        return float(np.interp(x, where[half::-1], s[half::-1])), s[-1]
    return float(np.interp(x, where[half:], s[half:])), s[-1]


def noise(rng, shape, cells):
    small = rng.random((max(2, int(shape[0] / cells)) + 2, max(2, int(shape[1] / cells)) + 2)).astype(np.float32)
    return cv2.resize(small, (shape[1], shape[0]), interpolation=cv2.INTER_CUBIC)


def defect_patch(d, rng, density=250):
    """一处缺陷：颜色和不透明度，每米 density 个像素；行沿叶片，列绕着叶片。返回 (BGR, alpha, 面积 cm2)"""
    kind = d['kind']
    length = float(d['length'])
    if kind == 'crack':
        a = math.radians(float(d.get('angle', 0.0)))
        size = (length * abs(math.cos(a)) + 0.16, length * abs(math.sin(a)) + 0.16)
    else:
        size = (length * 1.3, float(d['width']) * 1.3)
    h, w = [int(math.ceil(v * density)) for v in size]
    v, u = np.mgrid[0:h, 0:w].astype(np.float32)
    y, x = (v - 0.5 * h) / density, (u - 0.5 * w) / density
    color = np.zeros((h, w, 3), np.float32)
    if kind == 'crack':
        n = 26
        t = np.linspace(-0.5, 0.5, n) * length
        off = np.cumsum(rng.normal(0.0, 0.007, n))
        off -= np.linspace(off[0], off[-1], n)
        points = np.stack([0.5 * w + density * (t * math.sin(a) + off * math.cos(a)), 0.5 * h + density * (t * math.cos(a) - off * math.sin(a))], 1)
        alpha = np.zeros((h, w), np.uint8)
        cv2.polylines(alpha, [np.round(points * 16).astype(np.int32)], False, 255, int(0.024 * density), cv2.LINE_AA, 4)
        color[:] = (52, 50, 48)
        return color, alpha.astype(np.float32) / 255.0, length * 0.024 * 1e4
    rho = np.hypot(2.0 * y / length, 2.0 * x / float(d['width']))
    rough = noise(rng, (h, w), 0.03 * density) - 0.5 + 0.6 * (noise(rng, (h, w), 0.012 * density) - 0.5)
    if kind == 'erosion':
        mask = (rho + 0.55 * rough < 1.0).astype(np.float32)
        deep = noise(rng, (h, w), 0.02 * density)[..., None]
        color[:] = np.array([96, 112, 128]) * (0.72 + 0.55 * deep) + rng.normal(0.0, 9.0, (h, w, 1))
        return color, cv2.GaussianBlur(mask, (5, 5), 0), float(mask.sum()) / density ** 2 * 1e4
    if kind == 'burn':
        core = np.clip(1.6 - 1.7 * (rho + 0.5 * rough), 0.0, 1.0)
        color[:] = np.array([34, 36, 42]) + 60.0 * np.clip(rho, 0, 1)[..., None] * np.array([0.6, 0.9, 1.3])
        return color, core, float((core > 0.4).sum()) / density ** 2 * 1e4
    if kind == 'oil':
        streak = cv2.resize(noise(rng, (max(4, h // 14), w), 0.04 * density), (w, h), interpolation=cv2.INTER_LINEAR)
        alpha = np.clip(1.25 - rho ** 2 + 0.9 * (streak - 0.5), 0.0, 1.0) * 0.72
        color[:] = (38, 62, 88)
        return color, alpha, float((alpha > 0.35).sum()) / density ** 2 * 1e4
    raise ValueError(f'不认识的缺陷 {kind}')


def blade_picture(site, name, defects, seed):
    """一片叶片的贴图，最上面一行是叶尖。返回 (图, [每处缺陷的真实情况])"""
    rng = np.random.default_rng(seed)
    span = site.radius - site.root
    down = LONG / span                                              # 沿叶片每米多少像素
    base = np.array([224.0, 228.0, 229.0])
    picture = np.ones((LONG, AROUND, 1), np.float32) * base
    picture += 5.0 * (noise(rng, (LONG, AROUND), 160) - 0.5)[..., None] + 4.0 * (noise(rng, (LONG, AROUND), 24) - 0.5)[..., None]
    picture -= 10.0 * (cv2.resize(noise(rng, (LONG // 60, AROUND), 10), (AROUND, LONG)) > 0.86).astype(np.float32)[..., None]       # 淡淡的雨痕

    def row(r):
        return (site.radius - r) * down

    def paste(r, center, color, alpha):
        """按那里的尺寸缩放以后贴上去，绕过接缝的部分接到另一边"""
        _, total = place(site, r, 'leading')
        across = AROUND / total
        h, w = max(2, int(round(alpha.shape[0] / 250.0 * down))), max(2, int(round(alpha.shape[1] / 250.0 * across)))
        color, alpha = [cv2.resize(v, (w, h), interpolation=cv2.INTER_AREA) for v in (color, alpha)]
        y0, x0 = int(round(row(r) - 0.5 * h)), int(round(center * across - 0.5 * w))
        rows = np.arange(max(0, y0), min(LONG, y0 + h))
        cols = np.arange(x0, x0 + w) % AROUND
        k = alpha[rows - y0][..., None]
        picture[np.ix_(rows, cols)] = picture[np.ix_(rows, cols)] * (1.0 - k) + color[rows - y0] * k

    # 不是缺陷的东西：红色警示带、编号、接闪器
    a, b = int(row(31.6)), int(row(30.0))
    picture[a:b] = picture[a:b] * 0.15 + np.array([46.0, 44.0, 196.0]) * 0.85
    letter = np.zeros((int(1.1 * 250), int(0.9 * 250)), np.uint8)
    cv2.putText(letter, name, (22, 245), cv2.FONT_HERSHEY_SIMPLEX, 9.0, 255, 24, cv2.LINE_AA)
    for side in ('suction', 'pressure'):
        center, _ = place(site, 9.2, side, 0.42)
        paste(9.2, center, np.full((*letter.shape, 3), (70.0, 66.0, 62.0), np.float32), letter.astype(np.float32) / 255.0)
        disc = np.zeros((40, 40), np.uint8)
        cv2.circle(disc, (20, 20), 9, 255, -1, cv2.LINE_AA)
        center, _ = place(site, 37.6, side, 0.45)
        paste(37.6, center, np.full((40, 40, 3), (150.0, 152.0, 154.0), np.float32), disc.astype(np.float32) / 255.0)

    truth = []
    for d in defects:
        center, _ = place(site, float(d['r']), d['at'], float(d.get('x', 0.4)))
        color, alpha, area = defect_patch(d, rng)
        paste(float(d['r']), center, color, alpha)
        truth.append(dict(d, area=round(area, 1)))
    return np.clip(picture, 0, 255).astype(np.uint8), truth
