import cv2
import numpy as np

from uav_simu import shapes
from uav_simu.world_maker import WorldMaker, box, collision, cylinder, mesh, paint, static_model, visual

"""
    光伏方阵的场景。支架、组件按站点配置现算；缺陷按 config/solar_farm_scene.yaml 放
    ---发热的地方只有热像仪看得到；鸟粪、草、碎玻璃两种相机都看得到
"""


class SolarWorld(WorldMaker):
    camera_pose = '-8 -44 20 0 0.42 0.72'

    def build(self):
        site, scene = self.site, self.scene
        self.sky = scene.get('sky', self.sky)
        self.normal = float(scene['module'])
        self.add_ground([1, 1, 1], 18.0, self.save_image('soil.png', self.grass(scene.get('ground', [0.52, 0.45, 0.33]))), heat=float(scene['soil']))
        look = {
            'modules': (mesh(self.save_mesh('modules.obj', shapes.modules_mesh(site))), paint([1, 1, 1], 0.35, self.save_image('module.png', module_picture(site.cells))), self.normal),
            'frames': (mesh(self.save_mesh('frames.obj', shapes.frames_mesh(site))), paint([0.78, 0.80, 0.82], 0.5), float(scene['frame'])),
            'support': (mesh(self.save_mesh('support.obj', shapes.support_mesh(site))), paint([0.62, 0.64, 0.66], 0.3), float(scene['ambient']) + 6.0)}
        rng = np.random.default_rng(11)
        for t in site.tables:
            parts = [visual(k, [0] * 6, shape, color, heat=heat) for k, (shape, color, heat) in look.items()]
            parts.append(collision('board', [0.5 * site.table_width, 0.5 * site.slope, -0.05, 0, 0, 0], box([site.table_width, site.slope, 0.09])))
            for name, fault in scene.get('faults', {}).items():
                if (name if fault['kind'] == 'string' else site.modules[name].table).startswith(t.id):
                    parts += self.fault(name, fault, rng)
            self.models.append(static_model(f'table_{t.id}', parts, [*t.corner, site.tilt, 0, 0]))
        for i, b in enumerate(site.data.get('boxes', [])):
            x, y, z = [float(v) for v in b['size']]
            self.models.append(static_model(f'box_{i + 1}', [
                visual('body', [0, 0, 0.5 * z, 0, 0, 0], box([x, y, z]), paint([0.33, 0.45, 0.36], 0.2), heat=float(scene['ambient']) + 9.0),
                visual('roof', [0, 0, z + 0.06, 0, 0, 0], box([x + 0.3, y + 0.3, 0.12]), paint([0.70, 0.71, 0.70], 0.2), heat=float(scene['ambient']) + 14.0),
                collision('body', [0, 0, 0.5 * z, 0, 0, 0], box([x, y, z]))], [float(b['position'][0]), float(b['position'][1]), 0, 0, 0, 0]))
        # 汇流箱，只是样子
        self.models.append(static_model('combiners', [
            visual(f'combiner_{t.id}', [t.corner[0] - 0.5, t.corner[1] + 3.2, 0.9, 0, 0, 0], box([0.25, 0.6, 0.8]), paint([0.82, 0.83, 0.82], 0.2), heat=float(scene['ambient']) + 10.0)
            + visual(f'post_{t.id}', [t.corner[0] - 0.5, t.corner[1] + 3.2, 0.25, 0, 0, 0], cylinder(0.04, 0.5), paint([0.5, 0.5, 0.5])) for t in site.tables if t.number == 1]))
        self.truth.update(irradiance=float(scene['irradiance']), module=self.normal, faults=scene.get('faults', {}))

    # ---------- 缺陷 ----------
    def warm(self, name, area, rise, z=0.007):
        """板面上一块只有热像仪看得到的地方，area 是 u0, v0, u1, v1"""
        u0, v0, u1, v1 = area
        return visual(name, [0.5 * (u0 + u1), 0.5 * (v0 + v1), z, 0, 0, 0], mesh(self.quad, [u1 - u0, v1 - v0, 1]), paint([0.1, 0.1, 0.2]),
                      heat=self.normal + rise, shadows=False, only_heat=True)

    def fault(self, name, fault, rng):
        site, kind, key = self.site, fault['kind'], name.replace('-', '_')
        edge = 0.034
        if kind == 'string':
            upper = 1 if name.endswith('U') else 0
            out = []
            for c in range(site.columns):
                u0, v0, u1, v1 = site.cell_box(c, upper)
                out.append(self.warm(f'{key}_{c}', (u0 + edge, v0 + edge, u1 - edge, v1 - edge), float(fault['rise'])))
            return out
        m = site.modules[name]
        u0, v0, u1, v1 = site.cell_box(m.column, m.upper)
        a0, b0, a1, b1 = u0 + edge, v0 + edge, u1 - edge, v1 - edge
        wide, tall = (a1 - a0) / site.cells[0], (b1 - b0) / site.cells[1]

        def cell(i, j, rise, tag):
            """一片电池：中间最热，旁边跟着热一点"""
            x, y = a0 + i * wide, b0 + j * tall
            around = (max(a0, x - 0.4 * wide), max(b0, y - 0.8 * tall), min(a1, x + 1.4 * wide), min(b1, y + 1.8 * tall))
            return [self.warm(f'{key}_{tag}_around', around, 0.35 * rise, 0.008), self.warm(f'{key}_{tag}', (x, y, x + wide, y + tall), rise, 0.010)]

        def blob(tag, center, size, color, heat, z):
            path = self.save_mesh(f'{key}_{tag}.obj', shapes.blob_mesh(center, size, z, rng))
            return visual(f'{key}_{tag}', [0] * 6, mesh(path), paint(color, 0.05), heat=heat, shadows=False)

        rise = float(fault.get('rise', 0.0))
        if kind == 'hot':
            return [v for k, (i, j, r) in enumerate(fault['cells']) for v in cell(int(i), int(j), float(r), f'cell{k}')]
        if kind == 'module':
            return [self.warm(key, (a0, b0, a1, b1), rise)]
        if kind == 'diode':
            third = (a1 - a0) / 3.0
            return [self.warm(f'{key}_{k}', (a0 + (k - 1) * third, b0, a0 + k * third, b1), rise) for k in fault['parts']]
        if kind == 'dirt':
            x, y = u0 + float(fault['at'][0]), v0 + float(fault['at'][1])
            size = [float(v) for v in fault['size']]
            i, j = int((x - a0) / wide), int((y - b0) / tall)
            out = cell(i, j, rise, 'under')
            out.append(blob('dirt', (x, y), size, [0.88, 0.87, 0.80], self.normal + rise, 0.014))
            for k in range(4):
                p = (x + rng.uniform(-0.25, 0.25), y + rng.uniform(-0.3, 0.3))
                out.append(blob(f'drop{k}', p, (0.05, 0.06), [0.88, 0.87, 0.80], self.normal, 0.014))
            return out
        if kind == 'weeds':
            out = [v for k, i in enumerate((1, 3, 4)) for v in cell(i, 1 + k % 2, rise * (0.7 + 0.15 * k), f'cell{k}')]
            for k in range(16):
                p, tall_ = (rng.uniform(a0 - 0.1, a1 + 0.1), rng.uniform(v0 - 0.10, v0 + 0.05)), rng.uniform(0.25, 0.55)
                out.append(blob(f'leaf{k}', (p[0], p[1] + 0.3 * tall_), (0.07, tall_), [0.20, 0.42 + rng.uniform(-0.06, 0.08), 0.14], float(self.scene['ambient']) + 3.0, 0.02 + 0.002 * k))
            return out
        if kind == 'crack':
            path = self.save_mesh(f'{key}.obj', shapes.crack_mesh((u0, v0, u1, v1), 0.012, rng))
            out = [visual(key, [0] * 6, mesh(path), paint([0.86, 0.88, 0.90], 0.3), heat=self.normal + 0.5 * rise, shadows=False),
                   self.warm(f'{key}_all', (a0, b0, a1, b1), 0.45 * rise)]
            for k in range(7):
                out += cell(int(rng.integers(0, site.cells[0])), int(rng.integers(3, site.cells[1] - 3)), rise * rng.uniform(0.8, 1.4), f'cell{k}')[1:]
            return out
        raise ValueError(f'不认识的缺陷 {kind}')


def module_picture(cells, size=(288, 576)):
    """一块组件：深蓝的电池片，细细的主栅线，中间一条是汇流带"""
    width, height = size
    across, down = cells
    picture = np.full((height, width, 3), (208, 206, 202), np.uint8)        # 片和片之间露出来的背板
    rng = np.random.default_rng(3)
    edge, middle = 9, 6
    w, h = (width - 2 * edge) / across, (height - 2 * edge - middle) / down
    for j in range(down):
        shift = middle if j >= down // 2 else 0
        for i in range(across):
            x0, y0 = edge + i * w, edge + shift + j * h
            color = np.array([66.0, 37.0, 24.0]) * rng.uniform(0.94, 1.06)
            cv2.rectangle(picture, (int(x0 + 1), int(y0 + 1)), (int(x0 + w - 1), int(y0 + h - 1)), tuple(color), -1)
            for k in range(1, 5):
                x = int(x0 + k * w / 5)
                cv2.line(picture, (x, int(y0 + 1)), (x, int(y0 + h - 1)), (112, 92, 82), 1)
    return picture
