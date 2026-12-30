import math
from dataclasses import dataclass

from uav_sites.site import WorldMap, read_pads

STRING_NAMES = {'D': '下', 'U': '上'}      # 一个支架上下两排组件，各是一串


@dataclass
class Table:
    """一个支架。id 例如 2-1：第 2 排，从西往东第 1 个"""
    id: str
    row: int
    number: int
    corner: list        # 低的那条边的西头


@dataclass
class Module:
    """一块组件。id 例如 2-1-U15：2-1 支架上面那一串，从西往东第 15 块"""
    id: str
    title: str
    table: str
    string: str         # 2-1-U
    column: int         # 从 0 数
    upper: int          # 0 下面一排，1 上面一排
    center: list


class SolarSite:
    """
        一片光伏方阵：支架东西向一排一排，板面朝南，倾角都一样
        ---板面上的点用 (u, v) 表示：u 从支架西头往东，v 从低的那条边沿板面往上，单位 m
        ---sweeps() 给编队扫描用：几架并排，一架看一排，相机正对着板面
    """

    kind = 'solar'
    indoor = False
    camera = {'gimbal': True, 'front_fov': 0.873}       # 前面的相机装在云台上，往下正对着板面

    def __init__(self, data):
        self.name = data['name']
        self.data = data
        m, t = data['module'], data['table']
        self.length, self.width, self.gap = float(m['length']), float(m['width']), float(m.get('gap', 0.02))
        self.power = float(m['power'])
        self.temperature_factor = float(m.get('temperature_factor', -0.0034))
        self.cells = [int(v) for v in m.get('cells', [6, 24])]      # 横着几片、竖着几片
        self.columns = int(t['columns'])
        self.tilt = math.radians(float(t['tilt']))
        self.bottom = float(t['bottom'])
        self.rows = int(data['rows'])
        self.per_row = int(data['tables'])
        self.pitch = float(data['row_pitch'])
        self.distance = float(data['distance'])
        self.closeup = float(data['closeup'])
        self.keep = float(data['keep'])
        self.table_width = self.columns * self.width + (self.columns - 1) * self.gap
        self.slope = 2.0 * self.length + self.gap
        self.up = [0.0, math.cos(self.tilt), math.sin(self.tilt)]           # 沿板面往上
        self.normal = [0.0, -math.sin(self.tilt), math.cos(self.tilt)]      # 板面朝哪边
        self.pads = read_pads(data)
        x0, y0 = [float(v) for v in data['origin']]
        self.tables = []
        for r in range(self.rows):
            for k in range(self.per_row):
                x = x0 + k * (self.table_width + float(data['table_gap']))
                self.tables.append(Table(f'{r + 1}-{k + 1}', r + 1, k + 1, [x, y0 + r * self.pitch, self.bottom]))
        self.modules = {}
        for t in self.tables:
            for upper, name in enumerate('DU'):
                for c in range(self.columns):
                    key = f'{t.id}-{name}{c + 1}'
                    u0, v0, u1, v1 = self.cell_box(c, upper)
                    self.modules[key] = Module(key, f'第 {t.row} 排 {t.number} 号架{STRING_NAMES[name]}串第 {c + 1} 块', t.id, f'{t.id}-{name}',
                                               c, upper, self.point(t, 0.5 * (u0 + u1), 0.5 * (v0 + v1)))

    # ---------- 板面 ----------
    def cell_box(self, column, upper):
        """一块组件在板面上的范围：u0, v0, u1, v1"""
        u, v = column * (self.width + self.gap), upper * (self.length + self.gap)
        return u, v, u + self.width, v + self.length

    def point(self, table, u, v, out=0.0):
        """板面上的一点在 map 里的位置，out 是离开板面多远"""
        c = table.corner
        return [c[0] + u, c[1] + v * self.up[1] + out * self.normal[1], c[2] + v * self.up[2] + out * self.normal[2]]

    def table(self, table_id):
        return next(t for t in self.tables if t.id == table_id)

    def string_modules(self, string_id):
        return [m for m in self.modules.values() if m.string == string_id]

    def titles(self):
        out = {f'{r + 1}': f'第 {r + 1} 排' for r in range(self.rows)}
        for t in self.tables:
            out[t.id] = f'第 {t.row} 排 {t.number} 号架'
            for name, words in STRING_NAMES.items():
                out[f'{t.id}-{name}'] = f'第 {t.row} 排 {t.number} 号架{words}串'
        out.update({k: m.title for k, m in self.modules.items()})
        return out

    # ---------- 怎么飞 ----------
    @property
    def gimbal(self):
        """机头朝北时，云台往下转多少正好对着板面 rad"""
        return math.pi / 2.0 - self.tilt

    def lane(self, row):
        """看第几排时飞在哪条线上：y、z"""
        t = self.table(f'{row}-1')
        p = self.point(t, 0.0, 0.5 * self.slope, self.distance)
        return p[1], p[2]

    def ends(self, margin=5.0):
        """一排的西头、东头再往外多飞一点"""
        first, last = self.tables[0], self.tables[self.per_row - 1]
        return first.corner[0] - margin, last.corner[0] + self.table_width + margin

    def sweeps(self, uavs):
        """
            几架并排扫几趟：[(编队中心的 y、z, 从哪个 x 到哪个 x, [每个位置看第几排])]
            ---最后一趟不够排满时往回挪，挪出来的几排就多看一遍
        """
        n = min(uavs, self.rows)
        west, east = self.ends()
        out = []
        for i in range(math.ceil(self.rows / n)):
            first = min(i * n, self.rows - n) + 1
            rows = list(range(first, first + n))
            lanes = [self.lane(r) for r in rows]
            y, z = sum(v[0] for v in lanes) / n, sum(v[1] for v in lanes) / n
            out.append((y, z, west if i % 2 == 0 else east, east if i % 2 == 0 else west, rows))
        return out

    def view_of(self, module_id, distance):
        """正对着一块组件：站在哪里，朝哪边，云台往下多少"""
        m = self.modules[module_id]
        p = [m.center[k] + distance * self.normal[k] for k in range(3)]
        return p, math.pi / 2.0, self.gimbal

    def fleet_params(self):
        """编队管理的参数：并排时隔一排"""
        return {'pattern': 'column', 'spacing': self.pitch, 'height': self.lane(1)[1], 'shift_speed': 3.0}

    # ---------- 发电 ----------
    def output(self, irradiance, celsius):
        """一块正常的组件现在发多少瓦"""
        return self.power * irradiance / 1000.0 * (1.0 + self.temperature_factor * (celsius - 25.0))

    def map(self):
        m = WorldMap(indoor=False, fence=self.data['fence'])
        for t in self.tables:
            c = self.point(t, 0.5 * self.table_width, 0.5 * self.slope)
            half = [0.5 * self.table_width, 0.5 * self.slope * self.up[1] + 0.1, 0.5 * self.slope * self.up[2] + 0.1]
            m.box(c, half, 0.0, self.keep, f'支架 {t.id}')
        for b in self.data.get('boxes', []):
            x, y, z = [float(v) for v in b['size']]
            m.box([float(b['position'][0]), float(b['position'][1]), 0.5 * z], [0.5 * x, 0.5 * y, 0.5 * z], 0.0, self.keep, b['name'])
        return m
