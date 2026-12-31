import math
import os
from dataclasses import dataclass, field

import yaml


"""
    公用的部分：停机坪、障碍物地图、读配置
    ---障碍物地图写成 yaml，给 uav_agent_node 用，避碰和绕路都靠它
"""


@dataclass
class Pad:
    name: str
    id: int
    position: list
    yaw: float = 0.0        # rad
    size: float = 1.0       # 标识的边长，含白边
    moving: bool = False


@dataclass
class WorldMap:
    indoor: bool = False
    weave: bool = False     # 障碍物上下左右都有，飞的时候从中间穿过去，不用非得从上面翻
    fence: list = field(default_factory=lambda: [-1e3, -1e3, 0.0, 1e3, 1e3, 120.0])
    ceiling: float = 1e6
    capsules: list = field(default_factory=list)
    boxes: list = field(default_factory=list)

    def capsule(self, a, b, radius, keep, name):
        self.capsules.append({'a': [round(float(v), 4) for v in a], 'b': [round(float(v), 4) for v in b],
                              'r': float(radius), 'keep': float(keep), 'name': name})

    def box(self, center, half, yaw, keep, name):
        self.boxes.append({'c': [round(float(v), 4) for v in center], 'h': [round(float(v), 4) for v in half],
                           'yaw': round(float(yaw), 6), 'keep': float(keep), 'name': name})

    def text(self):
        """uav_core/map_loader.hpp 认得的 YAML"""
        data = {'indoor': self.indoor, 'weave': self.weave, 'fence': [float(v) for v in self.fence], 'ceiling': float(self.ceiling),
                'capsules': self.capsules, 'boxes': self.boxes}
        return yaml.safe_dump(data, allow_unicode=True, default_flow_style=None, sort_keys=False)

    def save(self, path):
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        with open(path, 'w', encoding='utf-8') as f:
            f.write(self.text())

    def margin(self, p):
        """离安全距离还有多少余量，负的就是太近。和 uav_core 里的 WorldMap::margin 算法相同"""
        best = 1e9
        for c in self.capsules:
            a, b = c['a'], c['b']
            d = [b[k] - a[k] for k in range(3)]
            l2 = sum(v * v for v in d)
            t = 0.0 if l2 < 1e-12 else min(1.0, max(0.0, sum((p[k] - a[k]) * d[k] for k in range(3)) / l2))
            q = [a[k] + t * d[k] for k in range(3)]
            best = min(best, math.dist(p, q) - c['r'] - c['keep'])
        for b in self.boxes:
            dx, dy = p[0] - b['c'][0], p[1] - b['c'][1]
            cy, sy = math.cos(-b['yaw']), math.sin(-b['yaw'])
            local = [cy * dx - sy * dy, sy * dx + cy * dy, p[2] - b['c'][2]]
            over = [abs(local[k]) - b['h'][k] for k in range(3)]
            outside = math.sqrt(sum(max(0.0, v) ** 2 for v in over))
            best = min(best, (outside if outside > 0.0 else max(over)) - b['keep'])
        return best


def read_pads(data):
    pads = []
    for p in data.get('pads', []):
        pads.append(Pad(name=p['name'], id=int(p['id']), position=[float(v) for v in p['position']],
                        yaw=math.radians(float(p.get('yaw', 0.0))), size=float(p.get('size', 1.0)),
                        moving=bool(p.get('moving', False))))
    ids = [p.id for p in pads]
    if len(set(ids)) != len(ids):
        raise ValueError('停机坪的编号重复了')
    return pads


def load_site(path):
    """读站点配置，按 type 返回对应的站点类"""
    from uav_sites.feeder import FeederSite
    from uav_sites.line import LineSite
    from uav_sites.solar import SolarSite
    from uav_sites.station import StationSite
    from uav_sites.storage import StorageSite
    from uav_sites.turbine import TurbineSite
    from uav_sites.yard import YardSite
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f)
    kinds = {k.kind: k for k in (LineSite, StationSite, SolarSite, TurbineSite, FeederSite, YardSite, StorageSite)}
    if data.get('type') not in kinds:
        raise ValueError(f'{path} 里的 type 要写 {"、".join(kinds)} 里的一个')
    return kinds[data['type']](data)
