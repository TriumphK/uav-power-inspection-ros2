import math
import os

import pytest
import yaml

from uav_sites import load_site
from uav_sites.panels import PANELS, describe, differences

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config')


def site(name):
    return load_site(os.path.join(CONFIG, name))


@pytest.mark.parametrize('name', ['line_220kv.yaml', 'power_station.yaml'])
def test_pads(name):
    """停机坪不能和障碍物太近"""
    s = site(name)
    m = s.map()
    assert len(s.pads) >= 4
    for p in s.pads:
        assert m.margin([p.position[0], p.position[1], 1.0]) > 0.3


@pytest.mark.parametrize('uavs', [2, 3, 4, 5])
def test_line_stops(uavs):
    """每串绝缘子都有人看，停的位置离导线、铁塔够远"""
    s = site('line_220kv.yaml')
    m = s.map()
    seen = []
    gap = s.level_gap()
    for center, yaw, strings in s.inspection_stops(uavs):
        for place, names in strings.items():
            seen += names
            side = 1.0 if place[0] == 'L' else -1.0
            up = 0.0 if len(place) < 2 else (0.5 if place[1] == 'u' else -0.5) * gap
            p = [center[0] - side * s.standoff * math.sin(yaw), center[1] + side * s.standoff * math.cos(yaw), center[2] + up]
            assert m.margin(p) > 0.4 + 1.0
            for n in names:         # 正好看得到那一串：在相机的视角里
                x, y, z = s.string(n).middle
                direction = math.atan2(y - p[1], x - p[0])
                want = yaw - side * (math.pi / 2.0 - s.look())
                assert abs(math.remainder(direction - want, 2.0 * math.pi)) < math.radians(8.0)
                assert abs(z - p[2]) < 0.6
    assert sorted(seen) == sorted(k.id for k in s.strings)


def test_line_closeup():
    s = site('line_220kv.yaml')
    m = s.map()
    for k in s.strings:
        p, yaw = s.view_of(k.id, s.closeup)
        assert m.margin(p) > 0.4 + 0.3
        assert math.dist(p[:2], k.middle[:2]) == pytest.approx(s.closeup, abs=1e-6)
        assert math.cos(yaw) * (k.middle[0] - p[0]) + math.sin(yaw) * (k.middle[1] - p[1]) == pytest.approx(s.closeup, abs=1e-6)


def test_station_views():
    """每台柜子都看得到，停的位置离墙、离柜子够远，门够宽"""
    s = site('power_station.yaml')
    m = s.map()
    radius = 0.22
    for room in s.rooms:
        assert m.margin([room.door[0], room.door[1], s.height]) > radius
        seen = []
        for v in s.views(room):
            assert m.margin(v['position']) > radius
            assert room.contains(*v['position'][:2])
            seen += v['cabinets']
        assert sorted(seen) == sorted(c.id for c in room.cabinets)
        for v in s.look_around(room):
            assert m.margin(v['position']) > radius
    tags = [c.tag for c in s.cabinets()]
    assert len(set(tags)) == len(tags)


def test_cabinet_front():
    s = site('power_station.yaml')
    for c in s.cabinets():
        out = [math.cos(c.yaw), math.sin(c.yaw)]
        right = c.on_front(0.3, 1.5)
        # 站在柜子前面，右手边是正的
        look = [-out[0], -out[1]]
        hand = [look[1], -look[0]]
        assert (right[0] - c.front[0]) * hand[0] + (right[1] - c.front[1]) * hand[1] == pytest.approx(0.3)


def test_panel_words():
    normal = PANELS['switch'].normal
    assert differences('switch', normal, normal) == []
    state = dict(normal, alarm=True, knob='local')
    assert len(differences('switch', state, normal)) == 2
    assert '就地' in describe('switch', state)


def test_map_file(tmp_path):
    m = site('line_220kv.yaml').map()
    path = tmp_path / 'map.yaml'
    m.save(str(path))
    data = yaml.safe_load(path.read_text(encoding='utf-8'))
    assert len(data['capsules']) == len(m.capsules) and not data['indoor']


def test_duplicate_pad():
    from uav_sites.site import read_pads
    with pytest.raises(ValueError):
        read_pads({'pads': [{'name': 'A', 'id': 1, 'position': [0, 0, 0]}, {'name': 'B', 'id': 1, 'position': [3, 0, 0]}]})
