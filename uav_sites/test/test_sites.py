import math
import os

import numpy as np
import pytest
import yaml

from uav_sites import load_site
from uav_sites.panels import PANELS, describe, differences
from uav_sites.turbine import blade_offset

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config')


def site(name):
    return load_site(os.path.join(CONFIG, name))


@pytest.mark.parametrize('name', ['line_220kv.yaml', 'power_station.yaml', 'solar_farm.yaml', 'wind_turbine.yaml', 'feeder_10kv.yaml', 'substation_110kv.yaml', 'storage_station.yaml'])
def test_pads(name):
    """停机坪不能和障碍物太近"""
    s = site(name)
    m = s.map()
    assert len(s.pads) >= 4
    for p in s.pads:
        assert m.margin([p.position[0], p.position[1], 1.0]) > 0.3
    assert isinstance(s.fleet_params(), dict) and {'gimbal', 'front_fov'} <= set(s.camera) <= {'gimbal', 'front_fov', 'zoom_fov'}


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


@pytest.mark.parametrize('uavs', [1, 2, 3, 4, 5])
def test_solar_sweeps(uavs):
    """每一排都有人看，飞的地方离支架够远；相机正对着板面"""
    s = site('solar_farm.yaml')
    m = s.map()
    rows = set()
    for y, z, x0, x1, seen in s.sweeps(uavs):
        assert len(seen) == min(uavs, s.rows)
        rows |= set(seen)
        for k, row in enumerate(seen):          # 编队的中心和每一排的航线对得上
            lane = s.lane(row)
            assert lane == pytest.approx((y + (k - 0.5 * (len(seen) - 1)) * s.pitch, z))
            assert all(m.margin([x, *lane]) > 1.0 for x in (x0, x1, 0.5 * (x0 + x1)))
    assert rows == set(range(1, s.rows + 1))
    for name in ('1-1-D1', '3-2-U14', '6-2-U28'):
        p, yaw, pitch = s.view_of(name, s.closeup)
        look = [math.cos(pitch) * math.cos(yaw), math.cos(pitch) * math.sin(yaw), -math.sin(pitch)]
        assert [p[i] + s.closeup * look[i] for i in range(3)] == pytest.approx(s.modules[name].center, abs=1e-6)
        assert m.margin(p) > 0.2


def test_solar_modules():
    s = site('solar_farm.yaml')
    assert len(s.modules) == s.rows * s.per_row * 2 * s.columns
    assert len(s.string_modules('4-2-U')) == s.columns
    assert s.titles()['2-1-U15'] == '第 2 排 1 号架上串第 15 块'
    hot, cool = s.output(850.0, 65.0), s.output(850.0, 25.0)        # 越热发得越少
    assert 0.0 < hot < cool == pytest.approx(0.85 * s.power)


@pytest.mark.parametrize('yaw, azimuth', [(180.0, 60.0), (187.0, 66.0), (172.0, 53.0)])
def test_turbine_legs(yaw, azimuth):
    """沿叶片飞的四段都离叶片、塔筒够远，叶根到叶尖都看得到；三架飞同一段时离得够远"""
    s = site('wind_turbine.yaml')
    rotor = s.rotor(math.radians(yaw), math.radians(azimuth))
    m = s.map(rotor)
    legs = {b: s.legs(rotor, b, m) for b in s.blades}
    low, high = s.reach()
    for b in s.blades:
        assert len(legs[b]) == 4 and not any(leg.missed for leg in legs[b])
        for leg in legs[b]:
            for k in range(11):
                p = rotor.at(b, leg.start + (leg.end - leg.start) * k / 10.0, leg.view, leg.distance)
                assert m.margin(p) > 0.8 and p[2] > 10.0
            assert min(leg.start, leg.end) == pytest.approx(low, abs=0.1) and high < max(leg.start, leg.end) < s.radius + 0.6
            assert -0.95 < leg.pitch < 1.0       # 云台转得到
    for i in range(4):
        for k in range(11):
            p = [rotor.at(b, legs[b][i].start + (legs[b][i].end - legs[b][i].start) * k / 10.0, legs[b][i].view, legs[b][i].distance) for b in s.blades]
            assert min(math.dist(p[0], p[1]), math.dist(p[0], p[2]), math.dist(p[1], p[2])) > 10.0


def test_turbine_offset():
    """叶片偏了一点：从几个方向各量一次，合起来就知道真的在哪里；只量过一个方向时别的方向说不准"""
    s = site('wind_turbine.yaml')
    guess, real = s.rotor(3.2, 1.1), s.rotor(3.2, 1.1, {'B': (0.3, -0.2, 0.012, 0.02)})
    marks = []
    for view in (135.0, 45.0, 315.0, 225.0):
        right = guess.at('B', 0.0, view, 0.0, 1.0) - guess.at('B', 0.0)
        a, b = [float((real.at('B', r) - guess.at('B', r)) @ right) for r in (10.0, 0.5 * s.radius)]
        marks.append((view, b, (b - a) / (0.5 * s.radius - 10.0)))
    fixed = s.rotor(3.2, 1.1, {'B': blade_offset(marks, 0.0)})
    for r in (2.0, 20.0, 38.0):
        assert math.dist(fixed.at('B', r), real.at('B', r)) < 0.02 and math.dist(fixed.at('A', r), guess.at('A', r)) < 1e-9
    assert blade_offset(marks[:1], 45.0) is None and blade_offset(marks[:1], 315.0) is not None and blade_offset([], 0.0) is None
    p = real.at('B', 12.0, 30.0, 1.5)
    assert math.dist(real.place('B', real.local('B', p)), p) < 1e-9
    o, b, n, k = real.line('B')
    assert abs(b @ n) < 1e-9 and np.allclose(np.cross(b, n), k)


def test_turbine_behind_tower():
    """一片正好朝下偏了 30 度也飞得过去；看不到的地方要记下来，不能不吭声"""
    s = site('wind_turbine.yaml')
    rotor = s.rotor(None, math.radians(0.0))
    m = s.map(rotor)
    low, high = s.reach()
    for b in s.blades:
        for leg in s.legs(rotor, b, m):
            seen = 0.0 if leg.start is None else abs(leg.end - leg.start)
            assert seen + sum(b - a for a, b in leg.missed) > high - low - 1.3


def test_turbine_before_look():
    """没有看准叶片停在哪里之前，叶轮扫过的地方都不许进，观察点进得去"""
    s = site('wind_turbine.yaml')
    m = s.map()
    p, yaw = s.observe_point()
    assert m.margin(p) > 5.0
    rotor = s.rotor()
    for k in range(12):
        a = 2.0 * math.pi * k / 12.0
        assert m.margin(list(rotor.hub + 0.7 * s.radius * (math.cos(a) * rotor.w + math.sin(a) * rotor.q))) < 0.0
    look = rotor.hub - p
    assert math.atan2(look[1], look[0]) == pytest.approx(yaw, abs=0.02)


# ---------- 馈线 ----------
@pytest.mark.parametrize('uavs', [1, 2, 3, 4, 5])
def test_feeder_legs(uavs):
    """每一基、每一档都有人看；飞的地方离导线够远；相机看得到前面的杆子"""
    s = site('feeder_10kv.yaml')
    m = s.map()
    legs = s.legs(uavs)
    assert len(legs) >= uavs and {n for leg in legs for n in leg} == set(s.poles)
    spans = {f'{a}-{b}' for leg in legs for a, b in zip(leg, leg[1:])}
    assert spans == set(s.spans)
    for leg in legs:
        for way in (leg, leg[::-1]):
            points, pitch = s.path(way)
            for (a, _), (b, _) in zip(points, points[1:]):
                assert min(m.margin([a[k] + (b[k] - a[k]) * t / 10.0 for k in range(3)]) for t in range(11)) > 1.0
            assert 0.3 < pitch < 1.2
    for item in (*s.poles, *s.spans):
        for turn in (-72.0, -45.0, 45.0, 72.0, 108.0, 135.0, 225.0, 252.0):
            p, yaw, pitch = s.view_of(item, turn)
            x, y, z = s.middle(item)
            assert m.margin(p) > 0.5
            assert math.atan2(y - p[1], x - p[0]) == pytest.approx(yaw, abs=1e-6)
            assert math.atan2(p[2] - z, math.hypot(x - p[0], y - p[1])) == pytest.approx(pitch, abs=1e-6)


def test_feeder_zones():
    """按开关分段：每一基只在一段里，每一段都接得回电源"""
    s = site('feeder_10kv.yaml')
    zones = s.zones()
    names = [n for part in zones.values() for n in part]
    assert sorted(names) == sorted(s.poles) and s.users(names) == sum(p.users for p in s.poles.values())
    for z in zones:
        chain, up = [z], s.parent(z)
        while up:
            chain.append(up)
            up = s.parent(up)
        assert chain[-1] == 'K1' and len(set(chain)) == len(chain)
    assert s.zone_of('K5-K6') == s.zone_of('K5') != s.zone_of('K6')      # 开关在 K6 上，进 K6 的那一档还算上一段


# ---------- 变电站 ----------
def test_yard_stops():
    """每处接头、每组刀闸、每块表都有人看；站的地方离带电的够远，相机正对着要看的东西；换个地方再看也够远"""
    s = site('substation_110kv.yaml')
    m = s.map()
    seen = []
    for bay in s.bays:
        for stop in s.stops(bay):
            seen += [(i, t) for i in stop.items for t in stop.tasks if t != 'lamp']
            if stop.zoom:                   # 视线离导线远一点，无人机的位置差一点也挡不住
                gaps = [math.dist([stop.position[i] + t * (stop.target[i] - stop.position[i]) for i in range(3)], [a[i] + u * (b[i] - a[i]) for i in range(3)])
                        for a, b in s.wires() for t in np.linspace(0.0, 0.95, 40) for u in np.linspace(0.0, 1.0, 40)]
                assert min(gaps) > 0.55
            for k in (stop, s.elsewhere(stop), s.elsewhere(stop, 0.7), s.elsewhere(stop, -0.7), s.elsewhere(stop, -1.4)):
                assert m.margin(k.position) > 0.7
                d = [k.target[i] - k.position[i] for i in range(3)]
                assert math.atan2(d[1], d[0]) == pytest.approx(k.yaw, abs=1e-6) and math.atan2(-d[2], math.hypot(d[0], d[1])) == pytest.approx(k.pitch, abs=1e-6)
    want = [(j, 'temperature') for j in s.joints] + [(j.id, 'switch') for j in s.joints.values() if s.devices[j.device].kind == 'switch'] + [(i, 'meter') for i in s.meters]
    assert sorted(seen) == sorted(want)


def test_yard_numbers():
    s = site('substation_110kv.yaml')
    assert s.expected['131'] == 'closed' and s.expected['132'] == 'open' and s.expected['1321'] == 'closed'
    assert s.level_at(20.0) == pytest.approx(4.0) and s.level_at(60.0) > s.level_at(20.0)
    assert s.leak_at_first('F102-B-leak') == pytest.approx(0.70)
    assert sorted(s.three('TA131-B')) == ['TA131-A', 'TA131-C']


# ---------- 储能站 ----------
def test_storage_stops():
    """每个舱看两眼，每一块地方、每一扇门都看得到；飞的地方离舱够远"""
    s = site('storage_station.yaml')
    m = s.map()
    for u in s.units:
        parts, doors = set(), set()
        for stop in s.stops(u):
            assert m.margin(stop.position) > 0.8
            a, b = s.seen_from(u, stop.position)
            parts |= set(a)
            doors |= set(b)
        assert parts == set(s.units[u].parts) and doors == set(s.units[u].doors)
    assert min(m.margin([x, y, s.patrol['height']]) for x in range(2, 60, 2) for y in range(0, 40, 2)) > 0.5         # 在这个高度上，舱顶上面随便飞
    assert len(s.like('A1-cooling')) == 11 and set(s.like('P1-inverter')) == {'P2-inverter', 'P3-inverter'}


@pytest.mark.parametrize('unit, toward', [('B6', 0.0), ('A1', 2.0), ('P2', -1.5), ('B3', None)])
def test_storage_danger(unit, toward):
    """出了险情：退出去的路不往舱跟前凑；盯着看的地方在上风侧、看得到、在警戒范围外面；停机坪都在外面"""
    s = site('storage_station.yaml')
    away, center = float(s.danger['away']), s.middle(unit)
    for stop in [k for u in s.near(unit, away) for k in s.stops(u)]:
        p, q = stop.position, s.way_out([unit], stop.position, toward, away + 2.0, s.map())
        assert s.distance(unit, q) >= away + 1.9 or q == p
        least = min(s.distance(unit, [p[k] + (q[k] - p[k]) * t / 40.0 for k in range(3)]) for t in range(41))
        assert least > min(s.distance(unit, p), away) - 1.0
        assert min(s.map().margin([p[k] + (q[k] - p[k]) * t / 20.0 for k in range(3)]) for t in range(21)) > 0.4         # 路上没有东西挡着
    world = s.with_danger([unit], s.map())
    stop = s.watch_point([unit], toward, world)
    assert world.margin(stop.position) > 0.5 and s.visible(unit, stop.position) > 0.7
    if toward is not None:
        assert (stop.position[0] - center[0]) * math.cos(toward) + (stop.position[1] - center[1]) * math.sin(toward) < 0.0
    assert world.weave and world.margin([center[0], center[1], 39.0]) < 0.0
    assert all(world.margin([p.position[0], p.position[1], 1.0]) > 0.3 for p in s.pads)


@pytest.mark.parametrize('units', [['A3'], ['B6'], ['A1', 'A2'], ['A4', 'A5', 'A6'], ['A3', 'B3']])
def test_storage_watch_inside_fence(units):
    """什么风向都找得到盯着看的地方：在围栏里面，离每个舱都够远。只考虑上风侧、不管围栏的话，有的风向会派到围栏外面去，飞机停在边上过不去"""
    s = site('storage_station.yaml')
    world, second = s.with_danger(units, s.map()), 0
    for k in range(12):
        toward = math.radians(30.0 * k)
        first = s.watch_point(units, toward, world)
        again = s.watch_point(units, toward, world, first.position)
        second += again is not None
        for stop in [first] + ([again] if again else []):
            assert s.within(stop.position) and min(s.distance(u, stop.position) for u in units) > 27.9 and world.margin(stop.position) > 0.5
        other = s.watch_point(units, toward, world, skip=[first.position])
        assert other is None or math.dist(other.position, first.position) > 7.9
    assert second >= 9
    x0, y0 = [float(v) for v in s.data['fence']][:2]
    assert not s.within([x0 - 1.0, 8.0, 11.0]) and not s.within([26.0, y0 + 1.0, 11.0]) and s.within([26.0, y0 + 2.0, 11.0])


def test_storage_no_dead_corner():
    """哪个舱出了事，警戒范围都不能顶到围栏上：顶上了就围出一个死角，在里面的飞不出来"""
    s = site('storage_station.yaml')
    f, need = [float(v) for v in s.data['fence']], float(s.danger['away']) + 3.0
    for u in s.units.values():
        assert min(u.x - f[0], u.y - f[1], f[3] - u.x, f[4] - u.y) >= need


def test_storage_leave_two():
    """分不清是哪个舱、围了两个：退到离两个都够远的地方，不能退出这一个又进了那一个"""
    s = site('storage_station.yaml')
    away, units = float(s.danger['away']), ['A3', 'A4']
    for x in range(4, 60, 7):
        for y in (-10.0, 3.0, 14.0, 25.0):
            p = [float(x), y, 8.0]
            q = s.way_out(units, p, 0.0, away + 2.0, s.map())
            assert min(s.distance(u, q) for u in units) >= away + 1.9 and s.within(q, 1.0)
            assert q == p or min(s.distance(u, p) for u in units) < away + 2.0


def test_storage_scout():
    """去远处的舱，路上先停下来往前看；最后一次离它 28 m；离得近的不用停"""
    s, world = site('storage_station.yaml'), None
    world = s.map()
    stops = s.scout([-18.0, 8.0, 8.0], 'B6', world)
    assert [round(s.distance('B6', k.position)) for k in stops] == [56, 28]
    for k in stops:
        assert world.margin(k.position) > 0.5 and math.cos(k.yaw - math.atan2(32.0 - k.position[1], 56.0 - k.position[0])) > 0.999 and 0.15 < k.pitch < 0.4
    assert len(s.scout([-18.0, 8.0, 8.0], 'A2', world)) == 1 and s.scout([39.0, 38.0, 8.0], 'B6', world) == []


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
