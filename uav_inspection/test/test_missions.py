import itertools
import math
import os
import queue
import threading
import time
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point

from uav_inspection import repair
from uav_inspection.feeder_mission import FeederMission, merge_pole, merge_span
from uav_inspection.line_mission import LineMission
from uav_inspection.report import write_report
from uav_inspection.room_mission import RoomMission
from uav_inspection.share import share
from uav_inspection.solar_mission import SolarMission
from uav_inspection.storage_mission import StorageMission
from uav_inspection.turbine_mission import Spot, TurbineMission, holes
from uav_inspection.yard_mission import YardMission
from uav_interfaces.msg import InspectionResult, UavState
from uav_interfaces.srv import UavCommand
from uav_perception.thermal import CRITICAL, NORMAL, NOTICE, SERIOUS, UNKNOWN
from uav_sites import load_site

"""
    巡检流程里和飞行无关的部分：抵近看、互相比温度、每一项都要有结论
    ---飞行、识别都用假的代替，不用启动 ROS
"""


class Flight:
    """假的飞行：每问一次就到下一个点"""

    def __init__(self, points):
        self.points, self.reached, self.holding, self.done, self.success, self.message = points, 0, False, False, True, ''

    def advance(self):
        self.holding = self.reached < len(self.points)
        self.done = not self.holding
        self.reached += self.holding

    def cancel(self):
        self.done = True


class Client:
    def __init__(self):
        self.flight, self.flights = None, 0

    def now(self):
        return 0.0

    def mode(self, uav):
        return UavState.FORMATION

    def wait(self, condition, *_):
        for _ in range(100):
            if condition():
                return True
            if self.flight and not self.flight.done:
                self.flight.advance()
        return condition()

    def fly_path(self, uav, points, speed=0.0, rejoin=False, direct=False):
        self.flight, self.flights = Flight(points), self.flights + 1
        return self.flight


def site_of(name):
    return load_site(os.path.join(get_package_share_directory('uav_sites'), 'config', name + '.yaml'))


def bare(kind, site, uavs):
    """不建节点，只填上用得到的"""
    m = kind.__new__(kind)
    m.site, m.uavs, m.client, m.results, m.log, m.lock = site_of(site), uavs, Client(), [], [], threading.Lock()
    m.node = SimpleNamespace(get_logger=lambda: SimpleNamespace(info=lambda text: None),
                             get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: InspectionResult().header.stamp)))
    m.publisher = SimpleNamespace(publish=lambda r: None)
    m.summary, m.titles, m.scanning, m.flights, m.blind, m.stopped = [], {}, {}, {}, {u: 0 for u in uavs}, ''
    with open(os.path.join(get_package_share_directory('uav_perception'), 'config', 'thermal.yaml'), encoding='utf-8') as f:
        m.rules = yaml.safe_load(f)
    return m


def at_pads(m):
    """假的飞机停在各自的停机坪上空"""
    pads = {p.name: p.position for p in m.site.pads}
    m.at = lambda u: (pads[f'H{u}'][0], pads[f'H{u}'][1], 10.0)


def result(area, item, task, level=NORMAL, value=24.0, close=False):
    return InspectionResult(area=area, item=item, task=task, level=level, value=value, close=close, text='', position=Point())


@pytest.fixture
def line():
    m = bare(LineMission, 'line_220kv', [1])
    m.ambient, m.close_look, m.first, m.jobs, m.scout = 18.0, True, {}, queue.Queue(), 1
    m.found = set()
    m.hot, m.hazy = {}, {}          # 线夹多少度；(绝缘子串, 项目) 还要看不清几次

    def look(uav, area, items, tasks, close=False):
        out = []
        for t in tasks:
            level = NORMAL
            if m.hazy.get((items[0], t), 0) > 0:
                m.hazy[(items[0], t)] -= 1
                level = UNKNOWN
            out.append(result(area, items[0], t, level, m.hot.get(items[0], 24.0), close))
        return out

    m.look = look
    return m


def survey(m, sides):
    """第一遍只看得到 sides 这几侧，再把要抵近的都看完"""
    for s in m.site.strings:
        m.first[s.id] = {r.task: r for r in m.look(1, s.tower, [s.id], ['insulator', 'temperature'])} if s.side in sides else {}
        m.mark(m.first[s.id].values())
    for t in m.site.towers:
        m.judge_tower(t.name)
    jobs = [m.jobs.get() for _ in range(m.jobs.qsize())]
    if jobs:
        m.close_up(jobs)
    assert len(m.results) == 2 * len(m.site.strings)        # 每一项都有结论，而且只有一条
    return {(r.item, r.task): r for r in m.results}


def test_all_normal(line):
    found = survey(line, 'LR')
    assert line.client.flights == 0 and all(r.level == NORMAL for r in found.values())


def test_hot_clamp(line):
    line.hot['T2-L0'] = 96.0
    found = survey(line, 'LR')
    assert found[('T2-L0', 'temperature')].level == SERIOUS and found[('T2-L0', 'temperature')].close
    assert sum(r.level != NORMAL for r in found.values()) == 1


def test_far_side_compared_later(line):
    """只有一架时右侧第一遍看不到，抵近看完以后三相也要互相比"""
    line.hot['T3-R1'] = 36.0
    found = survey(line, 'L')
    assert found[('T3-R1', 'temperature')].level == NOTICE
    assert sum(r.level != NORMAL for r in found.values()) == 1


def test_hot_only_from_far(line):
    """远处量到很热、抵近量到正常：两次对不上，不能写正常"""
    look = line.look

    def twice(uav, area, items, tasks, close=False):
        line.hot['T2-L0'] = 25.0 if close else 96.0
        return look(uav, area, items, tasks, close)
    line.look = twice
    found = survey(line, 'LR')
    assert found[('T2-L0', 'temperature')].level == UNKNOWN and '对不上' in found[('T2-L0', 'temperature')].text
    assert sum(r.level != NORMAL for r in found.values()) == 1


def test_look_again(line):
    """第一次抵近没有看清其中一项，再看一次；一直看不清的写“没看清”"""
    line.hazy = {('T1-L0', 'insulator'): 2, ('T1-L1', 'temperature'): 9}
    found = survey(line, 'LR')
    assert found[('T1-L0', 'insulator')].level == NORMAL and found[('T1-L0', 'insulator')].close
    assert found[('T1-L1', 'temperature')].level == UNKNOWN
    assert sum(r.level != NORMAL for r in found.values()) == 1


def test_string_never_found(line):
    """一直没有找到绝缘子的，不知道测温量的是不是它：量到正常也不能写正常；量到很热的照样报"""
    line.hazy, line.hot['T2-R1'] = {('T1-L0', 'insulator'): 9, ('T2-R1', 'insulator'): 9}, 96.0
    found = survey(line, 'LR')
    assert found[('T1-L0', 'temperature')].level == UNKNOWN and '没有找到绝缘子' in found[('T1-L0', 'temperature')].text
    assert found[('T2-R1', 'temperature')].level == SERIOUS
    assert sum(r.level == NORMAL for r in found.values()) == len(found) - 4


def test_report_says_unfinished(line, tmp_path):
    """中途停下来的、有一架一直没有看成的，报告最前面要写出来，不能只写“0 项有问题”"""
    line.stats, line.unseen, line.start, line.finish = {1: dict.fromkeys(('requests', 'images', 'raw_bytes', 'sent_bytes', 'compute_ms', 'scan_images', 'scan_ms'), 0)}, [], 0.0, 60.0
    line.conclude(line.unknown(1, 'T1', 'T1-L0', 'insulator', '没有能用的图'))
    text = open(write_report(line, str(tmp_path), {}), encoding='utf-8').read()
    assert '任务中断' not in text and '一直没有看成' not in text and '没看成的，要人去看' in text
    line.stopped, line.blind[1] = '编队一直没有排好', 3
    text = open(write_report(line, str(tmp_path), {}), encoding='utf-8').read()
    assert text.index('任务中断，没有看完') < text.index('uav1 到最后一直没有看成') < text.index('## 有问题的') and '编队一直没有排好' in text


def test_report_never_took_off(line, tmp_path):
    """没有起飞就中断了的，用时是 0，不能写成仿真已经开了多久"""
    line.stats, line.unseen, line.start, line.finish, line.stopped = {1: dict.fromkeys(('requests', 'images', 'raw_bytes', 'sent_bytes', 'compute_ms', 'scan_images', 'scan_ms'), 0)}, [], None, None, '有的飞机没有准备好'
    line.client.now, line.log = lambda: 637.0, [(636.2, '任务中断：有的飞机没有准备好')]
    text = open(write_report(line, str(tmp_path), {}), encoding='utf-8').read()
    assert '用时 0.0 分钟' in text and '- 0 s：任务中断' in text


def test_tour_stops_when_blind(line):
    """连着几个地方都没有看成，后面的不再去"""
    went = []

    def act(i):
        went.append(i)
        line.blind[1] += 1
    flight = line.tour(1, [((float(k), 0.0, 5.0), 0.0) for k in range(9)], act)
    assert went == [0, 1, 2, 3] and flight.done


def test_without_close_look(line):
    line.close_look = False
    found = survey(line, 'L')
    assert all(r.level == (NORMAL if r.item[3] == 'L' else UNKNOWN) for r in found.values())


@pytest.mark.parametrize('uavs', [1, 2, 3])
def test_share_out(uavs):
    m = bare(RoomMission, 'power_station', list(range(1, uavs + 1)))
    m.rooms = list(m.site.rooms)
    plan = m.share_out()
    assert sorted(r.name for rooms in plan.values() for r in rooms) == sorted(r.name for r in m.site.rooms)
    assert all(plan[u] for u in m.uavs)


def test_room_label_not_found():
    """标识牌没有找到的柜子，测温不算看清；没有标识牌要看的照旧"""
    m = bare(RoomMission, 'power_station', [1])
    m.person_distance, m.speed, m.go = 2.0, 0.0, lambda uav, view: True
    lost = 'G02'

    def look(uav, area, items, tasks, **_):
        if tasks == ['person']:
            return [result(area, '', 'person', NORMAL, 0.0)]
        out = [result(area, i, t, NORMAL, 27.0) for i in items for t in tasks]
        for r in out:
            r.around, r.confidence = 25.0, 0.9
            if r.item == lost and r.task == 'cabinet':
                r.level, r.confidence = UNKNOWN, 0.0
        return out
    m.look = look
    m.visit(1, m.site.room('hv'))
    found = {(r.item, r.task): r for r in m.results}
    assert found[lost, 'temperature'].level == UNKNOWN and '标识牌' in found[lost, 'temperature'].text
    assert all(r.level == NORMAL for (i, t), r in found.items() if i != lost)


# ---------- 光伏 ----------
def module_result(m, item, kind, level, detail, close=False, text='扫描看的'):
    r = result(item.split('-')[0], item, 'module', level, 78.0, close)
    r.kind, r.detail, r.around, r.text = kind, [float(v) for v in detail], 52.0, text
    return r


@pytest.fixture
def solar():
    m = bare(SolarMission, 'solar_farm', [1, 2, 3])
    m.irradiance, m.close_look, m.titles, m.viewer = 850.0, True, m.site.titles(), {}
    m.seen, m.usual, m.first = set(m.site.modules), [52.0, 52.5, 51.5], {}
    at_pads(m)
    for item, kind, level, detail in (('1-1-D7', 'hot', SERIOUS, [26.0]), ('5-2-D9', 'diode', NOTICE, [7.0, 2, 3]), ('4-2-U', 'string', SERIOUS, [6.0]), ('5-1-U3', 'module', SERIOUS, [6.0])):
        m.first[item] = module_result(m, item, kind, level, detail)
    m.answers = {}
    m.look = lambda uav, area, items, tasks, close=False, pitch=0.0: [m.answers.get(i) or module_result(m, i, m.first[i].kind, m.first[i].level, m.first[i].detail, True, '抵近看的') for i in items]
    m.together = lambda jobs: [call(*args) for call, *args in jobs]
    return m


def finish_solar(m):
    jobs = [r for r in m.first.values() if r.item in m.site.modules]
    m.close_up(jobs)
    for r in m.first.values():
        if r.item not in m.site.modules:
            m.conclude(r)
    m.wrap_up()
    items = [r.item for r in m.results]
    assert len(set(items)) == len(items)            # 每一处只有一条结论
    return {r.item: r for r in m.results}


def test_solar_close_look(solar):
    """有问题的都抵近看过；整串的不用；一次没看清的用扫描的结果；两次不一样以抵近的为准"""
    solar.answers = {'5-2-D9': module_result(solar, '5-2-D9', '', UNKNOWN, []), '5-1-U3': module_result(solar, '5-1-U3', '', NORMAL, [], True, '没有看到问题')}
    found = finish_solar(solar)
    assert found['1-1-D7'].close and found['1-1-D7'].level == SERIOUS
    assert not found['5-2-D9'].close and found['5-2-D9'].level == NOTICE
    assert not found['4-2-U'].close
    assert found['5-1-U3'].level == NORMAL and '远处看是' in found['5-1-U3'].text
    assert all(found[t.id].level == NORMAL for t in solar.site.tables)


def test_solar_power(solar):
    """少发多少电：一整串、一整块、三分之二块"""
    finish_solar(solar)
    one = solar.site.output(850.0, 52.0)
    lost = one * (solar.site.columns + 1 + 2.0 / 3.0)
    assert f'{lost / 1000.0:.1f} kW' in solar.summary[1]
    assert '31 块有问题' in solar.summary[0]


def test_solar_not_seen(solar):
    """没有看清的组件要写出来"""
    solar.seen -= {'3-1-D1', '3-1-D2'}
    found = finish_solar(solar)
    assert found['3-1'].level == UNKNOWN and '3-1-D1、3-1-D2' in found['3-1'].text


@pytest.mark.parametrize('uavs', [1, 2, 3, 5])
def test_solar_share_out(solar, uavs):
    solar.uavs = list(range(1, uavs + 1))
    jobs = [module_result(solar, f'{r}-{t}-D{c}', 'hot', NOTICE, [12.0]) for r in range(1, 7) for t in (1, 2) for c in (3, 20)]
    share = solar.share_out(jobs)
    assert sorted(r.item for part in share.values() for r in part) == sorted(r.item for r in jobs)
    assert len(share) == uavs and max(len(p) for p in share.values()) - min(len(p) for p in share.values()) <= 1


# ---------- 风机 ----------
def blade_result(blade_id, r, kind='erosion', place=0, view=45.0, area=300.0, length=0.5, position=(1.0, 2.0, 3.0), close=False):
    m = result(blade_id, f'{blade_id}-{r:.1f}', 'blade', SERIOUS, area, close)
    m.kind, m.confidence = kind, 0.9
    m.detail = [float(place), r, 0.2, length, 0.1, area, 0.0, view, 1.1, 6.0]
    m.position = Point(x=position[0], y=position[1], z=position[2])
    return m


@pytest.fixture
def turbine():
    m = bare(TurbineMission, 'wind_turbine', [1, 2, 3])
    m.rules = m.load_rules('blade')
    m.speed, m.close_look, m.titles, m.spots, m.jobs = 2.0, True, m.site.titles(), [], queue.Queue()
    m.rotor, m.offsets = m.site.rotor(3.2, 1.1), {}
    m.world = m.site.map(m.rotor)
    m.legs = {b: m.site.legs(m.rotor, b, m.world) for b in m.site.blades}
    at_pads(m)
    m.answers = {}
    m.look = lambda uav, area, items, tasks, close=False, pitch=0.0, state=(): m.answers.get(area, [])
    m.together = lambda jobs: [call(*args) for call, *args in jobs]
    return m


def test_turbine_same_spot(turbine):
    """同一处从两个方向都看到：算一处；离得远的算两处。抵近看没有的写成正常，没有看清的用远处的"""
    m = turbine
    p = [tuple(float(v) for v in m.rotor.at('A', r)) for r in (30.0, 20.0, 10.0)]
    m.add(blade_result('A', 30.0, position=p[0]), False)
    m.add(blade_result('A', 30.1, view=315.0, area=280.0, position=p[0]), False)
    m.add(blade_result('A', 20.0, 'crack', 2, position=p[1]), False)
    m.add(blade_result('B', 10.0, position=tuple(float(v) for v in m.rotor.at('B', 10.0))), False)
    assert len(m.spots) == 3
    m.answers = {'A': [blade_result('A', 30.0, area=560.0, view=0.0, position=p[0], close=True)], 'B': [result('B', 'B', 'blade', UNKNOWN)]}
    m.share_spots(m.spots, m.uavs)
    m.wrap_up()
    found = {r.item: r for r in m.results if r.item}
    assert found['A-30.0'].close and found['A-30.0'].level == NORMAL + 3        # 560 cm2，危险
    assert found['A-20.0'].level == NORMAL and '抵近看没有问题' in found['A-20.0'].text
    assert found['B-10.0'].level == SERIOUS and not found['B-10.0'].close
    whole = {r.area: r for r in m.results if not r.item}
    assert set(whole) == {'A', 'B', 'C'} and all(r.level == NORMAL for r in whole.values())


def test_turbine_long(turbine):
    """长长的一条油污不能把旁边的腐蚀算进去；抵近一张图装不下，大小用远处量的"""
    m = turbine
    p = [[float(v) for v in m.rotor.at('C', r, 45.0, d)] for r, d in ((7.0, 0.0), (8.0, 1.2), (7.3, 0.1))]
    m.add(blade_result('C', 7.0, 'oil', 2, length=3.0, area=6000.0, position=p[0]), False)
    m.add(blade_result('C', 8.0, 'erosion', 2, position=p[1]), False)
    m.add(blade_result('C', 7.3, 'oil', 2, view=135.0, length=2.6, area=5000.0, position=p[2]), False)
    assert [len(s.found) for s in m.spots] == [2, 1]
    near = blade_result('C', 7.1, 'oil', 2, length=1.8, area=3500.0, position=p[0], close=True)
    m.spots[0].close = (near, m.unpack(near, m.rotor))
    m.wrap_up()
    r = next(r for r in m.results if r.kind == 'oil')
    assert r.close and r.value == 6000.0 and '300 x' in r.text and r.detail[3] == 3.0


def test_turbine_twin(turbine):
    """朝向差了一点，前后两趟算出来离叶根差半米，当成了两处；抵近一看是同一处，只报一条"""
    m = turbine
    p = [[float(v) for v in m.rotor.at('A', r, 45.0, 0.2)] for r in (20.0, 20.6, 20.2, 20.3)]
    m.add(blade_result('A', 20.0, 'crack', 2, position=p[0], length=0.1), False)
    m.add(blade_result('A', 20.6, 'crack', 2, view=315.0, position=p[1], length=0.1), False)
    assert len(m.spots) == 2
    for spot, r, k in zip(m.spots, (20.2, 20.3), (2, 3)):
        near = blade_result('A', r, 'crack', 2, position=p[k], length=0.1, close=True)
        spot.close = (near, m.unpack(near, m.rotor))
    m.wrap_up()
    assert [r.item for r in m.results if r.item] == ['A-20.2']


def test_turbine_missed(turbine):
    """没看到的那一截要写出来"""
    turbine.legs['C'][1].missed[:] = [(10.0, 14.5)]
    turbine.wrap_up()
    r = next(r for r in turbine.results if r.area == 'C')
    assert r.level == UNKNOWN and '10.0 到 14.5' in r.text and '前缘' in r.text


def test_turbine_pair_up(turbine):
    """每片叶片一架，不重复"""
    pairs = turbine.pair_up([1, 2, 3], ['A', 'B', 'C'])
    assert sorted(pairs) == ['A', 'B', 'C'] and sorted(pairs.values()) == [1, 2, 3]
    assert sorted(turbine.pair_up([1, 2], ['C'])) == ['C']


def test_turbine_better(turbine):
    """看过几趟以后叶片在哪里量准了：抵近看站的地方跟着挪，同一处还认得出来"""
    m = turbine
    real = m.site.rotor(3.2, 1.1, {'A': (0.3, -0.25, 0.01, -0.012)})
    p = [float(v) for v in m.rotor.at('A', 30.0, 45.0, 0.1)]
    m.add(blade_result('A', 30.0, position=p), False)
    assert m.stand(m.spots[0])[3] is m.rotor            # 还没有量过
    for view in (135.0, 45.0):
        t = m.rotor.at('A', 0.0, view, 0.0, 1.0) - m.rotor.at('A', 0.0)
        off = [float((real.at('A', r) - m.rotor.at('A', r)) @ t) for r in (10.0, 30.0)]
        m.offsets.setdefault('A', []).append((view, off[0] + (off[1] - off[0]) * (0.5 * m.site.radius - 10.0) / 20.0, (off[1] - off[0]) / 20.0))
    where, _, _, rotor = m.stand(m.spots[0])
    assert math.dist(rotor.at('A', 38.0), real.at('A', 38.0)) < 0.03 < 0.5 < math.dist(m.rotor.at('A', 38.0), real.at('A', 38.0))
    assert math.dist(where, real.at('A', 30.0)) == pytest.approx(m.site.closeup, abs=0.15)
    seen = blade_result('A', 30.0, position=[float(v) for v in real.at('A', 30.0, 45.0, 0.1)], close=True)
    assert m.spots[0].same(m.unpack(seen, rotor))
    m.wrap_up()
    r = next(r for r in m.results if r.item == 'A-30.0')        # 没有抵近看，位置也用量准了的
    assert math.dist((r.position.x, r.position.y, r.position.z), real.at('A', 30.0, 45.0, 0.1)) < 0.03


def test_turbine_stand(turbine):
    """抵近看站的地方离叶片、塔筒够远"""
    m = turbine
    for b in m.site.blades:
        for r in (5.0, 15.0, 30.0, 37.0):
            for place, view in ((0, 45.0), (1, 225.0), (2, 135.0), (3, 315.0)):
                spot = blade_result(b, r, place=place, view=view, position=tuple(float(v) for v in m.rotor.at(b, r)))
                where = m.stand(Spot(spot, m.unpack(spot, m.rotor)))
                assert where is not None and m.world.margin(where[0]) > 0.85


def test_holes():
    assert holes([(3.0, 20.0), (19.0, 38.5)], 3.8, 38.2) == []
    assert holes([(3.0, 10.0), (14.0, 30.0)], 3.8, 38.2) == [(10.0, 14.0), (30.0, 38.2)]
    assert holes([], 3.8, 38.2) == [(3.8, 38.2)]


# ---------- 分活 ----------
def test_share_best():
    """和把每一种分法、每一种顺序都试一遍的结果一样好"""
    starts = {1: (0.0, 0.0, 0.0), 2: (50.0, 0.0, 0.0)}
    jobs = [((10.0, 5.0, 0.0), (30.0, 5.0, 0.0), 8.0, True), ((60.0, 0.0, 0.0), (60.0, 30.0, 0.0), 12.0, True), ((5.0, 20.0, 0.0), (0.0, 40.0, 0.0), 9.0, False), ((55.0, -8.0, 0.0), (45.0, -8.0, 0.0), 5.0, True)]

    def cost(u, mine):
        at, total = starts[u], 0.0
        for i, flip in mine:
            a, b, work, _ = jobs[i]
            a, b = (b, a) if flip else (a, b)
            total += math.dist(at, a) / 4.0 + work
            at = b
        return total + math.dist(at, starts[u]) / 4.0
    plan = share(starts, jobs, speed=4.0)
    assert sorted(i for mine in plan.values() for i, _ in mine) == [0, 1, 2, 3] and not any(flip and not jobs[i][3] for mine in plan.values() for i, flip in mine)
    best = math.inf
    for who in itertools.product((1, 2), repeat=4):
        worst = 0.0
        for u in (1, 2):
            mine = [i for i in range(4) if who[i] == u]
            worst = max(worst, min(cost(u, list(zip(order, flips))) for order in itertools.permutations(mine) for flips in itertools.product(*[(False, True) if jobs[i][3] else (False,) for i in order])))
        best = min(best, worst)
    assert max(cost(u, mine) for u, mine in plan.items()) == pytest.approx(best)
    many = [((float(i), 0.0, 0.0), (float(i), 1.0, 0.0), 2.0, True) for i in range(23)]        # 活多了换一种算法，也不能漏
    assert sorted(i for mine in share(starts, many).values() for i, _ in mine) == list(range(23))


# ---------- 台风后的馈线 ----------
def damage(item, kind, level=CRITICAL, value=0.0):
    r = result(item, item, 'feeder', level, value)
    r.kind = kind
    return r


def test_repair_order():
    """没有问题的那几段先送电；剩下的按停电户数乘以时间最少的顺序修"""
    site = site_of('feeder_10kv')
    found = [damage('K5', 'fallen'), damage('A3', 'broken'), damage('B2-B3', 'wires', value=3.0), damage('B4', 'lean', NOTICE, 8.0)]
    p = repair.plan(site, found)
    zones = site.zones()
    assert set(p['now']) | {z for z, *_ in p['steps']} | {z for z in zones if site.parent(z) in {k for k, *_ in p['steps']}} >= set(zones)
    assert not set(p['now']) & {site.zone_of(r.item) for r in found if repair.must_fix(r)}
    hours = repair.hours_of(site, found)
    assert set(hours) == {z for z, *_ in p['steps']}
    lost = lambda order: sum(site.users(zones[z]) * t for z, t in repair.finish_times(site, hours, order, 1).items())
    assert p['lost'] == pytest.approx(min(lost(o) for o in itertools.permutations(hours)))
    assert sum(site.users(zones[z]) for z in p['now']) + sum(k[3] for k in p['steps']) == p['users']
    assert '电杆 2 基' in repair.materials(site, found) and repair.plan(site, [])['steps'] == []
    assert '没有看到要停电处理的问题' in repair.words(site, [damage('B4', 'lean', NOTICE, 8.0)])[0]


def test_repair_unseen():
    """一段里有没看清的，不能说这一段可以先送电：先去看，看过了才能送"""
    site = site_of('feeder_10kv')
    found = [damage('B3', 'fallen')]                # 只有 B 线有问题，别的四段本来都可以先送电
    assert repair.plan(site, found)['now'] == ['K1', 'K4', 'K6', 'A1']
    p = repair.plan(site, found, unseen=['A2', 'A2-A3'])
    assert p['now'] == ['K1', 'K4', 'K6'] and set(p['open']) == {'A1', 'B1'} == {z for z, *_ in p['steps']}
    text = repair.words(site, found, unseen=['A2', 'A2-A3'])
    assert 'A2、A2-A3 2 处没有看清' in text[1] and '才能送电' in text[1] and 'A1 段' not in text[0]
    assert repair.plan(site, found, unseen=['K4'])['now'] == ['K1']         # 上面那段没看清，下面的也送不了
    text = repair.words(site, [], unseen=['K2'])            # 一处问题都没有，但是头一段没看清
    assert '没看清的' in text[0] and '没有看到要停电处理的问题' not in ''.join(text)


def looked(kind, chance, top=(0.0, 0.0, 10.0), level=CRITICAL, at=20.0, count=0.0):
    return {'kind': kind, 'chance': chance, 'top': top, 'level': level, 'at': at, 'count': count, 'text': kind or '好的', 'lean': 0.0, 'toward': 0.0, 'looks': 3.0}


def test_feeder_merge():
    """杆子：几次投票，歪多少取平均；一档：抵近看到的为准，两次都说没有问题就是远处看错了"""
    with open(os.path.join(get_package_share_directory('uav_perception'), 'config', 'feeder.yaml'), encoding='utf-8') as f:
        rules = yaml.safe_load(f)
    lean = lambda a: (10.0 * math.sin(math.radians(a)), 0.0, 10.0 * math.cos(math.radians(a)))
    out = merge_pole([looked('', 0.9, lean(4.0)), looked('lean', 0.9, lean(9.0))], looked('lean', 0.95, lean(8.0)), rules)
    assert out['kind'] == 'lean' and out['level'] == NOTICE and 6.0 < out['lean'] < 8.5
    out = merge_pole([looked('lean', 0.97, lean(28.0)), looked('lean', 0.92, lean(-8.0))], looked('lean', 0.85, lean(27.0)), rules)
    assert out['lean'] == pytest.approx(27.4, abs=0.2)          # 有一次把前后看反了，不要它
    assert merge_pole([looked('fallen', 0.9), looked('', 0.5)], looked('fallen', 0.95), rules)['kind'] == 'fallen'
    assert merge_span([looked('', 0.95), looked('', 0.9)], looked('wires', 0.6, count=1.0))['kind'] == ''
    out = merge_span([looked('wires', 0.9, count=2.0), looked('', 0.6)], looked('wires', 0.7, count=1.0, at=17.0))
    assert out['kind'] == 'wires' and out['count'] == 2.0 and out['at'] == 17.0


def test_feeder_missing():
    """没看清的要写出来；倒了的杆子两边的导线本来就看不全，不算"""
    m = bare(FeederMission, 'feeder_10kv', [1, 2, 3])
    m.rules, m.crews, m.viewer = m.load_rules('feeder'), 1, {}
    m.seen = (set(m.site.poles) | set(m.site.spans)) - {'K5', 'K4-K5', 'K5-K6', 'B2-B3'}
    m.first = {('K5', 'fallen'): damage('K5', 'fallen')}
    assert m.missing() == ['B2-B3']
    m.results = [damage('K5', 'fallen'), result('B', 'B2-B3', 'feeder', UNKNOWN)]
    m.wrap_up()
    whole = {r.area: r for r in m.results if not r.item}
    assert whole['B'].level == UNKNOWN and 'B2-B3' in whole['B'].text and whole['A'].level == NORMAL
    assert any('K5' in line for line in m.summary) and any('B2-B3 1 处没有看清' in line for line in m.summary)
    lean = damage('K9', 'lean')             # 歪了的杆子两边的导线：告诉机载电脑杆梢偏了多少
    lean.detail = [1.5, -2.0, m.site.height - 0.5, 14.0, 5.0, 0.0, 0.0, 0.0, 4.0]
    m.first['K9', 'lean'] = lean
    assert m.tops('K8-K9') == pytest.approx([0.0, 0.0, 0.0, 1.5, -2.0, -0.5]) and m.tops('K9-K10') == pytest.approx([1.5, -2.0, -0.5, 0.0, 0.0, 0.0])
    assert m.tops('K1-K2') == [] and m.tops('K9') == []


def test_feeder_pole_not_down():
    """沿线看着像倒了、抵近看只是歪了的杆子：它两边的导线刚才没有管，要补看一遍。看出断线就报，还是看不清就写没看清，不能什么都不说"""
    def survey(chance):
        m = bare(FeederMission, 'feeder_10kv', [1, 2, 3])
        m.rules, m.crews, m.viewer, m.first, m.close_look, asked = m.load_rules('feeder'), 1, {}, {}, True, []
        m.seen = set()
        m.client.states = {u: SimpleNamespace(position=Point(x=0.0, y=0.0, z=20.0)) for u in m.uavs}
        up, over = damage('K4', 'lean'), damage('K4', 'fallen')
        up.detail, over.detail = [0.0, -2.5, 11.0, 12.0, 4.7, 0.0, 0.0, 0.0, 5.0], [0.0, -11.0, 1.0, 85.0, 4.7, 0.0, 0.0, 0.0, 3.0]
        up.confidence, over.confidence = 0.6, 0.7
        whole = set(m.site.poles) | set(m.site.spans)
        for r, seen in ((up, whole - {'K4-A1'}), (over, set())):
            m.collect(1, SimpleNamespace(results=[r], seen=sorted(seen)), 'K1-K6')
        assert list(m.first) == [('K4', 'fallen')] and m.missing() == []        # 两段看到的不一样，只留把握大的一条

        def look(uav, area, items, tasks, close=False, pitch=0.0, state=()):
            asked.append((items[0], tuple(state)))
            r = damage(items[0], 'lean') if items == ['K4'] else damage(items[0], 'wires')
            r.detail, r.confidence = (up.detail, 0.95) if items == ['K4'] else ([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 20.0, 3.0, 3.0], chance)
            r.level = r.level if r.confidence > 0.5 else UNKNOWN
            return [r]
        m.look = look
        m.close_up()
        m.wrap_up()
        return m, {r.item: r for r in m.results if r.item}, asked
    m, found, asked = survey(0.9)
    assert found['K4'].kind == 'lean' and sum(r.item == 'K4' for r in m.results) == 1
    assert found['K4-A1'].kind == 'wires' and found['K4-A1'].level == CRITICAL and m.unseen == []
    assert any(asked[-1][1]) and asked[-1][0] == 'K4-A1'                        # 告诉机载电脑 K4 的杆梢偏了多少，照着去找导线
    m, found, _ = survey(0.2)
    assert found['K4-A1'].level == UNKNOWN and m.unseen == ['K4-A1'] and any('K4-A1' in line for line in m.summary)


# ---------- 变电站 ----------
@pytest.fixture
def yard():
    m = bare(YardMission, 'substation_110kv', [1, 2, 3])
    m.ambient, m.speed, m.bays, m.trim = 22.0, 2.5, list(m.site.bays), {u: (0.0, 0.0) for u in (1, 2, 3)}
    m.titles, m.yard_rules, m.rules = m.site.titles(), m.load_rules('yard'), m.load_rules('thermal')
    m.fly = lambda uav, points, *_, **__: m.flown.append((uav, points)) or True
    m.flown, m.answers = [], {}

    def look(uav, area, items, tasks, close=False, pitch=0.0, state=()):
        out = []
        for t in tasks:
            for i in items:
                if t == 'lamp':
                    lamp = result(area, m.site.meters[i].device, 'switch', NORMAL)
                    lamp.kind = m.answers.get((m.site.meters[i].device, 'lamp'), m.site.expected[m.site.meters[i].device])
                    if isinstance(lamp.kind, list):
                        lamp.kind = lamp.kind.pop(0)
                    lamp.level = NORMAL if lamp.kind else UNKNOWN
                    out.append(lamp)
                    continue
                queue_ = m.answers.get((i, t))
                value = queue_.pop(0) if isinstance(queue_, list) else queue_
                x = result(area, i, t, NORMAL, 35.0 if t == 'temperature' else 0.0)
                x.detail = [] if t == 'temperature' else [0.0, 0.0]
                if t == 'meter':
                    x.value, x.detail = {'sf6': 0.60, 'leak': 0.70, 'oil': 55.0, 'level': 5.9}[m.site.meters[i].kind], [0.0, 0.0]
                if isinstance(value, tuple):
                    x.level, x.value, x.detail, x.confidence = value[0], value[1], [float(v) for v in value[2]], 0.5
                elif value is not None:
                    x.value = float(value)
                out.append(x)
        return out
    m.look = look
    return m


def visit(m, bay):
    m.visit(1, bay, m.site.stops(bay))
    keys = [(r.item, r.task) for r in m.results]
    assert len(set(keys)) == len(keys)              # 每一项只有一条结论
    return {(r.item, r.task): r for r in m.results}


def test_yard_normal(yard):
    found = visit(yard, '101')
    assert all(r.level == NORMAL for r in found.values())
    assert {k for k, _ in found} >= {'T1-A', 'T1-oil', 'T1-level', '101', '1011-B', 'F101-C-leak'}


def test_yard_problems(yard):
    """接头三相互相比；油位要和油温一起看；刀闸、开关和运行方式比；有问题的换到另一边再看，听第二次的"""
    yard.answers = {('TA131-B', 'temperature'): [92.0, 91.0], ('F131-A-leak', 'meter'): 1.0, ('1311-C', 'switch'): [(NORMAL, 9.0, (8.5, 9.5)), (NORMAL, 5.0, (5.0, 5.0))], ('131', 'lamp'): 'open'}
    found = visit(yard, '131')
    assert found['TA131-B', 'temperature'].level == SERIOUS and found['TA131-B', 'temperature'].close
    assert found['F131-A-leak', 'meter'].level == NOTICE
    assert found['1311-C', 'switch'].level == NORMAL and '第一次看是' in found['1311-C', 'switch'].text
    assert found['131', 'switch'].level == CRITICAL and '应该' in found['131', 'switch'].text
    yard.results = []
    yard.answers = {('T2-oil', 'meter'): 89.0, ('T2-level', 'meter'): 7.6}
    found = visit(yard, '102')
    assert found['T2-oil', 'meter'].level == SERIOUS and found['T2-level', 'meter'].level == NORMAL       # 油热，油位高是对的


def test_yard_looks_clash(yard):
    """第一次很热、换到另一边看不热：看第三次。还是热就报，不热也不写正常；没看清就先按热的报。刀闸也一样"""
    joint = ('TA131-B', 'temperature')
    for third, level, words in ((91.0, SERIOUS, '被挡住'), (35.0, UNKNOWN, '三次里有一次'), ((UNKNOWN, float('nan'), ()), SERIOUS, '要核对')):
        yard.results, yard.answers = [], {joint: [92.0, 35.0, third], ('1311-C', 'switch'): [(NORMAL, 1.0, (1.0, 1.0))] * 3}
        found = visit(yard, '131')[joint]
        assert found.level == level and words in found.text
    yard.results, yard.answers = [], {('1311-C', 'switch'): [(NORMAL, 15.0, (14.0, 16.0)), (NORMAL, 1.0, (1.0, 1.0)), (NORMAL, 16.0, (16.0, 16.0))]}
    found = visit(yard, '131')['1311-C', 'switch']
    assert found.level == SERIOUS and found.value == pytest.approx(16.0) and '换到另一边看是' in found.text
    # 两次都有问题、角度差得多：有一次看错了，也听第三次的，不能就按第二次的写
    turned = lambda *angles: {('1311-C', 'switch'): [(NORMAL, v, (v, v)) for v in angles]}
    yard.results, yard.answers = [], turned(14.0, 90.0, 13.0)
    found = visit(yard, '131')['1311-C', 'switch']
    assert found.level == SERIOUS and found.value == pytest.approx(13.0) and '对不上' in found.text
    yard.results, yard.answers = [], turned(14.0, 90.0, 89.0)
    assert visit(yard, '131')['1311-C', 'switch'].level == CRITICAL
    yard.results, yard.answers = [], turned(14.0, 90.0, 50.0)           # 三次都不一样：按最严重的写，要核对
    found = visit(yard, '131')['1311-C', 'switch']
    assert found.level == CRITICAL and '三次看的都不一样' in found.text
    yard.results, yard.answers = [], {joint: [92.0, 91.0], **turned(-4.0, 4.0)}         # 两次都正常，角度差一点：就是正常
    assert visit(yard, '131')['1311-C', 'switch'].level == NORMAL
    yard.results, yard.answers = [], {joint: [110.0, 62.0, 108.0]}      # 两次都热、差得多：第三次说的是第一次对
    found = visit(yard, '131')[joint]
    assert found.value == pytest.approx(108.0) and '被挡住' in found.text


def test_yard_find_dial(yard):
    """表盘没有拍全，照着偏了多少转过去；下一块表直接先扣掉"""
    stop = next(s for s in yard.site.stops('131') if '131-sf6' in s.items)
    yard.answers = {('131-sf6', 'meter'): [(UNKNOWN, float('nan'), (0.05, -0.02)), (NORMAL, 0.61, (0.002, 0.0))]}
    out = yard.read(1, '131', stop)
    assert out[0].value == pytest.approx(0.61) and len(yard.flown) == 2
    assert yard.trim[1] == pytest.approx((0.052, -0.02))
    assert yard.flown[1][1][0].yaw == pytest.approx(stop.yaw + 0.05)
    yard.flown, yard.answers = [], {('131-sf6', 'meter'): (UNKNOWN, float('nan'), ())}          # 一直找不到：四周找一圈，然后算没看清
    assert yard.read(1, '131', stop)[0].level == UNKNOWN and 5 < len(yard.flown) <= 16
    assert len({round(points[0].position.x, 2) for _, points in yard.flown}) == 3               # 也往两边挪过：可能是被导线挡住了


def test_yard_where_the_offset_comes_from(yard):
    """看表先扣掉的偏差，从一排一排的设备上量，也告诉机载电脑；变压器顶上的套管太短、对得不准，不用它的"""
    plain, asked = yard.look, []

    def look(uav, area, items, tasks, **options):
        out = plain(uav, area, items, tasks, **options)
        for r in out:
            if r.task == 'temperature':
                r.detail = [0.3, 0.3] if yard.site.joints[r.item].kind == 'bushing' else [0.05, -0.02]
        if 'meter' in tasks:
            asked.append((items[0], tuple(round(float(v), 3) for v in options['state'])))
        return out
    yard.look = look
    visit(yard, '102')
    assert {'T2-oil', 'T2-level', '102-sf6', 'F102-A-leak'} <= {i for i, _ in asked} and {s for _, s in asked} == {(0.05, -0.02)}


def test_yard_sign_plate(yard):
    """表读出来了、旁边的分合指示牌没看清：再看一次，表用第一次的"""
    stop = next(s for s in yard.site.stops('131') if '131-sf6' in s.items)
    yard.answers = {('131-sf6', 'meter'): [(NORMAL, 0.61, (0.04, 0.0)), (UNKNOWN, float('nan'), (0.0, 0.0)), (NORMAL, 0.44, (0.0, 0.0))], ('131', 'lamp'): ['', '', 'closed']}
    meter, plate = yard.read(1, '131', stop)
    assert meter.value == pytest.approx(0.61) and (plate.item, plate.level, plate.kind) == ('131', NORMAL, 'closed')
    assert len(yard.flown) == 3 and yard.flown[1][1][0].yaw == pytest.approx(stop.yaw + 0.04)        # 先转正，再往旁边挪
    yard.flown, yard.answers = [], {('131', 'lamp'): [''] * 20}             # 一直看不清：挪两次就算了
    meter, plate = yard.read(1, '131', stop)
    assert meter.level == NORMAL and plate.level == UNKNOWN and len(yard.flown) == 3


def test_yard_two_unsure_looks(yard):
    """刀闸两次都看得不大清楚：角度一样就算看清了，不一样就换个地方看第三次，再对不上才算没看成"""
    unsure = lambda *angles: [(UNKNOWN, a, (a - 1.0, a + 1.0)) for a in angles]
    yard.answers = {('1311-C', 'switch'): [(UNKNOWN, 14.0, (13.0, 15.0)), (UNKNOWN, 16.0, (16.0, 16.0)), (NORMAL, 0.0, (0.0, 0.0))], ('1311-A', 'switch'): unsure(1.0, 40.0, 70.0), ('1311-B', 'switch'): unsure(1.0, 40.0, 2.0)}
    found = visit(yard, '131')
    assert found['1311-C', 'switch'].level == SERIOUS and found['1311-C', 'switch'].value == pytest.approx(15.0) and '两次都' in found['1311-C', 'switch'].text
    assert found['1311-A', 'switch'].level == UNKNOWN and found['1311-B', 'switch'].level == NORMAL and found['1311-B', 'switch'].value == pytest.approx(1.5)


def test_yard_dead_camera(yard):
    """相机坏了：每一项都写没看成，没有一项写正常；不会在每块表前面转来转去地找"""
    def look(uav, area, items, tasks, **_):
        yard.blind[uav] += 1
        return [yard.unknown(uav, area, i, t, '没有能用的图') for t in tasks for i in items]
    keys = set(visit(yard, '131'))
    yard.results, yard.flown, yard.look = [], [], look
    found = visit(yard, '131')
    assert set(found) == keys and all(r.level == UNKNOWN for r in found.values()) and len(yard.flown) <= 3


# ---------- 储能站 ----------
class Sky:
    """假的天空：时间自己走，几架按直线飞。几个线程可以一起用"""

    def __init__(self, site, uavs):
        pads = {p.name: p.position for p in site.pads}
        self.t, self.lock, self.reference = 0.0, threading.Lock(), None
        self.states = {u: SimpleNamespace(position=Point(x=pads[f'H{u}'][0], y=pads[f'H{u}'][1], z=8.0), mode=UavState.HOLD, mode_name='') for u in uavs}
        self.pads = {u: Point(x=pads[f'H{u}'][0], y=pads[f'H{u}'][1], z=8.0) for u in uavs}
        self.going, self.targets, self.orders = {}, [], []

    def now(self):
        return self.t

    def mode(self, uav):
        return self.states[uav].mode

    def step(self, dt=0.05):
        with self.lock:
            self.t += dt
            for u, f in list(self.going.items()):
                p, q = self.states[u].position, f.points[f.reached].position
                d = math.dist((p.x, p.y, p.z), (q.x, q.y, q.z))
                k = 1.0 if d < 1e-6 else min(1.0, f.speed * dt / d)
                p.x, p.y, p.z = p.x + k * (q.x - p.x), p.y + k * (q.y - p.y), p.z + k * (q.z - p.z)
                if k >= 1.0:
                    f.reached += 1
                    if f.reached >= len(f.points):
                        f.done = f.success = True
                        del self.going[u]
                        if self.states[u].mode == UavState.RETURN:
                            self.states[u].mode = UavState.LANDED

    def wait(self, condition, timeout, wall=1e9):
        end = self.t + timeout
        while not condition():
            if self.t > end:
                return False
            self.step()
            time.sleep(0.0004)
        return True

    def sleep(self, seconds, wall=1e9):
        self.wait(lambda: False, seconds)

    def fly_path(self, uav, points, speed=0.0, rejoin=False, direct=False):
        flight = SimpleNamespace(points=points, reached=0, speed=speed or 5.0, done=False, success=False, message='')
        flight.cancel = lambda: self.stop(uav, flight)
        with self.lock:
            self.going[uav] = flight
        self.targets.append((self.t, uav, points[-1].position))
        return flight

    def stop(self, uav, flight):
        with self.lock:
            if self.going.get(uav) is flight:
                del self.going[uav]
                flight.done, flight.message = True, '被叫停了'

    def command(self, uav, command, **_):
        """返航：直着飞回自己的停机坪，到了就算落地。停在原地：正在返航的也停"""
        with self.lock:
            self.going.pop(uav, None)
            self.states[uav].mode = UavState.HOLD if command == UavCommand.Request.HOLD else UavState.RETURN
            if command == UavCommand.Request.HOME:
                self.going[uav] = SimpleNamespace(points=[SimpleNamespace(position=self.pads[uav])], reached=0, speed=5.0, done=False, success=False, message='')
        self.orders.append((self.t, uav, command))
        return True, ''

    def home(self, uavs=()):
        with self.lock:
            for u in uavs:
                self.going.pop(u, None)
                self.states[u].mode = UavState.LANDED
        return True, ''

    def form(self, *_, **__):
        return True, ''

    formed = staticmethod(lambda: True)
    wait_ready = staticmethod(lambda uavs, timeout: True)


def storage_of(uavs, hot=(), smoke=None, stopped=(), people=(), toward=0.0, drift=(), far=False, like=None, vague=(), dead=lambda uav, m: False, foggy=lambda uav, m: False, prepare=lambda m: None):
    """
        储能站任务，飞行和识别都是假的：站在哪里就看到哪里该看到的。far：30 m 以内就看得出冒烟、特别热，不然要走近了才看得出
        ---drift 是看着有烟、看不准是谁的舱，写 B4-south 就只有从南边看才像
        ---like 是烟像从各个舱冒出来的程度 {舱: 0 到 1}：(报警时、盯着看的第一个地方, 换的第二个地方)。最像的那个离得比 45 m 还远就是看不准。vague 是第一次看不清门的舱
        ---dead(几号机, 任务) 是相机坏了没有，foggy 是图拍到了、但是连舱都看不清
    """
    node = MagicMock()
    node.get_clock.return_value.now.return_value.to_msg.return_value = InspectionResult().header.stamp
    m = StorageMission(node, site_of('storage_station'), list(range(1, uavs + 1)), 22.0, toward, 0.0, 15.0)
    m.client = Sky(m.site, m.uavs)
    s, m.asked, vague = m.site, [], list(vague)

    def look(uav, area, items, tasks, close=False, pitch=0.0, state=(), tries=2):
        m.client.sleep(1.0)
        if dead(uav, m):
            m.blind[uav] += 1
            return [m.unknown(uav, area, i, t, '没有能用的图', close) for t in tasks for i in (items if t != 'person' else [''])]
        if foggy(uav, m):
            out = [result(area, items[0], t, NORMAL if t == 'person' else UNKNOWN) for t in tasks]
            m.blind[uav] = m.blind[uav] + 1 if m.vague(out) else 0
            return out
        m.blind[uav] = 0
        unit, eye = items[0], m.at(uav)
        clear = s.distance(unit, eye) < (30.0 if far else 13.0) or m.danger is not None
        m.asked.append((m.client.now(), uav, unit, tuple(tasks)))
        out, (parts, doors) = [], s.seen_from(unit, eye)
        if 'temperature' in tasks and clear:
            for k in parts:
                x = result(area, k, 'temperature', NORMAL, dict(hot).get(k, {'skin': 26.0, 'cooling': 22.5 if unit in stopped else 37.0, 'inverter': 33.0, 'transformer': 48.0, 'switchgear': 26.0}[s.parts[k].kind]))
                x.kind = s.parts[k].kind
                out.append(x)
        if 'door' in tasks and doors:
            x = result(area, f'{unit}-{s.doors[doors[0]].side}', 'door', UNKNOWN if unit in vague else NORMAL)
            x.detail = [-1.0, 0.0, 0.0, 0.0] if unit in vague else [0.0, -1.0, -1.0, -1.0] if tasks == ['door'] else [0.0] * 4         # 转过去对着看，别的门就看不全了
            vague[:] = [k for k in vague if k != unit]
            out.append(x)
        if 'smoke' in tasks:
            seen = smoke is not None and (s.distance(smoke, eye) < (30.0 if far else 13.0) or m.danger is not None and unit == smoke)
            x = result(area, smoke if seen else unit, 'smoke', CRITICAL if seen else NORMAL)
            x.kind = 'smoke' if seen else ''
            if not seen and (smoke or s.distance(unit, eye) < 13.0) and (unit in drift or f'{unit}-south' in drift and eye[1] < s.units[unit].y):
                x.level, x.kind = CRITICAL, 'drift'
            if like is not None and s.distance(smoke, eye) < 60.0:
                now = like[m.danger is not None and len(m.danger['looks']) >= 3]
                x.level, x.detail = CRITICAL, [now.get(k, 0.0) for k in m.cabins]
                x.item = max(m.cabins, key=lambda k: now.get(k, 0.0))
                x.kind = 'smoke' if s.distance(x.item, eye) < 45.0 else 'drift'
            out.append(x)
        if 'person' in tasks:
            near = [p for p in people if math.dist(p, eye[:2]) < 12.0 or (smoke and math.dist(p, eye[:2]) < 30.0 and 'door' not in tasks)]
            x = result(area, '', 'person', NOTICE if near else NORMAL, float(len(near)))
            x.detail = [float(v) for p in near for v in p]
            out.append(x)
        return out
    m.look = look
    prepare(m)
    m.run()
    return m, {(r.item, r.task): r for r in m.results}


@pytest.mark.parametrize('uavs', [1, 3])
def test_storage_normal(uavs):
    """没有险情：每一块地方、每一面门都有结论，停了的液冷机组、发热的舱体找得出来；先看远的"""
    m, found = storage_of(uavs, hot={'B2-north': 40.0}.items(), stopped=['A2'])
    assert {k for k, t in found if t == 'temperature'} == set(m.site.parts)
    assert {k for k, r in found.items() if r.level != NORMAL} == {('B2-north', 'temperature'), ('A2-cooling', 'temperature')}
    assert m.danger is None and '没有发现冒烟' in m.summary[0]
    first = m.asked[0][2]
    assert m.site.units[first].x > 40.0


@pytest.mark.parametrize('uavs', [1, 2, 3, 5])
def test_storage_danger_drill(uavs):
    """冒烟：都退到警戒范围外面，别的舱接着看完，里面的不去看；盯着的那架在上风侧；附近的人写出来"""
    m, found = storage_of(uavs, hot={'B6-south': 82.0}.items(), smoke='B6', people=[(53.6, 28.4), (2.5, 27.2)])
    away = float(m.site.danger['away'])
    d = m.danger
    assert d['unit'] == 'B6' and d['clear'] is not None and d['clear'] - d['at'] < 25.0
    assert all(m.site.distance('B6', (p.x, p.y)) >= away for t, _, p in m.client.targets if t > d['clear'])         # 换了地图以后，谁也不往里面飞
    r = found['B6', 'smoke']            # 假的飞机走直线，不会绕路，所以这里不查 closest；绕路在 uav_core 的 test_map 里查
    assert r.level == CRITICAL and len(r.detail) == 7 and '在冒烟' in r.text and d['looks']
    far = [u for u in m.site.units if m.site.distance('B6', m.site.middle(u)) > away + 11.0]
    assert all((k, 'temperature') in found and found[k, 'temperature'].level == NORMAL for u in far for k in m.site.units[u].parts)
    assert all(r.level != NORMAL for (k, t), r in found.items() if t == 'cabin')
    watcher = [p for t, u, p in m.client.targets if t > d['clear'] and u == d['uav']][0]
    assert watcher.x < m.site.units['B6'].x
    people = {tuple(round(v, 1) for v in r.detail): r for r in m.results if r.task == 'person' and r.detail}
    assert people[53.6, 28.4].level == CRITICAL and people[2.5, 27.2].level == NOTICE
    assert '险情' in m.summary[0] and '1 个人' in m.summary[2]


def test_storage_retreat_again():
    """往外退的那一段被叫停了、没有飞成：再催它退，不能一直停在里面"""
    broken = []

    def prepare(m):
        fly = m.client.fly_path

        def flaky(uav, points, **options):
            flight = fly(uav, points, **options)
            if m.danger is not None and not m.clear.is_set() and m.inside(uav) and broken.count(uav) < 2:       # 每一架头两次都退不成
                broken.append(uav)
                m.client.stop(uav, flight)
            return flight
        m.client.fly_path = flaky
    m, found = storage_of(3, smoke='B6', prepare=prepare)
    d = m.danger
    assert broken and d['clear'] - d['at'] < 25.0 and found['B6', 'smoke'].level == CRITICAL
    assert not any('还没有退出去' in line for _, line in m.log)


def test_storage_called_back():
    """报警的时候已经在返航的那架：返航的路是按原来的地图定的，会从警戒范围里穿过去。要叫停、退出去、换了地图再回去"""
    seen = []

    def prepare(m):
        alarm = m.alarm

        def late(uav, unit, why, like, stop):
            other = next(u for u in m.uavs if u != uav)
            m.client.stop(other, m.client.going.get(other))
            m.left, m.blind[other] = [], 1          # 让它自己先回去
            m.client.wait(lambda: m.client.mode(other) == UavState.RETURN, 60.0)
            p = m.client.states[other].position
            p.x, p.y = 40.0, 30.0                   # 正飞在警戒范围里
            seen.append(other)
            alarm(uav, unit, why, like, stop)
        m.alarm = late
    m, found = storage_of(2, smoke='B6', far=True, prepare=prepare)
    d, other = m.danger, seen[0]
    orders = [(t, c) for t, u, c in m.client.orders if u == other]
    assert [c for _, c in orders] == [UavCommand.Request.HOME, UavCommand.Request.HOLD, UavCommand.Request.HOME] and orders[2][0] >= d['clear']
    out = [p for t, u, p in m.client.targets if u == other and d['at'] <= t <= d['clear']]
    assert out and all(m.site.distance('B6', (p.x, p.y)) >= float(m.site.danger['away']) for p in out)
    assert 0.0 < d['clear'] - d['at'] < 25.0 and not any('还没有退出去' in line for _, line in m.log)


def test_storage_called_off():
    """正要去看的那一段因为险情被叫停了，不是飞不到：都退好以后接着去看，不能少看一个角"""
    for _ in range(3):
        m, found = storage_of(3, smoke='B6', far=True)
        assert all(m.done[u] == {0, 1} for u in m.site.units if all(m.allowed(s) for s in m.site.stops(u)))


def test_storage_look_spoiled_by_retreat():
    """正看着的时候被叫着往外退，那一眼没有看成：不怪相机，退好了接着去看别的舱，不能就这样回去了"""
    pushed = []

    def prepare(m):
        alarm, retreat = m.alarm, m.retreat

        def late(uav, unit, why, like, stop):
            if m.danger is None:
                other = next(u for u in m.uavs if u != uav)
                p = m.client.states[other].position
                p.x, p.y = 40.0, 30.0               # 报警的时候正在警戒范围里看着
                pushed.append(other)
            alarm(uav, unit, why, like, stop)

        def shaken(uav):
            retreat(uav)
            if pushed == [uav]:
                m.blind[uav] = 2                    # 一边退一边拍，两眼都没有看成
                pushed.append(0)
        m.alarm, m.retreat = late, shaken
    m, found = storage_of(3, smoke='B6', far=True, prepare=prepare)
    assert pushed[1:] == [0] and not any('看不清，先回去' in line for _, line in m.log)
    assert all(m.done[u] == {0, 1} for u in m.site.units if all(m.allowed(s) for s in m.site.stops(u)))


def test_storage_wind_unknown():
    """不知道风向也一样：退出去、换两个地方盯着看、写报告"""
    m, found = storage_of(2, hot={'B6-south': 82.0}.items(), smoke='B6', toward=None, people=[(53.6, 28.4)])
    assert m.danger['unit'] == 'B6' and found['B6', 'smoke'].level == CRITICAL and {k.place for k in m.danger['looks']} == {1, 2}
    assert all(m.site.distance('B6', (p.x, p.y)) >= float(m.site.danger['away']) for t, _, p in m.client.targets if t > m.danger['clear'])


def test_storage_look_ahead():
    """去远处的舱，路上先停下来往前看：舱在冒烟，没有走近就发现了"""
    m, found = storage_of(3, smoke='B6', far=True)
    assert m.danger['unit'] == 'B6' and m.asked[0][3] == ('smoke', 'temperature', 'person')
    assert min(m.site.distance('B6', (p.x, p.y)) for _, u, p in m.client.targets if u == m.danger['uav']) > 26.0
    assert all(k.split('-')[0] != 'B6' for k, t in found if t == 'temperature')
    m, found = storage_of(3, hot={'B6-south': 82.0, 'B6-west': 82.0}.items(), far=True)         # 不冒烟、外面特别热，也一样
    assert m.danger['unit'] == 'B6' and '82' in m.danger['why'] and m.danger['at'] - m.start < 25.0
    m.danger['looks'] = [SimpleNamespace(smoke=True)]           # 先看到热、后来盯着看又看到了烟，两样都写
    assert m.why() == '外面有 82 度，在冒烟'


def test_storage_unclear_smoke_from_far():
    """很远就看到有烟、看不准是哪个舱的：先飞到最像的那个舱的上风侧看清楚，再报警"""
    m, found = storage_of(1, smoke='B6', like=[{'B6': 0.6, 'B5': 0.4}] * 2)
    assert m.danger['unit'] == 'B6' and m.chasing is None and m.chased == {'B6'}
    first = [p for t, _, p in m.client.targets if t < m.danger['at']][-1]
    assert m.site.distance('B6', (first.x, first.y)) == pytest.approx(28.0) and first.x < 56.0


def test_storage_false_smoke():
    """只有一个地方看着像是有烟，换个地方看没有：不报险情，写成要请人核对"""
    m, found = storage_of(1, drift=['B4-south'])
    assert m.danger is None and found['B4', 'smoke'].level == UNKNOWN and '核对' in found['B4', 'smoke'].text and '没有发现冒烟' in m.summary[0]
    assert all(r.level == NORMAL for (k, t), r in found.items() if t == 'smoke' and k != 'B4')


def test_storage_two_suspects():
    """报警的时候分不清是 B5 还是 B6：都围起来；换一个地方看，看出来是 B6，再缩小，原来去不了的舱接着看完，结论写在 B6 上"""
    m, found = storage_of(3, smoke='B6', far=True, like=({'B5': 0.6, 'B6': 0.55}, {'B5': 0.3, 'B6': 0.7}))
    d, away = m.danger, float(m.site.danger['away'])
    small = next(t for t, line in m.log if '警戒范围缩小' in line)
    assert d['unit'] == 'B6' and d['units'] == ['B6'] and d['sure'] and found['B6', 'smoke'].level == CRITICAL
    assert any('险情！' in line and '也可能是' in line and 'B6' in line for _, line in m.log) and (('B5', 'smoke') not in found or found['B5', 'smoke'].level == NORMAL)
    assert all(min(m.site.distance(u, (p.x, p.y)) for u in ('B5', 'B6')) >= away for t, _, p in m.client.targets if d['clear'] < t < small)
    opened = [u for u in m.site.units if any(m.site.distance('B5', k.position) < away + 1.0 < m.site.distance('B6', k.position) for k in m.site.stops(u))]
    assert opened and all(k in m.done[u] for u in opened for k, stop in enumerate(m.site.stops(u)) if m.allowed(stop))


def test_storage_never_sure():
    """换了地方看还是分不清：都围着，报告里都写，不能只说一个"""
    m, found = storage_of(2, smoke='B6', far=True, like=[{'B5': 0.6, 'B6': 0.62}] * 2)
    assert m.danger['units'] == ['B6', 'B5'] and found['B6', 'smoke'].level == CRITICAL and found['B5', 'smoke'].level == UNKNOWN
    assert '也可能是 B5' in m.summary[0] and '分不清' in found['B5', 'smoke'].text


def test_storage_wrong_cabin():
    """报警的时候认错了舱，真的那个也没有围起来：换一个地方看就看得出是 B6 不是 B5，警戒范围跟着改过来，结论写在 B6 上"""
    m, found = storage_of(3, smoke='B6', far=True, like=({'B5': 0.6, 'B6': 0.4}, {'B5': 0.1, 'B6': 0.9}))
    assert m.danger['unit'] == 'B6' and found['B6', 'smoke'].level == CRITICAL and m.danger['looks'] and any('警戒范围改过来' in line for _, line in m.log)
    assert found.get(('B5', 'smoke')) is None or found['B5', 'smoke'].level != CRITICAL
    assert all(m.site.distance('B6', (p.x, p.y)) >= float(m.site.danger['away']) for t, _, p in m.client.targets if t > m.danger['clear'])


def test_storage_which_cabin():
    """认是哪个舱：看不到烟的几次不算；外面特别热的那个就是它，不用改；像的程度差得不多的先都围起来，最多三个"""
    m = StorageMission(MagicMock(), site_of('storage_station'), [1], 22.0, 0.0)
    look = lambda hot: SimpleNamespace(hot=hot)
    likes = lambda **v: {k: v.get(k, 0.1) for k in m.cabins}
    m.danger = {'unit': 'B4', 'why': '在冒烟', 'like': likes(B4=0.45, B3=0.35), 'looks': [look(math.nan), look(28.0)]}
    assert m.which([[likes(B3=0.6, B4=0.3)] * 3, [{}, {}, {}]])[0] == 'B3'
    assert m.which([[{}, {}, {}], [{}, {}, {}]])[0] == 'B4' and m.which([[likes(B4=0.6, B3=0.55)] * 3, [{}]])[0] == 'B4'
    m.danger['looks'].append(look(75.0))
    assert m.which([[likes(B3=0.6, B4=0.3)] * 3, [{}, {}, {}]]) == ('B4', {})
    south = SimpleNamespace(position=[36.0, 4.0, 11.0], yaw=0.5 * math.pi)          # 从南边正对着 B4 看，左右两个都在画面里
    assert m.suspects('B4', likes(B4=0.5, B3=0.36, B5=0.34), south) == ['B4', 'B3'] and m.suspects('B4', {}, south) == ['B4']
    assert m.suspects('B4', likes(B4=0.5, B3=0.4, B5=0.45, B2=0.38), south) == ['B4', 'B5', 'B3']
    close = SimpleNamespace(position=[29.0, 24.0, 8.0], yaw=math.atan2(8.0, 7.0))    # 离得近，只看得到 B4：风往 x 正方向吹，上风侧的 B3 不在画面里，也可能是它
    assert m.suspects('B4', likes(B4=0.5), close) == ['B4', 'B3']
    m.toward = math.pi
    assert m.suspects('B4', likes(B4=0.5), close) == ['B4', 'B5'] and m.suspects('B4', likes(B4=0.5), south) == ['B4']
    m.toward = None                                                                 # 不知道风向：两边的都算
    assert m.suspects('B4', likes(B4=0.5), close) == ['B4', 'B3', 'B5']


def test_storage_vague_door():
    """有一扇门没有拍全：站在原来的地方转过去对着它再看一次，和刚才看到的合起来"""
    m, found = storage_of(1, vague=['A3'])
    assert found['A3-south', 'door'].level == NORMAL and found['A3-north', 'door'].level == NORMAL
    k = next(k for k, (_, _, u, t) in enumerate(m.asked) if u == 'A3' and t == ('door',))
    when, before = m.asked[k][0], m.asked[k - 1][0]
    turned = [p for t, _, p in m.client.targets if before <= t < when]
    assert len(turned) == 1 and any(math.dist((turned[0].x, turned[0].y), s.position[:2]) < 0.01 for s in m.site.stops('A3'))
    assert sorted(next(r for r in m.results if r.item.startswith('A3-') and r.task == 'door').detail) == [0.0] * 4


def test_storage_alarm_before_doors():
    """一眼里又看到冒烟、又有门没看清：先报警、先撤，不再转过去看门"""
    m, found = storage_of(1, smoke='B6', vague=['B6'])
    assert m.danger['unit'] == 'B6' and not any(u == 'B6' and t == ('door',) for _, _, u, t in m.asked)


def test_storage_drifting_smoke():
    """看到有烟、看不出来是哪个舱的：后来知道是 A3 的，那个舱就不算有问题；两个角看都有、一直不知道是谁的，要写出来"""
    m, found = storage_of(1, smoke='A3', drift=['B6'])          # 先看远的，所以先看 B6
    assert m.danger['unit'] == 'A3' and found['B6', 'smoke'].level == NORMAL and 'A3' in found['B6', 'smoke'].text
    m, found = storage_of(1, drift=['B6'])
    assert m.danger is None and found['B6', 'smoke'].level == CRITICAL and '看不出来是哪个舱' in m.summary[0]


@pytest.mark.parametrize('how', ['dead', 'foggy'])
def test_storage_dead_camera(how):
    """有一架的相机坏了，或者镜头脏了：看不清就不靠近，先回去，它拿的舱别的看完；全都看不清，就一个舱都不能算没事"""
    m, found = storage_of(3, **{how: lambda uav, _: uav == 2})
    assert {k for k, t in found if t == 'temperature'} == set(m.site.parts) and all(r.level == NORMAL for r in found.values()) and not m.left
    stops = [s.position for u in m.site.units for s in m.site.stops(u)]
    assert not any(math.dist((p.x, p.y, p.z), s) < 0.5 for _, u, p in m.client.targets if u == 2 for s in stops)
    m, found = storage_of(2, **{how: lambda *_: True})
    assert {k for k, t in found} == set(m.site.units) and all(r.level == UNKNOWN for r in found.values()) and f'{len(m.site.units)} 个舱没有看成' in m.summary[0]


def test_storage_camera_dies_watching():
    """盯着看的时候相机坏了：没有看成的不能写成“没有再看到烟”"""
    for n, words in ((2, '看了 2 次，2 次有烟'), (0, '没有盯着看成')):
        m, found = storage_of(1, smoke='B6', far=True, dead=lambda _, m: m.danger is not None and len(m.danger['looks']) >= n)
        text = found['B6', 'smoke'].text
        assert words in text and '没有再看到烟' not in text and any('请人马上去看着' in line for _, line in m.log)


def test_storage_hot_only():
    """没有烟、舱体外面特别热，也算险情"""
    m, found = storage_of(3, hot={'A6-roof': 63.0}.items())
    assert m.danger['unit'] == 'A6' and '63 度' in found['A6', 'smoke'].text and '冒烟' not in m.summary[0]
    assert found['A6', 'smoke'].level == CRITICAL
