import os
import queue
import threading
from types import SimpleNamespace

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point

from uav_inspection.line_mission import LineMission
from uav_inspection.room_mission import RoomMission
from uav_interfaces.msg import InspectionResult, UavState
from uav_perception.thermal import NORMAL, NOTICE, SERIOUS, UNKNOWN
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

    def fly_path(self, uav, points, rejoin=False):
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
    with open(os.path.join(get_package_share_directory('uav_perception'), 'config', 'thermal.yaml'), encoding='utf-8') as f:
        m.rules = yaml.safe_load(f)
    return m


def result(area, item, task, level=NORMAL, value=24.0, close=False):
    return InspectionResult(area=area, item=item, task=task, level=level, value=value, close=close, text='', position=Point())


@pytest.fixture
def line():
    m = bare(LineMission, 'line_220kv', [1])
    m.ambient, m.close_look, m.first, m.jobs, m.scout = 18.0, True, {}, queue.Queue(), 1
    m.hot, m.blind = {}, {}         # 线夹多少度；(绝缘子串, 项目) 还要看不清几次

    def look(uav, area, items, tasks, close=False):
        out = []
        for t in tasks:
            level = NORMAL
            if m.blind.get((items[0], t), 0) > 0:
                m.blind[(items[0], t)] -= 1
                level = UNKNOWN
            out.append(result(area, items[0], t, level, m.hot.get(items[0], 24.0), close))
        return out

    m.look = look
    return m


def survey(m, sides):
    """第一遍只看得到 sides 这几侧，再把要抵近的都看完"""
    for s in m.site.strings:
        m.first[s.id] = {r.task: r for r in m.look(1, s.tower, [s.id], ['insulator', 'temperature'])} if s.side in sides else {}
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


def test_look_again(line):
    """第一次抵近没有看清其中一项，再看一次；一直看不清的写“没看清”"""
    line.blind = {('T1-L0', 'insulator'): 2, ('T1-L1', 'temperature'): 9}
    found = survey(line, 'LR')
    assert found[('T1-L0', 'insulator')].level == NORMAL and found[('T1-L0', 'insulator')].close
    assert found[('T1-L1', 'temperature')].level == UNKNOWN
    assert sum(r.level != NORMAL for r in found.values()) == 1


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
