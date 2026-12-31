import time
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest
import rclpy

from uav_fleet.fleet_client import FleetClient

"""
    仿真早就开着、任务后启动：收到第一条 /clock 以前时间是 0，之后一下子跳到仿真已经走了多久
    ---跳之前开始计时的，用时会多算，超时会马上到
"""

LATE = 0.3      # 过多久才收到仿真时间 s


@pytest.fixture
def client():
    rclpy.init()
    begin = time.time()
    node = MagicMock()

    def now():
        spent = time.time() - begin
        return SimpleNamespace(nanoseconds=int(1e9 * (600.0 + spent)) if spent > LATE else 0)
    node.get_clock.return_value.now = now
    c = FleetClient(node)
    c.begin = begin
    yield c
    rclpy.try_shutdown()


def test_timeout_starts_with_clock(client):
    """仿真已经走了 600 s，等 1 s 的不能一收到时间就算超时"""
    assert client.wait(lambda: time.time() - client.begin > 2.0 * LATE, 1.0)
    begin = time.time()
    assert not client.wait(lambda: False, 0.2)
    assert 0.15 < time.time() - begin < 1.0


def test_sleep_starts_with_clock(client):
    client.sleep(0.2)
    assert time.time() - client.begin > LATE + 0.15


def test_ready_needs_clock(client):
    """飞机都准备好了，仿真时间还没有收到，也要等：任务从这时候开始计时"""
    client.states = {u: SimpleNamespace(available=True, message='') for u in (1, 2)}
    assert '/clock' in client.not_ready([1, 2])
    assert client.wait_ready([1, 2], 5.0) and client.now() > 600.0
    assert client.not_ready([1, 2]) == '' and '3 号 没有消息' in client.not_ready([1, 2, 3])


def test_no_clock_at_all(client):
    """一直没有仿真时间，按真的时间放弃，不会一直等下去"""
    client.now = lambda: 0.0
    begin = time.time()
    assert not client.wait(lambda: False, 1.0, wall=0.3)
    assert time.time() - begin < 1.0
