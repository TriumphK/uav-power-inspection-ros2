import math
import os

import cv2
import numpy as np
import pytest
import yaml

from uav_landing.markers import cabinet_label, enlarge
from uav_perception import insulator, person, thermal
from uav_perception.camera import Camera, yaw_rotation
from uav_perception.panel import PanelReader
from uav_perception.string_painter import paint
from uav_sites.panels import PANELS

SHARE = os.path.join(os.path.dirname(__file__), '..')
with open(os.path.join(SHARE, 'config', 'thermal.yaml'), encoding='utf-8') as f:
    RULES = yaml.safe_load(f)


def test_camera():
    """正前方的点在图的中间，左边的在左边，高的在上面"""
    c = Camera.from_fov(480, 360, 1.0).place([1.0, 2.0, 3.0], yaw_rotation(math.pi / 2.0))
    uv, depth = c.project([[1.0, 7.0, 3.0], [0.0, 7.0, 3.0], [1.0, 7.0, 4.0], [1.0, -3.0, 3.0]])
    assert uv[0] == pytest.approx([240.0, 180.0])
    assert uv[1][0] < 240.0 and uv[2][1] < 180.0
    assert depth[0] == pytest.approx(5.0) and depth[3] < 0.0
    ray = c.ray(*uv[1])
    assert ray[0] / ray[1] == pytest.approx(-1.0 / 5.0)


# ---------- 测温 ----------
def test_clamp_rules():
    """DL/T 664-2025：输电导线的连接器"""
    r = RULES['clamp']

    def level(hot, others, ambient=20.0):
        return thermal.judge_clamp(hot, others, ambient, r)[0]

    assert level(26.0, [25.0, 25.0]) == thermal.NORMAL
    assert level(34.0, [21.0, 21.0]) == thermal.NORMAL          # 温升不到 15 K，不判断
    assert level(40.0, [30.0, 30.0]) == thermal.NOTICE          # δ = 50%
    assert level(75.0, [30.0, 30.0]) == thermal.SERIOUS         # δ = 82%
    assert level(110.0, [90.0, 90.0]) == thermal.SERIOUS        # δ 小，但是温度超过 100 度
    assert level(120.0, [24.0, 24.0]) == thermal.CRITICAL       # δ = 96%，而且超过 100 度
    assert level(99.0, [22.0, 22.0]) == thermal.SERIOUS         # δ = 97%，没有超过 100 度
    assert level(145.0, [130.0, 130.0]) == thermal.CRITICAL
    assert level(40.0, []) == thermal.UNKNOWN                   # 热了不少，又没有别的相可以比，要人去看
    assert level(30.0, []) == thermal.NORMAL
    assert level(105.0, []) == thermal.SERIOUS


def test_surface_rules():
    r = RULES['surface']
    assert thermal.judge_surface(30.0, [28.0, 28.0, 27.0], 27.0, r)[0] == thermal.NORMAL
    assert thermal.judge_surface(41.0, [28.0, 28.0], 28.0, r)[0] == thermal.NOTICE
    assert thermal.judge_surface(88.0, [], 27.0, r)[0] == thermal.CRITICAL       # 没有同类，和旁边比


def test_hottest():
    image = np.full((60, 80), 29815, np.uint16)
    image[20:24, 30:34] = 35000
    image[50, 70] = 60000       # 在看的范围外面
    celsius = thermal.to_celsius(image)
    value, spot = thermal.hottest(celsius, (10, 10, 60, 40))
    assert value == pytest.approx(76.85, abs=0.01)
    assert 29 <= spot[0] <= 34 and 19 <= spot[1] <= 24


# ---------- 柜面 ----------
def draw_panel(kind, state, tag=7, density=200):
    """按 panels.py 画一个柜面，只画要看的东西"""
    panel = PANELS[kind]
    image = np.full((int(2.3 * density), int(0.8 * density), 3), 190, np.uint8)

    def at(x, z):
        return int(round((x + 0.4) * density)), int(round((2.3 - z) * density))

    n = int(panel.label_size * density) // 10 * 10
    x, y = at(*panel.label)
    image[y - n // 2:y - n // 2 + n, x - n // 2:x - n // 2 + n] = enlarge(cabinet_label(tag, 10), n // 10)[..., None]
    for lamp in panel.lamps:
        k = 1.0 if state[lamp.name] else 0.2
        cv2.circle(image, at(lamp.x, lamp.z), int(0.5 * lamp.size * density), tuple(k * c for c in lamp.color[::-1]), -1, cv2.LINE_AA)
    if panel.knob:
        c, r = at(panel.knob.x, panel.knob.z), 0.5 * panel.knob.size * density
        a = math.radians(panel.knob.places[state['knob']])
        cv2.circle(image, c, int(r), (35, 35, 35), -1, cv2.LINE_AA)
        cv2.line(image, c, (int(c[0] + 0.85 * r * math.sin(a)), int(c[1] - 0.85 * r * math.cos(a))), (240, 240, 240), 3, cv2.LINE_AA)
    return image


@pytest.mark.parametrize('kind,change', [('switch', {}), ('switch', {'closed': False, 'open': True}), ('switch', {'alarm': True, 'knob': 'local'}),
                                         ('relay', {}), ('relay', {'run': False, 'trip': True})])
def test_panel(kind, change):
    """斜着看、变暗、有噪声，也要读得对"""
    state = dict(PANELS[kind].normal, **change)
    front = draw_panel(kind, state)
    rng = np.random.default_rng(1)
    h, w = front.shape[:2]
    source = np.float32([[0, 0], [w, 0], [w, h], [0, h]])
    target = np.float32([[150, 20], [285, 5], [290, 350], [145, 340]])
    view = cv2.warpPerspective(front, cv2.getPerspectiveTransform(source, target), (480, 360), flags=cv2.INTER_AREA, borderValue=(90, 95, 95))
    view = np.clip(view * 0.75 + rng.normal(0, 4, view.shape), 0, 255).astype(np.uint8)
    reader = PanelReader()
    found = reader.find(view)
    assert list(found) == [7]
    got, sure = reader.read(view, found[7], kind)
    assert got == state
    assert sure > 0.2


# ---------- 绝缘子 ----------
def test_decode():
    """上面的吊环被看成“缺了一片”，也不能数错"""
    discs, step = 14, insulator.PITCH // insulator.STRIDE
    label = np.full((discs + 2 * insulator.EDGE) * step, insulator.NONE)
    first = insulator.EDGE * step
    label[first:first + discs * step] = insulator.GOOD
    label[first - step:first] = insulator.MISSING           # 吊环
    label[first + 5 * step:first + 6 * step] = insulator.MISSING
    label[first + 8 * step:first + 10 * step] = insulator.BURNT
    score = np.full((4, label.size), 0.04)
    score[label, np.arange(label.size)] = 0.88
    r = insulator.decode(score, discs)
    assert r['seen'] and r['missing'] == [6] and r['burnt'] == [9, 10]
    assert not insulator.decode(np.full((4, label.size), 0.25), discs)['seen']


def test_cut_strip():
    """拉直以后，第一片、最后一片的中心在该在的地方"""
    image = np.zeros((360, 480, 3), np.uint8)
    c = Camera.from_fov(480, 360, 0.87).place([0.0, 0.0, 20.0], yaw_rotation(0.0))
    first, last = [10.0, 0.4, 21.0], [10.0, 0.4, 19.1]
    uv, _ = c.project([first, last])
    for u, v in uv:
        cv2.circle(image, (int(round(u)), int(round(v))), 2, (255, 255, 255), -1)
    strip, _ = insulator.cut_strip(image, c, first, last, 14)
    rows = np.flatnonzero(strip[:, insulator.WIDTH // 2, 0] > 128)
    assert abs(rows.min() - (insulator.EDGE + 0.5) * insulator.PITCH) < 6
    assert abs(rows.max() - (insulator.EDGE + 13.5) * insulator.PITCH) < 6
    assert insulator.cut_strip(image, c, [10.0, 9.0, 21.0], [10.0, 9.0, 19.1], 14)[0] is None        # 在画面外面


def test_insulator_model():
    """网络在没见过的合成图上：缺的、烧的大多找得到，好的很少认错"""
    checker = insulator.InsulatorChecker(os.path.join(SHARE, 'models', 'insulator.onnx'))
    rng = np.random.default_rng(77)
    found = total = wrong = good = 0
    for _ in range(60):
        strip, label = paint(rng, 14)
        r = checker.check([strip], 14)
        rows = np.flatnonzero(label != insulator.NONE)
        for i, part in enumerate(np.array_split(label[rows], 14), 1):
            kind = int(np.bincount(part).argmax())
            if kind == insulator.GOOD:
                good += 1
                wrong += i in r['missing'] or i in r['burnt']
            else:
                total += 1
                found += i in (r['missing'] if kind == insulator.MISSING else r['burnt'])
    assert found >= 0.8 * total and wrong <= 0.05 * good


# ---------- 人 ----------
def test_person_model():
    """空画面里没有人，网络能读、能算"""
    detector = person.PersonDetector(os.path.join(SHARE, 'models', 'yolox_nano.onnx'))
    assert detector.find(np.full((360, 480, 3), 120, np.uint8)) == []


def test_person_locate():
    c = Camera.from_fov(480, 360, 1.2).place([0.0, 0.0, 1.6], yaw_rotation(0.0))
    uv, _ = c.project([[4.0, 1.0, 0.0], [4.0, 1.0, 1.7]])
    box = (uv[0, 0] - 20.0, uv[1, 1], uv[0, 0] + 20.0, uv[0, 1])
    assert person.locate(c, box) == pytest.approx((4.0, 1.0), abs=0.1)
