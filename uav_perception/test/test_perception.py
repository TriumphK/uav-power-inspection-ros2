import math
import os

import cv2
import numpy as np
import pytest
import yaml

from uav_landing.markers import cabinet_label, enlarge
from uav_perception import blade, blade_painter, insulator, person, solar, thermal
from uav_perception.camera import OPTICAL, Camera, pitch_rotation, yaw_rotation
from uav_perception.inspector import Frame, Inspector
from uav_perception.panel import PanelReader
from uav_perception.string_painter import paint
from uav_sites import load_site
from uav_sites.panels import PANELS

SHARE = os.path.join(os.path.dirname(__file__), '..')


def site(name):
    path = os.path.join(SHARE, '..', 'uav_sites', 'config', name + '.yaml')
    if not os.path.isfile(path):
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('uav_sites'), 'config', name + '.yaml')
    return load_site(path)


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


def test_gimbal_camera():
    """云台往下转 60 度：画面中间对着斜下方 60 度，镜头的位置不变"""
    level = Camera.from_fov(480, 360, 1.0, [0.2, 0.0, -0.1]).place([0.0, 0.0, 10.0], yaw_rotation(0.3))
    down = Camera.from_fov(480, 360, 1.0, [0.2, 0.0, -0.1]).place([0.0, 0.0, 10.0], yaw_rotation(0.3), math.radians(60.0))
    assert down.t == pytest.approx(level.t)
    ray = down.ray(240.0, 180.0)
    assert math.degrees(math.asin(-ray[2])) == pytest.approx(60.0) and math.atan2(ray[1], ray[0]) == pytest.approx(0.3)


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


# ---------- 光伏组件 ----------
def paste(picture, density, camera, corners, color):
    """把画好的一张平面（每米 density 个像素）按相机的位姿贴到图上。corners 是这张图左上、右上、右下、左下在 map 里的位置"""
    h, w = picture.shape[:2]
    uv, depth = camera.project(corners)
    assert (depth > 0.5).all()
    m = cv2.getPerspectiveTransform(np.array([[0, 0], [w, 0], [w, h], [0, h]], np.float32) - 0.5, uv.astype(np.float32) - 0.5)
    return cv2.warpPerspective(picture, m, (camera.width, camera.height), flags=cv2.INTER_AREA, borderMode=cv2.BORDER_CONSTANT, borderValue=color)


def table_pictures(s, hot=(), warm=(), stripes=(), dirt=()):
    """一个支架的可见光（100 像素 / m）和温度（40 像素 / m）。正常的 50 度，边框凉一些"""
    size = (s.table_width, s.slope)
    color = np.full((int(size[1] * 100), int(size[0] * 100), 3), (120, 118, 112), np.uint8)
    heat = np.full((int(size[1] * 40), int(size[0] * 40)), 30.0, np.float32)

    def box(c, k, density, inset=0.0):
        u0, v0, u1, v1 = s.cell_box(c, k)
        return int((u0 + inset) * density), int((size[1] - v1 + inset) * density), int((u1 - inset) * density), int((size[1] - v0 - inset) * density)
    for k in (0, 1):
        for c in range(s.columns):
            x0, y0, x1, y1 = box(c, k, 100)
            color[y0:y1, x0:x1] = (205, 206, 206)
            x0, y0, x1, y1 = box(c, k, 100, 0.03)
            color[y0:y1, x0:x1] = (74, 44, 26)
            for x in np.linspace(x0, x1, 7)[1:-1]:
                cv2.line(color, (int(x), y0), (int(x), y1), (112, 88, 72), 1)
            cv2.line(color, (x0, (y0 + y1) // 2), (x1, (y0 + y1) // 2), (190, 190, 190), 2)
            x0, y0, x1, y1 = box(c, k, 40)
            heat[y0:y1, x0:x1] = 43.0
            x0, y0, x1, y1 = box(c, k, 40, 0.03)
            heat[y0:y1, x0:x1] = 50.0 + (6.0 if (c, k) in warm else 0.0)
            if (c, k) in stripes:
                heat[y0:y1, x0:x0 + (x1 - x0) // 3] += 8.0
            if (c, k) in hot:
                heat[y0 + 30:y0 + 36, x0 + 14:x0 + 21] += 27.0
            if (c, k) in dirt:
                heat[y0 + 50:y0 + 62, x0 + 10:x0 + 22] += 14.0
                x0, y0, x1, y1 = box(c, k, 100, 0.03)
                cv2.ellipse(color, (x0 + 40, y0 + 140), (16, 14), 20, 0, 360, (196, 214, 222), -1)
    return color, heat


def table_frames(s, table, pictures, places, distance, rng):
    """在这个支架前面几个地方各拍一组。定位、姿态有误差"""
    color, heat = pictures
    corners = [s.point(table, u, v) for u, v in ((0.0, s.slope), (s.table_width, s.slope), (s.table_width, 0.0), (0.0, 0.0))]
    out = []
    wrong = rng.normal(0.0, 0.10, 3)
    for u, v in places:
        t = np.array(s.point(table, u, v, distance))
        r = yaw_rotation(math.pi / 2.0) @ pitch_rotation(s.gimbal) @ OPTICAL
        real, guess = [], []
        for w, h in ((480, 360), (320, 240)):
            a, b = Camera.from_fov(w, h, 0.873), Camera.from_fov(w, h, 0.873)
            a.t, a.r, b.t, b.r = t, r, t + wrong, r
            real.append(a)
            guess.append(b)
        image = paste(color, 100, real[0], corners, (70, 110, 120)).astype(np.float32) + rng.normal(0.0, 2.0, (360, 480, 3))
        celsius = np.round(paste(heat, 40, real[1], corners, 32.0) / 0.5) * 0.5
        out.append(Frame(np.clip(image, 0, 255).astype(np.uint8), guess[0], celsius, guess[1]))
    return out


def test_solar_scan():
    """边飞边看：几种问题都找得出来，类型也对，别的组件不误报；抵近看的结论一样"""
    s = site('solar_farm')
    t = s.table('2-1')
    rng = np.random.default_rng(5)
    pictures = table_pictures(s, hot=[(4, 0)], warm=[(9, 1)], stripes=[(15, 0)], dirt=[(20, 1)])
    inspector = Inspector(s, SHARE)
    scan = inspector.start_scan('module', ['2'])
    for f in table_frames(s, t, pictures, [(u, 0.5 * s.slope) for u in np.arange(0.0, s.table_width, 1.0)], s.distance, rng):
        assert scan.add(f) >= 0
    found, seen = inspector.finish_scan(scan)
    assert len(seen) == 2 * s.columns
    assert {f.item: f.kind for f in found} == {'2-1-D5': 'hot', '2-1-U10': 'module', '2-1-D16': 'diode', '2-1-U21': 'cover'}
    by = {f.item: f for f in found}
    assert by['2-1-D5'].level == thermal.SERIOUS and by['2-1-D5'].value == pytest.approx(77.0, abs=2.0)
    assert by['2-1-D16'].detail[1:] == (1,)          # 左边的三分之一
    for name in ('2-1-D5', '2-1-D16', '2-1-U3'):
        m = s.modules[name]
        u0, v0, u1, v1 = s.cell_box(m.column, m.upper)
        close = inspector.inspect(table_frames(s, t, pictures, [(0.5 * (u0 + u1), 0.5 * (v0 + v1))] * 2, s.closeup, rng), [name], ['module'])[0][0]
        assert (close.kind, close.level) == ((by[name].kind, by[name].level) if name in by else ('', thermal.NORMAL)), close.text


def test_solar_string():
    """一整串都偏热：只报一条"""
    s = site('solar_farm')
    rng = np.random.default_rng(6)
    pictures = table_pictures(s, warm=[(c, 1) for c in range(s.columns)])
    inspector = Inspector(s, SHARE)
    scan = inspector.start_scan('module', ['3-2'])
    for f in table_frames(s, s.table('3-2'), pictures, [(u, 0.5 * s.slope) for u in np.arange(0.0, s.table_width, 1.0)], s.distance, rng):
        scan.add(f)
    found, _ = inspector.finish_scan(scan)
    assert [(f.item, f.kind) for f in found] == [('3-2-U', 'string')]
    lost = solar.lost_power(s, {'kind': 'string', 'parts': []}, 850.0, 50.0)
    assert lost == pytest.approx(s.columns * s.output(850.0, 50.0))


# ---------- 风机 ----------
@pytest.mark.parametrize('yaw, azimuth', [(186.0, 65.0), (175.0, 49.0)])
def test_find_rotor(yaw, azimuth):
    """正面看一眼：叶片停在哪里算得准。风机自己报的差好几度，相机的位姿也有误差"""
    s = site('wind_turbine')
    rng = np.random.default_rng(int(yaw))
    p, look = s.observe_point()
    real, guess = Camera.from_fov(480, 360, 0.5), Camera.from_fov(480, 360, 0.5)
    real.t, real.r = np.array(p), yaw_rotation(look + 0.01) @ OPTICAL
    guess.t, guess.r = real.t + rng.normal(0.0, 0.05, 3), yaw_rotation(look + 0.01 + rng.normal(0.0, 0.008)) @ pitch_rotation(rng.normal(0.0, 0.006)) @ OPTICAL
    sky = np.zeros((360, 480, 3), np.uint8)
    sky[:180], sky[180:] = (235, 175, 128), (60, 110, 96)
    outline = blade.Outline(s, Frame(sky, real))
    shape = outline.draw(math.radians(yaw), math.radians(azimuth)).astype(np.float32)[..., None] / 255.0
    image = np.clip(sky * (1.0 - shape) + 205.0 * shape + rng.normal(0.0, 2.0, sky.shape), 0, 255).astype(np.uint8)
    rotor, sure = blade.find_rotor(s, Frame(image, guess))
    truth = s.rotor(math.radians(yaw), math.radians(azimuth))
    assert sure > 0.93
    assert max(np.linalg.norm(rotor.at(b, s.radius) - truth.at(b, s.radius)) for b in s.blades) < 0.9


def test_blade_rules():
    """分级，两边各看到一半的合成一条，发出去再收回来还是原来的"""
    with open(os.path.join(SHARE, 'config', 'blade.yaml'), encoding='utf-8') as f:
        rules = yaml.safe_load(f)

    def level(kind, length, area=0.0, across=False, place='suction'):
        return blade.grade(kind, length, area, across, place, rules)
    assert level('erosion', 5, 60) == thermal.NOTICE and level('erosion', 30, 300) == thermal.SERIOUS and level('erosion', 70, 800) == thermal.CRITICAL
    assert level('crack', 8, place='trailing') == thermal.NOTICE and level('crack', 30, place='trailing') == thermal.SERIOUS
    assert level('crack', 60, across=True) == thermal.CRITICAL and level('crack', 60) == thermal.SERIOUS and level('crack', 120) == thermal.CRITICAL
    assert level('burn', 10, 80) == thermal.SERIOUS and level('oil', 200, 5000) == thermal.NOTICE
    one = {'kind': 'erosion', 'blade': 'A', 'r': 30.0, 'x': 0.4, 'place': 'leading', 'length': 0.5, 'width': 0.08, 'area': 300.0, 'across': False, 'view': 45.0, 'slant': 1.2,
           'position': [1.0, 2.0, 3.0], 'count': 5, 'confidence': 0.9}
    both = blade.combine([one, dict(one, view=315.0, area=280.0, width=0.07)], rules)
    assert both['area'] == pytest.approx(580.0) and both['level'] == thermal.CRITICAL and '前缘' in both['text']
    assert blade.combine([one, dict(one, view=135.0, area=20.0)], rules)['area'] == pytest.approx(300.0)
    # 哪一种由所有的图投票：远处两趟都看得很清楚，抵近一次看岔了不算；远处本来就含糊的，听抵近的
    assert blade.vote([one, one], dict(one, kind='oil', confidence=0.6, count=3)) == 'erosion' == blade.vote([one])
    assert blade.vote([dict(one, confidence=0.55)], dict(one, kind='burn', confidence=0.95, count=3)) == 'burn'

    class Message:
        pass
    m = Message()
    m.kind, m.area, m.confidence, m.detail, m.position = 'erosion', 'A', 0.9, blade.pack(one), Message()
    m.position.x, m.position.y, m.position.z = one['position']
    back = blade.unpack(m, rules)
    assert all(back[k] == pytest.approx(one[k]) if isinstance(one[k], float) else back[k] == one[k] for k in ('kind', 'blade', 'place', 'r', 'length', 'area', 'view', 'across'))


def thin_blade():
    """叶片又薄又不扭的风机：表面就是一块平板，拿画好的图贴上去就行"""
    s = site('wind_turbine')
    s.sections[:, 2], s.sections[:, 3] = 0.03, 0.0
    return s


def chord_way(rotor, name, view):
    """弦的方向，取朝着画面右边的那一头；前缘在这个方向上是正是负"""
    ec = rotor.frame(name, 10.0)[2]
    sign = 1.0 if ec @ (rotor.at(name, 0.0, view, 0.0, 1.0) - rotor.at(name, 0.0)) > 0 else -1.0
    return sign * ec, sign


def blade_frames(s, rotor, name, view, picture, first, distance, places, rng):
    """把画好的一条叶片（竖着，第一行离轮毂中心 first 米，横着沿弦长，1 cm 一个像素）贴在叶片上，沿着叶片拍几张"""
    h, w = [k / 100.0 for k in picture.shape[:2]]
    way, _ = chord_way(rotor, name, view)
    corners = [rotor.at(name, r) + x * way for r, x in ((first, -0.5 * w), (first, 0.5 * w), (first + h, 0.5 * w), (first + h, -0.5 * w))]
    yaw, pitch = rotor.look(name, view)
    out = []
    for r in places:
        real, guess = Camera.from_fov(480, 360, 0.5), Camera.from_fov(480, 360, 0.5)
        real.t, real.r = rotor.at(name, r, view, distance), yaw_rotation(yaw) @ pitch_rotation(pitch) @ OPTICAL
        guess.t = real.t + rng.normal(0.0, 0.05, 3)
        guess.r = yaw_rotation(yaw + rng.normal(0.0, 0.008)) @ pitch_rotation(pitch + rng.normal(0.0, 0.006)) @ OPTICAL
        image = paste(picture, 100, real, corners, (225, 170, 125)).astype(np.float32) + rng.normal(0.0, 2.0, (360, 480, 3))
        out.append(Frame(np.clip(image, 0, 255).astype(np.uint8), guess))
    return out


def blade_picture(s, rotor, name, view, first, last, rng, plain=False):
    """一条叶片：天空前面一片灰白的叶片，还没有缺陷。plain 是编号、警示带也不要"""
    h = int((last - first) * 100)
    picture = np.full((h, 384, 3), (225, 170, 125), np.uint8)
    _, sign = chord_way(rotor, name, view)
    chord = np.array([s.section(first + (y + 0.5) / 100.0)[0] for y in range(h)])
    ends = np.sort(np.stack([sign * 0.3 * chord, -sign * 0.7 * chord], 1) * 100.0 + 192.0, 1)
    left, right = ends[:, 0], ends[:, 1]
    x = np.arange(384)[None, :]
    inside = (x > left[:, None]) & (x < right[:, None])
    skin = np.linspace(150, 205, 384)[None, :, None] * np.array([1.0, 1.01, 1.01]) + rng.normal(0.0, 1.5, (h, 384, 1))
    if not plain:
        skin[60:200] = skin[60:200] * np.array([0.25, 0.25, 0.95])
    skin = np.clip(skin, 0, 255).astype(np.uint8).copy()
    if not plain:
        cv2.putText(skin, 'A7', (62, 350), cv2.FONT_HERSHEY_SIMPLEX, 4.5, (70, 66, 62), 13, cv2.LINE_AA)
    picture[inside] = skin[inside]
    return picture


def test_blade_scan():
    """边飞边看一段叶片：裂纹、腐蚀都找得到，位置、大小差不多，编号和警示带不报；干净的那一段不报"""
    s = thin_blade()
    rotor = s.rotor(math.radians(183.0), math.radians(62.0))
    rng = np.random.default_rng(8)
    inspector = Inspector(s, SHARE)
    for dirty in (True, False):
        scan = inspector.start_scan('blade', ['B'], [rotor.yaw, rotor.azimuth])
        picture = blade_picture(s, rotor, 'B', 45.0, 14.0, 28.0, rng)
        if dirty:
            line = np.array([[165, 700], [180, 706], [195, 699], [212, 704]], np.int32)         # 横着的裂纹，21.0 m，47 cm
            cv2.polylines(picture, [line], False, (45, 45, 48), 3, cv2.LINE_AA)
            v, u = np.mgrid[0:len(picture), 0:384]
            rough = cv2.GaussianBlur(rng.normal(0.0, 1.0, v.shape), (0, 0), 3.0)
            patch = np.hypot((u - 195) / 11.0, (v - 1050) / 17.0) + 2.5 * rough < 1.0             # 腐蚀，24.5 m，大约 22 x 34 cm，边是毛的
            worn = float(patch.sum())           # 一个像素正好 1 cm2
            speck = rng.uniform(0.6, 1.3, (*v.shape, 1)) * np.array([70, 85, 100])
            picture[patch] = np.clip(speck, 0, 255).astype(np.uint8)[patch]
        for f in blade_frames(s, rotor, 'B', 45.0, picture, 14.0, 9.0, np.arange(16.0, 26.1, 0.8), rng):
            assert scan.add(f) > 2.0
        found, seen = inspector.finish_scan(scan)
        a, c = [float(k) for k in seen[0].split()]
        assert len(seen) == 1 and a < 15.0 and c > 27.0
        if not dirty:
            assert found == [], [f.text for f in found]
            continue
        by = {f.kind: f for f in found}
        assert sorted(f.kind for f in found) == ['crack', 'erosion'], [f.text for f in found]
        for name, x, r in (('crack', -0.04, 21.0), ('erosion', 0.03, 24.5)):        # 在空间里的位置
            assert math.dist(by[name].position, rotor.at('B', r) + x * chord_way(rotor, 'B', 45.0)[0]) < 0.12
        crack, patch = [blade.unpack(message(by[k]), inspector.rules('blade')) for k in ('crack', 'erosion')]
        assert crack['r'] == pytest.approx(21.0, abs=0.25) and crack['length'] == pytest.approx(0.47, abs=0.14) and crack['across']
        assert patch['r'] == pytest.approx(24.5, abs=0.25) and patch['area'] == pytest.approx(worn, rel=0.3)


def test_blade_offset():
    """叶片不在算出来的地方：沿着飞一趟，偏多少量得出来；量准以后再看，只在附近找边也对得上"""
    s = thin_blade()
    guess, real = s.rotor(3.2, 1.1), s.rotor(3.2, 1.1, {'B': (0.25, -0.2, 0.010, 0.012)})
    rng = np.random.default_rng(4)
    rules = Inspector(s, SHARE).rules('blade')

    def clean(strip):
        out = np.zeros((5, strip.shape[0] // 4, 96), np.float32)
        out[0] = 1.0
        return out
    picture = blade_picture(s, real, 'B', 45.0, 12.0, 30.0, rng)
    frames = blade_frames(s, real, 'B', 45.0, picture, 12.0, 9.0, np.arange(14.0, 28.1, 0.7), rng)
    right = guess.at('B', 0.0, 45.0, 0.0, 1.0) - guess.at('B', 0.0)
    for rotor, known in ((guess, False), (s.rotor(3.2, 1.1, {'B': (0.25, -0.2, 0.010, 0.012)}), True)):
        scan = blade.BladeScan(s, rotor, 'B', clean, rules)
        assert scan.known == known
        for f in frames:
            assert scan.add(f) > 2.0
        view, middle, slope = scan.offset()
        assert abs(math.remainder(view - 45.0, 360.0)) < 3.0
        for r in (14.0, 28.0):
            want = 0.0 if known else float((real.at('B', r) - guess.at('B', r)) @ right)
            assert middle + slope * (r - 0.5 * s.radius) == pytest.approx(want, abs=0.08)      # 相机的位置、朝向本来就有几厘米的误差
    assert blade.BladeScan(s, guess, 'B', clean, rules).offset() is None


def test_blade_tip():
    """沿着叶片偏了一点，只有看到叶尖才知道：从叶尖往里飞、从叶根往外飞都要量得出来，前面看过的也跟着挪"""
    s = thin_blade()
    rotor = s.rotor(3.2, 1.1)
    rng = np.random.default_rng(6)
    rules = Inspector(s, SHARE).rules('blade')

    def crack_at(strip):
        """假的网络：黑的就是裂纹"""
        dark = cv2.resize(255 - strip.max(2), (strip.shape[1] // 4, strip.shape[0] // 4), interpolation=cv2.INTER_AREA) > 150
        return np.stack([1.0 - dark, 0.0 * dark, 1.0 * dark, 0.0 * dark, 0.0 * dark]).astype(np.float32)
    picture = np.vstack([blade_picture(s, rotor, 'B', 45.0, 24.0, s.radius, rng, plain=True), np.full((250, 384, 3), (225, 170, 125), np.uint8)])
    picture[1050:1056, 170:200] = 30                                # 裂纹，34.5 m
    picture[700:706, 185:193] = 30                                  # 才 8 cm 长，不报
    places = np.arange(26.0, 38.7, 0.5)
    for order in (places, places[::-1]):
        frames = blade_frames(s, rotor, 'B', 45.0, picture, 24.0, 9.0, order, rng)
        scan = blade.BladeScan(s, rotor, 'B', crack_at, rules)
        for f in frames:
            f.camera.t = f.camera.t + 0.5 * rotor.axes('B')[0]      # 以为自己在外面 0.5 m
            scan.add(f)
        assert scan.tips > 2 and (scan.base - scan.o) @ scan.b == pytest.approx(0.5, abs=0.1)
        found = [f for f in scan.finish() if f['kind'] == 'crack']
        assert len(found) == 1 and found[0]['r'] == pytest.approx(34.5, abs=0.15), found

    # 后面是塔筒，只到 38 m：看到的是塔筒的边，不是叶尖，不能挪
    sky = (picture == (225, 170, 125)).all(2)
    sky[1400:] = False
    picture[sky] = 170
    picture[1400:] = (225, 170, 125)
    scan = blade.BladeScan(s, s.rotor(3.2, 1.1, {'B': (0.0, 0.0, 0.0, 0.0)}), 'B', crack_at, rules)
    for f in blade_frames(s, rotor, 'B', 45.0, picture, 24.0, 9.0, places, rng):
        scan.add(f)
    assert scan.looks and scan.tips == 0


def test_known_marks():
    """落在编号、接闪器里面的不算缺陷，伸到外面的算"""
    s = site('wind_turbine')
    rotor = s.rotor()
    scan = blade.BladeScan(s, rotor, 'A', None, {})

    def one(r, x, length, width, across=False, side=1.0):
        chord, thickness, ec, et = rotor.frame('A', r)
        p = rotor.at('A', r) + chord * ((s.profile(r, 4)[2] - x) * ec + side * 0.4 * thickness * et)
        assert rotor.chordwise('A', p) == pytest.approx(x, abs=1e-6)
        return {'r': r, 'length': length, 'width': width, 'across': across, 'position': p}
    assert scan.is_mark(one(9.2, 0.42, 1.0, 0.1)) and scan.is_mark(one(9.3, 0.50, 0.4, 0.3, side=-1.0)) and scan.is_mark(one(37.55, 0.5, 0.1, 0.08))
    assert not scan.is_mark(one(9.2, 0.42, 1.8, 0.1)) and not scan.is_mark(one(12.0, 0.42, 0.5, 0.1)) and not scan.is_mark(one(9.2, 0.98, 0.5, 0.1))
    assert scan.is_mark(one(9.6, 0.42, 0.9, 0.1, across=True)) and not scan.is_mark(one(9.6, 0.42, 0.9, 0.1))


def message(finding):
    """识别结果 -> 像 InspectionResult 那样的东西"""
    class Message:
        pass
    m = Message()
    m.kind, m.area, m.confidence, m.detail, m.position = finding.kind, finding.item.split('-')[0], finding.confidence, finding.detail, Message()
    m.position.x, m.position.y, m.position.z = finding.position
    return m


def test_wipe():
    """叶片外面抹掉以后，每一行外面都是叶片边上的颜色"""
    strip = np.full((80, 100, 3), 30, np.uint8)
    strip[:, 40:70] = 200
    out = blade.wipe(strip, np.full(80, 40.0), np.full(80, 70.0))
    assert (out > 190).all()
    cells = blade.inside_cells(np.full(80, 40.0), np.full(80, 70.0), 20, 25)
    assert cells[:, 10:17].all() and not cells[:, :9].any() and not cells[:, 19:].any()


def test_blade_painter():
    """画出来的训练图：大小对得上，几种缺陷都有"""
    rng = np.random.default_rng(3)
    seen = set()
    for _ in range(40):
        picture, label = blade_painter.paint(rng, 192, 384)
        assert picture.shape == (192, 384, 3) and label.shape == (48, 96)
        seen |= set(np.unique(label).tolist())
    assert {0, 1, 2, 3, 4} <= seen
