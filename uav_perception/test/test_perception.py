import math
import os
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
import yaml

from uav_landing.markers import cabinet_label, enlarge
from uav_perception import blade, blade_painter, feeder, feeder_painter, insulator, person, solar, storage, storage_painter, thermal, yard
from uav_perception.camera import OPTICAL, Camera, pitch_rotation, yaw_rotation
from uav_perception.check import Checker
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


def test_checker():
    """不能用的图要认得出来，不然什么问题都看不到，坏的也说成正常；好的图不能冤枉"""
    rng = np.random.default_rng(3)
    good = lambda: np.clip(rng.normal(0.0, 2.0, (360, 480, 3)) + np.linspace(90.0, 150.0, 480)[None, :, None], 0, 255).astype(np.uint8)
    warm = np.full((240, 320), 24.0)
    c = Checker()
    assert [c.fault('front', t, good(), warm) for t in (1.0, 1.1, 1.2)] == [''] * 3
    noise = lambda level: np.clip(rng.normal(level, 2.0, (360, 480, 3)), 0, 255).astype(np.uint8)
    assert '黑' in c.fault('front', 2.0, noise(0.0)) and '一个颜色' in c.fault('front', 2.1, noise(180.0))
    assert '灰蒙蒙' in c.fault('front', 2.15, (0.25 * good() + 135.0).astype(np.uint8))
    blue = np.zeros((360, 480, 3), np.uint8)
    blue[..., 0] = 255                      # 没有信号时的蓝屏
    assert '一个颜色' in c.fault('front', 2.2, blue)
    stuck = good()
    assert c.fault('front', 3.0, stuck) == '' and '一直不变' in c.fault('front', 3.1, stuck) and '一直不变' in c.fault('front', 3.2, stuck)
    assert c.fault('zoom', 3.3, stuck) == '' and c.fault('front', 3.4, good()) == ''        # 每个相机各查各的，好了就接着用
    assert c.fault('zoom', 3.5, noise(200.0)) == '' and '一个颜色' in c.fault('zoom', 3.6, blue) and '黑' in c.fault('zoom', 3.7, noise(0.0))      # 长焦对着白墙不算坏
    assert '热像仪' in c.fault('front', 4.0, good(), np.full((240, 320), -273.15)) and '热像仪' in c.fault('front', 4.1, good(), np.full((240, 320), 382.2))
    wall = np.full((360, 480, 3), 140, np.uint8)            # 仿真里的墙，一点噪声都没有
    assert '一个颜色' in c.fault('front', 5.0, wall) and '一个颜色' in Checker().fault('zoom', 5.0, wall)
    assert c.fault('zoom', 9.0, good()) == '' and [c.fault('zoom', t, wall) for t in (12.0, 12.1, 60.0)] == [''] * 3        # 刚才还拍到过东西，是正对着墙
    assert '一个颜色' in c.fault('zoom', 70.0, wall) and c.fault('zoom', 71.0, good()) == ''       # 一分钟都是这样，就是坏了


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


def test_person_locate_from_above():
    """从高处斜着往下看：脚被舱挡住了、只有头在画面里，位置都要对"""
    camera = Camera.from_fov(480, 360, 0.873).place([0.0, 0.0, 8.0], yaw_rotation(0.3), math.radians(35.0))
    for x, y in ((14.0, 3.0), (9.0, 4.5), (20.0, 9.0)):
        uv, _ = camera.project([[x, y, 1.7], [x, y, 0.0]])
        wide = 0.25 * camera.fx / math.dist((x, y, 1.0), (0.0, 0.0, 8.0))
        whole = (uv[0, 0] - wide, uv[0, 1], uv[0, 0] + wide, uv[1, 1])
        for bottom in (whole[3], 0.5 * (whole[1] + whole[3])):              # 看得到脚；下半截被挡住
            assert person.locate(camera, (*whole[:3], bottom)) == pytest.approx((x, y), abs=0.3)
    x, y = camera.t[0] + 4.8 * math.cos(0.3), camera.t[1] + 4.8 * math.sin(0.3)
    uv, _ = camera.project([[x, y, 1.7]])
    assert uv[0, 1] > 330.0                                                  # 只有头在画面的最下面
    assert person.locate(camera, (uv[0, 0] - 9.0, uv[0, 1], uv[0, 0] + 9.0, 359.0)) == pytest.approx((x, y), abs=0.3)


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


def test_solar_dull_thermal():
    """热像仪镜头脏了、起雾，板子和地面都分不出来：一块都不算看清，不能说没有热斑"""
    s = site('solar_farm')
    rng = np.random.default_rng(5)
    scan = Inspector(s, SHARE).start_scan('module', ['2'])
    for f in table_frames(s, s.table('2-1'), table_pictures(s, hot=[(4, 0)]), [(u, 0.5 * s.slope) for u in np.arange(0.0, s.table_width, 2.0)], s.distance, rng):
        middle = float(np.median(f.celsius))
        f.celsius = middle + 0.1 * (f.celsius - middle)
        assert scan.add(f) == 0
    assert not scan.seen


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


# ---------- 台风后的馈线 ----------
def rules_of(name):
    with open(os.path.join(SHARE, 'config', name + '.yaml'), encoding='utf-8') as f:
        return yaml.safe_load(f)


def test_meet():
    """几条视线交在一点：差得远的那一条不听；只从一个地方看时，靠知道杆子多长"""
    p = np.array([3.0, 40.0, 10.0])
    eyes = [np.array([x, 25.0 + 3.0 * k, 20.0]) for k, x in enumerate((-4.0, -4.2, -3.9, -4.1))]
    rays = [p - e for e in eyes]
    assert feeder.meet(eyes, rays, [1.0] * 4) == pytest.approx(p, abs=1e-3)
    rays[1] = rays[1] + [0.0, 0.0, 6.0]
    assert feeder.meet(eyes, rays, [1.0] * 4, start=p + [0.6, -0.5, 0.4]) == pytest.approx(p, abs=0.15)
    root = np.array([3.0, 38.0, 0.0])
    found = feeder.meet(eyes[:1], [p - eyes[0]], [1.0], center=root, length=float(np.linalg.norm(p - root)), start=root + [0.0, 0.0, 10.0])
    assert found == pytest.approx(p, abs=0.1)


@pytest.mark.parametrize('lean, toward', [(0.0, 0.0), (8.0, 25.0), (14.0, 285.0), (30.0, 100.0)])
def test_pole_lean(lean, toward):
    """飞过一基杆拍了几张，杆根、杆梢在图上的位置都知道，算出来的歪斜角度、方向是对的"""
    root, height = np.array([100.0, 5.0, 0.0]), 10.0
    a, b = math.radians(lean), math.radians(toward)
    top = root + height * np.array([math.sin(a) * math.cos(b), math.sin(a) * math.sin(b), math.cos(a)])
    looks = feeder.PoleLooks(root, height)
    for x in np.arange(80.0, 92.0, 1.5):
        c = Camera.from_fov(480, 360, 0.873).place([x, 9.0, 20.0], yaw_rotation(math.radians(-12.0)), math.radians(45.0))
        points = [(*p, 0.9) for p in feeder.to_patch(c, root, [root, top])] + [(0.0, 0.0, 0.0)]
        looks.add(c, [0.97, 0.01, 0.01, 0.01], points, np.zeros((4, 4, 3), np.uint8))
    found = looks.solve(rules_of('feeder'))
    assert found['lean'] == pytest.approx(lean, abs=0.3)
    assert found['level'] == {0.0: thermal.NORMAL, 8.0: thermal.NOTICE, 14.0: thermal.SERIOUS, 30.0: thermal.CRITICAL}[lean]
    if lean:
        assert abs(math.remainder(math.radians(found['toward'] - toward), 2.0 * math.pi)) < 0.05


def test_span_rules():
    """连着几小段都少线才算断线；杆子倒了的那一档不再说断线；杆子歪了，偏出去的那几小段不算"""
    s = site('feeder_10kv')
    scan = feeder.FeederScan(s, None, None, rules_of('feeder'))
    span = s.spans['K7-K8']
    n = len(scan.places[span.id])
    good, two = [0.0, 0.02, 0.03, 0.95, 0.02, 0.02], [0.05, 0.85, 0.05, 0.05, 0.02, 0.02]
    parts = {i: np.array(good) for i in range(n)}
    assert scan.judge_span(span, parts, set()) == []
    parts[3] = np.array(two)
    assert scan.judge_span(span, parts, set()) == []                # 只有一小段，不算
    parts[4] = np.array(two)
    found = scan.judge_span(span, parts, set())
    assert [(k['kind'], k['count']) for k in found] == [('wires', 2.0)]
    scan.wires = {span.id: {3: [np.array(two)]}}                    # 抵近看，一眼只拍到一小段，也要看得出来
    assert [k['kind'] for k in scan.close(span.id)] == ['wires']
    scan.wires = {span.id: {3: [np.array(good)], 4: [np.array(good)]}}
    assert [(k['kind'], k['level']) for k in scan.close(span.id)] == [('', thermal.NORMAL)]
    assert scan.judge_span(span, parts, {'K8'}) == []
    pulled = scan.pulled(span, {'K7': np.array([0.0, 4.0]), 'K8': np.array([0.0, 4.0])})
    assert min(pulled) > 2.0 and scan.judge_span(span, parts, set(), pulled) == []
    parts[4] = np.array([0.4, 0.2, 0.2, 0.2, 0.9, 0.02])
    found = scan.judge_span(span, parts, set())
    assert [k['kind'] for k in found] == ['tree'] and found[0]['at'] == pytest.approx(scan.places[span.id][4][1])
    parts = {i: np.array(good) for i in range(n)}
    parts[4] = np.array([0.0, 0.01, 0.02, 0.97, 0.9, 0.02])         # 三根线从头到尾都在：是树的影子，或者树在后面
    assert scan.judge_span(span, parts, set()) == []
    box = np.array([0.0, 0.02, 0.03, 0.95, 0.02, 0.9])              # K6 上有柱上开关：紧挨着它的一小段看到的是开关箱
    for name, kinds in (('K6-K7', []), ('K7-K8', ['sheet'])):
        parts = {i: np.array(good) for i in range(len(scan.places[name]))}
        parts[0] = box
        assert [k['kind'] for k in scan.judge_span(s.spans[name], parts, set())] == kinds
    parts = {i: np.array(good) for i in range(len(scan.places['K6-K7']))}
    parts[0] = parts[1] = box
    assert [k['kind'] for k in scan.judge_span(s.spans['K6-K7'], parts, set())] == ['sheet']
    unsure = [0.15, 0.05, 0.2, 0.6, 0.02, 0.02]                     # 三根线在不在都说不准：不报断线，也不算看清
    scan.wires = {span.id: {i: [np.array(unsure if i in (3, 4) else good)] * 2 for i in range(n)}}
    found, seen = scan.finish()
    assert not found and span.id not in seen
    scan.wires[span.id][4] = [np.array(good)] * 2
    assert span.id in scan.finish()[1]


def test_span_beside_leaning_pole():
    """一头的杆子歪得厉害：导线大半偏出去了，这一档不算看清；抵近看时，导线在哪里跟着杆梢挪"""
    s = site('feeder_10kv')
    good = np.array([0.0, 0.02, 0.03, 0.95, 0.02, 0.02])
    span = s.spans['K7-K8']
    left = np.array([-math.sin(s.heading(span.id)), math.cos(s.heading(span.id)), 0.0])
    for push, clear in ((1.0, True), (9.0, False)):
        scan = feeder.FeederScan(s, None, None, rules_of('feeder'), ['K7', 'K8'])
        scan.wires = {span.id: {i: [good, good] for i in range(len(scan.places[span.id]))}}
        top = push * left + [0.0, 0.0, 9.0]
        lean = {'kind': 'lean', 'level': thermal.CRITICAL, 'top': tuple(top), 'text': '', 'chance': 0.9}
        scan.looks = {n: SimpleNamespace(eyes=[0] * 5, solve=lambda _: dict(lean)) for n in ('K7', 'K8')}
        assert (span.id in scan.finish()[1]) == clear
    scan = feeder.FeederScan(s, None, None, rules_of('feeder'), [span.id])
    before, yaw = [np.array(c) for c, _ in scan.places[span.id]], scan.heading[span.id]
    scan.shift(span.id, [0.0, 0.0, 0.0, *(4.0 * left + [0.0, 0.0, -1.0])])
    after = [np.array(c) for c, _ in scan.places[span.id]]
    for (_, at), a, b in zip(scan.places[span.id], before, after):         # 导线挂得比杆梢低一点，偏得也少一点
        assert b - a == pytest.approx((4.0 * left + [0.0, 0.0, -1.0]) * at / span.length, abs=0.25)
    assert scan.heading[span.id] - yaw == pytest.approx(math.atan2(4.0, span.length), abs=0.01)


def test_feeder_models():
    """两个网络在没见过的画上：好的很少认错，坏的大多看得出来"""
    rng = np.random.default_rng(91)
    poles, wires = feeder.PoleNet(os.path.join(SHARE, 'models', 'pole.onnx')), feeder.WireNet(os.path.join(SHARE, 'models', 'wire.onnx'))
    right = count = 0
    while count < 120:
        for patch, state, _ in feeder_painter.paint(rng, 'pole')[0]:
            right += int(np.argmax(poles([patch])[0][0])) == state
            count += 1
    assert right > 0.88 * count
    good, bad = [], []
    while len(good) < 60 or len(bad) < 20:
        for patch, left, tree, sheet in feeder_painter.paint(rng, 'wire')[1]:
            chance = wires([patch])[0]
            if left == feeder.WIRES and tree == 0 and sheet == 0:
                good.append(int(np.argmax(chance[:feeder.WIRES + 1])) == feeder.WIRES)
            elif left == 0:
                bad.append(int(np.argmax(chance[:feeder.WIRES + 1])) < feeder.WIRES)
    assert np.mean(good) > 0.88 and np.mean(bad) > 0.7


# ---------- 变电站 ----------
def dial(scale, value, size=600):
    """一张表盘：白底黑刻度，黑指针"""
    low, high = scale['range']
    c, r = size // 2, size // 2
    out = np.full((size, size, 3), 30, np.uint8)
    cv2.circle(out, (c, c), int(0.93 * r), (238, 240, 240), -1, cv2.LINE_AA)
    turn = lambda v: math.radians(scale['start'] + scale['sweep'] * (v - low) / (high - low))
    for v in np.linspace(low, high, 11):
        a = turn(v)
        cv2.line(out, *[(int(c + k * r * math.sin(a)), int(c - k * r * math.cos(a))) for k in (0.76, 0.88)], (30, 30, 30), 5, cv2.LINE_AA)
    a = turn(value)
    cv2.line(out, (int(c - 0.2 * r * math.sin(a)), int(c + 0.2 * r * math.cos(a))), (int(c + 0.75 * r * math.sin(a)), int(c - 0.75 * r * math.cos(a))), (20, 20, 20), 9, cv2.LINE_AA)
    cv2.circle(out, (c, c), int(0.08 * r), (20, 20, 20), -1, cv2.LINE_AA)
    return out


@pytest.mark.parametrize('name, value', [('131-sf6', 0.53), ('F102-B-leak', 0.95), ('T1-oil', 72.0), ('T2-level', 3.2)])
def test_read_meter(name, value):
    """从停的地方用长焦看一块表：读数差在量程的 1% 以内；位姿差一点也读得出来；画面里没有表时不能乱报"""
    s = site('substation_110kv')
    m = s.meters[name]
    scale = s.scales[m.kind]
    stop = next(k for b in s.bays for k in s.stops(b) if name in k.items)
    right, up = yard.dial_axes(m)
    half, center = 0.5 * scale['size'], np.array(m.center)
    corners = [center + a * half * right + b * half * up for a, b in ((-1, 1), (1, 1), (1, -1), (-1, -1))]
    rng = np.random.default_rng(4)
    real, guess = Camera.from_fov(480, 360, 0.12), Camera.from_fov(480, 360, 0.12)
    guess.place(stop.position, yaw_rotation(stop.yaw), stop.pitch)
    real.place(np.array(stop.position) + [0.05, -0.05, 0.03], yaw_rotation(stop.yaw + math.radians(1.2)), stop.pitch - math.radians(0.3))
    image = paste(dial(scale, value), 600.0 / scale['size'], real, corners, (120, 125, 122)).astype(np.float32) + rng.normal(0.0, 2.0, (360, 480, 3))
    read = yard.read_meter(np.clip(image, 0, 255).astype(np.uint8), guess, m, scale, rules_of('yard'))
    low, high = scale['range']
    assert abs(read['value'] - value) < 0.01 * (high - low)
    assert -0.04 < read['offset'][0] < -0.005                       # 机头偏左了，知道该往右转多少
    empty = np.clip(rng.normal(120.0, 6.0, (360, 480, 3)), 0, 255).astype(np.uint8)
    assert not np.isfinite(yard.read_meter(empty, guess, m, scale, rules_of('yard'))['value'])


def dial_view(s, name, value, turn=0.0):
    """站在看这块表的地方拍一张，只画出这一块表；turn 是机头比自己以为的多转了多少度"""
    m = s.meters[name]
    scale, half = s.scales[m.kind], 0.5 * s.scales[m.kind]['size']
    stop = next(k for b in s.bays for k in s.stops(b) if name in k.items)
    right, up = yard.dial_axes(m)
    corners = [np.array(m.center) + a * half * right + b * half * up for a, b in ((-1, 1), (1, 1), (1, -1), (-1, -1))]
    real = Camera.from_fov(480, 360, 0.12).place(stop.position, yaw_rotation(stop.yaw), stop.pitch)
    guess = Camera.from_fov(480, 360, 0.12).place(stop.position, yaw_rotation(stop.yaw - math.radians(turn)), stop.pitch)
    image = paste(dial(scale, value), 600.0 / scale['size'], real, corners, (120, 125, 122)).astype(np.float32) + np.random.default_rng(4).normal(0.0, 2.0, (360, 480, 3))
    return Frame(np.clip(image, 0, 255).astype(np.uint8), guess)


def test_not_a_dial():
    """石子、两根瓷柱中间的空当，碰巧像个白圆：圆心没有轴、四周不是一圈暗的，就不是表盘"""
    s, rng = site('substation_110kv'), np.random.default_rng(6)
    scale, rules = s.scales['level'], rules_of('yard')
    size = 300
    y, x = np.mgrid[:size, :size]
    r = np.hypot(x - 150, y - 150) / 100.0
    real = cv2.cvtColor(cv2.resize(dial(scale, 5.9, 216), (216, 216)), cv2.COLOR_BGR2GRAY)
    face = np.full((size, size), 30, np.uint8)
    face[42:258, 42:258] = real
    assert yard.is_dial(face, 149.5, 149.5, 0.93 * 108, rules)
    gravel = np.clip(cv2.GaussianBlur(rng.normal(150.0, 90.0, (size, size)).astype(np.float32), (0, 0), 3.0), 0, 255)
    plain = np.full((size, size), 170.0)
    gap = np.where(np.abs(x - 150) < 100, 180.0, 40.0)          # 两边暗，上下不暗
    ring = np.where(r < 1.0, 180.0, 40.0)                       # 一圈暗的，但是圆心没有轴
    for picture in (gravel, plain, gap, ring):
        assert not yard.is_dial(picture.astype(np.uint8), 150.0, 150.0, 100.0, rules)


def test_meter_not_sure():
    """两张图读出来差得多、看到的更像是旁边那一相的表，都不算读出来"""
    s = site('substation_110kv')
    ins = Inspector(s, SHARE, 22.0)
    good = ins.inspect([dial_view(s, 'F102-B-leak', 0.95)] * 2, ['F102-B-leak'], ['meter'])[0][0]
    assert good.level == thermal.NORMAL and good.value == pytest.approx(0.95, abs=0.03)
    mixed = ins.inspect([dial_view(s, 'F102-B-leak', v) for v in (0.95, 1.4)], ['F102-B-leak'], ['meter'])[0][0]
    assert mixed.level == thermal.UNKNOWN and '不一样' in mixed.text and len(mixed.detail) == 2
    gap = math.degrees(2.2 / math.dist(s.meters['F102-A-leak'].center, next(k for b in s.bays for k in s.stops(b) if 'F102-A-leak' in k.items).position))
    f = dial_view(s, 'F102-A-leak', 0.95)
    for turn in np.linspace(-1.1, 1.1, 23) * gap:           # 眼前只有 A 相的表，机头朝向差得多，以为自己对着 B 相
        f = dial_view(s, 'F102-A-leak', 0.95, turn)
        r = ins.inspect([f, f], ['F102-B-leak'], ['meter'])[0][0]
        where = yard.read_meter(f.color, f.camera, s.meters['F102-B-leak'], s.scales['leak'], rules_of('yard'))['center']
        assert r.level == thermal.UNKNOWN or abs(where[0] - s.meters['F102-B-leak'].center[0]) < 1.0       # 几相顺着 x 排
    for stop in [k for b in s.bays for k in s.stops(b) if k.zoom]:          # 正对着一面墙，一点花纹、一点噪声都没有
        wall = Frame(np.full((360, 480, 3), 140, np.uint8), Camera.from_fov(480, 360, 0.12).place(stop.position, yaw_rotation(stop.yaw), stop.pitch))
        assert all(r.level == thermal.UNKNOWN and not len(r.detail) for r in ins.inspect([wall, wall], stop.items, stop.tasks)[0])


def test_meter_known_offset():
    """位置、朝向差得多，自己的表看着也像旁边那一相的：先扣掉刚才看别的设备时偏了多少，就认得出来；扣完了还是旁边那一相的，照样不算"""
    s = site('substation_110kv')
    ins = Inspector(s, SHARE, 22.0)
    f = dial_view(s, 'F102-B-leak', 0.95, 10.0)             # 眼前是自己的表，机头朝向差 10 度
    off = yard.read_meter(f.color, f.camera, s.meters['F102-B-leak'], s.scales['leak'], rules_of('yard'))['offset']
    trim = (math.radians(-10.0) + off[0], off[1])           # 上一块表量出来的：往左转多少、往下转多少才正对着
    blind = ins.inspect([f, f], ['F102-B-leak'], ['meter'])[0][0]
    known = ins.inspect([f, f], ['F102-B-leak'], ['meter'], trim)[0][0]
    assert blind.level == thermal.UNKNOWN and known.level == thermal.NORMAL and known.value == pytest.approx(0.95, abs=0.05)
    assert known.detail == pytest.approx(off, abs=0.004)    # 偏离画面正中多少，不因为扣了就变
    gap = math.degrees(2.2 / math.dist(s.meters['F102-A-leak'].center, next(k for b in s.bays for k in s.stops(b) if 'F102-A-leak' in k.items).position))
    g = dial_view(s, 'F102-A-leak', 0.95, gap)              # 以为自己对着 B 相，看到的是 A 相的表：知道自己没有偏，就不会当成 B 相的
    assert ins.inspect([g, g], ['F102-B-leak'], ['meter'], (0.0, 0.0))[0][0].level == thermal.UNKNOWN
    high = dial_view(s, 'F102-B-leak', 0.95)                # 上下差得多不要紧：几相是横着排的
    high.camera = yard.turned(high.camera, 0.0, math.radians(6.0))
    assert math.dist(yard.read_meter(high.color, high.camera, s.meters['F102-B-leak'], s.scales['leak'], rules_of('yard'))['center'], s.meters['F102-B-leak'].center) > 1.0
    assert ins.inspect([high, high], ['F102-B-leak'], ['meter'])[0][0].level == thermal.NORMAL


def test_yard_rules():
    s, r = site('substation_110kv'), rules_of('yard')
    level = lambda *a: yard.judge_meter(s, *a)[0]
    assert level('131-sf6', 0.60, r) == thermal.NORMAL and level('131-sf6', 0.53, r) == thermal.SERIOUS and level('131-sf6', 0.48, r) == thermal.CRITICAL
    assert level('F102-B-leak', 0.80, r) == thermal.NORMAL and level('F102-B-leak', 0.95, r) == thermal.NOTICE and level('F102-B-leak', 1.5, r) == thermal.SERIOUS
    assert level('T1-oil', 80.0, r) == thermal.NORMAL and level('T1-oil', 88.0, r) == thermal.SERIOUS and level('T1-oil', 97.0, r) == thermal.CRITICAL
    assert level('T1-level', 6.1, r, 58.0) == thermal.NORMAL and level('T1-level', 3.2, r, 58.0) == thermal.SERIOUS
    assert level('T1-level', 6.1, r) == thermal.UNKNOWN         # 没有读到油温，就不知道油位该是几格，不能说正常
    state = lambda *a: yard.judge_switch(*a, r)[::2]
    assert state([2.0, -3.0], 'closed') == (thermal.NORMAL, 'closed') and state([14.0, 16.0], 'closed')[0] != thermal.NORMAL
    assert state([88.0, 91.0], 'open') == (thermal.NORMAL, 'open') and state([1.0, 1.0], 'open')[0] != thermal.NORMAL


# ---------- 储能站 ----------
def cabin_picture(s, camera, unit, rng, colors=((225, 228, 226), (150, 152, 150), (182, 184, 180))):
    """把几个舱画成几块颜色：舱顶、长边、两头。返回可见光图"""
    image = np.clip(np.full((camera.height, camera.width, 3), (118, 126, 128), np.float32) + rng.normal(0.0, 3.0, (camera.height, camera.width, 3)), 0, 255).astype(np.uint8)
    for c, size in sorted(s.around(unit), key=lambda k: -math.dist(k[0], camera.t)):
        c, h = np.array(c), 0.5 * np.array(size)
        for a, tone in ((2, colors[0]), (1, colors[1]), (0, colors[2])):
            sign = 1.0 if camera.t[a] > c[a] else -1.0
            if abs(camera.t[a] - c[a]) <= h[a]:
                continue
            b, d = (a + 1) % 3, (a + 2) % 3
            corners = []
            for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                v = np.zeros(3)
                v[a], v[b], v[d] = sign * h[a], x * h[b], y * h[d]
                corners.append(c + v)
            uv, depth = camera.project(corners)
            if (depth > 1.0).all():
                cv2.fillConvexPoly(image, np.round(np.clip(uv, -4000, 4000)).astype(np.int32), tone, cv2.LINE_AA)
    return image


@pytest.mark.parametrize('unit', ['A3', 'B5', 'P2'])
def test_storage_align(unit):
    """位置差二三十厘米、朝向差两度，拿舱的边改正以后，画面上差不到几个像素；和它装在一起的热像仪跟着改"""
    s, rng = site('storage_station'), np.random.default_rng(8)
    stop = s.stops(unit)[0]
    real, guess = Camera.from_fov(480, 360, 0.873, [0.22, 0.02, -0.06]), Camera.from_fov(480, 360, 0.873, [0.22, 0.02, -0.06])
    heat, want = Camera.from_fov(320, 240, 0.873, [0.22, -0.02, -0.06]), Camera.from_fov(320, 240, 0.873, [0.22, -0.02, -0.06])
    wrong = [np.array(stop.position) + [0.25, -0.2, 0.1], yaw_rotation(stop.yaw + math.radians(2.0)), stop.pitch + math.radians(0.5)]
    for c, pose in ((real, (stop.position, yaw_rotation(stop.yaw), stop.pitch)), (want, (stop.position, yaw_rotation(stop.yaw), stop.pitch)), (guess, wrong), (heat, wrong)):
        c.place(*pose)
    fixed, sure = storage.align(cabin_picture(s, real, unit, rng), guess, s.around(unit))
    points = np.array([p for f in s.solids(unit) for p in (f[0], np.array(f[0]) + 0.5 * np.array(f[1]), np.array(f[0]) - 0.5 * np.array(f[1]))])
    off = lambda a, b: float(np.median(np.linalg.norm(a.project(points)[0] - b.project(points)[0], axis=1)))
    assert off(guess, real) > 12.0 and sure > rules_of('storage')['align'] and off(fixed, real) < 4.0
    assert off(storage.follow(heat, guess, fixed), want) < 3.5


def test_storage_heat():
    """一面一面地测温：旁边热的东西、站在前面的人不算进来；停了的液冷机组看得出来"""
    s, r = site('storage_station'), rules_of('storage')
    stop = s.stops('A3')[0]
    c = Camera.from_fov(320, 240, 0.873).place(stop.position, yaw_rotation(stop.yaw), stop.pitch)
    celsius = np.full((240, 320), 22.0, np.float32)
    for part, value in (('A3-south', 26.0), ('A3-roof', 26.0), ('A3-cooling', 37.0)):
        for f in s.facing(part, c.t):
            cv2.fillConvexPoly(celsius, np.round(c.project(f)[0]).astype(np.int32), value)
    see = lambda part, holes=(): storage.part_heat(celsius, c, s.facing(part, c.t), r['shrink'], holes, s.parts[part].kind == 'cooling')[0]
    assert see('A3-south') == pytest.approx(26.0) and see('A3-cooling') == pytest.approx(37.0)
    x, y = c.project([s.parts['A3-south'].faces[0].mean(0)])[0][0].astype(int)
    celsius[y - 8:y + 8, x - 3:x + 3] = 33.5
    assert see('A3-south') == pytest.approx(33.5) and see('A3-south', [(x - 4, y - 9, x + 4, y + 9)]) == pytest.approx(26.0)
    others = [26.0, 26.5, 25.5, 26.0]
    judge = lambda *a: storage.judge_part(*a, 22.0, r)[0]
    assert judge('skin', 27.0, others) == thermal.NORMAL and judge('skin', 40.0, others) == thermal.SERIOUS and judge('skin', 80.0, others) == thermal.CRITICAL
    warm = [37.0, 36.0, 38.0, 37.0]
    assert judge('cooling', 36.0, warm) == thermal.NORMAL and judge('cooling', 23.0, warm) == thermal.SERIOUS
    assert judge('cooling', 23.0, [23.0, 24.0, 23.0]) == thermal.NORMAL         # 天冷，大家都没有开
    assert judge('skin', 40.0, []) == thermal.UNKNOWN


def test_storage_not_clear():
    """起雾、飞机不在它以为的地方：画面和舱对不上，温度、门、有没有烟都写没看清，不能写正常"""
    s, rng = site('storage_station'), np.random.default_rng(8)
    ins, stop = Inspector(s, SHARE, 22.0), s.stops('A3')[0]
    here = lambda turn: Camera.from_fov(480, 360, 0.873, [0.22, 0.02, -0.06]).place(stop.position, yaw_rotation(stop.yaw + math.radians(turn)), stop.pitch)
    warm = lambda turn: Camera.from_fov(320, 240, 0.873, [0.22, -0.02, -0.06]).place(stop.position, yaw_rotation(stop.yaw + math.radians(turn)), stop.pitch)
    picture = cabin_picture(s, here(0.0), 'A3', rng)
    fog = np.clip(0.08 * picture + 0.92 * 200.0 + rng.normal(0.0, 2.0, picture.shape), 0, 255).astype(np.uint8)
    heat = np.full((240, 320), 24.0, np.float32)
    heat[:12, :12] = 30.0
    look = lambda image, turn=0.0, celsius=heat: ins.inspect([Frame(image, here(turn), celsius, warm(turn)) for _ in range(2)], ['A3'], ['temperature', 'door', 'smoke'])[0]
    good = look(picture)
    assert {f.level for f in good if f.task == 'temperature'} == {thermal.NORMAL} and min(f.confidence for f in good if f.task == 'temperature') > rules_of('storage')['clear']
    assert next(f for f in good if f.task == 'smoke').level == thermal.NORMAL
    for bad in (look(fog), look(picture, 25.0)):
        assert [f.item for f in bad] == [f.item for f in good] and all(f.level == thermal.UNKNOWN for f in bad)
    flat = look(picture, celsius=np.full((240, 320), 24.0, np.float32))         # 热像图一片平：温度不算看清，门、烟照常
    assert [f.item for f in flat] == [f.item for f in good] and all((f.level == thermal.UNKNOWN) == (f.task == 'temperature') for f in flat)


def test_storage_behind_smoke():
    """被烟挡住的一面，隔着烟量出来偏低，不能写正常；挡住了还是特别热的照样报；没有挡住的照常。门也一样"""
    s, rng = site('storage_station'), np.random.default_rng(8)
    ins, stop = Inspector(s, SHARE, 22.0), s.stops('A3')[0]
    eye = Camera.from_fov(480, 360, 0.873, [0.22, 0.02, -0.06]).place(stop.position, yaw_rotation(stop.yaw), stop.pitch)
    warm = Camera.from_fov(320, 240, 0.873, [0.22, -0.02, -0.06]).place(stop.position, yaw_rotation(stop.yaw), stop.pitch)
    picture = cabin_picture(s, eye, 'A3', rng)
    x0, y0, x1, y1 = [int(v / 15) for k in (np.min, np.max) for v in k(eye.project(np.array(s.parts['A3-south'].faces[0]))[0], 0)]
    def look(celsius, smoky):
        heat = np.full((240, 320), celsius, np.float32)
        heat[:12, :12] = celsius + 5.0
        frames = [Frame(picture.copy(), eye, heat, warm) for _ in range(2)]
        chance = np.zeros((storage.CELLS[1], storage.CELLS[0]), np.float32)
        if smoky:
            chance[max(0, y0):y1 + 1, max(0, x0):x1 + 1] = 0.98
        ins.hazes = [(f.color, chance) for f in frames]
        return {(f.item, f.task): f for f in ins.inspect(frames, ['A3'], ['temperature', 'door', 'smoke'])[0]}
    clear, hidden, hot = look(24.0, False), look(24.0, True), look(80.0, True)
    assert clear['A3-south', 'temperature'].level == thermal.NORMAL and clear['A3-south', 'door'].level == thermal.NORMAL
    south = hidden['A3-south', 'temperature']
    assert south.level == thermal.UNKNOWN and '烟' in south.text and south.value == pytest.approx(24.0)
    assert hidden['A3-south', 'door'].level == thermal.UNKNOWN and min(hidden['A3-south', 'door'].detail) == -1.0
    assert hot['A3-south', 'temperature'].level == thermal.NORMAL and hot['A3-south', 'temperature'].value == pytest.approx(80.0)       # 热不热由巡检任务判断，这里只管看没看清
    square = [[(0.0, 0.0, 1.0), (1.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, 0.0, 0.0)]]
    assert storage.covered(np.zeros((24, 32), bool), eye, square) == 0.0


def test_yard_not_clear():
    """变电站测温也一样：瓷柱都对不上，就不知道量的是不是那个接头"""
    s = site('substation_110kv')
    ins = Inspector(s, SHARE, 22.0)
    stop = next(k for k in s.stops('131') if not k.zoom and 'temperature' in k.tasks)
    c, h = [Camera.from_fov(*k, [0.22, 0.0, -0.06]).place(stop.position, yaw_rotation(stop.yaw), stop.pitch) for k in ((480, 360, 0.873), (320, 240, 0.873))]
    plain = np.clip(np.random.default_rng(1).normal(120.0, 3.0, (360, 480, 3)), 0, 255).astype(np.uint8)
    found = ins.inspect([Frame(plain, c, np.full((240, 320), 24.0, np.float32), h)] * 2, stop.items, ['temperature'])[0]
    assert len(found) == len(stop.items) and all(f.level == thermal.UNKNOWN for f in found)


def test_smoke_source():
    """照着风向看烟是从哪个舱冒出来的：烟把后面的 B6 盖得更多，也看得出是 B5 冒的；真的风和气象仪差 12 度也行"""
    s = site('storage_station')
    roofs, right = s.roofs(), 0
    for k in range(24):
        a, wind = 2.0 * np.pi * k / 24, 0.4
        eye = np.array([46.0 + 28.0 * np.cos(a), 32.0 + 28.0 * np.sin(a), 11.0])
        yaw, pitch = s.aim(eye, s.middle('B5'))
        camera = Camera.from_fov(480, 360, 0.873)
        camera.t, camera.r = eye, yaw_rotation(yaw) @ pitch_rotation(pitch) @ OPTICAL
        mask = storage.plume(camera, np.array(roofs['B5']) + [1.0, 0.5, 0.0], wind + 0.2, 2.1, 12.0) > 0.4
        like = storage.source(mask, camera, roofs, wind)
        right += max(like, key=like.get) == 'B5'
        assert like['B5'] > 0.3
    assert right >= 21
    unsure = storage.source(mask, camera, {k: roofs[k] for k in ('B4', 'B5')})          # 不知道风向也能比
    assert unsure['B5'] > 0.3


@pytest.mark.parametrize('ambient', [22.0, 31.0])
def test_person_on_a_hot_day(ambient):
    """天热的时候人和周围差不多热，热像图上看不出来：不能因为这个就说没有人。天凉的时候，不热的还是不算。远处的树什么时候都不算"""
    s = site('storage_station')
    inspector, camera = Inspector(s, SHARE, ambient), Camera.from_fov(480, 360, 0.873)
    camera.t, camera.r = np.array([20.0, 0.0, 8.0]), yaw_rotation(math.radians(90.0)) @ pitch_rotation(math.radians(20.0)) @ OPTICAL
    def box(x, y, high, wide):
        uv, _ = camera.project([(x, y, high), (x, y, 0.0)])
        half = 0.5 * wide * camera.fx / float(np.linalg.norm(camera.t - [x, y, 1.0]))
        return uv[0, 0] - half, uv[0, 1], uv[0, 0] + half, uv[1, 1], 0.7
    image, heat = np.zeros((360, 480, 3), np.uint8), np.full((240, 320), ambient, np.float32)
    real, painted, tree = box(20.0, 14.0, 1.7, 0.5), box(23.0, 15.0, 1.7, 0.5), box(8.0, 90.0, 9.0, 3.0)
    warm = Camera.from_fov(320, 240, 0.873)
    warm.t, warm.r = camera.t, camera.r
    uv, _ = warm.project([(20.0, 14.0, 1.7), (20.0, 14.0, 0.0)])
    heat[int(uv[0, 1]):int(uv[1, 1]), int(uv[0, 0]) - 6:int(uv[0, 0]) + 6] = 33.5
    inspector.crowds = [(image, [real, painted, tree])]
    found = inspector.person([Frame(image, camera, heat, warm)])
    places = [(round(x), round(y)) for x, y in np.reshape(found.detail, (-1, 2))]
    assert places == ([(20, 14)] if ambient < 28.0 else [(20, 14), (23, 15)]) and found.level == thermal.NOTICE


def test_bushing_is_not_a_person():
    """变压器顶上的套管远远看着像半个人；站在旁边、站在后面露出大半身的是真人"""
    s = site('storage_station')
    inspector, camera = Inspector(s, SHARE), Camera.from_fov(480, 360, 0.873)
    eye = np.array([31.4, 21.3, 11.0])
    yaw, pitch = s.aim(eye, [56.0, 8.0, 4.5])
    camera.t, camera.r = eye, yaw_rotation(yaw + 0.35) @ pitch_rotation(pitch) @ OPTICAL
    def box(x, y, low, high, wide=0.3):
        uv, _ = camera.project([(x, y, low), (x, y, high)])
        half = 0.5 * wide * camera.fx / float(np.linalg.norm(camera.t - [x, y, low]))
        return uv[1, 0] - half, uv[1, 1], uv[0, 0] + half, uv[0, 1], 0.6
    skid = s.units['P3']
    assert inspector.bushing(camera, box(skid.x + 0.28, skid.y, 2.35, 3.1))
    assert not inspector.bushing(camera, box(skid.x - 4.5, skid.y + 0.5, 0.0, 1.7)) and not inspector.bushing(camera, box(skid.x + 0.3, skid.y + 3.5, 0.0, 1.7))


def test_doors_verdict():
    """一面上的几扇门：有开着的就写开着的，没有拍到的、说不清的写没看清"""
    rules = rules_of('storage')['door']
    assert storage.judge_doors([0.0, 0.02, 0.1, 0.0], rules) == (thermal.NORMAL, '4 扇门都关着', [])
    assert storage.judge_doors([0.0, 0.95, -1.0, 0.0], rules) == (thermal.NOTICE, '从西往东第 2 扇没有关好', [3])
    assert storage.judge_doors([-1.0, 0.0, 0.5, 0.0], rules) == (thermal.UNKNOWN, '第 1、3 扇没有看清', [1, 3])


def test_trend():
    t = np.arange(0.0, 60.0, 6.0)
    assert storage.trend(t, 60.0 + 3.0 * t / 60.0) == pytest.approx(3.0)
    assert not np.isfinite(storage.trend(t[:2], [60.0, 61.0])) and storage.trend(t, [70.0] * len(t)) == pytest.approx(0.0)


def test_storage_models():
    """两个网络在没见过的画上：有没有烟、门开没开，大多看得对"""
    rng = np.random.default_rng(92)
    smoke, door = storage.SmokeNet(os.path.join(SHARE, 'models', 'smoke.onnx')), storage.DoorNet(os.path.join(SHARE, 'models', 'door.onnx'))
    seen, clean, opened, shut = [], [], [], []
    while len(seen) < 25 or len(clean) < 40 or len(opened) < 25:
        for image, cells, doors in storage_painter.paint(rng):
            count, _, stats, _ = cv2.connectedComponentsWithStats((smoke(image) > 0.5).astype(np.uint8), connectivity=8)
            found = count > 1 and stats[1:, cv2.CC_STAT_AREA].max() >= 9
            if (cells == 1).sum() >= 20:
                seen.append(found)
            elif not cells.any():
                clean.append(found)
            for patch, label in doors:
                (opened if label else shut).append(float(door([patch])[0]))
    assert np.mean(seen) > 0.6 and np.mean(clean) < 0.05         # 画里有很淡的烟，单看一张会漏
    assert np.mean(np.array(opened) > 0.5) > 0.8 and np.mean(np.array(shut) > 0.5) < 0.06
