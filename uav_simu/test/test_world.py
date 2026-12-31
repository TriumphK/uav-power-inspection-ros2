import os
import xml.etree.ElementTree as ElementTree

import numpy as np
import pytest
import yaml

from uav_simu.shapes import blade_mesh, cap_mesh, string_mesh, tower_mesh
from uav_simu.turbine_world import blade_picture
from uav_simu.world_maker import make_world
from uav_sites import load_site

HERE = os.path.dirname(__file__)
SITES = os.path.join(HERE, '..', '..', 'uav_sites', 'config')


def site(name):
    path = os.path.join(SITES, name + '.yaml')
    if not os.path.isfile(path):
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('uav_sites'), 'config', name + '.yaml')
    return load_site(path)


@pytest.mark.parametrize('name', ['line_220kv', 'power_station', 'solar_farm', 'wind_turbine', 'feeder_10kv', 'substation_110kv', 'storage_station'])
def test_world(name, tmp_path):
    """场景文件是合法的 XML，用到的网格、贴图都在，名字不重复"""
    path, _ = make_world(site(name), os.path.join(HERE, '..', 'config', name + '_scene.yaml'), str(tmp_path), os.path.join(HERE, '..', 'meshes'), wind=3.0)
    world = ElementTree.parse(path).getroot().find('world')
    names = [m.get('name') for m in world.findall('model')]
    assert len(set(names)) == len(names)
    for uri in world.iter('uri'):
        assert os.path.isfile(uri.text.replace('file://', '')), uri.text
    for texture in world.iter('albedo_map'):
        assert os.path.isfile(texture.text), texture.text
    for link in world.iter('link'):
        for kind in ('visual', 'collision'):
            inside = [k.get('name') for k in link.findall(kind)]
            assert len(set(inside)) == len(inside)
    assert float(world.find('wind/linear_velocity').text.split()[0]) == pytest.approx(3.0)
    truth = yaml.safe_load((tmp_path / 'truth.yaml').read_text(encoding='utf-8'))
    assert {'strings', 'cabinets', 'faults', 'blades', 'damage', 'joints', 'heat'} & set(truth)


def test_quiet_storage(tmp_path):
    """储能站没有险情的场景：没有烟，也没有特别热的舱，别的问题还在"""
    path, _ = make_world(site('storage_station'), os.path.join(HERE, '..', 'config', 'storage_station_quiet_scene.yaml'), str(tmp_path), os.path.join(HERE, '..', 'meshes'))
    truth = yaml.safe_load((tmp_path / 'truth.yaml').read_text(encoding='utf-8'))
    assert 'smoke' not in [m.get('name') for m in ElementTree.parse(path).getroot().find('world').findall('model')]
    assert not truth['smoke'] and max(truth['heat'].values()) < 60.0 and truth['open'] and len(truth['people']) == 3


def test_meshes():
    """法向朝外，面没有退化"""
    data = site('line_220kv').data
    full, broken = string_mesh(data['string']), string_mesh(data['string'], [3])
    assert len(broken.faces) == len(full.faces) * 13 // 14
    for m in (tower_mesh(data['tower']), full, cap_mesh(data['string'])):
        p, n, f = np.array(m.points), np.array(m.normals), np.array(m.faces)
        g = np.cross(p[f[:, 1]] - p[f[:, 0]], p[f[:, 2]] - p[f[:, 0]])
        assert (np.linalg.norm(g, axis=1) > 1e-12).all()
        assert ((g * n[f].mean(1)).sum(1) > 0.0).all()


def test_blade_mesh():
    """叶片：和站点里算的一样大，法向朝外；缺陷画在说好的那一面"""
    s = site('wind_turbine')
    rotor = s.rotor()
    m = blade_mesh(s, rotor, 'B')
    p, n, f = np.array(m.points), np.array(m.normals), np.array(m.faces)
    b, _ = rotor.axes('B')
    r = (p - rotor.hub) @ b
    assert r.min() == pytest.approx(s.root, abs=0.05) and r.max() == pytest.approx(s.radius, abs=0.05)
    g = np.cross(p[f[:, 1]] - p[f[:, 0]], p[f[:, 2]] - p[f[:, 0]])
    good = np.linalg.norm(g, axis=1) > 1e-9
    assert good.mean() > 0.97 and ((g * n[f].mean(1)).sum(1)[good] > 0.0).mean() > 0.99
    clean, _ = blade_picture(s, 'B', [], 3)
    dirty, truth = blade_picture(s, 'B', [{'kind': 'burn', 'r': 20.0, 'at': 'suction', 'x': 0.4, 'length': 0.3, 'width': 0.3}], 3)
    rows, columns = np.nonzero(np.abs(clean.astype(int) - dirty.astype(int)).max(2) > 30)
    assert abs(s.radius - rows.mean() / len(clean) * (s.radius - s.root) - 20.0) < 0.1
    assert columns.max() < 0.5 * clean.shape[1] and 100.0 < truth[0]['area'] < 900.0       # 背风面是前一半


def test_drone_models(tmp_path):
    """两种机型：质量和算法里用的一样，PX4 要的传感器名字都在"""
    pytest.importorskip('xacro')
    pytest.importorskip('ament_index_python')
    from uav_simu.gz_setup import drone_model
    for model, mass in (('x500', 2.18), ('fast250', 1.25)):
        root = ElementTree.fromstring(drone_model(model, 'uav2', [1.0, 2.0, 0.3, 0.5], 'gz'))
        assert root.get('name') == 'uav2'
        assert sum(float(m.text) for m in root.iter('mass')) == pytest.approx(mass, abs=1e-6)
        sensors = {s.get('name') for s in root.iter('sensor')}
        assert {'imu_sensor', 'air_pressure_sensor', 'magnetometer_sensor', 'front_camera', 'thermal_camera', 'down_camera'} <= sensors
        assert any(p.get('filename') == 'uav_autopilot_system' for p in root.iter('plugin'))
        root = ElementTree.fromstring(drone_model(model, 'uav2', [1.0, 2.0, 0.3, 0.5], 'px4', gps='true'))
        assert not any(p.get('filename') == 'uav_autopilot_system' for p in root.iter('plugin'))
        assert any(s.get('name') == 'navsat_sensor' for s in root.iter('sensor'))


def test_gimbal_model():
    """装了云台：总重、重心不变，两个相机都在云台上，视角能改"""
    pytest.importorskip('xacro')
    pytest.importorskip('ament_index_python')
    from uav_simu.gz_setup import drone_model
    root = ElementTree.fromstring(drone_model('x500', 'uav1', [0.0, 0.0, 0.3, 0.0], 'gz', gimbal='true', front_fov=0.5))
    assert sum(float(m.text) for m in root.iter('mass')) == pytest.approx(2.18, abs=1e-6)
    links = {k.get('name'): k for k in root.findall('link')}
    total = np.zeros(3)
    for name in ('base_link', 'gimbal_link'):
        inertial = links[name].find('inertial')
        at = np.zeros(3)
        for pose in (links[name].find('pose'), inertial.find('pose')):
            if pose is not None:
                at += np.array([float(v) for v in pose.text.split()[:3]])
        total += float(inertial.find('mass').text) * at
    assert np.abs(total).max() < 1e-6
    assert {k.get('name') for k in links['gimbal_link'].iter('sensor')} == {'front_camera', 'thermal_camera'}
    assert float(next(k for k in links['gimbal_link'].iter('sensor') if k.get('name') == 'front_camera').find('camera/horizontal_fov').text) == pytest.approx(0.5)
    assert any(p.get('filename') == 'uav_gimbal_system' for p in root.iter('plugin'))


def test_zoom_model():
    """看表要长焦：装在同一个云台上，不装的时候没有这个相机"""
    pytest.importorskip('xacro')
    pytest.importorskip('ament_index_python')
    from uav_simu.gz_setup import drone_model
    root = ElementTree.fromstring(drone_model('x500', 'uav1', [0.0, 0.0, 0.3, 0.0], 'gz', gimbal='true', front_fov=0.873, zoom_fov=0.12))
    head = next(k for k in root.findall('link') if k.get('name') == 'gimbal_link')
    zoom = next(k for k in head.iter('sensor') if k.get('name') == 'zoom_camera')
    assert float(zoom.find('camera/horizontal_fov').text) == pytest.approx(0.12)
    assert sum(float(m.text) for m in root.iter('mass')) == pytest.approx(2.18, abs=1e-6)


def test_smoke_puff():
    """烟团：法向朝外，没有破洞"""
    from uav_simu.storage_world import puff_mesh
    m = puff_mesh(1)
    p, n, f = np.array(m.points), np.array(m.normals), np.array(m.faces)
    g = np.cross(p[f[:, 1]] - p[f[:, 0]], p[f[:, 2]] - p[f[:, 0]])
    good = np.linalg.norm(g, axis=1) > 1e-9
    assert good.mean() > 0.95 and ((g * n[f].mean(1)).sum(1)[good] > 0.0).all()
    assert 0.4 < np.linalg.norm(p, axis=1).min() and np.linalg.norm(p, axis=1).max() < 1.4
