import os
import xml.etree.ElementTree as ElementTree

import numpy as np
import pytest
import yaml

from uav_simu.shapes import cap_mesh, string_mesh, tower_mesh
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


@pytest.mark.parametrize('name', ['line_220kv', 'power_station'])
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
    assert 'strings' in truth or 'cabinets' in truth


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
