import math
import os

import cv2
import numpy as np
import yaml

from uav_landing.markers import cabinet_label, enlarge, pad_marker
from uav_simu.shapes import Mesh, cap_mesh, string_mesh, tower_mesh
from uav_sites.panels import PANELS

"""
    由站点配置（uav_sites）和场景配置（config/*_scene.yaml）生成 Gazebo 的场景
    ---网格、贴图、sdf 都写到一个目录里，改了配置重新启动就行，不用手工建模
    ---同时写一份 truth.yaml：哪里有缺陷、哪里热、人在哪里，测试时打分用
"""

WORLD = 'inspection'
# map 的原点在哪里：纬度、经度、海拔。只有 PX4 用得到
# 选的是磁偏角接近 0 的地方：Gazebo 的磁罗盘和 PX4 对磁偏角的正负理解相反，在别处 PX4 的朝向会差两倍磁偏角
ORIGIN = (40.1, 94.7, 1100.0)


# ---------- 拼 sdf 用的小工具 ----------
def nums(values):
    return ' '.join(f'{float(v):.6g}' for v in values)


def paint(color, shine=0.1, texture=None):
    c, s = nums(list(color)[:3]) + ' 1', nums([shine] * 3) + ' 1'
    pbr = ''
    if texture:
        pbr = f'<pbr><metal><albedo_map>{texture}</albedo_map><metalness>0.0</metalness><roughness>0.9</roughness></metal></pbr>'
    return f'<material><ambient>{c}</ambient><diffuse>{c}</diffuse><specular>{s}</specular>{pbr}</material>'


def box(size):
    return f'<geometry><box><size>{nums(size)}</size></box></geometry>'


def cylinder(radius, length):
    return f'<geometry><cylinder><radius>{radius:.5g}</radius><length>{length:.5g}</length></cylinder></geometry>'


def sphere(radius):
    return f'<geometry><sphere><radius>{radius:.5g}</radius></sphere></geometry>'


def mesh(path, scale=(1, 1, 1)):
    return f'<geometry><mesh><uri>file://{path}</uri><scale>{nums(scale)}</scale></mesh></geometry>'


def visual(name, pose, geometry, material='', heat=None, shadows=True, only_heat=False):
    """heat 是温度，度。没有写的和环境温度一样。only_heat：只有热像仪看得到，可见光相机看不到"""
    hot = '<visibility_flags>2</visibility_flags>' if only_heat else ''
    if heat is not None:
        hot += ('<plugin filename="gz-sim-thermal-system" name="gz::sim::systems::Thermal">'
                f'<temperature>{heat + 273.15:.2f}</temperature></plugin>')
    cast = '' if shadows else '<cast_shadows>false</cast_shadows>'
    return f'<visual name="{name}"><pose>{nums(pose)}</pose>{geometry}{material}{cast}{hot}</visual>'


def collision(name, pose, geometry, friction=None):
    surface = ''
    if friction is not None:
        surface = f'<surface><friction><ode><mu>{friction}</mu><mu2>{friction}</mu2></ode></friction></surface>'
    return f'<collision name="{name}"><pose>{nums(pose)}</pose>{geometry}{surface}</collision>'


def static_model(name, parts, pose=(0, 0, 0, 0, 0, 0)):
    return (f'<model name="{name}"><static>true</static><pose>{nums(pose)}</pose>\n<link name="link">\n'
            + '\n'.join(parts) + '\n</link></model>')


def facing(point, yaw):
    """竖着的方片：正面朝 yaw，站在前面看，图是正的"""
    return [*point, math.pi / 2.0, 0.0, yaw + math.pi / 2.0]


class WorldMaker:
    """公用的部分：停机坪、会走的平台、地面、光照、写文件。每种场景各写自己的 build"""

    camera_pose = '-12 -10 8 0 0.4 0.7'
    sky = (0.62, 0.74, 0.90)
    sun = (-0.35, 0.25, -0.9)

    def __init__(self, site, scene, out, meshes, wind=0.0, wind_yaw=0.0, px4=False, shadows=True):
        self.site = site
        self.scene = scene
        self.out = out
        self.quad = os.path.join(meshes, 'quad.obj')
        self.person = os.path.join(meshes, 'person.obj')
        self.wind = [wind * math.cos(wind_yaw), wind * math.sin(wind_yaw), 0.0]
        self.px4 = px4
        self.shadows = shadows
        self.models = []
        self.truth = {'site': site.name, 'ambient': float(scene['ambient'])}
        os.makedirs(out, exist_ok=True)

    def save_mesh(self, name, shape):
        return shape.save(os.path.join(self.out, name))

    def save_image(self, name, picture):
        path = os.path.join(self.out, name)
        cv2.imwrite(path, picture)
        return path

    # ---------- 停机坪和平台 ----------
    def add_pads(self):
        for pad in self.site.pads:
            picture = self.save_image(f'pad_{pad.id}.png', pad_marker(pad.id, 1000))
            deck, z = pad.size + 0.16, pad.position[2]

            def top(height):
                """坪面在 height 高"""
                return [visual('deck', [0, 0, height - 0.01, 0, 0, 0], box([deck, deck, 0.018]), paint([0.75, 0.6, 0.1])),
                        visual('marker', [0, 0, height + 0.001, 0, 0, 0], mesh(self.quad, [pad.size, pad.size, 1]),
                               paint([1, 1, 1], 0.0, picture), shadows=False)]

            if pad.moving:
                self.models.append(self.robot(pad, deck, top(z)))
            else:
                parts = top(z) + [collision('deck', [0, 0, 0.5 * z, 0, 0, 0], box([deck, deck, z]), 1.0)]
                self.models.append(static_model(f'pad_{pad.name}', parts, [pad.position[0], pad.position[1], 0, 0, 0, pad.yaw]))

    @staticmethod
    def robot(pad, deck, top):
        """顶上带停机坪的两轮差速机器人，用 cmd_vel 控制"""
        z, name, radius = pad.position[2], pad.name, 0.10
        length, width = 0.80 * deck, 0.62 * deck
        body, middle = z - 0.10, 0.06 + 0.5 * (z - 0.10)
        wheel_y = 0.5 * width + 0.03
        parts = [
            '<inertial><pose>0 0 0.15 0 0 0</pose><mass>45</mass><inertia><ixx>1.8</ixx><iyy>2.6</iyy><izz>3.8</izz></inertia></inertial>',
            visual('body', [0, 0, middle, 0, 0, 0], box([length, width, body]), paint([0.16, 0.22, 0.30], 0.3)),
            visual('front', [0.5 * length, 0, 0.6 * z, 0, 0, 0], box([0.02, 0.5 * width, 0.05]), paint([0.1, 0.7, 0.9], 0.6)),
            collision('body', [0, 0, middle, 0, 0, 0], box([length, width, body])),
            collision('deck', [0, 0, z - 0.01, 0, 0, 0], box([deck, deck, 0.02]), 1.0), *top]
        for end, x in (('front', 0.4 * length), ('back', -0.4 * length)):
            parts += [visual(f'caster_{end}', [x, 0, 0.05, 0, 0, 0], sphere(0.05), paint([0.1, 0.1, 0.1])),
                      collision(f'caster_{end}', [x, 0, 0.05, 0, 0, 0], sphere(0.05), 0.0)]
        wheels = []
        for side, y in (('left', wheel_y), ('right', -wheel_y)):
            wheels.append(f"""<link name="{side}_wheel"><pose>{nums([0, y, radius, -math.pi / 2.0, 0, 0])}</pose>
<inertial><mass>1.5</mass><inertia><ixx>0.0045</ixx><iyy>0.0045</iyy><izz>0.0075</izz></inertia></inertial>
{visual('wheel', [0] * 6, cylinder(radius, 0.05), paint([0.08, 0.08, 0.08]))}{collision('wheel', [0] * 6, cylinder(radius, 0.05), 1.2)}
</link>
<joint name="{side}_wheel_joint" type="revolute"><parent>base_link</parent><child>{side}_wheel</child>
<axis><xyz expressed_in="__model__">0 1 0</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis></joint>""")
        return f"""<model name="{name}"><pose>{nums([pad.position[0], pad.position[1], 0, 0, 0, pad.yaw])}</pose>
<link name="base_link">
{chr(10).join(parts)}
</link>
{chr(10).join(wheels)}
<plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
  <left_joint>left_wheel_joint</left_joint><right_joint>right_wheel_joint</right_joint>
  <wheel_separation>{2.0 * wheel_y:.4f}</wheel_separation><wheel_radius>{radius}</wheel_radius>
  <topic>/model/{name}/cmd_vel</topic><odom_topic>/model/{name}/wheel_odometry</odom_topic><tf_topic>/model/{name}/tf</tf_topic>
  <max_linear_acceleration>1.0</max_linear_acceleration><min_linear_acceleration>-1.0</min_linear_acceleration>
  <max_angular_acceleration>2.5</max_angular_acceleration><min_angular_acceleration>-2.5</min_angular_acceleration>
</plugin>
<plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
  <dimensions>3</dimensions><odom_publish_frequency>30</odom_publish_frequency>
  <odom_frame>map</odom_frame><robot_base_frame>{name}/base_link</robot_base_frame>
</plugin>
</model>"""

    def add_ground(self, color, repeat=0.0, texture=None, heat=None, center=(0.0, 0.0)):
        """地面。repeat 是贴图多少米重复一次，heat 是温度，center 是中心在哪里"""
        size = 600.0
        plate = Mesh()
        half = 0.5 * size
        plate.quad([-half, -half, 0], [half, -half, 0], [half, half, 0], [-half, half, 0])
        if texture:
            plate.uvs = [(u * size / repeat, v * size / repeat) for u, v in plate.uvs]
        look = visual('ground', [0] * 6, mesh(self.save_mesh('ground.obj', plate)), paint(color, 0.0, texture), heat=heat, shadows=False)
        plane = '<geometry><plane><normal>0 0 1</normal><size>600 600</size></plane></geometry>'
        self.models.append(static_model('ground', [look, collision('ground', [0] * 6, plane, 1.0)], [*center, 0, 0, 0, 0]))

    @staticmethod
    def grass(color, size=512):
        """草地：几层粗细不同的噪声叠起来，能无缝拼接"""
        rng = np.random.default_rng(4)
        value = np.zeros((size, size), np.float32)
        for cells, weight in ((8, 0.5), (32, 0.3), (128, 0.35), (256, 0.25)):
            tile = rng.random((cells, cells)).astype(np.float32)
            wrapped = np.pad(tile, 1, mode='wrap')
            scale = size // cells
            value += weight * cv2.resize(wrapped, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)[scale:-scale, scale:-scale]
        value = (value - value.mean()) / value.std()
        rgb = np.asarray(color, np.float32)[None, None] * (1.0 + 0.16 * value[..., None])
        rgb[..., 0] += 0.02 * value
        return (np.clip(rgb, 0.0, 1.0) * 255).astype(np.uint8)[..., ::-1]

    def add_trees(self):
        """围栏外面的树，只是背景"""
        rng = np.random.default_rng(7)
        x0, y0, _, x1, y1, _ = [float(v) for v in self.site.data['fence']]
        trunks, crowns = Mesh(), Mesh()
        for _ in range(46):
            x, side = rng.uniform(x0 - 40, x1 + 40), 1.0 if rng.random() < 0.5 else -1.0
            y = (y1 if side > 0 else y0) + side * rng.uniform(6.0, 60.0)
            h, r = rng.uniform(5.0, 10.0), rng.uniform(1.6, 2.8)
            trunks.lathe([(0.16, 0.35 * h), (0.22, 0.0)], (x, y, 0.0), 6)
            for top, bottom, wide in ((1.0, 0.62, 0.6), (0.82, 0.42, 0.8), (0.62, 0.22, 1.0)):
                crowns.lathe([(0.0, top * h), (wide * r, bottom * h), (0.0, bottom * h)], (x, y, 0.0), 9)
        self.models.append(static_model('trees', [
            visual('trunks', [0] * 6, mesh(self.save_mesh('trunks.obj', trunks)), paint([0.32, 0.24, 0.16]), shadows=False),
            visual('crowns', [0] * 6, mesh(self.save_mesh('crowns.obj', crowns)), paint([0.17, 0.33, 0.15]), shadows=False)]))

    # ---------- 写文件 ----------
    def build(self):
        raise NotImplementedError

    def save(self, drones=()):
        """drones 是无人机的 <model>，已经放好了位置。返回场景文件"""
        self.build()
        self.add_pads()
        with open(os.path.join(self.out, 'truth.yaml'), 'w', encoding='utf-8') as f:
            yaml.safe_dump(self.truth, f, allow_unicode=True, sort_keys=False)
        systems = [('physics', 'Physics'), ('user-commands', 'UserCommands'), ('scene-broadcaster', 'SceneBroadcaster')]
        if self.px4:
            systems += [('imu', 'Imu'), ('magnetometer', 'Magnetometer'), ('air-pressure', 'AirPressure'), ('navsat', 'NavSat')]
        plugins = '\n'.join(f'<plugin filename="gz-sim-{f}-system" name="gz::sim::systems::{n}"/>' for f, n in systems)
        text = f"""<?xml version="1.0"?>
<!-- 由 uav_simu/world_maker.py 生成，不要手改 -->
<sdf version="1.9">
<world name="{WORLD}">
<physics name="4ms" type="ode"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor></physics>
{plugins}
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
<gravity>0 0 -9.8</gravity>
<magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
<atmosphere type="adiabatic"><temperature>{float(self.scene['ambient']) + 273.15:.2f}</temperature></atmosphere>
<wind><linear_velocity>{nums(self.wind)}</linear_velocity></wind>
<spherical_coordinates><surface_model>EARTH_WGS84</surface_model><world_frame_orientation>ENU</world_frame_orientation>
<latitude_deg>{ORIGIN[0]}</latitude_deg><longitude_deg>{ORIGIN[1]}</longitude_deg><elevation>{ORIGIN[2]}</elevation></spherical_coordinates>
<scene><ambient>0.55 0.55 0.55 1</ambient><background>{nums(self.sky)} 1</background><shadows>{str(self.shadows).lower()}</shadows><grid>false</grid></scene>
<light type="directional" name="sun"><cast_shadows>{str(self.shadows).lower()}</cast_shadows><pose>0 0 60 0 0 0</pose>
<diffuse>0.85 0.85 0.82 1</diffuse><specular>0.3 0.3 0.3 1</specular><direction>{nums(self.sun)}</direction></light>
{chr(10).join(self.models)}
{chr(10).join(drones)}
</world>
</sdf>
"""
        path = os.path.join(self.out, 'world.sdf')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(text)
        return path


class LineWorld(WorldMaker):
    """一段输电线路"""

    camera_pose = '-22 -34 16 0 0.12 0.75'

    def build(self):
        site, scene = self.site, self.scene
        self.sky = scene.get('sky', self.sky)
        self.add_ground([1, 1, 1], 24.0, self.save_image('grass.png', self.grass(scene.get('ground', [0.36, 0.42, 0.24]))))
        self.add_trees()

        steel = paint([0.60, 0.62, 0.64], 0.4)
        shape = site.tower_shape
        tower = self.save_mesh('tower.obj', tower_mesh(shape))
        height, width = float(shape['height']), float(shape['width'])
        for t in site.towers:
            parts = [visual('tower', [0] * 6, mesh(tower), steel),
                     collision('body', [0, 0, 0.5 * height, 0, 0, 0], box([0.75 * width, 0.75 * width, height]))]
            for i, arm in enumerate(shape['arms']):
                parts.append(collision(f'arm_{i}', [0, 0, float(arm['z']) + 0.2, 0, 0, 0], box([0.5, 2.0 * float(arm['half']), 0.5])))
            self.models.append(static_model(t.name, parts, [t.x, t.y, 0, 0, 0, t.yaw]))

        self.add_strings()
        self.add_wires()

    def add_strings(self):
        """绝缘子串。钢帽一直在，伞裙缺了、烧了按场景配置来"""
        site, scene = self.site, self.scene
        s = site.data['string']
        length, diameter = float(s['length']), float(s['diameter'])
        glass, burnt_color = paint([0.52, 0.74, 0.62], 0.7), paint([0.10, 0.08, 0.07], 0.1)
        caps = self.save_mesh('caps.obj', cap_mesh(s))
        normal = float(scene['conductor'])
        self.truth['strings'] = {}
        for p in site.strings:
            state = scene.get('strings', {}).get(p.id, {})
            missing, burnt = list(state.get('missing', [])), list(state.get('burnt', []))
            clamp = float(state.get('clamp', normal))
            gone = sorted(missing + burnt)
            key = '_'.join(str(k) for k in gone) or 'full'
            body = self.save_mesh(f'discs_{key}.obj', string_mesh(s, gone))
            tower = next(t for t in site.towers if t.name == p.tower)
            parts = [visual('caps', [0] * 6, mesh(caps), paint([0.34, 0.35, 0.37], 0.5)), visual('discs', [0] * 6, mesh(body), glass),
                     visual('clamp', [0, 0, -length - 0.02, 0, 0, 0], box([0.36, 0.07, 0.10]), paint([0.5, 0.52, 0.54], 0.5), heat=clamp),
                     collision('string', [0, 0, -0.5 * length, 0, 0, 0], cylinder(0.5 * diameter, length))]
            if burnt:
                dark = self.save_mesh(f'burnt_{key}.obj', string_mesh(s, only=burnt))
                parts.append(visual('burnt', [0] * 6, mesh(dark), burnt_color))
            self.models.append(static_model(f'string_{p.id}', parts, [*p.top, 0, 0, tower.yaw]))
            self.truth['strings'][p.id] = {'missing': missing, 'burnt': burnt, 'clamp': clamp}

    def add_wires(self):
        live, ground, parts = Mesh(), Mesh(), []
        radius = float(self.site.data['conductor']['radius'])
        for name, a, b in self.site.spans():
            points = self.site.curve(a, b, 12)
            (ground if name.endswith('g') else live).tube(points, 0.02)
            coarse = [np.asarray(p) for p in self.site.curve(a, b, 4)]
            for i, (p, q) in enumerate(zip(coarse, coarse[1:])):
                d = q - p
                pose = [*(0.5 * (p + q)), 0.0, math.acos(max(-1.0, min(1.0, d[2] / np.linalg.norm(d)))), math.atan2(d[1], d[0])]
                parts.append(collision(f'{name}_{i}', pose, cylinder(radius, np.linalg.norm(d))))
        parts += [visual('live', [0] * 6, mesh(self.save_mesh('live.obj', live)), paint([0.30, 0.31, 0.33], 0.4), heat=float(self.scene['conductor'])),
                  visual('ground', [0] * 6, mesh(self.save_mesh('ground_wire.obj', ground)), paint([0.42, 0.42, 0.42], 0.4))]
        self.models.append(static_model('wires', parts))


class StationWorld(WorldMaker):
    """一层供电小室。不画屋顶，从上面能看到里面"""

    camera_pose = '9 -15 17 0 0.95 1.57'
    sky = (0.80, 0.83, 0.86)
    sun = (-0.10, 0.12, -0.98)

    def build(self):
        site = self.site
        self.shadows = False
        self.add_ground([0.60, 0.61, 0.60])
        self.models.append(static_model('walls', [
            visual(f'wall_{i}', [*c, 0, 0, 0], box([2.0 * v for v in h]), paint([0.86, 0.86, 0.82])) + collision(f'wall_{i}', [*c, 0, 0, 0], box([2.0 * v for v in h]))
            for i, (c, h, _) in enumerate(site.walls())]))
        signs = []
        for room in site.rooms:
            picture = self.save_image(f'sign_{room.name}.png', self.text(room.name.upper(), 420, 120, (120, 60, 10), (245, 245, 245)))
            out = -1.0 if room.door_side == 'south' else 1.0        # 门牌挂在走廊这一面，门的旁边
            at = [room.door[0] + 0.5 * room.door_width + 0.45, room.door[1] + out * (0.5 * site.wall + 0.004), 1.8]
            signs.append(visual(f'sign_{room.name}', facing(at, out * math.pi / 2.0), mesh(self.quad, [0.7, 0.2, 1]), paint([1, 1, 1], 0.0, picture)))
        self.models.append(static_model('signs', signs))
        self.add_cabinets()
        self.add_people()

    def add_cabinets(self):
        normal_heat = float(self.scene['cabinet'])
        self.truth['cabinets'] = {}
        for c in self.site.cabinets():
            change = self.scene.get('cabinets', {}).get(c.id, {})
            state = {k: change.get(k, v) for k, v in c.normal.items()}
            width, depth, height = c.size
            body = [visual('body', [0, 0, 0, 0, 0, 0], box([depth, width - 0.006, height]), paint([0.70, 0.73, 0.74], 0.2), heat=normal_heat),
                    collision('body', [0, 0, 0, 0, 0, 0], box([depth, width, height]))]
            picture = self.save_image(f'panel_{c.id}.png', panel_picture(c, state))
            front = 0.5 * depth
            body.append(visual('front', facing([front + 0.003, 0, 0], 0.0), mesh(self.quad, [width, height, 1]), paint([1, 1, 1], 0.0, picture), heat=normal_heat))
            hot = change.get('hot')
            if hot is not None:
                x, z = change.get('at', [0.0, 1.0])
                # 中间最热，往外慢慢变凉
                for i, (radius, part) in enumerate(((0.16, 0.25), (0.10, 0.6), (0.055, 1.0))):
                    body.append(visual(f'hot_{i}', [front + 0.004 + 0.002 * i, x, z - 0.5 * height, 0, math.pi / 2.0, 0], cylinder(radius, 0.002),
                                       paint(PANEL_COLOR, 0.0), heat=normal_heat + part * (float(hot) - normal_heat), only_heat=True))
            self.models.append(static_model(f'cabinet_{c.id}', body, [*c.center, 0, 0, c.yaw]))
            self.truth['cabinets'][c.id] = dict(state, hot=float(hot) if hot is not None else normal_heat)

    def add_people(self):
        self.truth['people'] = []
        for i, p in enumerate(self.scene.get('people', [])):
            x, y = [float(v) for v in p['position']]
            self.models.append(static_model(f'person_{i + 1}', [
                visual('person', [0] * 6, mesh(self.person), heat=33.5), collision('person', [0, 0, 0.9, 0, 0, 0], cylinder(0.25, 1.8))],
                [x, y, 0, 0, 0, math.radians(float(p.get('yaw', 0.0)))]))
            room = self.site.room_at(x, y)
            self.truth['people'].append({'position': [x, y], 'room': room.name if room else 'corridor'})

    @staticmethod
    def text(words, width, height, color, back):
        """贴图上的字，只有字母和数字。颜色是 BGR"""
        picture = np.full((height, width, 3), back, np.uint8)
        scale = 0.6 * height / 22.0
        (w, h), _ = cv2.getTextSize(words, cv2.FONT_HERSHEY_SIMPLEX, scale, 2)
        scale = min(scale, scale * 0.9 * width / max(1, w))
        (w, h), _ = cv2.getTextSize(words, cv2.FONT_HERSHEY_SIMPLEX, scale, 2)
        cv2.putText(picture, words, ((width - w) // 2, (height + h) // 2), cv2.FONT_HERSHEY_SIMPLEX, scale, color, max(2, height // 30), cv2.LINE_AA)
        return picture


PANEL_COLOR = (0.745, 0.765, 0.765)


def panel_picture(cabinet, state, density=300):
    """画一个柜面，density 是每米多少像素。指示灯、旋钮按 state 画"""
    width, height = int(round(cabinet.size[0] * density)), int(round(cabinet.size[2] * density))
    base = tuple(int(255 * v) for v in PANEL_COLOR[::-1])
    picture = np.full((height, width, 3), base, np.uint8)

    def at(x, z):
        return int(round(0.5 * width + x * density)), int(round(height - z * density))

    def rectangle(x0, z0, x1, z1, color, line=-1):
        cv2.rectangle(picture, at(x0, z1), at(x1, z0), color, line, cv2.LINE_AA)

    w = cabinet.size[0]
    edge = (120, 120, 118)
    rectangle(-0.5 * w + 0.01, 0.02, 0.5 * w - 0.01, cabinet.size[2] - 0.02, edge, 2)
    panel = PANELS.get(cabinet.panel)
    if panel is None:
        # 没有指示灯的柜子：电池架画一排排电池，别的画百叶
        if cabinet.panel == 'rack':
            for z in np.arange(0.2, cabinet.size[2] - 0.35, 0.38):
                rectangle(-0.5 * w + 0.04, z - 0.03, 0.5 * w - 0.04, z, (70, 90, 60))
                for x in np.arange(-0.5 * w + 0.07, 0.5 * w - 0.14, 0.13):
                    rectangle(x, z, x + 0.11, z + 0.24, (60, 60, 60))
                    rectangle(x + 0.02, z + 0.24, x + 0.05, z + 0.26, (40, 40, 200))
                    rectangle(x + 0.07, z + 0.24, x + 0.10, z + 0.26, (180, 80, 30))
        else:
            for z in np.arange(0.25, 0.75, 0.05):
                rectangle(-0.35 * w, z, 0.35 * w, z + 0.02, (90, 92, 92))
        cv2.putText(picture, cabinet.id, at(-0.12, cabinet.size[2] - 0.17), cv2.FONT_HERSHEY_SIMPLEX, 1.3, (60, 40, 20), 3, cv2.LINE_AA)
        return picture

    # 标识牌和编号
    size = int(round(panel.label_size * density)) // 10 * 10
    x, y = at(*panel.label)
    picture[y - size // 2:y - size // 2 + size, x - size // 2:x - size // 2 + size] = enlarge(cabinet_label(cabinet.tag, 10), size // 10)[..., None]
    cv2.putText(picture, cabinet.id, at(-0.06, panel.label[1] - 0.05), cv2.FONT_HERSHEY_SIMPLEX, 1.7, (60, 40, 20), 4, cv2.LINE_AA)
    # 指示灯：亮的时候中间更白，不亮是暗暗的同一种颜色
    for lamp in panel.lamps:
        r = int(round(0.5 * lamp.size * density))
        c = at(lamp.x, lamp.z)
        color = np.array(lamp.color[::-1], float)
        cv2.circle(picture, c, int(r * 1.35), (95, 95, 95), -1, cv2.LINE_AA)
        if state.get(lamp.name):
            cv2.circle(picture, c, r, tuple(color), -1, cv2.LINE_AA)
            cv2.circle(picture, c, int(r * 0.45), tuple(0.35 * color + 0.65 * 255), -1, cv2.LINE_AA)
        else:
            cv2.circle(picture, c, r, tuple(0.22 * color + 22), -1, cv2.LINE_AA)
    # 旋钮：黑色圆盘，白色指针
    if panel.knob is not None:
        r = int(round(0.5 * panel.knob.size * density))
        c = at(panel.knob.x, panel.knob.z)
        cv2.circle(picture, c, int(r * 1.12), (150, 152, 152), -1, cv2.LINE_AA)
        cv2.circle(picture, c, r, (38, 36, 36), -1, cv2.LINE_AA)
        a = math.radians(panel.knob.places[state.get('knob', 'remote')])
        tip = (int(c[0] + 0.86 * r * math.sin(a)), int(c[1] - 0.86 * r * math.cos(a)))
        cv2.line(picture, c, tip, (240, 240, 240), max(3, int(0.22 * r)), cv2.LINE_AA)
    # 下半部分的门和把手
    rectangle(-0.5 * w + 0.05, 0.12, 0.5 * w - 0.05, 1.12, edge, 2)
    rectangle(0.5 * w - 0.12, 0.55, 0.5 * w - 0.08, 0.72, (70, 70, 70))
    return picture


def make_world(site, scene_file, out, meshes, drones=(), **options):
    """生成场景，返回 (场景文件, 视角)"""
    from uav_simu.feeder_world import FeederWorld
    from uav_simu.solar_world import SolarWorld
    from uav_simu.storage_world import StorageWorld
    from uav_simu.turbine_world import TurbineWorld
    from uav_simu.yard_world import YardWorld
    with open(scene_file, encoding='utf-8') as f:
        scene = yaml.safe_load(f)
    makers = {'line': LineWorld, 'station': StationWorld, 'solar': SolarWorld, 'turbine': TurbineWorld, 'feeder': FeederWorld, 'yard': YardWorld, 'storage': StorageWorld}
    maker = makers[site.kind](site, scene, out, meshes, **options)
    return maker.save(drones), maker.camera_pose
