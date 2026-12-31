# shots.py line|room|land|rviz：一边巡检一边在界面里换视角截图，图用 base64 打在日志里
import base64, math, os, subprocess, sys, threading, time
import cv2, numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from uav_interfaces.msg import FormationReference, UavState
from nav_msgs.msg import Odometry
rclpy.init(); n = Node('shots'); S = {}; F = [None]; R = [None]; G = {}; V = [None]
n.create_subscription(UavState, '/fleet/states', lambda m: S.__setitem__(m.id, m), qos_profile_sensor_data)
n.create_subscription(FormationReference, '/fleet/reference', lambda m: F.__setitem__(0, m), qos_profile_sensor_data)
n.create_subscription(Odometry, '/R1/odom', lambda m: R.__setitem__(0, m.pose.pose.position), qos_profile_sensor_data)
for u in range(1, 6): n.create_subscription(Odometry, f'/uav{u}/gz/odom', lambda m, u=u: G.__setitem__(u, m.pose.pose.position), qos_profile_sensor_data)
threading.Thread(target=lambda: rclpy.spin(n), daemon=True).start()
at = lambda u: (S[u].position.x, S[u].position.y, S[u].position.z)
def gz(service, kind, req):
    r = subprocess.run(['gz', 'service', '-s', service, '--reqtype', kind, '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', req], capture_output=True, text=True)
    if 'true' not in r.stdout: print(service, '没有成功', r.stdout, r.stderr)
def look(eye, target):
    d = [b - a for a, b in zip(eye, target)]; yaw = math.atan2(d[1], d[0]); pitch = -math.atan2(d[2], math.hypot(d[0], d[1])); V[0] = (eye, yaw, pitch)
    cy, sy, cp, sp = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    gz('/gui/move_to/pose', 'gz.msgs.GUICamera', 'pose: {position: {x: %.3f, y: %.3f, z: %.3f}, orientation: {x: %.5f, y: %.5f, z: %.5f, w: %.5f}}' % (*eye, -sy * sp, cy * sp, sy * cp, cy * cp))
def follow(name, x, y, z): gz('/gui/follow', 'gz.msgs.StringMsg', f'data: "{name}"'); gz('/gui/follow/offset', 'gz.msgs.Vector3d', f'x: {x}, y: {y}, z: {z}'); V[0] = None
def pixel(p):
    eye, yaw, pitch = V[0]; cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
    b = (np.array(p) - eye) @ np.array([[cy * cp, -sy, cy * sp], [sy * cp, cy, sy * sp], [-sp, 0, cp]]); return 700 - 700 * b[1] / b[0], 474 - 700 * b[2] / b[0]
def grab(name, wait=4.0, crop=True):
    time.sleep(wait); g = {u: (p.x, p.y, p.z) for u, p in G.items()}; f = f'/tmp/{name}.png'; subprocess.run(['import', '-window', 'root', f]); a = cv2.imread(f); a = a[48:900, :1400] if crop else a
    print('IMG', name + '.jpg'); print(base64.b64encode(cv2.imencode('.jpg', a, [1, 88])[1].tobytes()).decode()); print('在图上', name, {u: [round(k) - (48 if i else 0) for i, k in enumerate(pixel(p))] for u, p in g.items()} if V[0] else '', flush=True)
def until(what, limit=900):
    w = time.time()
    while time.time() - w < limit:
        try:
            if what(): return True
        except (KeyError, AttributeError, TypeError, IndexError, StopIteration): pass
        time.sleep(.05)
    print('没有等到'); return False
near = lambda p, q, r: math.dist(p, q) < r
still = lambda u: math.hypot(S[u].velocity.x, S[u].velocity.y) < .2
def behind(u, side=1):
    p, y = G[u], S[u].yaw; look((p.x - 1.7 * math.cos(y - side * .5), p.y - 1.7 * math.sin(y - side * .5), p.z + .5), (p.x + 5 * math.cos(y), p.y + 5 * math.sin(y), p.z + .1))
what = sys.argv[1]
if what == 'line':
    look((-17, -22, 10), (40, 2, 13)); grab('line_world', 8)
    look((2, -6, 33), (30, 1, 26)); until(lambda: F[0].pattern == 'bracket' and abs(at(1)[0] - 26) < 1.0 and F[0].phase == 3); grab('line_mission_a', .3)
    right = next(u for u in S if at(u)[1] < -10); left = next(u for u in S if at(u)[1] > 10); top = next(u for u in S if u not in (left, right))
    until(lambda: at(right)[0] > 80 and F[0].phase == 3 and still(right)); behind(right); grab('line_right_a', 1.0)
    until(lambda: not still(right)); until(lambda: at(right)[0] > 80 and F[0].phase == 3 and still(right)); behind(right, -1); grab('line_right_b', 1.0)
    until(lambda: S[top].mode == UavState.TASK and still(top) and near(at(top), (90, 0, 24), 16)); time.sleep(1); behind(top); grab('line_scout_a', 1.2); behind(top, -1); grab('line_scout_b', 1.2)
    until(lambda: S[top].mode == UavState.TASK and still(top) and near(at(top), (150, 0, 24), 16)); time.sleep(1); behind(top); grab('line_scout_c', 1.2); behind(top, -1); grab('line_scout_d', 1.2)
if what == 'room':
    look((9, -14, 17), (9, -.3, 0)); grab('station_world', 8)
    until(lambda: any(1 < at(u)[0] < 10 and at(u)[1] > 2.2 for u in S)); u = next(u for u in S if 1 < at(u)[0] < 10 and at(u)[1] > 2.2)
    look((1.0, 2.0, 3.0), (5.5, 5.6, 1.2)); grab('room_hv_a', 2); grab('room_hv_b', 4); follow(f'uav{u}', -1.3, .55, .55); grab('room_close_a', 2); grab('room_close_b', 4); grab('room_close_c', 6)
if what == 'land':
    until(lambda: S[1].mode == UavState.LANDING and near(at(1)[:2], (R[0].x, R[0].y), 3.0))
    for k in range(int(sys.argv[2]) if len(sys.argv) > 2 else 6): r = R[0]; look((r.x - 2.2, r.y - 2.4, 1.7), (r.x, r.y, 1.1)); grab(f'platform_{k}', .5)
if what == 'solar':
    look((0, -58, 26), (46, -6, 0)); grab('solar_world', 8)
    look((34, -46.5, 14.5), (47, -20, 4)); until(lambda: F[0].pattern == 'column' and F[0].phase == 4 and 41 < G[1].x < 46 and G[1].y < 0); grab('solar_mission_a', 0)
    look((58, -46.5, 14.5), (71, -20, 4)); until(lambda: 65 < G[1].x < 70 and G[1].y < 0); grab('solar_mission_b', 0)
    for k in 'ab':
        until(lambda: any(S[u].mode == UavState.TASK and still(u) and S[u].position.z < 7 for u in S)); u = next(u for u in S if S[u].mode == UavState.TASK and still(u) and S[u].position.z < 7); p = G[u]; look((p.x - 3.4, p.y - 2.2, p.z + 1.3), (p.x + 1.2, p.y + 2.6, p.z - 1.7)); grab('solar_close_' + k, 3.5); time.sleep(8)
if what == 'turbine':
    from uav_sites import load_site; from ament_index_python.packages import get_package_share_directory
    site = load_site(get_package_share_directory('uav_sites') + '/config/wind_turbine.yaml'); rot = site.rotor(math.radians(185), math.radians(64)); hub = rot.hub
    p3 = lambda u: np.array([G[u].x, G[u].y, G[u].z]); v3 = lambda u: math.sqrt(S[u].velocity.x ** 2 + S[u].velocity.y ** 2 + S[u].velocity.z ** 2)
    skin = lambda p: min((rot.at(b, r) for b in site.blades for r in np.linspace(2, 38.5, 74)), key=lambda q: math.dist(p, q))
    look((-12, -62, 24), (72, 0, 58)); grab('turbine_world', 8)
    look((48, -3, 70), (71, 0, 65))
    for k in range(6): until(lambda: len(S) >= 3 and all(S[u].mode == UavState.TASK and v3(u) > .8 and G[u].x < 70 and math.dist(p3(u), hub) < 13.5 for u in S), 300); grab(f'turbine_mission_{k}', 0); time.sleep(.4)
    for k in range(6):
        near_ = lambda u: S[u].mode == UavState.TASK and v3(u) < .2 and math.dist(p3(u), skin(p3(u))) < 7.4
        if not until(lambda: any(near_(u) for u in S), 300): break
        u = next(u for u in S if near_(u)); p = p3(u); q = skin(p); d = (q - p) / math.dist(p, q); s = np.cross(d, (0, 0, 1)); s /= np.linalg.norm(s); eye = p - 2.3 * d + 1.0 * s * (1 if k % 2 else -1) + np.array([0, 0, .7]); look(tuple(eye), tuple(q)); grab(f'turbine_close_{k}', 1.5); time.sleep(4)
def over(u, back, side, up, ahead, down):
    p, y = G[u], S[u].yaw; f, l = (math.cos(y), math.sin(y)), (-math.sin(y), math.cos(y))
    look((p.x - back * f[0] + side * l[0], p.y - back * f[1] + side * l[1], p.z + up), (p.x + ahead * f[0], p.y + ahead * f[1], p.z - down))
speed = lambda u: math.sqrt(S[u].velocity.x ** 2 + S[u].velocity.y ** 2 + S[u].velocity.z ** 2)
if what == 'feeder':
    look((-30, -62, 48), (170, 40, 0)); grab('feeder_world_a', 8); look((60, -40, 26), (120, 6, 4)); grab('feeder_world_b', 3)
    for k, (x0, x1) in enumerate(((66, 80), (180, 196), (292, 304), (425, 440))):
        near_ = lambda u: S[u].mode == UavState.TASK and speed(u) > 3.5 and x0 < G[u].x < x1 and G[u].z > 18.5 and -8 < G[u].y < 75
        if until(lambda: any(near_(u) for u in S), 240): u = next(u for u in S if near_(u)); over(u, 4.5, 1.5, 2.4, 16, 9); grab(f'feeder_mission_{k}', 0)
    for k in range(6):
        near_ = lambda u: S[u].mode == UavState.TASK and speed(u) < .15 and G[u].z < 19.5 and G[u].x > 30
        if not until(lambda: any(near_(u) for u in S), 200): break
        u = next(u for u in S if near_(u)); over(u, 3.2, 1.2, 1.6, 11, 9); grab(f'feeder_close_{k}', 1.0); time.sleep(6)
if what == 'yard':
    look((-20, -22, 27), (19, 32, 1)); grab('yard_world_a', 8); look((52, -14, 24), (18, 32, 1)); grab('yard_world_b', 3)
    until(lambda: len(S) >= 3 and all(S[u].mode == UavState.TASK for u in S) and all(G[u].x > 0 for u in S)); time.sleep(12); look((-6, 34, 17), (18, 38, 6)); grab('yard_mission_a', 1); look((18, 8, 17), (18, 40, 6)); grab('yard_mission_b', 1)
    for k in range(6):
        near_ = lambda u: S[u].mode == UavState.TASK and speed(u) < .15 and G[u].x > 0
        if not until(lambda: any(near_(u) for u in S), 200): break
        u = [u for u in S if near_(u)][k % max(1, len([u for u in S if near_(u)]))]; over(u, 3.0, 1.4 * (1 if k % 2 else -1), 1.5, 6, 6); grab(f'yard_close_{k}', 1.0); time.sleep(5)
if what == 'storage':
    look((-20, -16, 25), (38, 24, 0)); grab('storage_world_a', 8); look((84, -14, 22), (30, 24, 0)); grab('storage_world_b', 3)
    B = (56.0, 32.0); far = lambda u: 26.5 < math.dist((G[u].x, G[u].y), B) < 29.5 and speed(u) < .15 and G[u].z > 10
    def back(u, away, side, up):
        p = G[u]; d = math.dist((p.x, p.y), B); a, b = (B[0] - p.x) / d, (B[1] - p.y) / d; look((p.x - away * a - side * b, p.y - away * b + side * a, p.z + up), (p.x + 10 * a, p.y + 10 * b, p.z - 2.3))
    until(lambda: any(far(u) for u in G)); u = next((u for u in G if far(u)), 1); back(u, 2.0, .8, .5); grab('storage_find_a', .5); back(u, 2.4, -1.0, .7); grab('storage_find_b', .5)
    time.sleep(8); until(lambda: far(u)); back(u, 2.0, .8, .5); grab('storage_watch_0', 1.0); back(u, 2.6, -1.1, .7); grab('storage_watch_1', 1.0)
    until(lambda: speed(u) > .5, 60); until(lambda: far(u), 60); back(u, 2.0, .8, .5); grab('storage_watch_2', 1.0); back(u, 2.6, -1.1, .7); grab('storage_watch_3', 1.0)
    look((26, 62, 30), (44, 26, 2)); grab('storage_mission_a', 1.5); look((6, 6, 26), (44, 28, 2)); grab('storage_mission_b', 6)
if what == 'rviz': time.sleep(25); grab('rviz_vee', 0, False); subprocess.run(['ros2', 'run', 'uav_fleet', 'uavctl.py', 'pattern', 'cross']); time.sleep(12); grab('rviz_cross', 0, False)
os._exit(0)
