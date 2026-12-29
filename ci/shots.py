# shots.py line|room|land：一边巡检一边在 Gazebo 的界面里换视角截图，图用 base64 打在日志里
import base64, math, os, subprocess, sys, threading, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from uav_interfaces.msg import FormationReference, UavState
from nav_msgs.msg import Odometry
rclpy.init(); n = Node('shots'); S = {}; F = [None]; R = [None]
n.create_subscription(UavState, '/fleet/states', lambda m: S.__setitem__(m.id, m), qos_profile_sensor_data)
n.create_subscription(FormationReference, '/fleet/reference', lambda m: F.__setitem__(0, m), qos_profile_sensor_data)
n.create_subscription(Odometry, '/R1/odom', lambda m: R.__setitem__(0, m.pose.pose.position), qos_profile_sensor_data)
threading.Thread(target=lambda: rclpy.spin(n), daemon=True).start()
at = lambda u: (S[u].position.x, S[u].position.y, S[u].position.z)
def look(eye, target):
    d = [b - a for a, b in zip(eye, target)]; yaw = math.atan2(d[1], d[0]); pitch = -math.atan2(d[2], math.hypot(d[0], d[1]))
    cy, sy, cp, sp = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    req = 'pose: {position: {x: %.3f, y: %.3f, z: %.3f}, orientation: {x: %.5f, y: %.5f, z: %.5f, w: %.5f}}' % (*eye, -sy * sp, cy * sp, sy * cp, cy * cp)
    r = subprocess.run(['gz', 'service', '-s', '/gui/move_to/pose', '--reqtype', 'gz.msgs.GUICamera', '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', req], capture_output=True, text=True)
    if 'true' not in r.stdout: print('视角没有换成', r.stdout, r.stderr)
def grab(name, wait=4.0):
    time.sleep(wait); f = f'/tmp/{name}.jpg'; subprocess.run(['import', '-window', 'root', '-quality', '85', f]); print('IMG', name + '.jpg'); print(base64.b64encode(open(f, 'rb').read()).decode(), flush=True)
def until(what, limit=900):
    w = time.time()
    while time.time() - w < limit:
        try:
            if what(): return True
        except (KeyError, AttributeError, TypeError): pass
        time.sleep(.2)
    print('没有等到'); return False
near = lambda p, q, r: math.dist(p, q) < r
what = sys.argv[1]
if what == 'line':
    look((-17, -22, 10), (40, 2, 13)); grab('line_world', 8)
    until(lambda: F[0].pattern == 'bracket' and abs(at(1)[0] - 26) < 1.5); right = next(u for u in S if at(u)[1] < -10); left = next(u for u in S if at(u)[1] > 10)
    look((-6, -34, 33), (30, -1, 26)); grab('line_mission_a', 5)
    p = at(right); look((p[0] - 1.6, p[1] - 2.6, p[2] + .9), (30, -5, p[2] + .3)); grab('line_right', 4)
    until(lambda: any(S[u].mode == UavState.TASK for u in S)); u = next(u for u in S if S[u].mode == UavState.TASK); until(lambda: near(at(u), (30, 0, 22), 14) and math.hypot(S[u].velocity.x, S[u].velocity.y) < .3 if hasattr(S[u], 'velocity') else True, 60)
    p = at(u); y = S[u].yaw; look((p[0] - 2.4 * math.cos(y - .5), p[1] - 2.4 * math.sin(y - .5), p[2] + .8), (p[0] + 6 * math.cos(y), p[1] + 6 * math.sin(y), p[2])); grab('line_scout', 3)
    until(lambda: at(left)[0] > 80 and at(left)[0] < 90); look((62, -30, 36), (92, 0, 25)); grab('line_mission_b', 5); look((58, -9, 41), (92, 1, 25)); grab('line_mission_c', 5)
if what == 'room':
    look((9, -17, 19), (9, -.6, 0)); grab('station_world', 8)
    until(lambda: any(1 < at(u)[0] < 10 and at(u)[1] > 2.2 for u in S)); u = next(u for u in S if 1 < at(u)[0] < 10 and at(u)[1] > 2.2)
    look((9.6, 2.2, 3.4), (3.2, 5.6, 1.2)); grab('room_hv_a', 2); look((1.0, 2.0, 3.2), (5.5, 5.8, 1.3)); grab('room_hv_b', 2)
    look((9, -17, 19), (9, -.6, 0)); grab('room_mission', 3); grab('room_mission_b', 6)
    for k in range(3): p = at(u); y = S[u].yaw; look((p[0] - 1.1 * math.cos(y - .6), p[1] - 1.1 * math.sin(y - .6), p[2] + .55), (p[0] + 1.6 * math.cos(y), p[1] + 1.6 * math.sin(y), p[2] - .25)); grab(f'room_close_{k}', 1.5)
if what == 'land':
    until(lambda: S[1].mode == UavState.LANDING)
    for k in range(int(sys.argv[2]) if len(sys.argv) > 2 else 6):
        r = R[0]; look((r.x - 3.2, r.y - 3.2, 2.2), (r.x, r.y, .9)); grab(f'platform_{k}', .8)
os._exit(0)
