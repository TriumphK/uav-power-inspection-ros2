# 不开 Gazebo：用 rast 代替相机，给 fast_sim 的无人机拍照。virtual_cam.py 场景.bin 机型 架数 [前视视角] [云台 0/1]
# VC_BIAS=位置m,朝向度,姿态度 是相机位姿的误差，VC_SEED 是它的随机种子；VC_DEAD=几号机:怎么坏的@第几秒，例如 2:black@60,3:cold：
#   black 全黑，blue 蓝屏，stuck 图卡住不动（这三种热像仪也没有数据），cold 只有热像仪没有数据，fog 大雾、镜头很脏（热像仪也看不清）
import math, subprocess, sys, threading, time
import numpy as np, cv2, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, CameraInfo, JointState
from std_msgs.msg import Float32
scene, model, n = sys.argv[1], sys.argv[2], int(sys.argv[3]); fov = {'x500': .873, 'fast250': 1.222}[model]
M = {'x500': {'front': (.17, .02, -.035), 'thermal': (.17, -.02, -.035)}, 'fast250': {'front': (.158, .02, .0), 'thermal': (.158, -.02, .0)}}[model]
FV = {'front': float(sys.argv[4]) if len(sys.argv) > 4 else fov, 'thermal': fov}; GIM = len(sys.argv) > 5 and sys.argv[5] == '1'
if GIM: M = {'front': (.22, .02, -.06), 'thermal': (.22, -.02, -.06), 'zoom': (.22, 0., -.06)}
ZF = float(sys.argv[6]) if len(sys.argv) > 6 else 0.; FV['zoom'] = ZF
S = {'front': (480, 360), 'thermal': (320, 240)}
if ZF: S['zoom'] = (480, 360)
import os; P = subprocess.Popen([os.path.join(os.path.dirname(os.path.abspath(__file__)), 'rast'), scene, '/dev/stdin'], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
import os; BI=[float(v) for v in os.environ.get('VC_BIAS','0,0,0').split(',')]; br=np.random.default_rng(int(os.environ.get('VC_SEED','1'))); BP={i: br.normal(0,BI[0],3) for i in range(1,n+1)}; BR={}
for i in range(1,n+1):
    y,p_,r_=np.radians([br.normal(0,BI[1]),br.normal(0,BI[2]),br.normal(0,BI[2])]); cy,sy,cp,sp,cr,sr=math.cos(y),math.sin(y),math.cos(p_),math.sin(p_),math.cos(r_),math.sin(r_); BR[i]=(np.array([[cy,-sy,0],[sy,cy,0],[0,0,1]]),np.array([[cp,0,sp],[0,1,0],[-sp,0,cp]])@np.array([[1,0,0],[0,cr,-sr],[0,sr,cr]]))
DEAD = {int(k.split(':')[0]): (k.split(':')[1].split('@')[0], float((k.split('@') + ['0'])[1])) for k in os.environ.get('VC_DEAD', '').split(',') if k}; begun = [None]; stuck = {}; flat = {}
def broken(i, c, stamp, im):
    t = stamp.sec + stamp.nanosec * 1e-9; begun[0] = t if begun[0] is None else begun[0]
    if i not in DEAD or t - begun[0] < DEAD[i][1]: return im
    how = DEAD[i][0]
    if how == 'fog': return np.median(im) + .1 * (im - np.median(im)) if c == 'thermal' else np.clip(.1 * im + 180. + rng.normal(0, 2, im.shape), 0, 255).astype(np.uint8)
    if c == 'thermal': return im * 0
    if how == 'black': return np.clip(im * 0. + rng.normal(0, 2, im.shape), 0, 255).astype(np.uint8)
    if how == 'blue': return np.zeros_like(im) + np.array([0, 0, 255], np.uint8)
    return stuck.setdefault((i, c), im) if how == 'stuck' else im
rclpy.init(); node = Node('virtual_cam'); truth = {}; pubs = {}
def rot(q):
    w, x, y, z = q.w, q.x, q.y, q.z
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
want, ang, tm = {i: 0. for i in range(1, n + 1)}, {i: 0. for i in range(1, n + 1)}, {}; hist = {i: [] for i in range(1, n + 1)}
gp = {i: node.create_publisher(JointState, f'/uav{i}/gimbal/state', 5) for i in range(1, n + 1)} if GIM else {}
def on_truth(m, i):
    if GIM:
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9; dt = min(.1, max(0., t - tm.get(i, t))); tm[i] = t; q = m.pose.pose.orientation
        body = math.asin(max(-1., min(1., 2 * (q.w * q.y - q.x * q.z)))); e = max(-.9, min(1.65, want[i] - body)) - ang[i]; ang[i] += max(-1.5 * dt, min(1.5 * dt, e))
        j = JointState(name=['gimbal_joint'], position=[ang[i]]); j.header.stamp = m.header.stamp; gp[i].publish(j)
    truth[i] = (m, ang[i])
for i in range(1, n + 1):
    node.create_subscription(Odometry, f'/uav{i}/truth', lambda m, i=i: on_truth(m, i), qos_profile_sensor_data)
    if GIM: node.create_subscription(Float32, f'/uav{i}/gimbal/command', lambda m, i=i: want.__setitem__(i, m.data), 5)
    for c in S: pubs[i, c] = (node.create_publisher(Image, f'/uav{i}/{c}/image', 2), node.create_publisher(CameraInfo, f'/uav{i}/{c}/camera_info', 2))
threading.Thread(target=lambda: rclpy.spin(node), daemon=True).start(); O = np.array([[0, 0, 1.], [-1, 0, 0], [0, -1, 0]]); rng = np.random.default_rng(0); last = {}; count = 0
while rclpy.ok():
    todo = []
    for (i, c), (p, q) in pubs.items():
        if i in truth and p.get_subscription_count() > 0:
            m, a = truth[i]; t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if t - last.get((i, c), -9) < .22: continue
            last[i, c] = t; R = BR[i][0] @ rot(m.pose.pose.orientation) @ BR[i][1]; o = m.pose.pose.position; w, h = S[c]; f = w / 2 / math.tan(FV[c] / 2); T = np.array([o.x, o.y, o.z]) + BP[i] + R @ np.array(M[c]); A = R @ np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]]) @ O; out = f'/dev/shm/vc{os.getpid()}_{i}_{c}.pnm'
            P.stdin.write(' '.join(['thermal' if c == 'thermal' else 'rgb', str(w), str(h)] + ['%.7g' % v for v in [f, f, w / 2, h / 2, *A.flatten(), *T]] + [out]) + '\n'); todo.append((i, c, m.header.stamp, f, out))
    if not todo: time.sleep(.01); continue
    P.stdin.write('GO\n'); P.stdin.flush(); count += len(todo)
    if not P.stdout.readline(): sys.exit('rast 停了')
    for i, c, stamp, f, out in todo:
        w, h = S[c]; im = cv2.imread(out, -1); m = Image(width=w, height=h); m.header.stamp = stamp
        if c != 'thermal': im = broken(i, c, stamp, np.clip(im[:, :, ::-1].astype(np.float32) + rng.normal(0, 2, im.shape), 0, 255).astype(np.uint8)); m.encoding = 'rgb8'; m.step = 3 * w; lo, hi = np.percentile(im[::6, ::6].mean(2), (1, 99)); flat[c] = min(flat.get(c, (999., 999.)), (hi - lo, hi))
        else: m.encoding = 'mono16'; m.step = 2 * w; im = broken(i, c, stamp, im).astype('<u2'); mid = np.median(im) * .01 - 273.15; flat[c] = (min(flat.get(c, (999., -999.))[0], mid), max(flat.get(c, (999., -999.))[1], mid))
        m.data = im.tobytes(); k = CameraInfo(width=w, height=h); k.header.stamp = stamp; k.k = [f, 0., w / 2, 0., f, h / 2, 0., 0., 1.]; pubs[i, c][1].publish(k); pubs[i, c][0].publish(m)
    if count % 50 < len(todo): open('/tmp/vc_flat_' + os.environ.get('ROS_DOMAIN_ID', '0') + '.txt', 'w').write(' '.join(f'{k} {a:.1f} {b:.1f}' for k, (a, b) in flat.items()) + '\n')     # 可见光：最小的反差和它有多亮；热像仪：中间值最低、最高
