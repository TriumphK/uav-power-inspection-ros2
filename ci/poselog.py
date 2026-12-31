# poselog.py 架数：飞着的时候定位和真值差多少（按时间插值对齐），结束时打印统计和每 10 s 一行
import math, signal, sys
from collections import deque
import numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as Q
from nav_msgs.msg import Odometry
rclpy.init(); n = Node('poselog'); N = int(sys.argv[1]); T = {u: deque(maxlen=400) for u in range(1, N + 1)}; E = {u: deque() for u in T}; R = {u: [] for u in T}
def row(m): q = m.pose.pose.orientation; p = m.pose.pose.position; return (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, p.z, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
def truth(u, m):
    T[u].append(row(m))
    while E[u] and E[u][0][0] <= T[u][-1][0]:
        e = E[u].popleft(); a = next((k for k in range(len(T[u]) - 1) if T[u][k][0] <= e[0] <= T[u][k + 1][0]), None)
        if a is None: continue
        p, q = T[u][a], T[u][a + 1]; k = (e[0] - p[0]) / max(1e-9, q[0] - p[0]); t = [p[i] + k * (q[i] - p[i]) for i in range(5)]
        if t[3] > 2.0: R[u].append((e[0], e[1] - t[1], e[2] - t[2], e[3] - t[3], math.degrees(math.remainder(e[4] - t[4], 2 * math.pi))))
c = {u: 0 for u in T}
def est(u, m):
    c[u] += 1
    if c[u] % 3 == 0: E[u].append(row(m))
for u in T:
    n.create_subscription(Odometry, f'/uav{u}/gz/odom', lambda m, u=u: truth(u, m), Q); n.create_subscription(Odometry, f'/uav{u}/odom', lambda m, u=u: est(u, m), Q)
def show(*_):
    for u, r in R.items():
        if not r: print('定位', u, '没有数据'); continue
        r = np.array(r); h = np.hypot(r[:, 1], r[:, 2]); f = lambda v: '50%% %.2f 90%% %.2f 99%% %.2f 最大 %.2f' % (*np.percentile(np.abs(v), (50, 90, 99)), np.abs(v).max())
        print(f'定位 uav{u}：水平差 {f(h)} m；高度差 {f(r[:, 3])} m；朝向差 {f(r[:, 4])} 度')
        for t in np.arange(r[0, 0], r[-1, 0], 10.0):
            k = r[(r[:, 0] >= t) & (r[:, 0] < t + 10)]
            if len(k): print('   uav%d %6.0f s  东 %5.2f 北 %5.2f 高 %5.2f 朝向 %5.1f（%.1f 到 %.1f）' % (u, t, *np.median(k[:, 1:], 0), k[:, 4].min(), k[:, 4].max()))
    sys.stdout.flush(); import os; os._exit(0)
signal.signal(signal.SIGINT, show); rclpy.spin(n)
