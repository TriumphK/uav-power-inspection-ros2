# gimlog.py 架数：云台对着的角度和要求的差多少（算上机身的俯仰），每架一行，退出时打印
import math, os, signal, sys, threading, time
import numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32
rclpy.init(); n = Node('gimlog'); N = int(sys.argv[1]); P = {}; W = {}; E = {u: [] for u in range(1, N + 1)}; C = {u: 0 for u in range(1, N + 1)}; B = {u: [] for u in range(1, N + 1)}
sec = lambda s: s.sec + s.nanosec * 1e-9
def odom(m, u): q = m.pose.pose.orientation; P[u] = (sec(m.header.stamp), math.asin(max(-1, min(1, 2 * (q.w * q.y - q.x * q.z)))))
def want(m, u):
    if u not in W or abs(W[u][0] - m.data) > 1e-4: W[u] = (m.data, P[u][0] if u in P else 0.0)
def state(m, u):
    C[u] += 1
    if u in P and u in W and abs(sec(m.header.stamp) - P[u][0]) < .03 and P[u][0] - W[u][1] > 2.5: E[u].append(m.position[0] + P[u][1] - W[u][0]); B[u].append(P[u][1])
for u in E:
    n.create_subscription(Odometry, f'/uav{u}/gz/odom', lambda m, u=u: odom(m, u), qos_profile_sensor_data); n.create_subscription(Float32, f'/uav{u}/gimbal/command', lambda m, u=u: want(m, u), 5); n.create_subscription(JointState, f'/uav{u}/gimbal/state', lambda m, u=u: state(m, u), qos_profile_sensor_data)
def show(*_):
    for u in E:
        e, b = np.degrees(np.array(E[u])), np.degrees(np.array(B[u])); print(f'云台 uav{u}：{C[u]} 条状态', '没有数' if len(e) == 0 else '和要求的差 中位 %.2f 度，99%% 在 %.2f 度以内，最大 %.2f；机身俯仰 %.1f 到 %.1f 度' % (np.median(e), np.percentile(np.abs(e), 99), np.abs(e).max(), b.min(), b.max()), flush=True)
    os._exit(0)
signal.signal(signal.SIGINT, show); rclpy.spin(n)
