# landlog.py：降落时把真值、估计、目标都记下来，落地以后打印最后几秒
import math, rclpy, sys
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as Q
from nav_msgs.msg import Odometry
from uav_interfaces.msg import PadDetection, Setpoint, UavState
rclpy.init(); n = Node('landlog'); X = {}; rows = []; ALL = len(sys.argv) > 1; LEG = .24; DECK = .45; busy = [False]; k = [0]
def yaw(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
def tilt(q): return math.degrees(math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x))))), math.degrees(math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x ** 2 + q.y ** 2)))
def world(m):
    v, y = m.twist.twist.linear, yaw(m.pose.pose.orientation); return v.x * math.cos(y) - v.y * math.sin(y), v.x * math.sin(y) + v.y * math.cos(y), v.z
def on_truth(m):
    X['t'] = m; k[0] += 1
    if not busy[0] or not all(a in X for a in ('r', 'o', 's')): return
    if k[0] % 2: return
    t, r, o, s = m, X['r'], X['o'], X['s']; p, q, e = t.pose.pose.position, r.pose.pose.position, o.pose.pose.position; vt, vr = world(t), world(r); h = p.z - LEG - DECK - q.z; d = X.get('d'); T = lambda a: a.header.stamp.sec + a.header.stamp.nanosec * 1e-9
    det = (d.position.x - q.x - (e.x - p.x), d.position.y - q.y - (e.y - p.y), T(t) - T(d)) if d else (0, 0, 9)
    rows.append((T(t), h, p.x - q.x, p.y - q.y, vt[0] - vr[0], vt[1] - vr[1], s.velocity.x - vr[0], s.velocity.y - vr[1], s.velocity.z, e.x - p.x, e.y - p.y, *det, *tilt(t.pose.pose.orientation), X['m'].landing_phase, int(s.arm), T(t) - T(o), world(o)[0] - vt[0], world(o)[1] - vt[1], math.degrees(math.remainder(yaw(o.pose.pose.orientation) - yaw(t.pose.pose.orientation), 2 * math.pi)), math.degrees(yaw(r.pose.pose.orientation)), math.hypot(*vr[:2])))
def on_state(m):
    X['m'] = m; was = busy[0]; busy[0] = m.mode == UavState.LANDING
    if was and not busy[0] and rows:
        end = rows[-1][0]; print('=== 落地，最后 5 s： 时间 高 | 偏x 偏y | 相对速度 | 目标相对速度 目标下降 | 定位误差 | 标识误差 多久以前 | 俯仰 横滚 | 阶段 解锁 定位延迟 | 速度误差 朝向差 | 平台朝向 速度')
        for i, r in enumerate(rows):
            if r[0] > end - 5 or (ALL and i % 5 == 0): print('%7.2f %5.2f | %5.2f %5.2f | %5.2f %5.2f | %5.2f %5.2f %5.2f | %5.2f %5.2f | %5.2f %5.2f %4.2f | %5.1f %5.1f | %d %d %.3f | %5.2f %5.2f %5.1f | %6.1f %4.2f' % r)
        sys.stdout.flush(); rows.clear()
n.create_subscription(Odometry, '/uav1/gz/odom', on_truth, Q); n.create_subscription(Odometry, '/R1/odom', lambda m: X.__setitem__('r', m), Q); n.create_subscription(Odometry, '/uav1/odom', lambda m: X.__setitem__('o', m), Q)
n.create_subscription(Setpoint, '/uav1/autopilot/setpoint', lambda m: X.__setitem__('s', m), Q); n.create_subscription(PadDetection, '/uav1/pad_detection', lambda m: X.__setitem__('d', m), Q); n.create_subscription(UavState, '/fleet/states', on_state, Q)
rclpy.spin(n)
