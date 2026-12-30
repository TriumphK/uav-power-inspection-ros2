# driftlog.py 架数：PX4 的定位和真值差多少，有变化就打印一行
import math, rclpy, sys
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as Q
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleLocalPosition, VehicleStatus
from uav_interfaces.msg import UavState
rclpy.init(); n = Node('driftlog'); N = int(sys.argv[1]); T = {}; E = {}; L = {}; A = {}; M = {}; last = {}
yaw = lambda m: (lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))(m.pose.pose.orientation)
s = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
def ver(t, name): v = getattr(t, 'MESSAGE_VERSION', 0); return name + (f'_v{v}' if v else '')
def check():
    for u in range(1, N + 1):
        if u not in T or u not in E or u not in L: continue
        p, e, l = T[u].pose.pose.position, E[u].pose.pose.position, L[u]; d = (e.x - p.x, e.y - p.y, e.z - p.z); key = (l.xy_reset_counter, l.z_reset_counter, l.heading_reset_counter, A.get(u), M.get(u)); t = s(T[u])
        raw = (l.y - p.x, l.x - p.y, -l.z - p.z)       # PX4 自己的坐标减真值，应该是常数
        turn = math.degrees(math.remainder(yaw(E[u]) - yaw(T[u]), 2 * math.pi))
        if u in last and t - last[u][0] < 10 and key == last[u][1] and math.dist(raw, last[u][2]) < .08 and math.dist(d, last[u][3]) < .08 and abs(turn - last[u][4]) < 2: continue
        last[u] = (t, key, raw, d, turn); print('%7.2f uav%d 朝向差 %5.1f 误差 %5.2f %5.2f %5.2f | PX4 减真值 %6.2f %6.2f %6.2f | 重置 xy%d z%d 航向%d | 解锁 %s 状态 %s | 真高 %.2f eph %.2f epv %.2f gps参考高 %.2f' % (t, u, turn, *d, *raw, *key, p.z, l.eph, l.epv, l.ref_alt), flush=True)
for u in range(1, N + 1):
    n.create_subscription(Odometry, f'/uav{u}/gz/odom', lambda m, u=u: T.__setitem__(u, m), Q); n.create_subscription(Odometry, f'/uav{u}/odom', lambda m, u=u: E.__setitem__(u, m), Q)
    n.create_subscription(VehicleLocalPosition, ver(VehicleLocalPosition, f'/uav{u}/fmu/out/vehicle_local_position'), lambda m, u=u: L.__setitem__(u, m), Q)
    n.create_subscription(VehicleStatus, ver(VehicleStatus, f'/uav{u}/fmu/out/vehicle_status'), lambda m, u=u: A.__setitem__(u, m.arming_state), Q)
n.create_subscription(UavState, '/fleet/states', lambda m: M.__setitem__(m.id, m.mode_name), Q)
n.create_timer(.1, check); rclpy.spin(n)
