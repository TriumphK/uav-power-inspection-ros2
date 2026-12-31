#!/usr/bin/env python3
import math
import os
import threading
import time
import traceback
from collections import deque

import numpy as np
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.event_handler import SubscriptionEventCallbacks
from rclpy.exceptions import InvalidHandle
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Float32

from uav_interfaces.msg import InspectionResult
from uav_interfaces.srv import Inspect, Scan
from uav_perception.camera import Camera, pitch_rotation, rotation
from uav_perception.check import Checker
from uav_perception.inspector import Frame, Inspector, thumbnail
from uav_perception.thermal import NORMAL, to_celsius
from uav_sites import load_site

"""
    机载识别节点，每架一个
    ---inspect：等飞机停稳，拍几张，当场算完，答复结果
    ---scan：一边飞一边看，来一张算一张，不用停；叫停的时候答复这一路看到了什么
    ---装了云台时，先把云台转到请求里写的角度，转到了才拍；照片是哪个角度拍的，按云台自己报的算
    ---看表用长焦，别的用广角，看热不热再加上热像仪；用哪个才订阅哪个
    ---图是黑的、灰蒙蒙的、一直不变，热像仪的数低得不可能：当成没有拍到，不拿去看，不然会把坏的也说成正常
    ---没有请求时什么都不订阅，几乎不占机载电脑，Gazebo 也不渲染相机
    ---时间都用图像、定位自己带的，不订阅 /clock（仿真里它每秒 250 次，Python 光收它就要占半个核）
    ---有问题的裁一张图留在机载电脑的 folder 里；答复里只有结果，再附一张更小的图
"""


THERMAL = ('temperature', 'person', 'module')       # 要红外图的检查项目
ZOOM = ('meter', 'lamp')                            # 用长焦看的检查项目
QUIET = SubscriptionEventCallbacks(use_default_callbacks=False)     # 相机随时开关：带着默认的事件回调，退订时 rclpy 正好在等它就会抛异常


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class Job(threading.Thread):
    """一趟边飞边看"""

    def __init__(self, node, request):
        super().__init__(daemon=True)
        self.node, self.key = node, node.key_of(request)
        self.thermal, self.pitch = request.task in THERMAL, request.pitch
        self.scan = node.inspector.start_scan(request.task, list(request.items), list(request.state))
        self.stop = threading.Event()
        self.images = self.raw = 0
        self.spent = 0.0
        self.fault = ''                 # 有不能用的图，为什么
        self.error = ''
        self.last = node.newest()       # 只看开始以后拍的
        self.started = time.monotonic()

    def run(self):
        try:
            while not self.stop.is_set() and rclpy.ok():
                pair = self.node.next_pair(self.last, self.thermal, self.pitch)
                if pair is None:
                    time.sleep(0.01)
                    continue
                self.last, frame, raw, fault = pair
                if frame is None:
                    self.fault = fault or self.fault
                    continue
                start = time.perf_counter()
                self.scan.add(frame)
                self.spent += time.perf_counter() - start
                self.images += 2 if self.thermal else 1
                self.raw += raw
        except Exception as e:
            self.error = f'边飞边看出错：{e!r}'
            self.node.get_logger().error(traceback.format_exc())


class InspectorNode(Node):
    def __init__(self):
        super().__init__('inspector_node')
        self.id = self.declare_parameter('id', 1).value
        site_file = self.declare_parameter('site_file', '').value
        self.mounts = {'front': self.declare_parameter('front', [0.17, 0.02, -0.035]).value,
                       'thermal': self.declare_parameter('thermal', [0.17, -0.02, -0.035]).value,
                       'zoom': self.declare_parameter('zoom', [0.17, 0.0, -0.035]).value}
        self.gimbal = self.declare_parameter('gimbal', False).value         # 前面的相机装在会俯仰的云台上
        self.shots = self.declare_parameter('shots', 2).value               # 每次看几张
        self.steady_speed = self.declare_parameter('steady_speed', 0.35).value   # 慢于多少 m/s 才拍
        self.idle_time = self.declare_parameter('idle_time', 5.0).value     # 多久没有请求就关相机 s，真的时间
        self.scan_limit = self.declare_parameter('scan_limit', 1800.0).value     # 边飞边看最多多久没有人叫停 s，真的时间
        self.save_normal = self.declare_parameter('save_normal', False).value    # 正常的也留图
        folder = self.declare_parameter('folder', '').value or os.path.expanduser('~/uav_inspection')
        ambient = self.declare_parameter('ambient', float('nan')).value     # 环境温度，不知道就从图里估
        self.folder = os.path.join(folder, f'uav{self.id}')
        self.inspector = Inspector(load_site(site_file), get_package_share_directory('uav_perception'), None if math.isnan(ambient) else ambient)

        self.checker = Checker()

        self.lock = threading.Lock()
        self.odoms = deque(maxlen=250)
        self.images = {k: deque(maxlen=6) for k in self.mounts}
        self.angles = deque(maxlen=250)     # 云台关节：(时间, 角度)
        self.infos = {}
        self.subscriptions_on = []
        self.watching = ()                  # 现在开着哪几个相机
        self.last_request = -1e9
        self.busy = False
        self.switch = threading.Lock()      # 关相机的时候正好来了请求，要等关完再开
        self.job = None                     # 正在边飞边看的
        self.answer = None                  # 上一趟边飞边看的 (请求, 答复)，答复丢了可以再要一次
        self.pointed = (None, -1e9)         # 给云台发过的角度，什么时候发的
        self.gimbal_pub = self.create_publisher(Float32, 'gimbal/command', 1) if self.gimbal else None

        self.stream = ReentrantCallbackGroup()
        one_by_one = MutuallyExclusiveCallbackGroup()
        self.create_service(Inspect, 'inspect', self.on_inspect, callback_group=one_by_one)
        self.create_service(Scan, 'scan', self.on_scan, callback_group=one_by_one)
        self.create_timer(0.5, self.on_timer, callback_group=MutuallyExclusiveCallbackGroup())
        self.get_logger().info(f'uav{self.id} inspector is ready.')

    def newest(self):
        """最近一次定位的时间，没有收到就是 None"""
        with self.lock:
            return self.odoms[-1][0] if self.odoms else None

    # ---------- 图像 ----------
    def on_odom(self, msg):
        p, q, v, w = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.linear, msg.twist.twist.angular
        with self.lock:
            self.odoms.append((seconds(msg.header.stamp), np.array([p.x, p.y, p.z]), np.array([q.w, q.x, q.y, q.z]),
                               math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z), abs(w.z)))

    def on_image(self, name, msg):
        with self.lock:
            self.images[name].append(msg)

    def on_gimbal(self, msg):
        if msg.position:
            with self.lock:
                self.angles.append((seconds(msg.header.stamp), msg.position[0]))

    def cameras(self, names):
        """只开 names 里的相机，空着就全关掉"""
        if names and set(names) <= set(self.watching):
            return
        if self.subscriptions_on:
            for s in self.subscriptions_on:
                self.destroy_subscription(s)
            self.subscriptions_on = []
            with self.lock:
                self.odoms.clear()
                self.angles.clear()
                for q in self.images.values():
                    q.clear()
        self.watching = tuple(names)
        if names:
            wanted = [(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)]
            for name in names:
                wanted += [(Image, f'{name}/image', lambda m, n=name: self.on_image(n, m), 2),
                           (CameraInfo, f'{name}/camera_info', lambda m, n=name: self.infos.__setitem__(n, m), 2)]
            if self.gimbal:
                wanted.append((JointState, 'gimbal/state', self.on_gimbal, qos_profile_sensor_data))
            self.subscriptions_on = [self.create_subscription(*k, callback_group=self.stream, event_callbacks=QUIET) for k in wanted]

    def on_timer(self):
        if self.job is not None and time.monotonic() - self.job.started > self.scan_limit:
            self.get_logger().warn('边飞边看太久没有人叫停，自己停下来')
            self.drop_job()
            self.busy = False
        with self.switch:
            if not self.busy and time.monotonic() - self.last_request > self.idle_time:
                self.cameras(())

    @staticmethod
    def between(rows, stamp):
        """时间上夹着 stamp 的前后两条，和 stamp 在中间的哪里"""
        for a, b in zip(rows, rows[1:]):
            if a[0] <= stamp <= b[0]:
                return a, b, (stamp - a[0]) / max(1e-9, b[0] - a[0])
        return None

    def pose_at(self, stamp):
        """拍照那一刻的 (位置, 姿态, 多快, 转多快, 云台角度)；定位或者云台的消息还没有来就返回 None"""
        with self.lock:
            odoms, angles = list(self.odoms), list(self.angles)
        near = self.between(odoms, stamp)
        head = self.between(angles, stamp) if self.gimbal else ((0.0, 0.0), (0.0, 0.0), 0.0)
        if near is None or head is None:
            return None
        a, b, k = near
        q = a[2] + k * ((b[2] if np.dot(a[2], b[2]) >= 0 else -b[2]) - a[2])
        angle = head[0][1] + head[2] * (head[1][1] - head[0][1])
        return a[1] + k * (b[1] - a[1]), rotation(q / np.linalg.norm(q)), max(a[3], b[3]), max(a[4], b[4]), angle

    def point(self, pitch):
        """让云台转到 pitch。消息可能丢，隔一会儿再发一次"""
        now = time.monotonic()
        if self.gimbal and (self.pointed[0] != pitch or now - self.pointed[1] > 0.5):
            self.gimbal_pub.publish(Float32(data=float(pitch)))
            self.pointed = (pitch, now)

    def aimed(self, pose, pitch):
        """拍这一张的时候云台转到了没有"""
        if not self.gimbal:
            return True
        nose = (pose[1] @ pitch_rotation(pose[4]))[2, 0]
        return abs(math.asin(max(-1.0, min(1.0, -nose))) - pitch) < 0.06

    def pairs(self, need_thermal, after, main='front'):
        """after 以后拍的，一张可见光（main 是用哪个镜头）配时间最接近的一张红外，从早到晚"""
        with self.lock:
            front, thermal = list(self.images[main]), list(self.images['thermal'])
        if main not in self.infos or (need_thermal and 'thermal' not in self.infos):
            return []
        out = []
        for f in front:
            stamp = seconds(f.header.stamp)
            if after is not None and stamp <= after:
                continue
            t = min(thermal, key=lambda m: abs(seconds(m.header.stamp) - stamp), default=None) if need_thermal else None
            if need_thermal and (t is None or abs(seconds(t.header.stamp) - stamp) > 0.15):
                continue
            out.append((stamp, f, t))
        return out

    def next_pair(self, after, need_thermal, pitch):
        """边飞边看用：最新的、已经知道位姿的一对。返回 (时间, 图, 多少字节, 图坏了的话为什么)；不能用的图是 None，时间往后走"""
        self.point(pitch)
        for stamp, f, t in reversed(self.pairs(need_thermal, after)):
            pose = self.pose_at(stamp)
            if pose is None:
                continue
            if pose[3] > 0.5 or not self.aimed(pose, pitch):
                return stamp, None, 0, ''       # 正在转弯，或者云台还没有转到
            frame = self.to_frame(f, pose, t)
            fault = self.checker.fault('front', stamp, frame.color, frame.celsius)
            return stamp, None if fault else frame, len(f.data) + (len(t.data) if t else 0), fault
        return None

    def take(self, need_thermal, pitch=0.0, shots=2, timeout=8.0, main='front'):
        """等停稳以后拍几组，一组是时间最接近的一张可见光、一张红外。返回 (图, 多少字节, 图坏了的话为什么)"""
        frames, used, raw, fault, broken = [], set(), 0, '', None      # broken：从什么时候起图都是坏的
        wall = time.monotonic()
        while self.newest() is None and time.monotonic() - wall < 10.0 and rclpy.ok():
            time.sleep(0.02)
        start = now = self.newest()
        while now is not None and len(frames) < shots and now - start < timeout and time.monotonic() - wall < 120.0 and rclpy.ok():
            self.point(pitch)
            time.sleep(0.02)
            now = self.newest()
            for stamp, f, t in self.pairs(need_thermal, start, main):
                pose = None if stamp in used else self.pose_at(stamp)
                if pose is None:
                    continue
                used.add(stamp)
                if pose[2] > self.steady_speed or pose[3] > 0.3 or not self.aimed(pose, pitch):
                    continue        # 还在动，不要
                frame = self.to_frame(f, pose, t, main)
                raw += len(f.data) + (len(t.data) if t else 0)
                fault = self.checker.fault(main, stamp, frame.color, frame.celsius)
                if fault:           # 前面拍的多半也是坏的，都不要
                    frames, broken = [], stamp if broken is None else broken
                    continue
                broken = None
                frames.append(frame)
                if len(frames) >= shots:
                    break
            if broken is not None and now - broken > 3.0:
                break
        return frames, raw, fault

    def camera_of(self, name, pose):
        k = self.infos[name]
        return Camera(k.width, k.height, k.k[0], k.k[4], k.k[2], k.k[5], self.mounts[name]).place(pose[0], pose[1], pose[4])

    def to_frame(self, color, pose, thermal, main='front'):
        image = np.frombuffer(bytes(color.data), np.uint8).reshape(color.height, color.step)[:, :color.width * 3].reshape(color.height, color.width, 3)
        image = image[..., ::-1].copy() if color.encoding == 'rgb8' else image.copy()
        frame = Frame(image, self.camera_of(main, pose))
        if thermal is not None:
            data = np.frombuffer(bytes(thermal.data), np.uint16).reshape(thermal.height, thermal.step // 2)[:, :thermal.width]
            frame.celsius = to_celsius(data)
            frame.thermal_camera = self.camera_of('thermal', self.pose_at(seconds(thermal.header.stamp)) or pose)
        return frame

    # ---------- 答复 ----------
    def on_inspect(self, request, response):
        need_thermal, main = any(t in THERMAL for t in request.tasks), 'zoom' if set(request.tasks) & set(ZOOM) else 'front'
        with self.switch:
            self.busy = True
            self.cameras((main, 'thermal') if need_thermal else (main,))
        try:
            self.drop_job()
            shots = max(3, self.shots) if {'blade', 'feeder'} & set(request.tasks) else self.shots         # 看叶片要三张里有两张看到才算
            self.checker.contrast = math.inf
            frames, response.raw_bytes, fault = self.take(need_thermal, request.pitch, shots, main=main)
            response.images = len(frames) * (2 if need_thermal else 1)
            if not frames:
                response.message = f'没有能用的图：{fault}' if fault else '没有拍到图：相机没有图像，或者一直没有停稳' + ('、云台没有转到' if self.gimbal else '')
                return response
            findings, response.compute_ms = self.inspector.inspect(frames, list(request.items), list(request.tasks), list(request.state))
            for f in findings:
                response.results.append(self.to_message(f, request.area, self.newest(), request.close))
            response.success = True
        except Exception as e:      # 这一次没有看成，节点还要接着用
            response.message = f'没有看成：{e!r}'
            self.get_logger().error(traceback.format_exc())
        finally:
            self.last_request = time.monotonic()
            self.busy = False
        if response.success:
            self.get_logger().info(f'uav{self.id} {request.area} {" ".join(request.items)}: {len(response.results)} results, '
                                   f'{response.images} images, contrast {self.checker.contrast:.0f}, {response.compute_ms:.0f} ms')
        else:
            self.get_logger().warn(response.message)
        return response

    @staticmethod
    def key_of(request):
        return request.area, tuple(request.items), request.task, round(request.pitch, 4), tuple(round(v, 4) for v in request.state)

    def drop_job(self):
        """上一趟边飞边看没有人叫停就不要了"""
        if self.job is not None:
            self.job.stop.set()
            self.job.join(10.0)
            self.job = None

    def on_scan(self, request, response):
        key = self.key_of(request)
        try:
            if request.on:
                self.start_job(request, key)
            elif self.job is None or self.job.key != key:
                if self.answer is None or self.answer[0] != key:
                    response.message = '没有在看这个'
                    return response
                response = self.answer[1]       # 刚才答复过了，再给一次
            else:
                self.finish_job(request, response)
                self.answer = (key, response)
            response.success = not response.message
        except Exception as e:      # 这一趟没有看成，节点还要接着用
            response.message = f'没有看成：{e!r}'
            self.get_logger().error(traceback.format_exc())
        return response

    def start_job(self, request, key):
        if self.job is not None and self.job.key == key and self.job.is_alive():
            return
        self.drop_job()
        with self.switch:
            self.busy = True
            self.cameras(('front', 'thermal') if request.task in THERMAL else ('front',))
        self.answer = None
        self.checker.contrast = math.inf
        self.job = Job(self, request)
        self.job.start()

    def finish_job(self, request, response):
        job = self.job
        job.stop.set()
        job.join(10.0)
        self.job = None
        start = time.perf_counter()
        findings, response.seen = self.inspector.finish_scan(job.scan)
        if request.task == 'blade':
            response.offset = [float(v) for v in job.scan.offset() or ()]
        spent = job.spent + time.perf_counter() - start
        stamp = self.newest() or 0.0
        for f in findings:
            response.results.append(self.to_message(f, request.area, stamp, False))
        response.images, response.raw_bytes, response.compute_ms, response.message = job.images, job.raw, 1000.0 * spent, job.error
        if job.fault and not job.images:
            response.message = f'没有能用的图：{job.fault}'
        self.last_request = time.monotonic()
        self.busy = False
        self.get_logger().info(f'uav{self.id} scan {request.area}: {len(response.seen)} seen, {len(findings)} results, {job.images} images, contrast {self.checker.contrast:.0f}, {1000.0 * spent:.0f} ms')

    def to_message(self, f, area, stamp, close):
        m = InspectionResult()
        m.header.stamp = Time(sec=int(stamp), nanosec=int((stamp % 1.0) * 1e9))
        m.header.frame_id = 'map'
        m.uav, m.area, m.item, m.task, m.level = self.id, area, f.item, f.task, f.level
        m.value, m.around, m.unit, m.text = float(f.value), float(f.around), f.unit, f.text
        m.confidence, m.close, m.kind, m.detail = float(f.confidence), close, f.kind, [float(v) for v in f.detail]
        m.position = Point(x=float(f.position[0]), y=float(f.position[1]), z=float(f.position[2]))
        # 温度、表、刀闸正不正常，要等巡检任务和别的比了才知道，图都先留着
        if f.picture is not None and (f.level != NORMAL or f.task in ('temperature', 'meter', 'switch') or self.save_normal):
            os.makedirs(self.folder, exist_ok=True)
            name = f'{int(stamp * 1000):09d}_{area or "site"}_{f.item or "room"}_{f.task}{"_close" if close else ""}.jpg'
            m.image = os.path.join(self.folder, name)
            with open(m.image, 'wb') as out:
                out.write(thumbnail(f.picture, 10000, 88))
            if f.level != NORMAL:
                m.thumbnail = thumbnail(f.picture)
        return m


def main():
    rclpy.init()
    node = InspectorNode()
    executor = MultiThreadedExecutor(4)
    executor.add_node(node)
    while rclpy.ok():
        try:
            executor.spin()
        except KeyboardInterrupt:
            break
        except InvalidHandle:       # 正好在关相机，接着转就行
            pass
        except Exception:           # 退出时上下文已经关了
            if rclpy.ok():
                raise
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
