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
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from uav_interfaces.msg import InspectionResult
from uav_interfaces.srv import Inspect
from uav_perception.camera import Camera, rotation
from uav_perception.inspector import Frame, Inspector, thumbnail
from uav_perception.thermal import NORMAL, to_celsius
from uav_sites import load_site

"""
    机载识别节点，每架一个：收到 inspect 请求，等飞机停稳，拍几张，当场算完，答复结果
    ---没有请求时什么都不订阅，几乎不占机载电脑，Gazebo 也不渲染相机
    ---时间都用图像、定位自己带的，不订阅 /clock（仿真里它每秒 250 次，Python 光收它就要占半个核）
    ---有问题的裁一张图留在机载电脑的 folder 里；答复里只有结果，再附一张更小的图
"""


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class InspectorNode(Node):
    def __init__(self):
        super().__init__('inspector_node')
        self.id = self.declare_parameter('id', 1).value
        site_file = self.declare_parameter('site_file', '').value
        self.mounts = {'front': self.declare_parameter('front', [0.17, 0.02, -0.035]).value,
                       'thermal': self.declare_parameter('thermal', [0.17, -0.02, -0.035]).value}
        self.shots = self.declare_parameter('shots', 2).value               # 每次看几张
        self.steady_speed = self.declare_parameter('steady_speed', 0.35).value   # 慢于多少 m/s 才拍
        self.idle_time = self.declare_parameter('idle_time', 5.0).value     # 多久没有请求就关相机 s，真的时间
        self.save_normal = self.declare_parameter('save_normal', False).value    # 正常的也留图
        folder = self.declare_parameter('folder', '').value or os.path.expanduser('~/uav_inspection')
        ambient = self.declare_parameter('ambient', float('nan')).value     # 环境温度，不知道就从图里估
        self.folder = os.path.join(folder, f'uav{self.id}')
        self.inspector = Inspector(load_site(site_file), get_package_share_directory('uav_perception'), None if math.isnan(ambient) else ambient)

        self.lock = threading.Lock()
        self.odoms = deque(maxlen=250)
        self.images = {'front': deque(maxlen=6), 'thermal': deque(maxlen=6)}
        self.infos = {}
        self.subscriptions_on = []
        self.last_request = -1e9
        self.busy = False
        self.switch = threading.Lock()      # 关相机的时候正好来了请求，要等关完再开

        self.stream = ReentrantCallbackGroup()
        self.create_service(Inspect, 'inspect', self.on_inspect, callback_group=MutuallyExclusiveCallbackGroup())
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

    def cameras(self, on):
        if on and not self.subscriptions_on:
            self.subscriptions_on = [self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data, callback_group=self.stream)]
            for name in ('front', 'thermal'):
                self.subscriptions_on += [
                    self.create_subscription(Image, f'{name}/image', lambda m, n=name: self.on_image(n, m), 2, callback_group=self.stream),
                    self.create_subscription(CameraInfo, f'{name}/camera_info', lambda m, n=name: self.infos.__setitem__(n, m), 2, callback_group=self.stream)]
        elif not on and self.subscriptions_on:
            for s in self.subscriptions_on:
                self.destroy_subscription(s)
            self.subscriptions_on = []
            with self.lock:
                self.odoms.clear()
                for q in self.images.values():
                    q.clear()

    def on_timer(self):
        with self.switch:
            if not self.busy and time.monotonic() - self.last_request > self.idle_time:
                self.cameras(False)

    def pose_at(self, stamp):
        """拍照那一刻的位姿；定位还没有来就返回 None"""
        with self.lock:
            odoms = list(self.odoms)
        for a, b in zip(odoms, odoms[1:]):
            if a[0] <= stamp <= b[0]:
                k = (stamp - a[0]) / max(1e-9, b[0] - a[0])
                q = a[2] + k * ((b[2] if np.dot(a[2], b[2]) >= 0 else -b[2]) - a[2])
                return a[1] + k * (b[1] - a[1]), rotation(q / np.linalg.norm(q)), max(a[3], b[3]), max(a[4], b[4])
        return None

    def take(self, need_thermal, timeout=8.0):
        """等停稳以后拍几组，一组是时间最接近的一张可见光、一张红外"""
        frames, used, raw = [], set(), 0
        wall = time.monotonic()
        while self.newest() is None and time.monotonic() - wall < 10.0 and rclpy.ok():
            time.sleep(0.02)
        start = now = self.newest()
        while now is not None and len(frames) < self.shots and now - start < timeout and time.monotonic() - wall < 120.0 and rclpy.ok():
            time.sleep(0.02)
            now = self.newest()
            with self.lock:
                front, thermal = list(self.images['front']), list(self.images['thermal'])
            if 'front' not in self.infos or (need_thermal and 'thermal' not in self.infos):
                continue
            for f in front:
                stamp = seconds(f.header.stamp)
                if stamp in used or stamp < start:
                    continue
                t = min(thermal, key=lambda m: abs(seconds(m.header.stamp) - stamp), default=None)
                if need_thermal and (t is None or abs(seconds(t.header.stamp) - stamp) > 0.15):
                    continue
                pose = self.pose_at(stamp)
                if pose is None:
                    continue
                used.add(stamp)
                if pose[2] > self.steady_speed or pose[3] > 0.3:
                    continue        # 还在动，不要
                frames.append(self.to_frame(f, pose, t if need_thermal else None))
                raw += len(f.data) + (len(t.data) if need_thermal else 0)
                if len(frames) >= self.shots:
                    break
        return frames, raw

    def camera_of(self, name, pose):
        k = self.infos[name]
        return Camera(k.width, k.height, k.k[0], k.k[4], k.k[2], k.k[5], self.mounts[name]).place(pose[0], pose[1])

    def to_frame(self, color, pose, thermal):
        image = np.frombuffer(bytes(color.data), np.uint8).reshape(color.height, color.step)[:, :color.width * 3].reshape(color.height, color.width, 3)
        image = image[..., ::-1].copy() if color.encoding == 'rgb8' else image.copy()
        frame = Frame(image, self.camera_of('front', pose))
        if thermal is not None:
            data = np.frombuffer(bytes(thermal.data), np.uint16).reshape(thermal.height, thermal.step // 2)[:, :thermal.width]
            frame.celsius = to_celsius(data)
            frame.thermal_camera = self.camera_of('thermal', self.pose_at(seconds(thermal.header.stamp)) or pose)
        return frame

    # ---------- 答复 ----------
    def on_inspect(self, request, response):
        with self.switch:
            self.busy = True
            self.cameras(True)
        try:
            need_thermal = any(t in ('temperature', 'person') for t in request.tasks)
            frames, response.raw_bytes = self.take(need_thermal)
            response.images = len(frames) * (2 if need_thermal else 1)
            if not frames:
                response.message = '没有拍到图：相机没有图像，或者一直没有停稳'
                return response
            findings, response.compute_ms = self.inspector.inspect(frames, list(request.items), list(request.tasks))
            for f in findings:
                response.results.append(self.to_message(f, request, self.newest()))
            response.success = True
        except Exception as e:      # 这一次没有看成，节点还要接着用
            response.message = f'没有看成：{e!r}'
            self.get_logger().error(traceback.format_exc())
        finally:
            self.last_request = time.monotonic()
            self.busy = False
        if response.success:
            self.get_logger().info(f'uav{self.id} {request.area} {" ".join(request.items)}: {len(response.results)} results, '
                                   f'{response.images} images, {response.compute_ms:.0f} ms')
        else:
            self.get_logger().warn(response.message)
        return response

    def to_message(self, f, request, stamp):
        m = InspectionResult()
        m.header.stamp = Time(sec=int(stamp), nanosec=int((stamp % 1.0) * 1e9))
        m.header.frame_id = 'map'
        m.uav, m.area, m.item, m.task, m.level = self.id, request.area, f.item, f.task, f.level
        m.value, m.around, m.unit, m.text = float(f.value), float(f.around), f.unit, f.text
        m.confidence, m.close = float(f.confidence), request.close
        m.position = Point(x=float(f.position[0]), y=float(f.position[1]), z=float(f.position[2]))
        if f.picture is not None and (f.level != NORMAL or f.task == 'temperature' or self.save_normal):
            os.makedirs(self.folder, exist_ok=True)
            name = f'{int(stamp * 1000):09d}_{request.area}_{f.item or "room"}_{f.task}{"_close" if request.close else ""}.jpg'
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
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    except Exception:           # 退出时上下文已经关了
        if rclpy.ok():
            raise
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
