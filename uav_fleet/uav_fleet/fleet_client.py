import math
import threading
import time

from geometry_msgs.msg import Point
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data

from uav_interfaces.action import FlyPath
from uav_interfaces.msg import FormationReference, UavState, Waypoint
from uav_interfaces.srv import FleetCommand, UavCommand

NAN = float('nan')


def waypoint(x, y, z, yaw=NAN, hold=0.0):
    return Waypoint(position=Point(x=float(x), y=float(y), z=float(z)), yaw=float(yaw), hold=float(hold))


class FleetClient:
    """
        指挥编队和单机，给巡检任务、测试脚本、命令行用
        ---服务、动作的答复都有超时。DDS 偶尔会丢答复，没有收到就先看状态有没有变，再决定要不要重发
        ---节点要在别的线程里 spin，见 spin_in_background
    """

    def __init__(self, node):
        self.node = node
        self.states = {}            # 几号机 -> 最近一次的 UavState
        self.reference = None
        self.fleet = node.create_client(FleetCommand, '/fleet/command')
        self.commands = {}
        self.paths = {}
        self.making = threading.Lock()      # rclpy 第一次用到一种消息时才加载，几个线程同时加载会出错，所以一个一个来
        node.create_subscription(UavState, '/fleet/states', self.on_state, qos_profile_sensor_data)
        node.create_subscription(FormationReference, '/fleet/reference', self.on_reference, qos_profile_sensor_data)

    def on_state(self, msg):
        self.states[msg.id] = msg

    def on_reference(self, msg):
        self.reference = msg

    def now(self):
        """现在几点 s。用仿真时间的，收到第一条 /clock 以前是 0，之后一下子跳到仿真已经走了多久"""
        return self.node.get_clock().now().nanoseconds * 1e-9

    # ---------- 等 ----------
    def sleep(self, seconds, wall=1e9):
        """按仿真时间等"""
        self.wait(lambda: False, seconds, wall)

    def wait(self, condition, timeout, wall=1e9):
        """等条件成立，返回有没有等到。timeout 是仿真时间，收到了才开始算；wall 是真的时间。都是秒"""
        end, start = None, time.time()
        while rclpy.ok():
            if condition():
                return True
            now = self.now()
            if end is None and now > 0.0:
                end = now + timeout
            if (end is not None and now >= end) or time.time() - start > wall:
                return False
            time.sleep(0.02)
        return False

    def wait_ready(self, uavs, timeout=60.0):
        """等这几架都连上、停在地上、可以起飞；用仿真时间的，还要收到了仿真时间，不然后面算的用时不对"""
        return self.wait(lambda: self.now() > 0.0 and all(u in self.states and self.states[u].available for u in uavs), timeout, 300.0)

    def not_ready(self, uavs):
        """没准备好的是哪几架，为什么"""
        if self.now() <= 0.0:
            return '没有收到仿真时间 /clock。仿真启动了吗？真机上要写 use_sim_time:=false'
        return '，'.join(f'{u} 号 {self.states[u].message if u in self.states else "没有消息"}' for u in uavs
                        if u not in self.states or not self.states[u].available)

    def mode(self, uav):
        return self.states[uav].mode if uav in self.states else UavState.OFFLINE

    def phase(self):
        return self.reference.phase if self.reference else FormationReference.IDLE

    # ---------- 编队 ----------
    def order(self, command, tries=3, **fields):
        """给编队下命令，返回 (成不成, 原因)"""
        request = FleetCommand.Request(command=command, yaw=NAN)
        for key, value in fields.items():
            setattr(request, key, value)
        return self._call(self.fleet, request, tries)

    def form(self, pattern, uavs=(), spacing=0.0, at=None, yaw=NAN, speed=0.0):
        points = [waypoint(*at)] if at else []
        return self.order(FleetCommand.Request.FORM, pattern=pattern, uavs=[int(u) for u in uavs], spacing=float(spacing),
                          waypoints=points, yaw=float(yaw), speed=float(speed))

    def move(self, points, speed=0.0):
        return self.order(FleetCommand.Request.MOVE, waypoints=list(points), speed=float(speed))

    def pattern(self, name, spacing=0.0):
        return self.order(FleetCommand.Request.PATTERN, pattern=name, spacing=float(spacing))

    def hold(self):
        return self.order(FleetCommand.Request.HOLD)

    def resume(self):
        return self.order(FleetCommand.Request.RESUME)

    def home(self, uavs=()):
        return self.order(FleetCommand.Request.HOME, uavs=[int(u) for u in uavs])

    def formed(self):
        return self.reference is not None and self.reference.phase == FormationReference.HOLDING

    def members(self):
        """已经在队里的几号机"""
        return [s.id for s in self.reference.slots if not s.joining] if self.reference else []

    # ---------- 单机 ----------
    def command(self, uav, command, tries=3, **fields):
        """单独指挥一架，返回 (成不成, 原因)"""
        with self.making:
            if uav not in self.commands:
                self.commands[uav] = self.node.create_client(UavCommand, f'/uav{uav}/command')
        request = UavCommand.Request(command=command, position=Point(x=NAN, y=NAN, z=NAN), yaw=NAN)
        for key, value in fields.items():
            setattr(request, key, value)
        return self._call(self.commands[uav], request, tries)

    def takeoff(self, uav, height=0.0):
        return self.command(uav, UavCommand.Request.TAKEOFF, height=float(height))

    def goto(self, uav, x=NAN, y=NAN, z=NAN, yaw=NAN, speed=0.0):
        return self.command(uav, UavCommand.Request.GOTO, position=Point(x=float(x), y=float(y), z=float(z)),
                            yaw=float(yaw), speed=float(speed))

    def land(self, uav, pad=''):
        return self.command(uav, UavCommand.Request.LAND, pad=pad)

    def join(self, uav):
        return self.command(uav, UavCommand.Request.JOIN)

    def fly_path(self, uav, points, speed=0.0, rejoin=False, direct=False, feedback=None):
        """让一架自己飞一段，返回 Flight，用它看飞完没有"""
        with self.making:
            if uav not in self.paths:
                self.paths[uav] = ActionClient(self.node, FlyPath, f'/uav{uav}/fly_path')
        goal = FlyPath.Goal(waypoints=list(points), speed=float(speed), rejoin=rejoin, direct=direct)
        return Flight(self, uav, self.paths[uav], goal, feedback)

    # ---------- 里面用的 ----------
    def _call(self, client, request, tries):
        for _ in range(tries):
            if not client.wait_for_service(timeout_sec=5.0):
                continue
            future = client.call_async(request)
            start = time.time()
            while not future.done() and time.time() - start < 5.0:
                time.sleep(0.01)
            if future.done() and future.result() is not None:
                return future.result().success, future.result().message
            client.remove_pending_request(future)
        return False, '没有收到答复'


class Flight:
    """一次 fly_path。done、success、message 是结果，reached、holding 是进度"""

    def __init__(self, client, uav, action, goal, callback):
        self.client = client
        self.uav = uav
        self.action = action
        self.goal = goal
        self.callback = callback
        self.reached = 0
        self.holding = False
        self.done = False
        self.success = False
        self.message = ''
        self.handle = None
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def cancel(self):
        if self.handle is not None:
            self.handle.cancel_goal_async()

    def _on_feedback(self, msg):
        self.reached, self.holding = msg.feedback.reached, msg.feedback.holding
        if self.callback:
            self.callback(msg.feedback)

    def _finish(self, success, message):
        self.success, self.message, self.done = success, message, True

    def _run(self):
        busy = (UavState.TASK,)
        for _ in range(3):
            if not self.action.wait_for_server(timeout_sec=10.0):
                continue
            future = self.action.send_goal_async(self.goal, feedback_callback=self._on_feedback)
            start = time.time()
            while not future.done() and time.time() - start < 6.0:
                time.sleep(0.02)
            if not future.done():
                if self.client.mode(self.uav) in busy:
                    break       # 答复丢了，但是已经在飞了
                continue
            self.handle = future.result()
            if not self.handle.accepted:
                return self._finish(False, '没有接受')
            break
        else:
            return self._finish(False, '没有收到答复')
        result = self.handle.get_result_async() if self.handle else None
        idle_since = None
        while rclpy.ok():
            time.sleep(0.02)
            if result is not None and result.done():
                r = result.result().result
                return self._finish(r.success, r.message)
            # 结果也可能丢，状态不是在做任务超过 3 s 就当作做完了
            now = self.client.now()
            if self.client.mode(self.uav) in busy or self.client.mode(self.uav) == UavState.OFFLINE:
                idle_since = None
            elif idle_since is None:
                idle_since = now
            elif now - idle_since > 3.0:
                return self._finish(self.reached >= len(self.goal.waypoints), '没有收到结果，按状态判断')


def spin_in_background(node):
    """在后台线程里 spin，主线程就能一步一步地写流程"""
    def run():
        try:
            rclpy.spin(node)
        except Exception:       # 退出时上下文已经关了
            pass
    thread = threading.Thread(target=run, daemon=True)
    thread.start()
    return thread


def yaw_to(x, y, tx, ty):
    return math.atan2(ty - y, tx - x)
