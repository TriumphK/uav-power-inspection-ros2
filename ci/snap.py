# snap.py 话题...：每个图像话题存一张，缩小后用 base64 打在日志里
import base64, sys, threading, time
import cv2, numpy as np, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
rclpy.init(); n = Node('snap'); got = {}
for t in sys.argv[1:]: n.create_subscription(Image, t, lambda m, t=t: got.setdefault(t, m), 2)
threading.Thread(target=lambda: rclpy.spin(n), daemon=True).start(); w = time.time()
while len(got) < len(sys.argv) - 1 and time.time() - w < 100: time.sleep(.1)
for t in sys.argv[1:]:
    if t not in got: print('!! 没有收到', t); continue
    m = got[t]; print(t, m.width, m.height, m.encoding, m.step, len(m.data), 'stamp', m.header.stamp.sec, 'after %.0f s' % (time.time() - w))
    if m.encoding == 'mono16':
        a = np.frombuffer(bytes(m.data), np.uint16).reshape(m.height, -1)[:, :m.width] * .01 - 273.15; print('   温度', a.min(), np.median(a), a.max()); a = np.clip((a - a.min()) / max(8, np.ptp(a)) * 255, 0, 255).astype(np.uint8)
    else:
        c = 1 if m.encoding == 'mono8' else 3; a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)[:, :m.width * c].reshape(m.height, m.width, c); a = a[:, :, ::-1] if m.encoding == 'rgb8' else a
    print('IMG', t.strip('/').replace('/', '_') + '.jpg'); print(base64.b64encode(cv2.imencode('.jpg', a, [1, 75])[1].tobytes()).decode(), flush=True)
import os; os._exit(0)
