import cv2
import numpy as np


"""
    找人：YOLOX-nano，只要“人”这一类，用 OpenCV 自带的 dnn 在 CPU 上算
    ---有红外图时再核对一下温度：画上的人、假人是凉的。天热的时候人和周围差不多热，核对不了，就只听可见光的
    ---框比站在那里的人高出一大截的不算：多半是远处的树
"""

HOT = 28.0          # 环境比这个还热 度，热像图上就分不出人来了


class PersonDetector:
    def __init__(self, model, size=416, confidence=0.35, overlap=0.45):
        self.net = cv2.dnn.readNetFromONNX(model)
        self.size, self.confidence, self.overlap = size, confidence, overlap
        # 每个预测点在图上的位置和步长
        grids, strides = [], []
        for s in (8, 16, 32):
            n = size // s
            v, u = np.mgrid[0:n, 0:n]
            grids.append(np.stack([u, v], 2).reshape(-1, 2))
            strides.append(np.full((n * n, 1), s))
        self.grid, self.stride = np.concatenate(grids).astype(np.float32), np.concatenate(strides).astype(np.float32)

    def find(self, image):
        """返回 [(x0, y0, x1, y1, 可信度)]，按可信度从大到小"""
        h, w = image.shape[:2]
        k = min(self.size / w, self.size / h)
        canvas = np.full((self.size, self.size, 3), 114, np.uint8)
        small = cv2.resize(image, (int(round(w * k)), int(round(h * k))), interpolation=cv2.INTER_LINEAR)
        canvas[:small.shape[0], :small.shape[1]] = small
        self.net.setInput(cv2.dnn.blobFromImage(canvas, 1.0, (self.size, self.size)))     # YOLOX 用 0 到 255 的 BGR
        out = self.net.forward()
        out = out.reshape(-1, out.shape[-1])
        score = out[:, 4] * out[:, 5]           # 有东西的概率 x 是人的概率，人是 COCO 的第 0 类
        keep = score > self.confidence
        if not keep.any():
            return []
        center = (out[keep, :2] + self.grid[keep]) * self.stride[keep]
        half = 0.5 * np.exp(out[keep, 2:4]) * self.stride[keep]
        boxes = np.concatenate([center - half, center + half], 1) / k
        score = score[keep]
        out = []
        for i in self.suppress(boxes, score):
            x0, y0, x1, y1 = np.clip(boxes[i], 0, [w - 1, h - 1, w - 1, h - 1])
            out.append((float(x0), float(y0), float(x1), float(y1), float(score[i])))
        return out

    def suppress(self, boxes, score):
        """重叠的框只留最可信的"""
        order, keep = np.argsort(-score), []
        area = (boxes[:, 2] - boxes[:, 0]) * (boxes[:, 3] - boxes[:, 1])
        while order.size:
            i, rest = order[0], order[1:]
            keep.append(int(i))
            w = np.minimum(boxes[i, 2], boxes[rest, 2]) - np.maximum(boxes[i, 0], boxes[rest, 0])
            h = np.minimum(boxes[i, 3], boxes[rest, 3]) - np.maximum(boxes[i, 1], boxes[rest, 1])
            both = np.maximum(0.0, w) * np.maximum(0.0, h)
            order = rest[both / (area[i] + area[rest] - both + 1e-9) < self.overlap]
        return keep


def locate(camera, box, floor=0.0, shoulder=0.5, tall=1.7):
    """
        人站在哪里，返回 map 里的 (x, y)
        ---从高处往下看：看头顶。脚常常被舱、柜子挡住，或者在图外面，头顶大约离地 tall m
        ---平着看：脚在图里就看脚踩在地面的哪一点，脚在图外面就按肩宽估个大概
    """
    u, cut = 0.5 * (box[0] + box[2]), box[3] >= camera.height - 4
    ray, lying = camera.ray(u, box[1]), not cut and box[2] - box[0] > 1.2 * (box[3] - box[1])      # 横着的框多半是躺着、坐着的，看下面那条边
    if ray[2] < -0.2 and box[1] > 2 and not lying:
        p = camera.t + ray * (floor + tall - camera.t[2]) / ray[2]
        return float(p[0]), float(p[1])
    if not cut:
        ray = camera.ray(u, box[3])
        if ray[2] < -0.05:
            p = camera.t + ray * (floor - camera.t[2]) / ray[2]
            return float(p[0]), float(p[1])
    ray = camera.ray(u, 0.5 * (box[1] + box[3]))
    flat = max(1e-6, float(np.hypot(ray[0], ray[1])))
    distance = shoulder * camera.fx / max(1.0, box[2] - box[0])
    return float(camera.t[0] + ray[0] / flat * distance), float(camera.t[1] + ray[1] / flat * distance)


def too_tall(camera, box, place, tall=1.7, most=2.4):
    """place 是按人算出来的位置 (x, y)。框比站在那里的人高出一大截，就不是人"""
    uv, depth = camera.project([(*place, tall), (*place, 0.0)])
    return bool((depth > 0.5).all()) and box[3] - box[1] > most * max(1.0, float(np.hypot(*(uv[1] - uv[0]))))


def is_warm(celsius, box, ambient, at_least=4.0):
    """红外图里这个框有没有比环境热。celsius 和框要是同一个相机的坐标"""
    x0, y0, x1, y1 = [int(round(v)) for v in box]
    part = celsius[max(0, y0):max(0, y1), max(0, x0):max(0, x1)]
    return part.size > 0 and float(np.percentile(part, 80)) - ambient > at_least
