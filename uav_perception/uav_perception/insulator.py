import cv2
import numpy as np


"""
    看绝缘子串：把整串从图里拉直、缩放成固定大小的一条，用一个小网络从上到下判断每一处是什么
    ---无人机在哪里、绝缘子在哪里都知道，直接算出它在图上的位置，不用再训练一个检测网络去找
    ---网络只有几十 KB 到一百多 KB，用 OpenCV 自带的 dnn 在 CPU 上算，见 scripts/train_insulator.py
"""

PITCH = 16          # 拉直以后，一片占多少像素
EDGE = 2            # 第一片上面、最后一片下面各多留几片的位置
WIDTH = 96          # 一条的宽度，像素
STRIDE = 4          # 网络每隔几个像素给一个判断
NONE, GOOD, MISSING, BURNT = range(4)       # 不是绝缘子、好的、缺了、烧黑了
TITLES = {MISSING: '缺', BURNT: '烧黑'}


def strip_size(discs):
    return WIDTH, (discs + 2 * EDGE) * PITCH


def cut_strip(image, camera, first, last, discs):
    """
        first、last 是第一片、最后一片的中心在 map 里的位置
        ---返回拉直的一条图，和从这一条换算回原图的矩阵；看不全就返回 None
    """
    uv, depth = camera.project([first, last])
    if (depth <= 0.5).any():
        return None, None
    axis = (uv[1] - uv[0]) / (discs - 1)        # 图上一片有多长，朝下
    length = float(np.hypot(*axis))
    if length < 2.0:
        return None, None
    side = np.array([axis[1], -axis[0]])        # 图上朝右，和一片一样长
    if side[0] < 0:
        side = -side
    k = 1.0 / PITCH
    # 条上的 (x, y) -> 原图：中线在 WIDTH / 2，第一片的中心在 (EDGE + 0.5) 片
    origin = uv[0] - axis * (EDGE + 0.5) - side * (0.5 * WIDTH * k)
    back = np.array([[side[0] * k, axis[0] * k, origin[0]], [side[1] * k, axis[1] * k, origin[1]]])
    width, height = strip_size(discs)
    corners = back @ np.array([[0.3 * width, 0.7 * width, 0.3 * width, 0.7 * width], [PITCH, PITCH, height - PITCH, height - PITCH], [1, 1, 1, 1]])
    if (corners < 0).any() or (corners[0] > image.shape[1]).any() or (corners[1] > image.shape[0]).any():
        return None, None
    strip = cv2.warpAffine(image, back, (width, height), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_REPLICATE)
    return strip, back


def to_blob(strips):
    """一条或者几条图 -> 网络的输入"""
    return cv2.dnn.blobFromImages(strips, 1.0 / 63.75, mean=(127.5, 127.5, 127.5))


def decode(score, discs):
    """
        score 是 (4, 行) 的概率。返回 {'seen', 'missing', 'burnt', 'confidence'}
        ---先看整串从哪里到哪里，再数缺的、烧的是第几片（从上往下，从 1 数）
    """
    label = score.argmax(0)
    rows = np.flatnonzero(label != NONE)
    step = PITCH // STRIDE
    out = {'seen': False, 'missing': [], 'burnt': [], 'confidence': 0.0}
    if rows.size == 0:
        return out
    # 最长的一段算是绝缘子串，中间断开一两行不要紧
    breaks = np.flatnonzero(np.diff(rows) > 3)
    runs = np.split(rows, breaks + 1)
    run = max(runs, key=len)
    start, count = run[0], (run[-1] - run[0] + 1) / step
    if abs(count - discs) > 2.5:
        return out      # 长度对不上，说明没有看准
    pitch = (run[-1] - run[0] + 1) / discs
    out['seen'] = True
    # 每一片：它那几行里各种概率加起来，大的算数
    sure = []
    for i in range(discs):
        a, b = start + i * pitch, start + (i + 1) * pitch
        part = score[:, int(round(a + 0.15 * pitch)):max(int(round(a + 0.15 * pitch)) + 1, int(round(b - 0.15 * pitch)))].mean(1)
        kind = int(part[1:].argmax()) + 1
        sure.append(float(part[kind] / max(1e-6, part[1:].sum())))
        if kind == MISSING:
            out['missing'].append(i + 1)
        elif kind == BURNT:
            out['burnt'].append(i + 1)
    out['confidence'] = float(np.mean(sorted(sure)[:3]))        # 最没把握的几片
    return out


class InsulatorChecker:
    def __init__(self, model):
        self.net = cv2.dnn.readNetFromONNX(model)

    def score(self, strips):
        self.net.setInput(to_blob(strips))
        out = self.net.forward()                # (条数, 4, 行, 1)
        out = out.reshape(out.shape[0], 4, -1)
        e = np.exp(out - out.max(1, keepdims=True))
        return e / e.sum(1, keepdims=True)

    def check(self, strips, discs):
        """同一串的几张图一起看，概率取平均"""
        return decode(self.score(strips).mean(0), discs)


def draw(strip, result, discs, scale=3):
    """留下来的图片：放大，把有问题的几片标出来"""
    picture = cv2.resize(strip, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
    for kind, color in (('missing', (0, 0, 255)), ('burnt', (0, 140, 255))):
        for i in result[kind]:
            y0, y1 = (EDGE + i - 1) * PITCH * scale, (EDGE + i) * PITCH * scale
            cv2.rectangle(picture, (8, y0), (picture.shape[1] - 8, y1), color, 2)
            cv2.putText(picture, str(i), (12, y1 - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.9, color, 2, cv2.LINE_AA)
    return picture
