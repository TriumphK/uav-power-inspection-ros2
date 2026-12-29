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


def cut_line(image, top, bottom, discs):
    """
        top、bottom 是第一片、最后一片的中心在图上的位置，像素
        ---返回拉直的一条图，和从这一条换算回原图的矩阵；看不全就返回 None
    """
    top, bottom = np.asarray(top, float), np.asarray(bottom, float)
    axis = (bottom - top) / (discs - 1)         # 图上一片有多长，朝下
    if float(np.hypot(*axis)) < 2.0:
        return None, None
    side = np.array([axis[1], -axis[0]])        # 图上朝右，和一片一样长
    if side[0] < 0:
        side = -side
    k = 1.0 / PITCH
    # 条上的 (x, y) -> 原图：中线在 WIDTH / 2，第一片的中心在 (EDGE + 0.5) 片
    origin = top - axis * (EDGE + 0.5) - side * (0.5 * WIDTH * k)
    back = np.array([[side[0] * k, axis[0] * k, origin[0]], [side[1] * k, axis[1] * k, origin[1]]])
    width, height = strip_size(discs)
    corners = back @ np.array([[0.3 * width, 0.7 * width, 0.3 * width, 0.7 * width], [PITCH, PITCH, height - PITCH, height - PITCH], [1, 1, 1, 1]])
    if (corners < 0).any() or (corners[0] > image.shape[1]).any() or (corners[1] > image.shape[0]).any():
        return None, None
    strip = cv2.warpAffine(image, back, (width, height), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_REPLICATE)
    return strip, back


def cut_strip(image, camera, first, last, discs):
    """和 cut_line 一样，first、last 是第一片、最后一片的中心在 map 里的位置"""
    uv, depth = camera.project([first, last])
    if (depth <= 0.5).any():
        return None, None
    return cut_line(image, uv[0], uv[1], discs)


def to_blob(strips):
    """一条或者几条图 -> 网络的输入"""
    return cv2.dnn.blobFromImages(strips, 1.0 / 63.75, mean=(127.5, 127.5, 127.5))


def decode(score, discs):
    """
        score 是 (4, 行) 的概率。返回 {'seen', 'missing', 'burnt', 'confidence'}
        ---一共几片是知道的，只要找准从哪一行开始、一片占几行：每一种可能都算一下有多像，取最像的
        ---串外面的吊环、球头有时像“缺了一片”，所以外面看成“不是绝缘子”或者“缺了”都可以，看成好的就不对
    """
    rows = score.shape[1]
    step = PITCH / STRIDE
    log = np.log(np.maximum(score, 1e-4))
    outside = np.log(np.maximum(score[NONE] + score[MISSING], 1e-4))
    total = np.concatenate([[0.0], np.cumsum(outside)])
    sums = np.concatenate([np.zeros((3, 1)), np.cumsum(log[[GOOD, MISSING, BURNT]], 1)], 1)
    best = None
    for pitch in step * np.linspace(0.90, 1.10, 9):
        for start in np.arange(0.0, 2.0 * EDGE * step + 1e-6, 0.5):
            if start + discs * pitch > rows:
                continue
            cuts = np.round(start + pitch * np.arange(discs + 1)).astype(int)
            each = sums[:, cuts[1:]] - sums[:, cuts[:-1]]           # (3, 片) 每一片是好的、缺了、烧了，各有多像
            off = (start + 0.5 * discs * pitch - 0.5 * rows) / step  # 离预计的位置差几片
            fit = each.max(0).sum() + total[cuts[0]] + total[-1] - total[cuts[-1]] - 0.5 * off * off
            if best is None or fit > best[0]:
                best = (fit, cuts, each)
    _, cuts, each = best
    kind = each.argmax(0) + 1
    out = {'seen': False, 'missing': [i + 1 for i in np.flatnonzero(kind == MISSING)],
           'burnt': [i + 1 for i in np.flatnonzero(kind == BURNT)], 'confidence': 0.0}
    # 每一片有多大把握，取最没把握的三片平均
    sure = [float(score[k, a:b].mean()) for k, a, b in zip(kind, cuts[:-1], cuts[1:])]
    out['confidence'] = float(np.mean(sorted(sure)[:3]))
    out['seen'] = out['confidence'] > 0.4 and (kind == GOOD).sum() * 2 >= discs
    if not out['seen']:
        out['missing'], out['burnt'] = [], []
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
