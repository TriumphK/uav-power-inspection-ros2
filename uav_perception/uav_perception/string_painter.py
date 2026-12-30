import cv2
import numpy as np

from uav_perception.insulator import BURNT, EDGE, GOOD, MISSING, NONE, PITCH, STRIDE, WIDTH, strip_size


"""
    画绝缘子串，训练用。每一张的背景、颜色、光线、清晰度、缺哪几片都是随机的
    ---网络在这些图上训练，在 Gazebo 的画面上检验，两边不是同一种画法
    ---有了真的照片，按 load_photos 里写的格式放好，和画的图一起训练
"""


def noise(rng, height, width, cells):
    """一块一块的随机明暗，草地、树、云都用它"""
    small = rng.random((max(2, height // cells), max(2, width // cells))).astype(np.float32)
    return cv2.resize(small, (width, height), interpolation=cv2.INTER_CUBIC)


def background(rng, height, width):
    """上面天、下面地，再加上树、铁塔的角钢、远处的导线"""
    sky = np.array([rng.uniform(0.55, 1.0), rng.uniform(0.5, 0.95), rng.uniform(0.4, 0.9)]) * rng.uniform(0.6, 1.0)
    if rng.random() < 0.25:
        sky[:] = rng.uniform(0.45, 0.95)        # 阴天
    ground = np.array([rng.uniform(0.08, 0.4), rng.uniform(0.2, 0.6), rng.uniform(0.15, 0.55)])
    picture = np.empty((height, width, 3), np.float32)
    v = np.linspace(0.0, 1.0, height, dtype=np.float32)[:, None, None]
    picture[:] = sky * (1.0 + rng.uniform(-0.25, 0.25) * v)
    if rng.random() < 0.4:
        picture += (noise(rng, height, width, int(rng.integers(20, 80))) - 0.5)[..., None] * rng.uniform(0.05, 0.3)
    horizon = rng.uniform(-0.3, 1.3) * height
    slope = rng.uniform(-0.15, 0.15)
    below = np.arange(height)[:, None] > horizon + slope * (np.arange(width)[None] - 0.5 * width)
    texture = 1.0 + rng.uniform(0.1, 0.8) * (noise(rng, height, width, int(rng.integers(3, 12))) - 0.5) \
        + rng.uniform(0.1, 0.8) * (noise(rng, height, width, int(rng.integers(12, 60))) - 0.5)
    picture = np.where(below[..., None], ground * texture[..., None], picture).astype(np.float32)

    def color(low, high):
        return tuple(float(k) for k in rng.uniform(low, high) * np.array([1.0, 1.0, 1.0]) + rng.uniform(-0.04, 0.04, 3))

    for _ in range(int(rng.integers(0, 5))):        # 树
        x, y, s = rng.uniform(0, width), horizon + rng.uniform(-0.05, 0.25) * height, rng.uniform(0.05, 0.3) * width
        green = tuple(float(k) for k in np.array([0.12, 0.28, 0.14]) * rng.uniform(0.4, 1.4))
        cv2.fillConvexPoly(picture, np.int32([[x, y - 2.2 * s], [x + s, y + s], [x - s, y + s]]), green, cv2.LINE_AA)
    if rng.random() < 0.55:                          # 铁塔，在一边或者正好在后面
        center = rng.uniform(-0.2, 1.2) * width
        half = rng.uniform(0.15, 0.6) * width
        steel, thick = rng.uniform(0.2, 0.8), max(1, int(rng.uniform(0.015, 0.05) * width))
        step = rng.uniform(0.5, 1.2) * half + 6
        for y in np.arange(-step, height + step, step):
            for a, b in (((-half, 0), (half, step)), ((half, 0), (-half, step)), ((-half, 0), (half, 0)), ((-half, 0), (-half, step)), ((half, 0), (half, step))):
                c = tuple([float(steel * rng.uniform(0.7, 1.2))] * 3)
                cv2.line(picture, (int(center + a[0]), int(y + a[1])), (int(center + b[0]), int(y + b[1])), c, thick, cv2.LINE_AA)
    for _ in range(int(rng.integers(0, 4))):        # 导线
        y0, y1 = rng.uniform(0, height, 2) if rng.random() < 0.3 else rng.uniform(0, height) + rng.uniform(-0.15, 0.15, 2) * width
        cv2.line(picture, (0, int(y0)), (width, int(y1)), color(0.1, 0.5), max(1, int(rng.uniform(0.005, 0.03) * width)), cv2.LINE_AA)
    return picture


def paint(rng, discs, defects=True):
    """返回 (一条图, 每一处是什么)。和 cut_line 拉直出来的一样大"""
    width, height = strip_size(discs)
    k = 2                                           # 先画大的，再缩小
    picture = background(rng, height * k, width * k)
    # 位置没有对准：左右、上下、大小、歪了一点
    pitch = PITCH * k * rng.uniform(0.92, 1.08)
    x0 = (0.5 * width + rng.uniform(-0.30, 0.30) * width) * k
    middle = (0.5 * height + rng.uniform(-1.3, 1.3) * PITCH) * k
    lean = np.tan(np.radians(rng.normal(0.0, 1.6)))
    first = middle - 0.5 * discs * pitch

    def at(row):
        """第 row 片（可以是小数，0 是第一片的上沿）的中线"""
        y = first + row * pitch
        return x0 + lean * (y - middle), y

    state = np.full(discs, GOOD)
    if defects and rng.random() < 0.65:
        for _ in range(int(rng.integers(1, 4))):
            i, n = int(rng.integers(0, discs)), int(rng.choice([1, 1, 1, 2, 3]))
            state[i:i + n] = MISSING if rng.random() < 0.55 else BURNT

    empty = picture.copy()                          # 只有背景的，后面用来分出哪里是绝缘子串
    radius = pitch * rng.uniform(0.75, 1.15)        # 盘径和片距的比，常见的在 1.5 到 2.2
    kind = rng.random()
    if kind < 0.5:                                  # 玻璃：淡绿、淡蓝
        body = np.array([rng.uniform(0.5, 0.8), rng.uniform(0.6, 0.95), rng.uniform(0.4, 0.75)])
    elif kind < 0.8:                                # 白瓷、灰瓷
        body = np.full(3, rng.uniform(0.5, 1.0)) + rng.uniform(-0.05, 0.05, 3)
    else:                                           # 棕色的瓷
        body = np.array([rng.uniform(0.08, 0.25), rng.uniform(0.15, 0.35), rng.uniform(0.3, 0.55)])
    if body.max() < 0.45:
        state[state == BURNT] = GOOD                # 本来就很深，烧没烧黑看不出来
    light, tilt = rng.uniform(-0.5, 0.5), rng.uniform(-0.28, 0.28)      # 光从哪边来，从上看还是从下看
    metal = rng.uniform(0.12, 0.6)

    def polygon(points, color):
        cv2.fillPoly(picture, [np.int32(np.round(np.asarray(points) * 16))], tuple(float(c) for c in color), cv2.LINE_AA, 4)

    # 上面的横担、挂点，下面的线夹和导线
    xt, yt = at(-0.9)
    for _ in range(int(rng.integers(1, 5))):
        a = rng.uniform(-0.9, 0.9) * width * k
        c = tuple([float(rng.uniform(0.2, 0.8))] * 3)
        cv2.line(picture, (int(xt), int(yt)), (int(xt + a), int(yt - rng.uniform(-0.1, 1.2) * abs(a))), c, max(1, int(rng.uniform(0.1, 0.45) * pitch)), cv2.LINE_AA)
    xb, yb = at(discs + rng.uniform(0.6, 1.3))
    slope = rng.uniform(-0.25, 0.25)
    c = [rng.uniform(0.15, 0.6)] * 3
    cv2.line(picture, (0, int(yb - slope * xb)), (width * k, int(yb + slope * (width * k - xb))), tuple(float(v) for v in c), max(1, int(rng.uniform(0.08, 0.35) * pitch)), cv2.LINE_AA)
    w, h = rng.uniform(0.6, 1.5) * pitch, rng.uniform(0.2, 0.5) * pitch
    polygon([[xb - w, yb - h], [xb + w, yb - h], [xb + w, yb + h], [xb - w, yb + h]], [rng.uniform(0.2, 0.65)] * 3)
    # 中间的铁件
    thin = rng.uniform(0.07, 0.16) * pitch
    (xa, ya), (xc, yc) = at(-1.0), at(discs + 0.8)
    polygon([[xa - thin, ya], [xa + thin, ya], [xc + thin, yc], [xc - thin, yc]], [0.8 * metal] * 3)
    # 两头的吊环、球头，看起来很像“少了伞裙的一片”，要让网络分得清
    for low, high in ((-1.7, -0.1), (discs + 0.1, discs + 1.0)):
        for _ in range(int(rng.integers(0, 3))):
            x, y = at(rng.uniform(low, high))
            w, h = rng.uniform(0.12, 0.42) * radius, rng.uniform(0.15, 0.5) * pitch
            y = min(y, first - h) if low < 0 else max(y, first + discs * pitch + h)
            polygon([[x - w, y - h], [x + w, y - h], [x + w, y + h], [x - w, y + h]], [metal * rng.uniform(0.7, 1.3)] * 3)
    order = range(discs - 1, -1, -1) if tilt > 0 else range(discs)      # 从上看，上面的挡住下面的
    droop = rng.uniform(0.25, 0.6)
    for i in order:
        x, y = at(i + 0.5)
        cap = rng.uniform(0.28, 0.36) * radius
        polygon([[x - cap, y - 0.45 * pitch], [x + cap, y - 0.45 * pitch], [x + cap, y - 0.05 * pitch], [x - cap, y - 0.05 * pitch]], [metal * rng.uniform(0.9, 1.1)] * 3)
        if state[i] == MISSING:
            if rng.random() < 0.3:                  # 有时会留下一点碎片
                polygon([[x - 1.3 * cap, y - 0.1 * pitch], [x + 1.3 * cap, y - 0.1 * pitch], [x + cap, y + 0.1 * pitch], [x - cap, y + 0.1 * pitch]], body * 0.7)
            continue
        base = body * rng.uniform(0.92, 1.08)
        if state[i] == BURNT:
            base = np.array([0.07, 0.08, 0.10]) * rng.uniform(0.4, 2.2) + body * rng.uniform(0.0, 0.15)
        t = np.linspace(0.0, np.pi, 13)
        lower = abs(tilt) * radius
        skirt = [[x - 0.45 * radius, y - droop * pitch], [x + 0.45 * radius, y - droop * pitch]] \
            + [[x + radius * np.cos(a), y + 0.18 * pitch + lower * np.sin(a)] for a in t]
        polygon(skirt, base)
        # 一边亮一边暗
        for s in (-1.0, 1.0):
            shade = base * (1.0 + s * light)
            half = [[x + s * 0.25 * radius, y - droop * pitch], [x + s * 0.45 * radius, y - droop * pitch]] \
                + [[x + s * radius * np.cos(a), y + 0.18 * pitch + lower * np.sin(a)] for a in np.linspace(0.0, 0.42 * np.pi, 6)]
            polygon(half, shade)
        if tilt < -0.05:                            # 从下看，看到伞裙底面，暗一些
            polygon([[x + 0.96 * radius * np.cos(a), y + 0.18 * pitch + lower * np.sin(a)] for a in np.linspace(0, 2 * np.pi, 20)], base * rng.uniform(0.5, 0.85))
        if rng.random() < 0.6 and state[i] == GOOD:  # 反光
            u = rng.uniform(-0.6, 0.6) * radius
            cv2.line(picture, (int(x + u - 0.15 * radius), int(y)), (int(x + u + 0.15 * radius), int(y)), tuple(float(min(1.3, v + 0.35)) for v in base), max(1, int(0.07 * pitch)), cv2.LINE_AA)

    # 横担、导线的影子落在串上，好的几片也会变暗，不能当成烧黑
    if rng.random() < 0.45:
        front = np.abs(picture - empty).max(2) > 1e-4
        v, u = np.mgrid[0:height * k, 0:width * k].astype(np.float32)
        shade = np.ones((height * k, width * k), np.float32)
        for _ in range(int(rng.integers(1, 4))):
            center = first + rng.uniform(-1.0, discs + 1.0) * pitch + rng.uniform(-0.5, 0.5) * (u - x0)
            thick, soft = rng.uniform(0.2, 3.0) * pitch, rng.uniform(0.02, 0.4) * pitch
            inside = np.clip((thick - np.abs(v - center)) / soft + 0.5, 0.0, 1.0)
            shade = np.minimum(shade, 1.0 - inside * (1.0 - rng.uniform(0.38, 0.85)))
        picture = np.where(front[..., None], picture * shade[..., None], picture).astype(np.float32)

    # 离得远，原来的图上一片只有几个像素：先缩到那么小，加上噪声，再放大
    pixels = rng.uniform(4.5, 13.0)                 # 原图上一片多少像素
    scale = pixels / (PITCH * k)
    small = cv2.resize(picture, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    if rng.random() < 0.5:                          # 飞机在动，糊一点
        n = int(rng.integers(2, 4))
        kernel = np.zeros((n, n), np.float32)
        if rng.random() < 0.5:
            kernel[n // 2] = 1.0 / n
        else:
            kernel[:, n // 2] = 1.0 / n
        small = cv2.filter2D(small, -1, kernel, borderType=cv2.BORDER_REPLICATE)
    small = cv2.GaussianBlur(small, (0, 0), rng.uniform(0.2, 0.8))
    small = np.clip(small, 0.0, 1.3) ** rng.uniform(0.7, 1.4) * rng.uniform(0.55, 1.15)
    small += rng.normal(0.0, rng.uniform(0.003, 0.035), small.shape).astype(np.float32)
    strip = cv2.resize(np.clip(small, 0.0, 1.0), (width, height), interpolation=cv2.INTER_LINEAR)

    # 每隔 STRIDE 个像素一个标签
    rows = (np.arange(height // STRIDE) + 0.5) * STRIDE * k
    index = np.floor((rows - first) / pitch).astype(int)
    label = np.where((index >= 0) & (index < discs), state[np.clip(index, 0, discs - 1)], NONE)
    return (strip * 255.0).astype(np.uint8), label


def load_photos(folder):
    """
        真的照片：folder 里放 名字.png 和 名字.txt
        ---png 是用 insulator.cut_line 拉直出来的一条；txt 里一行一片，从上往下写 good、missing 或者 burnt
        ---假定拉直得很准，第一片在 EDGE 片以后开始。返回 [(图, 标签)]
    """
    import glob
    import os
    names = {'good': GOOD, 'missing': MISSING, 'burnt': BURNT}
    out = []
    for path in sorted(glob.glob(os.path.join(folder, '*.png'))):
        with open(path[:-4] + '.txt', encoding='utf-8') as f:
            state = np.array([names[line.strip()] for line in f if line.strip()])
        image = cv2.resize(cv2.imread(path), strip_size(len(state)))
        index = np.arange(image.shape[0] // STRIDE) * STRIDE // PITCH - EDGE
        out.append((image, np.where((index >= 0) & (index < len(state)), state[np.clip(index, 0, len(state) - 1)], NONE)))
    return out


assert WIDTH % 16 == 0
