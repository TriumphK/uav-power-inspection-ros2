import copy
import math

import cv2
import numpy as np

from uav_perception.thermal import NORMAL, NOTICE, SERIOUS, UNKNOWN, hottest, judge_surface

"""
    看储能站：舱体外面测温、舱门关没关好、有没有冒烟
    ---无人机的位姿会差一点，先拿舱的几条边对准画面
    ---测温：每一块地方按它在图上的形状剪出来，取最热的几个像素，和别的舱同一块地方比
    ---舱门：按站点配置把每一扇门拉正成同样大小的小图，小网络看是开着还是关着
    ---冒烟：另一个小网络把整幅图分成 32 x 24 格，一格一格地看有没有烟；再照着风向，看这片烟像是从哪个舱冒出来的
"""

DOOR = (64, 96)                 # 一扇门的小图：宽、高；门占中间，左右各多看四分之一个门宽，上下各多看八分之一个门高
SMOKE = (256, 192)              # 看烟时整幅图缩成多大
CELLS = (32, 24)                # 分成几格


# ---------- 对准 ----------
def outline(solids, eye, step=0.3):
    """
        几个长方体从 eye 看得到的边，切成一小段一小段。返回 (每一小段的中点 (n, 3), 方向 (n, 3), 是第几条边 (n,))
        ---一条边两边的面只要有一面朝着 eye，这条边就看得到；被别的长方体挡住的那几小段去掉
    """
    eye = np.asarray(eye, float)
    centers, halves = np.array([s[0] for s in solids], float).reshape(-1, 3), 0.5 * np.array([s[1] for s in solids], float).reshape(-1, 3)
    points, along, which, own, count = [], [], [], [], 0
    for i, (c, h) in enumerate(zip(centers, halves)):
        for k in range(3):
            a, b = (k + 1) % 3, (k + 2) % 3
            for s in (-1.0, 1.0):
                for t in (-1.0, 1.0):
                    if (eye[a] - c[a]) * s <= h[a] and (eye[b] - c[b]) * t <= h[b]:
                        continue
                    n = max(2, int(round(2.0 * h[k] / step)))
                    p, d = np.repeat(c[None], n, 0), np.zeros((n, 3))
                    p[:, k] += (2.0 * (np.arange(n) + 0.5) / n - 1.0) * h[k]
                    p[:, a] += s * h[a]
                    p[:, b] += t * h[b]
                    d[:, k] = 1.0
                    points.append(p)
                    along.append(d)
                    which += [count] * n
                    own += [i] * n
                    count += 1
    if not points:
        return np.zeros((0, 3)), np.zeros((0, 3)), np.zeros(0, int)
    points, along, which, own = np.concatenate(points), np.concatenate(along), np.array(which), np.array(own)
    # 视线穿过哪些长方体
    d = points - eye
    d = np.where(np.abs(d) < 1e-9, 1e-9, d)[:, None]
    p, q = (centers - halves - eye)[None] / d, (centers + halves - eye)[None] / d
    into, out = np.maximum(np.minimum(p, q).max(2), 0.0), np.minimum(np.maximum(p, q).min(2), 1.0)
    through = into < out - 1e-6
    through[np.arange(len(points)), own] = False
    keep = ~through.any(1)
    return points[keep], along[keep], which[keep]


def on_image(camera, points, along):
    """小段在图上的位置，和它在图上的法线方向"""
    uv, depth = camera.project(points)
    ahead, _ = camera.project(points + 0.05 * along)
    d = ahead - uv
    long = np.linalg.norm(d, axis=1, keepdims=True)
    return uv, depth, np.stack([-d[:, 1], d[:, 0]], 1) / np.maximum(long, 1e-6)


# 定位、姿态一般差多少：位置 m，绕三个轴 rad。朝向差得最多
USUAL = np.array([0.25, 0.25, 0.25, 0.017, 0.017, 0.045])


def changed(camera, x):
    """x 是 (往东、往北、往上挪几米, 绕东、北、上三个轴转几 rad)"""
    out = copy.copy(camera)
    out.t = camera.t + np.asarray(x[:3], float)
    out.r = cv2.Rodrigues(np.asarray(x[3:], float).reshape(3, 1))[0] @ camera.r
    return out


def moved(camera, better):
    """从 camera 改到 better 挪了多少、转了多少，和 changed 的 x 一样"""
    return np.concatenate([better.t - camera.t, cv2.Rodrigues(better.r @ camera.r.T)[0].reshape(3)])


def align(image, camera, solids, reach=0.9, guess=None):
    """
        定位、姿态会差一点，拿舱的边来改正。返回 (改正以后的相机, 对得有多好 0 到 1)
        ---guess 是上一张图改了多少：停着拍的几张差得都一样，先照着改，对得上就不用从头找
        ---先当成画面整个挪了一点，粗找几个差不多的位置：门缝、路上的线会碰巧对上几条边，所以不止一个
        ---每个位置再细调：一小段一小段地往两边找最近的边，解出相机该挪多少、转多少，来回几次
        ---最后看哪一个位置上每条边都落在实处。碰巧对上的，总有一两条边是空的
    """
    points, along, which = outline(solids, camera.t)
    uv, depth = camera.project(points)
    near = (depth > 1.0) & (uv[:, 0] > -60) & (uv[:, 1] > -60) & (uv[:, 0] < camera.width + 60) & (uv[:, 1] < camera.height + 60)
    points, along, which = points[near], along[near], which[near]
    if len(points) < 12:
        return camera, 0.0
    gray = cv2.GaussianBlur(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), (0, 0), 1.0).astype(np.float32)
    slopes = cv2.Scharr(gray, cv2.CV_32F, 1, 0) / 32.0, cv2.Scharr(gray, cv2.CV_32F, 0, 1) / 32.0
    best, score = camera, 0.0

    def attempt(x):
        x = fine(slopes, camera, x, points, along)
        if x is None:
            return camera, 0.0
        now = changed(camera, x)
        return now, support(slopes, now, points, along, which) - 0.008 * float(((x / USUAL) ** 2).sum())        # 差不多好的，挑改得少的
    if guess is not None:
        best, score = attempt(guess)
        if score > 0.8:
            return best, score
    for nearer, side in ((0.0, 0.0), (0.35, 0.0), (-0.35, 0.0), (0.0, 0.4), (0.0, -0.4)):      # 对得不够好的话，再从往前、往后、往两边挪一点的地方开始
        start = nearer * camera.r[:, 2] + side * camera.r[:, 0]
        for du, dv in shifts(gray, changed(camera, np.concatenate([start, np.zeros(3)])), points, along, which, reach):
            now, fit = attempt(np.concatenate([start, camera.r @ [dv / camera.fy, -du / camera.fx, 0.0]]))
            if fit > score:
                best, score = now, fit
        if score > 0.88:
            break
    return best, score


def sweep(slopes, camera, points, along, far):
    """每一小段往两边 far 像素以内，颜色变得多快。返回 (往法线方向走几个像素, 有多快 (n, 几步), 在不在画面里, 法线)"""
    uv, depth, normal = on_image(camera, points, along)
    inside = (depth > 1.0) & (uv[:, 0] > 3) & (uv[:, 1] > 3) & (uv[:, 0] < camera.width - 4) & (uv[:, 1] < camera.height - 4)
    s = np.arange(-far, far + 0.5, 0.5, np.float32)
    x, y = (uv[:, :1] + s * normal[:, :1]).astype(np.float32), (uv[:, 1:] + s * normal[:, 1:]).astype(np.float32)
    gx, gy = [cv2.remap(k, x, y, cv2.INTER_LINEAR) for k in slopes]
    return s, np.abs(gx * normal[:, :1] + gy * normal[:, 1:]), inside, normal


def fine(slopes, camera, x, points, along):
    """从差不多的位置 x 开始细调，返回调好的 x；对不上几处就返回 None"""
    for far in (12.0, 10.0, 8.0, 6.0, 5.0, 4.0, 3.0):
        now = changed(camera, x)
        s, edge, inside, normal = sweep(slopes, now, points, along, far)
        best = np.argmax(np.minimum(edge, 12.0) * (1.0 - 0.45 * np.abs(s) / far), 1)
        off, strong = s[best], edge[np.arange(len(best)), best]
        good = inside & (strong > 1.5)
        if good.sum() < 10:
            return None
        # 相机挪一点、转一点，每个点在图上沿法线走多少
        d = points - now.t
        q = d @ now.r
        z = np.maximum(q[:, 2], 0.5)
        pull = (camera.fx * normal[:, :1] * np.stack([1.0 / z, 0.0 * z, -q[:, 0] / z ** 2], 1) + camera.fy * normal[:, 1:] * np.stack([0.0 * z, 1.0 / z, -q[:, 1] / z ** 2], 1)) @ now.r.T
        j = np.hstack([-pull, np.cross(pull, d)])
        w = np.where(good, np.minimum(strong, 8.0) / 8.0, 0.0) / 4.0            # 一处的误差大约 2 个像素
        w = w * min(1.0, 60.0 / float(good.sum()))                              # 挨着的小段一起错，不能当成那么多个独立的
        step = np.zeros(6)
        for _ in range(4):
            k = w / (1.0 + ((off - j @ step) / 2.0) ** 2)                       # 差得远的多半找错了边，少听它的
            step = np.linalg.solve(j.T @ (k[:, None] * j) + np.diag(1.0 / USUAL ** 2), j.T @ (k * off) - x / USUAL ** 2)
        x = x + step
    return x


def support(slopes, camera, points, along, which):
    """每条边有多大一部分落在实处。一半看平均，一半看最差的三分之一"""
    _, edge, inside, _ = sweep(slopes, camera, points, along, 1.5)
    hit = np.clip(edge.max(1) / 5.0, 0.0, 1.0)
    each = np.sort([hit[(which == k) & inside].mean() for k in np.unique(which) if ((which == k) & inside).sum() >= 3])
    if len(each) < 4:
        return 0.0
    return 0.5 * float(each.mean()) + 0.5 * float(each[:max(1, len(each) // 3)].mean())


def shifts(gray, camera, points, along, which, reach, most=8):
    """当成画面整个挪了一点，最像的几个：[(往右几个像素, 往下几个像素)]"""
    uv, depth, normal = on_image(camera, points, along)
    span, scale = max(reach / float(np.median(depth)), 0.055) * camera.fx, 0.5       # 离得远时，差的主要是朝向
    small = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    h, w = small.shape
    gx, gy = cv2.Scharr(small, cv2.CV_32F, 1, 0).reshape(-1) / 32.0, cv2.Scharr(small, cv2.CV_32F, 0, 1).reshape(-1) / 32.0
    n = int(math.ceil(span * scale))
    y, x = [k.reshape(1, -1) for k in np.mgrid[-n:n + 1, -n:n + 1]]
    u, v = np.round(uv[:, :1] * scale - 0.25).astype(int) + x, np.round(uv[:, 1:] * scale - 0.25).astype(int) + y
    ok = (u >= 1) & (v >= 1) & (u < w - 1) & (v < h - 1)
    at = np.clip(v, 0, h - 1) * w + np.clip(u, 0, w - 1)
    edge = np.minimum(np.abs(gx[at] * normal[:, :1] + gy[at] * normal[:, 1:]), 12.0) * ok       # 特别亮的边也只算这么多
    total, count = np.zeros(x.size, np.float32), np.zeros(x.size, np.float32)
    lines = np.unique(which)
    for k in lines:                                             # 每条边各算各的平均再加起来
        mine = which == k
        seen = ok[mine].sum(0)
        some = seen >= max(2, 0.3 * mine.sum())
        total += np.where(some, edge[mine].sum(0) / np.maximum(seen, 1), 0.0)
        count += some
    apart = cv2.GaussianBlur((total / np.maximum(count, 0.7 * count.max() + 1e-3)).reshape(2 * n + 1, -1), (3, 3), 0)
    score = (apart * (1.0 - 0.22 * np.hypot(x, y).reshape(apart.shape) / max(1.0, 1.42 * n))).astype(np.float32)     # 差不多像的，挑挪得少的
    out = [(0.0, 0.0)]
    for _ in range(most):
        r, c = np.unravel_index(int(np.argmax(score)), score.shape)
        out.append((float(c - n) / scale, float(r - n) / scale))
        cv2.circle(score, (int(c), int(r)), 4, 0.0, -1)         # 挨着的不要
    return out


def follow(camera, old, new):
    """和 old 装在一起的另一个相机，跟着 old 改成 new 那样改"""
    out, r = copy.copy(camera), new.r @ old.r.T
    out.t, out.r = new.t + r @ (camera.t - old.t), r @ camera.r
    return out


# ---------- 测温 ----------
def shrunk(face, by):
    """四个角往里缩 by m"""
    f = np.asarray(face, float)
    a, b = f[1] - f[0], f[3] - f[0]
    la, lb = float(np.linalg.norm(a)), float(np.linalg.norm(b))
    x, y = min(0.4, by / la), min(0.4, by / lb)
    return np.array([f[0] + x * a + y * b, f[1] - x * a + y * b, f[2] - x * a - y * b, f[3] + x * a - y * b])


def part_heat(celsius, camera, faces, shrink, holes=(), usual=False):
    """
        一块地方多热。faces 是朝着相机的几个面，holes 是要扣掉的框（人站在前面）
        ---返回 (温度, 在图上哪里, 几个面在图上的形状)，拍到的不到六成就是 None。usual 是要平常的温度（取靠上的那一半），不写就是最热的
    """
    h, w = celsius.shape
    mask, shapes, whole = np.zeros((h, w), np.uint8), [], 0.0
    for f in faces:
        uv, depth = camera.project(shrunk(f, shrink))
        if (depth < 0.5).any():
            return None
        shape = np.round(uv).astype(np.int32)
        whole += abs(float(cv2.contourArea(uv.astype(np.float32))))
        cv2.fillConvexPoly(mask, np.clip(shape, -4000, 4000), 1)
        shapes.append(shape)
    if whole < 30.0 or mask.sum() < 0.6 * whole:
        return None
    for x0, y0, x1, y1 in holes:
        mask[max(0, int(y0)):max(0, int(y1) + 1), max(0, int(x0)):max(0, int(x1) + 1)] = 0
    if mask.sum() < 25:
        return None
    if usual:
        return float(np.percentile(celsius[mask > 0], 75)), None, shapes
    only = np.where(mask > 0, celsius, -300.0).astype(np.float32)
    value, spot = hottest(only, (0, 0, w, h), max(4, int(0.004 * mask.sum())))
    return value, spot, shapes


def judge_part(kind, hot, others, ambient, rules):
    """和别的舱同一块地方比。返回 (等级, 说明)。电池舱有很多个，至少要有两个能比；一体舱没有几台，有一台也行"""
    if len(others) < (2 if kind in ('skin', 'cooling') else 1):
        return UNKNOWN, f'{hot:.1f} 度，没有别的可以比'
    normal = float(np.median(others))
    if kind == 'cooling':
        r = rules['cooling']
        if normal - ambient >= r['running'] and hot - ambient < r['stopped'] * (normal - ambient):
            return SERIOUS, f'{hot:.1f} 度，和环境差不多，别的机组 {normal:.1f} 度：没有在散热'
        if hot - normal >= r['hot']:
            return NOTICE, f'{hot:.1f} 度，比别的机组热 {hot - normal:.1f} K'
        return NORMAL, f'{hot:.1f} 度，在散热'
    level, _, text = judge_surface(hot, others, float('nan'), rules['skin' if kind == 'skin' else 'skid'])
    return level, text


# ---------- 舱门 ----------
def door_face(center, yaw, width, height):
    """门的四个角。站在外面看，左上、右上、右下、左下"""
    c, along = np.asarray(center, float), np.array([-math.sin(yaw), math.cos(yaw), 0.0])
    return np.array([c + s * 0.5 * width * along + [0.0, 0.0, h * 0.5 * height] for s, h in ((-1, 1), (1, 1), (1, -1), (-1, -1))])


def door_patch(image, camera, center, yaw, width, height):
    """把一扇门拉正，从外面看。看不到、太斜的返回 None"""
    uv, depth = camera.project(door_face(center, yaw, 1.5 * width, 1.25 * height))
    if (depth < 0.6).any():
        return None
    inner = 0.75 * uv + 0.25 * uv.mean(0)
    if (inner < 1.0).any() or (inner[:, 0] > camera.width - 2).any() or (inner[:, 1] > camera.height - 2).any():
        return None
    w, h = 2 * DOOR[0], 2 * DOOR[1]
    m = cv2.getPerspectiveTransform(np.array([[0, 0], [w, 0], [w, h], [0, h]], np.float32) - 0.5, uv.astype(np.float32) - 0.5)
    flat = cv2.warpPerspective(image, m, (w, h), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_REPLICATE)
    return cv2.resize(flat, DOOR, interpolation=cv2.INTER_AREA)


def judge_doors(chances, rules):
    """一面上的几扇门。chances 从西往东是每扇开着的把握，没有看到的是负数。返回 (等级, 一句话, 哪几扇没看清)"""
    opened = [k for k, c in enumerate(chances, 1) if c > rules['open']]
    unsure = [k for k, c in enumerate(chances, 1) if k not in opened and not 0.0 <= c < rules['shut']]
    number = lambda which: '、'.join(str(k) for k in which)
    if opened:
        return NOTICE, f'从西往东第 {number(opened)} 扇没有关好', unsure
    return (UNKNOWN, f'第 {number(unsure)} 扇没有看清', unsure) if unsure else (NORMAL, f'{len(chances)} 扇门都关着', unsure)


class DoorNet:
    def __init__(self, path):
        self.net = cv2.dnn.readNetFromONNX(path)

    @staticmethod
    def blob(patches):
        return cv2.dnn.blobFromImages(patches, 1.0 / 63.75, mean=(127.5, 127.5, 127.5))

    def __call__(self, patches):
        """每张小图上的门开着的把握"""
        self.net.setInput(self.blob(patches))
        return sigmoid(self.net.forward().reshape(-1))


def sigmoid(x):
    return 1.0 / (1.0 + np.exp(-np.clip(x, -30.0, 30.0)))


# ---------- 冒烟 ----------
class SmokeNet:
    def __init__(self, path):
        self.net = cv2.dnn.readNetFromONNX(path)

    @staticmethod
    def blob(image):
        return cv2.dnn.blobFromImage(cv2.resize(image, SMOKE, interpolation=cv2.INTER_AREA), 1.0 / 63.75, mean=(127.5, 127.5, 127.5))

    def __call__(self, image):
        """每一格有烟的把握 (24, 32)"""
        self.net.setInput(self.blob(image))
        return sigmoid(self.net.forward().reshape(CELLS[1], CELLS[0]))


def find_smoke(chance, camera, rules, top=9.0):
    """
        从每一格的把握里挑出烟：连成一片、够大、够有把握的。返回 (哪几格是烟, 把握)
        ---只看离地 top m 以下的地方，天上的云不算
    """
    low = below(camera, top)
    mask = ((chance > rules['chance']) & low).astype(np.uint8)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    keep, sure = np.zeros(mask.shape, bool), 0.0
    for k in range(1, count):
        part = labels == k
        mean = float(chance[part].mean())
        if stats[k, cv2.CC_STAT_AREA] >= rules['cells'] and mean >= rules['sure']:
            keep |= part
            sure = max(sure, mean)
    return keep, sure


def covered(mask, camera, shapes, fine=4):
    """几块板子（每块四个角 [(x, y, z)]）在图上有几成被烟挡着。mask 是哪几格是烟"""
    k, part = fine * CELLS[0] / camera.width, np.zeros((CELLS[1] * fine, CELLS[0] * fine), np.uint8)
    for shape in shapes:
        uv, depth = camera.project(shape)
        if (depth > 0.5).all():
            cv2.fillConvexPoly(part, np.round(np.clip(uv * k, -4000, 4000)).astype(np.int32), 1)
    smoke = cv2.resize(mask.astype(np.uint8), (part.shape[1], part.shape[0]), interpolation=cv2.INTER_NEAREST)
    return float(smoke[part > 0].mean()) if part.any() else 0.0


def below(camera, top, far=60.0):
    """每一格的视线在 far m 以内会不会落到 top m 以下"""
    k = np.array([[camera.ray((u + 0.5) * camera.width / CELLS[0], (v + 0.5) * camera.height / CELLS[1])[2] for u in range(CELLS[0])] for v in range(CELLS[1])])
    return camera.t[2] + far * k < top


def plume(camera, root, toward, climb, reach, fine=4):
    """
        从 root 冒出来的烟，在图上大概占哪些格子 (行, 列)，0 到 1
        ---往下风侧飘，越飘越高、越散：飘出去 s 米时升高 climb * s^(2/3) 米（Briggs 的公式），半径 0.45 + 0.2 s 米
    """
    s = np.linspace(0.2, reach, 9)
    line = np.stack([root[0] + s * math.cos(toward), root[1] + s * math.sin(toward), root[2] + climb * s ** (2.0 / 3.0)], 1)
    uv, depth = camera.project(line)
    k, out = 8.0 * fine * CELLS[0] / camera.width, np.zeros((CELLS[1] * fine, CELLS[0] * fine), np.uint8)       # 画圆时坐标可以精确到 1/8 格
    dots = [(int(round(u * k)), int(round(v * k)), max(1, int(round(r * camera.fx / d * k)))) for (u, v), d, r in zip(uv, depth, 0.45 + 0.2 * s) if d > 1.0 and abs(u) < 4000 and abs(v) < 4000]
    for (a, b, r), (c, d, q) in zip(dots, dots[1:]):
        cv2.line(out, (a, b), (c, d), 1, max(1, int(round((r + q) / 8.0))), cv2.LINE_8, 3)
    for a, b, r in dots:
        cv2.circle(out, (a, b), r, 1, -1, cv2.LINE_8, 3)
    return cv2.resize(out.astype(np.float32), CELLS, interpolation=cv2.INTER_AREA)


def source(mask, camera, roofs, toward=None):
    """
        图上的烟像是从哪个舱冒出来的。roofs 是 {舱: 舱顶中间 (x, y, z)}，toward 是风往哪边吹 rad，不知道就写 None
        ---照着风向，给每个舱画出“要是它在冒烟，烟该在图上哪里”，和看到的比：两块重合的部分占合起来的几成
        ---只看烟盖住了谁不行：烟往下风侧飘，常常把后面那个舱盖得更多
        ---返回 {舱: 有多像 0 到 1}
    """
    low, out = below(camera, 9.0), {}
    for k, (x, y, z) in roofs.items():
        best = 0.0
        for way in ([toward] if toward is not None and math.isfinite(toward) else np.linspace(0.0, 2.0 * math.pi, 8, endpoint=False)):
            for climb in (0.9, 1.7, 2.8):               # 烟升得快不快、看得到多长、从舱顶哪一段冒出来，都不知道，几种都试
                for reach in (5.0, 10.0, 16.0):
                    for along in (-2.0, 0.0, 2.0):
                        shape = plume(camera, (x + along, y, z), way, climb, reach) * low
                        both, either = float(np.minimum(shape, mask).sum()), float(np.maximum(shape, mask).sum())
                        best = max(best, both / either if either > 0.0 else 0.0)
        out[k] = best
    return out


def draw_smoke(image, mask, sure):
    """把看出来是烟的格子描出来，给人核对"""
    out = image.copy()
    big = cv2.resize(mask.astype(np.uint8), (image.shape[1], image.shape[0]), interpolation=cv2.INTER_NEAREST)
    shapes, _ = cv2.findContours(big, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cv2.drawContours(out, shapes, -1, (0, 0, 255), 2)
    if shapes:
        x, y, _, _ = cv2.boundingRect(np.concatenate(shapes))
        cv2.putText(out, f'smoke {sure:.2f}', (x + 4, max(16, y - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2, cv2.LINE_AA)
    return out


# ---------- 盯着看 ----------
def trend(times, values):
    """每分钟升多少度：看过的几次拟合一条直线；不到三次、不到 10 秒就是 NaN"""
    t, v = np.asarray(times, float), np.asarray(values, float)
    ok = np.isfinite(v)
    t, v = t[ok], v[ok]
    if len(t) < 3 or np.ptp(t) < 10.0:
        return float('nan')
    return float(np.polyfit((t - t.mean()) / 60.0, v, 1)[0])
