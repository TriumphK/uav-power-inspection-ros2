import math

import cv2
import numpy as np

from uav_perception.thermal import CRITICAL, NORMAL, NOTICE, SERIOUS, UNKNOWN, hottest, judge_surface

"""
    看储能站：舱体外面测温、舱门关没关好、有没有冒烟
    ---无人机的位姿会差一点，先拿舱的几条边对准画面
    ---测温：每一块地方按它在图上的形状剪出来，取最热的几个像素，和别的舱同一块地方比
    ---舱门：按站点配置把每一扇门拉正成同样大小的小图，小网络看是开着还是关着
    ---冒烟：另一个小网络把整幅图分成 32 x 24 格，一格一格地看有没有烟。烟会飘到下风侧别的舱上面，所以盖住了好几个舱时，最上风的那个才是冒烟的
"""

DOOR = (64, 96)                 # 一扇门的小图：宽、高；门占中间，左右各多看四分之一个门宽，上下各多看八分之一个门高
SMOKE = (256, 192)              # 看烟时整幅图缩成多大
CELLS = (32, 24)                # 分成几格


# ---------- 对准 ----------
def outline(solids, eye):
    """几个长方体朝着 eye 的那几面的边：[(a, b)]"""
    out, eye = [], np.asarray(eye, float)
    for center, size in solids:
        c, h = np.asarray(center, float), 0.5 * np.asarray(size, float)
        open_ = [[(eye[k] - c[k]) * s > h[k] for s in (-1.0, 1.0)] for k in range(3)]       # 每一面朝不朝着 eye
        for k in range(3):
            i, j = (k + 1) % 3, (k + 2) % 3
            for a in (0, 1):
                for b in (0, 1):
                    if open_[i][a] or open_[j][b]:
                        p, q = np.zeros(3), np.zeros(3)
                        p[k], q[k] = -h[k], h[k]
                        p[i] = q[i] = (2 * a - 1) * h[i]
                        p[j] = q[j] = (2 * b - 1) * h[j]
                        out.append((c + p, c + q))
    return out


def align(image, camera, segments, reach=0.9):
    """
        挪一挪画面，让舱的边正好落在图上颜色变得最快的地方
        ---每条边各算各的平均再加起来：门缝、路上的线只能碰巧对上一两条，几条边一起对上的只有真的位置
        ---reach 是最多差多少 m。返回 (往右几个像素, 往下几个像素, 有多大把握)
    """
    ends, depth = camera.project([p for s in segments for p in s])
    if not len(segments) or (depth < 1.0).any():
        return 0.0, 0.0, 0.0
    ends, span = ends.reshape(-1, 2, 2), reach * camera.fx / float(depth.mean())
    gray = cv2.GaussianBlur(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), (0, 0), 1.0).astype(np.float32)
    du = dv = 0.0
    for scale, look in ((0.5, span), (1.0, 3.0)):               # 先缩小一半粗找，再细找
        picture = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA) if scale < 1.0 else gray
        h, w = picture.shape
        gx, gy = cv2.Scharr(picture, cv2.CV_32F, 1, 0) / 32.0, cv2.Scharr(picture, cv2.CV_32F, 0, 1) / 32.0
        n = int(math.ceil(look * scale))
        y, x = np.mgrid[-n:n + 1, -n:n + 1]
        total, count = np.zeros(x.shape, np.float32), np.zeros(x.shape, np.float32)
        for a, b in (ends + (du, dv)) * scale:
            d = b - a
            long = float(np.linalg.norm(d))
            if long < 8.0:
                continue
            m = max(6, int(long / 4.0))
            t = (np.arange(m) + 0.5) / m
            u, v = a[0] + t * d[0], a[1] + t * d[1]
            side = np.array([-d[1], d[0]]) / long
            cu, cv = np.round(u).astype(int)[:, None] + x.reshape(1, -1), np.round(v).astype(int)[:, None] + y.reshape(1, -1)
            ok = (cu >= 1) & (cv >= 1) & (cu < w - 1) & (cv < h - 1)
            k = np.clip(cv, 0, h - 1) * w + np.clip(cu, 0, w - 1)
            edge = np.minimum(np.abs(gx.reshape(-1)[k] * side[0] + gy.reshape(-1)[k] * side[1]), 14.0) * ok       # 特别亮的边也只算这么多
            seen = ok.sum(0)
            total += np.where(seen >= 0.5 * m, edge.sum(0) / np.maximum(seen, 1), 0.0).reshape(x.shape)
            count += (seen >= 0.5 * m).reshape(x.shape)
        if count.max() < 3:
            return 0.0, 0.0, 0.0
        apart = cv2.GaussianBlur(total / np.maximum(count, 0.7 * count.max()), (3, 3), 0)
        score = apart * (1.0 - 0.22 * np.hypot(x, y) / max(1.0, 1.42 * n))      # 差不多像的，挑挪得少的
        r, c = np.unravel_index(int(np.argmax(score)), score.shape)
        du, dv = du + (c - n) / scale, dv + (r - n) / scale
    return float(du), float(dv), float(np.clip(apart[r, c] / 14.0, 0.0, 1.0))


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
    """和别的舱同一块地方比。返回 (等级, 说明)"""
    if len(others) < 2:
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
def door_patch(image, camera, center, yaw, width, height):
    """把一扇门拉正，从外面看。看不到、太斜的返回 None"""
    c, along = np.asarray(center, float), np.array([-math.sin(yaw), math.cos(yaw), 0.0])
    half, tall = 0.75 * width, 0.625 * height
    corners = np.array([c + s * half * along + [0.0, 0.0, h * tall] for s, h in ((-1, 1), (1, 1), (1, -1), (-1, -1))])     # 站在外面看，左上、右上、右下、左下
    uv, depth = camera.project(corners)
    if (depth < 0.6).any():
        return None
    inner = 0.75 * uv + 0.25 * uv.mean(0)
    if (inner < 1.0).any() or (inner[:, 0] > camera.width - 2).any() or (inner[:, 1] > camera.height - 2).any():
        return None
    w, h = 2 * DOOR[0], 2 * DOOR[1]
    m = cv2.getPerspectiveTransform(np.array([[0, 0], [w, 0], [w, h], [0, h]], np.float32) - 0.5, uv.astype(np.float32) - 0.5)
    flat = cv2.warpPerspective(image, m, (w, h), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_REPLICATE)
    return cv2.resize(flat, DOOR, interpolation=cv2.INTER_AREA)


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


def below(camera, top, far=60.0):
    """每一格的视线在 far m 以内会不会落到 top m 以下"""
    k = np.array([[camera.ray((u + 0.5) * camera.width / CELLS[0], (v + 0.5) * camera.height / CELLS[1])[2] for u in range(CELLS[0])] for v in range(CELLS[1])])
    return camera.t[2] + far * k < top


def covered(mask, camera, solids, above=1.5):
    """这个舱连同它上面 above m，在图上有多大一部分是烟；不在画面里就是 0"""
    points = []
    for c, s in solids:
        for x in (-0.5, 0.5):
            for y in (-0.5, 0.5):
                points += [[c[0] + x * s[0], c[1] + y * s[1], c[2] - 0.5 * s[2]], [c[0] + x * s[0], c[1] + y * s[1], c[2] + 0.5 * s[2] + above]]
    uv, depth = camera.project(points)
    if (depth < 1.0).any():
        return 0.0
    k = np.array([CELLS[0] / camera.width, CELLS[1] / camera.height])
    shape = np.zeros(mask.shape, np.uint8)
    cv2.fillConvexPoly(shape, np.round(cv2.convexHull((uv * k).astype(np.float32)) - 0.5).astype(np.int32), 1)
    whole = float(cv2.contourArea(cv2.convexHull((uv * k).astype(np.float32))))
    if shape.sum() < 0.35 * whole or not shape.any():       # 大半在画面外面
        return 0.0
    return float((mask & (shape > 0)).sum()) / float(shape.sum())


def source(covers, places, toward=None):
    """
        哪个舱在冒烟。covers 是 {舱: 被烟盖住多大一部分}，places 是 {舱: (x, y)}，toward 是风往哪边吹 rad
        ---烟往下风侧飘，所以盖得差不多的几个里，最上风的那个是；不知道风向就挑盖得最多的
    """
    most = max(covers.values(), default=0.0)
    if most < 0.05:
        return None
    some = [k for k, v in covers.items() if v >= 0.45 * most]
    if toward is None or not math.isfinite(toward):
        return max(some, key=covers.get)
    return min(some, key=lambda k: places[k][0] * math.cos(toward) + places[k][1] * math.sin(toward))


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
