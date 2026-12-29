import cv2
import numpy as np

from uav_landing.markers import CABINET_FIRST
from uav_sites.panels import PANELS


"""
    看柜面：先认标识牌，知道是哪一台、柜面在图上的哪里，再到固定的位置看指示灯亮不亮、旋钮指哪边
    ---不用训练，换了柜子只要在 uav_sites/panels.py 里写上灯和旋钮的位置
"""


class LabelFinder:
    """认 tag36h11 标识牌。OpenCV 4.6 和 4.7 以后的接口不一样，这里都支持"""

    def __init__(self):
        aruco = cv2.aruco
        if hasattr(aruco, 'getPredefinedDictionary'):
            self.dictionary = aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h11)
        else:
            self.dictionary = aruco.Dictionary_get(aruco.DICT_APRILTAG_36h11)
        parameters = aruco.DetectorParameters() if hasattr(aruco, 'ArucoDetector') else aruco.DetectorParameters_create()
        parameters.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
        parameters.cornerRefinementWinSize = 3
        parameters.minMarkerPerimeterRate = 0.02
        self.detector = aruco.ArucoDetector(self.dictionary, parameters) if hasattr(aruco, 'ArucoDetector') else None
        self.parameters = parameters

    def find(self, gray):
        """返回 {编号: 四个角}。角的顺序：站在前面看，左上、右上、右下、左下"""
        if self.detector is not None:
            corners, ids, _ = self.detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self.parameters)
        out = {}
        for c, i in zip(corners, ids.ravel() if ids is not None else []):
            c = c.reshape(4, 2)
            # 四个角是顺时针的，但从哪个角数起，各版本不一样。无人机不会倒着飞，最靠左上的就是第一个
            out[int(i)] = np.roll(c, -int(np.argmin(c.sum(1))), axis=0)
        return out


class PanelReader:
    """读一台柜子的指示灯和旋钮"""

    def __init__(self):
        self.labels = LabelFinder()

    def find(self, image):
        """图里有哪几台柜子：{标识牌编号（从 1 数）: 四个角}"""
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        # 标识牌在图上只有三四十个像素宽，放大一倍再找，角更准
        big = cv2.resize(gray, None, fx=2.0, fy=2.0, interpolation=cv2.INTER_CUBIC)
        return {i - CABINET_FIRST: (c + 0.5) / 2.0 - 0.5 for i, c in self.labels.find(big).items() if i > CABINET_FIRST}

    @staticmethod
    def flatten(image, corners, panel, density=200):
        """按标识牌把柜面拉正，返回 (图, 每米多少像素, 左边 x, 上边 z)。只要灯和旋钮那一块"""
        half = 0.5 * panel.label_size * 0.8         # 黑边框是整个标识牌的 0.8
        x, z = panel.label
        world = np.float32([[x - half, z + half], [x + half, z + half], [x + half, z - half], [x - half, z - half]])
        left, top = -0.4, 2.1
        target = np.float32([[(p[0] - left) * density, (top - p[1]) * density] for p in world])
        h = cv2.getPerspectiveTransform(np.float32(corners), target)
        size = (int(0.8 * density), int(1.0 * density))
        return cv2.warpPerspective(image, h, size, flags=cv2.INTER_LINEAR), density, left, top

    def read(self, image, corners, kind):
        """返回 (状态, 可信度)"""
        panel = PANELS[kind]
        flat, density, left, top = self.flatten(image, corners, panel)
        state, sure = {}, []
        hsv = cv2.cvtColor(flat, cv2.COLOR_BGR2HSV).astype(float)
        body = float(np.median(hsv[..., 2]))        # 柜面本身有多亮，用来抵消光线的影响
        # 和柜面颜色不一样的地方：灯、旋钮
        other = np.abs(flat.astype(float) - np.median(flat.reshape(-1, 3), 0)).max(2) > 0.18 * max(60.0, body)
        for lamp in panel.lamps:
            u, v = self.settle(other, (lamp.x - left) * density, (top - lamp.z) * density, 0.5 * lamp.size * density)
            value, match = self.lamp(hsv, u, v, 0.5 * lamp.size * density, lamp.color)
            # 亮的灯比柜面亮，颜色也对得上；不亮的灯很暗
            score = value / max(40.0, body)
            state[lamp.name] = score > 0.85 and match
            sure.append(min(1.0, abs(score - 0.85) / 0.35))
        if panel.knob is not None:
            r = 0.5 * panel.knob.size * density
            u, v = self.settle(other, (panel.knob.x - left) * density, (top - panel.knob.z) * density, r)
            state['knob'], how = self.knob(flat, panel.knob, u, v, r)
            sure.append(how)
        return state, float(min(sure))

    @staticmethod
    def settle(other, u, v, r):
        """标识牌小，离它远的地方位置会差几厘米：在附近找和柜面颜色不一样的那一团，以它的中心为准"""
        for _ in range(3):
            reach = 1.6 * r
            x0, x1 = max(0, int(u - reach)), min(other.shape[1], int(u + reach) + 1)
            y0, y1 = max(0, int(v - reach)), min(other.shape[0], int(v + reach) + 1)
            ys, xs = np.nonzero(other[y0:y1, x0:x1])
            if xs.size < 0.4 * np.pi * r * r:
                break
            u, v = 0.5 * (x0 + xs.mean() + u), 0.5 * (y0 + ys.mean() + v)
        return u, v

    @staticmethod
    def lamp(hsv, u, v, r, color):
        """灯的亮度，和颜色对不对得上"""
        y, x = np.mgrid[0:hsv.shape[0], 0:hsv.shape[1]]
        inside = (x - u) ** 2 + (y - v) ** 2 < (0.85 * r) ** 2
        value = float(np.percentile(hsv[..., 2][inside], 70))
        hue = cv2.cvtColor(np.uint8([[color[::-1]]]), cv2.COLOR_BGR2HSV)[0, 0, 0]
        strong = inside & (hsv[..., 1] > 60)
        if not strong.any():
            return value, False
        gap = np.abs(hsv[..., 0][strong] - float(hue))
        return value, bool(np.median(np.minimum(gap, 180.0 - gap)) < 16.0)

    @staticmethod
    def knob(flat, knob, u, v, r):
        """旋钮的白色指针指向哪边：把各个方向上的亮度比一比"""
        gray = cv2.cvtColor(flat, cv2.COLOR_BGR2GRAY).astype(np.float32)
        angles = np.arange(-180, 180, 5)
        reach = np.linspace(0.3, 0.8, 8) * r
        a = np.radians(angles)[:, None]
        xs, ys = (u + reach * np.sin(a)).astype(np.float32), (v - reach * np.cos(a)).astype(np.float32)
        profile = cv2.remap(gray, xs, ys, cv2.INTER_LINEAR).mean(1)
        smooth = np.convolve(np.r_[profile[-2:], profile, profile[:2]], np.ones(5) / 5.0, 'valid')
        best = int(np.argmax(smooth))
        contrast = float(smooth[best] - np.median(smooth))
        name, gap = None, 1e9
        for place, angle in knob.places.items():
            d = abs((angles[best] - angle + 180.0) % 360.0 - 180.0)
            if d < gap:
                name, gap = place, d
        if contrast < 25.0 or gap > 25.0:
            return None, 0.0
        return name, float(min(1.0, contrast / 60.0) * (1.0 - gap / 50.0))

