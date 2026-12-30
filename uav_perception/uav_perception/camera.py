import math

import numpy as np


"""
    相机：已知相机在哪里、朝哪边，设备在 map 里的位置就能换算成图上的位置，识别时只看那一小块
"""

# 相机朝前（x 前、y 左、z 上）和图像坐标（x 右、y 下、z 前）之间的换算
OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


def rotation(q):
    """四元数 (w, x, y, z) -> 旋转矩阵"""
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def yaw_rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def pitch_rotation(pitch):
    """低头 pitch rad，往下为正"""
    c, s = math.cos(pitch), math.sin(pitch)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


class Camera:
    """内参，加上拍照那一刻的位姿。mount 是相机在机体系里的位置"""

    def __init__(self, width, height, fx, fy, cx, cy, mount=(0.0, 0.0, 0.0)):
        self.width, self.height = int(width), int(height)
        self.fx, self.fy, self.cx, self.cy = fx, fy, cx, cy
        self.mount = np.asarray(mount, float)
        self.r = np.eye(3)
        self.t = np.zeros(3)

    @classmethod
    def from_fov(cls, width, height, fov, mount=(0.0, 0.0, 0.0)):
        f = 0.5 * width / math.tan(0.5 * fov)
        return cls(width, height, f, f, 0.5 * width, 0.5 * height, mount)

    def place(self, position, body_rotation, pitch=0.0):
        """机体在 map 里的位姿 -> 相机的位姿。pitch 是云台相对机身往下转了多少，转轴正好过镜头，位置不变"""
        self.t = np.asarray(position, float) + body_rotation @ self.mount
        self.r = body_rotation @ pitch_rotation(pitch) @ OPTICAL if pitch else body_rotation @ OPTICAL
        return self

    def project(self, points):
        """map 里的点 -> 像素 (n, 2) 和离相机的距离。在相机后面的，距离是负的"""
        local = (np.atleast_2d(np.asarray(points, float)) - self.t) @ self.r
        depth = local[:, 2]
        safe = np.where(np.abs(depth) < 1e-6, 1e-6, depth)
        return np.stack([self.cx + self.fx * local[:, 0] / safe, self.cy + self.fy * local[:, 1] / safe], 1), depth

    def ray(self, u, v):
        """像素 -> map 里的方向"""
        d = self.r @ np.array([(u - self.cx) / self.fx, (v - self.cy) / self.fy, 1.0])
        return d / np.linalg.norm(d)

    def sees(self, point, margin=0.0):
        uv, depth = self.project([point])
        u, v = uv[0]
        return depth[0] > 0.0 and margin <= u < self.width - margin and margin <= v < self.height - margin
