import math
import zlib

import numpy as np

"""
    拍来的图能不能用
    ---镜头盖没有摘、相机断线、图卡住不动、热像仪没有数据，镜头上一层水汽、大雾：这样的图里什么问题都看不到，照着看会把坏的设备也说成正常
    ---所以先查图，不能用的当成没有拍到，写明为什么
"""

DARK = 25.0         # 最亮的地方还不到这么亮（0 到 255），就是黑的
PLAIN = 12.0        # 最亮和最暗差不到这么多，就是一个颜色
FAINT = 22.0        # 差不到这么多，就是灰蒙蒙一片。七个场景里广角拍的，正常的最少差 36
BLANK = 2.0         # 长焦只看得到一小块，对着白墙、天空拍的也算正常，所以只查是不是一点噪声都没有
WALL = 60.0         # 仿真里的墙一点噪声都没有。长焦这么多秒以内还拍到过别的东西，这一张又不是蓝屏、绿屏，就当成正对着一面墙


class Checker:
    def __init__(self):
        self.last = {}          # 相机 -> (时间, 校验码)，看图是不是一直不变
        self.good = {}          # 相机 -> 最近一次拍到东西的时间
        self.contrast = math.inf        # 能用的图里最平淡的一张，最亮和最暗差多少。写在日志里，一次比一次小就该擦镜头了

    def fault(self, name, stamp, color, celsius=None):
        """能用返回空的，不能用返回为什么。真的相机总有噪声，不会有两张一个字节都不差"""
        old = self.last.get(name)
        self.last[name] = stamp, zlib.crc32(color)
        low, high = np.percentile(color[::6, ::6].mean(axis=2), (1, 99))
        if high < DARK:
            return '可见光的图是黑的'
        if name == 'zoom' and high - low < BLANK and stamp - self.good.get(name, -math.inf) < WALL and np.ptp(color[::6, ::6].mean(axis=(0, 1))) < 80.0:
            return ''
        if high - low < (BLANK if name == 'zoom' else PLAIN):
            return '可见光的图只有一个颜色'
        if high - low < FAINT and name != 'zoom':
            return '可见光的图灰蒙蒙的，看不出东西，可能起雾了或者镜头脏了'
        if old is not None and stamp > old[0] and self.last[name][1] == old[1]:
            return '可见光的图一直不变'
        if celsius is not None:
            middle = float(np.median(celsius[::4, ::4]))
            if not -60.0 < middle < 200.0:
                return f'热像仪的数不对，中间值是 {middle:.0f} 度'
        self.good[name] = stamp
        self.contrast = min(self.contrast, float(high - low))
        return ''
