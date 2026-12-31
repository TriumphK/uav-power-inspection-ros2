import zlib

import numpy as np

"""
    拍来的图能不能用
    ---镜头盖没有摘、相机断线、图卡住不动、热像仪没有数据：这样的图里什么问题都看不到，照着看会把坏的设备也说成正常
    ---所以先查图，不能用的当成没有拍到，写明为什么
"""


class Checker:
    def __init__(self):
        self.last = {}          # 相机 -> (时间, 校验码)，看图是不是一直不变

    def fault(self, name, stamp, color, celsius=None):
        """能用返回空的，不能用返回为什么。真的相机总有噪声，不会有两张一个字节都不差"""
        old = self.last.get(name)
        self.last[name] = stamp, zlib.crc32(color)
        low, high = np.percentile(color[::6, ::6].mean(axis=2), (1, 99))
        if high < 25.0:
            return '可见光的图是黑的'
        if high - low < 12.0:
            return '可见光的图只有一个颜色'
        if old is not None and stamp > old[0] and self.last[name][1] == old[1]:
            return '可见光的图一直不变'
        if celsius is not None:
            middle = float(np.median(celsius[::4, ::4]))
            if not -60.0 < middle < 200.0:
                return f'热像仪的数不对，中间值是 {middle:.0f} 度'
        return ''
