import cv2
import numpy as np


"""
    测温：红外图是 16 位的，每一级 0.01 K
    ---只看设备所在的那一小块，取最热的几个像素，不会被一个坏点带偏
    ---热不热要和别的相、别的柜子比，判据在 config/thermal.yaml，来源写在里面
"""

NORMAL, NOTICE, SERIOUS, CRITICAL, UNKNOWN = range(5)       # 和 InspectionResult 里的 level 一样
LEVEL_TITLES = ['正常', '一般异常', '严重异常', '危险异常', '没看清']


def to_celsius(image):
    """16 位红外图 -> 度"""
    return image.astype(np.float32) * 0.01 - 273.15


def outline(points, width, height, margin=0.0):
    """图上几个点的外接矩形，往外放 margin 个像素，剪到图里面。全在外面就返回 None"""
    x0, y0 = np.floor(np.min(points, axis=0) - margin).astype(int)
    x1, y1 = np.ceil(np.max(points, axis=0) + margin).astype(int) + 1
    x0, y0, x1, y1 = max(0, x0), max(0, y0), min(width, x1), min(height, y1)
    return (x0, y0, x1, y1) if x1 - x0 >= 2 and y1 - y0 >= 2 else None


def hottest(celsius, area, pixels=4):
    """这一块里最热的 pixels 个像素的中位数，和最热的地方在图上哪里"""
    x0, y0, x1, y1 = area
    part = celsius[y0:y1, x0:x1]
    flat = np.sort(part, axis=None)
    value = float(np.median(flat[-min(pixels, flat.size):]))
    v, u = np.unravel_index(int(np.argmax(cv2.blur(part, (3, 3)))), part.shape)
    return value, (x0 + int(u), y0 + int(v))


def judge_clamp(hot, others, ambient, rules):
    """
        线夹热不热。hot 是这一相，others 是别的相，返回 (等级, 相对温差 δ, 说明)
        ---别的相取中位数，有两相一起热也不容易被带偏
        ---比环境热不少，又没有别的相可以比，就是“没看清”，要人去看
    """
    normal = float(np.median(others)) if len(others) else None
    rise = hot - ambient
    if rise < rules['min_rise']:
        return NORMAL, 0.0, f'{hot:.1f} 度，温升 {max(0.0, rise):.1f} K'
    ratio = max(0.0, (hot - normal) / rise) if normal is not None else 0.0
    level = NORMAL
    if hot > rules['critical'] or (ratio >= rules['critical_ratio'] and hot > rules['critical_ratio_above']):
        level = CRITICAL
    elif hot >= rules['serious'] or ratio >= rules['serious_ratio']:
        level = SERIOUS
    elif ratio >= rules['notice_ratio']:
        level = NOTICE
    text = f'{hot:.1f} 度，环境 {ambient:.1f} 度'
    if normal is not None:
        return level, ratio, text + f'，别的相 {normal:.1f} 度，相对温差 {100.0 * ratio:.0f}%'
    return (UNKNOWN if level == NORMAL else level), ratio, text + '，没有别的相可以比'


def judge_surface(hot, others, around, rules):
    """柜面热不热：和同类的比，没有同类就和它自己别的地方（around）比。返回 (等级, 高多少, 说明)"""
    normal = float(np.median(others)) if len(others) else (around if np.isfinite(around) else hot)
    over = hot - normal
    level = NORMAL
    for name, value in (('critical', CRITICAL), ('serious', SERIOUS), ('notice', NOTICE)):
        if over >= rules[name]:
            level = value
            break
    return level, over, f'最热 {hot:.1f} 度，比{"同类的" if len(others) else "旁边"}高 {max(0.0, over):.1f} K'
