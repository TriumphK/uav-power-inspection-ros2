#!/usr/bin/env python3
import argparse

import cv2
import numpy as np

from uav_landing.markers import cabinet_label, pad_marker

"""
    生成可以打印的停机坪标识，或者柜子的标识牌
    ---ros2 run uav_landing make_pad.py --id 1 --size 1.0           停机坪 1，边长 1 m
    ---ros2 run uav_landing make_pad.py --cabinet 1 --size 0.12     1 号柜子的标识牌，边长 0.12 m
    ---打印时选“实际大小”，不要缩放。贴好以后量一下边长，和 uav_sites/config 里写的对上
"""


def main():
    parser = argparse.ArgumentParser(description='生成停机坪标识、柜子标识牌')
    parser.add_argument('--id', type=int, help='停机坪的编号，0 到 49 固定，50 到 63 会走')
    parser.add_argument('--cabinet', type=int, help='柜子标识牌的编号，从 1 开始')
    parser.add_argument('--size', type=float, default=1.0, help='边长 m，含白边')
    parser.add_argument('--dpi', type=int, default=100)
    parser.add_argument('--output', default='', help='存成哪个文件，默认 pad_编号.png')
    args = parser.parse_args()
    if (args.id is None) == (args.cabinet is None):
        parser.error('--id 和 --cabinet 选一个')

    pixels = int(args.size / 0.0254 * args.dpi)
    image = pad_marker(args.id, pixels) if args.id is not None else cabinet_label(args.cabinet, pixels)
    dpi = image.shape[0] / (args.size / 0.0254)
    text = f'pad {args.id}' if args.id is not None else f'cabinet {args.cabinet}'
    # 外面再留一圈白边，方便裁，下面写上编号、边长、哪边是前
    edge = image.shape[0] // 10
    page = np.full((image.shape[0] + 2 * edge, image.shape[1] + 2 * edge), 255, np.uint8)
    page[edge:-edge, edge:-edge] = image
    scale = edge / 60.0
    cv2.putText(page, f'{text}   {args.size:g} m   right side = forward', (edge, page.shape[0] - edge // 3),
                cv2.FONT_HERSHEY_SIMPLEX, scale * 0.8, 120, max(1, int(scale * 1.5)), cv2.LINE_AA)
    name = args.output or text.replace(' ', '_') + '.png'
    if not cv2.imwrite(name, page):
        raise SystemExit(f'写不了 {name}')
    # 把分辨率写进 PNG，打印软件才知道实际多大
    write_dpi(name, dpi)
    print(f'{name}：标识 {args.size:g} m，{image.shape[0]} 像素，{dpi:.1f} dpi')


def write_dpi(name, dpi):
    import struct
    import zlib
    if not name.lower().endswith('.png'):
        return
    with open(name, 'rb') as f:
        data = f.read()
    per_meter = int(round(dpi / 0.0254))
    body = b'pHYs' + struct.pack('>IIB', per_meter, per_meter, 1)
    chunk = struct.pack('>I', 9) + body + struct.pack('>I', zlib.crc32(body))
    end = 8 + 25        # 文件头 8 字节，IHDR 一共 25 字节
    with open(name, 'wb') as f:
        f.write(data[:end] + chunk + data[end:])


if __name__ == '__main__':
    main()
