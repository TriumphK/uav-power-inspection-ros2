#!/usr/bin/env python3
import argparse
import math
import os
import time

import cv2
import numpy as np
import torch
import torch.nn.functional as F
from torch import nn
from torch.utils.data import DataLoader, IterableDataset, get_worker_info

from uav_perception.feeder import GRID, POINTS, SCALE, SIDE, STATES, WIRE_SIDE, WIRES, PoleNet, WireNet
from uav_perception.feeder_painter import IGNORE, heat, paint

"""
    训练台风后看馈线的两个小网络，导出成 ONNX
    ---要装 PyTorch：pip install torch --index-url https://download.pytorch.org/whl/cpu ，不用显卡，四核电脑每个大约一个半小时
    ---python3 scripts/train_feeder.py --net pole --output models/pole.onnx     # 杆子：歪、断、倒，杆根和杆梢在哪里
    ---python3 scripts/train_feeder.py --net wire --output models/wire.onnx     # 导线：还剩几根，有没有树、有没有挂东西
"""


def layer(a, b, k, stride=1, dilation=1):
    return nn.Sequential(nn.Conv2d(a, b, k, stride, dilation * (k // 2), dilation, bias=False), nn.BatchNorm2d(b), nn.ReLU(inplace=True))


class Pole(nn.Module):
    """先缩小看大概，再放大一倍找点；是哪一种情况，看整张图"""

    def __init__(self, c=(16, 32, 48, 64)):
        super().__init__()
        self.near = nn.Sequential(layer(3, c[0], 5, 2), layer(c[0], c[1], 3, 2), layer(c[1], c[1], 3))
        self.far = nn.Sequential(layer(c[1], c[2], 3, 2), layer(c[2], c[2], 3, 1, 2), layer(c[2], c[2], 3, 1, 4), layer(c[2], c[3], 3, 1, 6))
        self.small = layer(c[3], c[1], 1)
        self.mix = nn.Sequential(layer(2 * c[1], c[2], 3), layer(c[2], c[2], 3, 1, 2))
        self.heat = nn.Conv2d(c[2], len(POINTS), 1)
        self.state = nn.Sequential(nn.Linear(2 * c[3] + c[2], 64), nn.ReLU(inplace=True), nn.Linear(64, len(STATES)))
        nn.init.constant_(self.heat.bias, -4.0)

    def forward(self, x):
        near = self.near(x)
        far = self.far(near)
        mix = self.mix(torch.cat([near, F.interpolate(self.small(far), scale_factor=2, mode='nearest')], 1))
        whole = torch.cat([F.avg_pool2d(far, SIDE // 8).flatten(1), F.max_pool2d(far, SIDE // 8).flatten(1), F.max_pool2d(mix, SIDE // GRID).flatten(1)], 1)
        return self.state(whole), self.heat(mix)


class Wire(nn.Module):
    """导线是顺着的，所以顺着线的方向平均；树、东西看整张图"""

    def __init__(self, c=(16, 24, 40, 56)):
        super().__init__()
        self.image = nn.Sequential(layer(3, c[0], 5, 2), layer(c[0], c[1], 3), layer(c[1], c[2], 3, 2), layer(c[2], c[2], 3, 1, 2), layer(c[2], c[3], 3, 2), layer(c[3], c[3], 3, 1, 2))
        n = WIRE_SIDE // 8
        self.along = nn.AvgPool2d((n, 1))
        self.head = nn.Sequential(nn.Linear(n * c[3] + 2 * c[3], 96), nn.ReLU(inplace=True), nn.Dropout(0.1), nn.Linear(96, WIRES + 3))
        self.n = n

    def forward(self, x):
        x = self.image(x)
        return self.head(torch.cat([self.along(x).flatten(1), F.avg_pool2d(x, self.n).flatten(1), F.max_pool2d(x, self.n).flatten(1)], 1))


class Painted(IterableDataset):
    """边训练边画。画一次不容易，每张小图左右翻一下再用一次"""

    def __init__(self, seed, which):
        self.seed, self.which = seed, which

    def samples(self, rng):
        for item in paint(rng, self.which)[0 if self.which == 'pole' else 1]:
            for flip in (False, True):
                picture = item[0][:, ::-1] if flip else item[0]
                blob = PoleNet.blob([np.ascontiguousarray(picture)])[0]
                if self.which == 'pole':
                    marks = item[2].copy()
                    if flip:
                        marks[:, 0] = SIDE - 1 - marks[:, 0]
                    yield blob, item[1], heat(marks)
                else:
                    yield blob, np.array(item[1:], np.int64), 0

    def __iter__(self):
        info = get_worker_info()
        cv2.setNumThreads(1)
        rng = np.random.default_rng([self.seed, info.id if info else 0])
        pool = []
        while True:
            pool += list(self.samples(rng))
            while len(pool) > 220:                      # 同一处拍的几张打散了再用
                k = int(rng.integers(len(pool)))
                pool[k], pool[-1] = pool[-1], pool[k]
                yield pool.pop()


def pole_loss(net, x, state, marks):
    chance, out = net(x)
    point = F.binary_cross_entropy_with_logits(out, marks, 1.0 + 24.0 * marks, reduction='sum') / (24.0 * len(x))
    return F.cross_entropy(chance, state, label_smoothing=0.02) + 0.5 * point


def wire_loss(net, x, label, _):
    out = net(x)
    loss = F.cross_entropy(out[:, :WIRES + 1], label[:, 0], ignore_index=IGNORE, label_smoothing=0.02)
    for k in (1, 2):
        ok = label[:, k] != IGNORE
        loss = loss + F.binary_cross_entropy_with_logits(out[ok, WIRES + k], label[ok, k].float(), pos_weight=torch.tensor(2.0))
    return loss


def exam_pole(path, items):
    net = PoleNet(path)
    table = np.zeros((len(STATES), len(STATES)), int)
    off, lean, spent = [[] for _ in POINTS], [], 0.0
    for picture, state, marks in items:
        start = time.perf_counter()
        chance, points = net([picture])[0]
        spent += time.perf_counter() - start
        table[state, int(np.argmax(chance))] += 1
        for k in range(len(POINTS)):
            if marks[k, 0] == marks[k, 0]:
                off[k].append(math.dist(points[k][:2], marks[k]) / SCALE)
        if state == 0 and not np.isnan(marks[:2]).any():
            a, b = marks[1] - marks[0], np.subtract(points[1][:2], points[0][:2])
            lean.append(abs(math.degrees(math.remainder(math.atan2(a[0], -a[1]) - math.atan2(b[0], -b[1]), 2.0 * math.pi))))
    print('一张图上：' + '，'.join(f'{s} {table[i].sum()} 张对 {100.0 * table[i, i] / max(1, table[i].sum()):.1f}%' for i, s in enumerate(STATES)))
    print(table)
    print('点偏了多少（中位数、九成以内）：' + '，'.join(f'{p} {100.0 * np.median(v):.0f}、{100.0 * np.quantile(v, 0.9):.0f} cm' for p, v in zip(POINTS, off) if v))
    print(f'歪的角度差：中位数 {np.median(lean):.2f} 度，九成以内 {np.quantile(lean, 0.9):.2f} 度；每张 {1000.0 * spent / len(items):.1f} ms')


def exam_wire(path, items):
    net = WireNet(path)
    table, hit = np.zeros((WIRES + 1, WIRES + 1), int), np.zeros((2, 2, 2), int)
    start = time.perf_counter()
    for picture, *label in items:
        out = net([picture])[0]
        if label[0] != IGNORE:
            table[label[0], int(np.argmax(out[:WIRES + 1]))] += 1
        for k in (0, 1):
            if label[1 + k] != IGNORE:
                hit[k, label[1 + k], int(out[WIRES + 1 + k] > 0.5)] += 1
    spent = time.perf_counter() - start
    print('一张图上剩几根线（行是真的，列是看出来的）：')
    print(table)
    print(f'三根都在的 {100.0 * table[3, 3] / max(1, table[3].sum()):.1f}% 没有误报，少线的 {100.0 * table[:3, :3].sum() / max(1, table[:3].sum()):.1f}% 看出来少了')
    for k, name in enumerate(('树', '挂了东西')):
        print(f'{name}：有的 {100.0 * hit[k, 1, 1] / max(1, hit[k, 1].sum()):.1f}% 看出来了，没有的 {100.0 * hit[k, 0, 1] / max(1, hit[k, 0].sum()):.2f}% 误报')
    print(f'每张 {1000.0 * spent / len(items):.1f} ms')


def main():
    parser = argparse.ArgumentParser(description='训练台风后看馈线的小网络')
    parser.add_argument('--net', choices=['pole', 'wire'], required=True, help='pole 看杆子，wire 看导线')
    parser.add_argument('--output', default='')
    parser.add_argument('--steps', type=int, default=9000)
    parser.add_argument('--batch', type=int, default=24)
    parser.add_argument('--workers', type=int, default=4)
    parser.add_argument('--seed', type=int, default=1)
    args = parser.parse_args()
    args.output = args.output or args.net + '.onnx'
    torch.manual_seed(args.seed)
    loader = iter(DataLoader(Painted(args.seed, args.net), args.batch, num_workers=args.workers))
    net, loss_of = (Pole(), pole_loss) if args.net == 'pole' else (Wire(), wire_loss)
    print(f'{sum(p.numel() for p in net.parameters())} 个参数', flush=True)
    optimizer = torch.optim.AdamW(net.parameters(), 2e-3, weight_decay=1e-3)
    schedule = torch.optim.lr_scheduler.OneCycleLR(optimizer, 5e-3, total_steps=args.steps)
    average = {k: v.clone() for k, v in net.state_dict().items()}
    start, wait = time.time(), 0.0
    for step in range(args.steps):
        t = time.time()
        batch = next(loader)
        wait += time.time() - t
        loss = loss_of(net, *batch)
        optimizer.zero_grad()
        loss.backward()
        nn.utils.clip_grad_norm_(net.parameters(), 2.0)
        optimizer.step()
        schedule.step()
        for k, v in net.state_dict().items():           # 最后用滑动平均的参数，稳一些
            average[k] = v.clone() if not v.is_floating_point() else average[k] * 0.998 + v * 0.002
        if step % 250 == 0:
            print(f'{step}/{args.steps} loss {loss.item():.3f} {time.time() - start:.0f} s，其中等图 {wait:.0f} s', flush=True)
    net.load_state_dict(average)
    net.eval()
    side = SIDE if args.net == 'pole' else WIRE_SIDE
    names = ['state', 'heat'] if args.net == 'pole' else ['y']
    torch.onnx.export(net, torch.zeros(1, 3, side, side), args.output, input_names=['x'], output_names=names, dynamic_axes={k: {0: 'n'} for k in ['x', *names]}, opset_version=12, dynamo=False)
    print(f'{os.path.getsize(args.output) / 1024:.0f} KB')
    rng, items = np.random.default_rng(args.seed + 1000), []
    while len(items) < 1500:
        items += paint(rng, args.net)[0 if args.net == 'pole' else 1]
    (exam_pole if args.net == 'pole' else exam_wire)(args.output, items)


if __name__ == '__main__':
    main()
