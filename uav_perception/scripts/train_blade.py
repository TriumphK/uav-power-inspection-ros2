#!/usr/bin/env python3
import argparse
import os
import time

import cv2
import numpy as np
import torch
import torch.nn.functional as F
from torch import nn
from torch.utils.data import DataLoader, IterableDataset, get_worker_info

from uav_perception.blade import CLASSES, STRIDE, BladeNet
from uav_perception.blade_painter import SKIP, load_photos, paint

"""
    训练看叶片的小网络，导出成 ONNX
    ---要装 PyTorch：pip install torch --index-url https://download.pytorch.org/whl/cpu ，不用显卡，四核电脑大约一个半小时
    ---python3 scripts/train_blade.py --output models/blade.onnx
    ---有自己的照片时加上 --photos 文件夹，格式见 uav_perception/blade_painter.py 的 load_photos
"""


class Net(nn.Module):
    """每 4 cm 见方给一个判断，往四周能看到 0.6 m 远；整个是卷积，图多长都行"""

    def __init__(self, c=(16, 28, 40)):
        super().__init__()

        def layer(a, b, k, stride=1, dilation=1):
            return nn.Sequential(nn.Conv2d(a, b, k, stride, dilation * (k // 2), dilation, bias=False), nn.BatchNorm2d(b), nn.ReLU(inplace=True))
        self.image = nn.Sequential(layer(3, c[0], 5, 2), layer(c[0], c[1], 3, 2), layer(c[1], c[2], 3))
        self.around = nn.Sequential(layer(c[2], c[2], 3, 1, 2), layer(c[2], c[2], 3, 1, 4), layer(c[2], c[2], 3, 1, 8))
        self.head = nn.Sequential(layer(2 * c[2], c[2], 1), nn.Conv2d(c[2], len(CLASSES), 1))

    def forward(self, x):
        x = self.image(x)
        return self.head(torch.cat([x, self.around(x)], 1))


class Painted(IterableDataset):
    """边训练边画，每一张都是新的"""

    def __init__(self, seed, size, photos=()):
        self.seed, self.size, self.photos = seed, size, list(photos)

    def crop(self, rng):
        """自己的照片里随便截一块"""
        picture, label = self.photos[int(rng.integers(len(self.photos)))]
        h, w = self.size
        if picture.shape[0] < h or picture.shape[1] < w:
            return None
        y, x = int(rng.integers(0, picture.shape[0] - h + 1)), int(rng.integers(0, picture.shape[1] - w + 1))
        picture = np.clip(picture[y:y + h, x:x + w].astype(np.float32) * rng.uniform(0.7, 1.3) + rng.normal(0, 3, (h, w, 3)), 0, 255).astype(np.uint8)
        return picture, label[y + STRIDE // 2:y + h:STRIDE, x + STRIDE // 2:x + w:STRIDE]

    def __iter__(self):
        info = get_worker_info()
        cv2.setNumThreads(1)
        rng = np.random.default_rng([self.seed, info.id if info else 0])
        while True:
            pair = self.crop(rng) if self.photos and rng.random() < 0.5 else None
            picture, label = pair or paint(rng, *self.size)
            yield BladeNet.blob([picture])[0], label.astype(np.int64)


def regions(mask):
    count, labels = cv2.connectedComponents(cv2.dilate(mask.astype(np.uint8), np.ones((3, 3), np.uint8)), connectivity=8)
    return [(labels == i) & mask for i in range(1, count)]


def exam(net, pictures):
    """每一格判得对不对；一处一处地数，漏了几处、多报几处"""
    n = len(CLASSES)
    both, one, two = np.zeros(n), np.zeros(n), np.zeros(n)
    found, named, total, extra, meters, spent = np.zeros(n, int), np.zeros(n, int), np.zeros(n, int), 0, 0.0, 0.0
    for picture, label in pictures:
        start = time.perf_counter()
        chance = net(picture)
        spent += time.perf_counter() - start
        guess, use = chance.argmax(0), label != SKIP
        for k in range(n):
            both[k] += ((guess == k) & (label == k)).sum()
            one[k] += ((guess == k) & use).sum()
            two[k] += (label == k).sum()
        bad = (chance[1:].sum(0) > 0.5) & use
        near = cv2.dilate(((label >= 1) & use).astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
        for k in range(1, n):
            for part in regions(label == k):
                if part.sum() < 3:
                    continue
                total[k] += 1
                hit = part & bad
                if hit.sum() >= max(1, 0.2 * part.sum()):
                    found[k] += 1
                    named[k] += int(np.argmax(chance[1:][:, hit].sum(1)) == k - 1)
        extra += sum(1 for part in regions(bad) if part.sum() >= 2 and not (part & near).any())
        meters += len(label) * STRIDE / 100.0
    print('每一格：重合度 ' + '，'.join(f'{c} {100.0 * both[k] / max(1, one[k] + two[k] - both[k]):.0f}%' for k, c in enumerate(CLASSES)))
    for k in range(1, n):
        print(f'{CLASSES[k]}: {total[k]} 处，找到 {100.0 * found[k] / max(1, total[k]):.1f}%，其中类型对的 {100.0 * named[k] / max(1, found[k]):.1f}%')
    print(f'多报 {extra} 处，每 100 m 叶片 {100.0 * extra / meters:.2f} 处；每米 {1000.0 * spent / meters:.1f} ms')


def main():
    parser = argparse.ArgumentParser(description='训练看叶片的小网络')
    parser.add_argument('--output', default='blade.onnx')
    parser.add_argument('--photos', default='', help='自己的照片，有就掺进去')
    parser.add_argument('--steps', type=int, default=13000)
    parser.add_argument('--batch', type=int, default=10)
    parser.add_argument('--size', type=int, nargs=2, default=(320, 384), help='一张多高多宽，像素')
    parser.add_argument('--workers', type=int, default=4)
    parser.add_argument('--seed', type=int, default=54)
    parser.add_argument('--weight', type=float, nargs=len(CLASSES), default=[1.0, 1.5, 2.5, 1.5, 1.0], help='每一类看重多少：大了漏得少，小了误报少')
    args = parser.parse_args()
    torch.manual_seed(args.seed)
    data = Painted(args.seed, tuple(args.size), load_photos(args.photos) if args.photos else ())
    loader = iter(DataLoader(data, args.batch, num_workers=args.workers))
    net = Net()
    print(f'{sum(p.numel() for p in net.parameters())} 个参数')
    optimizer = torch.optim.AdamW(net.parameters(), 2e-3, weight_decay=1e-3)
    schedule = torch.optim.lr_scheduler.OneCycleLR(optimizer, 6e-3, total_steps=args.steps)
    weight = torch.tensor(args.weight)          # 缺陷只占很少几格，看重一点
    average = {k: v.clone() for k, v in net.state_dict().items()}
    start = time.time()
    for step in range(args.steps):
        x, y = next(loader)
        loss = F.cross_entropy(net(x), y, weight, ignore_index=SKIP)
        optimizer.zero_grad()
        loss.backward()
        nn.utils.clip_grad_norm_(net.parameters(), 2.0)
        optimizer.step()
        schedule.step()
        for k, v in net.state_dict().items():       # 最后用滑动平均的参数，稳一些
            average[k] = v.clone() if not v.is_floating_point() else average[k] * 0.998 + v * 0.002
        if step % 250 == 0:
            print(f'{step}/{args.steps} loss {loss.item():.3f} {time.time() - start:.0f} s', flush=True)
    net.load_state_dict(average)
    net.eval()
    torch.onnx.export(net, torch.zeros(1, 3, *args.size), args.output, input_names=['x'], output_names=['y'],
                      dynamic_axes={'x': {2: 'h'}, 'y': {2: 'h'}}, opset_version=12, dynamo=False)
    print(f'{os.path.getsize(args.output) / 1024:.0f} KB')
    rng = np.random.default_rng(args.seed + 1000)
    exam(BladeNet(args.output), [paint(rng, 480, 384, clean=0.5) for _ in range(500)])


if __name__ == '__main__':
    main()
