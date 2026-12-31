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

from uav_perception.storage import CELLS, DOOR, SMOKE, DoorNet, SmokeNet
from uav_perception.storage_painter import IGNORE, paint

"""
    训练看储能站的两个小网络，导出成 ONNX
    ---要装 PyTorch：pip install torch --index-url https://download.pytorch.org/whl/cpu ，不用显卡，四核电脑每个大约一个小时
    ---python3 scripts/train_storage.py --net smoke --output models/smoke.onnx      # 整幅图上哪里有烟
    ---python3 scripts/train_storage.py --net door --output models/door.onnx        # 舱门开着还是关着
"""


def layer(a, b, k, stride=1, dilation=1):
    return nn.Sequential(nn.Conv2d(a, b, k, stride, dilation * (k // 2), dilation, bias=False), nn.BatchNorm2d(b), nn.ReLU(inplace=True))


class Smoke(nn.Module):
    """缩小八倍，每一格往四周看很远：烟没有固定的形状，要看它盖住了什么、是从哪里冒出来的"""

    def __init__(self, c=(16, 32, 64)):
        super().__init__()
        self.image = nn.Sequential(layer(3, c[0], 5, 2), layer(c[0], c[1], 3, 2), layer(c[1], c[1], 3), layer(c[1], c[2], 3, 2))
        self.near, self.mid, self.far = layer(c[2], c[2], 3, 1, 1), layer(c[2], c[2], 3, 1, 3), layer(c[2], c[2], 3, 1, 6)
        self.whole = nn.Conv2d(c[2], c[2], 1)
        self.mix = nn.Sequential(layer(2 * c[2], c[2], 1), layer(c[2], c[1], 3))
        self.head = nn.Conv2d(c[1], 1, 1)
        nn.init.constant_(self.head.bias, -2.0)

    def forward(self, x):
        x = self.image(x)
        y = self.near(x)
        y = y + self.mid(y)
        y = y + self.far(y)
        whole = self.whole(F.avg_pool2d(y, (CELLS[1], CELLS[0])))       # 整幅图多亮、有没有雾
        y = y + F.interpolate(whole, scale_factor=(float(CELLS[1]), float(CELLS[0])), mode='nearest')      # 铺满再加：新版 OpenCV 不认一格加到整幅图上
        return self.head(self.mix(torch.cat([x, y], 1)))


class Door(nn.Module):
    def __init__(self, c=(16, 32, 48, 64)):
        super().__init__()
        self.image = nn.Sequential(layer(3, c[0], 5, 2), layer(c[0], c[1], 3, 2), layer(c[1], c[2], 3, 2), layer(c[2], c[3], 3, 2), layer(c[3], c[3], 3))
        self.head = nn.Sequential(nn.Linear(2 * c[3], 48), nn.ReLU(inplace=True), nn.Dropout(0.1), nn.Linear(48, 1))
        self.size = (DOOR[1] // 16, DOOR[0] // 16)

    def forward(self, x):
        x = self.image(x)
        return self.head(torch.cat([F.avg_pool2d(x, self.size).flatten(1), F.max_pool2d(x, self.size).flatten(1)], 1))


class Painted(IterableDataset):
    """边训练边画。画一次不容易，每张左右翻一下再用一次"""

    def __init__(self, seed, which):
        self.seed, self.which = seed, which

    def samples(self, rng):
        for image, cells, doors in paint(rng):
            for flip in (False, True):
                if self.which == 'smoke':
                    picture = np.ascontiguousarray(image[:, ::-1]) if flip else image
                    yield SmokeNet.blob(picture)[0], (cells[:, ::-1] if flip else cells)[None].astype(np.float32).copy()
                else:
                    for patch, label in doors:
                        yield DoorNet.blob([np.ascontiguousarray(patch[:, ::-1]) if flip else patch])[0], np.float32([label])

    def __iter__(self):
        info = get_worker_info()
        cv2.setNumThreads(1)
        rng = np.random.default_rng([self.seed, info.id if info else 0])
        pool, least = [], 260 if self.which == 'smoke' else 1200
        while True:
            pool += list(self.samples(rng))
            while len(pool) > least:                    # 同一处拍的几张打散了再用
                k = int(rng.integers(len(pool)))
                pool[k], pool[-1] = pool[-1], pool[k]
                yield pool.pop()


def loss_of(net, x, label):
    out = net(x)
    ok = label != IGNORE
    return F.binary_cross_entropy_with_logits(out[ok], label[ok], pos_weight=torch.tensor(2.0))


def exam_smoke(path, items):
    """一张图上有九格以上连着的烟就算看到了，和飞的时候用的规则一样"""
    net, spent = SmokeNet(path), 0.0
    hit, wrong, cells = [0, 0], [0, 0], np.zeros((2, 2), int)
    for image, truth, _ in items:
        start = time.perf_counter()
        chance = net(image)
        spent += time.perf_counter() - start
        count, labels, stats, _ = cv2.connectedComponentsWithStats((chance > 0.5).astype(np.uint8), connectivity=8)
        found = any(stats[k, cv2.CC_STAT_AREA] >= 9 and chance[labels == k].mean() >= 0.8 for k in range(1, count))
        amount = int((truth == 1).sum())
        if amount >= 15:
            hit[0] += found
            hit[1] += 1
        elif not (truth != 0).any():
            wrong[0] += found
            wrong[1] += 1
        for t in (0, 1):
            for p in (0, 1):
                cells[t, p] += int(((truth == t) & ((chance > 0.5) == p)).sum())
    print(f'有烟（15 格以上）的 {hit[1]} 张，看出来 {100.0 * hit[0] / max(1, hit[1]):.1f}%；没有烟的 {wrong[1]} 张，误报 {100.0 * wrong[0] / max(1, wrong[1]):.2f}%')
    print(f'一格一格地比：有烟的格子看出来 {100.0 * cells[1, 1] / max(1, cells[1].sum()):.1f}%，没有烟的格子误报 {100.0 * cells[0, 1] / max(1, cells[0].sum()):.2f}%；每张 {1000.0 * spent / len(items):.1f} ms')


def exam_door(path, items):
    net, spent, count = DoorNet(path), 0.0, 0
    table = np.zeros((2, 3), int)
    for _, _, doors in items:
        if not doors:
            continue
        start = time.perf_counter()
        chance = net([p for p, _ in doors])
        spent += time.perf_counter() - start
        count += len(doors)
        for (_, label), c in zip(doors, chance):
            table[label, 2 if c > 0.7 else 0 if c < 0.35 else 1] += 1
    for name, row in zip(('关着', '开着'), table):
        print(f'{name}的 {row.sum()} 扇：认成关着 {100.0 * row[0] / max(1, row.sum()):.2f}%，说不清 {100.0 * row[1] / max(1, row.sum()):.2f}%，认成开着 {100.0 * row[2] / max(1, row.sum()):.2f}%')
    print(f'每扇 {1000.0 * spent / max(1, count):.2f} ms')


def save(net, which, path):
    """导出成 ONNX，再用 OpenCV 读回来算一遍，和 PyTorch 算的要一样。一开始先试一次，免得练完了才发现读不了"""
    net.eval()
    w, h = SMOKE if which == 'smoke' else DOOR
    x = torch.randn(1, 3, h, w)
    torch.onnx.export(net, x, path, input_names=['x'], output_names=['y'], dynamic_axes={k: {0: 'n'} for k in ('x', 'y')}, opset_version=12, dynamo=False)
    reader = cv2.dnn.readNetFromONNX(path)
    reader.setInput(x.numpy())
    with torch.no_grad():
        off = float(np.abs(reader.forward().reshape(-1) - net(x).numpy().reshape(-1)).max())
    if off > 1e-2:
        raise RuntimeError(f'OpenCV 算出来的和 PyTorch 差 {off:.3f}')
    net.train()


def main():
    parser = argparse.ArgumentParser(description='训练看储能站的小网络')
    parser.add_argument('--net', choices=['smoke', 'door'], required=True, help='smoke 看烟，door 看舱门')
    parser.add_argument('--output', default='')
    parser.add_argument('--steps', type=int, default=8000)
    parser.add_argument('--batch', type=int, default=0, help='不写就是 smoke 24、door 64')
    parser.add_argument('--workers', type=int, default=4)
    parser.add_argument('--seed', type=int, default=1)
    args = parser.parse_args()
    args.output = args.output or args.net + '.onnx'
    torch.manual_seed(args.seed)
    loader = iter(DataLoader(Painted(args.seed, args.net), args.batch or {'smoke': 24, 'door': 64}[args.net], num_workers=args.workers))
    net = Smoke() if args.net == 'smoke' else Door()
    print(f'{sum(p.numel() for p in net.parameters())} 个参数', flush=True)
    optimizer = torch.optim.AdamW(net.parameters(), 2e-3, weight_decay=1e-3)
    schedule = torch.optim.lr_scheduler.OneCycleLR(optimizer, 5e-3, total_steps=args.steps)
    average = {k: v.clone() for k, v in net.state_dict().items()}
    save(net, args.net, args.output)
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
    save(net, args.net, args.output)
    print(f'{os.path.getsize(args.output) / 1024:.0f} KB')
    rng, items = np.random.default_rng(args.seed + 1000), []
    while len(items) < 1500:
        items += paint(rng)
    (exam_smoke if args.net == 'smoke' else exam_door)(args.output, items)


if __name__ == '__main__':
    main()
