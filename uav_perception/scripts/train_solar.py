#!/usr/bin/env python3
import argparse
import json
import os
import time

import cv2
import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

from uav_perception.solar import KINDS, PATCH, ModuleNet, measure

"""
    训练判断组件红外小图的网络，用真的红外图：InfraredSolarModules，20000 张，MIT 许可
    ---先下载：git clone https://github.com/RaptorMaps/InfraredSolarModules，把里面的 zip 解开
    ---原来 12 类并成 5 类。“整块没有发电”单看一块和正常的一样，要和旁边的比，所以并到正常里
    ---另外掺一些画出来的，像仿真里那样没有模糊、温度一级一级的
    ---五分之一留着考试，训练时不用；同时考一考只用规则能到多少
    ---不用显卡，四核电脑大约四十分钟
"""

GROUPS = {'No-Anomaly': 'normal', 'Offline-Module': 'normal', 'Cell': 'hot', 'Cell-Multi': 'hot', 'Hot-Spot': 'hot', 'Hot-Spot-Multi': 'hot',
          'Diode': 'diode', 'Diode-Multi': 'diode', 'Cracking': 'crack', 'Vegetation': 'cover', 'Soiling': 'cover', 'Shadowing': 'cover'}


class Net(nn.Module):
    def __init__(self, c=(24, 32, 48, 64, 80)):
        super().__init__()

        def block(a, b, stride):
            return [nn.Conv2d(a, b, 3, stride, 1, bias=False), nn.BatchNorm2d(b), nn.ReLU(True)]
        self.body = nn.Sequential(*block(1, c[0], 1), *block(c[0], c[1], 2), *block(c[1], c[2], 1), *block(c[2], c[3], 2), *block(c[3], c[4], 1))
        self.head = nn.Sequential(nn.Dropout(0.3), nn.Linear(2 * c[4], len(KINDS)))

    def forward(self, x):
        x = self.body(x)
        return self.head(torch.cat([x.mean((2, 3)), x.amax((2, 3))], 1))


def load(folder, seed=0):
    """返回 (图, 类别, 原来的类别, 是不是考试用的)。每一类各留五分之一"""
    with open(os.path.join(folder, 'module_metadata.json'), encoding='utf-8') as f:
        rows = [(v['image_filepath'], v['anomaly_class']) for _, v in sorted(json.load(f).items(), key=lambda k: int(k[0]))]
    rng = np.random.default_rng(seed)
    images, names = [], []
    for path, name in rows:
        picture = cv2.imread(os.path.join(folder, path), cv2.IMREAD_GRAYSCALE)
        if picture is not None and picture.shape == PATCH[::-1]:
            images.append(picture)
            names.append(name)
    images, names = np.stack(images), np.array(names)
    test = np.zeros(len(names), bool)
    for name in GROUPS:
        where = np.flatnonzero(names == name)
        test[rng.permutation(where)[:len(where) // 5]] = True
    return images, np.array([KINDS.index(GROUPS[n]) for n in names]), names, test


def painted(rng):
    """画一块像仿真里那样的：返回 (图, 类别)，单位是度"""
    w, h = 2 * PATCH[0], 2 * PATCH[1]
    x = np.full((h, w), rng.uniform(40, 60), np.float32)
    kind = int(rng.integers(0, len(KINDS)))
    cw, ch = w / 6.0, h / 24.0

    halo = rng.uniform(0.0, 0.5)        # 旁边的也跟着热一点，有时候没有

    def cell(i, j, rise):
        for grow, part in ((0.8, halo), (0.0, 1.0)):
            a, b, c, d = int((i - 0.5 * grow) * cw), int((j - grow) * ch), int((i + 1 + 0.5 * grow) * cw), int((j + 1 + grow) * ch)
            patch = x[max(0, b):d, max(0, a):c]
            patch[:] = np.maximum(patch, x[0, 0] + part * rise)
    if KINDS[kind] == 'hot':
        for _ in range(rng.integers(1, 5)):
            cell(rng.integers(0, 6), rng.integers(0, 24), rng.uniform(9, 40))
    elif KINDS[kind] == 'diode':
        for k in rng.permutation(3)[:rng.integers(1, 3)]:
            x[:, k * w // 3:(k + 1) * w // 3] += rng.uniform(4, 12)
    elif KINDS[kind] == 'crack':
        x += rng.uniform(0, 5)
        for _ in range(rng.integers(5, 14)):
            cell(rng.integers(0, 6), rng.integers(0, 24), rng.uniform(5, 14))
    elif KINDS[kind] == 'cover':
        if rng.random() < 0.5:      # 草挡住了下边
            for i in rng.permutation(6)[:rng.integers(1, 5)]:
                cell(i, 22 + rng.integers(0, 2), rng.uniform(8, 25))
            for _ in range(rng.integers(3, 10)):
                a, b = rng.integers(0, w - 4), rng.integers(3, 14)
                x[h - b:, a:a + rng.integers(2, 5)] = rng.uniform(25, 34)
        else:                       # 鸟粪
            c = (int(rng.integers(6, w - 6)), int(rng.integers(8, h - 8)))
            base = x[0, 0]
            cv2.ellipse(x, c, (int(rng.integers(3, 8)), int(rng.integers(3, 8))), float(rng.uniform(0, 180)), 0, 360, float(base + rng.uniform(9, 25)), -1)
            for _ in range(rng.integers(1, 6)):
                x[min(h - 2, max(0, c[1] + rng.integers(-14, 14))), min(w - 2, max(0, c[0] + rng.integers(-10, 10)))] = base + rng.uniform(0, 8)
            if rng.random() < 0.7:
                x = cv2.GaussianBlur(x, (0, 0), rng.uniform(0.5, 1.8))
    edge = rng.uniform(2, 9)        # 铝框凉一些
    x[:2] -= edge
    x[-2:] -= edge
    x[:, :2] -= edge
    x[:, -2:] -= edge
    x = np.round(x / 2.57) * 2.57 if rng.random() < 0.6 else x + rng.normal(0, 0.15, x.shape)
    return cv2.resize(x.astype(np.float32), PATCH, interpolation=cv2.INTER_AREA), kind


def shake(x, rng):
    """翻转、挪一两个像素、模糊、加噪声、改对比度"""
    x = x.astype(np.float32)
    if rng.random() < 0.5:
        x = x[:, ::-1]
    if rng.random() < 0.3:
        x = x[::-1]
    m = np.array([[rng.uniform(0.96, 1.05), rng.uniform(-0.02, 0.02), rng.uniform(-1.5, 1.5)], [rng.uniform(-0.03, 0.03), rng.uniform(0.96, 1.05), rng.uniform(-2, 2)]])
    x = cv2.warpAffine(np.ascontiguousarray(x), m, PATCH, flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    if rng.random() < 0.3:
        x = cv2.GaussianBlur(x, (3, 3), rng.uniform(0.3, 0.9))
    if rng.random() < 0.3:          # 量程粗的热像仪，温度一级一级的
        step = rng.uniform(0.05, 0.25) * max(1.0, float(np.ptp(x)))
        x = np.round(x / step) * step
    return x + rng.normal(0, rng.uniform(0.0, 0.08) * max(1e-3, float(x.std())), x.shape)


def by_rules(x):
    """只用规则：三个三分之一差得多就是二极管，不然最热的地方够突出就是热斑，别的算正常"""
    middle, hot, *thirds = measure(cv2.resize(x.astype(np.float32), (2 * PATCH[0], 2 * PATCH[1])))
    return thirds, max(thirds) - min(thirds), hot - middle


def exam(name, truth, guess):
    table = np.zeros((len(KINDS), len(KINDS)), int)
    np.add.at(table, (truth, guess), 1)
    print(f'{name}：总的 {100.0 * np.trace(table) / table.sum():.1f}%，每一类平均 {100.0 * np.mean(np.diag(table) / np.maximum(1, table.sum(1))):.1f}%')
    print('  实际＼判断  ' + '  '.join(f'{k:>7s}' for k in KINDS))
    for i, k in enumerate(KINDS):
        print(f'  {k:>9s}  ' + '  '.join(f'{100.0 * v / max(1, table[i].sum()):6.1f}%' for v in table[i]) + f'  共 {table[i].sum()}')
    return table


def main():
    parser = argparse.ArgumentParser(description='用真的红外图训练判断组件问题的小网络')
    parser.add_argument('data', help='解开以后的 InfraredSolarModules 文件夹，里面有 module_metadata.json 和 images')
    parser.add_argument('--output', default='solar.onnx')
    parser.add_argument('--epochs', type=int, default=150)
    parser.add_argument('--batch', type=int, default=128)
    parser.add_argument('--painted', type=float, default=0.2, help='掺多少画出来的')
    parser.add_argument('--seed', type=int, default=3)
    args = parser.parse_args()
    torch.manual_seed(args.seed)
    rng = np.random.default_rng(args.seed)
    images, labels, names, test = load(args.data)
    print(f'{len(labels)} 张，考试 {int(test.sum())} 张')
    train = np.flatnonzero(~test)
    weight = 1.0 / np.sqrt(np.bincount(labels[train], minlength=len(KINDS)))
    chance = weight[labels[train]] / weight[labels[train]].sum()
    net = Net()
    print(f'{sum(p.numel() for p in net.parameters())} 个参数')
    steps = args.epochs * len(train) // args.batch
    optimizer = torch.optim.AdamW(net.parameters(), 2e-3, weight_decay=2e-3)
    schedule = torch.optim.lr_scheduler.OneCycleLR(optimizer, 6e-3, total_steps=steps)
    average = {k: v.clone() for k, v in net.state_dict().items()}
    start = time.time()
    for step in range(steps):
        pick = rng.choice(train, args.batch, p=chance)
        batch, y = [], []
        for i in pick:
            if rng.random() < args.painted:
                x, k = painted(rng)
            else:
                x, k = images[i], labels[i]
            batch.append(shake(x, rng))
            y.append(k)
        loss = F.cross_entropy(net(torch.from_numpy(ModuleNet.blob(batch))), torch.tensor(y), label_smoothing=0.05)
        optimizer.zero_grad()
        loss.backward()
        optimizer.step()
        schedule.step()
        for k, v in net.state_dict().items():       # 最后用滑动平均的参数，稳一些
            average[k] = v.clone() if not v.is_floating_point() else average[k] * 0.998 + v * 0.002
        if step % 500 == 0:
            print(f'{step}/{steps} loss {loss.item():.3f} {time.time() - start:.0f} s', flush=True)
    net.load_state_dict(average)
    net.eval()
    torch.onnx.export(net, torch.zeros(1, 1, PATCH[1], PATCH[0]), args.output, input_names=['x'], output_names=['y'],
                      dynamic_axes={'x': {0: 'n'}, 'y': {0: 'n'}}, opset_version=12, dynamo=False)
    check = ModuleNet(args.output)      # 用 OpenCV 考，和机载的一样
    truth = labels[test]
    out = check(list(images[test]))
    exam('真的红外图，网络', truth, out.argmax(1))
    # 只用规则：门槛在训练用的图上挑最好的
    order = rng.permutation(train)[:6000]
    values = np.array([by_rules(images[i])[1:] for i in order])
    best = max(((a, b) for a in np.arange(4, 40, 3) for b in np.arange(6, 60, 4)),
               key=lambda k: np.mean([np.mean(np.where(values[:, 0] > k[0], 2, np.where(values[:, 1] > k[1], 1, 0))[labels[order] == c] == c) for c in (0, 1, 2)]))
    values = np.array([by_rules(x)[1:] for x in images[test]])
    exam(f'真的红外图，只用规则（门槛 {best[0]}、{best[1]} 级）', truth, np.where(values[:, 0] > best[0], 2, np.where(values[:, 1] > best[1], 1, 0)))
    bad = truth > 0
    print(f'已经知道有问题，只判断是哪一种：网络 {100.0 * np.mean(out[bad][:, 1:].argmax(1) + 1 == truth[bad]):.1f}%')
    for name in GROUPS:
        where = names[test] == name
        print(f'  {name}: {100.0 * np.mean(out.argmax(1)[where] == truth[where]):.1f}%，{int(where.sum())} 张')
    drawn = [painted(rng) for _ in range(2000)]
    exam('画出来的，网络', np.array([k for _, k in drawn]), check([x for x, _ in drawn]).argmax(1))
    print(f'{os.path.getsize(args.output) / 1024:.0f} KB')


if __name__ == '__main__':
    main()
