#!/usr/bin/env python3
import argparse
import time

import cv2
import numpy as np
import torch
from torch import nn
from torch.utils.data import DataLoader, IterableDataset, get_worker_info

from uav_perception.insulator import BURNT, GOOD, MISSING, NONE, decode, strip_size
from uav_perception.string_painter import load_photos, paint

"""
    训练看绝缘子的小网络，导出成 ONNX
    ---要装 PyTorch：pip install torch --index-url https://download.pytorch.org/whl/cpu ，不用显卡，四核电脑大约二十分钟
    ---python3 scripts/train_insulator.py --output models/insulator.onnx
    ---有真的照片时加上 --photos 文件夹，格式见 uav_perception/string_painter.py 的 load_photos
"""


class Net(nn.Module):
    """先用二维卷积把一条图看成一行一行的特征，左右方向取最大的（串偏左偏右都一样），再沿着串上下联系起来看"""

    def __init__(self, c=(12, 24, 32, 48)):
        super().__init__()

        def layer(a, b, k, stride):
            return nn.Sequential(nn.Conv2d(a, b, k, stride, k // 2, bias=False), nn.BatchNorm2d(b), nn.ReLU(inplace=True))

        def along(a, b, d):
            return nn.Sequential(nn.Conv2d(a, b, (3, 1), 1, (d, 0), (d, 1), bias=False), nn.BatchNorm2d(b), nn.ReLU(inplace=True))

        self.image = nn.Sequential(layer(3, c[0], 5, 2), layer(c[0], c[1], 3, 2), layer(c[1], c[2], 3, 1), layer(c[2], c[3], 3, 1),
                                   nn.MaxPool2d((1, 24)))
        self.string = nn.Sequential(along(c[3], c[3], 1), along(c[3], c[3], 2), along(c[3], c[3], 4), along(c[3], c[3], 8))
        self.head = nn.Conv2d(c[3], 4, 1)

    def forward(self, x):
        return self.head(self.string(self.image(x)))        # (张数, 4, 行, 1)


class Painted(IterableDataset):
    """边训练边画，每一张都是新的"""

    def __init__(self, seed, discs, photos=()):
        self.seed, self.discs, self.photos = seed, discs, list(photos)

    def __iter__(self):
        info = get_worker_info()
        cv2.setNumThreads(1)
        rng = np.random.default_rng([self.seed, info.id if info else 0])
        photos = [p for p in self.photos if p[0].shape[0] == strip_size(self.discs)[1]]
        while True:
            if photos and rng.random() < 0.5:
                image, label = photos[int(rng.integers(len(photos)))]
                image = np.clip(image.astype(np.float32) * rng.uniform(0.7, 1.3) + rng.normal(0, 4, image.shape), 0, 255).astype(np.uint8)
                if rng.random() < 0.5:
                    image = image[:, ::-1].copy()
            else:
                image, label = paint(rng, self.discs)
            yield torch.from_numpy(image.transpose(2, 0, 1).copy()), torch.from_numpy(label.astype(np.int64))


def normalize(x):
    return (x.float() - 127.5) / 63.75


def evaluate(net, samples, discs):
    """按“第几片是什么”打分"""
    count = {'good_wrong': 0, 'good': 0, 'missing_found': 0, 'missing': 0, 'burnt_found': 0, 'burnt': 0, 'unseen': 0}
    with torch.no_grad():
        for image, label in samples:
            score = torch.softmax(net(normalize(torch.from_numpy(image.transpose(2, 0, 1).copy())[None])), 1)[0, :, :, 0].numpy()
            r = decode(score, discs)
            count['unseen'] += not r['seen']
            rows = np.flatnonzero(label != NONE)
            truth = [int(np.bincount(k).argmax()) for k in np.array_split(label[rows], discs)]
            for i, t in enumerate(truth, 1):
                name = {GOOD: 'good', MISSING: 'missing', BURNT: 'burnt'}[t]
                count[name] += 1
                if t == GOOD:
                    count['good_wrong'] += i in r['missing'] or i in r['burnt']
                else:
                    count[name + '_found'] += i in r[name]
    return count


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', default='insulator.onnx')
    parser.add_argument('--steps', type=int, default=3000)
    parser.add_argument('--batch', type=int, default=64)
    parser.add_argument('--discs', type=int, default=14, help='一串有几片。片数不同的线路也能用，只是训练时按这个数画')
    parser.add_argument('--photos', default='', help='真的照片所在的文件夹')
    parser.add_argument('--workers', type=int, default=4)
    parser.add_argument('--seed', type=int, default=1)
    args = parser.parse_args()
    torch.manual_seed(args.seed)

    photos = load_photos(args.photos) if args.photos else []
    print(f'真的照片 {len(photos)} 张', flush=True)
    data = iter(DataLoader(Painted(args.seed, args.discs, photos), args.batch, num_workers=args.workers))
    rng = np.random.default_rng(12345)
    test = [paint(rng, args.discs) for _ in range(600)]
    net = Net()
    print('参数', sum(p.numel() for p in net.parameters()), flush=True)
    optimizer = torch.optim.AdamW(net.parameters(), 3e-3, weight_decay=1e-2)
    schedule = torch.optim.lr_scheduler.OneCycleLR(optimizer, 6e-3, total_steps=args.steps, pct_start=0.15)
    loss_of = nn.CrossEntropyLoss(torch.tensor([0.6, 1.0, 2.0, 2.0]), label_smoothing=0.03)
    start, mean = time.time(), None
    for step in range(1, args.steps + 1):
        image, label = next(data)
        net.train()
        loss = loss_of(net(normalize(image))[..., 0], label)
        optimizer.zero_grad()
        loss.backward()
        optimizer.step()
        schedule.step()
        mean = loss.item() if mean is None else 0.98 * mean + 0.02 * loss.item()
        if step % 250 == 0 or step == args.steps:
            net.eval()
            c = evaluate(net, test, args.discs)
            print(f'{step:5d} 步 {time.time() - start:5.0f} s 损失 {mean:.3f} 缺片找到 {c["missing_found"]}/{c["missing"]} '
                  f'烧黑找到 {c["burnt_found"]}/{c["burnt"]} 好的认错 {c["good_wrong"]}/{c["good"]} 没看清 {c["unseen"]}/{len(test)}', flush=True)
    net.eval()
    width, height = strip_size(args.discs)
    torch.onnx.export(net, torch.zeros(1, 3, height, width), args.output, opset_version=11, input_names=['strip'], output_names=['score'], dynamo=False)
    print('写了', args.output)


if __name__ == '__main__':
    main()
