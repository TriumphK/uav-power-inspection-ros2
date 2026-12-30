## train_feeder.py
训练台风后看馈线的两个小网络。不用显卡，四核电脑上每个大约一个半小时。

- `pole` 看杆子：立着、断了、倒了、没有杆子；杆根、杆梢、断口在图上哪里
- `wire` 看一小段导线：还剩几根，有没有树倒在上面，有没有挂东西

```bash
pip install torch --index-url https://download.pytorch.org/whl/cpu
pip install onnx
cd uav_perception
python3 scripts/train_feeder.py --net pole --steps 7000 --seed 1 --output models/pole.onnx
python3 scripts/train_feeder.py --net wire --steps 11000 --seed 2 --output models/wire.onnx
```

训练的图是边训练边画的（[feeder_painter.py](../uav_perception/feeder_painter.py)）：从无人机上斜着往下看一小段线路，杆子的粗细颜色、歪多少、断在哪里、树、彩钢瓦、路、水塘、光照、影子都随便变。画好以后和飞的时候一样按位姿拉正，位姿故意差一点。它和仿真里的场景是两套画法，没有共用代码。**没有见过真的灾后照片**：公开的很少，许可也不清楚。

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `--net` | | `pole` 或者 `wire`，必须写 |
| `--output` | `pole.onnx`、`wire.onnx` | 存成哪个文件 |
| `--steps`、`--batch` | `9000`、`24` | 训练几步、每步几张 |
| `--workers`、`--seed` | `4`、`1` | 几个进程画图、随机种子。仓库里的网络就是按上面两条命令练的 |

### 现在这两个网络的成绩
考卷是另外画的，一张一张单独看。

看杆子的，160967 个参数，633 KB，1502 张：

| | 立着 | 断了 | 倒了 | 没有杆子 |
| --- | --- | --- | --- | --- |
| 认对 | 98.6% | 96.6% | 89.8% | 96.1% |

- 杆根、杆梢点偏了多少：一半在 9 cm 以内，九成在 29 cm 以内
- 在图上歪多少度：一半差不到 0.2 度，九成差不到 0.7 度。换算到空间里，还要加上飞机自己位置、姿态的误差
- 倒了的有 8% 看成立着：正好朝着相机、背着相机倒的，单看一张分不出来。飞过去的路上会拍到好几张，从不同的地方看，合起来投票

看导线的，222374 个参数，872 KB，每张是 6 m 长的一小段：

| | 看出来 | 误报 |
| --- | --- | --- |
| 少了线 | 76.5% | 4.0% |
| 有树 | 70.2% | 1.2% |
| 挂了东西 | 75.7% | 0.6% |

- 只断一根的，网络有一半看不出来：导线在图上不到一个像素宽，后面是草地、马路，还有影子。所以剩几根线主要不听它的，由 [feeder.py](../uav_perception/feeder.py) 的 `count_wires` 照着三根线该在的位置一根一根地数，数不准的时候才听它的
- 树、挂在线上的东西靠它认。同一段要好几张都这么说才算，报了还要抵近再看
- 服务器的 CPU 上，看一基杆 5.2 ms，看一小段导线 2.7 ms

### 换成真的照片
先拿自己飞的照片抽查，再决定要不要重新训练：
- 杆子：用 [feeder.py](../uav_perception/feeder.py) 的 `pole_patch` 把每基杆拉正，存成小图，标上是哪一种、杆根杆梢在哪里
- 导线：用 `wire_patch`，标上剩几根、有没有树、有没有东西
- 训练程序现在只会用画的图，要在 `Painted.samples` 里加上读照片的几行

换好以后先检查：

```bash
python3 -m pytest test/test_perception.py -k feeder
```
