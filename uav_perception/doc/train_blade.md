## train_blade.py
训练看叶片表面的小网络：输入是拉平了的一条叶片，每 4 cm 见方给一个判断：不是叶片、好的、腐蚀、裂纹、雷击、油污。不用显卡。

```bash
pip install torch --index-url https://download.pytorch.org/whl/cpu
pip install onnx
cd uav_perception
python3 scripts/train_blade.py --output models/blade.onnx
```

训练的图是边训练边画的（[blade_painter.py](../uav_perception/blade_painter.py)）：不同的颜色、光照、影子、背景，叶片上还有警示带、编号、接闪器、雨痕这些不是缺陷的东西。它和仿真里叶片的贴图是两套画法，没有共用代码。**没有见过真的照片**，公开的叶片缺陷照片很少，许可也不清楚。

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `--output` | `blade.onnx` | 存成哪个文件 |
| `--steps`、`--batch` | `9000`、`10` | 训练几步、每步几张 |
| `--size` | `320 384` | 一张多高多宽，像素，1 cm 一个 |
| `--photos` | | 自己的照片所在的文件夹 |
| `--workers`、`--seed` | `4`、`1` | 几个进程画图、随机种子 |

### 现在这个网络的成绩
BLADE_SCORE

### 加上自己的照片
一张 `名字.png`，配一张一样大的灰度图 `名字_label.png`：
- `名字.png` 是拉平以后的叶片，竖着，1 cm 一个像素。飞过一次以后，用 [blade.py](../uav_perception/blade.py) 的 `BladeScan.flatten` 裁出来
- `名字_label.png` 每个像素写类别的编号：0 不是叶片，1 好的，2 腐蚀，3 裂纹，4 雷击，5 油污，255 不算

有了照片以后，训练时一半用照片、一半用画的。换好以后先检查：

```bash
python3 -m pytest test/test_perception.py -k blade
```
