## train_insulator.py
训练看绝缘子的小网络：输入是拉直了的一串，输出每一片是好的、缺了、还是烧黑了。不用显卡。

```bash
pip install torch --index-url https://download.pytorch.org/whl/cpu
pip install onnx
cd uav_perception
python3 scripts/train_insulator.py --output models/insulator.onnx
```

训练的图是边训练边画的（[string_painter.py](../uav_perception/string_painter.py)）：不同的伞裙颜色、光照、影子、模糊、斜着看、背景里的塔身和导线，没有用别人的照片。

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `--output` | `insulator.onnx` | 存成哪个文件 |
| `--steps`、`--batch` | `3000`、`64` | 训练几步、每步几张 |
| `--discs` | `14` | 一串有几片，按自己的线路填 |
| `--photos` | | 真的照片所在的文件夹 |
| `--workers`、`--seed` | `4`、`1` | 几个进程画图、随机种子 |

### 加上真的照片
一串一张 `名字.png`，配一个 `名字.txt`，从上往下一行一片，写 `good`、`missing` 或者 `burnt`。片数要和 `--discs` 一样。

png 要是拉直了的一条，这样裁：

```python
import cv2
from uav_perception.insulator import cut_line

photo = cv2.imread('照片.jpg')
strip, _ = cut_line(photo, (812, 240), (820, 905), 14)      # 第 1 片、第 14 片的中心在照片上的位置，像素
cv2.imwrite('1.png', strip)
```

有了照片以后，训练时一半用照片、一半用画的。

换好以后先检查：

```bash
python3 -m pytest test/test_perception.py -k insulator
```
