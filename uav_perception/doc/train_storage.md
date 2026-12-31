## train_storage.py
训练看储能站的两个小网络。不用显卡，四核电脑上每个大约一个小时到一个半小时。

- `smoke` 看烟：整幅图分成 32 × 24 格，每一格有没有烟
- `door` 看舱门：一扇门拉正成一小块，开着还是关着

```bash
pip install torch --index-url https://download.pytorch.org/whl/cpu
pip install onnx
cd uav_perception
python3 scripts/train_storage.py --net smoke --steps 7000 --seed 2 --output models/smoke.onnx
python3 scripts/train_storage.py --net door --steps 6000 --seed 3 --output models/door.onnx
```

训练的图是边训练边画的（[storage_painter.py](../uav_perception/storage_painter.py)）：从无人机上斜着往下看几个电池舱，舱的大小颜色、门的样子、开多大、烟的浓淡颜色形状、地面、光照、影子都随便变。白花花的水泥地、积水、天上的云也画，让它知道白的不一定是烟。它和仿真里的场景是两套画法，没有共用代码。**没有见过真的照片。**

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `--net` | | `smoke` 或者 `door`，必须写 |
| `--output` | `smoke.onnx`、`door.onnx` | 存成哪个文件 |
| `--steps` | `8000` | 训练几步 |
| `--batch` | `smoke` 24，`door` 64 | 每步几张 |
| `--workers`、`--seed` | `4`、`1` | 几个进程画图、随机种子。仓库里的网络就是按上面两条命令练的 |

### 现在这两个网络的成绩
考卷是另外画的 1500 张，一张一张单独看。

看烟的，175729 个参数，690 KB：

| | 看出来 | 误报 |
| --- | --- | --- |
| 一张图上有没有烟 | 70.6%（211 张） | 0.4%（1095 张） |
| 一格一格地比 | 64.8% | 0.3% |

- 漏掉的大多是很淡的烟，单看一张照片，人也不好分。宁可漏一点也不乱报：报一次险情，几架都要撤
- Gazebo 里把烟调成从深灰到白的四种亮度，隔着 11 m、28 m 各看一张，都看得出来；最黑的那种在 28 m 外很勉强
- 巡检时每次拍两张，每个舱从两个角各看一次；只有一张像是有烟的，马上再看一次

看舱门的，90833 个参数，357 KB：

| | 认成关着 | 说不清 | 认成开着 |
| --- | --- | --- | --- |
| 关着的 2321 扇 | 98.1% | 0.9% | 1.0% |
| 开着的 752 扇 | 2.0% | 1.9% | 96.1% |

- 开了 18 度以上算开着，4 度以内算关着；中间的训练时不算分
- 服务器的 CPU 上，看一次烟 2.8 ms，看一扇门 0.2 ms

### 用真的照片之前
- 烟：先拍一批自己站上没有冒烟的，早晚、阴晴、有雾、有扬尘、下过雨的都要有，看它误报多少；冒烟的可以用消防演习的发烟机拍
- 只看一张照片，淡的烟、远处的烟、和白墙分不开的烟都会漏。真的要用，最好看几秒录像：烟会动
- 舱门：把每扇门用 [storage.py](../uav_perception/storage.py) 的 `door_patch` 拉正存成小图，抽查一遍。虚掩着、只开一条缝的分不出来

换好以后先检查：

```bash
python3 -m pytest test/test_perception.py -k storage
```
