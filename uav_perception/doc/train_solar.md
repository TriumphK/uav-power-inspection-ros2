## train_solar.py
训练判断光伏组件的小网络：输入是一块组件的红外小图，输出是正常、热斑、二极管导通、碎了、有遮挡。不用显卡。

```bash
pip install torch --index-url https://download.pytorch.org/whl/cpu
pip install onnx
# 真的红外图，20000 张，MIT 许可
git clone https://github.com/RaptorMaps/InfraredSolarModules
unzip InfraredSolarModules/*.zip -d 解开的文件夹
cd uav_perception
python3 scripts/train_solar.py 解开的文件夹/InfraredSolarModules --output models/solar.onnx
```

- 用的是 Raptor Maps 公开的数据：有人机、无人机拍的真的电站，每块组件一张 24 × 40 的灰度图。这个仓库里只放了练好的网络，没有放图
- 原来 12 类，并成 5 类。“整块没有发电”单看一块和正常的一样，要和旁边的比温度，所以并到正常里，由程序去比
- 另外掺一些画出来的，像仿真里那样没有模糊、温度一级一级的
- 每一类留五分之一考试，训练时不用。练完会打印考试成绩，和只用规则的比

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `data` | | 解开以后的文件夹，里面有 `module_metadata.json` 和 `images` |
| `--output` | `solar.onnx` | 存成哪个文件 |
| `--epochs`、`--batch` | `150`、`128` | 过几遍、每步几张。四核电脑大约四十分钟 |
| `--painted` | `0.2` | 掺多少画出来的 |
| `--seed` | `3` | 随机种子。仓库里的网络就是按默认值练的 |

### 现在这个网络的成绩
9.6 万个参数。拿没有训练过的 3995 张真的红外图考，每一类认对多少：

| | 正常 | 热斑 | 二极管导通 | 碎了 | 有遮挡、脏了 | 总的 |
| --- | --- | --- | --- | --- | --- | --- |
| 网络 | 96.1% | 70.4% | 95.8% | 71.3% | 67.1% | 86.0% |
| 只用规则：看三个三分之一差多少、最热的地方突出多少 | 73.0% | 66.3% | 63.5% | 分不出来 | 分不出来 | 57.0% |

- 认混的大多是热斑、碎了、有遮挡这三类，单看一张 24 × 40 的红外小图，人也不好分。飞的时候还有可见光、还能和旁边的组件比温度，会准一些，但是**没有真的成对的照片可以考**
- 有遮挡的有 15% 被当成正常：影子很淡的那些
- 别人在同一批图上分 12 类，报的是 [88% 到 92.5%](https://arxiv.org/html/2503.02128v1)。分法不一样，不能直接比

换好以后先检查：

```bash
python3 -m pytest test/test_perception.py -k solar
```
