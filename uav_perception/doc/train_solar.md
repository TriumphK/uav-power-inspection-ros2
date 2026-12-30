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
| `--epochs`、`--batch` | `60`、`128` | 过几遍、每步几张 |
| `--painted` | `0.2` | 掺多少画出来的 |
| `--seed` | `1` | 随机种子 |

### 现在这个网络的成绩
SOLAR_SCORE

换好以后先检查：

```bash
python3 -m pytest test/test_perception.py -k solar
```
