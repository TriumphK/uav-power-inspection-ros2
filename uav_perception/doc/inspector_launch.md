## inspector_launch.py
机载识别，每架一个 [inspector_node.py](inspector_node.md)。巡检的 launch 会启动它，单独用时：

```bash
ros2 launch uav_perception inspector_launch.py uavs:=3
```

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `uavs`、`first` | `3`、`1` | 几架、从几号开始 |
| `model` | `x500` | 相机装在哪里，读 `config/` 里同名的 yaml；站点要云台时读 `x500_gimbal.yaml` |
| `site` | `line_220kv` | 站点，设备在哪里从里面读 |
| `folder` | `~/uav_inspection` | 图片存在机载电脑的哪里 |
| `shots` | `2` | 每次停下来看几张。抵近看叶片最少三张 |
| `save_normal` | `false` | `true`：正常的也留图。温度、表、刀闸的图总是留着，要等看完了和别的比，才知道正不正常 |
