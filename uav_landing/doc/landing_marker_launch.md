## landing_marker_launch.py
认停机坪的标识，每架一个 [landing_marker_node](landing_marker_node.md)。

```bash
ros2 launch uav_landing landing_marker_launch.py uavs:=3
```

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `uavs`、`first` | `3`、`1` | 几架、从几号开始 |
| `model` | `x500` | 相机装在哪里，读 `config/` 里同名的 yaml |
| `site` | `line_220kv` | 标识的边长从站点配置里读 |
| `always` | `false` | `true`：不降落时也一直看 |
| `publish_image` | `false` | `true`：发布 `/uavN/down/marked`，图上标出找到的标识中心 |
| `use_sim_time` | `true` | 真机上改成 `false` |
