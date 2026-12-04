# solid_multi_session：SOLiD 跨会话对齐

```bash
source install/setup.bash
ros2 launch solid_multi_session align.launch.py \
  sessions:="/absolute/path/to/reference /absolute/path/to/query" \
  config:="$(ros2 pkg prefix --share solid_multi_session)/config/lidar.yaml" \
  save_dir:=/absolute/path/to/new_alignment rviz:=false
```

`sessions` 第一项为参考；该原生入口按空格拆分路径，因此会话路径本身不能含空格。
`config` 是算法 YAML，`save_dir` 是新输出目录，`rviz` 控制结果显示。
检索、ICP 验证、变换一致性和图优化参数见 [SOLiD 参数表](../../../README.md#parameters)。
需要下游 Removert/BA 清单时，用 [SessionAlign](../../../../../Lifelong/SessionAlign/README.md#parameters)
的 `method: solid` 调用。
