# Scan Context 描述子与 ROS 2 提取器

工作区位置为 `src/Descriptor/SC`，ROS 包名为 `scancontext_ros2`。`cpp/module/Scancontext` 提供 SC 描述子生成、检索与 yaw 估计；RPGO 编译引用这里的核心源码。独立 ROS 节点只做描述子提取，不执行回环配准、图优化或 session 录制。

## 构建

在工作区根目录、已加载 ROS 2 环境的终端执行：

```bash
colcon build --executor sequential --packages-select scancontext_ros2
source install/setup.bash
```

## 提取与查看

```bash
ros2 launch scancontext_ros2 scancontext_extract.launch.py \
  input_topic:=/unilidar/cloud \
  output_dir:="$PWD/maps/sc_$(date +%Y%m%d_%H%M%S)"
```

另一个已加载环境的终端发布点云或播放包含该话题的 bag。节点保存 `scancontext_0.csv` 等逐帧矩阵，并发布 `/scancontext/image`。需要 RViz 时，将 launch 文件改为 `visualize_descriptors.launch.py`，参数相同。

只提取描述子不会产生局部关键帧、连续 ID 与位姿图。需要用于 SOLiD / LT-SLAM 合并的完整数据，使用 [Quickstart 的 session 录制流程](../../../docs/quickstart.md#2-unitree分别录制两个无单会话回环的-session)。SOLiD 录制器已生成兼容 `SCDs/`，不需要再运行此提取器补文件。

## 当前集成边界

- RPGO 使用这里的 SC 核心；LT-SLAM 当前仍使用其源码树中的 SC 实现。
- RPGO 通过 `descriptor` 选择 SC 或 SOLiD。LT-SLAM 的检索仍使用 SC。
- 多会话对齐与地图更新见 [LT-Mapper 指南](../../../docs/lt_mapper_lifelong.md)。
