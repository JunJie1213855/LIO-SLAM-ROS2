# Scan Context 描述子与 ROS 2 提取器

工作区位置为 `src/Descriptor/SC`，ROS 包名为 `scancontext_ros2`。`cpp/module/Scancontext` 提供 SC 描述子生成、检索与 yaw 估计；RPGO 和 OpenLMM 编译引用这里的核心源码。独立 ROS 节点只做描述子提取，不执行回环配准、图优化或 session 录制。

## 构建

独立提取器是可选包。需要时在工作区根目录显式构建。

```bash
WS_DIR="$(git rev-parse --show-toplevel)"
cd "$WS_DIR"
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
colcon build --executor sequential --packages-select scancontext_ros2 --packages-skip
source "$WS_DIR/install/setup.bash"
```

## 提取与查看

```bash
CLOUD_TOPIC="/points_raw"
SC_OUTPUT="$(mktemp -d)"
ros2 launch scancontext_ros2 scancontext_extract.launch.py \
  input_topic:="$CLOUD_TOPIC" \
  output_dir:="$SC_OUTPUT"
```

另一个已加载环境的终端设置 `BAG_DIR="/path/to/rosbag2_directory"`，运行 `ros2 bag play "$BAG_DIR"`，或发布同一话题的实时点云。节点保存 `scancontext_0.csv` 等逐帧矩阵，并发布 `/scancontext/image`。需要 RViz 时，将 launch 文件改为 `visualize_descriptors.launch.py`，参数相同。

只提取描述子不会产生局部关键帧、连续 ID 与位姿图。需要用于 SOLiD / LT-SLAM 合并的完整数据，使用 [Quickstart 的 session 录制流程](../../../docs/quickstart.md#录制两段-session)。RPGO 与旧版 SOLiD 录制器均会保存兼容的 `SCDs/`。

## 当前集成边界

- RPGO 和 OpenLMM 使用这里的 SC 核心；LT-SLAM 当前仍使用其源码树中的 SC 实现。
- `SCManager()` 保持 20 环、60 扇区、80 m 半径和 2 m 高度偏移；`SCManager(rings, sectors, radius, height=2.0)` 支持运行时几何参数。OpenLMM 的参数转换、动态插件入口与构建保留在其项目内，见 [共享描述子说明](../../Lifelong/uni-mapper/README.md#shared-descriptor-algorithms)。
- RPGO 通过 `descriptor` 选择 SC 或 SOLiD。LT-SLAM 的检索仍使用 SC。
- 多会话对齐与地图更新见 [LT-Mapper 指南](../../../docs/3.lifelong_removert.md)。

<a id="parameters"></a>
## 执行参数说明

| Launch 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `input_topic` | `/points_raw` | `sensor_msgs/PointCloud2` 输入话题 |
| `output_dir` | `/tmp/scancontext_descriptors` | 逐帧 SC 矩阵 CSV 的输出目录 |
| `rviz_config` | 包内 SC RViz 配置 | 仅 `visualize_descriptors.launch.py` 接受，指定显示布局 |

两个入口的命令分别为：

```bash
source install/setup.bash
ros2 launch scancontext_ros2 scancontext_extract.launch.py \
  input_topic:=/unilidar/cloud output_dir:=/absolute/path/to/sc_output
# 需要图像窗口时改用下面的入口，两者任选一个
ros2 launch scancontext_ros2 visualize_descriptors.launch.py \
  input_topic:=/unilidar/cloud output_dir:=/absolute/path/to/sc_output
```

独立提取器没有 `descriptor:=`、回环门槛或图优化参数。
用于在线回环的 SC 候选数量、距离门槛和几何验证在 [RPGO](../../RPGO/README.md#parameters) 配置，
OpenLMM 的描述子几何在其 JSON 配置中设置。
