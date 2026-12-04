# LT-SLAM

LT-SLAM 使用锚点因子优化参考与查询会话。实现与统一入口见 [地图对齐说明](../../../../docs/2.map_merge.md)。

## 构建

```bash
WS_DIR="$(git rev-parse --show-toplevel)"
cd "$WS_DIR"
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
colcon build --executor sequential --packages-select ltslam
source "$WS_DIR/install/setup.bash"
```

使用工作区统一的 GTSAM 配置，同时需要 PCL、OpenCV 和 OpenMP。

## 通用运行

```bash
LTSLAM_CONFIG="/path/to/ltslam.yaml"
ros2 launch ltslam run.launch.py params_file:="$LTSLAM_CONFIG"
```

从 `$(ros2 pkg prefix --share ltslam)/config/params.yaml` 复制参数模板。设置 `sessions_dir`、`central_sess_name`、`query_sess_name` 和新的 `save_directory`。输入会话需要局部 PCD、SC 描述子和 g2o 位姿图。运行完成后保存 KITTI 轨迹。要直接生成下游清单，可用 [SessionAlign](../../SessionAlign/README.md)。

<a id="parameters"></a>
## 参数说明

运行命令为 `ros2 launch ltslam run.launch.py params_file:=<ROS参数YAML> rviz:=false`。
`params_file` 默认包内 `config/params.yaml`，`rviz` 默认 `false`。
建议先复制模板，再将输入、输出路径改为实际目录。

| YAML 参数 | 模板值 | 含义 |
| --- | --- | --- |
| `sessions_dir` | 示例路径 | 两个 Session 的共同父目录 |
| `central_sess_name` / `query_sess_name` | 示例名称 | 参考、查询子目录名，必须与真实名称一致 |
| `save_directory` | 示例路径 | 对齐结果输出目录，重跑使用新路径 |
| `loopFitnessScoreThreshold` | `0.7` | ICP 平均平方距离上限，平方米，越小越严格 |
| `scSubmapKeyframes` | `5` | SC 候选参考关键帧两侧累积的扫描数 |
| `scIcpMaxCorrespondenceDistance` | `2.0` | 按 SC yaw 初始化后，ICP 最大对应距离，米 |
| `kNumSCLoopsUpperBound` | `1000` | SC 回环约束预算上限 |
| `kNumRSLoopsUpperBound` | `0` | RS 补充约束预算，`0` 关闭 |
| `numberOfCores` | `16` | 主并行步骤线程数；工具函数仍有固定 8 线程的独立循环 |
| `is_display_debug_msgs` | `false` | 调试信息开关 |

这些值是仓库模板值，不是节点内所有参数的硬编码默认值。
下游需要统一清单时使用 [SessionAlign 的执行方法](../../SessionAlign/README.md#parameters)，
并在任务中设置 `method: ltslam` 与 `algorithm_config`。
