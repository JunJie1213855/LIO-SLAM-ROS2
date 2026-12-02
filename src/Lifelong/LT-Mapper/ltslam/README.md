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
