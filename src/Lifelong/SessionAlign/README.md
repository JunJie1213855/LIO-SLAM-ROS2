# SessionAlign

统一对齐入口，支持 SOLiD 和 LT-SLAM。输入格式、算法差异和输出清单见 [地图对齐实现](../../../docs/2.map_merge.md)。

## 构建

从本仓库内启动 Bash。ROS 安装在其他位置时，先设置 `ROS_SETUP`。

```bash
WS_DIR="$(git rev-parse --show-toplevel)"
cd "$WS_DIR"
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
colcon build --executor sequential --packages-up-to session_align
source "$WS_DIR/install/setup.bash"
```

## 通用运行

```bash
SESSIONS_DIR="/path/to/session_parent"
REFERENCE="reference"
QUERY="query"
RUN_DIR="$(mktemp -d)"
METHOD="ltslam"  # 也可用 solid

cat > "$RUN_DIR/align.yaml" <<EOF_ALIGN
method: $METHOD
sessions:
  - "$SESSIONS_DIR/$REFERENCE"
  - "$SESSIONS_DIR/$QUERY"
output_dir: "$RUN_DIR/aligned"
EOF_ALIGN

ros2 launch session_align align.launch.py config:="$RUN_DIR/align.yaml"
```

默认配置见 [align.yaml](config/align.yaml)。可在运行用的 YAML 中加 `algorithm_config` 指向自己的后端参数文件。输出目录每次使用新路径。默认使用 RViz 展示结果，追加 `rviz:=false` 可仅运行计算。

后续地图更新与 BA 使用同包的 `update.launch.py`、`ba.launch.py`，参数形式相同。配置样例见 [地图更新](config/update.yaml)、[BA](config/ba.yaml) 和 [Quickstart](../../../docs/quickstart.md#用-removert-更新地图再运行-ba)。
