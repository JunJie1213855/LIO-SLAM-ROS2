# SessionAlign

统一启动离线会话对齐、Removert 地图更新和 HBA/BALM2 优化。对齐支持 SOLiD 和 LT-SLAM。输入格式和算法差异见 [地图对齐实现](../../../docs/2.map_merge.md)。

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

配置首个 Session 为参考会话。可添加 `algorithm_config` 指定后端参数。所有阶段的相对路径以各自传给 `config:=...` 的 YAML 所在目录为准，`output_dir` 应指向尚未存在的目录。 [对齐配置模板](config/align.yaml)

## 阶段交接

| Launch | 任务 YAML 的必填字段 | 输出清单 |
| --- | --- | --- |
| `align.launch.py` | `method`、`sessions`、`output_dir` | `<output_dir>/alignment.yaml` |
| `update.launch.py` | `alignment`、`output_dir` | `<output_dir>/update.yaml` |
| `ba.launch.py` | `update`、`method`、`output_dir` | `<output_dir>/ba.yaml` |

地图更新的 `alignment` 指向对齐清单，BA 的 `update` 指向地图更新产出的清单。任务 YAML 用于传入参数，结果目录中的同名清单用于阶段交接。 [地图更新模板](config/update.yaml) · [BA 模板](config/ba.yaml)

默认开启 RViz。结果显示后可关闭 RViz 结束 launch。关闭 RViz 时若仍在计算，任务会继续到完成。三个入口均接受 `rviz:=false`。BALM2 任务可设置 `visualization: live` 查看迭代，HBA 使用 `after`。 [完整串联示例](../../../docs/quickstart.md#用-removert-更新地图再运行-ba)

## 查看已有 Session 或对齐结果

下面两个命令任选其一。单段查看使用 Session 的 `Scans/` 和 `optimized_poses.txt`，叠加查看使用 `alignment.yaml` 中记录的对齐位姿。

```bash
ros2 launch session_align view.launch.py session:="$SESSIONS/session-1"
ros2 launch session_align view.launch.py alignment:="$RUN/aligned/alignment.yaml"
```
