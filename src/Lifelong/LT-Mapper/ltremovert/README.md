# LT-Removert

ROS 2 包名为 `removert`。变化检测与稳定观测导出见 [实现说明](../../../../docs/3.lifelong_removert.md)。

## 构建

```bash
WS_DIR="$(git rev-parse --show-toplevel)"
cd "$WS_DIR"
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
colcon build --executor sequential --packages-select removert
source "$WS_DIR/install/setup.bash"
```

## 通用运行

已有 SessionAlign 清单时，使用下列命令。输出目录应尚不存在。

```bash
ALIGNMENT_FILE="/path/to/aligned/alignment.yaml"
REMOVERT_CONFIG="/path/to/removert.yaml"
UPDATE_DIR="/path/to/new/updated"

RUN_DIR="$(mktemp -d)"
cat > "$RUN_DIR/update.yaml" <<EOF
alignment: "$ALIGNMENT_FILE"
params_file: "$REMOVERT_CONFIG"
output_dir: "$UPDATE_DIR"
EOF
ros2 launch session_align update.launch.py config:="$RUN_DIR/update.yaml"
```

统一入口需要已构建的 `session_align` 包。RViz 默认展示更新地图和分类点云，追加 `rviz:=false` 可仅运行地图更新。请按实际数据配置雷达视场、参考会话帧范围和 `keyframe_gap`。对齐清单包含多个查询会话时，在任务 YAML 中用 `query` 指定会话名。 [Removert 参数模板](config/params_ltmapper.yaml)

成功后将 `$UPDATE_DIR/update.yaml` 交给 BA。这个文件与传入 launch 的任务 YAML 同名，它记录保存的稳定扫描和逐帧位姿。 [BA 运行示例](../../../../docs/quickstart.md#用-removert-更新地图再运行-ba)

## 原生 ROS 2 启动

也可以在原生 ROS 参数 YAML 中指定两个扫描目录、对应位姿、传感器外参及输出目录，再使用以下入口。

```bash
NATIVE_CONFIG="/path/to/native_removert.yaml"
ros2 launch removert run_ltmapper.launch.py params_file:="$NATIVE_CONFIG" rviz:=true
```
