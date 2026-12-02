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

python3 "$WS_DIR/tools/session_map.py" update \
  --alignment "$ALIGNMENT_FILE" --params-file "$REMOVERT_CONFIG" --output "$UPDATE_DIR"
```

从安装包的 `config/params_ltmapper.yaml` 复制参数模板。检查雷达视场、参考会话帧范围和 `keyframe_gap`，脚本会根据清单自动填入扫描与位姿路径。

## 查看变化点云

安装了 Python Open3D 的桌面环境上，可以直接查看已有输出。给 `session_map.py update` 追加 `--view` 可在保存后自动打开窗口。

```bash
python3 "$WS_DIR/tools/view_removert.py" --update "$UPDATE_DIR"
```

右侧图层可单独显示 HD（紫色）、LD（蓝色）、Strong PD（绿色）、Strong ND（红色）、Weak PD（黄色）、Weak ND（橙色）和灰色的更新地图。空图层会禁用，未导出的 PCD 会标记为 `Not exported`。查看大地图时可通过 `--voxel` 调整显示降采样，`0` 显示全部有效点。

## 原生 ROS 2 启动

也可以在原生 ROS 参数 YAML 中指定两个扫描目录、对应位姿、传感器外参及输出目录，再使用以下入口。

```bash
NATIVE_CONFIG="/path/to/native_removert.yaml"
ros2 launch removert run_ltmapper.launch.py params_file:="$NATIVE_CONFIG" rviz:=true
```
