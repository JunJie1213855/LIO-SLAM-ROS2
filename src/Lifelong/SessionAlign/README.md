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

## 桌面界面

在桌面终端加载工作区环境后运行：

```bash
ros2 run session_align session_align_gui
```

在窗口中选择 LT-SLAM 或 SOLiD，添加会话并将参考会话放在首项，再选择新输出目录。点击「开始对齐」后，窗口会显示实时日志以及各会话是否对齐、帧数和约束数。点击「查看点云」会打开独立的 Open3D 窗口。也可直接打开旧结果查看，无需再次计算。

```bash
ros2 run session_align session_align_gui --config "$RUN_DIR/align.yaml"
ros2 run session_align session_align_gui --alignment "$RUN_DIR/aligned/alignment.yaml"
```

以上两条命令任选其一，`RUN_DIR` 指向对应任务目录。界面需要 Python 的 Tk（Ubuntu 下为 `python3-tk`）。查看点云时，同一 Python 环境还需要 Open3D。选择已存在的输出目录时，界面会提示换一个目录。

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

ros2 run session_align session_align --config "$RUN_DIR/align.yaml"
python3 "$WS_DIR/tools/view_ltmapper.py" --alignment "$RUN_DIR/aligned/alignment.yaml"
```

默认配置见 [align.yaml](config/align.yaml)。可在运行用的 YAML 中加 `algorithm_config` 指向自己的后端参数文件。输出目录每次使用新路径。查看器需要 Open3D。
