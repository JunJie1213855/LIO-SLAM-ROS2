# GLIM ROS 2 接口

此目录由父级 `glim` 包统一构建，不再是独立 ROS 包。

安装 GLIM 的依赖，并将 `src/Lifelong/glim/COLCON_IGNORE` 改名为 `COLCON_IGNORE.disabled` 后，在仓库内构建。运行示例任选其一。

```bash
WS_DIR="$(git rev-parse --show-toplevel)"
cd "$WS_DIR"
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
colcon build --executor sequential --packages-select glim
source "$WS_DIR/install/setup.bash"
```

```bash
BAG_DIR="/path/to/rosbag2_directory"
DUMP_DIR="/path/to/glim_dump"
GLIM_CONFIG_DIR="$(ros2 pkg prefix --share glim)/config"

ros2 run glim glim_rosnode --ros-args -p config_path:="$GLIM_CONFIG_DIR"
ros2 run glim glim_rosbag "$BAG_DIR"
ros2 run glim offline_viewer "$DUMP_DIR" --config_path "$GLIM_CONFIG_DIR"
ros2 run glim map_editor "$DUMP_DIR"
```

组件为 `glim::GlimROS`，组件资源归属 `glim`。头文件仍使用 `glim_ros/...`，运行库仍为 `libglim_ros.so` 和 `librviz_viewer.so`，原有话题、配置键不变。RViz 配置安装在 `share/glim/rviz`。非 ROS 构建不编译此目录。

详细流程见 [工作区 Quickstart](../../../../docs/quickstart.md#六glim-多会话合并可选)。
