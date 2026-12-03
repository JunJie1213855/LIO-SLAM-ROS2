# btc_loop — ROS 2 multi-session map merging

This package builds two offline executables: `rgb_multi_mapping` merges
PCD/pose sessions with geometric descriptors and GTSAM optimization;
`load_cloud_show` displays the corrected scans and writes `result.pcd`.

```bash
export WS=/absolute/path/to/LIO-SLAM-ROS2
export DATASET=/absolute/path/to/lamm_sessions
source /opt/ros/humble/setup.bash
cd "$WS"
colcon build --packages-select btc_loop --executor sequential
source "$WS/install/setup.bash"

ros2 launch btc_loop rgb_multi_mapping.launch.py \
  root_dir:="$DATASET" data_num:=2 rviz:=true
ros2 launch btc_loop load_cloud.launch.py \
  root_dir:="$DATASET" load_dir:="$DATASET" data_num:=2 rviz:=true
```

Use `rviz:=false` for batch processing. See the [LAMM README](../README.md)
for dependencies, scan numbering, pose format, coordinate conventions and
algorithm configuration. Only ROS 2 `.launch.py` files and `ros2.rviz`
are retained as launch/visualization entry points.
