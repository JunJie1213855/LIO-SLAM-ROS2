# btc_loop — ROS 2 multi-session map merging

This package builds two offline executables: `rgb_multi_mapping` merges
PCD/pose sessions with geometric descriptors and GTSAM optimization;
`load_cloud_show` displays the corrected scans and writes `result.pcd`.

```bash
export WS=/absolute/path/to/LIO-SLAM-ROS2
export DATASET=/absolute/path/to/lamm_sessions
export LAMM_CONFIG="$WS/src/Lifelong/LAMM/btc_test-master/config/merge_outdoor.yaml"
source /opt/ros/humble/setup.bash
cd "$WS"
colcon build --packages-select btc_loop --executor sequential
source "$WS/install/setup.bash"

ros2 launch btc_loop rgb_multi_mapping.launch.py \
  root_dir:="$DATASET" data_num:=2 is_body:=true \
  setting_path:="$LAMM_CONFIG" icp_threshold:=0.3 rviz:=true
ros2 launch btc_loop load_cloud.launch.py \
  root_dir:="$DATASET" load_dir:="$DATASET" data_num:=2 \
  is_body:=true is_rgb:=false setting_path:="$LAMM_CONFIG" rviz:=true
```

Use `rviz:=false` for batch processing. See the [LAMM README](../README.md)
for dependencies, scan numbering, pose format, coordinate conventions and
algorithm configuration. The commented starting configuration is
[`config/merge_outdoor.yaml`](config/merge_outdoor.yaml); parameter meanings and
portable experiment commands are explained in the
[LAMM configuration guide](../README.md#合并配置文件与参数说明).
The example uses local-frame scans (`is_body:=true`); use `false` for scans
already in the session map frame. The result viewer uses `viewer.rviz`.
