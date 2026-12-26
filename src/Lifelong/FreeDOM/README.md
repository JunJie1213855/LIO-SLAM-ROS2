# FreeDOM

[![arXiv](https://img.shields.io/badge/arXiv-2504.11073-b31b1b?logo=arxiv&logoColor=b31b1b)](https://arxiv.org/abs/2504.11073)
[![Video](https://img.shields.io/badge/Video-Youtube-ff0000?logo=youTube&logoColor=ff0000)](https://youtu.be/5w5p5S4NJ4E)
[![Video](https://img.shields.io/badge/Video-Bilibili-00a1d6?logo=bilibili&logoColor=00a1d6)](https://www.bilibili.com/video/BV1tg5vzeE8d/?share_source=copy_web&vd_source=3ece63e96c4dbae46c3c2b13028ec6c8)

![Overview of FreeDOM](./images/framework.png)

**FreeDOM** is an online dynamic object removal framework for static map construction based on conservative free space estimation. With FreeDOM, you can create static voxel and pointcloud map in real-time, free from dynamic object interference.

## 1. Build (ROS 2 Humble)

This package has been ported from ROS 1 to ROS 2 Humble using `ament_cmake`. It is
built as part of this workspace:
```bash
cd /path/to/LIO-SLAM-ROS2
source /opt/ros/humble/setup.bash
MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 \
  colcon build --packages-select freedom --symlink-install --executor sequential
source install/setup.bash
```

The main ROS 2 dependencies are `rclcpp`, `tf2`, `tf2_ros`, `sensor_msgs`,
`geometry_msgs`, `visualization_msgs`, `std_msgs`, `pcl_conversions`, and
`cv_bridge`, plus `ament_index_cpp` and `yaml-cpp` for the offline tool;
PCL, OpenCV, and Eigen3 are also required.

The build also produces `freedom_offline` for processing a recorded RPGO
Session; see [Offline Session processing](#3-offline-session-processing).

## 2. Run
Run experiments on the SemanticKITTI dataset:
```bash
source install/setup.bash
ros2 launch freedom run_freedom.launch.py
ros2 bag play DATASET
```
All rosbags can be found [here](https://drive.google.com/drive/folders/1fIDHxXvzVftwmE3uOejQGbytoBfeMTMA?usp=sharing). To run experiments on other datasets (HeLiMOS, Indoor), pass another parameter file with `config:=` and adjust the frames/topic if needed:
```bash
ros2 launch freedom run_freedom.launch.py \
  config:=$PWD/src/Lifelong/FreeDOM/config/helimos_velodyne.yaml \
  pointcloud_topic:=/velodyne_points \
  map_tf_frame:=map \
  sensor_tf_frame:=velodyne
```
The parameter files use ROS 2 YAML syntax (`freedom: ros__parameters: ...`).
Common launch arguments include `pointcloud_topic`, `map_tf_frame`,
`sensor_tf_frame`, `save_map_topic`, `save_map_path`, `enable_visualization`,
`use_sim_time`, and `rviz`.

- When running KITTI seq.01 (high-speed scenario), set `map.counts_to_free` to 3 in the parameter file to enable faster free space estimation.

- For Indoor datasets use `ros2 launch freedom run_freedom_indoor.launch.py`; it loads `indoor_stairs.yaml` and the indoor RViz2 configuration by default.

Save the generated static map:
```bash
ros2 topic pub --once /save_map std_msgs/msg/Empty "{}"
```
Static maps are saved to the installed package's `generated_pcd` directory by default (`install/freedom/share/freedom/generated_pcd`). Override `save_map_path` to write elsewhere; the path must end with a separator:
```bash
ros2 launch freedom run_freedom.launch.py rviz:=false \
  save_map_path:=$PWD/map_output/
```

### SuperLIO + UrbanNav

SuperLIO broadcasts the front-end pose as TF `world -> imu`. FreeDOM subscribes
to the raw LiDAR frame and therefore also needs `imu -> velodyne`. Start the
UrbanNav IMU-to-LiDAR static transform (same extrinsic as
`super_lio_slam/config/common/urbannav.yaml`) in a separate terminal:
```bash
WS_DIR=/path/to/LIO-SLAM-ROS2
source /opt/ros/humble/setup.bash
source "$WS_DIR/install/setup.bash"

ros2 run tf2_ros static_transform_publisher \
  --x -0.03598 --y 0.017385 --z -0.033028 \
  --qx 0.000658999464 --qy -0.00185500211 --qz 0.00415500142 --qw 0.999989430 \
  --frame-id imu --child-frame-id velodyne
```

Then run SuperLIO, FreeDOM, and the bag in separate terminals:
```bash
# 1) SuperLIO front-end
ros2 launch super_lio_slam lio.launch.py \
  sensor_config:="$WS_DIR/src/Location/SuperLIO/config/common/urbannav.yaml" \
  use_sim_time:=true rviz:=false

# 2) FreeDOM in SuperLIO's world frame
mkdir -p "$WS_DIR/maps/urbannav/freedom"
ros2 launch freedom run_freedom.launch.py \
  config:="$WS_DIR/src/Lifelong/FreeDOM/config/urbannav.yaml" \
  pointcloud_topic:=/velodyne_points \
  map_tf_frame:=world sensor_tf_frame:=velodyne \
  use_sim_time:=true \
  save_map_path:="$WS_DIR/maps/urbannav/freedom/" \
  rviz:=true

# 3) UrbanNav bag
ros2 bag play /path/to/UrbanNav/2020-03-14-16-45-35 \
  --clock --rate 0.5 --topics /velodyne_points /imu/data
```

FreeDOM only receives the raw `/velodyne_points`; SuperLIO supplies the
`world -> imu` pose and FreeDOM builds its own dynamic-free map. Wait until
SuperLIO logs `KF init done` / `Map init done` and FreeDOM starts printing
`lidar_transform: pointcloud recieved`. Before the TF chain is available,
FreeDOM logs `no tf available` and skips those frames.

Save the FreeDOM static map after at least one frame has been integrated:
```bash
ros2 topic pub -r 1 -t 3 /save_map std_msgs/msg/Empty "{}"
```

The generated static map is in SuperLIO's `world` frame. If RPGO is also
running, it publishes `map -> world`; you can use `map_tf_frame:=map` to write
in the map frame, but FreeDOM integrates scans online and will not retroactively
move earlier points after a later loop correction. For a loop-closed map use
the RPGO Session / offline BA pipeline.

## 3. Offline Session processing

`freedom_offline` runs the same FreeDOM processing on an existing RPGO Session
without starting ROS nodes. The input must be a standard sensor-frame Session:
`Scans/000000.pcd`, `optimized_poses.txt`, and a `session.yaml` with
`scan_frame: sensor` and `pose_convention: parent_from_sensor`.

```bash
WS_DIR=/path/to/LIO-SLAM-ROS2
source /opt/ros/humble/setup.bash
source "$WS_DIR/install/setup.bash"

ros2 run freedom freedom_offline \
  --session "$WS_DIR/maps/urbannav/session" \
  --output "$WS_DIR/maps/urbannav/freedom_offline" \
  --config "$WS_DIR/src/Lifelong/FreeDOM/config/urbannav.yaml"
```

The tool uses the loop-closed `optimized_poses.txt` by default. `--poses` selects
another KITTI 3x4 parent-from-sensor pose file such as `odom_poses.txt`;
`--start` / `--end` limit the keyframe range; `--overwrite` allows an existing
non-empty output directory. The default parameter file is the installed
`config/urbannav.yaml`.

Outputs:

```text
static_map_point.pcd
static_map_voxel.pcd
dynamic_points.pcd         # one representative point per dynamic FreeDOM subvoxel
freedom_offline.yaml       # frame count, runtime, point counts, used files
freedom_config.yaml        # copied input parameters
optimized_poses.txt        # copied from the Session for viewing
times.txt                  # copied from the Session
```

The input Session is not modified. Both maps are in the Session pose frame
(`map` for an optimized Session). View them with:

```bash
python3 "$WS_DIR/tools/view_global_map.py" \
  "$WS_DIR/maps/urbannav/freedom_offline/static_map_point.pcd"
```

When `dynamic_points.pcd` exists beside the main PCD, `view_global_map.py`
loads it as a separate red dynamic layer. Open3D and Iridescence show separate
Static/Dynamic checkboxes; Rerun exposes them as separate entities, and RViz
creates a second `Dynamic points (red)` display. Use `--no-dynamic` to ignore
the sibling file or `--dynamic-pcd PATH` to choose another dynamic layer.

FreeDOM removes dynamic points using free-space observations across frames. A
Session stores keyframes, for example about 2.4 Hz for the UrbanNav Session,
while the raw bag is about 10 Hz. Fewer frames provide fewer observations for
free-space clearing, so the result can differ from online processing of the raw
10 Hz stream. This tool writes FreeDOM's native static and dynamic layers and
does not export a filtered Session or BA `stable_frames`.

## 4. Evaluation
Generate ground truth:
```bash
ros2 launch freedom ground_truth_generate.launch.py
ros2 bag play DATASET
```
Save the generated ground truth:
```bash
ros2 topic pub --once /save_map std_msgs/msg/Empty "{}"
```
The ground truth files are saved by default at the installed package's
`generated_pcd` directory; override `save_map_path` if a different output
directory is needed.

- Alternatively, you can directly download the ground truth file [here](https://drive.google.com/drive/folders/1fIDHxXvzVftwmE3uOejQGbytoBfeMTMA?usp=sharing).

Evaluation:
```bash
ros2 launch freedom static_map_evaluate.launch.py \
  ground_truth_path:=/path/to/ground_truth_voxel.pcd \
  static_map_path:=/path/to/static_map_voxel.pcd \
  voxel_size:=0.2
```
- Make sure the `ground_truth_path` and `static_map_path` arguments point to the generated files.

- Note that we use a voxel size of 0.2m for outdoor datasets and 0.1m for indoor datasets. Pass `voxel_size:=...` to both launch files for other values.

## 5. Citation
Please cite this paper if you find our work useful for your research.
```
@article{Li2025FreeDOM,
  author={Li, Chen and Li, Wanlei and Liu, Wenhao and Shu, Yixiang and Lou, Yunjiang},
  journal={IEEE Robotics and Automation Letters}, 
  title={FreeDOM: Online Dynamic Object Removal Framework for Static Map Construction Based on Conservative Free Space Estimation}, 
  year={2025},
  volume={10},
  number={6},
  pages={5577-5584},
  doi={10.1109/LRA.2025.3560881}
}
```
