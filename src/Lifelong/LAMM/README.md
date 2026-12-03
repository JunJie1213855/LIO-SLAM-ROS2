# LAMM — ROS 2 Humble

Large-scale Multi-session Point-cloud Map Merging. This version ports the upstream **PCD-based map merging, result visualization, and moving-object removal pipeline** to ROS 2 Humble / Ubuntu 22.04.

The algorithms retain Eigen, PCL, OpenCV, Ceres, GTSAM and TBB. ROS communication uses native `rclcpp`, ROS 2 messages, node-local parameters, `ament_cmake`, `rosidl`, Python launch files and RViz 2. No ROS 1 installation or bridge is needed for these executables.

| Package | Executable | Purpose |
| --- | --- | --- |
| `btc_loop` | `rgb_multi_mapping` | Merge multiple sessions from PCD and pose files |
| `btc_loop` | `load_cloud_show` | Display scans using corrected poses and write `result.pcd` |
| `m_detector` | `load_cloud_rgb` | Remove moving points in a forward/backward pass |

## Dependencies and build

Use an existing GTSAM installation compatible with the system Eigen. Ceres 2.0 (Ubuntu 22.04) and 2.1+ quaternion APIs are supported.

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install build-essential cmake python3-colcon-common-extensions python3-rosdep \
  ros-humble-rclcpp ros-humble-pcl-conversions ros-humble-cv-bridge ros-humble-rviz2 \
  ros-humble-rosidl-default-generators python3-yaml \
  libeigen3-dev libpcl-dev libopencv-dev libceres-dev libtbb-dev libomp-dev
# Install GTSAM separately if it is not already available to CMake.
export WS=/absolute/path/to/LIO-SLAM-ROS2
cd "$WS"
colcon build --packages-select btc_loop m_detector --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

Build commands select only the two LAMM packages, leaving other workspace packages unaffected. For machines with limited RAM, set `MAKEFLAGS='-j1 -l1'` before building. Both package manifests declare their ROS and system dependencies for `rosdep`.

## Map merging

Prepare numbered sessions, with scan numbering starting at **1**:

```text
test_data/
├── 0/1.pcd, 2.pcd, ...
├── 0.txt
├── 1/1.pcd, 2.pcd, ...
├── 1.txt
└── truth/
    ├── 0.txt
    └── 1.txt
```

Pose lines use `timestamp x y z qx qy qz qw`. The upstream merger reads timestamps from `truth/` as nanoseconds and writes corrected timestamps in seconds. The original pipeline also reads `truth/<session>.txt`; provide the corresponding pose/timestamp records there. The node creates `pose_correct/` and writes corrected poses and diagnostic files there. Run:

```bash
ros2 launch btc_loop rgb_multi_mapping.launch.py \
  root_dir:=/absolute/path/test_data data_num:=2 rviz:=true
```

Optional arguments: `setting_path` (an OpenCV-format algorithm configuration), `icp_threshold` (default `0.3`), and `rviz` (default `true`). The default settings are `config/config_velo_kitti_fine.yaml`.

Set `is_body:=true` for local-frame scans paired with LiDAR/body poses, as in
the ELite ParkingLot dataset. The default `false` expects scans already
transformed into each session's map frame. Use the same value when displaying
the corrected results. Dataset preparation and the four-session ELite commands
are described in [docs/ELITE_USAGE.md](docs/ELITE_USAGE.md).

Display corrected results and write `<root_dir>/result.pcd`:

```bash
ros2 launch btc_loop load_cloud.launch.py \
  root_dir:=/absolute/path/test_data load_dir:=/absolute/path/test_data \
  data_num:=2 is_rgb:=false rviz:=true
```

`root_dir` contains input PCD sessions and receives `result.pcd`; `load_dir` contains original pose files and `pose_correct/<session>.txt`. Original and corrected pose counts must agree. Use `is_rgb:=true` for XYZRGB input, or `is_body:=true` when scans need transformation from the body frame.

With `is_rgb:=false`, the viewer reads only XYZ geometry from XYZ/XYZI files
and assigns a display color per session. It does not require an `rgb` field.
With `is_rgb:=true`, it reads and retains the input RGB colors.

The result viewer publishes the **complete** map on `/lamm/map` and corrected
trajectories, endpoint markers, labels and connectivity status on
`/lamm/markers`, both with transient-local durability for late subscribers.
The RViz preset uses a black background, RGB map colors (cyan/orange for the
first two non-RGB sessions), thin trajectory lines, and start/end TF axes.
The initial camera is centered on the corrected trajectories. Red `UNALIGNED`
text means the merger log contains multiple disconnected session graphs;
displaying a complete map does not establish successful registration.

With `rviz:=true`, the publisher remains alive after export, and closing RViz
stops the launch. With `rviz:=false`, export completes and the process exits.
Direct executable users can select the same lifetime with `-p keep_alive:=true`.
For dense recordings, add `display_voxel_size:=0.4` (meters) to the result-viewer
launch. This voxel-filters each corrected scan before map accumulation, followed
by the existing every-second-point sampling, reducing displayed and exported
map density without changing trajectories or matching. The default `0.0`
retains the previous output density. This is per-scan reduction, not a single
global voxel grid over the final map; occupied cells may recur across scans.

## Moving-object removal

```text
removal_data/
├── pose.txt
└── pcd/
    ├── 1.pcd
    └── 2.pcd
```

```bash
ros2 launch m_detector load_cloud_rgb.launch.py \
  load_dir:=/absolute/path/removal_data is_rgb:=false rviz:=true
```

The detector retains the upstream timestamp convention: `is_rgb=false` expects nanosecond timestamps in `pose.txt`, while `is_rgb=true` expects seconds.

The launch file creates paths under the dataset for `once_saved/` (forward-pass scans) and `twice_saved/` (backward-pass scans and accumulated results). The algorithm processes one sequence in two passes (`data_num=1`, `m_num=2`). `params_file` selects the detector YAML (default `config/load_config_avia.yaml`); `setting_path` selects its separate OpenCV-format configuration.

Detector YAML remains in its original nested format. The launch file flattens it into ROS 2 parameter names such as `dyn_obj.buffer_delay`. When running executables directly, use **dots** instead of ROS 1 slash-separated parameter names:

```bash
ros2 run m_detector load_cloud_rgb --ros-args \
  -p load_dir:=/absolute/path/removal_data/ \
  -p setting_path:=/absolute/path/to/config_multi_mapping.yaml \
  -p dyn_obj.buffer_delay:=0.1
```

Direct execution uses algorithm defaults for unspecified parameters; prefer the launch file to load the full detector configuration. Paths may be passed with or without a trailing slash.

## Topics and visualization

Existing topic names and the `camera_init` fixed frame are preserved, including `/cloud_registered`, `/aft_mapped_to_init`, `/cloud_correct`, `/odom_corrected`, `/descriptor_line`, and `/cloud_dyn_obj_removed`. The merger and removal presets use `rviz_cfg/ros2.rviz`; the result viewer uses its dedicated `rviz_cfg/viewer.rviz` and the retained complete-map topics described above. Merger/removal workers process files offline and exit after completion; launch RViz alongside them to see intermediate clouds. Result viewers remain available until closed when `rviz:=true`.

## Migration scope

The supported ROS 2 build contains the three executables listed above. The
unused ROS 1 front end, experimental utilities, unrelated KD-tree/FOV code,
source-tree executable and editor files have been removed. This package
supports offline PCD/pose processing; live mapping and rosbag2 input are outside
this migration scope.

The unused ROS 1 `livox_ros_driver`, ROS 1 `.launch` files and RViz presets, historical logs, local paper PDFs and preview images have been removed. ROS 2 `.launch.py` files, `rviz_cfg/ros2.rviz`, algorithm configuration files and required algorithm headers are retained.
Previously bundled datasets/results are archived outside the source tree in
`$WS/maps/lamm_source_archive/`: `superlio_results/`, `kitti_gt/` and
`m_detector_poses.txt`. Their file contents are unchanged. Empty `Log/` directories ignore newly generated logs.

This offline pipeline does not require a hardware driver. Live Livox acquisition requires a separately installed ROS 2 driver such as `livox_ros_driver2`; live driver integration is outside this offline pipeline.

Upstream resources: [LAMM repository](https://github.com/hku-mars/LAMM), [paper](https://ieeexplore.ieee.org/document/10759717), and [sample data](https://drive.google.com/file/d/1DyetPhHNZJRRJph7Z9ayS0PqnKOUcev6/view). Local usage and matching diagnostics remain under `docs/`.

## Verification

The workspace fixes discrete-score NMS ties that previously deleted all
equal-score neighbors. Anchor-local registration is now converted explicitly
to map-to-map transforms for consistency checks and to per-scan relative
measurements for pose-graph factors. Small loop clusters compute their residual
radius instead of leaving it zero; a 0.1 mm numerical margin covers the float
point-cloud / double-transform conversion. Coarse candidate counts are also
written to `pose_correct/debug.txt`.
Parallel candidate queries now use one byte per match flag, avoiding shared
packed-bit writes that could lose matches. NMS processes stronger retained
corners first, so discarded corners cannot suppress a whole equal-score chain.

The focused geometry regression reproduces the old NMS failure and checks
triangle generation and exact-match retrieval, noncommuting map/anchor/scan
transformations and small loop-cluster statistics. With `BUILD_TESTING=ON`, build the package and run:

```bash
ctest --test-dir "$WS/build/btc_loop" \
  -R lamm_geometry_regression --output-on-failure
```

These are synthetic correctness checks. They do not establish successful
registration of real recordings; inspect accepted cross-session constraints,
session connectivity and shared map geometry after a fresh run.

The disposable `tests/ros2_smoke.py` script has been removed. The focused
geometry regression remains available through CTest. See
[cleanup details](docs/CLEANUP.md) for the retained build surface and data moves.
