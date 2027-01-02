# LAMM — ROS 2 Humble

使用 RPGO 标准 Session 时，直接调用 `session_align align.launch.py`，在任务 YAML 中设置
`method: lamm`、`sessions` 和 `output_dir`。LAMM 节点直接读取原始 `Scans/`、
`optimized_poses.txt`、`times.txt` 和 `session.yaml`。合并结果使用标准 Session 格式，
查看使用 `session_align view.launch.py session:=...`。 [统一入口](../SessionAlign/README.md)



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

## 合并配置文件与参数说明

推荐配置是 [`btc_test-master/config/merge_outdoor.yaml`](btc_test-master/config/merge_outdoor.yaml)。
它采用本工作区 ELite 实验的稠密室外起始参数，并在文件内分组注释。
LAMM 使用 BTC / 三角形几何描述子，不通过这里切换 SC 或 SOLiD。

这是 **OpenCV FileStorage YAML**，保留首行 `%YAML:1.0` 和矩阵标签。
通过 `setting_path:=` 传入；现有 launch 没有 `config:=` 参数，也不能用
`--params-file` 直接加载这个算法文件。数据目录、会话数量、坐标系、RViz
以及回环接受门槛通过 launch 参数设置。

复制一份配置到本次实验目录，然后合并、查看：

```bash
export WS=/absolute/path/to/LIO-SLAM-ROS2
export DATASET=/absolute/path/to/prepared_lamm_sessions
export RUN="$WS/maps/lamm_run"
export LAMM_CONFIG="$RUN/merge_outdoor.yaml"
export SESSION_COUNT=2
export IS_BODY=true
mkdir -p "$RUN"
# 首次准备时复制；后续修改并复用 LAMM_CONFIG 即可。
cp "$WS/src/Lifelong/LAMM/btc_test-master/config/merge_outdoor.yaml" "$LAMM_CONFIG"
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"

ros2 launch btc_loop rgb_multi_mapping.launch.py \
  root_dir:="$DATASET" data_num:="$SESSION_COUNT" is_body:="$IS_BODY" \
  setting_path:="$LAMM_CONFIG" icp_threshold:=0.3 rviz:=false

ros2 launch btc_loop load_cloud.launch.py \
  root_dir:="$DATASET" load_dir:="$DATASET" data_num:="$SESSION_COUNT" \
  is_body:="$IS_BODY" is_rgb:=false setting_path:="$LAMM_CONFIG" \
  display_voxel_size:=0.4 rviz:=true
```

`DATASET` 必须是下一节所述的 LAMM 输入结构；修改 `SESSION_COUNT` 可选择
两段或更多会话。`IS_BODY=true` 适用于 ELite 这类局部扫描与对应位姿；
已经变换到各会话地图坐标的扫描使用 `false`。合并和查看必须保持一致。

`RUN` 在上例中只保存实验配置。当前算法把 `pose_correct/`、日志和查看器的
`result.pcd` 写到 `DATASET`，不是写到 `RUN`；重跑同一输入目录会更新这些结果。
外参默认为单位矩阵，前提是输入扫描与位姿已经使用一致的坐标约定。

| YAML 参数 | 默认值 | 作用与调整方向 |
| --- | --- | --- |
| `ds_size` | `0.4` m | 扫描降采样；增大减少点数，过大会损失结构 |
| `sub_frame_num` | `3` | 每个描述子关键帧累积的扫描数；稀疏扫描可适当增大 |
| `useful_corner_num` | `150` | 每个关键帧的角点预算；增大会提高后续计算量 |
| `voxel_size` / `voxel_init_num` | `1.0` m / `10` | 平面提取网格与点数门槛；与输入密度一起调整 |
| `summary_min_thre` | `6` | 二进制角点提取门槛；降低通常增加特征，也可能增加噪声 |
| `line_filter_enable` | `1` | 是否过滤线状特征；室内或稀疏点云可比较关闭后的效果 |
| `descriptor_near_num` | `10` | 构造三角形的角点近邻数量，**不是搜索半径** |
| `descriptor_min_len` / `descriptor_max_len` | `2` / `50` m | 三角形边长范围 |
| `max_constrait_dis` | `2` m | 角点非极大值抑制半径；字段保留源码拼写 |
| `candidate_num` | `50` | 候选检索预算；增大增加验证开销 |
| `skip_near_num` | `0` | 描述子帧编号的近邻排除窗口；影响跨会话候选，不是秒数 |
| `similarity_threshold` | `0.7` | 二进制相似度门槛；增大更严格 |
| `rough_dis_threshold` | `0.01` | 三角形匹配的相对边长误差系数 |
| `normal_threshold` / `dis_threshold` | `0.2` / `0.5` m | 几何验证的法向量差与距离门槛；法向量差不是度数 |
| `proj_dis_min` / `proj_dis_max` | `0` / `5` m | 点到投影平面的距离范围，**不是 LiDAR 量程过滤** |
| `T_lidar_to_vehicle` | 单位矩阵 | 点云坐标变换，须与位姿约定配套；合并和查看共用 |

**`icp_threshold:=0.3` 是 launch 参数，值越大越严格。** 当前 LAMM 使用
`best_icp_score > icp_threshold` 接受候选，这里的分数是几何匹配得分，
不能照搬“ICP 残差越小越好”的调参方向。YAML 中同名字段只是旧读取接口
的兼容项，不覆盖 launch 参数。`point_skip`、`std_add_skip_frame`、`is_kitti`
和 `gt_file_style` 也保留为兼容字段，当前入口不会据此切换位姿文件格式。

出现特征为零时先检查点云坐标、密度、平面与投影参数；有特征但没有候选时
再检查描述子和检索门槛；存在误对齐时检查几何验证与回环一致性。不要只靠
降低接受门槛增加回环数量。每次新实验检查 `pose_correct/debug.txt` 和
`multi_graph.txt`，再观察公共结构是否重合。此配置不是对所有传感器的精度保证。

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

RPGO 标准 Session 可直接读取，无需转换为旧 `pose.txt + pcd/` 格式：

```bash
ros2 launch m_detector load_cloud_rgb.launch.py \
  session_dir:="$PWD/maps/LiLOC/sessions/session-A" \
  output_dir:="$PWD/maps/LiLOC/m_detector/session-A" \
  is_rgb:=false rviz:=true
```

`output_dir` 必须是 Session 外的新目录；输入需要 `session.yaml`、`Scans/`、`optimized_poses.txt` 和秒级 `times.txt`。详见 [M-detector](M-detector/README.md)。下面的 `load_dir` 命令继续支持旧格式。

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
`$WS/maps/lamm_source_archive/`: `superlio_results/` (historical SuperLIO exports), `kitti_gt/` and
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


<a id="parameters"></a>
## 包级执行与参数索引

合并和结果导出的 Launch 参数见 [btc_loop](btc_test-master/README.md#parameters)；
动态点双向清理的命令与两种配置文件见 [m_detector](M-detector/README.md#parameters)。
上文“合并配置文件与参数说明”解释几何描述子 YAML，后续“Moving-object removal”说明输入目录。
