# KISS-ICP ROS 2 Wrapper

### How to build

In LIO-SLAM-ROS2, KISS-ICP is an optional build. Run the following from the workspace root.

```bash
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
colcon build --executor sequential --packages-select kiss_icp --packages-skip
source install/setup.bash
```

For a separate upstream checkout:

```sh
git clone https://github.com/PRBonn/kiss-icp
colcon build
source ./install/setup.bash
```

### How to run

The only required argument to provide is the **topic name** so KISS-ICP knows which PointCloud2 to process:

```sh
ros2 launch kiss_icp odometry.launch.py bagfile:=<path_to_rosbag> topic:=<topic_name>
```

You can optionally launch the node with any bagfile, and play the bagfiles on a different shell:

```sh
ros2 launch kiss_icp odometry.launch.py topic:=<topic_name>
```

and then,

```sh
ros2 bag play <path>*.bag
```

A preconfigured Rviz2 window is launched by default. To disable it, you can set the `visualize` launch argument to `false`:
```sh
ros2 launch kiss_icp odometry.launch.py topic:=<topic_name> visualize:=false
```

The default RViz configuration shows the trajectory as an orange line on `kiss/path`,
the current odometry axes, and TF axes, names, and arrows in `odom_lidar`.
The path retains the latest 10,000 poses and is cleared by `kiss/reset`.
It uses transient-local durability so RViz can receive the trajectory when opened later.
For UrbanNav, use `topic:=/velodyne_points base_frame:=velodyne invert_odom_tf:=false`
and play the ROS 2 bag with `--clock --topics /velodyne_points`.

`kiss/local_map` is the sliding map used by ICP: it removes points farther than
`data.max_range` from the current position (100 m by default). This is a spatial
limit, not an RViz timeout. RViz's point-cloud `Decay Time: 0` shows only the latest
message; it does not accumulate previous messages.

The separate `kiss/global_map` display accumulates preprocessed scans using the
estimated LiDAR poses, without time or distance eviction. It retains one point per
0.5 m voxel and publishes a complete snapshot once per second by default. Its
transient-local publisher supports opening RViz after mapping has started.
The `global_map.enabled`, `global_map.voxel_size` (metres), and
`global_map.publish_period` (wall-clock seconds) parameters can be set in the YAML
configuration. Memory grows with the number of occupied voxels; increase voxel size
for longer routes. `kiss/reset` clears both the global map and the trajectory.
This is an odometry-accumulated visualization map without loop-closure correction.

### Configuration

The parameters for the KISS-ICP algorithm itself are written in a yaml configuration file. They are meant to be set before launching the node. An **example** yaml file is given in config/config.yaml. The file parsed by default is located in the share directory of the kiss_icp package (in your workspace that would be `install/kiss_icp/share/kiss_icp/config/config.yaml`), but any file path can be provided with the `config_file` launch argument, e.g.: `ros2 launch kiss_icp odometry.launch.py config_file:=/path/to/my/config_file.yaml`.

The ROS-related parameters can be set via command-line when launching the node:
* `base_frame`
* `lidar_odom_frame`
* `publish_odom_tf`
* `invert_odom_tf`
* `position_covariance`
* `orientation_covariance`

You can set them like so:
```sh
ros2 launch kiss_icp odometry.launch.py topic:=<topic_name> <parameter_name>:=<parameter_value>
```
For example:
```sh
ros2 launch kiss_icp odometry.launch.py topic:=/lidar/points base_frame:=lidar_cloud
```
Note that if you set the ROS-related parameters in the yaml configuration file and via command-line, the values in the yaml file will be selected in the end.

## Out of source builds

Good news! If you don't have git or you don't need to change the core KISS-ICP library, you can just
copy paste this folder into your ROS2 workspace and build as usual. The build system will fetch
the latest stable release for you.

## Looking how to run KITTI on ROS along with KISS-ICP?

I believe you could use the python API instead, to avoid converting all the data to a format that is
not the original one. If you still insist in doing it, I've created a separate repository for this,
just clone and build [this package](https://github.com/nachovizzo/kiss_icp_kitti)

<a id="parameters"></a>
## 本工作区 ROS 2 执行与参数

KISS-ICP 是纯 LiDAR 里程计，不订阅 IMU，也不执行 RPGO 闭环。工作区根目录中执行：

```bash
source install/setup.bash
ros2 launch kiss_icp odometry.launch.py \
  topic:=/velodyne_points base_frame:=velodyne invert_odom_tf:=false \
  use_sim_time:=true visualize:=true
# 另一个已加载环境的终端
ros2 bag play /absolute/path/to/rosbag2 --clock --topics /velodyne_points
```

| Launch 配置项 | 默认值 | 含义 |
| --- | --- | --- |
| `topic` | 必填 | PointCloud2 输入话题 |
| `config_file` | 包内 `config/config.yaml` | 算法 ROS 参数 YAML |
| `use_sim_time` | `true` | 使用 `/clock`，实机设 `false` |
| `visualize` | `true` | 启动 RViz，同时控制调试点云发布 |
| `bagfile` | 空 | 非空时由 launch 播放该 bag；此时不要再手动重复播放 |
| `base_frame` | 空 | 机体系；非空时需要与点云系之间的有效外参 TF |
| `lidar_odom_frame` | `odom_lidar` | 连续里程计坐标系 |
| `publish_odom_tf` | `true` | 是否发布里程计 TF |
| `invert_odom_tf` | `true` | 是否反向发布 TF；上例用 `false` 发布正向里程计链 |
| `position_covariance` / `orientation_covariance` | `0.1` / `0.1` | 发布里程计的协方差设置 |

该 launch 使用 `LaunchConfiguration` 读取参数；同名 ROS 参数写在 `config_file` 中时，
YAML 后加载，会覆盖 launch 传给节点的同名值。

| YAML 参数 | 模板值 | 含义 |
| --- | --- | --- |
| `data.deskew` | `true` | 使用点时间执行运动补偿 |
| `data.min_range` / `data.max_range` | `0` / `100` | 有效量程，米 |
| `mapping.voxel_size` | 未显式设置 | ICP 局部地图体素尺寸，缺省按最大量程推导 |
| `mapping.max_points_per_voxel` | `20` | 每体素点数预算 |
| `adaptive_threshold.initial_threshold` / `adaptive_threshold.min_motion_th` | `2.0` / `0.1` | 自适应配准门槛初值与最小运动阈值 |
| `registration.max_num_iterations` / `registration.convergence_criterion` | `500` / `0.0001` | 配准迭代上限及停止阈值 |
| `registration.max_num_threads` | `0` | 配准线程数，`0` 自动 |
| `global_map.enabled` / `global_map.voxel_size` / `global_map.publish_period` | `true` / `0.5` / `1.0` | 里程计累积显示地图开关、体素尺寸（米）、发布周期（墙钟秒） |

`kiss/global_map` 是里程计累积地图，没有回环校正。完整 PCD 的查看方式见
[可视化指南](../../../../docs/6.visualization.md)。
